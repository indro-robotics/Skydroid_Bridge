"""This module holds the MAVLink gimbal device and camera components for one Skydroid camera.

MAVLink 2 only, common dialect: a gimbal protocol v2 device and a camera protocol v2 camera, driven by PX4 1.13 or
later as the gimbal manager through mavlink-router v4 or later.
Camera models: every profile in config/profiles.
"""

import contextlib
import logging
import math
import os
import queue
import re
import threading
import time
from types import SimpleNamespace

# GIMBAL_DEVICE_* and CAMERA_INFORMATION have ids above 255 and only encode as MAVLink 2.
os.environ.setdefault('MAVLINK20', '1')

from pymavlink import mavutil  # noqa: E402

from . import pointing as pt  # noqa: E402
from .mavlink_scheduler import IntervalScheduler  # noqa: E402
from .pointer import EARTH_MODES, IDLE_MODES, Mode  # noqa: E402
from .vehicle_state import VehicleState  # noqa: E402

LISTEN_ADDRESS = '127.0.0.1'
DEFAULT_PORT = 14580
DEFAULT_CAMERA_COMPONENT = 100
DEFAULT_GIMBAL_COMPONENT = 154
HEARTBEAT_PERIOD_S = 1.0
ATTITUDE_STATUS_HZ = 10.0
COMMS_ERROR_PERIOD_S = 1.0
NO_MANAGER_S = 5.0
# The TOP protocol reports no limit state: a margin to the profile limits stands in for it.
LIMIT_MARGIN_DEG = 1.0
# PTZ 09, 0C and 0D report no completion; without the camera's gimbal state the flag clears after this.
CALIBRATION_HOLD_S = 30.0
FAULT_CHECK_S = 0.2
STATUSTEXT_LEN = 50
SETPOINT_EPSILON = 0.1
LOOP_PERIOD_S = 0.02
LOG_THROTTLE_S = 5.0
# |sin(pitch)| above this is treated as pitch +-90; covers float32 rounding of q.
GIMBAL_LOCK_SIN = 1.0 - 1e-5
# A pitch this close to -90 is the nadir: the band GIMBAL_LOCK_SIN gives a nadir quaternion.
NADIR_BAND_DEG = math.degrees(math.acos(GIMBAL_LOCK_SIN))
ALL_AXES = ('yaw', 'pitch', 'roll')
ANGLE_TAGS = ('GAM', 'GAY', 'GAP')
# Attitude reports: the gimbal attitude stream, or the C01 view angle as its pitch.
FEEDBACK_TAGS = ('GAA', 'IET')
ROLL_TAGS = ('GAR', 'GSR')
# Gimbal fault states, with the words of the STATUSTEXT sent at each onset.
FAULT_WORDS = {'not_holding': 'not holding', 'protection': 'protection: motors off',
               'repeating_setup': 'repeating its setup', 'no_attitude': 'sends no attitude',
               'boot_mode': 'in firmware boot mode'}
MSG_GIMBAL_DEVICE_INFORMATION = 283
MSG_GIMBAL_DEVICE_ATTITUDE_STATUS = 285
GIMBAL_MESSAGES = (MSG_GIMBAL_DEVICE_INFORMATION, MSG_GIMBAL_DEVICE_ATTITUDE_STATUS)
# PX4 forwards these mission and GCS commands with target_component 0 and handles them itself.
TARGET0_IGNORED = frozenset(getattr(mavutil.mavlink, f'MAV_CMD_{n}') for n in (
    'DO_MOUNT_CONTROL', 'DO_MOUNT_CONFIGURE', 'DO_GIMBAL_MANAGER_PITCHYAW', 'DO_GIMBAL_MANAGER_CONFIGURE',
    'DO_SET_ROI_LOCATION', 'DO_SET_ROI_WPNEXT_OFFSET', 'DO_SET_ROI_NONE', 'DO_SET_ROI', 'DO_SET_CAM_TRIGG_DIST',
    'DO_SET_CAM_TRIGG_INTERVAL', 'DO_TRIGGER_CONTROL'))


def _nan(v) -> bool:
    return v is None or (isinstance(v, float) and math.isnan(v))


def _opt(v):
    return None if _nan(v) else float(v)


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)


def _firmware_u32(s) -> int:
    parts = [int(p) & 0xFF for p in re.findall(r'\d+', str(s or ''))[:4]]
    return sum(p << (8 * i) for i, p in enumerate(parts))


def _uid_u64(v) -> int:
    if isinstance(v, int) and not isinstance(v, bool):
        return v & 0xFFFFFFFFFFFFFFFF
    try:
        return int(str(v).strip(), 16) & 0xFFFFFFFFFFFFFFFF
    except (TypeError, ValueError):
        return 0


def _yaw_is_earth(flags: int) -> bool:
    if flags & mavutil.mavlink.GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME:
        return True
    return (bool(flags & mavutil.mavlink.GIMBAL_DEVICE_FLAGS_YAW_LOCK)
            and not flags & mavutil.mavlink.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME)


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> list:
    """Return [w, x, y, z] for ZYX euler angles in radians."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def quaternion_to_euler(q) -> tuple:
    """Return (roll, pitch, yaw) in radians for a [w, x, y, z] quaternion, ZYX order."""
    w, x, y, z = (float(v) for v in q)
    sinp = 2 * (w * y - z * x)
    if abs(sinp) > GIMBAL_LOCK_SIN:
        # At pitch +-90 roll and yaw share one axis; roll is taken as 0.
        yaw = 2 * math.atan2(z, w)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        return 0.0, math.copysign(math.pi / 2, sinp), yaw
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(sinp)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _q_valid(q) -> bool:
    vals = list(q or ())
    return len(vals) == 4 and _finite(*vals) and any(v != 0.0 for v in vals)


def _q_identity(q) -> bool:
    vals = list(q or ())
    return _q_valid(vals) and abs(abs(vals[0]) - 1.0) < 1e-6 and all(abs(v) < 1e-6 for v in vals[1:])


def _is_unsupported(e: Exception) -> bool:
    # Matched by name so the bridge depends only on the camera's duck-typed API.
    return any(c.__name__ == 'UnsupportedError' for c in type(e).__mro__)


def _is_refused(e: Exception) -> bool:
    return any(c.__name__ == 'RefusedError' for c in type(e).__mro__)


def _command_name(cmd: int) -> str:
    entry = mavutil.mavlink.enums['MAV_CMD'].get(cmd)
    return entry.name[len('MAV_CMD_'):] if entry is not None else f'MAV_CMD {cmd}'


def _action(camera, what: str):
    """The camera's action context of a MAVLink command, so a failure names its source."""
    begin = getattr(camera, 'operator_action', None)
    if callable(begin):
        try:
            return begin('mavlink', what)
        except Exception:
            pass
    return contextlib.nullcontext()


def _detail(message: str) -> str:
    """Pointer refusal without its leading subject."""
    return str(message or '').split('  ', 1)[-1]


class _Reply(Exception):
    def __init__(self, result: int):
        super().__init__(result)
        self.result = result


class _NotOurs(Exception):
    """The command names another gimbal device: no action, no ACK."""


class _BadParam(Exception):
    """A command parameter with no integer value: the component answers DENIED."""

    def __init__(self, index: int, value):
        self.param = f'param{index + 1}'
        super().__init__(f'{self.param} {value}')


def _int_param(p, index: int) -> int:
    try:
        return int(p[index])
    except (OverflowError, ValueError) as e:
        raise _BadParam(index, p[index]) from e


class _NoPointer:
    """Pointer of a camera without gimbal control: every motion is refused."""

    mode = Mode.FOLLOW
    port = SimpleNamespace(has_angle_command=False, has_attitude_feedback=False)
    closed_loop = False

    def __init__(self):
        self.mavlink_manager = None

    @staticmethod
    def _refused(*args, **kwargs):
        return SimpleNamespace(success=False, message='gimbal  no pointer on this camera')

    command_angle = command_rate = stop = release = _refused

    def set_mavlink_manager(self, sysid, compid):
        self.mavlink_manager = (int(sysid), int(compid))

    def mavlink_setpoint(self, *args, **kwargs) -> bool:
        return False

    def forget_mavlink_setpoint(self) -> None:
        pass


def _default_camera_component(mav, camera, profile, scheduler, cfg):
    from .mavlink_camera import MavlinkCamera
    return MavlinkCamera(mav, camera, profile, scheduler, cfg, logger=cfg.get('logger'))


class MavlinkCameraBridge:
    def __init__(self, camera, profile, cfg: dict, logger=None, vehicle=None, pointer=None,
                 camera_component_factory=None):
        self.camera = camera
        self.profile = profile
        cfg = dict(cfg or {})
        self.cfg = cfg
        self.port = int((cfg.get('endpoint') or {}).get('port', DEFAULT_PORT))
        # None until the autopilot heartbeat gives the vehicle system id; the link sends nothing before that.
        self.system_id = None
        self.camera_comp = int(cfg.get('camera_component_id', DEFAULT_CAMERA_COMPONENT))
        gimbal = cfg.get('gimbal_component_id', DEFAULT_GIMBAL_COMPONENT)
        # None: the router assigned no gimbal id, so the camera presents no gimbal device.
        self.gimbal_comp = None if gimbal is None else int(gimbal)
        self.custom_name = str(getattr(camera, 'name', '') or '')
        self.log = logger or logging.getLogger('skydroid_cam_bridge.mavlink')

        self.vehicle = vehicle if vehicle is not None else VehicleState(
            autopilot_system=self.system_id, autopilot_component=mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1)
        # None while the core runs no pointer for the camera; motion is then refused.
        self.pointer = pointer
        self._pointer = pointer if pointer is not None else _NoPointer()
        self._factory = camera_component_factory or _default_camera_component
        self.camera_component = None
        self.relay_sinks = None
        self.gimbal_scheduler = IntervalScheduler(logger=self.log)
        self.gimbal_scheduler.register(MSG_GIMBAL_DEVICE_ATTITUDE_STATUS,
                                       lambda: self._send_attitude_status(time.monotonic()),
                                       int(round(1e6 / ATTITUDE_STATUS_HZ)))
        self.camera_scheduler = IntervalScheduler(logger=self.log)

        self.conn = None
        self.m = mavutil.mavlink
        self.cam_mav = None
        self.gimbal_mav = None
        self._tx_lock = threading.Lock()
        self._lock = threading.Lock()
        self._thread = None
        self._job_thread = None
        self._running = threading.Event()
        self._boot = time.monotonic()
        self._next_hb = 0.0
        self._log_times = {}
        self._jobs = queue.Queue()
        self._registered = False
        self._sample = None
        self._rates = (math.nan, math.nan, math.nan)
        self._held = None
        self._last_comms_tx = -math.inf
        self._last_manager_rx = None
        self._sp_last = None
        self._sp_fresh = True
        self._sp_earth = False
        self._neutral_held = False
        self._roll_last = None
        self._seed_setpoint(getattr(self._pointer, 'mavlink_seen', None))
        self._calibrating_until = -math.inf
        self._gimbal_state = ''
        self._next_fault_check = 0.0
        # True once the link sent GIMBAL_DEVICE_INFORMATION at its first autopilot heartbeat.
        self._announced = False

    def _cap(self, name: str, derived: bool) -> bool:
        caps = getattr(self.profile, 'capabilities', None)
        if isinstance(caps, dict):
            return bool(caps[name]) if name in caps else derived
        return bool(getattr(caps, name)) if caps is not None and hasattr(caps, name) else derived

    def _has_angle(self) -> bool:
        return self._cap('can_angle', self._supports_any(*ANGLE_TAGS))

    def _has_feedback(self) -> bool:
        return self._cap('has_attitude_feedback', self._supports_any(*FEEDBACK_TAGS))

    def _can_earth_yaw(self) -> bool:
        return self._cap('can_earth_yaw', self._has_axis('yaw') and (self._has_angle() or self._has_feedback()))

    def _has_roll_control(self) -> bool:
        return self._has_axis('roll') and self._supports_any(*ROLL_TAGS)

    @property
    def url(self) -> str:
        return f'udpin:{LISTEN_ADDRESS}:{self.port}'

    def start(self) -> None:
        if self._thread is not None:
            return
        try:
            self.conn = mavutil.mavlink_connection(
                self.url, source_system=self.system_id or 0,
                source_component=self.camera_comp, dialect='common')
        except OSError as e:
            raise OSError(f'listening port {self.port} unavailable, {e.strerror or e}. '
                          'Free the port or set Listening port on the Node tab.') from e
        self.cam_mav = self.conn.mav
        if self.gimbal_comp is not None:
            self.gimbal_mav = self.m.MAVLink(self.conn, srcSystem=self.system_id or 0,
                                             srcComponent=self.gimbal_comp)
        self._announced = False
        self._running.set()
        if not self._registered:
            self.camera.on_attitude(self._on_attitude)
            on_event = getattr(self.camera, 'on_event', None)
            if callable(on_event):
                on_event(self._on_camera_event)
            self._registered = True
        self._start_camera_component()
        # Read before the receive thread starts: a heartbeat it hears logs the link itself.
        known = self.system_id is not None
        self._thread = threading.Thread(target=self._loop, name='mavlink_bridge', daemon=True)
        self._thread.start()
        self._job_thread = threading.Thread(target=self._job_loop, name='mavlink_jobs', daemon=True)
        self._job_thread.start()
        if known:
            self._log_link()

    def _log_link(self) -> None:
        """The one line of a link that answers: port, vehicle system id, component ids and the camera definition."""
        gimbal = '' if self.gimbal_comp is None else f' gimbal {self.gimbal_comp}'
        comp = self.camera_component
        uri = str(getattr(comp, 'definition_uri', '') or '')
        definition = f' definition {uri} version {getattr(comp, "definition_version", 0)}' if uri else ''
        self.log.info(f'mavlink  {self.url} sys {self.system_id} camera {self.camera_comp}{gimbal}{definition}')

    def _start_camera_component(self) -> None:
        if self.camera_component is not None:
            return
        cfg = dict(self.cfg, name=self.custom_name or self._model(), gimbal_component_id=self.gimbal_comp,
                   vehicle_state=self.vehicle, tx_lock=self._tx_lock, logger=self.log,
                   relay_sinks=self.relay_sinks)
        try:
            self.camera_component = self._factory(self.cam_mav, self.camera, self.profile,
                                                  self.camera_scheduler, cfg)
        except ImportError as e:
            self.log.warning(f'mavlink camera component  not importable {e}. '
                             'Camera commands answer UNSUPPORTED.')
        except Exception as e:
            self.log.error(f'mavlink camera component  {e!r}. Camera commands answer UNSUPPORTED.')

    def stop(self) -> None:
        started = self._thread is not None
        self._running.clear()
        self._jobs.put(None)
        for t in (self._thread, self._job_thread):
            if t is not None:
                t.join(timeout=2.0)
        self._thread = self._job_thread = None
        comp, self.camera_component = self.camera_component, None
        for name in ('close', 'stop'):
            fn = getattr(comp, name, None)
            if callable(fn):
                try:
                    fn()
                except Exception as e:
                    self.log.warning(f'mavlink camera component {name}  {e!r}')
                break
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass
            self.conn = None
        if started:
            self.log.info(f'mavlink  {self.url} closed')

    def _model(self) -> str:
        return str(getattr(self.profile, 'model', ''))

    def _has_axis(self, name: str) -> bool:
        axes = getattr(self.profile, 'axes', None)
        return name in (ALL_AXES if axes is None else axes)

    def _supports_any(self, *tags: str) -> bool:
        supports = getattr(self.profile, 'supports', None) or ()
        return any(t in supports for t in tags)

    def _ms(self) -> int:
        return int((time.monotonic() - self._boot) * 1000) & 0xFFFFFFFF

    def _log_throttled(self, key: str, level: str, text: str) -> None:
        now = time.monotonic()
        if now - self._log_times.get(key, -LOG_THROTTLE_S) < LOG_THROTTLE_S:
            return
        self._log_times[key] = now
        getattr(self.log, level)(text)

    def _send(self, mav, msg) -> None:
        with self._tx_lock:
            if self.conn is None or mav is None or self.system_id is None:
                return
            try:
                mav.send(msg)
            except OSError as e:
                self._log_throttled(f'send {msg.get_type()}', 'warning', f'mavlink send  {msg.get_type()} {e}')

    def _state(self) -> dict:
        try:
            return self.camera.state or {}
        except Exception:
            return {}

    def _connected(self) -> bool:
        return bool(self._state().get('connected', False))

    def _loop(self) -> None:
        while self._running.is_set():
            now = time.monotonic()
            if self.system_id is not None:
                if now >= self._next_hb:
                    self._next_hb = now + HEARTBEAT_PERIOD_S
                    self._heartbeats()
                self._tick(now)
            conn = self.conn
            if conn is None:
                break
            try:
                msg = conn.recv_match(blocking=True, timeout=LOOP_PERIOD_S)
            except (OSError, ValueError, AttributeError) as e:
                if self._running.is_set():
                    self._log_throttled('recv', 'warning', f'mavlink recv  {e}')
                    time.sleep(0.1)
                continue
            if msg is None:
                continue
            try:
                self._dispatch(msg)
            except Exception as e:
                self._log_throttled(f'dispatch {msg.get_type()}', 'error',
                                    f'mavlink {msg.get_type()}  {e!r}')

    def _tick(self, now: float) -> None:
        try:
            self._check_faults(now)
            self.gimbal_scheduler.tick(now)
        except Exception as e:
            self._log_throttled('gimbal tick', 'error', f'mavlink gimbal scheduler  {e!r}')
        comp = self.camera_component
        if comp is not None:
            try:
                comp.tick(now)
            except Exception as e:
                self._log_throttled('camera tick', 'error', f'mavlink camera component tick  {e!r}')

    def _job_loop(self) -> None:
        # Camera requests block up to the TOP timeout; this thread keeps them off the receive loop.
        while True:
            job = self._jobs.get()
            if job is None or not self._running.is_set():
                return
            what, fn = job
            try:
                fn()
            except Exception as e:
                self._log_throttled(f'job {what}', 'warning', f'{what}  {e}')

    def _heartbeats(self) -> None:
        m = self.m
        self._send(self.cam_mav, m.MAVLink_heartbeat_message(
            m.MAV_TYPE_CAMERA, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE, 3))
        self._send(self.gimbal_mav, m.MAVLink_heartbeat_message(
            m.MAV_TYPE_GIMBAL, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE, 3))

    def _dispatch(self, msg) -> None:
        mtype = msg.get_type()
        if mtype == 'BAD_DATA':
            return
        src_sys, src_comp = msg.get_srcSystem(), msg.get_srcComponent()
        if src_sys == self.system_id and src_comp in (self.camera_comp, self.gimbal_comp):
            return
        if mtype == 'HEARTBEAT':
            self._autopilot_heartbeat(msg, src_sys, src_comp)
        if self.system_id is None:
            return
        self.vehicle.feed_mavlink(msg)
        if mtype == 'COMMAND_LONG':
            self._command(msg, (msg.param1, msg.param2, msg.param3, msg.param4,
                                msg.param5, msg.param6, msg.param7))
        elif mtype == 'COMMAND_INT':
            self._command(msg, (msg.param1, msg.param2, msg.param3, msg.param4,
                                float(msg.x), float(msg.y), msg.z))
        elif mtype == 'GIMBAL_DEVICE_SET_ATTITUDE':
            self._gimbal_set_attitude(msg)
        elif mtype == 'GIMBAL_MANAGER_STATUS':
            self._on_manager_status(msg, src_sys, src_comp)
        elif self._targets_camera(msg):
            self._to_camera(msg)

    def _autopilot(self) -> tuple:
        return self.system_id, self.m.MAV_COMP_ID_AUTOPILOT1

    def _autopilot_heartbeat(self, msg, src_sys: int, src_comp: int) -> None:
        """Takes the vehicle system id from the autopilot's heartbeat; the components then answer as that system. The
        first autopilot heartbeat of the link gets GIMBAL_DEVICE_INFORMATION from the gimbal device."""
        if src_comp != self.m.MAV_COMP_ID_AUTOPILOT1 or msg.autopilot == self.m.MAV_AUTOPILOT_INVALID:
            return
        if src_sys != self.system_id:
            self.set_system_id(src_sys)
        if not self._announced:
            self._announced = True
            # PX4 stops asking once it has a gimbal device and aims its setpoints at the sender of the last one.
            self._send(self.gimbal_mav, self._gimbal_device_information())

    def set_system_id(self, system_id: int) -> None:
        """The vehicle system id the components answer as, before or after start."""
        self.system_id = int(system_id)
        with self._tx_lock:
            for mav in (self.cam_mav, self.gimbal_mav):
                if mav is not None:
                    mav.srcSystem = self.system_id
            if self.conn is not None:
                self.conn.source_system = self.system_id
        self.vehicle.autopilot_system = self.system_id
        comp = self.camera_component
        if comp is not None and hasattr(comp, 'system_id'):
            comp.system_id = self.system_id
        if self._thread is not None:
            self._log_link()

    def _targets_camera(self, msg) -> bool:
        ts = getattr(msg, 'target_system', None)
        tc = getattr(msg, 'target_component', None)
        if ts is None or tc is None:
            return False
        return ts in (0, self.system_id) and tc in (0, self.camera_comp)

    def _to_camera(self, msg) -> bool:
        comp = self.camera_component
        if comp is None:
            return False
        comp.handle(msg)
        return True

    def _command(self, msg, p) -> None:
        m = self.m
        if msg.target_system not in (0, self.system_id):
            return
        target = msg.target_component
        if target not in (0, self.camera_comp, self.gimbal_comp):
            return
        cmd = msg.command
        gimbal_message = (cmd in (m.MAV_CMD_REQUEST_MESSAGE, m.MAV_CMD_SET_MESSAGE_INTERVAL)
                          and _finite(p[0]) and int(p[0]) in GIMBAL_MESSAGES)
        if target == 0 and cmd in TARGET0_IGNORED:
            return
        if target == self.gimbal_comp or (target == 0 and gimbal_message):
            self._gimbal_command(msg, cmd, p)
            return
        if not self._to_camera(msg) and target == self.camera_comp:
            self._ack(self.cam_mav, msg, cmd, m.MAV_RESULT_UNSUPPORTED)

    def _gimbal_command(self, msg, cmd, p) -> None:
        m = self.m
        handler = {
            m.MAV_CMD_REQUEST_MESSAGE: self._cmd_request_message,
            m.MAV_CMD_SET_MESSAGE_INTERVAL: self._cmd_message_interval,
            m.MAV_CMD_DO_MOUNT_CONTROL: self._cmd_mount_control,
            m.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW: self._cmd_pitchyaw,
        }.get(cmd)
        if handler is None:
            self._ack(self.gimbal_mav, msg, cmd, m.MAV_RESULT_UNSUPPORTED)
            return
        followups = []
        name = _command_name(cmd)
        try:
            if (cmd in (m.MAV_CMD_DO_MOUNT_CONTROL, m.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW)
                    and not self._from_autopilot((msg.get_srcSystem(), msg.get_srcComponent()), name)):
                raise _Reply(m.MAV_RESULT_DENIED)
            with _action(self.camera, name):
                result = handler(p, followups)
        except _NotOurs:
            return
        except _Reply as r:
            result = r.result
        except _BadParam as e:
            self._log_throttled(f'{name} param', 'warning', f'mavlink {name}  refused - {e}. Send a finite {e.param}.')
            result = m.MAV_RESULT_DENIED
        except Exception as e:
            if _is_refused(e):
                self._log_throttled(f'{name} refused', 'warning', f'mavlink {name}  {e}')
                result = m.MAV_RESULT_DENIED
            elif _is_unsupported(e):
                result = m.MAV_RESULT_UNSUPPORTED
            else:
                self._log_throttled(f'{name} failed', 'warning', f'mavlink {name}  {e}')
                result = m.MAV_RESULT_FAILED
            followups = []
        self._ack(self.gimbal_mav, msg, cmd, result)
        if result == m.MAV_RESULT_ACCEPTED:
            for out in followups:
                self._send(self.gimbal_mav, out)

    def _ack(self, mav, msg, cmd, result) -> None:
        self._send(mav, self.m.MAVLink_command_ack_message(
            cmd, result, 0, 0, msg.get_srcSystem(), msg.get_srcComponent()))

    def _require_connected(self) -> None:
        if not self._connected():
            raise _Reply(self.m.MAV_RESULT_DENIED)

    def _from_autopilot(self, sender: tuple, what: str) -> bool:
        """Gimbal motion comes from the autopilot's gimbal manager only."""
        if sender == self._autopilot():
            return True
        self._log_throttled(f'{what} sender', 'warning',
                            f'mavlink {what}  refused - sender {sender[0]}:{sender[1]} is not the autopilot. '
                            'Point the gimbal through the autopilot gimbal manager.')
        return False

    def _require_attitude(self) -> None:
        """TEMPORARILY_REJECTED until the first attitude of the link, so the GCS retries."""
        if self._has_feedback() and self._gimbal_attitude_now() is None:
            raise _Reply(self.m.MAV_RESULT_TEMPORARILY_REJECTED)

    def _cmd_request_message(self, p, out):
        m = self.m
        mid = None if _nan(p[0]) else _int_param(p, 0)
        if mid == MSG_GIMBAL_DEVICE_INFORMATION:
            out.append(self._gimbal_device_information())
            return m.MAV_RESULT_ACCEPTED
        if mid == MSG_GIMBAL_DEVICE_ATTITUDE_STATUS:
            if self._gimbal_attitude_now() is None and self._held is None:
                return m.MAV_RESULT_TEMPORARILY_REJECTED
            self.gimbal_scheduler.request_once(mid)
            return m.MAV_RESULT_ACCEPTED
        return m.MAV_RESULT_UNSUPPORTED

    def _cmd_message_interval(self, p, out):
        m = self.m
        mid = None if _nan(p[0]) else _int_param(p, 0)
        if mid != MSG_GIMBAL_DEVICE_ATTITUDE_STATUS:
            return m.MAV_RESULT_UNSUPPORTED
        ok = self.gimbal_scheduler.set_interval(mid, 0 if _nan(p[1]) else p[1])
        return m.MAV_RESULT_ACCEPTED if ok else m.MAV_RESULT_DENIED

    def _ours(self, p, index: int) -> bool:
        return _nan(p[index]) or _int_param(p, index) in (0, self.gimbal_comp)

    def _can_point(self) -> bool:
        port = getattr(self._pointer, 'port', None)
        if port is not None:
            return bool(port.has_angle_command or port.has_attitude_feedback)
        return self._has_angle() or self._has_feedback()

    def _drop_yaw(self, *values):
        if self._has_axis('yaw'):
            return values
        if any(v not in (None, 0.0) for v in values):
            self._say_no_yaw()
        return tuple(None for _ in values)

    def _say_no_yaw(self) -> None:
        self._log_throttled('yaw absent', 'warning',
                            f'mavlink yaw  ignored - {self._model()} has no yaw axis. Send pitch only.')

    def _pointer_result(self, res, what: str) -> int:
        if res.success:
            return self.m.MAV_RESULT_ACCEPTED
        self._log_throttled(f'{what} refused', 'warning', f'mavlink {what}  refused - {_detail(res.message)}')
        return self.m.MAV_RESULT_DENIED

    def _rate_only(self) -> bool:
        """True for a gimbal with no angle command and no attitude feedback: it takes rates, centre and down."""
        return not (self._has_angle() or self._has_feedback())

    def _refuse_angle(self, what: str) -> None:
        """One line for an angle a rate-only gimbal refuses; a camera the core runs without a pointer logs none."""
        if not self._rate_only():
            return
        rate = 'rate' if self._has_axis('yaw') else 'pitch rate'
        self._log_throttled(f'{what} rate only', 'warning',
                            f'mavlink {what}  angle refused - {rate} only on {self._model()}. '
                            f'Send a {rate}, neutral or pitch -90.')

    def _down_asked(self, pitch, yaw, earth: bool) -> bool:
        """Pitch -90 with no heading of its own: Point down."""
        if pitch is None or not math.isfinite(pitch) or abs(pitch + 90.0) > NADIR_BAND_DEG:
            return False
        if not self._has_axis('yaw') or yaw is None or not math.isfinite(yaw):
            return True
        return not earth and abs(pt.wrap180(yaw)) <= SETPOINT_EPSILON

    def _camera_move(self, call: str):
        self._require_attitude()
        if not self._end_hold(f'camera {call}'):
            self._pointer.stop('mavlink')
        getattr(self.camera, call)()
        return self.m.MAV_RESULT_ACCEPTED

    def _end_hold(self, reason: str) -> bool:
        """Ends the pointing mode in force, soft follow included, on a pointer in this process; False otherwise."""
        end_hold = getattr(self._pointer, 'end_hold', None)
        if not callable(end_hold):
            return False
        # A soft follow rate frame is a stop frame: left running, it stops the camera's centre or down command.
        end_hold('mavlink', reason)
        return True

    def _cmd_pitchyaw(self, p, out):
        m = self.m
        if not self._ours(p, 6):
            raise _NotOurs()
        self._require_connected()
        pitch, yaw, pitch_rate, yaw_rate = _opt(p[0]), _opt(p[1]), _opt(p[2]), _opt(p[3])
        if all(v is None for v in (pitch, yaw, pitch_rate, yaw_rate)):
            return m.MAV_RESULT_DENIED
        yaw, yaw_rate = self._drop_yaw(yaw, yaw_rate)
        flags = 0 if _nan(p[4]) else _int_param(p, 4)
        if self._down_asked(pitch, yaw, _yaw_is_earth(flags)):
            return self._camera_move('point_down')
        if pitch is not None or yaw is not None:
            if not self._can_point():
                self._refuse_angle('DO_GIMBAL_MANAGER_PITCHYAW')
                return m.MAV_RESULT_UNSUPPORTED
            self._require_attitude()
            frame = 'earth' if yaw is not None and _yaw_is_earth(flags) else 'vehicle'
            res = self._pointer.command_angle(yaw, pitch, frame=frame, source='mavlink')
        elif pitch_rate is not None or yaw_rate is not None:
            self._require_attitude()
            res = self._pointer.command_rate(yaw_rate or 0.0, pitch_rate or 0.0, source='mavlink')
        else:
            return m.MAV_RESULT_UNSUPPORTED
        return self._pointer_result(res, 'DO_GIMBAL_MANAGER_PITCHYAW')

    def _cmd_mount_control(self, p, out):
        m = self.m
        mode = m.MAV_MOUNT_MODE_MAVLINK_TARGETING if _nan(p[6]) else _int_param(p, 6)
        if mode in (m.MAV_MOUNT_MODE_RETRACT, m.MAV_MOUNT_MODE_NEUTRAL):
            self._require_connected()
            return self._mount_neutral()
        if mode == m.MAV_MOUNT_MODE_MAVLINK_TARGETING:
            self._require_connected()
            return self._mount_angles(_opt(p[0]), _opt(p[1]), _opt(p[2]))
        # PX4's gimbal manager turns a GPS point or the home location into device setpoints.
        return m.MAV_RESULT_UNSUPPORTED

    def _mount_neutral(self):
        if not self._supports_any('PTZ'):
            return self.m.MAV_RESULT_UNSUPPORTED
        return self._camera_move('center')

    def _mount_angles(self, pitch, roll, yaw):
        m = self.m
        if pitch is None and yaw is None and roll is None:
            return m.MAV_RESULT_DENIED
        (yaw,) = self._drop_yaw(yaw)
        if pitch is None and yaw is None:
            if roll is not None and self._roll_supported():
                self._require_attitude()
                self.camera.set_roll(roll)
                return m.MAV_RESULT_ACCEPTED
            return m.MAV_RESULT_UNSUPPORTED
        if self._down_asked(pitch, yaw, False):
            result = self._camera_move('point_down')
        elif not self._can_point():
            self._refuse_angle('DO_MOUNT_CONTROL')
            return m.MAV_RESULT_UNSUPPORTED
        else:
            self._require_attitude()
            res = self._pointer.command_angle(yaw, pitch, frame='vehicle', source='mavlink')
            result = self._pointer_result(res, 'DO_MOUNT_CONTROL')
        if result == m.MAV_RESULT_ACCEPTED and roll is not None and self._roll_supported():
            self.camera.set_roll(roll)
        return result

    def _roll_supported(self) -> bool:
        return self._has_axis('roll') and self._supports_any('GAR') and callable(getattr(self.camera, 'set_roll', None))

    def _manager(self):
        mgr = getattr(self._pointer, 'mavlink_manager', None)
        return None if mgr is None else (int(mgr[0]), int(mgr[1]))

    def _set_manager(self, manager: tuple) -> None:
        if self._manager() == manager:
            return
        self._pointer.set_mavlink_manager(*manager)
        if self._manager() == manager:
            self.log.info(f'mavlink gimbal manager  {manager[0]}:{manager[1]}')

    def _changed(self, sp: tuple) -> bool:
        last = self._sp_last
        if last is None or last[-1] != sp[-1]:
            return True
        for i, (a, b) in enumerate(zip(last[:-1], sp[:-1])):
            if math.isnan(a) or math.isnan(b):
                if math.isnan(a) != math.isnan(b):
                    return True
            elif abs(pt.wrap180(a - b) if i == 0 else a - b) > SETPOINT_EPSILON:
                return True
        return False

    def _gimbal_set_attitude(self, msg) -> None:
        m = self.m
        if msg.target_system not in (0, self.system_id):
            return
        if self.gimbal_comp is None or msg.target_component not in (0, self.gimbal_comp):
            return
        sender = (msg.get_srcSystem(), msg.get_srcComponent())
        if not self._from_autopilot(sender, 'GIMBAL_DEVICE_SET_ATTITUDE'):
            return
        flags = int(msg.flags)
        nan = math.nan
        yaw = pitch = roll = nan
        if _q_valid(msg.q):
            r, p, y = quaternion_to_euler(msg.q)
            roll, pitch, yaw = math.degrees(r), math.degrees(p), math.degrees(y)
        pitch_rate = nan if _nan(msg.angular_velocity_y) else math.degrees(msg.angular_velocity_y)
        yaw_rate = nan if _nan(msg.angular_velocity_z) else math.degrees(msg.angular_velocity_z)
        if not self._has_axis('yaw'):
            if math.isfinite(yaw_rate) and yaw_rate != 0.0:
                self._say_no_yaw()
            yaw = yaw_rate = nan
        if not self._connected():
            return
        self._set_manager(sender)
        sp = (yaw, pitch, yaw_rate, pitch_rate, roll, flags)
        first, self._sp_fresh = self._sp_fresh, False
        if self._sp_last is None:
            # The manager streams its setpoint: with none from before this start, the first repeats an older command.
            self._seed_setpoint(sp)
            taken = self._seen(sp, latch=True)
            self._last_manager_rx = time.monotonic()
            if taken:
                self.log.info('mavlink GIMBAL_DEVICE_SET_ATTITUDE  first setpoint taken as the reference; '
                              'a change acts')
            return
        if first and not self._changed(sp):
            # A core pointer restarted since it last acted holds no setpoint: the seeded one's repeat is still a replay.
            if not self._seen(sp, latch=True):
                return
        if flags & m.GIMBAL_DEVICE_FLAGS_NEUTRAL and not flags & m.GIMBAL_DEVICE_FLAGS_RETRACT:
            self._neutral_setpoint(sp, sender)
            return
        self._neutral_held = False
        changed = self._changed(sp)
        form = self._setpoint_form(msg.q, flags, yaw, pitch, yaw_rate, pitch_rate)
        if form is not None:
            self._last_manager_rx = time.monotonic()
            if changed:
                self._seen(sp)
                self._sp_earth = False
                self._act_form(form)
            return
        if ((math.isfinite(yaw) or math.isfinite(pitch)) and not flags & m.GIMBAL_DEVICE_FLAGS_RETRACT
                and not self._can_point()):
            self._last_manager_rx = time.monotonic()
            if changed:
                self._seen(sp)
                self._sp_earth = False
                self._refuse_angle('GIMBAL_DEVICE_SET_ATTITUDE')
            return
        acted = self._pointer.mavlink_setpoint(yaw, pitch, yaw_rate, pitch_rate, flags, sender)
        self._last_manager_rx = time.monotonic()
        if acted:
            self._log_throttled('sp acted', 'info',
                                f'mavlink GIMBAL_DEVICE_SET_ATTITUDE  acted on yaw {yaw:.1f} pitch {pitch:.1f} deg, '
                                f'rates {yaw_rate:.1f} {pitch_rate:.1f} deg/s, flags {flags}')
        if not changed:
            return
        self._seen(sp)
        self._sp_earth = math.isfinite(yaw) and _yaw_is_earth(flags)
        if not acted:
            self._explain_setpoint(flags, yaw, pitch, yaw_rate, pitch_rate)
        if (math.isfinite(roll) and not flags & (m.GIMBAL_DEVICE_FLAGS_NEUTRAL | m.GIMBAL_DEVICE_FLAGS_RETRACT)
                and self._roll_supported() and _roll_changed(self._roll_last, roll)):
            self._roll_last = roll
            self._jobs.put(('mavlink GAR', lambda: self.camera.set_roll(roll)))

    def _seed_setpoint(self, seen) -> None:
        """The manager's setpoint from before this adapter started: its unchanged repeat is a replay."""
        if not isinstance(seen, (tuple, list)) or len(seen) != 6:
            return
        yaw, pitch, yaw_rate, pitch_rate, roll, flags = (math.nan if v is None else float(v) for v in seen)
        flags = int(flags)
        m = mavutil.mavlink
        self._sp_last = (yaw, pitch, yaw_rate, pitch_rate, roll, flags)
        self._sp_earth = math.isfinite(yaw) and _yaw_is_earth(flags)
        self._neutral_held = bool(flags & m.GIMBAL_DEVICE_FLAGS_NEUTRAL) and not flags & m.GIMBAL_DEVICE_FLAGS_RETRACT
        self._roll_last = roll if math.isfinite(roll) else None

    def _seen(self, sp: tuple, latch: bool = False) -> bool:
        """latch: the pointer takes sp as acted on, so its unchanged repeat reaching the pointer is a replay.

        False when the pointer did not take the latch: the next setpoint is then the first.
        """
        self._sp_last = sp
        note = getattr(self._pointer, 'note_mavlink_setpoint', None)
        taken = note(sp, latch=latch) if callable(note) else None
        if latch and taken is False:
            self._sp_last = None
            return False
        return True

    def _neutral_setpoint(self, sp: tuple, sender: tuple) -> None:
        """NEUTRAL acts on its rising edge only: a manager streams the flag at its setpoint rate."""
        self._last_manager_rx = time.monotonic()
        rising = not self._neutral_held
        self._neutral_held = True
        self._seen(sp)
        self._sp_earth = False
        if not rising:
            return
        if self._supports_any('PTZ'):
            self._act_form('centre')
            return
        yaw, pitch, yaw_rate, pitch_rate, _, flags = sp
        if not self._pointer.mavlink_setpoint(yaw, pitch, yaw_rate, pitch_rate, flags, sender):
            self._log_throttled('sp neutral', 'warning',
                                f'mavlink GIMBAL_DEVICE_SET_ATTITUDE  neutral refused - {self._model()} has no PTZ '
                                'and the pointer refused 0, 0. Send an attitude.')

    def _setpoint_form(self, q, flags, yaw, pitch, yaw_rate, pitch_rate):
        """'centre', 'down' or 'stop' for the PX4 setpoint forms (identity neutral, nadir, NaN with zero rates)."""
        m = self.m
        # PX4 sends its neutral as identity with NaN rates and the previous lock flags: a yaw lock would turn north.
        if _q_identity(q) and (flags == m.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME
                               or not (_finite(yaw_rate) or _finite(pitch_rate))):
            return 'centre'
        if (_q_valid(q) and not flags & m.GIMBAL_DEVICE_FLAGS_RETRACT
                and self._down_asked(pitch, yaw, _yaw_is_earth(flags))):
            return 'down'
        rates = (yaw_rate, pitch_rate) if self._has_axis('yaw') else (pitch_rate,)
        if not _q_valid(q) and all(_finite(r) and r == 0.0 for r in rates):
            return 'stop'
        return None

    def _act_form(self, form: str) -> None:
        ptr = self._pointer
        # The next setpoint must act even when it repeats the one before this form.
        ptr.forget_mavlink_setpoint()
        if form == 'stop':
            self._jobs.put(('mavlink stop', lambda: ptr.stop('mavlink')))
            return
        if form == 'centre' and not self._supports_any('PTZ'):
            return
        call = 'point_down' if form == 'down' else 'center'

        def act():
            if not self._end_hold(f'camera {call}') and ptr.mode not in IDLE_MODES:
                ptr.release()
            getattr(self.camera, call)()
        self._jobs.put(('mavlink point down' if form == 'down' else 'mavlink PTZ 05', act))

    def _explain_setpoint(self, flags, yaw, pitch, yaw_rate, pitch_rate) -> None:
        m = self.m
        what = 'mavlink GIMBAL_DEVICE_SET_ATTITUDE'
        if flags & m.GIMBAL_DEVICE_FLAGS_RETRACT:
            self._log_throttled('sp retract', 'warning', f'{what}  retract refused - not in the TOP protocol. '
                                                         'Send NEUTRAL or an attitude.')
            return
        angle = math.isfinite(yaw) or math.isfinite(pitch)
        if not angle and not (math.isfinite(yaw_rate) or math.isfinite(pitch_rate)):
            return
        if math.isfinite(yaw) and _yaw_is_earth(flags) and not self.vehicle.attitude_fresh():
            self._log_throttled('sp earth', 'warning',
                                f'{what}  earth-frame yaw refused - vehicle ATTITUDE stale. '
                                'Send vehicle-frame yaw or stream ATTITUDE from the autopilot.')

    def _on_manager_status(self, msg, src_sys, src_comp) -> None:
        if self.gimbal_comp is None or int(msg.gimbal_device_id) not in (0, self.gimbal_comp):
            return
        if src_sys != self.system_id or src_comp != self.m.MAV_COMP_ID_AUTOPILOT1:
            return
        self._set_manager((src_sys, src_comp))

    def _on_attitude(self, yaw: float, pitch: float, roll: float, t: float) -> None:
        with self._lock:
            prev = self._sample
            self._sample = (float(yaw), float(pitch), float(roll), float(t))
            if prev is not None:
                dt = float(t) - prev[3]
                if 0.0 < dt <= 1.0:
                    self._rates = tuple(
                        math.radians(pt.wrap180(c - p) / dt) if _finite(c, p) else math.nan
                        for c, p in zip(self._sample[:3], prev[:3]))

    def _on_camera_event(self, name, payload=None) -> None:
        if name != 'calibrating':
            return
        active = payload
        if isinstance(payload, dict):
            active = payload.get('active', payload.get('running', True))
        self._calibrating_until = time.monotonic() + CALIBRATION_HOLD_S if active or payload is None else -math.inf

    def _gimbal_attitude_now(self, st=None):
        """(yaw, pitch, roll) degrees vehicle frame while the camera reports attitude, else None."""
        st = self._state() if st is None else st
        if not st.get('connected', False):
            return None
        if st.get('attitude_valid', False):
            vals = [st.get('yaw'), st.get('pitch'), st.get('roll')]
            with self._lock:
                sample = self._sample
            if not _finite(*vals[:2]) and sample is not None:
                vals = list(sample[:3])
            if _finite(vals[1]):
                return tuple(float(v) if _finite(v) else 0.0 for v in vals)
        if self._supports_any('IET') and _finite(st.get('pitch')):
            # C01 reports its view angle in IET X4X5; yaw and roll are absent on it.
            return 0.0, float(st['pitch']), 0.0
        return None

    def _limits(self, st: dict) -> dict:
        """Angle limits in the camera's ground frame, which the mount sets; the profile's without a camera report."""
        lim = st.get('limits')
        if isinstance(lim, dict) and lim:
            return lim
        return getattr(self.profile, 'limits', {}) or {}

    def _limit_flags(self, att, st: dict) -> int:
        m = self.m
        lim = self._limits(st)
        warned = st.get('gimbal_state') == 'limit_warning'
        flags = 0
        for value, axis, flag in zip(att, ALL_AXES, (m.GIMBAL_DEVICE_ERROR_FLAGS_AT_YAW_LIMIT,
                                                     m.GIMBAL_DEVICE_ERROR_FLAGS_AT_PITCH_LIMIT,
                                                     m.GIMBAL_DEVICE_ERROR_FLAGS_AT_ROLL_LIMIT)):
            rng = lim.get(f'{axis}_deg')
            if self._has_axis(axis) and (warned or rng and (value <= float(rng[0]) + LIMIT_MARGIN_DEG
                                                            or value >= float(rng[1]) - LIMIT_MARGIN_DEG)):
                flags |= flag
        return flags

    def _yaw_in_earth(self, earth_fresh: bool, st: dict) -> bool:
        """True on a fresh vehicle yaw in an earth hold, a point track, or camera lock with no pointing mode."""
        if not earth_fresh or not self._has_axis('yaw'):
            return False
        mode = self._pointer.mode
        if mode is Mode.FOLLOW:
            return st.get('follow_mode') == 'lock'
        return (mode in EARTH_MODES and mode is not Mode.SOFT_FOLLOW) or (mode is Mode.MAVLINK and self._sp_earth)

    def _status_flags(self, earth_fresh: bool, earth: bool) -> int:
        m = self.m
        flags = m.GIMBAL_DEVICE_FLAGS_ROLL_LOCK | m.GIMBAL_DEVICE_FLAGS_PITCH_LOCK
        # One frame flag only: QGC drops a status carrying both.
        if earth:
            flags |= m.GIMBAL_DEVICE_FLAGS_YAW_LOCK | m.GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME
        else:
            flags |= m.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME
        if earth_fresh and self._has_axis('yaw') and self._can_earth_yaw():
            flags |= m.GIMBAL_DEVICE_FLAGS_ACCEPTS_YAW_IN_EARTH_FRAME
        return flags

    def _state_failure(self, st: dict) -> int:
        """Failure flags of the camera's gimbal state; without one, the calibration hold of the last event."""
        m = self.m
        if 'gimbal_state' not in st:
            return m.GIMBAL_DEVICE_ERROR_FLAGS_CALIBRATION_RUNNING if time.monotonic() < self._calibrating_until else 0
        return {
            'not_holding': m.GIMBAL_DEVICE_ERROR_FLAGS_MOTOR_ERROR,
            'protection': m.GIMBAL_DEVICE_ERROR_FLAGS_MOTOR_ERROR,
            'repeating_setup': m.GIMBAL_DEVICE_ERROR_FLAGS_MOTOR_ERROR,
            'self_test': m.GIMBAL_DEVICE_ERROR_FLAGS_CALIBRATION_RUNNING,
            'calibrating': m.GIMBAL_DEVICE_ERROR_FLAGS_CALIBRATION_RUNNING,
            'settling': m.GIMBAL_DEVICE_ERROR_FLAGS_CALIBRATION_RUNNING,
            'boot_mode': m.GIMBAL_DEVICE_ERROR_FLAGS_SOFTWARE_ERROR,
            'no_attitude': m.GIMBAL_DEVICE_ERROR_FLAGS_COMMS_ERROR,
        }.get(str(st.get('gimbal_state') or ''), 0)

    def _check_faults(self, now: float) -> None:
        """One STATUSTEXT to the ground station at each onset of a gimbal fault."""
        if now < self._next_fault_check:
            return
        self._next_fault_check = now + FAULT_CHECK_S
        state = str(self._state().get('gimbal_state') or '')
        previous, self._gimbal_state = self._gimbal_state, state
        if state == previous or state not in FAULT_WORDS or self.gimbal_mav is None:
            return
        text = f'{self.custom_name or self._model()} gimbal {FAULT_WORDS[state]}'.encode()[:STATUSTEXT_LEN]
        self._send(self.gimbal_mav, self.m.MAVLink_statustext_message(self.m.MAV_SEVERITY_WARNING, text, 0, 0))

    def _send_attitude_status(self, now: float) -> None:
        m = self.m
        if self.gimbal_mav is None:
            return
        st = self._state()
        att = self._gimbal_attitude_now(st)
        failure = 0
        if att is None:
            silent = st.get('connected', False) and st.get('gimbal_state') != 'no_attitude'
            if silent or self._held is None:
                return
            if now - self._last_comms_tx < COMMS_ERROR_PERIOD_S:
                return
            self._last_comms_tx = now
            att = self._held
            failure |= m.GIMBAL_DEVICE_ERROR_FLAGS_COMMS_ERROR
            rates = (math.nan, math.nan, math.nan)
        else:
            self._held = att
            with self._lock:
                rates = self._rates
            if not self._has_feedback():
                rates = (math.nan, math.nan, math.nan)
        failure |= self._limit_flags(att, st)
        last_rx = self._last_manager_rx
        if now - (self._boot if last_rx is None else last_rx) > NO_MANAGER_S:
            failure |= m.GIMBAL_DEVICE_ERROR_FLAGS_NO_MANAGER
        failure |= self._state_failure(st)
        vatt = self.vehicle.attitude()
        fresh = vatt is not None and self.vehicle.attitude_fresh()
        delta_yaw = math.radians(pt.wrap180(vatt.yaw)) if fresh else math.nan
        delta_rate = math.nan
        if fresh:
            r = vatt.heading_rate
            delta_rate = math.radians(r) if math.isfinite(r) else math.nan
        earth = self._yaw_in_earth(fresh, st)
        yaw = pt.wrap180(vatt.yaw + att[0]) if earth else att[0]
        q = euler_to_quaternion(math.radians(att[2]), math.radians(att[1]), math.radians(yaw))
        self._send(self.gimbal_mav, m.MAVLink_gimbal_device_attitude_status_message(
            0, 0, self._ms(), self._status_flags(fresh, earth), q, rates[2], rates[1], rates[0], failure,
            delta_yaw, delta_rate, 0))

    def _cap_flags(self) -> int:
        """The axes, and the angles they lock or follow to unless the gimbal takes rates only."""
        m = self.m
        caps = 0
        angles = not self._rate_only()
        if self._supports_any('PTZ'):
            caps |= m.GIMBAL_DEVICE_CAP_FLAGS_HAS_NEUTRAL
        if self._has_roll_control():
            caps |= m.GIMBAL_DEVICE_CAP_FLAGS_HAS_ROLL_AXIS
            if angles:
                caps |= m.GIMBAL_DEVICE_CAP_FLAGS_HAS_ROLL_LOCK
        if self._has_axis('pitch'):
            caps |= m.GIMBAL_DEVICE_CAP_FLAGS_HAS_PITCH_AXIS
            if angles:
                caps |= m.GIMBAL_DEVICE_CAP_FLAGS_HAS_PITCH_LOCK
        if self._has_axis('yaw'):
            caps |= m.GIMBAL_DEVICE_CAP_FLAGS_HAS_YAW_AXIS
            if angles:
                caps |= m.GIMBAL_DEVICE_CAP_FLAGS_HAS_YAW_FOLLOW
            if self._can_earth_yaw():
                caps |= (m.GIMBAL_DEVICE_CAP_FLAGS_HAS_YAW_LOCK
                         | m.GIMBAL_DEVICE_CAP_FLAGS_SUPPORTS_YAW_IN_EARTH_FRAME)
        return caps

    def _gimbal_device_information(self):
        m = self.m
        st = self._state()
        lim = self._limits(st)
        mv = getattr(self.profile, 'mavlink', {}) or {}

        def rad(axis, i, default):
            if not self._has_axis(axis) or (axis == 'roll' and not self._has_roll_control()):
                return float('nan')
            v = (lim.get(f'{axis}_deg') or [-default, default])[i]
            return math.radians(float(v))
        firmware = st.get('gimbal_version') or st.get('firmware', '')
        return m.MAVLink_gimbal_device_information_message(
            self._ms(), str(mv.get('vendor', 'Skydroid')).encode()[:32],
            self._model().encode()[:32], self.custom_name.encode()[:32],
            _firmware_u32(firmware), _firmware_u32(st.get('hardware', '')), _uid_u64(st.get('uid')),
            self._cap_flags(), 0,
            rad('roll', 0, 45), rad('roll', 1, 45), rad('pitch', 0, 90), rad('pitch', 1, 90),
            rad('yaw', 0, 90), rad('yaw', 1, 90), 0)


def _roll_changed(last, roll: float) -> bool:
    return last is None or abs(roll - last) > SETPOINT_EPSILON
