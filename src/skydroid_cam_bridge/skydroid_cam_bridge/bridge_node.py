"""Node skydroid_cam_bridge is the ROS adapter over the bridge core, or runs every camera unit in this process."""

import math
import os
import signal
import socket
import sys
import threading
import time
from pathlib import Path

import rclpy
import rclpy.logging
import yaml
from rclpy.exceptions import InvalidHandle
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from .control_plane import ControlPlaneClient, encode, profile_from_wire, start_control_plane
from .headless import (NODE_NAME, FleetContext, adopt_pointer, any_ros, attach_mavlink, build_unit,
                       close_control_plane, config_refusal, config_store_module, fleet_configs, node_mavlink_config,
                       node_switches, read_fleet_file, register_streams, shutdown_units, start_unit, switches_off)
from .pointer import LOOP_HZ_MIN, CommandResult, Mode
from . import ros_naming
from .ros_camera import RosCamera, ros_enabled
from .ros_gimbal import RosGimbal
from .ros_naming import Names
from .vehicle_state import TF, VehicleState
from .video_manager import VideoManager, find_workspace_root, relay_port


def host_address():
    """IPv4 address of this host on its default route, the address relay URLs name; 127.0.0.1 without one."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        # A UDP connect selects the source address and sends nothing; 192.0.2.1 is a documentation address.
        s.connect(('192.0.2.1', 9))
        return s.getsockname()[0]
    except OSError:
        return '127.0.0.1'
    finally:
        s.close()


class ShutdownSafeLogger:
    """The node logger while the context is valid, then a logger outside /rosout."""

    def __init__(self, logger, context):
        self._logger = logger
        self._context = context
        # A logger under another name has no /rosout publisher, so nothing fails once SIGINT ends the context.
        self._fallback = rclpy.logging.get_logger(f'{logger.name}.shutdown')

    def _target(self):
        try:
            ok = self._context.ok()
        except Exception:
            ok = False
        return self._logger if ok else self._fallback

    def __getattr__(self, name):
        return getattr(self._target(), name)


def config_source(params):
    """The settings folder: config_dir, else the default folder."""
    value = params.get('config_dir')
    if value:
        return os.path.abspath(os.path.expanduser(str(value)))
    return str(config_store_module().config_root())


class HeadlessRequired(Exception):
    """No camera has ROS on: the process runs headless on its config, or exits when there is none."""

    def __init__(self, fleet):
        super().__init__(f'ros.enabled  off on every camera, config {fleet or "unknown"}')
        self.fleet = fleet


FOLDER_HELD = ('config  {root} refused - another process holds it. '
               'Stop that process or pass -p config_dir:=<config-dir>.')


class FolderHeld(Exception):
    """Another process holds the settings folder; the node drives none of its cameras."""


class BridgeNode(Node):

    def __init__(self, **kwargs):
        super().__init__(NODE_NAME, allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True, **kwargs)
        self._safe_logger = ShutdownSafeLogger(super().get_logger(), self.context)
        self.units = []
        self.video = None
        self.control_plane = None
        self._owner = None
        log = self.get_logger()
        overrides = self.flat_parameters()
        self.config_source = config_source(overrides)
        flat = self._read_config(self.config_source)
        self.switches = node_switches(flat)
        if not any_ros(flat):
            self.destroy_node()
            raise HeadlessRequired(self.config_source)
        self._owner = self._hold_folder()
        self.node_mavlink = node_mavlink_config(flat)
        # MAVLink keys are not ROS parameters; the MAVLink branch reads them from the camera files.
        self._undeclare('mavlink')
        configs = fleet_configs(flat, self.switches, log)
        if not configs:
            log.warning('cameras  none configured')
        self.video = self._make_video_manager()
        self.workspace_root = self._workspace_root()
        rate = float(flat.get('status_rate_hz', 1.0))
        for name, cfg in configs.items():
            try:
                self._add_camera(name, cfg, rate)
            except Exception as e:
                log.error(f'{name}  {e}')
        if self.video is not None:
            try:
                self.video.start()
            except Exception as e:
                log.error(f'video  {e}')
        self.control_plane = start_control_plane(FleetContext(self.units, self.config_source, self.video), flat, log)

    def _hold_folder(self):
        """The core's owner lock on the settings folder, held until shutdown; FolderHeld while another has it."""
        root = Path(self.config_source)
        owner = config_store_module().acquire_owner(root)
        if owner is None:
            text = FOLDER_HELD.format(root=root)
            self.get_logger().error(text)
            self.destroy_node()
            raise FolderHeld(text)
        return owner

    def _read_config(self, source):
        """Flat parameters of the config folder; none when it is unreadable."""
        try:
            return read_fleet_file(source)
        except Exception as e:
            self.get_logger().error(f'config  {source} unread, {config_refusal(e)}')
            return {'cameras': []}

    @property
    def calibrations_dir(self):
        return Path(self.config_source) / 'calibrations'

    def control(self, op, args):
        """Reply of one control plane op; ok false while the control plane is down."""
        server = self.control_plane
        if server is None:
            return {'ok': False, 'message': 'control plane  down. Check the skydroid_cam_bridge log for its error.'}
        return server.handle(op, args)

    def _workspace_root(self):
        try:
            return find_workspace_root()
        except Exception as e:
            self.get_logger().warning(f'workspace  {e}')
            return None

    def get_logger(self):
        safe = self.__dict__.get('_safe_logger')
        return safe if safe is not None else super().get_logger()

    def flat_parameters(self):
        """Every declared parameter as {dotted name: value}, unset values left out."""
        return {k: p.value for k, p in self.get_parameters_by_prefix('').items() if p.value is not None}

    def _make_video_manager(self):
        try:
            return VideoManager(self, find_workspace_root())
        except Exception as e:
            self.get_logger().error(f'video  {e}')
            return None

    def _add_camera(self, name, cfg, status_rate_hz):
        log = self.get_logger()
        logger = log.get_child(name)
        unit = build_unit(name, cfg, self.switches, logger, log)
        self.units.append(unit)
        if unit.switches.ros:
            self._add_gimbal_surface(unit)
        attach_mavlink(unit, self.node_mavlink, logger, log)
        if unit.switches.ros:
            self._add_camera_surface(unit, status_rate_hz)
            self._undeclare(f'{name}.mavlink')
        else:
            self._undeclare(name)
        start_unit(unit, log, status_rate_hz)
        register_streams(unit, self.video, log, self.workspace_root)
        off = switches_off(cfg, self.switches)
        if off:
            log.info(f'{name}  switches off: {", ".join(off)}')
        log.info(f'{name}  {unit.profile.model} {unit.ip}')
        return unit

    def _add_gimbal_surface(self, unit):
        try:
            # The unit's pointer thread drives the loop; the surface only feeds the TF pose.
            gimbal = RosGimbal(self, unit.name, unit.camera, unit.profile, vehicle=unit.tf_vehicle, cfg=unit.cfg,
                               pointer=unit.pointer, configure=self._configure(unit.name),
                               calibrations_dir=self.calibrations_dir, names=self._names(unit))
        except Exception as e:
            self.get_logger().error(f'{unit.name}.ros_gimbal  {e}')
            return
        unit.surfaces['ros_gimbal'] = gimbal
        adopt_pointer(unit, gimbal.pointer, self.get_logger(), False)

    def _add_camera_surface(self, unit, status_rate_hz):
        try:
            ros_cam = RosCamera(self, unit.name, unit.camera, unit.profile, cfg=unit.cfg,
                                vehicle_state=unit.tf_vehicle, pointer=unit.pointer, ai=unit.ai,
                                control=self.control, workspace_root=self.workspace_root,
                                relay_url=self._relay_url(unit.name), calibrations_dir=self.calibrations_dir,
                                names=self._names(unit))
        except Exception as e:
            self.get_logger().error(f'{unit.name}.ros_camera  {e}')
            return
        unit.surfaces['ros_camera'] = ros_cam
        if status_rate_hz > 0.0:
            self.create_timer(1.0 / status_rate_hz, ros_cam.publish_status,
                              callback_group=getattr(ros_cam, 'status_group', None))

    @staticmethod
    def _names(unit):
        # The parameter file of the launch path keys every camera parameter by the camera name.
        return Names(unit.cfg, unit.name, unit.profile, param_prefix=unit.name)

    def _configure(self, name):
        """configure(key, value) of a pointer key the ROS surface sets: the core writes it to the camera file."""
        def configure(key, value):
            reply = self.control('configure', {'camera': name, 'key': key, 'value': value})
            if isinstance(reply, dict) and reply.get('ok') is False:
                return str(reply.get('message') or 'refused')
            return ''
        return configure

    def _relay_url(self, name):
        """relay_url(stream) of camera name on the video manager's relay, at the host address."""
        video = self.video
        fn = getattr(video, 'relay_url', None)
        if not callable(fn):
            return None
        host = host_address()
        return lambda stream: fn(name, stream, host)

    def _undeclare(self, prefix):
        """Removes every parameter under prefix, file values included: a camera with ROS off, or a MAVLink key."""
        for key in list(self.get_parameters_by_prefix(prefix)):
            try:
                self.undeclare_parameter(f'{prefix}.{key}')
            except Exception as e:
                self.get_logger().warning(f'{prefix}.{key}  {e}')

    def shutdown(self):
        """Stops the control plane, then every unit and the video manager in shutdown_units order."""
        server, self.control_plane = self.control_plane, None
        # Closed first: no web action reaches a camera that is stopping.
        close_control_plane(server, self.get_logger())
        units, self.units = self.units, []
        video, self.video = self.video, None
        shutdown_units(units, self.get_logger(), video)
        owner, self._owner = self._owner, None
        if owner is not None:
            owner.release()


def _ros_args(argv):
    """Tokens after --ros-args up to the closing --, over every --ros-args group."""
    out, inside = [], False
    for tok in argv:
        if tok == '--ros-args':
            inside = True
        elif tok == '--' and inside:
            inside = False
        elif inside:
            out.append(tok)
    return out


def ros_switch(argv):
    """(a camera has ROS on, settings folder): config_dir of a params file or a -p argument, else the default."""
    args = _ros_args(argv)
    config_dir = None
    for opt, value in zip(args, args[1:]):
        if opt == '--params-file':
            try:
                config_dir = read_fleet_file(value).get('config_dir') or config_dir
            except (OSError, ValueError, yaml.YAMLError):
                continue
        elif opt in ('-p', '--param'):
            key, _, text = value.partition(':=')
            if key == 'config_dir' and text:
                config_dir = text
    source = config_source({'config_dir': config_dir})
    try:
        return any_ros(read_fleet_file(source)), source
    except Exception:
        return True, source


def exec_headless(folder):
    """Replaces the process by the headless entry point on a config folder; the PID and signals stay."""
    print(f'ros.enabled  off on every camera, running headless --config-dir {folder}', file=sys.stderr, flush=True)
    sys.stdout.flush()
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in (root, os.environ.get('PYTHONPATH', '')) if p))
    os.execve(sys.executable, [sys.executable, '-m', f'{__package__}.headless', '--config-dir', folder], env)


NO_FLEET = 'ros.enabled  off on every camera and no config folder. Pass -p config_dir:=<dir>.'


def run_headless_or_exit(fleet):
    """No ROS node runs while no camera has ROS on: the headless process on its config folder, else exit status 2."""
    if fleet:
        exec_headless(fleet)
    print(NO_FLEET, file=sys.stderr, flush=True)
    raise SystemExit(2)


def main(args=None):
    try:
        ros, fleet = ros_switch(sys.argv[1:] if args is None else list(args))
    except ValueError as e:
        print(f'ros.enabled  {e}', file=sys.stderr, flush=True)
        ros, fleet = True, None
    if not ros:
        run_headless_or_exit(fleet)
    rclpy.init(args=args)
    try:
        node = BridgeNode()
    except HeadlessRequired as e:
        rclpy.shutdown()
        run_headless_or_exit(e.fleet)
    except FolderHeld:
        rclpy.shutdown()
        raise SystemExit(1)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl-C here would skip node.shutdown and leave the relay and video processes running.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        executor.shutdown()
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


# The ROS adapter runs the node and its surfaces over remote handles of the core, reached through the control socket.

TOPICS = ('att', 'st', 'ev', 'ai', 'ptr', 'mode', 'vid', 'cfg')
STATUS_PERIOD_S = 1.0
FAST_RETRY_S = 1.0


def ros_on(entry):
    """True unless the camera block switches ros.enabled off."""
    return ros_enabled((entry or {}).get('cfg'))


def _payload(line):
    data = line.get('data', line.get('payload'))
    return data if isinstance(data, dict) else {}


def _result(reply, what):
    """CommandResult of a pointer reply {success, message, applied_yaw_deg, ...}."""
    if not isinstance(reply, dict):
        return CommandResult(bool(reply), '' if reply else f'{what}  no reply from the core')
    nan = math.nan
    res = CommandResult(bool(reply.get('success')), str(reply.get('message') or ''))
    for f in ('applied_yaw_deg', 'applied_pitch_deg'):
        v = reply.get(f)
        setattr(res, f, float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else nan)
    res.clamped = bool(reply.get('clamped'))
    return res


class FastLine:
    """Connection for noreply requests (vehicle_feed); reconnects on the next send after a failure."""

    def __init__(self, path):
        self.path = path
        self._sock = None
        self._lock = threading.Lock()
        self._retry_at = 0.0

    def send(self, message):
        with self._lock:
            now = time.monotonic()
            if self._sock is None:
                if now < self._retry_at:
                    return False
                try:
                    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                    sock.settimeout(0.5)
                    sock.connect(self.path)
                except OSError:
                    self._retry_at = now + FAST_RETRY_S
                    return False
                self._sock = sock
            try:
                self._sock.sendall(encode(message))
                return True
            except OSError:
                self._sock.close()
                self._sock = None
                self._retry_at = now + FAST_RETRY_S
                return False

    def close(self):
        with self._lock:
            if self._sock is not None:
                self._sock.close()
                self._sock = None


class RemoteCamera:
    """Camera handle of the core: state from st, attitude from att, events from ev, calls as camera actions."""

    def __init__(self, client, name, entry):
        self._client = client
        self.name = name
        self.profile = profile_from_wire(entry.get('profile'))
        self.cfg = entry.get('cfg') or {}
        self._state = dict(entry.get('state') or {})
        self._stream_urls = dict(entry.get('stream_urls') or {})
        self.recording = dict(self.cfg.get('recording') or {}) if isinstance(self.cfg.get('recording'), dict) else {}
        self._att_cbs = []
        self._event_cbs = []

    @property
    def state(self):
        return dict(self._state)

    @property
    def ip(self):
        return str(self._state.get('ip') or self.cfg.get('ip') or '')

    @property
    def stream_urls(self):
        return dict(self._stream_urls)

    def on_attitude(self, cb):
        self._att_cbs.append(cb)

    def on_event(self, cb):
        self._event_cbs.append(cb)

    def take_state(self, data):
        state = data.get('state') if isinstance(data.get('state'), dict) else data
        self._state = dict(state)
        urls = data.get('stream_urls')
        if isinstance(urls, dict):
            self._stream_urls = dict(urls)

    def take_attitude(self, data):
        try:
            args = (float(data['yaw']), float(data['pitch']), float(data.get('roll', 0.0)),
                    float(data.get('stamp', time.monotonic())))
        except (KeyError, TypeError, ValueError):
            return
        for cb in list(self._att_cbs):
            cb(*args)

    def take_event(self, data):
        name = data.get('name') or data.get('event')
        payload = data.get('payload')
        self._fold_event(name, payload)
        for cb in list(self._event_cbs):
            cb(name, payload)

    def _fold_event(self, name, payload):
        """Folds an announced settings or recording change into the state; the next state line confirms it."""
        if not isinstance(payload, dict):
            return
        state = dict(self._state)
        if name == 'settings':
            state['settings'] = {**(state.get('settings') or {}), **payload}
        elif name == 'record':
            if 'recording' in payload:
                state['recording'] = payload['recording']
            if isinstance(payload.get('targets'), dict):
                state['recording_targets'] = dict(payload['targets'])
        else:
            return
        self._state = state

    def __getattr__(self, attr):
        if attr.startswith('_'):
            raise AttributeError(attr)
        client, name = self._client, self.name

        def call(*args, **kwargs):
            return client.invoke(name, 'camera', attr, list(args), kwargs)
        call.__name__ = attr
        return call


class RemotePointer:
    """Pointer handle of the core: mode and state from the ptr and mode topics, commands as pointer actions.

    The core sets the command source from the session; the track point arrives in each vehicle_feed line.
    """

    def __init__(self, client, name, facts):
        self._client = client
        self.name = name
        try:
            self._mode = Mode((facts or {}).get('mode_name') or Mode.FOLLOW.value)
        except ValueError:
            self._mode = Mode.FOLLOW
        self._source = str((facts or {}).get('source') or '')
        self._code = 0
        self._locate = None
        hz = (facts or {}).get('loop_hz')
        self._period = 1.0 / max(float(hz), LOOP_HZ_MIN) if isinstance(hz, (int, float)) and hz > 0 else \
            1.0 / LOOP_HZ_MIN
        self._state_cbs = []

    @property
    def mode(self):
        return self._mode

    @property
    def mode_code(self):
        return self._code

    def loop_period_s(self):
        return self._period

    def on_state(self, cb):
        self._state_cbs.append(cb)

    def take_state(self, data):
        if isinstance(data.get('mode'), int):
            self._code = data['mode']
        for cb in list(self._state_cbs):
            cb(dict(data))

    def take_mode(self, data):
        try:
            self._mode = Mode(data.get('mode_name') or data.get('mode'))
        except ValueError:
            return
        self._source = str(data.get('source') or '')
        if isinstance(data.get('code'), int):
            self._code = data['code']

    def _act(self, method, *args, what=''):
        try:
            reply = self._client.invoke(self.name, 'pointer', method, list(args), {})
        except Exception as e:
            return CommandResult(False, f'{what or method}  {e}')
        return _result(reply, what or method)

    def command_rate(self, yaw_dps, pitch_dps, source='ros'):
        return self._act('command_rate', yaw_dps, pitch_dps, what='gimbal/rate_cmd')

    def command_angle(self, yaw_deg, pitch_deg, frame='vehicle', slew_dps=None, source='ros'):
        return self._act('command_angle', yaw_deg, pitch_deg, frame, slew_dps, what='gimbal/angle')

    def hold_heading(self, on, source='ros'):
        return self._act('hold_heading', bool(on), what='gimbal/hold_heading')

    def release(self, source=None):
        return self._act('release', what='gimbal/release')

    def stop(self, source='ros'):
        return self._act('stop', what='gimbal/stop')

    def track_target(self, locate, source='ros'):
        self._locate = locate
        res = self._act('track_target', what='gimbal/track')
        if res.success:
            self._mode = Mode.TRACK
        return res

    def holds(self, locate):
        return self._mode is Mode.TRACK and self._locate is locate

    def claim_track(self, locate):
        """Makes the track the core runs for ROS the track of locate; False while the core runs none."""
        if self._mode is not Mode.TRACK or self._source != 'ros':
            return False
        self._locate = locate
        return True

    def end_track(self, locate):
        if not self.holds(locate):
            return False
        self._locate = None
        return self._act('end_track', what='gimbal/track').success


class RemoteAi:
    """AI channel handle of the core; results arrive on the ai topic."""

    def __init__(self, client, name):
        self._client = client
        self.name = name
        self.on_track_result = None
        self.on_targets = None
        self.on_landing = None

    def zoom_ratio(self, *args):
        return self._client.invoke(self.name, 'ai', 'zoom_ratio', list(args), {})

    def take(self, data):
        """One ai line: a target list, a precise landing result, else a tracking result."""
        if 'targets' in data:
            cb = self.on_targets
            if callable(cb):
                cb(data['targets'])
        elif 'landing' in data:
            cb = self.on_landing
            if callable(cb):
                cb(data['landing'])
        else:
            cb = self.on_track_result
            if callable(cb):
                cb(data)


def adapter_video(node, log):
    """The adapter's video manager: each ROS image output reads its stream from the core's relay; None on error."""
    try:
        return VideoManager(node, find_workspace_root(), relay_source=f'127.0.0.1:{relay_port()}')
    except Exception as e:
        log.error(f'video  {e}')
        return None


class _CameraSurfaces:
    def __init__(self, camera, pointer, ai, vehicle, gimbal, ros_cam, timer, names):
        self.camera = camera
        self.pointer = pointer
        self.ai = ai
        self.vehicle = vehicle
        self.gimbal = gimbal
        self.ros_cam = ros_cam
        self.timer = timer
        self.names = names


def clash_line(name, names, built):
    """The refusal line of camera name whose namespace or ROS names an active camera of built {name: Names} holds, or
    whose published frames or parameter prefix a camera of built holds; '' when none does."""
    frames = names.published_frames()
    for other, theirs in built.items():
        if other == name or theirs is None:
            continue
        c = ros_naming.clash(names, theirs)
        if c is not None:
            condition, field = ros_naming.clash_condition(names, other, c)
            return f'{name}.ros  refused - {condition}. Set another {field} in the ROS section of {name}.'
        held = set(theirs.published_frames().values())
        key = next((k for k, f in frames.items() if f in held), None)
        if key is not None:
            return (f'{name}.ros  refused - {key} {frames[key]} used by {other}. '
                    f'Set another frame in the ROS section of {name}.')
        if names.param_prefix == theirs.param_prefix:
            return (f'{name}.ros  refused - parameter prefix {names.param_prefix} used by {other}. '
                    f'Set another prefix in the ROS section of {name}.')
    return ''


class RosAdapter:
    """ROS adapter of the core: one node while a camera has ROS on, none otherwise."""

    def __init__(self, description, session, log, client=None):
        self.log = log
        self.session = session
        self.client = client or ControlPlaneClient(getattr(session, 'path', None))
        self.fast = FastLine(self.client.path)
        self.context = None
        self.node = None
        self.executor = None
        self._thread = None
        self.video = None
        self._video_started = False
        self.cameras = {}
        self._refused = {}
        self._lock = threading.RLock()
        self._line_warned = {}
        self._attach(session)
        self.build(description)

    def _attach(self, session):
        self.session = session
        session.on_line = self._on_line
        session.send({'op': 'subscribe', 'args': {'topics': list(TOPICS)}})

    @staticmethod
    def _entries(description):
        cams = description.get('cameras') if isinstance(description, dict) else None
        return {str(n): e for n, e in (cams or {}).items() if isinstance(e, dict) and ros_on(e)}

    def build(self, description, held=None):
        """Builds the surfaces of every camera with ROS on; the node exists only while one does.

        held maps a rebuilt camera to the gimbal/track target its removed surface held.
        """
        with self._lock:
            entries = self._entries(description)
            for name in [n for n in self.cameras if n not in entries]:
                self._remove(name)
            if entries and self.node is None:
                self._start_node()
            for name, entry in entries.items():
                if name not in self.cameras:
                    self._add(name, entry, (held or {}).get(name))
            if self.video is not None and not self._video_started:
                # Started after the first cameras, so the stray sweep includes their streams.
                self._video_started = True
                try:
                    self.video.start()
                except Exception as e:
                    self.log.error(f'video  {e}')
            if not self.cameras and self.node is not None:
                self._stop_node()

    def _start_node(self):
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = Node(NODE_NAME, context=self.context)
        self.executor = MultiThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.video = adapter_video(self.node, self.log)
        self._video_started = False
        self._thread = threading.Thread(target=self._spin, name='ros-adapter', daemon=True)
        self._thread.start()
        self.log.info(f'{NODE_NAME}  node up, domain {os.environ.get("ROS_DOMAIN_ID", "0")}')

    def _spin(self):
        executor, context = self.executor, self.context
        while self.executor is executor and context.ok():
            try:
                executor.spin_once()
            except InvalidHandle:
                # An entity _remove destroyed while the executor built its wait set; the next wait leaves it out.
                pass
            except ExternalShutdownException:
                return
            except Exception as e:
                self.log.error(f'{NODE_NAME}  executor stopped, {e!r}. Run skydroidctl ros restart.')
                return

    def _stop_node(self):
        video, self.video = self.video, None
        if video is not None:
            try:
                video.shutdown()
            except Exception as e:
                self.log.warning(f'video  shutdown {e}')
        executor, self.executor = self.executor, None
        node, self.node = self.node, None
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        if node is not None:
            node.destroy_node()
        context, self.context = self.context, None
        if context is not None and context.ok():
            rclpy.shutdown(context=context)
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=2.0)

    def _configure(self, name):
        def configure(key, value):
            try:
                self.client.call('configure', {'camera': name, 'key': key, 'value': value})
            except Exception as e:
                return str(e)
            return ''
        return configure

    def _feed(self, name):
        def feed(xyz, q, age_s, track):
            sample = {'stamp': time.monotonic(), 'track': list(track) if track is not None else None}
            if xyz is not None:
                sample.update(xyz=list(xyz), q=list(q), age_s=float(age_s))
            self.fast.send({'op': 'vehicle_feed', 'noreply': True,
                            'args': {'camera': name, 'branch': 'tf', 'samples': [sample]}})
        return feed

    def _control(self, op, args):
        try:
            return {'ok': True, 'result': self.client.call(op, args)}
        except Exception as e:
            return {'ok': False, 'message': str(e) or type(e).__name__,
                    'error': [c.__name__ for c in type(e).__mro__]}

    def _relay(self, entry):
        relay = entry.get('relay') if isinstance(entry.get('relay'), dict) else {}
        return lambda stream: str(relay.get(stream) or '')

    def _add(self, name, entry, look=None):
        camera = RemoteCamera(self.client, name, entry)
        cfg = camera.cfg
        names = Names(cfg, name, camera.profile)
        # A camera whose names another camera already serves gets no surfaces; the line repeats only when it changes.
        why = clash_line(name, names, {n: s.names for n, s in self.cameras.items()})
        if why:
            if self._refused.get(name) != why:
                self._refused[name] = why
                self.log.error(why)
            return
        self._refused.pop(name, None)
        pointer = RemotePointer(self.client, name, entry.get('pointer'))
        ai = RemoteAi(self.client, name) if (entry.get('members') or {}).get('ai') or entry.get('ai') else None
        vehicle = VehicleState(TF)
        gimbal = ros_cam = timer = None
        try:
            gimbal = RosGimbal(self.node, name, camera, camera.profile, vehicle=vehicle, cfg=cfg, pointer=pointer,
                               configure=self._configure(name), vehicle_feed=self._feed(name), names=names)
            # A track the core pointer still runs for ROS stays with this surface, on the target look.
            gimbal.carry_track(look)
            ros_cam = RosCamera(self.node, name, camera, camera.profile, cfg, vehicle_state=vehicle, pointer=pointer,
                                ai=ai, control=self._control, relay_url=self._relay(entry), names=names)
            ros_cam.start()
            timer = self.node.create_timer(STATUS_PERIOD_S, ros_cam.publish_status,
                                           callback_group=getattr(ros_cam, 'status_group', None))
        except Exception as e:
            self.log.error(f'{name}  surfaces not built, {e}')
        self.cameras[name] = _CameraSurfaces(camera, pointer, ai, vehicle, gimbal, ros_cam, timer, names)
        self._add_video(name, camera, cfg, names)
        if timer is not None:
            self.log.info(f'{name}  ROS surfaces up')

    def _add_video(self, name, camera, cfg, names):
        """The image outputs of every stream with one on, read from the core's relay."""
        if self.video is None:
            return
        try:
            self.video.add_camera(name, camera.profile, camera.ip, video=cfg.get('video'),
                                  settings=lambda c=camera: (c.state.get('settings') or {}),
                                  state=lambda c=camera: c.state, ros=True, names=names)
        except Exception as e:
            self.log.error(f'{name}.video  {e}')

    def _remove(self, name):
        s = self.cameras.pop(name, None)
        if s is None:
            return
        if self.video is not None:
            try:
                self.video.remove_camera(name)
            except Exception as e:
                self.log.warning(f'{name}  video stop {e}')
        for part in (s.gimbal, s.ros_cam):
            stop = getattr(part, 'stop', None)
            if callable(stop):
                try:
                    stop()
                except Exception as e:
                    self.log.warning(f'{name}  stop {e}')
        if s.timer is not None and self.node is not None:
            self.node.destroy_timer(s.timer)
        if self.node is not None:
            # The names the camera created, exactly: a camera with every name off may share names with another.
            own = set(s.names.active().values())
            for kind in ('publishers', 'subscriptions', 'services', 'clients'):
                for ent in list(getattr(self.node, kind, ())):
                    topic = getattr(ent, 'topic_name', None) or getattr(ent, 'srv_name', None) or ''
                    if topic in own:
                        getattr(self.node, f'destroy_{kind[:-1]}')(ent)
            head = f'{s.names.param_prefix}.'
            for pname in list(self.node._parameters):
                if pname.startswith(head):
                    self.node.undeclare_parameter(pname)

    def _on_line(self, line):
        if not isinstance(line, dict):
            return
        topic = line.get('topic')
        data = _payload(line)
        name = str(line.get('camera') or data.get('camera') or '')
        if topic == 'cfg':
            self._on_cfg(data)
            return
        s = self.cameras.get(name)
        if s is None:
            return
        try:
            if topic == 'att':
                s.camera.take_attitude(data)
            elif topic == 'st':
                s.camera.take_state(data)
            elif topic == 'ev':
                s.camera.take_event(data)
            elif topic == 'ai' and s.ai is not None:
                s.ai.take(data)
            elif topic == 'ptr':
                s.pointer.take_state(data)
            elif topic == 'mode':
                s.pointer.take_mode(data)
        except Exception as e:
            key = (name, topic, type(e))
            now = time.monotonic()
            if now - self._line_warned.get(key, -math.inf) >= 5.0:
                self._line_warned[key] = now
                self.log.warning(f'{name}  {topic} line {e}')

    def _on_cfg(self, data):
        # A router route reaches the MAVLink adapter only; a written setting reaches the pages only.
        if data.get('kind') in ('route', 'written'):
            return
        rebuild = data.get('rebuild') or data.get('cameras_to_rebuild') or []
        try:
            description = {'cameras': (self.client.call('cameras') or {}).get('cameras') or {}}
        except Exception as e:
            self.log.warning(f'cfg  cameras read failed, {e}')
            return
        with self._lock:
            held = {}
            for name in map(str, rebuild):
                gimbal = getattr(self.cameras.get(name), 'gimbal', None)
                if gimbal is not None:
                    held[name] = gimbal.held_target()
                self._remove(name)
            self.build(description, held)

    def resync(self, description, session):
        """A new core instance: take its pointer modes, subscribe again and rebuild what changed; no track resumes."""
        with self._lock:
            entries = self._entries(description)
            # Before the subscribe, so no newer mode line is overwritten; the next gimbal/track point starts a track.
            for name, s in self.cameras.items():
                facts = (entries.get(name) or {}).get('pointer') or {}
                s.pointer.take_mode({'mode_name': facts.get('mode_name') or Mode.FOLLOW.value,
                                     'source': facts.get('source')})
        self._attach(session)
        self.client.invalidate()
        with self._lock:
            self.build(description)

    def close(self):
        with self._lock:
            for name in list(self.cameras):
                self._remove(name)
            self._stop_node()
        self.fast.close()
        self.client.close()


def build_adapter(description, session, log):
    """Entry of the ROS adapter service: the surfaces of every camera with ROS on, over the core's session."""
    return RosAdapter(description, session, log)
