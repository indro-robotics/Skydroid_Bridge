"""This module serves the gimbal ROS surface of a camera under its namespace; degrees, REP 103 signs."""

import math
import threading
import time

import yaml
from geometry_msgs.msg import PointStamped, QuaternionStamped, Vector3, Vector3Stamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_policy_name_from_kind
from rclpy.qos_event import SubscriptionEventCallbacks
from rclpy.time import Time
from skydroid_msgs.action import PointGimbal
from skydroid_msgs.msg import GimbalAngleCmd, GimbalInfo, GimbalState, PointingState
from skydroid_msgs.srv import GimbalCalibrate, GimbalTrim, MoveGimbalRelative, SetGimbalAngle, SetMount
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from . import calibration as cal
from . import pointing as pt
from .camera import PITCH_RATE_ONLY, answer_text
from .pointer import CommandResult, Pointer
from .ros_camera import NAN, _f, _refusal_text, _refused, _unlinked, _unsupported, ros_enabled
from .ros_naming import (INVERTED, NOSE, PARENT_FRAME, STANDARD, Names, calibration_streams, capabilities,
                         gimbal_features, parent_frame_of, profile_mount_modes)
from .ros_tf import FRAME_SWITCHES, RosTf, _finite, calibration_path, camera_orientations, enu_yaw_deg, flu_deg

PTZ_FOLLOW = ('follow', 'lock', 'follow_lock_toggle')
# gimbal/ptz names that have their own service: the mount and the calibration.
PTZ_ELSEWHERE = {'hoist': 'gimbal/set_mount', 'hoisted': 'gimbal/set_mount', 'inverted': 'gimbal/set_mount',
                 'calibrate': 'gimbal/calibrate', 'calibrate_horizontal': 'gimbal/calibrate',
                 'calibrate_vertical': 'gimbal/calibrate'}
PTZ_WORDS = {'gimbal/set_mount': 'mount names', 'gimbal/calibrate': 'calibration names'}
CALIBRATE_KINDS = {GimbalCalibrate.Request.CALIBRATE: 'calibrate', GimbalCalibrate.Request.HORIZONTAL: 'horizontal',
                   GimbalCalibrate.Request.VERTICAL: 'vertical'}
TRIM_AXES = {GimbalTrim.Request.AXIS_X: 'x', GimbalTrim.Request.AXIS_Y: 'y', GimbalTrim.Request.AXIS_Z: 'z'}
MOUNT_REQUESTS = {SetMount.Request.STANDARD: STANDARD, SetMount.Request.INVERTED: INVERTED,
                  SetMount.Request.NOSE: NOSE}
MOUNT_CODES = {mode: code for code, mode in MOUNT_REQUESTS.items()}
MOUNT_CONSTANTS = {STANDARD: 'STANDARD', INVERTED: 'INVERTED', NOSE: 'NOSE'}
# gimbal.mount and the camera file spell the standard install hoisted, as camera.set_mount takes it.
MOUNT_PARAMS = {STANDARD: 'hoisted', INVERTED: 'inverted', NOSE: 'nose'}
DEFAULT_RATE_UNIT_DPS = 0.5
DEFAULT_SPEED_MAX = 127
# GimbalState reports at_limit within this margin of a mechanical limit.
AT_LIMIT_DEG = 1.0
INSTALL_ANGLE_POLL_S = 1.0
POINT_TIMEOUT_S = 10.0
POINT_TOLERANCE_DEG = 1.0
POINT_POLL_S = 0.05
THROTTLE_S = 2.0
SLEW_DPS = 8.0
# Gimbal conditions the core's gimbal watch reports, as GimbalState CONDITION_* codes.
CONDITIONS = {'holding': GimbalState.CONDITION_HOLDING, 'not_holding': GimbalState.CONDITION_NOT_HOLDING,
              'protection': GimbalState.CONDITION_PROTECTION,
              'repeating_setup': GimbalState.CONDITION_REPEATING_SETUP,
              'no_attitude': GimbalState.CONDITION_NO_ATTITUDE, 'settling': GimbalState.CONDITION_SETTLING,
              'calibrating': GimbalState.CONDITION_CALIBRATING, 'self_test': GimbalState.CONDITION_SELF_TEST,
              'limit_warning': GimbalState.CONDITION_LIMIT_WARNING, 'boot_mode': GimbalState.CONDITION_BOOT_MODE}

LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Volatile: a point published before this subscription matched its publisher never arrives, latched or not.
TRACK_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE)


def _opt(v):
    return float(v) if _finite(v) else None


def camera_refusal(e):
    """True for an exception whose text the camera writes as a reply: a refusal, a link fault, a bad value."""
    return isinstance(e, ValueError) or any(c.__name__ in ('UnsupportedError', 'TransportError')
                                            for c in type(e).__mro__)


def rate_only_refusal(model):
    """The core's refusal of an angle setpoint from 'refused -' on, its subject left to the ROS name."""
    return 'refused - ' + PITCH_RATE_ONLY.format(model=model).partition(' refused - ')[2]


def rate_unit(profile):
    unit = getattr(profile, 'rate_unit_dps', None)
    return float(unit) if _finite(unit) and unit > 0 else DEFAULT_RATE_UNIT_DPS


def _num(lo=None, hi=None, lo_open=False):
    def check(v):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError('not a finite number')
        v = float(v)
        if lo is not None and (v < lo or (lo_open and v == lo)):
            raise ValueError(f'below {"or at " if lo_open else ""}{lo:g}')
        if hi is not None and v > hi:
            raise ValueError(f'above {hi:g}')
        return v
    return check


def _bool(v):
    if not isinstance(v, bool):
        raise ValueError('not a bool')
    return v


def _text(nonempty=False):
    def check(v):
        if not isinstance(v, str):
            raise ValueError('not a string')
        if nonempty and not v:
            raise ValueError('empty')
        return v
    return check


def parameter_table(profile):
    """(key, default, check, way out, read only) for every gimbal parameter under <name>."""
    return [
        ('gimbal.track.min_horiz_m', 2.0, _num(0.0), 'Send a number of metres >= 0.', False),
        ('tf.base_frame', 'base_link', _text(), 'Set it on the configuration page.', True),
        ('tf.parent_frame', PARENT_FRAME, lambda v: parent_frame_of(_text()(v)),
         'Set it on the configuration page.', True),
        ('tf.child_frame', '', _text(), 'Set it on the configuration page.', True),
        ('tf.frames.child', True, _bool, 'Set it on the configuration page.', True),
        ('tf.frames.optical', True, _bool, 'Set it on the configuration page.', True),
        ('tf.frames.rangefinder', True, _bool, 'Set it on the configuration page.', True),
        ('tf.world_frame', 'odom', _text(True), 'Set it on the configuration page.', True),
        ('tf.max_age_s', 0.3, _num(0.0, lo_open=True), 'Set it on the configuration page.', True),
    ]


# Pointer keys set from ROS reach the pointer and the camera file, as a web UI write does.
POINTER_ATTRS = {'gimbal.track.min_horiz_m': 'track_min_horiz_m'}
# Camera-view keys of the camera file a pointer of this surface takes, as the core applies them to its pointer.
FLEET_POINTER_KEYS = {'gimbal.slew_dps': 'slew_dps',
                      'gimbal.rate_zoom_scaled': 'rate_zoom_scaled', 'gimbal.rate_cmd_timeout_s': 'rate_cmd_timeout_s',
                      'gimbal.follow.time_constant_s': 'follow_time_constant_s',
                      'gimbal.follow.deadband_deg': 'follow_deadband_deg', 'state.position_hold_s': 'position_hold_s'}


def _cfg_value(cfg, key):
    node = cfg
    for part in key.split('.'):
        if not isinstance(node, dict) or part not in node:
            return None
        node = node[part]
    return node


class RosGimbal:
    """Gimbal topics, services, action, parameters and TF for one camera; ros.enabled off builds nothing."""

    def __init__(self, node, name, camera, profile, vehicle=None, cfg=None, pointer=None, tf_listen=True,
                 configure=None, vehicle_feed=None, calibrations_dir=None, names=None):
        """vehicle is the TF vehicle state fed on every tick; pointer None runs a pointer of this surface.

        configure(key, value) writes a pointer key to the camera file and returns '' or the refusal;
        vehicle_feed(xyz, q, age_s, track) carries the TF pose and the track point to a pointer in another process;
        names is the camera's ros_naming.Names, else built from cfg.
        """
        cfg = cfg or {}
        self.enabled = ros_enabled(cfg)
        self.node = node
        self.name = name
        self.camera = camera
        self.profile = profile
        self.vehicle = vehicle
        self.pointer = pointer
        self.tf = None
        self.names = names if names is not None else Names(cfg, name, profile)
        self.ns = self.names.namespace
        self._own_pointer = False
        self._configure = configure
        self._vehicle_feed = vehicle_feed
        self._loop_timer = None
        self._loop_owner = node
        self._action = None
        if not self.enabled:
            return
        self._log = node.get_logger().get_child(name)
        self._caps = capabilities(profile)
        self._features = gimbal_features(profile)
        self._has_yaw = 'yaw' in profile.axes
        self._rate_only = self._features['setpoint_refused']
        self._lock = threading.Lock()
        self._warned = {}
        self._att = None
        self._prev_att = None
        self._point_state = {}
        # Gimbal commands this surface sent with success; a point goal ends when a newer one goes out.
        self._cmd_seq = 0
        self._param_busy = threading.local()
        self._angle_polled = -math.inf
        self._angle_shown = NAN
        self._calibrations_dir = calibrations_dir
        # stream -> (file stamp, stored image orientation or None) of the stream's calibration file.
        self._stored = {}
        # The gimbal/track target as received; _locate_fn is one bound method, compared by identity.
        self._look = None
        self._locate_fn = self._locate
        self._slew_dps = _cfg_value(cfg, 'gimbal.slew_dps')
        self._slew_dps = float(self._slew_dps) if _finite(self._slew_dps) and self._slew_dps > 0 else SLEW_DPS
        self._limits_shown = self._limits(self._state())

        if self.pointer is None:
            self.pointer = Pointer(camera.gimbal_port(), {'ros': vehicle}, logger=None)
            self.pointer.apply_profile(profile)
            self._own_pointer = True
            for key, attr in FLEET_POINTER_KEYS.items():
                value = _cfg_value(cfg, key)
                if isinstance(value, bool) == isinstance(getattr(self.pointer, attr), bool) and (
                        isinstance(value, bool) or _finite(value)):
                    setattr(self.pointer, attr, value)

        self._table = {key: (default, check, way, ro) for key, default, check, way, ro in parameter_table(profile)}
        self._absent = {key for key in self._table if key.startswith('gimbal.track.') and not self._has('track')}
        self.params = {}
        self._declare(cfg)

        self._loop_group = MutuallyExclusiveCallbackGroup()
        self._cmd_group = MutuallyExclusiveCallbackGroup()
        self._srv_group = MutuallyExclusiveCallbackGroup()
        self._action_group = MutuallyExclusiveCallbackGroup()

        p = self.params
        self.tf = RosTf(node, name, profile, base_frame=p['tf.base_frame'], parent_frame=p['tf.parent_frame'],
                        child_frame=p['tf.child_frame'], world_frame=p['tf.world_frame'],
                        max_age_s=p['tf.max_age_s'], mount=self._fleet_mount(cfg), listen=tf_listen,
                        frames={f: p[f'tf.frames.{f}'] for f in FRAME_SWITCHES},
                        optical_frames={s: self.names.optical_frame(s) for s in self.names.streams},
                        rangefinder_frame=self.names.rangefinder_frame)
        for key in self._table:
            if key not in self._absent:
                self._apply(key, p[key])

        t = self._topic
        on = self.names.on

        def has(feature, rel):
            return self._has(feature) and on(rel)

        def pub(msg_type, rel, qos, feature):
            return node.create_publisher(msg_type, t(rel), qos) if has(feature, rel) else None
        self._att_pub = pub(Vector3Stamped, 'gimbal/attitude', 10, 'attitude_stream')
        self._state_pub = pub(GimbalState, 'gimbal/state', 10, None)
        self._info_pub = pub(GimbalInfo, 'gimbal/info', LATCHED, None)
        self._pointing_pub = pub(PointingState, 'gimbal/pointing_state', 10, None)
        self._target_pub = pub(Vector3Stamped, 'gimbal/target', 10, None)
        self._orient_pub = pub(QuaternionStamped, 'gimbal/orientation', 10, 'feedback')
        self._orient_world_pub = pub(QuaternionStamped, 'gimbal/orientation_world', 10, 'feedback')

        c = self._cmd_group
        s = self._srv_group
        sub = node.create_subscription
        if has('rate', 'gimbal/rate_cmd'):
            sub(Vector3, t('gimbal/rate_cmd'), self._on_rate_cmd, 10, callback_group=c)
        if has('angle', 'gimbal/angle_cmd'):
            sub(Vector3, t('gimbal/angle_cmd'), self._on_angle_cmd, 10, callback_group=c)
        if has('angle', 'gimbal/angle'):
            sub(GimbalAngleCmd, t('gimbal/angle'), self._on_angle, 10, callback_group=c)
        if has('track', 'gimbal/track'):
            sub(PointStamped, t('gimbal/track'), self._on_track, TRACK_QOS, callback_group=c,
                event_callbacks=SubscriptionEventCallbacks(incompatible_qos=self._on_track_qos))
        if has('ptz', 'gimbal/ptz'):
            sub(String, t('gimbal/ptz'), self._on_ptz, 10, callback_group=s)

        services = (
            ('angle', SetGimbalAngle, 'gimbal/set_angle', self._srv_set_angle),
            ('relative', MoveGimbalRelative, 'gimbal/move_relative', self._srv_move_relative),
            ('earth_yaw', SetBool, 'gimbal/hold_heading', self._srv_hold_heading),
            ('ptz', Trigger, 'gimbal/center', self._srv_center),
            ('point_down', Trigger, 'gimbal/point_down', self._srv_point_down),
            ('stop', Trigger, 'gimbal/stop', self._srv_stop),
            ('calibrate', GimbalCalibrate, 'gimbal/calibrate', self._srv_calibrate),
            ('trim', GimbalTrim, 'gimbal/trim', self._srv_trim),
            ('mount', SetMount, 'gimbal/set_mount', self._srv_set_mount),
        )
        for feature, srv_type, rel, handler in services:
            if has(feature, rel):
                node.create_service(srv_type, t(rel), handler, callback_group=s)
        if has('angle', 'gimbal/point'):
            self._action = ActionServer(node, PointGimbal, t('gimbal/point'), self._execute_point,
                                        goal_callback=lambda _g: GoalResponse.ACCEPT,
                                        cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                        callback_group=self._action_group)

        node.add_on_set_parameters_callback(self._on_set_parameters)
        self.pointer.on_state(self._on_pointer_state)
        camera.on_attitude(self._on_attitude)
        if hasattr(camera, 'on_event'):
            camera.on_event(self._on_camera_event)
        if self._own_pointer:
            self.pointer.start()
        self._restart_loop()
        self.publish_info()

    @staticmethod
    def _fleet_mount(cfg):
        """Mount of the camera block, as the core applied it; gimbal/set_mount changes it at run time."""
        return _cfg_value(cfg, 'gimbal.mount') or 'hoisted'

    def _topic(self, rel):
        return self.names.resolve(rel)

    def _has(self, feature):
        return feature is None or bool(self._features.get(feature, False))

    def _pname(self, key):
        return f'{self.names.param_prefix}.{key}'

    def _declare(self, cfg):
        for key, (default, check, _way, read_only) in self._table.items():
            pname = self._pname(key)
            if key in self._absent:
                self.params[key] = default
                if self.node.has_parameter(pname):
                    self.node.undeclare_parameter(pname)
                    self._log.warning(f'{pname}  refused - absent on {self.profile.model}. '
                                      f'Remove it from the {self.name} block.')
                continue
            value = _cfg_value(cfg, key)
            try:
                value = check(default if value is None else value)
            except ValueError as e:
                self._log.warning(f'{pname}  {value!r} refused - {e}. Using {default!r}.')
                value = check(default)
            if not self.node.has_parameter(pname):
                # A read-only key is refused in _on_set_parameters, so the refusal names the page that sets it.
                desc = ParameterDescriptor(dynamic_typing=True)
                self.node.declare_parameter(pname, value, desc)
            self.params[key] = value

    def _failed(self, what, e):
        if _refused(e):
            return f'{what}  {_refusal_text(e)}'
        if _unsupported(e):
            text = str(e).rstrip('.')
            if 'refused - ' in text:
                return f'{what}  refused - {text.partition("refused - ")[2]}.'
            return f'{what}  refused - {text}. Call a service the {self.profile.model} profile supports.'
        return f'{what}  failed, {e}. Check the camera link and retry.'

    def _call(self, what, fn, *args, answer=False):
        """(success, message) of a camera call; with answer the message says the camera confirmed it."""
        try:
            out = fn(*args)
        except Exception as e:
            return False, self._failed(what, e)
        if out is False:
            return False, f'{what}  failed, {self._error()}. Check the camera link and retry.'
        if answer and isinstance(out, str) and out:
            return True, f'{what}  ok, {answer_text(out)}'
        # A camera that answers nothing took the frame; the gimbal condition reports what follows.
        return True, (f'{what}  sent' if answer else f'{what}  ok')

    def _state(self):
        state = getattr(self.camera, 'state', None)
        return state if isinstance(state, dict) else {}

    def _error(self):
        state = self._state()
        if not state.get('connected', True):
            return 'camera disconnected'
        return state.get('last_error') or 'no reply'

    def _connected(self):
        return bool(self._state().get('connected', False))

    def _warn(self, msg):
        # The node throttle keys on the call site, so a different refusal inside THROTTLE_S would be lost.
        now = time.monotonic()
        self._warned = {text: at for text, at in self._warned.items() if now - at < THROTTLE_S}
        if msg in self._warned:
            return
        self._warned[msg] = now
        self._log.warning(msg)

    def _result(self, res):
        if not res.success:
            self._warn(res.message)
        return res

    def _yaw_refused(self, what):
        return f'{self._topic(what)}  yaw refused - {self.profile.model} has no yaw axis. Send yaw 0.'

    def _setpoint_refused(self, what):
        """The core's refusal of an angle setpoint after the ROS name, on a pitch-rate-only gimbal; else ''."""
        return f'{what}  {rate_only_refusal(self.profile.model)}' if self._rate_only else ''

    def _on_set_parameters(self, params):
        head = f'{self.names.param_prefix}.'
        mine = [p for p in params if p.name.startswith(head) and p.name[len(head):] in self._table]
        if not mine or getattr(self._param_busy, 'on', False):
            return SetParametersResult(successful=True)
        values = {}
        for p in mine:
            key = p.name[len(head):]
            if key in self._absent:
                return SetParametersResult(successful=False, reason=(
                    f'{p.name}  refused - absent on {self.profile.model}. '
                    f'Set a parameter the {self.profile.model} profile supports.'))
            _default, check, way, read_only = self._table[key]
            if read_only:
                return SetParametersResult(successful=False, reason=f'{p.name}  refused - read only. {way}')
            try:
                values[key] = check(p.value)
            except ValueError as e:
                return SetParametersResult(successful=False, reason=f'{p.name}  {p.value!r} refused - {e}. {way}')
        for key, value in values.items():
            reason = self._configure(key, value) if callable(self._configure) else ''
            if reason:
                return SetParametersResult(successful=False, reason=f'{self._pname(key)}  {reason}')
        for key, value in values.items():
            self._apply(key, value)
        return SetParametersResult(successful=True)

    def _mount_call(self, what, mode, angle_deg):
        """(success, message) of camera.set_mount, the call the web makes; a camera refusal is the reply as written."""
        mount = MOUNT_PARAMS[mode]
        try:
            if angle_deg is None:
                self.camera.set_mount(mount)
            else:
                self.camera.set_mount(mount, angle_deg)
        except Exception as e:
            return False, (str(e) if camera_refusal(e) and not _refused(e) else self._failed(what, e))
        self.tf.mount = mount
        self.publish_info()
        return True, f'{what}  sent'

    def _apply(self, key, value):
        self.params[key] = value
        if key in POINTER_ATTRS and self._own_pointer:
            setattr(self.pointer, POINTER_ATTRS[key], value)
        if key == 'tf.max_age_s' and self.vehicle is not None:
            self.vehicle.set_timeouts(attitude_timeout_s=value, position_timeout_s=value)

    def _restart_loop(self):
        if self._loop_timer is not None:
            self._loop_timer.cancel()
            self._loop_owner.destroy_timer(self._loop_timer)
        period = self.pointer.loop_period_s()
        # Each wake of the main executor rebuilds its wait set over every entity; the TF listener spins its own.
        self._loop_owner = (self.tf.timer_node if self.tf is not None else None) or self.node
        self._loop_timer = self._loop_owner.create_timer(period, self._tick, callback_group=self._loop_group)

    def _tick(self):
        """Feeds the TF pose, and the track point, to the pointer; the pointer's own thread drives the loop."""
        self.tf.feed_vehicle(self.vehicle)
        feed = self._vehicle_feed
        if callable(feed):
            pose = self.tf.vehicle_pose()
            track = self._locate() if self._look is not None else None
            if pose is not None or self._look is not None:
                try:
                    feed(*(pose or (None, None, None)), track)
                except Exception as e:
                    self._warn(f'{self._topic("gimbal/pointing_state")}  vehicle feed failed {e!r}')
        now = time.monotonic()
        if now - self._angle_polled >= INSTALL_ANGLE_POLL_S:
            self._angle_polled = now
            state = getattr(self.camera, 'state', None)
            self._take_image_orientation(state)
            if self._install_angle_moved(state) or self._limits(state) != self._limits_shown:
                self.publish_info()

    def _install_angle_moved(self, state):
        """True when the camera's install angle readback differs from the one gimbal/info shows."""
        angle = state.get('install_angle_deg') if isinstance(state, dict) else None
        return _finite(angle) and float(angle) != self._angle_shown

    def _stored_orientation(self, stream):
        """Image orientation stored in the stream's calibration file; None without a readable file."""
        path = calibration_path(self.name, stream, self._calibrations_dir)
        try:
            st = path.stat()
            stamp = (st.st_mtime_ns, st.st_size)
        except OSError:
            stamp = None
        cached = self._stored.get(stream)
        if cached is not None and cached[0] == stamp:
            return cached[1]
        stored = None
        if stamp is not None:
            try:
                stored = cal.read_entry(yaml.safe_load(path.read_text(encoding='utf-8')) or {})
            except (OSError, ValueError, yaml.YAMLError) as e:
                self._warn(f'{self._topic(stream)}  calibration {path.name} unread, {e}. The optical frame is '
                           'unturned.')
        self._stored[stream] = (stamp, stored)
        return stored

    def _take_image_orientation(self, state):
        """Turns each calibrated stream's optical frame by its image orientation against the one the mount writes."""
        if self.tf is None or not isinstance(state, dict):
            return False
        current = cal.current_orientation(state)
        # The inverted mount turns the sensor half a turn; its two flips return the image upright.
        upright = cal.Orientation(2) if state.get('mount') == 'inverted' else cal.NATIVE
        changed = False
        for stream in calibration_streams(self.profile):
            stored = self._stored_orientation(stream)
            q = (0.0, 0.0, 0.0, 1.0) if stored is None else cal.optical_turn(upright, current)
            changed = self.tf.set_optical_turn(stream, q) or changed
        return changed

    def _on_pointer_state(self, state):
        with self._lock:
            self._point_state = dict(state)
        # The pointer thread runs one more tick after SIGINT invalidates the context.
        if (self._pointing_pub is None and self._target_pub is None) or not self.node.context.ok():
            return
        msg = PointingState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.tf.parent_frame
        msg.mode = int(state.get('mode', 0))
        msg.source = str(state.get('source', ''))
        msg.loop = str(state.get('loop', ''))
        for f in ('target_yaw_deg', 'target_pitch_deg', 'error_yaw_deg', 'error_pitch_deg'):
            setattr(msg, f, flu_deg(state.get(f)))
        msg.target_bearing_deg = enu_yaw_deg(state.get('target_bearing_deg'))
        msg.target_distance_m = _f(state.get('target_distance_m'))
        for f in ('yaw_saturated', 'pitch_saturated', 'attitude_stale', 'position_stale', 'gimbal_stale'):
            setattr(msg, f, bool(state.get(f, False)))
        if self._pointing_pub is not None:
            self._pointing_pub.publish(msg)
        if self._target_pub is not None and (_finite(msg.target_yaw_deg) or _finite(msg.target_pitch_deg)):
            target = Vector3Stamped()
            target.header = msg.header
            target.vector.y, target.vector.z = msg.target_pitch_deg, msg.target_yaw_deg
            self._target_pub.publish(target)

    def _vehicle_attitude(self):
        """(roll, pitch, heading, age) of a fresh vehicle attitude, or None."""
        if self.vehicle is None:
            return None
        try:
            snap = self.vehicle.snapshot()
        except Exception:
            return None
        att = snap.attitude
        if att is None or not snap.attitude_fresh:
            return None
        return att.roll, att.pitch, att.yaw % 360.0, snap.taken - att.stamp

    def _on_attitude(self, yaw, pitch, roll, t_mono):
        if not self.node.context.ok():
            return
        with self._lock:
            self._prev_att, self._att = self._att, (float(yaw), float(pitch), float(roll), float(t_mono))
            prev = self._prev_att
        stamp = self.node.get_clock().now().to_msg()
        if self._att_pub is not None:
            m = Vector3Stamped()
            m.header.stamp = stamp
            m.header.frame_id = self.tf.parent_frame
            m.vector.x, m.vector.y, m.vector.z = float(roll), flu_deg(pitch), flu_deg(yaw)
            self._att_pub.publish(m)
        self.publish_state(yaw, pitch, roll, t_mono, prev, stamp)

    def publish_state(self, yaw, pitch, roll, t_mono, prev=None, stamp=None):
        state = self._state()
        veh = self._vehicle_attitude()
        q_body, q_world = camera_orientations(yaw, pitch, roll, veh[:3] if veh else None)
        msg = GimbalState()
        msg.header.stamp = stamp or self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.tf.parent_frame
        msg.roll_deg, msg.pitch_deg, msg.yaw_deg = _f(roll), flu_deg(pitch), flu_deg(yaw)
        msg.heading_deg = enu_yaw_deg(veh[2] + yaw) if veh else NAN
        msg.pitch_rate_dps = msg.yaw_rate_dps = NAN
        if prev is not None and t_mono > prev[3]:
            dt = t_mono - prev[3]
            msg.yaw_rate_dps = flu_deg(pt.wrap180(yaw - prev[0]) / dt)
            msg.pitch_rate_dps = flu_deg((pitch - prev[1]) / dt)
        o = msg.orientation_body
        o.x, o.y, o.z, o.w = q_body
        o = msg.orientation_world
        o.x, o.y, o.z, o.w = q_world if q_world is not None else (NAN, NAN, NAN, NAN)
        msg.mode = self._state_mode(state)
        msg.at_limit_pitch = self._at_limit('pitch', pitch)
        msg.at_limit_yaw = self._at_limit('yaw', yaw)
        msg.attitude_age_s = max(0.0, time.monotonic() - t_mono)
        msg.vehicle_state_age_s = veh[3] if veh else math.inf
        msg.condition, msg.condition_reported = self._condition(state)
        if self._state_pub is not None:
            self._state_pub.publish(msg)
        self._publish_orientation(self._orient_pub, q_body, msg.header.stamp, self.tf.base_frame)
        if q_world is not None:
            self._publish_orientation(self._orient_world_pub, q_world, msg.header.stamp, self.tf.world_frame)
        self.tf.publish_gimbal(q_body, msg.header.stamp)
        return msg

    @staticmethod
    def _publish_orientation(pub, q, stamp, frame):
        if pub is None:
            return
        m = QuaternionStamped()
        m.header.stamp = stamp
        m.header.frame_id = frame
        m.quaternion.x, m.quaternion.y, m.quaternion.z, m.quaternion.w = (float(v) for v in q)
        pub.publish(m)

    @staticmethod
    def _condition(state):
        """(GimbalState condition, reported by the camera) from the core's gimbal state."""
        code = CONDITIONS.get(state.get('gimbal_state') or '', GimbalState.CONDITION_UNKNOWN)
        return code, bool(state.get('gimbal_state_reported')) and code != GimbalState.CONDITION_UNKNOWN

    def _state_mode(self, state):
        code = self.pointer.mode_code
        if code in (GimbalState.MODE_FOLLOW, GimbalState.MODE_SOFT_FOLLOW):
            tracking = state.get('tracking') or {}
            if isinstance(tracking, dict) and tracking.get('state') in ('commanded', 'tracking'):
                return GimbalState.MODE_IMAGE_TRACKING
        return code

    def _limits(self, state):
        """{axis: (min, max)} of the mount in use from the camera state, the profile limits where it has none."""
        live = state.get('limits') if isinstance(state, dict) else None
        live = live if isinstance(live, dict) else {}
        out = {}
        for axis in ('pitch', 'yaw'):
            lim = live.get(f'{axis}_deg')
            if not (isinstance(lim, (list, tuple)) and len(lim) == 2 and all(_finite(v) for v in lim)):
                lim = self.profile.limits.get(f'{axis}_deg')
            if lim:
                out[axis] = (float(lim[0]), float(lim[1]))
        return out

    def _at_limit(self, axis, deg):
        lim = self._limits_shown.get(axis)
        if axis not in self.profile.axes or not lim or not _finite(deg):
            return False
        return deg <= float(lim[0]) + AT_LIMIT_DEG or deg >= float(lim[1]) - AT_LIMIT_DEG

    def publish_info(self):
        p = self.profile
        msg = GimbalInfo()
        state = self._state()
        msg.model = str(state.get('model') or p.model)
        msg.has_pitch, msg.has_yaw = 'pitch' in p.axes, 'yaw' in p.axes
        self._limits_shown = limits = self._limits(state)
        for axis in ('pitch', 'yaw'):
            lim = limits.get(axis) if axis in p.axes else None
            setattr(msg, f'{axis}_min_deg', flu_deg(lim[1]) if lim else NAN)
            setattr(msg, f'{axis}_max_deg', flu_deg(lim[0]) if lim else NAN)
        unit = rate_unit(p)
        msg.rate_unit_dps = unit
        msg.max_rate_dps = float(p.limits.get('speed_max', DEFAULT_SPEED_MAX)) * unit
        self._angle_shown = msg.install_angle_deg = _f(state.get('install_angle_deg'))
        msg.mount_modes = [MOUNT_CODES[m] for m in profile_mount_modes(p)]
        msg.mount = MOUNT_CODES.get(self.tf.mount_mode if self.tf is not None else STANDARD, GimbalInfo.MOUNT_STANDARD)
        msg.supports = sorted(p.supports)
        fields = msg.get_fields_and_field_types()
        for k, v in self._caps.items():
            if k in fields:
                setattr(msg, k, bool(v))
        if self._info_pub is not None:
            self._info_pub.publish(msg)
        return msg

    def _on_camera_event(self, name, payload):
        if name in ('link_up', 'gimbal_setup'):
            self.publish_info()
        elif name == 'zoom' and self._own_pointer:
            factor = payload.get('factor') if isinstance(payload, dict) else None
            if _finite(factor) and factor > 0:
                self.pointer.zoom_factor = float(factor)

    def _on_rate_cmd(self, msg):
        yaw = flu_deg(msg.z)
        if not self._has_yaw and _finite(yaw) and yaw != 0.0:
            self._warn(self._yaw_refused('gimbal/rate_cmd'))
            yaw = 0.0
        self._result(self._counted(self.pointer.command_rate(yaw, flu_deg(msg.y), 'ros')))

    def _counted(self, res):
        if res.success:
            with self._lock:
                self._cmd_seq += 1
        return res

    def _on_angle_cmd(self, msg):
        refusal = self._setpoint_refused(self._topic('gimbal/angle_cmd'))
        if refusal:
            self._warn(refusal)
            return
        yaw, pitch = _opt(flu_deg(msg.z)), _opt(flu_deg(msg.y))
        if yaw is not None and not self._has_yaw:
            if yaw != 0.0:
                self._warn(self._yaw_refused('gimbal/angle_cmd'))
            yaw = None
        if yaw is None and pitch is None:
            return
        self._result(self._counted(self.pointer.command_angle(yaw, pitch, 'vehicle', None, 'ros')))

    def _angle(self, cmd, what='gimbal/angle'):
        refusal = self._setpoint_refused(what)
        if refusal:
            return CommandResult(False, refusal)
        frame = 'earth' if cmd.frame == GimbalAngleCmd.FRAME_EARTH else 'vehicle'
        if cmd.frame not in (GimbalAngleCmd.FRAME_VEHICLE, GimbalAngleCmd.FRAME_EARTH):
            frame = f'code {cmd.frame}'
        slew = _opt(cmd.slew_dps)
        if slew is not None and slew <= 0.0:
            slew = None
        yaw = _opt(cmd.yaw_deg)
        if not self._has_yaw and yaw not in (None, 0.0):
            return CommandResult(False, f'{what}  yaw refused - {self.profile.model} has no yaw axis. '
                                        'Send yaw_deg NaN or 0.')
        if yaw is not None:
            yaw = pt.wrap360(enu_yaw_deg(yaw)) if frame == 'earth' else flu_deg(yaw)
        yaw = yaw if self._has_yaw else None
        return self._counted(self.pointer.command_angle(yaw, _opt(flu_deg(cmd.pitch_deg)), frame, slew, 'ros'))

    def _on_angle(self, msg):
        self._result(self._angle(msg, self._topic('gimbal/angle')))

    def _on_track(self, msg):
        """The latest point is the target; an empty frame_id or a coordinate that is not finite clears it."""
        p = msg.point
        frame = msg.header.frame_id.strip()
        xyz = (p.x, p.y, p.z)
        if not frame or not all(_finite(v) for v in xyz):
            self._look = None
            self.pointer.end_track(self._locate_fn)
            return
        xyz = tuple(float(v) for v in xyz)
        held = self.pointer.holds(self._locate_fn)
        cur = self._look
        if held and cur is not None and (cur.frame, cur.xyz) == (frame, xyz):
            return
        stamp = Time.from_msg(msg.header.stamp)
        self._look = _Track(frame, xyz, stamp, frame in self.tf.gimbal_frames())
        if not held:
            self._result(self._counted(self.pointer.track_target(self._locate_fn, 'ros')))

    def _locate(self):
        """The gimbal/track target in local NED metres, the last good point while TF lacks the frame; None before."""
        look = self._look
        if look is None:
            return None
        # A gimbal-frame point is placed once, at its stamp: looked up later, it turns with the camera.
        if look.enu is None or not look.fixed:
            enu = self.tf.locate(look.frame, look.xyz, look.stamp if look.fixed else None)
            if enu is not None:
                look.enu = enu
            elif not look.said:
                look.said = True
                w = self.tf.world_frame
                self._log.warning(f'{self._topic("gimbal/track")}  frame {look.frame} has no transform to {w}. '
                                  f'Publish the TF or send the point in {w}.')
        return None if look.enu is None else pt.enu_to_ned(look.enu)

    def held_target(self):
        """The gimbal/track target while the pointer tracks it for this surface, else None."""
        return self._look if self.enabled and self._tracks() and self.pointer.holds(self._locate_fn) else None

    def carry_track(self, look):
        """Takes the ROS track the core pointer still runs as this surface's own, with look as its target."""
        if self.enabled and self._tracks() and self._look is None and self.pointer.claim_track(self._locate_fn):
            self._look = look

    def _tracks(self):
        """True when the model tracks and this camera serves gimbal/track."""
        return self._has('track') and self.names.on('gimbal/track')

    def _on_track_qos(self, event):
        policy = qos_policy_name_from_kind(event.last_policy_kind).lower()
        self._warn(f'{self._topic("gimbal/track")}  publisher refused - {policy} QoS incompatible. Publish reliable.')

    def _on_ptz(self, msg):
        name = msg.data.strip()
        what = self._topic('gimbal/ptz')
        if name in PTZ_ELSEWHERE:
            other = PTZ_ELSEWHERE[name]
            self._warn(f'{what}  {name} refused - {PTZ_WORDS[other]} go to {other}. Call {other}.')
            return
        if name == 'stop':
            self.pointer.stop('ros')
            return
        if name in PTZ_FOLLOW:
            if not self._has_yaw:
                self._warn(f'{what}  {name} refused - follow mode absent on {self.profile.model}. '
                           'Send it to a camera with a yaw axis.')
                return
        elif not name.startswith('trim'):
            self._end_pointing()
        # A follow, lock or toggle goes out as a ROS command; the camera resolves the toggle against its mode.
        ok, text = self._call(what, self.camera.ptz, name, 'ros')
        if not ok:
            self._warn(text.replace(f'{what}  ', f'{what}  {name} ', 1))

    def _srv_set_angle(self, req, resp):
        res = self._angle(req.cmd, 'gimbal/set_angle')
        resp.success = res.success
        resp.message = res.message
        resp.applied_yaw_deg = flu_deg(res.applied_yaw_deg)
        resp.applied_pitch_deg = flu_deg(res.applied_pitch_deg)
        resp.clamped = bool(res.clamped)
        return resp

    def _srv_move_relative(self, req, resp):
        what = 'gimbal/move_relative'
        dyaw, dpitch = flu_deg(req.yaw_deg), flu_deg(req.pitch_deg)
        resp.success = False
        refusal = self._setpoint_refused(what)
        if refusal:
            resp.message = refusal
            return resp
        if not (_finite(dyaw) and _finite(dpitch)):
            resp.message = f'{what}  yaw_deg or pitch_deg not finite. Send degrees, 0 to leave an axis.'
            return resp
        if not self._has_yaw and dyaw != 0.0:
            resp.message = f'{what}  yaw refused - {self.profile.model} has no yaw axis. Send yaw_deg 0.'
            return resp
        if dyaw == 0.0 and dpitch == 0.0:
            resp.success, resp.message = True, ''
            return resp
        if not self._connected():
            resp.message = _unlinked(what)
            return resp
        speed = float(req.speed_dps) if _finite(req.speed_dps) and req.speed_dps > 0.0 else self._slew_dps
        self._end_pointing()
        resp.success, resp.message = self._call(what, self.camera.move_relative, dyaw, dpitch, speed)
        return resp

    def _srv_hold_heading(self, req, resp):
        res = self.pointer.hold_heading(bool(req.data), 'ros')
        resp.success = res.success
        resp.message = res.message or f'gimbal/hold_heading  {"on" if req.data else "off"}'
        return resp

    def _end_pointing(self):
        """Ends any pointing mode before a camera motion command; its stop set goes out before the command."""
        end_hold = getattr(self.pointer, 'end_hold', None)
        if callable(end_hold):
            end_hold('ros', 'released')
            return
        # A pointer in the core ends the hold itself before the camera call.
        self.pointer.release('ros')

    def _srv_center(self, _req, resp):
        return self._motion_call('gimbal/center', resp, self.camera.center)

    def _srv_point_down(self, _req, resp):
        return self._motion_call('gimbal/point_down', resp, self.camera.point_down)

    def _motion_call(self, what, resp, fn):
        self._end_pointing()
        resp.success, resp.message = self._call(what, fn)
        return resp

    def _srv_stop(self, _req, resp):
        res = self.pointer.stop('ros')
        resp.success, resp.message = res.success, res.message or 'gimbal/stop  ok'
        return resp

    def _gated_call(self, what, resp, fn, *args, answer=False):
        """Camera call after the link check."""
        if not self._connected():
            resp.success = False
            resp.message = _unlinked(what)
            return resp
        resp.success, resp.message = self._call(what, fn, *args, answer=answer)
        return resp

    def _srv_calibrate(self, req, resp):
        kind = CALIBRATE_KINDS.get(req.kind)
        if kind is None:
            resp.success = False
            resp.message = f'gimbal/calibrate  kind {req.kind} unknown. Send CALIBRATE, HORIZONTAL or VERTICAL.'
            return resp
        return self._gated_call('gimbal/calibrate', resp, self.camera.calibrate, kind, answer=True)

    def _srv_trim(self, req, resp):
        what = 'gimbal/trim'
        if req.axis == GimbalTrim.Request.CLEAR:
            return self._gated_call(what, resp, self.camera.trim_clear, answer=True)
        axis = TRIM_AXES.get(req.axis)
        if axis is None:
            resp.success = False
            resp.message = f'{what}  axis {req.axis} unknown. Send AXIS_X, AXIS_Y, AXIS_Z or CLEAR.'
            return resp
        if req.steps == 0:
            resp.success, resp.message = False, f'{what}  steps 0 refused. Send a nonzero step count.'
            return resp
        return self._gated_call(what, resp, self.camera.trim, axis, int(req.steps), answer=True)

    def _srv_set_mount(self, req, resp):
        what = 'gimbal/set_mount'
        resp.install_angle_deg = NAN
        mode = MOUNT_REQUESTS.get(req.mount)
        if mode is None:
            way = ' or '.join(MOUNT_CONSTANTS[m] for m in profile_mount_modes(self.profile))
            resp.success, resp.message = False, f'{what}  mount {req.mount} unknown. Send {way}.'
            return resp
        if not self._connected():
            resp.success = False
            resp.message = _unlinked(what)
            return resp
        angle = float(req.install_angle_deg) if mode == NOSE and _finite(req.install_angle_deg) else None
        resp.success, resp.message = self._mount_call(what, mode, angle)
        if resp.success:
            if mode == NOSE:
                resp.install_angle_deg = _f(self._state().get('install_angle_deg'))
        return resp

    def _measured(self):
        with self._lock:
            return self._att

    def _targets(self, res, since=None):
        """Pointer targets of a state stamped at or after since; until one arrives the targets the command applied."""
        st = {}
        if since is not None:
            with self._lock:
                stamp = self._point_state.get('stamp')
                if _finite(stamp) and stamp >= since:
                    st = dict(self._point_state)
        yaw = st.get('target_yaw_deg')
        pitch = st.get('target_pitch_deg')
        yaw = yaw if _finite(yaw) else _opt(res.applied_yaw_deg)
        pitch = pitch if _finite(pitch) else _opt(res.applied_pitch_deg)
        if not self._has_yaw:
            yaw = None
        return yaw, pitch

    def _execute_point(self, handle):
        goal = handle.request
        result = PointGimbal.Result()
        result.yaw_deg = result.pitch_deg = NAN
        what = 'gimbal/point'
        refusal = self._setpoint_refused(what)
        if refusal:
            handle.abort()
            result.message = refusal
            return result
        if 'GAA' not in self.profile.supports:
            handle.abort()
            result.message = f'{what}  refused - no attitude feedback on {self.profile.model}. Use gimbal/set_angle.'
            return result
        res = self._angle(goal.cmd, what)
        # A pointer state stamped before the command returned may carry the previous target.
        since, seq = time.monotonic(), self._cmd_seq
        if not res.success:
            handle.abort()
            result.message = res.message
            return result
        tol = goal.tolerance_deg if _finite(goal.tolerance_deg) and goal.tolerance_deg > 0 else POINT_TOLERANCE_DEG
        timeout = float(goal.timeout_s) if _finite(goal.timeout_s) and goal.timeout_s > 0 else POINT_TIMEOUT_S
        mode = self.pointer.mode
        deadline = time.monotonic() + timeout
        feedback = PointGimbal.Feedback()
        while True:
            if handle.is_cancel_requested:
                if self._cmd_seq == seq:
                    self.pointer.release('ros')
                handle.canceled()
                result.message = f'{what}  canceled'
                return self._final(result)
            if self.pointer.mode is not mode:
                handle.abort()
                result.message = (f'{what}  pre-empted by mode {self.pointer.mode.value.replace("_", " ")}. '
                                  'Send the goal again.')
                return self._final(result)
            if self._cmd_seq != seq:
                handle.abort()
                result.message = f'{what}  pre-empted by a newer gimbal command. Send the goal again.'
                return self._final(result)
            yaw_t, pitch_t = self._targets(res, since)
            att = self._measured()
            if att is not None:
                errs = []
                feedback.error_yaw_deg = feedback.error_pitch_deg = NAN
                if yaw_t is not None:
                    feedback.error_yaw_deg = flu_deg(pt.wrap180(yaw_t - att[0]))
                    errs.append(abs(feedback.error_yaw_deg))
                if pitch_t is not None:
                    feedback.error_pitch_deg = flu_deg(pitch_t - att[1])
                    errs.append(abs(feedback.error_pitch_deg))
                handle.publish_feedback(feedback)
                if errs and max(errs) <= tol:
                    handle.succeed()
                    result.success = True
                    return self._final(result)
            if time.monotonic() > deadline:
                handle.abort()
                result.message = (f'{what}  not within {tol:g} deg after {timeout:g} s, error yaw '
                                  f'{feedback.error_yaw_deg:.1f} pitch {feedback.error_pitch_deg:.1f} deg. '
                                  'Raise tolerance_deg or timeout_s.')
                return self._final(result)
            time.sleep(POINT_POLL_S)

    def _final(self, result):
        att = self._measured()
        if att is not None:
            result.yaw_deg, result.pitch_deg = flu_deg(att[0]), flu_deg(att[1])
        return result

    def stop(self):
        """Removes the parameter callback and ends the loop timer, action server, own pointer and TF listener."""
        try:
            self.node.remove_on_set_parameters_callback(self._on_set_parameters)
        except ValueError:
            pass
        if self._loop_timer is not None:
            self._loop_timer.cancel()
        action, self._action = self._action, None
        if action is not None:
            # destroy_node skips action servers; one not destroyed retains the DDS participant until garbage collection.
            action.destroy()
        if self._own_pointer:
            self.pointer.shutdown()
        if self.tf is not None:
            self.tf.close()


class _Track:
    """gimbal/track target as received and the last world point TF gave for it."""

    def __init__(self, frame, xyz, stamp, fixed):
        self.frame = frame
        self.xyz = xyz
        self.stamp = stamp
        self.fixed = fixed
        self.enu = None
        self.said = False
