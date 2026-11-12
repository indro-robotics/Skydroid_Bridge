"""This module serves the camera topics, services, actions and parameters of one camera under its namespace."""

import ipaddress
import math
import os
import re
import threading
import time
from pathlib import Path

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, PointStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Range
from sensor_msgs.srv import SetCameraInfo
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool, Trigger

from skydroid_msgs.action import PushFirmware
from skydroid_msgs.msg import (CameraSettings, CameraStatus, CameraStream, FirmwareImage, FirmwareStatus,
                               ImageCaptured, LandingDetection, MediaFile, MediaResult, RecordingState, SettingValue,
                               TrackStatus, TrackTarget, TrackTargets, ZoomState)
from skydroid_msgs.srv import (Capture, CaptureTo, DeleteMedia, FetchMedia, GetFirmwareStatus, GetSetting,
                               GetSystemInfo, ListMedia, ListSettings, MeasureRange, RecordTo, SetNetwork, SetPalette,
                               SetSetting, SetSettings, SetZoom, TrackStart)

from . import calibration as cal
from . import pointing as pt
from . import profiles
from . import vehicle_state as vs
from .camera import RECORDING_DEFAULTS, RETIRED_SETTINGS, ZOOM_TIMEOUT_S, answer_text, targets_text
from .config_store import get_path, switch_on
from .top_protocol import LASER_RANGE_DM
from .ros_naming import Names, calibration_streams, camera_features, child_frame_of, target_presence
from .ros_tf import _finite, calibration_path, enu_yaw_deg, flu_deg

ATTITUDE_STALE_S = 1.0
NAN = float('nan')

# The SLR reply counts decimetres.
RANGE_MIN_M, RANGE_MAX_M = (dm / 10.0 for dm in LASER_RANGE_DM)
# Beam divergence of the SLR module is not published; 3 mrad is assumed.
RANGE_FOV_RAD = 0.003

ZOOM_PRESETS = {0: 'original', 1: '1x', 2: '2x', 3: '3x', 4: '4x'}
ZOOM_CMD_PRESETS = ('original', '0x', '1x', '2x', '3x', '4x')

PALETTES = {
    SetPalette.Request.WHITE_HOT: 'white_hot', SetPalette.Request.SEPIA: 'sepia',
    SetPalette.Request.IRONBOW: 'ironbow', SetPalette.Request.RAINBOW: 'rainbow',
    SetPalette.Request.NIGHT: 'night', SetPalette.Request.AURORA: 'aurora',
    SetPalette.Request.RED_HOT: 'red_hot', SetPalette.Request.JUNGLE: 'jungle',
    SetPalette.Request.MEDICAL: 'medical', SetPalette.Request.BLACK_HOT: 'black_hot',
    SetPalette.Request.GLORY_HOT: 'glory_hot',
}

# Target type codes differ from the ai_protocol.AI_CLASSES bit order.
AI_CLASSES = {0: 'multi_rotor_drone', 1: 'fixed_wing_drone', 2: 'person', 3: 'car'}

TRACK_STATES = {'idle': TrackStatus.STATE_IDLE, 'commanded': TrackStatus.STATE_COMMANDED,
                'tracking': TrackStatus.STATE_TRACKING, 'lost': TrackStatus.STATE_LOST}
TRACK_MODES = {'point': TrackStatus.MODE_POINT, 'rect': TrackStatus.MODE_RECTANGLE,
               'rectangle': TrackStatus.MODE_RECTANGLE, 'index': TrackStatus.MODE_INDEX}
STREAMS = {TrackStart.Request.STREAM_VISIBLE: 'visible', TrackStart.Request.STREAM_THERMAL: 'thermal'}

AWB_NUDGES = ('plus', 'minus')
# GimbalState mode codes as pointing.mode names them; a MAVLink setpoint reads as angle, heading_hold or rate.
POINTING_NAMES = {0: 'follow', 1: 'angle', 2: 'heading_hold', 3: 'soft_follow', 4: 'track', 7: 'rate'}
# Gimbal conditions of the core's gimbal watch that are faults; the status is ERROR while one is active.
GIMBAL_FAULTS = {'protection': 'gimbal motion blocked', 'not_holding': 'gimbal not holding',
                 'repeating_setup': 'gimbal repeating its setup', 'no_attitude': 'no gimbal attitude'}

# CaptureTo and RecordTo share the TARGET_* values.
TARGETS = {CaptureTo.Request.TARGET_CARD: ('card',), CaptureTo.Request.TARGET_HOST: ('host',),
           CaptureTo.Request.TARGET_BOTH: ('card', 'host')}
TARGET_WAY_OUT = {'card': 'Send TARGET_HOST.', 'host': 'Send TARGET_CARD.'}
RECORD_STATES = {'off': RecordingState.STATE_OFF, 'on': RecordingState.STATE_ON,
                 'refused': RecordingState.STATE_REFUSED, 'absent': RecordingState.STATE_ABSENT}
PHOTO_STATES = {'off': CaptureTo.Response.STATE_OFF, 'on': CaptureTo.Response.STATE_ON,
                'refused': CaptureTo.Response.STATE_REFUSED, 'absent': CaptureTo.Response.STATE_ABSENT}
CAPTURED_STATES = {'off': ImageCaptured.STATE_OFF, 'on': ImageCaptured.STATE_ON,
                   'refused': ImageCaptured.STATE_REFUSED, 'absent': ImageCaptured.STATE_ABSENT}
# A target that took the photo answers on, ok or True.
TARGET_OK = ('ok', 'on', True)

MEDIA_STORAGES = {MediaFile.STORAGE_SYSTEM: 'host', MediaFile.STORAGE_CAMERA: 'camera'}
MEDIA_KINDS = {ListMedia.Request.KIND_ALL: None, ListMedia.Request.KIND_VIDEO: 'video',
               ListMedia.Request.KIND_PHOTO: 'photo'}
MEDIA_KIND_CODES = {'video': MediaFile.KIND_VIDEO, 'photo': MediaFile.KIND_PHOTO}

FIRMWARE_KINDS = {FirmwareImage.KIND_CAMERA: 'camera', FirmwareImage.KIND_GIMBAL: 'gimbal'}
FIRMWARE_KIND_CODES = {v: k for k, v in FIRMWARE_KINDS.items()}
FIRMWARE_POLL_S = 0.5
FIRMWARE_RUNNING = 'running'

UNITS = (('_kbps', 'kbit/s'), ('_hz', 'Hz'), ('_s', 's'), ('_deg', 'deg'), ('_mb', 'MB'))

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
RELIABLE_1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


def ros_enabled(cfg):
    """False when the camera block switches ros.enabled off."""
    return switch_on(get_path(cfg or {}, 'ros.enabled', None))


def _f(v):
    return float(v) if _finite(v) else NAN


def _unsupported(e):
    return any(c.__name__ == 'UnsupportedError' for c in type(e).__mro__)


# camera.py names its Python method or tag before "absent on"; the operator uses the topic or service name.
_ABSENT = re.compile(r'^\S+( yaw)? absent on (.+)$')


def _refused(e):
    return any(c.__name__ == 'RefusedError' for c in type(e).__mro__)


def _condition(e):
    text = str(e).rstrip('.')
    m = _ABSENT.match(text)
    return f'{(m.group(1) or "").strip()} absent on {m.group(2)}'.lstrip() if m else text


def _refusal_text(e):
    """A camera refusal from "refused -" on, without the camera method name before it."""
    return re.sub(r'^\S+  (?=refused - )', '', str(e))


def _unlinked(what):
    return f'{what}  refused - camera disconnected. Restore the link, then call {what} again.'


def _core_text(e):
    """A core reply without the subject before its two spaces."""
    return re.sub(r'^\S+  ', '', str(e))


def _absent_text(e, way_out):
    """A command the model lacks, refused once; way_out only where the camera text names none."""
    line = _condition(e)
    if 'refused - ' in line:
        return f'{line}.'
    line = f'refused - {line}'
    return f'{line}.' if '. ' in line else f'{line}. {way_out}'


def _answer_note(answer):
    """'camera confirmed' of a camera command that returns the reply frame; None otherwise."""
    return answer_text(answer) if isinstance(answer, str) and answer else None


def target_word(value):
    """on, off, refused or absent of one target value a camera capture or record result carries."""
    return 'on' if value in TARGET_OK else str(value)


def allowed_text(setting):
    """Allowed values of a profile setting as SettingValue.allowed spells them."""
    if setting.type == 'bool':
        return 'true|false'
    if setting.values:
        return '|'.join(str(v) for v in setting.values)
    if setting.range:
        return f'{setting.range[0]}..{setting.range[1]}'
    return ''


def unit_of(key):
    for suffix, unit in UNITS:
        if key.endswith(suffix):
            return unit
    return ''


def value_text(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return '' if value is None else str(value)


def parse_value(setting, text):
    """Typed value of a service string for a profile setting; ValueError names the allowed values."""
    raw = str(text).strip()
    if setting.type == 'bool':
        low = raw.lower()
        if low in ('true', '1', 'yes', 'on'):
            return True
        if low in ('false', '0', 'no', 'off'):
            return False
        raise ValueError(f'{setting.name}  {raw!r}, expected true or false')
    if setting.type == 'int':
        try:
            return int(raw)
        except ValueError:
            raise ValueError(f'{setting.name}  {raw!r}, expected {expected_integer(setting)}') from None
    return raw


def expected_integer(setting):
    """'an integer from 0 to 100' of an int profile setting, its values or range in words."""
    if setting.values:
        return f'one of {", ".join(str(v) for v in setting.values)}'
    if setting.range:
        return f'an integer from {setting.range[0]} to {setting.range[1]}'
    return 'an integer'


def step_for_factor(factor, num, per_step):
    """Zoom step whose factor num / (num - per_step * step) is nearest the requested factor."""
    if not (_finite(factor, num, per_step) and factor >= 1.0 and per_step > 0.0):
        return None
    return round(num * (1.0 - 1.0 / factor) / per_step)


def scaled_fov(base_deg, factor):
    """Field of view of a lens at a zoom factor; NaN when either is unknown."""
    if not (_finite(base_deg, factor) and base_deg > 0.0 and factor > 0.0):
        return NAN
    return math.degrees(2.0 * math.atan(math.tan(math.radians(base_deg) / 2.0) / factor))


ZOOM_KINDS = {'none': ZoomState.KIND_NONE, 'digital': ZoomState.KIND_DIGITAL, 'optical': ZoomState.KIND_OPTICAL,
              'hybrid': ZoomState.KIND_HYBRID}


def valid_range(metres):
    return _finite(metres) and RANGE_MIN_M <= metres <= RANGE_MAX_M


def setting_label(key):
    """(label, lens) of a profile setting as the web page shows it."""
    from .web_api import setting_label as web_label
    return web_label(key)


class RequestRefused(Exception):
    """A request refused before any command goes out; the text is the reply message."""


def recording_state(targets, presence=None):
    """RecordingState of state recording_targets; presence is {target: can record}, target_presence(...)['record']."""
    t = targets if isinstance(targets, dict) else {}
    can = presence if isinstance(presence, dict) else {}
    msg = RecordingState()
    for target in ('card', 'host'):
        # A target the camera does not report is off unless the model cannot record on it.
        unreported = RecordingState.STATE_OFF if can.get(target, True) else RecordingState.STATE_ABSENT
        setattr(msg, target, RECORD_STATES.get(str(t.get(target)), unreported))
    msg.host_files = host_files(t)
    msg.refusal = str(t.get('refusal') or '')
    used, cap = t.get('host_dir_used_mb'), t.get('host_dir_max_mb')
    msg.host_dir_used_mb = _f(used)
    msg.host_dir_max_mb = float(cap) if _finite(cap) else 0.0
    return msg


def media_file(row, storage):
    """MediaFile of one media.MediaIndex.list row."""
    msg = MediaFile()
    msg.name = str(row.get('name') or '')
    msg.file = str(row.get('file') or '')
    msg.folder = str(row.get('folder') or '')
    msg.stream = str(row.get('stream') or '')
    msg.storage = storage
    msg.kind = MEDIA_KIND_CODES.get(row.get('kind'), MediaFile.KIND_VIDEO)
    stamp = row.get('stamp')
    if _finite(stamp) and stamp > 0:
        msg.stamp.sec = int(stamp)
        msg.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9)) % 1000000000
    size = row.get('size')
    msg.size_bytes = int(size) if _finite(size) and size >= 0 else 0
    msg.duration_s = _f(row.get('duration'))
    res = row.get('resolution') or ()
    if len(res) == 2 and _finite(res[0]) and _finite(res[1]):
        msg.width, msg.height = int(res[0]), int(res[1])
    return msg


def firmware_image(row, kind=None):
    """FirmwareImage of one firmware_ports image row or server entry."""
    msg = FirmwareImage()
    msg.name = str(row.get('name') or '')
    msg.kind = FIRMWARE_KIND_CODES.get(row.get('kind') or kind, FirmwareImage.KIND_CAMERA)
    msg.version = str(row.get('version') or '')
    msg.file = str(row.get('file') or '')
    msg.url = str(row.get('url') or '')
    size = row.get('size')
    msg.size_bytes = int(size) if _finite(size) and size >= 0 else 0
    msg.sha256 = str(row.get('sha256') or '')
    msg.last_modified = str(row.get('last_modified') or '')
    return msg


def firmware_part(status, kind):
    """FirmwareStatus of one part from a firmware_status reply."""
    msg = FirmwareStatus()
    msg.kind = FIRMWARE_KIND_CODES[kind]
    part = status.get(f'{kind}_firmware') or {}
    msg.installed = str(part.get('installed') or '')
    if part.get('entry'):
        msg.entry = [firmware_image(part['entry'], kind)]
    msg.stored = [firmware_image(r, kind) for r in status.get('images') or () if r and r.get('kind') == kind]
    msg.update_offered = bool(part.get('offered'))
    latest = (status.get('latest') or {}).get(kind) or {}
    if latest.get('version'):
        msg.latest = [firmware_image(latest, kind)]
    msg.server_message = str(latest.get('offline') or '')
    return msg


def host_files(result):
    """Host files of a capture or record result: every stream's file, else the one file."""
    if not isinstance(result, dict):
        return []
    files = result.get('host_files')
    if isinstance(files, (list, tuple)):
        return [str(f) for f in files if f]
    one = str(result.get('host_file') or '')
    return [one] if one else []


class LocalControl:
    """The ControlPlaneClient calls of the album and firmware services, answered by the in-process control plane."""

    timeout_s = 0.0

    def __init__(self, handle):
        self._handle = handle

    def call(self, op, args=None, timeout_s=None):
        from .control_plane import remote_error
        reply = self._handle(op, dict(args or {})) or {}
        if not reply.get('ok'):
            raise remote_error(reply)
        return reply.get('result')

    def media_access(self, camera):
        return dict(self.call('media_access', {'camera': camera}) or {})


def _media_text(e):
    """A media refusal without the media <op> subject the web layer prints."""
    return re.sub(r'^media(?: \w+)?  ', '', str(getattr(e, 'message', None) or e))


class RosCamera:
    """Topics, services and parameters of the camera surface for one SkydroidCamera."""

    def __init__(self, node, name, camera, profile, cfg=None, vehicle_state=None, pointer=None, ai=None,
                 control=None, workspace_root=None, relay_url=None, calibrations_dir=None, names=None):
        """vehicle_state is the TF vehicle state; the ROS surface reads no MAVLink vehicle data.

        relay_url(stream) gives the relay URL of a stream every client shares, '' while the relay is down; names is
        the camera's ros_naming.Names, else built from cfg.
        """
        cfg = cfg or {}
        self._control = LocalControl(control) if callable(control) else None
        self._root = Path(workspace_root) if workspace_root else None
        self._calibrations_dir = calibrations_dir
        self._album_index = None
        self._album_folder = None
        self._album_lock = threading.Lock()
        self._card_listed = None
        rec = cfg.get('recording') if isinstance(cfg.get('recording'), dict) else {}
        self._recording_folder = str(rec.get('folder') or RECORDING_DEFAULTS['folder'])
        media_cfg = cfg.get('media') if isinstance(cfg.get('media'), dict) else {}
        self._media_cache_mb = media_cfg.get('cache_mb')
        self._push_action = None
        tf_cfg = cfg.get('tf') if isinstance(cfg.get('tf'), dict) else {}
        self._tf_child = str(cfg.get('tf.child_frame', tf_cfg.get('child_frame', '')) or '')
        self.node = node
        self.name = name
        self.camera = camera
        self.profile = profile
        self.vehicle = vehicle_state
        self.pointer = pointer
        self._relay_url = relay_url
        self.names = names if names is not None else Names(cfg, name, profile)
        self.ns = self.names.namespace
        self.param_prefix = f'{self.names.param_prefix}.settings.'
        self.enabled = ros_enabled(cfg)
        streams = ((cfg.get('video') or {}).get('streams') or {}) if isinstance(cfg.get('video'), dict) else {}
        # The calibration file each stream's camera file names; the running stream reads that file directly.
        self._calibration_keys = {s: str(e.get('calibration') or '') for s, e in streams.items() if isinstance(e, dict)}
        self._log = node.get_logger().get_child(name)
        self._clock = time.monotonic
        self._param_lock = threading.RLock()
        self._syncing = False
        self._was_connected = False
        self._last_recording = None
        self._ai = None
        self._features = camera_features(profile)
        self._presence = target_presence(profile)
        # recording.card and recording.host exist only with the core, which writes the camera file.
        if self._control is not None:
            from .web_api import record_select_of
            picks = record_select_of(profile)
        else:
            picks = ()
        self._select_names = {self._pname(f'recording.{t}'): t for t in picks}
        self._select_seen = None
        self._zoom_kind = ZOOM_KINDS[profiles.zoom_kind_of(profile)]
        if not self.enabled:
            return

        self._cmd_group = MutuallyExclusiveCallbackGroup()
        self._srv_group = MutuallyExclusiveCallbackGroup()
        self._media_group = MutuallyExclusiveCallbackGroup()
        self._firmware_group = MutuallyExclusiveCallbackGroup()
        self.status_group = MutuallyExclusiveCallbackGroup()

        t = self._topic
        on = self.names.on

        def has(feature, rel=None):
            return (feature is None or bool(self._features.get(feature))) and (rel is None or on(rel))

        def pub(msg_type, rel, qos, feature=None):
            return node.create_publisher(msg_type, t(rel), qos) if has(feature, rel) else None
        self._status_pub = pub(DiagnosticArray, 'status', 10)
        self._rec_pub = pub(Bool, 'recording', 10, 'record')
        self._cam_status_pub = pub(CameraStatus, 'camera/status', RELIABLE_1)
        self._settings_pub = pub(CameraSettings, 'camera/settings', LATCHED, 'settings')
        self._zoom_pub = pub(ZoomState, 'camera/zoom', LATCHED, 'zoom_steps')
        self._captured_pub = pub(ImageCaptured, 'camera/image_captured', 10, 'capture')
        self._track_pub = pub(TrackStatus, 'camera/track/status', 10, 'track_status')
        self._targets_pub = pub(TrackTargets, 'camera/track/targets', 10, 'track_targets')
        self._landing_pub = pub(LandingDetection, 'camera/landing', 10, 'landing')
        self._range_pub = pub(Range, 'rangefinder/range', 10, 'rangefinder')
        self._target_pub = pub(PointStamped, 'rangefinder/target', 10, 'rangefinder')

        g = self._cmd_group
        if has('zoom', 'zoom_cmd'):
            node.create_subscription(String, t('zoom_cmd'), self._on_zoom_cmd, 10, callback_group=g)
        if has('zoom', 'camera/zoom_rate'):
            # The camera's zoom command timeout stops a zoom rate without a newer message.
            node.create_subscription(Float32, t('camera/zoom_rate'), self._on_zoom_rate, 10, callback_group=g)
        if has('track_point', 'camera/track/point'):
            node.create_subscription(Point, t('camera/track/point'), self._on_track_point, 10, callback_group=g)

        services = (
            ('capture', Trigger, 'capture', self._srv_capture_trigger),
            ('capture', Capture, 'camera/capture', self._srv_capture),
            ('capture', Trigger, 'camera/capture_stop', self._answered(camera.capture_stop, 'camera/capture_stop')),
            ('capture', CaptureTo, 'camera/capture_to', self._srv_capture_to),
            ('record', SetBool, 'record', self._srv_record('record')),
            ('record', SetBool, 'camera/record', self._srv_record('camera/record')),
            ('record', Trigger, 'record_toggle', self._srv_record_toggle),
            ('record', RecordTo, 'camera/record_to', self._srv_record_to),
            ('zoom_steps', SetZoom, 'camera/set_zoom', self._srv_set_zoom),
            ('palette', SetPalette, 'camera/set_palette', self._srv_set_palette),
            ('settings', GetSetting, 'camera/get_setting', self._srv_get_setting),
            ('settings', SetSetting, 'camera/set_setting', self._srv_set_setting),
            ('settings', SetSettings, 'camera/set_settings', self._srv_set_settings),
            ('settings', ListSettings, 'camera/list_settings', self._srv_list_settings),
            ('vignetting', Trigger, 'camera/correct_vignetting',
             self._answered(camera.correct_vignetting, 'camera/correct_vignetting')),
            ('track_start', TrackStart, 'camera/track/start', self._srv_track_start),
            ('track_stop', Trigger, 'camera/track/stop', self._srv_track_stop),
            ('ai_enable', SetBool, 'camera/track/ai_enable', self._srv_ai_enable),
            ('rangefinder', MeasureRange, 'rangefinder/measure', self._srv_measure),
            ('rangefinder', SetBool, 'rangefinder/enable', self._srv_ranging),
            (None, GetSystemInfo, 'system/info', self._srv_system_info),
            ('network_set', SetNetwork, 'network/set', self._srv_set_network),
            ('network_reset', Trigger, 'network/reset', self._maintenance('network/reset', camera.network_reset)),
            ('reboot', Trigger, 'camera/reboot', self._maintenance('camera/reboot', camera.reboot,
                                                                   note='call refresh, check camera/settings')),
            ('sync_time', Trigger, 'sync_time', self._answered(camera.sync_time, 'sync_time')),
            (None, Trigger, 'refresh', self._srv_refresh),
        )
        s = self._srv_group
        for feature, srv_type, rel, handler in services:
            if has(feature, rel):
                node.create_service(srv_type, t(rel), handler, callback_group=s)
        for stream in calibration_streams(profile):
            if on(f'{stream}/set_camera_info'):
                node.create_service(SetCameraInfo, t(f'{stream}/set_camera_info'),
                                    self._srv_set_camera_info(stream), callback_group=s)
        if self._control is not None:
            self._create_album_and_firmware()

        hook = getattr(camera, 'on_event', None)
        if callable(hook):
            hook(self._on_camera_event)
        if ai is not None:
            self.attach_ai(ai)

    def calibration_file(self, stream):
        """<camera>_<stream>.yaml in the calibrations folder of the config root."""
        return calibration_path(self.name, stream, self._calibrations_dir)

    def _srv_set_camera_info(self, stream):
        """Stores a committed calibration with the image orientation current at the commit."""
        rel = f'{stream}/set_camera_info'

        def refuse(resp, condition, way_out):
            resp.success = False
            resp.status_message = f'{rel}  refused - {condition}. {way_out}'
            return resp

        def handler(req, resp):
            ci = req.camera_info
            path = self.calibration_file(stream)
            k = [float(v) for v in ci.k]
            if not (ci.width > 0 and ci.height > 0 and k[0] > 0 and k[4] > 0 and k[8] == 1.0):
                return refuse(resp, 'camera_info has no image size or focal length', 'Commit a solved calibration.')
            orientation = cal.current_orientation(self._state())
            info = {'width': int(ci.width), 'height': int(ci.height), 'camera_name': f'{self.name}_{stream}',
                    'distortion_model': ci.distortion_model or 'plumb_bob', 'K': k,
                    'D': [float(v) for v in ci.d], 'R': [float(v) for v in ci.r], 'P': [float(v) for v in ci.p]}
            text = cal.info_text(info, orientation)
            try:
                if self._control is not None:
                    # The core writes every settings file; the ROS adapter only passes it the text.
                    stored = self._control.call('calibration_store', {'camera': self.name, 'stream': stream,
                                                                      'text': text}) or {}
                    path = Path(stored.get('path') or path)
                else:
                    cal.write_atomic(path, text)
            except OSError as e:
                return refuse(resp, f'not stored, {e.strerror or e}', 'Check the calibrations folder.')
            except Exception as e:
                resp.success = False
                resp.status_message = f'{rel}  {e}'
                return resp
            o = orientation
            resp.success = True
            hint = '' if self._calibration_keys.get(stream) == path.name else \
                f' Set video.streams.{stream}.calibration to {path.name}, then restart the camera to publish it.'
            resp.status_message = (f'{rel}  {path.name} stored, {info["width"]}x{info["height"]}, '
                                   f'quarter turns {o.quarter_turns}, mirror {str(o.mirror).lower()}.{hint}')
            return resp
        return handler

    def _topic(self, rel):
        return self.names.resolve(rel)

    def _pname(self, key):
        return f'{self.names.param_prefix}.{key}'

    def _frame(self, suffix):
        """TF frame name of this camera as the TF tree names it; camera_link is the child frame."""
        if suffix == 'rangefinder':
            return self.names.rangefinder_frame
        if suffix.endswith('_optical'):
            return self.names.optical_frame(suffix[:-len('_optical')])
        pname = self._pname('tf.child_frame')
        child = self.node.get_parameter(pname).value if self.node.has_parameter(pname) else self._tf_child
        return child_frame_of(self.name, child)

    def start(self):
        """Declares the settings parameters from the camera's current values; writes nothing to the camera."""
        if not self.enabled:
            return
        self._declare_parameters()
        self.node.add_on_set_parameters_callback(self._on_set_parameters)
        self._publish_settings()

    def stop(self):
        if not self.enabled:
            return
        try:
            self.node.remove_on_set_parameters_callback(self._on_set_parameters)
        except ValueError:
            pass
        action, self._push_action = self._push_action, None
        if action is not None:
            # destroy_node skips action servers; one not destroyed retains the DDS participant until garbage collection.
            action.destroy()

    def attach_ai(self, channel):
        """Routes the AI channel results into camera/track/status, camera/track/targets and camera/landing."""
        self._ai = channel
        if not self.enabled:
            return
        prev_result = getattr(channel, 'on_track_result', None)
        prev_targets = getattr(channel, 'on_targets', None)
        prev_landing = getattr(channel, 'on_landing', None)

        def on_result(result):
            if prev_result is not None:
                prev_result(result)
            self._on_ai_result(result)

        def on_targets(targets):
            if prev_targets is not None:
                prev_targets(targets)
            self._on_ai_targets(targets)

        def on_landing(result):
            if prev_landing is not None:
                prev_landing(result)
            self._on_ai_landing(result)
        channel.on_track_result = on_result
        channel.on_targets = on_targets
        if self._landing_pub is not None:
            channel.on_landing = on_landing

    def _settings(self):
        """Profile settings without the retired keys, which are neither parameters nor list entries."""
        return {k: s for k, s in self.profile.settings.items() if k not in RETIRED_SETTINGS}

    def _declare_parameters(self):
        state = self._state()
        cached = state.get('settings') or {}
        for key, setting in self._settings().items():
            pname = self.param_prefix + key
            if self.node.has_parameter(pname):
                continue
            value = cached.get(key)
            if value is None:
                value = setting.default
            if value is not None:
                self.node.declare_parameter(pname, value)
        chosen = self._select_values(state)
        for pname, target in self._select_names.items():
            if not self.node.has_parameter(pname):
                self.node.declare_parameter(pname, chosen[target])

    def _select_values(self, state):
        """{card, host} the camera's bare capture and record take: the core's selection, else the camera file."""
        chosen = state.get('recording_select')
        if not isinstance(chosen, dict):
            rec = getattr(self.camera, 'recording', None)
            chosen = rec if isinstance(rec, dict) else {}
        return {t: bool(chosen.get(t, RECORDING_DEFAULTS[t])) for t in ('card', 'host')}

    def _state(self):
        try:
            return dict(self.camera.state)
        except Exception:
            return {}

    def _alive(self):
        # SIGINT invalidates the context before shutdown stops the camera threads that call back here.
        try:
            return self.node.context.ok()
        except Exception:
            return False

    def _stamp(self):
        return self.node.get_clock().now().to_msg()

    def _on_set_parameters(self, params):
        mine = [p for p in params if p.name.startswith(self.param_prefix)]
        picks = [p for p in params if p.name in self._select_names]
        if not mine and not picks:
            return SetParametersResult(successful=True)
        with self._param_lock:
            if self._syncing:
                return SetParametersResult(successful=True)
            for p in picks:
                if not isinstance(p.value, bool):
                    reason = f'{p.name}  {p.value!r} refused - not a bool. Send true or false.'
                    return SetParametersResult(successful=False, reason=reason)
            values = {self._select_names[p.name]: p.value for p in picks}
            return self._apply_parameters(mine, then=(lambda: self._write_select(values)) if values else None)

    def _write_select(self, values):
        """'' once the core applied and saved {card, host}, else its refusal after the parameter names."""
        names = [self._pname(f'recording.{t}') for t in values]
        try:
            self._control.call('record_select', {'camera': self.name, 'values': dict(values)})
        except Exception as e:
            return f'{" and ".join(names)}  {_core_text(e)}'
        for pname, value in zip(names, values.values()):
            self._log.info(f'{pname}  {value_text(value)}')
        return ''

    def _apply_parameters(self, mine, then=None):
        """Writes the settings of a batch, then runs then; a reason from then rolls the settings back."""
        settings = self._settings()
        for p in mine:
            key = p.name[len(self.param_prefix):]
            setting = settings.get(key)
            if setting is None:
                return SetParametersResult(successful=False,
                                           reason=f'{p.name}  unknown setting for profile {self.profile.model}')
            try:
                profiles.validate(setting, p.value)
            except ValueError as e:
                return SetParametersResult(successful=False, reason=str(e))
        applied = []
        for p in mine:
            key = p.name[len(self.param_prefix):]
            previous = self.node.get_parameter(p.name).value if self.node.has_parameter(p.name) else None
            try:
                self.camera.set_setting(key, p.value)
            except Exception as e:
                self._roll_back(applied)
                return SetParametersResult(successful=False, reason=f'{p.name}  {e}')
            applied.append((key, previous))
            self._log.info(f'{p.name}  {p.value}')
        reason = then() if then is not None else ''
        if reason:
            self._roll_back(applied)
        if applied:
            self._publish_settings()
        return SetParametersResult(successful=not reason, reason=reason)

    def _roll_back(self, applied):
        """Writes the previous values back for settings this batch already applied."""
        for key, previous in reversed(applied):
            if previous is None:
                continue
            try:
                self.camera.set_setting(key, previous)
            except Exception as e:
                self._log.warning(f'{self.param_prefix}{key}  roll back to {previous} failed, {e}')

    def _sync_parameters(self):
        """Copies the camera's re-read values into the settings parameters without writing back."""
        updates = []
        cached = self._state().get('settings') or {}
        for key in self._settings():
            pname = self.param_prefix + key
            value = cached.get(key)
            if value is None or not self.node.has_parameter(pname):
                continue
            if self.node.get_parameter(pname).value != value:
                updates.append(Parameter(pname, value=value))
        self._set_unwritten(updates, f'{self.param_prefix}*')

    def _sync_select(self, chosen):
        """Copies a target box change of the core state into recording.card and recording.host."""
        # Only a change of the state is copied: the state can lag a write this surface made.
        if not self._select_names or not isinstance(chosen, dict) or chosen == self._select_seen:
            return
        self._select_seen = dict(chosen)
        with self._param_lock:
            updates = [Parameter(pname, value=chosen[t]) for pname, t in self._select_names.items()
                       if isinstance(chosen.get(t), bool) and self.node.has_parameter(pname)
                       and self.node.get_parameter(pname).value != chosen[t]]
            self._set_unwritten(updates, self._pname('recording.*'))

    def _set_unwritten(self, updates, what):
        """Sets parameters to values the core already holds; the set callback writes nothing back."""
        if not updates:
            return
        with self._param_lock:
            self._syncing = True
            try:
                for r, p in zip(self.node.set_parameters(updates), updates):
                    if not r.successful:
                        self._log.warning(f'{p.name}  {r.reason}')
            except Exception as e:
                self._log.warning(f'{what}  {e}')
            finally:
                self._syncing = False

    def _on_camera_event(self, name, payload):
        if not self._alive():
            return
        try:
            if name == 'zoom':
                self._publish_zoom(payload if isinstance(payload, dict) else None)
            elif name == 'capture':
                self._publish_captured(payload if isinstance(payload, dict) else {'index': payload})
                self._publish_camera_status(self._state())
            elif name == 'record':
                on = payload.get('recording') if isinstance(payload, dict) else payload
                self._publish_recording(on)
                self._publish_camera_status(self._state())
            elif name == 'track':
                if isinstance(payload, dict) and not (payload.get('source') == 'ai' and self._ai is not None):
                    self._publish_track(payload)
            elif name == 'range':
                metres = payload.get('range_m') if isinstance(payload, dict) else payload
                self._publish_range(metres)
            elif name == 'settings':
                self._publish_settings()
            elif name in ('link_up', 'link_down'):
                self._publish_camera_status(self._state())
        except Exception as e:
            self._log.warning(f'{self.ns}  event {name} {e}', throttle_duration_sec=5.0)

    def publish_status(self):
        """Publishes the camera state stored in the core; the core's status poller reads the camera."""
        if not self.enabled:
            return
        state = self._state()
        # A link-up reads the camera's settings into the parameters; nothing is written back.
        connected = bool(state.get('connected'))
        if connected and not self._was_connected:
            self._sync_parameters()
            self._publish_settings()
            self._publish_zoom(None)
        self._was_connected = connected
        self._sync_select(state.get('recording_select'))
        self._publish_recording(state.get('recording'), force=True)
        self._publish_camera_status(state)

        st = DiagnosticStatus()
        st.name = self.names.status_name
        st.hardware_id = str(state.get('model') or self.profile.model)
        age = state.get('attitude_age_s')
        fault = GIMBAL_FAULTS.get(state.get('gimbal_state') or '')
        if not connected:
            st.level = DiagnosticStatus.ERROR
            st.message = 'disconnected'
        elif fault:
            st.level = DiagnosticStatus.ERROR
            st.message = fault
        elif 'GAA' in self.profile.supports and _finite(age) and age > ATTITUDE_STALE_S:
            st.level = DiagnosticStatus.WARN
            st.message = f'attitude  {age:.1f} s old, expected under {ATTITUDE_STALE_S:.1f}'
        else:
            st.level = DiagnosticStatus.OK
            st.message = 'ok'
        st.values = self._key_values(state)
        arr = DiagnosticArray()
        arr.header.stamp = self._stamp()
        arr.status = [st]
        if self._status_pub is not None:
            self._status_pub.publish(arr)

    def _key_values(self, state):
        kv = []
        for k, v in state.items():
            if k in ('yaw', 'pitch') and isinstance(v, float):
                v = flu_deg(v)
            elif k == 'limits' and isinstance(v, dict):
                v = {lk: [flu_deg(lv[1]), flu_deg(lv[0])] for lk, lv in v.items()}
            if k == 'settings' and isinstance(v, dict):
                kv.extend(KeyValue(key=f'settings.{sk}', value=str(sv)) for sk, sv in sorted(v.items()))
            elif isinstance(v, float):
                kv.append(KeyValue(key=k, value=f'{v:.2f}'))
            else:
                kv.append(KeyValue(key=k, value=str(v)))
        for n, u in sorted(self._stream_urls().items()):
            kv.append(KeyValue(key=f'stream.{n}', value=self._relay(n)))
            kv.append(KeyValue(key=f'camera_stream.{n}', value=u))
        if self.vehicle is not None:
            taken = self.vehicle.snapshot().taken
            kv.append(KeyValue(key='state.attitude_age_s', value=f'{self.vehicle.attitude_age_s(taken):.2f}'))
            kv.append(KeyValue(key='state.position_age_s', value=f'{self.vehicle.position_age_s(taken):.2f}'))
        if self.pointer is not None:
            try:
                code = self.pointer.mode_code
                kv.append(KeyValue(key='pointing.mode', value=POINTING_NAMES.get(code, str(code))))
            except Exception:
                pass
        return kv

    def _relay(self, stream):
        fn = self._relay_url
        if not callable(fn):
            return ''
        try:
            return str(fn(stream) or '')
        except Exception:
            return ''

    def _stream_urls(self):
        try:
            urls = self.camera.stream_urls
        except Exception:
            return {}
        return dict(urls) if isinstance(urls, dict) else {}

    def _publish_camera_status(self, state):
        msg = CameraStatus()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self._frame('camera_link')
        msg.connected = bool(state.get('connected'))
        msg.model = str(state.get('model') or '')
        msg.firmware = str(state.get('firmware') or '')
        msg.hardware = str(state.get('hardware') or '')
        msg.gimbal_version = str(state.get('gimbal_version') or '')
        msg.uid = str(state.get('uid') or '')
        msg.ip = str(state.get('ip') or getattr(self.camera, 'ip', '') or '')
        msg.streams = [CameraStream(name=str(n), url=self._relay(n), camera_url=str(u))
                       for n, u in sorted(self._stream_urls().items())]
        msg.record = recording_state(state.get('recording_targets'), self._presence['record'])
        msg.recording = bool(state.get('recording'))
        since = state.get('recording_since_mono')
        msg.recording_time_s = (float(max(0.0, self._clock() - since))
                                if msg.recording and _finite(since) else 0.0)
        msg.sd_present = bool(state.get('sd_present', bool(state.get('sd_total_mb'))))
        msg.sd_total_mb = max(0, int(state.get('sd_total_mb') or 0))
        msg.sd_free_mb = max(0, int(state.get('sd_free_mb') or 0))
        msg.image_count = max(0, int(state.get('image_count') or 0))
        msg.interval_capture_active = bool(state.get('interval_active'))
        interval = state.get('interval_s')
        msg.interval_s = float(interval) if msg.interval_capture_active and _finite(interval) else 0.0
        exposure = state.get('exposure_us')
        msg.exposure_us = int(exposure) if _finite(exposure) and 0 <= exposure < 2 ** 31 else -1
        msg.last_error = str(state.get('last_error') or '')
        if self._cam_status_pub is not None:
            self._cam_status_pub.publish(msg)

    def _publish_recording(self, recording, force=False):
        if recording is None:
            return
        recording = bool(recording)
        if self._rec_pub is not None and (force or recording != self._last_recording):
            self._rec_pub.publish(Bool(data=recording))
        self._last_recording = recording

    def setting_values(self):
        cached = self._state().get('settings') or {}
        return [self._setting_value(key, setting, cached.get(key)) for key, setting in self._settings().items()]

    @staticmethod
    def _setting_value(key, setting, value):
        """SettingValue of a profile setting; the profile default stands in for an unread value."""
        label, lens = getattr(setting, 'label', None), getattr(setting, 'lens', None)
        if label is None or lens is None:
            label, lens = setting_label(key)
        return SettingValue(key=key, value=value_text(setting.default if value is None else value),
                            allowed=allowed_text(setting), unit=unit_of(key), label=str(label), lens=str(lens))

    def _publish_settings(self):
        if self._settings_pub is None:
            return
        msg = CameraSettings()
        msg.header.stamp = self._stamp()
        msg.settings = self.setting_values()
        self._settings_pub.publish(msg)

    def _zoom_numbers(self):
        """step_max and the factor formula (num, per_step) from the profile, else from the state."""
        zf = getattr(self.profile, 'zoom_factor', None)
        num = per = None
        if isinstance(zf, dict):
            num, per = zf.get('num'), zf.get('per_step')
        step_max = getattr(self.profile, 'zoom_step_max', None)
        if step_max is None:
            step_max = self._state().get('zoom_step_max')
        return (int(step_max) if _finite(step_max) else None), num, per

    def _zoom_msg(self, step, factor, lens):
        step_max, num, per = self._zoom_numbers()
        msg = ZoomState()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self._frame('camera_link')
        msg.step = int(step) if _finite(step) else 0
        msg.step_max = int(step_max or 0)
        if not _finite(factor):
            factor = pt.zoom_factor(msg.step, num, per)
        msg.factor = _f(factor)
        msg.lens = ZoomState.LENS_TELE if lens == 'tele' else ZoomState.LENS_WIDE
        msg.kind = self._zoom_kind
        optics = (getattr(self.profile, 'streams', None) or {}).get('visible') or {}
        f = msg.factor if _finite(msg.factor) else (1.0 if msg.step == 0 else NAN)
        msg.hfov_deg = scaled_fov(optics.get('hfov_deg'), f)
        msg.vfov_deg = scaled_fov(optics.get('vfov_deg'), f)
        return msg

    def _publish_zoom(self, payload):
        state = self._state()
        p = payload or {}
        step = p.get('step', state.get('zoom_step'))
        factor = p.get('factor', state.get('zoom_factor'))
        lens = p.get('lens', state.get('lens'))
        if step is None or self._zoom_pub is None:
            return
        self._zoom_pub.publish(self._zoom_msg(step, factor, lens))

    def _read_zoom(self):
        msg = self._zoom_msg(*self.camera.read_zoom())
        if self._zoom_pub is not None:
            self._zoom_pub.publish(msg)
        return msg

    def _on_zoom_cmd(self, msg):
        cmd = msg.data.strip().lower()
        if cmd in ZOOM_CMD_PRESETS and not self._features.get('zoom_steps'):
            self._log.warning(f'{self._topic("zoom_cmd")}  {cmd} refused - {self.profile.model} zooms in and out only. '
                              'Send in or out.', throttle_duration_sec=2.0)
            return
        if cmd in ZOOM_CMD_PRESETS:
            fn, arg = self.camera.zoom_preset, ('original' if cmd == '0x' else cmd)
        elif cmd in ('in', 'out'):
            fn, arg = self.camera.zoom_step, cmd
        elif cmd in ('tele', 'wide'):
            fn, arg = self.camera.set_lens, cmd
        else:
            self._log.warning(f'{self._topic("zoom_cmd")}  {cmd!r} unknown, expected one of '
                              f'{list(ZOOM_CMD_PRESETS) + ["in", "out", "tele", "wide"]}',
                              throttle_duration_sec=2.0)
            return
        self._guard('zoom_cmd', fn, arg)

    def _on_zoom_rate(self, msg):
        v = float(msg.data)
        direction = 0 if not _finite(v) or v == 0.0 else (1 if v > 0.0 else -1)
        self._guard('camera/zoom_rate', self.camera.zoom_continuous, direction)

    def _srv_set_zoom(self, req, resp):
        what = 'camera/set_zoom'
        resp.step = 0
        resp.factor = NAN
        timeout = float(req.timeout_s) if _finite(req.timeout_s) and req.timeout_s > 0.0 else ZOOM_TIMEOUT_S
        step_max, num, per = self._zoom_numbers()
        v = float(req.value)
        target = None
        try:
            if req.type == SetZoom.Request.TYPE_PRESET:
                n = int(round(v)) if _finite(v) else -1
                if n not in ZOOM_PRESETS:
                    return self._refuse(resp, what, f'preset {v:g} unknown', 'Send 0 for original or 1 to 4.')
                self.camera.zoom_preset(ZOOM_PRESETS[n])
            elif req.type == SetZoom.Request.TYPE_LENS:
                if req.value not in (ZoomState.LENS_WIDE, ZoomState.LENS_TELE):
                    return self._refuse(resp, what, f'lens {v:g} unknown', 'Send 0 wide or 1 tele.')
                self.camera.set_lens('tele' if int(v) == ZoomState.LENS_TELE else 'wide')
            elif req.type in (SetZoom.Request.TYPE_STEP, SetZoom.Request.TYPE_FACTOR, SetZoom.Request.TYPE_PERCENT):
                if not step_max:
                    return self._refuse(resp, what, f'{self.profile.model} has no zoom step',
                                        'Send TYPE_PRESET or zoom_cmd.')
                if req.type == SetZoom.Request.TYPE_STEP:
                    target = int(round(v)) if _finite(v) else None
                elif req.type == SetZoom.Request.TYPE_PERCENT:
                    target = round(v / 100.0 * step_max) if _finite(v) and 0.0 <= v <= 100.0 else None
                    if target is None:
                        return self._refuse(resp, what, f'percent {v:g} out of range', 'Send 0 to 100.')
                else:
                    target = step_for_factor(v, num, per)
                    if target is None:
                        return self._refuse(resp, what, f'factor {v:g} has no step on {self.profile.model}',
                                            'Send TYPE_STEP or TYPE_PERCENT.')
                if target is None or not 0 <= target <= step_max:
                    if req.type == SetZoom.Request.TYPE_FACTOR:
                        return self._refuse(resp, what, f'factor {v:g} out of range',
                                            f'Send a factor from 1 to {pt.zoom_factor(step_max, num, per):.1f}.')
                    return self._refuse(resp, what, f'step {v:g} out of range',
                                        f'Send a step from 0 to {step_max}.')
                if req.type == SetZoom.Request.TYPE_FACTOR and self._ai_has('zoom_ratio'):
                    self._zoom_ratio(v, target, timeout)
                else:
                    self.camera.zoom_to_step(target, timeout)
            else:
                return self._refuse(resp, what, f'type {req.type} unknown', 'Send one of SetZoom TYPE_*.')
            zoom = self._read_zoom()
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        resp.step = zoom.step
        resp.factor = zoom.factor
        if target is not None and resp.step != target:
            resp.success = False
            resp.message = f'{what}  step {resp.step}, target {target}, not reached in {timeout:g} s'
        else:
            resp.success = True
            resp.message = ''
        return resp

    def _ai_has(self, function):
        ai = getattr(self.profile, 'ai', None) or {}
        return self._ai is not None and function in ai.get('functions', ())

    def _zoom_ratio(self, factor, target, timeout):
        """Absolute zoom factor, held until the zoom step reads target or timeout."""
        self._ai.zoom_ratio(factor)
        deadline = time.monotonic() + timeout
        while self.camera.read_zoom()[0] != target and time.monotonic() < deadline:
            time.sleep(0.1)

    def _srv_set_palette(self, req, resp):
        what = 'camera/set_palette'
        name = PALETTES.get(req.palette)
        if name is None:
            return self._refuse(resp, what, f'palette {req.palette} unknown',
                                f'Send one of {sorted(PALETTES)}.')
        try:
            self.camera.set_palette(name)
        except Exception as e:
            resp.success = False
            resp.message = f'{what}  {e}' if _refused(e) else self._failed(what, e)
            return resp
        self._after_settings_write()
        resp.success = True
        resp.message = ''
        return resp

    def _typed(self, key, text):
        setting = self._settings().get(key)
        if setting is None:
            raise KeyError(f'{key}  unknown setting for profile {self.profile.model}')
        if key == 'awb' and str(text).strip().lower() in AWB_NUDGES:
            return str(text).strip().lower()
        value = parse_value(setting, text)
        profiles.validate(setting, value)
        return value

    def _srv_set_setting(self, req, resp):
        what = 'camera/set_setting'
        resp.applied = ''
        key = req.key.strip()
        try:
            value = self._typed(key, req.value)
        except (KeyError, ValueError) as e:
            return self._refuse(resp, what, str(e).strip("'"), 'Call camera/list_settings for the keys and values.')
        try:
            applied = self.camera.set_setting(key, value)
        except Exception as e:
            resp.success = False
            # A value the camera reads back otherwise is not applied, in the core's words.
            resp.message = f'{what}  {e}' if _refused(e) else self._failed(what, e)
            return resp
        self._after_settings_write()
        resp.success = True
        resp.message = ''
        resp.applied = value_text(value if applied is None else applied)
        return resp

    def _srv_set_settings(self, req, resp):
        what = 'camera/set_settings'
        failed, reasons, mapping, applied = [], [], {}, []
        settings = self._settings()
        for sv in req.settings:
            key = sv.key.strip()
            try:
                mapping[key] = self._typed(key, sv.value)
            except (KeyError, ValueError) as e:
                failed.append(key)
                reasons.append(str(e).strip("'"))
        if mapping:
            try:
                results = self.camera.set_settings(mapping) or {}
            except Exception as e:
                failed.extend(mapping)
                reasons.append(self._failed(what, e))
                results = {}
            for key, (ok, value) in results.items():
                if not ok:
                    failed.append(key)
                    reasons.append(f'{key}  {value}')
                    continue
                applied.append(self._setting_value(key, settings[key], value))
            self._after_settings_write()
        resp.applied = applied
        resp.failed_keys = failed
        resp.success = not failed
        resp.message = '' if not failed else f'{what}  ' + '; '.join(reasons)
        return resp

    def _srv_list_settings(self, req, resp):
        what = 'camera/list_settings'
        resp.success, resp.message = True, ''
        if req.reload:
            try:
                self.camera.refresh()
                if not self._state().get('connected'):
                    resp.success, resp.message = False, f'{what}  reload failed, {self._error()}'
            except Exception as e:
                resp.success, resp.message = False, self._failed(what, e)
            self._after_settings_write()
        resp.settings = self.setting_values()
        return resp

    def _srv_get_setting(self, req, resp):
        what = 'camera/get_setting'
        key = req.key.strip()
        setting = self._settings().get(key)
        resp.setting = SettingValue(key=key)
        if setting is None:
            return self._refuse(resp, what, f'{key} unknown setting for profile {self.profile.model}',
                                'Call camera/list_settings for the keys.')
        try:
            value = self.camera.read_setting(key)
            # A late or missing reply, such as the C12 encoder read, keeps the last known value, else the model default.
            if value is None:
                value = (self._state().get('settings') or {}).get(key)
            if value is None:
                value = getattr(setting, 'default', None)
            resp.message = '' if value is not None else f'{what}  {key} no reply'
        except Exception as e:
            value = None
            resp.message = self._failed(what, e)
        resp.success = value is not None
        resp.setting = self._setting_value(key, setting, value)
        if value is None:
            resp.setting.value = ''
        return resp

    def _after_settings_write(self):
        self._sync_parameters()
        self._publish_settings()

    def _srv_refresh(self, _req, resp):
        try:
            self.camera.refresh()
            self._after_settings_write()
            resp.success = bool(self._state().get('connected'))
            resp.message = 'refresh  ok' if resp.success else f'refresh  failed, {self._error()}'
        except Exception as e:
            resp.success = False
            resp.message = self._failed('refresh', e)
        return resp

    @staticmethod
    def _photo_targets(result):
        """(success, index, text) of a camera.capture result; the text names only the targets the photo went to."""
        if isinstance(result, dict):
            words = {t: 'absent' if result.get(t) is None else target_word(result.get(t)) for t in ('card', 'host')}
            # off is a target the photo was not asked to take, absent one the model lacks.
            taken = [t for t in ('card', 'host') if words[t] not in ('off', 'absent')]
            ok = bool(taken) and all(words[t] == 'on' for t in taken)
            files = ' '.join(host_files(result)) if words['host'] == 'on' else ''
            text = ', '.join(f'{t} {words[t]}' + (f' {files}' if t == 'host' and files else '')
                             for t in taken)
            refusal = str(result.get('refusal') or '')
            index = result.get('index')
            return ok, index, f'{text}. {refusal}' if refusal and text else (refusal or text)
        return result is not False, result, ''

    def _srv_capture_trigger(self, _req, resp):
        try:
            result = self.camera.capture()
        except Exception as e:
            resp.success = False
            resp.message = f'capture  {e}' if _refused(e) else self._failed('capture', e)
            return resp
        resp.success, _index, text = self._photo_targets(result)
        if not resp.success:
            resp.message = f'capture  failed, {text or self._error()}'
        else:
            resp.message = 'capture  ok' + (f', {text}' if text else '')
        return resp

    def _srv_capture(self, req, resp):
        what = 'camera/capture'
        resp.first_index = 0
        before = int(self._state().get('image_count') or 0)
        count, interval = int(req.count), float(req.interval_s)
        if count != 1 and not (_finite(interval) and interval > 0.0):
            return self._refuse(resp, what, f'interval_s {interval:g} with count {count}',
                                'Send interval_s above 0 or count 1.')
        try:
            if count == 1:
                result = self.camera.capture()
            else:
                result = self.camera.capture_interval(count, interval)
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        ok, index, text = self._photo_targets(result)
        if not ok:
            resp.success = False
            resp.message = f'{what}  failed, {text or self._error()}'
            return resp
        resp.success = True
        resp.message = ''
        resp.first_index = int(index) if isinstance(index, int) and not isinstance(index, bool) else before + 1
        return resp

    def _absent_targets(self, kind, targets):
        return [t for t in targets if not self._presence[kind][t]]

    def _photo_states(self, resp, asked, result):
        """card and host of a CaptureTo reply: absent where the model lacks the target, off where not asked."""
        presence = self._presence['capture']
        for target in ('card', 'host'):
            if not presence[target]:
                word = 'absent'
            elif target not in asked:
                word = 'off'
            elif result is None:
                word = 'refused'
            else:
                word = target_word(result.get(target))
                word = word if word in ('on', 'refused') else 'off'
            setattr(resp, target, PHOTO_STATES[word])

    def _srv_capture_to(self, req, resp):
        what = 'camera/capture_to'
        resp.host_files = []
        targets = TARGETS.get(req.target)
        self._photo_states(resp, (), {})
        if targets is None:
            return self._refuse(resp, what, f'target {req.target} unknown',
                                'Send TARGET_CARD, TARGET_HOST or TARGET_BOTH.')
        absent = self._absent_targets('capture', targets)
        if absent:
            return self._refuse(resp, what, f'{absent[0]} target absent on {self.profile.model}',
                                TARGET_WAY_OUT[absent[0]])
        try:
            result = dict(self.camera.capture(targets=list(targets)) or {})
        except Exception as e:
            self._photo_states(resp, targets, None)
            resp.success = False
            resp.message = f'{what}  {e}' if _refused(e) else self._failed(what, e)
            return resp
        self._photo_states(resp, targets, result)
        on = CaptureTo.Response.STATE_ON
        resp.host_files = host_files(result) if resp.host == on else []
        resp.success = all(getattr(resp, t) == on for t in targets)
        refusal = str(result.get('refusal') or '')
        resp.message = '' if resp.success else f'{what}  {refusal or self._error()}'
        return resp

    def _srv_record_to(self, req, resp):
        what = 'camera/record_to'
        targets = TARGETS.get(req.target)
        if targets is None:
            return self._refuse(resp, what, f'target {req.target} unknown',
                                'Send TARGET_CARD, TARGET_HOST or TARGET_BOTH.')
        absent = self._absent_targets('record', targets)
        if absent:
            return self._refuse(resp, what, f'{absent[0]} target absent on {self.profile.model}',
                                TARGET_WAY_OUT[absent[0]])
        on = bool(req.start)
        try:
            result = self.camera.record(on, targets=list(targets))
        except Exception as e:
            resp.success = False
            resp.message = f'{what}  {e}' if _refused(e) else self._failed(what, e)
            resp.state = recording_state(self._state().get('recording_targets'), self._presence['record'])
            return resp
        state = self._state()
        targets_now = result if isinstance(result, dict) else state.get('recording_targets')
        resp.state = recording_state(targets_now, self._presence['record'])
        want = RecordingState.STATE_ON if on else RecordingState.STATE_OFF
        resp.success = all(getattr(resp.state, t) == want for t in targets)
        self._publish_recording(state.get('recording'))
        resp.message = '' if resp.success else f'{what}  {targets_text(targets_now) or self._error()}'
        return resp

    def _srv_record(self, what):
        """SetBool handler of record and camera/record: the targets the camera's recording.card and host select."""
        def handler(req, resp):
            try:
                result = self.camera.record(bool(req.data))
            except Exception as e:
                resp.success = False
                resp.message = f'{what}  {e}' if _refused(e) else self._failed(what, e)
                return resp
            resp.success = result is not False
            if not resp.success:
                resp.message = f'{what}  failed, {self._error()}'
                return resp
            state = self._state()
            # The core answers the targets as the write left them; a state read through the adapter lags behind.
            targets = result if isinstance(result, dict) else state.get('recording_targets')
            if isinstance(targets, dict):
                now = recording_state(targets, self._presence['record'])
                on = RecordingState.STATE_ON in (now.card, now.host)
            else:
                on = state.get('recording') if 'recording_targets' in state else bool(req.data)
            self._publish_recording(on)
            resp.message = self._record_text(what, bool(on), targets)
            return resp
        return handler

    @staticmethod
    def _record_text(what, on, targets):
        text = targets_text(targets)
        return f'{what}  {"on" if on else "off"}' + (f', {text}' if text else '')

    def _srv_record_toggle(self, _req, resp):
        try:
            result = self.camera.record_toggle()
        except Exception as e:
            resp.success = False
            resp.message = f'record_toggle  {e}' if _refused(e) else self._failed('record_toggle', e)
            return resp
        resp.success = True
        state = self._state()
        on = result if isinstance(result, bool) else state.get('recording')
        self._publish_recording(on)
        # The targets are named only while the state read agrees with the answer; through the adapter it lags.
        targets = state.get('recording_targets') if state.get('recording') == on else None
        resp.message = 'record_toggle  ok' if on is None else self._record_text('record_toggle', on, targets)
        return resp

    def _world_orientation(self, state):
        """Camera ENU orientation from the gimbal angles and the vehicle attitude; None when either is unknown."""
        if self.vehicle is None or not state.get('attitude_valid'):
            return None
        snap = self.vehicle.snapshot()
        att = snap.attitude
        if att is None or not snap.attitude_fresh:
            return None
        yaw = state.get('yaw')
        if not _finite(yaw) and 'yaw' not in self.profile.axes:
            yaw = 0.0
        pitch, roll = state.get('pitch'), state.get('roll')
        if not _finite(yaw, pitch):
            return None
        return pt.gimbal_to_world_quat(yaw, pitch, att.roll, att.pitch, att.heading,
                                       roll_deg=roll if _finite(roll) else 0.0)

    def _publish_captured(self, payload):
        state = self._state()
        msg = ImageCaptured()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self._frame('camera_link')
        index = payload.get('index')
        msg.index = max(0, int(index)) if _finite(index) else max(0, int(state.get('image_count') or 0))
        msg.success = bool(payload.get('success', True))
        targets = payload.get('targets')
        if not isinstance(targets, dict):
            targets = {'card': 'on' if msg.success else 'refused', 'host': 'off'}
        presence = self._presence['capture']
        for target in ('card', 'host'):
            # Absent only where the model lacks the target, as in the camera/capture_to reply.
            word = target_word(targets.get(target)) if presence[target] else 'absent'
            if presence[target] and word not in ('on', 'refused'):
                word = 'off'
            setattr(msg, target, CAPTURED_STATES[word])
        if msg.host == ImageCaptured.STATE_ON:
            msg.host_files = host_files(payload) or host_files(targets)
        msg.geotagged = bool(payload.get('geotag'))
        q = self._world_orientation(state)
        if q is None:
            msg.orientation_world.x = msg.orientation_world.y = NAN
            msg.orientation_world.z = msg.orientation_world.w = NAN
            msg.heading_deg = NAN
        else:
            msg.orientation_world.x, msg.orientation_world.y = float(q.x), float(q.y)
            msg.orientation_world.z, msg.orientation_world.w = float(q.z), float(q.w)
            msg.heading_deg = enu_yaw_deg(pt.world_quat_to_earth(q)[0])
        msg.gimbal_pitch_deg, msg.gimbal_yaw_deg = flu_deg(state.get('pitch')), flu_deg(state.get('yaw'))
        if self._captured_pub is not None:
            self._captured_pub.publish(msg)

    def _track_msg(self, d):
        msg = TrackStatus()
        msg.header.stamp = self._stamp()
        stream = d.get('stream', TrackStart.Request.STREAM_VISIBLE)
        stream = stream if isinstance(stream, str) else STREAMS.get(stream, 'visible')
        msg.header.frame_id = self._frame(f'{stream or "visible"}_optical')
        msg.state = TRACK_STATES.get(str(d.get('state', 'idle')).lower(), TrackStatus.STATE_IDLE)
        msg.mode = TRACK_MODES.get(str(d.get('mode', 'point')).lower(), TrackStatus.MODE_POINT)
        for f in ('x', 'y', 'x0', 'y0', 'x1', 'y1', 'confidence'):
            setattr(msg, f, _f(d.get(f)))
        msg.offset_yaw_deg, msg.offset_pitch_deg = flu_deg(d.get('offset_yaw_deg')), flu_deg(d.get('offset_pitch_deg'))
        msg.source = str(d.get('source') or 'top')
        msg.feedback_available = msg.source == 'ai'
        return msg

    def _publish_track(self, d):
        if self._track_pub is not None:
            self._track_pub.publish(self._track_msg(d))

    def _on_ai_result(self, result):
        if not self._alive():
            return
        d = dict(result)
        d.setdefault('mode', 'rect')
        d['source'] = 'ai'
        self._publish_track(d)

    def _on_ai_targets(self, targets):
        if not self._alive():
            return
        msg = TrackTargets()
        msg.header.stamp = self._stamp()
        stream = targets[0].get('stream') if targets else ''
        msg.header.frame_id = self._frame(f'{stream or "visible"}_optical')
        out = []
        for t in targets:
            code = t.get('type')
            tt = TrackTarget()
            tt.index = int(t.get('index', 0)) & 0xFFFF
            tt.class_name = AI_CLASSES.get(code, str(code if code is not None else t.get('class', '')))
            for f in ('x0', 'y0', 'x1', 'y1', 'confidence'):
                setattr(tt, f, _f(t.get(f)))
            out.append(tt)
        msg.targets = out
        if self._targets_pub is not None:
            self._targets_pub.publish(msg)

    def _on_ai_landing(self, result):
        """Publishes one precise landing result on camera/landing: the areas, the centre and the offset angles."""
        if not self._alive() or self._landing_pub is None or not isinstance(result, dict):
            return
        msg = LandingDetection()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self._frame(f'{profiles.MAIN_STREAM}_optical')
        msg.areas = [int(a) for a in result.get('areas') or () if isinstance(a, int) and 1 <= a <= 8]
        for f in ('x', 'y'):
            setattr(msg, f, _f(result.get(f)))
        angles = tuple(result.get('offset_deg') or ())
        for i, f in enumerate(('offset_a_deg', 'offset_b_deg', 'offset_c_deg', 'offset_d_deg')):
            setattr(msg, f, _f(angles[i] if i < len(angles) else None))
        self._landing_pub.publish(msg)

    def _on_track_point(self, msg):
        if not (0.0 <= msg.x <= 1.0 and 0.0 <= msg.y <= 1.0):
            self._log.warning(f'{self._topic("camera/track/point")}  ({msg.x:.3f}, {msg.y:.3f}) outside the image. '
                              'Send x and y from 0 to 1.', throttle_duration_sec=2.0)
            return
        if self._guard('camera/track/point', self.camera.track_point, msg.x, msg.y):
            self._publish_track({'state': 'commanded', 'mode': 'point', 'x': msg.x, 'y': msg.y, 'source': 'top'})

    def _srv_track_start(self, req, resp):
        what = 'camera/track/start'
        resp.approximated = False
        stream = STREAMS.get(req.stream)
        if stream is None:
            return self._refuse(resp, what, f'stream {req.stream} unknown', 'Send STREAM_VISIBLE or STREAM_THERMAL.')
        try:
            if req.mode == TrackStart.Request.MODE_POINT:
                if not (0.0 <= req.x <= 1.0 and 0.0 <= req.y <= 1.0):
                    return self._refuse(resp, what, f'point ({req.x:.3f}, {req.y:.3f}) outside the image',
                                        'Send x and y from 0 to 1.')
                self.camera.track_point(req.x, req.y)
                d = {'state': 'commanded', 'mode': 'point', 'x': req.x, 'y': req.y}
            elif req.mode == TrackStart.Request.MODE_RECTANGLE:
                box = (req.x0, req.y0, req.x1, req.y1)
                if not all(0.0 <= v <= 1.0 for v in box) or req.x0 == req.x1 or req.y0 == req.y1:
                    return self._refuse(resp, what, 'rectangle outside the image or empty',
                                        'Send x0 y0 x1 y1 from 0 to 1 with nonzero size.')
                resp.approximated = bool(self.camera.track_rect(*box))
                d = {'state': 'commanded', 'mode': 'rect', 'x0': req.x0, 'y0': req.y0, 'x1': req.x1,
                     'y1': req.y1, 'x': (req.x0 + req.x1) / 2.0, 'y': (req.y0 + req.y1) / 2.0}
            elif req.mode == TrackStart.Request.MODE_INDEX:
                track_index = getattr(self.camera, 'track_index', None)
                if track_index is None:
                    return self._refuse(resp, what, f'index tracking absent on {self.profile.model}',
                                        'Send MODE_POINT or MODE_RECTANGLE.')
                track_index(int(req.index))
                d = {'state': 'commanded', 'mode': 'index'}
            else:
                return self._refuse(resp, what, f'mode {req.mode} unknown', 'Send one of TrackStart MODE_*.')
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        d.update(stream=stream, source='top')
        self._publish_track(d)
        resp.success = True
        resp.message = f'{what}  rectangle sent as its centre point' if resp.approximated else ''
        return resp

    def _srv_track_stop(self, _req, resp):
        what = 'camera/track/stop'
        try:
            ok = self.camera.stop_tracking() is not False
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        resp.success = ok
        resp.message = f'{what}  ok' if ok else f'{what}  failed, {self._error()}'
        if ok:
            self._publish_track({'state': 'idle', 'source': 'top'})
        return resp

    def _srv_ai_enable(self, req, resp):
        what = 'camera/track/ai_enable'
        try:
            result = self.camera.ai_enable(bool(req.data))
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        resp.success = result is not False
        if not resp.success:
            resp.message = f'{what}  failed, {self._error()}'
        elif isinstance(result, str) and result:
            resp.message = f'{what}  {"on" if req.data else "off"}, {result}'
        else:
            resp.message = f'{what}  {"on" if req.data else "off"}'
        return resp

    def _target_point(self, metres):
        """Point on the optical axis in the world frame with a known vehicle pose, else in <name>_rangefinder."""
        ps = PointStamped()
        ps.header.stamp = self._stamp()
        q = self._world_orientation(self._state())
        snap = self.vehicle.snapshot() if self.vehicle is not None else None
        local = snap.local if snap is not None and snap.position_status != vs.LOST else None
        if q is None or local is None:
            ps.header.frame_id = self._frame('rangefinder')
            ps.point.x = float(metres)
            return ps
        ray = pt.quat_to_matrix(q) @ np.array([float(metres), 0.0, 0.0])
        east, north, up = pt.ned_to_enu((local.north, local.east, local.down))
        ps.header.frame_id = self._world_frame()
        ps.point.x, ps.point.y, ps.point.z = float(east + ray[0]), float(north + ray[1]), float(up + ray[2])
        return ps

    def _world_frame(self):
        pname = self._pname('tf.world_frame')
        if self.node.has_parameter(pname):
            value = self.node.get_parameter(pname).value
            if value:
                return str(value)
        return 'odom'

    def _publish_range(self, metres):
        ok = valid_range(metres)
        if self._range_pub is not None:
            msg = Range()
            msg.header.stamp = self._stamp()
            msg.header.frame_id = self._frame('rangefinder')
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = RANGE_FOV_RAD
            msg.min_range = RANGE_MIN_M
            msg.max_range = RANGE_MAX_M
            msg.range = float(metres) if ok else math.inf
            self._range_pub.publish(msg)
        if ok and self._target_pub is not None:
            self._target_pub.publish(self._target_point(metres))

    def _srv_measure(self, _req, resp):
        what = 'rangefinder/measure'
        resp.range_m = NAN
        try:
            metres = self.camera.measure_range()
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        # camera.measure_range emits the range event, which publishes the reading once.
        if not valid_range(metres):
            resp.success = False
            resp.message = f'{what}  no range, valid {RANGE_MIN_M:g} to {RANGE_MAX_M:g} m'
            return resp
        resp.success = True
        resp.message = ''
        resp.range_m = float(metres)
        resp.target = self._target_point(metres)
        return resp

    def _srv_ranging(self, req, resp):
        """Switches the camera's range reads, one every 500 ms while on, each published on rangefinder/range."""
        what = 'rangefinder/enable'
        want = bool(req.data)
        try:
            on = self.camera.set_ranging(want)
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        resp.success = on is None or bool(on) == want
        resp.message = f'{what}  {"on" if want else "off"}' if resp.success else f'{what}  failed, {self._error()}'
        return resp

    def _srv_system_info(self, _req, resp):
        what = 'system/info'
        try:
            info = dict(self.camera.system_info() or {})
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        fields = ('model', 'firmware', 'hardware', 'gimbal_version', 'uid', 'ip', 'gateway')
        missing = [f for f in fields if f in info and info[f] is None]
        for f in fields:
            setattr(resp, f, str(info.get(f) or ''))
        resp.success = not missing
        resp.message = '' if not missing else f'{what}  no reply for {", ".join(missing)}'
        return resp

    def _gate(self, what, confirm):
        """Refusal text for an unconfirmed or unlinked request, else None; the armed rules are the core's."""
        if not confirm:
            return f'{what}  refused - confirm is false. Set confirm true.'
        if not self._state().get('connected'):
            return _unlinked(what)
        return None

    @staticmethod
    def _join(what, notes):
        notes = [n for n in notes if n]
        return f'{what}  ok' + (', ' + ', '.join(notes) if notes else '')

    def _maintenance(self, what, fn, note=None):
        """Trigger handler of camera/reboot and network/reset: refused while unlinked, armed or recording."""
        def handler(_req, resp):
            refusal = self._gate(what, True)
            if refusal is None and self._state().get('recording'):
                refusal = f'{what}  refused - camera recording. Stop recording, then call {what} again.'
            if refusal:
                resp.success = False
                resp.message = refusal
                return resp
            try:
                answer = fn()
            except Exception as e:
                resp.success = False
                resp.message = self._failed(what, e)
                return resp
            resp.success = answer is not False
            resp.message = self._join(what, [_answer_note(answer), note]) if resp.success else \
                f'{what}  failed, {self._error()}'
            if resp.success:
                self._log.warning(resp.message)
            return resp
        return handler

    def _answered(self, fn, what):
        """Trigger handler of a one-shot camera command whose reply says the camera confirmed it."""
        def handler(_req, resp):
            try:
                answer = fn()
            except Exception as e:
                resp.success = False
                resp.message = self._failed(what, e)
                return resp
            resp.success = answer is not False
            resp.message = self._join(what, [_answer_note(answer)]) if resp.success else \
                f'{what}  failed, {self._error()}'
            return resp
        return handler

    def _srv_set_network(self, req, resp):
        what = 'network/set'
        fields = {'ip': req.ip.strip(), 'gateway': req.gateway.strip(), 'dns': req.dns.strip(),
                  'backup_dns': req.backup_dns.strip()}
        if not any(fields.values()):
            return self._refuse(resp, what, 'no field set', 'Set ip, gateway, dns or backup_dns.')
        for key, value in fields.items():
            if not value:
                continue
            try:
                ipaddress.IPv4Address(value)
            except ValueError:
                return self._refuse(resp, what, f'{key} {value!r} is not an IPv4 address',
                                    f'Send {key} as a dotted quad.')
        # The address change routine moves the camera.
        if not fields['ip']:
            return self._refuse(resp, what, 'ip empty', 'Send the new camera address in ip.')
        refusal = self._gate(what, req.confirm)
        if refusal:
            resp.success = False
            resp.message = refusal
            return resp
        try:
            ok = self.camera.set_network(fields['ip'], fields['gateway'],
                                         dns=fields['dns'] or None, bns=fields['backup_dns'] or None)
        except Exception as e:
            resp.success = False
            resp.message = self._failed(what, e)
            return resp
        resp.success = ok is not False
        if not resp.success:
            resp.message = f'{what}  failed, {self._error()}'
            return resp
        resp.message = f'{what}  ok, address {fields["ip"]}'
        self._log.warning(resp.message)
        return resp

    def _create_album_and_firmware(self):
        """Album and firmware services over the control plane, which runs the card link and the firmware jobs."""
        t, node, on = self._topic, self.node, self.names.on
        if self._root is not None:
            for srv_type, rel, handler in ((ListMedia, 'media/list', self._srv_media_list),
                                           (FetchMedia, 'media/fetch', self._srv_media_fetch),
                                           (DeleteMedia, 'media/delete', self._srv_media_delete)):
                if on(rel):
                    node.create_service(srv_type, t(rel), handler, callback_group=self._media_group)
        if on('firmware/status'):
            node.create_service(GetFirmwareStatus, t('firmware/status'), self._srv_firmware_status,
                                callback_group=self._firmware_group)
        if on('firmware/push'):
            # A push runs to its end: a camera cut off mid-flash is left without firmware.
            self._push_action = ActionServer(node, PushFirmware, t('firmware/push'), self._execute_push,
                                             goal_callback=lambda _g: GoalResponse.ACCEPT,
                                             cancel_callback=lambda _g: CancelResponse.REJECT,
                                             callback_group=self._firmware_group)

    def _recording_folder_path(self):
        """The media folder: the camera's current recording block, else the camera file, else the default."""
        from . import media
        rec = getattr(self.camera, 'recording', None)
        folder = rec.get('folder') if isinstance(rec, dict) else None
        return media.media_root(folder or self._recording_folder, self._root)

    def _album(self):
        """MediaIndex of this camera: its pictures and videos folders in the media folder, the card over the core."""
        folder = self._recording_folder_path()
        with self._album_lock:
            if self._album_index is None or self._album_folder != folder:
                from . import media
                from .control_plane import RemoteCameraSource
                source = RemoteCameraSource(self._control, self.name)
                index = media.MediaIndex(folder, self.name, camera=self.name, camera_source=source,
                                         model=str(self.profile.model), cache_mb=self._media_cache_mb)
                self._album_index, self._album_folder = index, folder
            return self._album_index

    def _srv_media_list(self, req, resp):
        what = 'media/list'
        resp.card_access = 'unknown'
        source = MEDIA_STORAGES.get(req.storage)
        if source is None:
            return self._refuse(resp, what, f'storage {req.storage} unknown', 'Send STORAGE_SYSTEM or STORAGE_CAMERA.')
        if req.kind not in MEDIA_KINDS:
            return self._refuse(resp, what, f'kind {req.kind} unknown', 'Send KIND_ALL, KIND_VIDEO or KIND_PHOTO.')
        try:
            index = self._album()
            # The card is read on request, and once before its first listing.
            if req.rescan or (source == 'camera' and index is not self._card_listed):
                index.rescan(source)
                if source == 'camera':
                    self._card_listed = index
            rows = index.list('newest', stream=req.stream or None, kind=MEDIA_KINDS[req.kind], source=source)
            resp.card_access = str(self._control.media_access(self.name).get('card_access') or 'unknown')
        except Exception as e:
            resp.success = False
            resp.message = f'{what}  {_media_text(e)}'
            return resp
        resp.files = [media_file(r, req.storage) for r in rows]
        resp.success = True
        resp.message = ''
        return resp

    @staticmethod
    def _media_results(names, out, host_path=None):
        """MediaResult per requested name from a MediaIndex fetch or delete reply."""
        failed = {f.get('name'): str(f.get('message') or '') for f in out.get('failed') or ()}
        results = []
        for n in names:
            r = MediaResult(name=n, success=n not in failed, message=failed.get(n, ''))
            if r.success and host_path is not None:
                r.host_file = host_path(n)
            results.append(r)
        return results

    def _srv_media_fetch(self, req, resp):
        what = 'media/fetch'
        names = list(dict.fromkeys(req.names))
        if not names:
            return self._refuse(resp, what, 'no file named', 'Send the names media/list reports.')
        try:
            index = self._album()
            out = index.fetch(names)
        except Exception as e:
            resp.success = False
            resp.message = f'{what}  {_media_text(e)}'
            return resp

        files = out.get('files') or {}
        resp.results = self._media_results(names, out, lambda n: str(files.get(n) or ''))
        resp.success = bool(out.get('ok'))
        resp.message = '' if resp.success else f'{what}  {_media_text(out.get("message", ""))}'
        return resp

    def _srv_media_delete(self, req, resp):
        what = 'media/delete'
        source = MEDIA_STORAGES.get(req.storage)
        names = list(dict.fromkeys(req.names))
        if not req.confirm:
            return self._refuse(resp, what, 'confirm is false', 'Set confirm true.')
        if source is None:
            return self._refuse(resp, what, f'storage {req.storage} unknown', 'Send STORAGE_SYSTEM or STORAGE_CAMERA.')
        if not names:
            return self._refuse(resp, what, 'no file named', 'Send the names media/list reports.')
        try:
            out = self._album().delete(names, source)
        except Exception as e:
            resp.success = False
            resp.message = f'{what}  {_media_text(e)}'
            return resp
        resp.results = self._media_results(names, out)
        resp.success = bool(out.get('ok'))
        resp.message = '' if resp.success else f'{what}  {_media_text(out.get("message", ""))}'
        return resp

    def _firmware_call(self, op, **args):
        return self._control.call(op, dict(args, camera=self.name)) or {}

    def _srv_firmware_status(self, req, resp):
        what = 'firmware/status'
        try:
            if req.check_server:
                self._firmware_call('firmware_check')
            status = self._firmware_call('firmware_status')
        except Exception as e:
            resp.success = False
            resp.message = f'{what}  {e}'
            return resp
        resp.camera = firmware_part(status, 'camera')
        resp.gimbal = firmware_part(status, 'gimbal')
        job = status.get('job') or {}
        if status.get('busy'):
            resp.success = False
            resp.message = (f'{what}  push in progress, {job.get("phase", "")} {job.get("percent", 0)} percent. '
                            'Wait for it to finish.')
        elif not resp.camera.installed:
            resp.success = False
            resp.message = f'{what}  no camera version read. Restore the camera link, then call {what} again.'
        else:
            resp.success = True
            resp.message = ''
        return resp

    def _start_push(self, goal, kind):
        """Job view of the push the goal names; a refusal raises with its condition and the way out."""
        what = 'firmware/push'
        if goal.source == PushFirmware.Goal.SOURCE_STORED:
            if not goal.name or not goal.version:
                raise RequestRefused(f'{what}  name or version empty. Send an image firmware/status lists.')
            images = self._firmware_call('firmware_status').get('images') or ()
            row = next((r for r in images if r and r.get('kind') == kind and r.get('name') == goal.name
                        and r.get('version') == goal.version), None)
            if row is None:
                raise RequestRefused(f'{what}  {kind} image {goal.name} {goal.version} not stored. '
                                     'Send an image firmware/status lists.')
        elif goal.source == PushFirmware.Goal.SOURCE_SERVER:
            latest = (self._firmware_call('firmware_check').get('latest') or {}).get(kind) or {}
            if not latest.get('version'):
                offline = str(latest.get('offline') or f'no {kind} image on the server').rstrip('.')
                raise RequestRefused(f'{what}  {offline}. Send SOURCE_STORED or SOURCE_FILE.')
            if (goal.name or goal.version) and (goal.name, goal.version) != (latest['name'], latest['version']):
                raise RequestRefused(f'{what}  refused - the server lists {latest["name"]} {latest["version"]}, '
                                     f'the goal names {goal.name} {goal.version}. Send the server image.')
            return self._firmware_call('firmware_update_server', kind=kind,
                                       confirm={'name': latest['name'], 'version': latest['version']})
        elif goal.source == PushFirmware.Goal.SOURCE_FILE:
            path = goal.path
            if not os.path.isabs(path) or not os.path.isfile(path):
                raise RequestRefused(f'{what}  {path!r} is not a file on this host. Send an absolute path.')
            row = self._firmware_call('firmware_upload', path=path, filename=os.path.basename(path)).get('image') or {}
            if row.get('kind') != kind:
                raise RequestRefused(f'{what}  refused - {os.path.basename(path)} is a {row.get("kind")} image. '
                                     f'Send kind {row.get("kind")} or a {kind} image.')
        else:
            raise RequestRefused(f'{what}  source {goal.source} unknown. Send SOURCE_STORED, SOURCE_SERVER or '
                                 'SOURCE_FILE.')
        return self._firmware_call('firmware_restore', image=row['id'],
                                   confirm={'name': row['name'], 'version': row['version']})

    def _execute_push(self, handle):
        what = 'firmware/push'
        goal = handle.request
        result = PushFirmware.Result()
        kind = FIRMWARE_KINDS.get(goal.kind)
        if not goal.confirm:
            result.message = f'{what}  refused - confirm is false. Set confirm true.'
        elif kind is None:
            result.message = f'{what}  kind {goal.kind} unknown. Send KIND_CAMERA or KIND_GIMBAL.'
        else:
            try:
                view = self._start_push(goal, kind)
                while view.get('state') == FIRMWARE_RUNNING:
                    percent = view.get('percent')
                    handle.publish_feedback(PushFirmware.Feedback(
                        state=str(view.get('phase') or ''),
                        percent=min(100, max(0, int(percent))) if _finite(percent) else 0))
                    time.sleep(FIRMWARE_POLL_S)
                    view = self._firmware_call('firmware_progress')
            except Exception as e:
                text = str(e)
                result.message = text if text.startswith(what) else f'{what}  {text}'
                handle.abort()
                return result
            outcome = view.get('result') or {}
            result.version = str(outcome.get('version') or '')
            result.success = view.get('state') == 'done' and bool(outcome.get('verified'))
            result.message = '' if result.success else f'{what}  {view.get("message") or view.get("state")}'
        if result.success:
            handle.succeed()
            self._log.info(f'{what}  {result.version}')
        else:
            handle.abort()
        return result

    def _guard(self, what, fn, *args):
        """Runs a topic command; logs a refusal or failure and returns False, else True."""
        try:
            fn(*args)
            return True
        except Exception as e:
            if _refused(e):
                self._log.warning(f'{self._topic(what)}  {_refusal_text(e)}', throttle_duration_sec=2.0)
            elif _unsupported(e):
                way_out = f'Send a command the {self.profile.model} profile supports.'
                self._log.warning(f'{self._topic(what)}  {_absent_text(e, way_out)}', throttle_duration_sec=2.0)
            else:
                self._log.warning(f'{self._topic(what)}  {e}', throttle_duration_sec=2.0)
            return False

    @staticmethod
    def _refuse(resp, what, condition, way_out):
        resp.success = False
        resp.message = f'{what}  refused - {condition}. {way_out}'
        return resp

    def _failed(self, what, e):
        if _refused(e):
            return f'{what}  {_refusal_text(e)}'
        if _unsupported(e):
            return f'{what}  {_absent_text(e, f"Call a service the {self.profile.model} profile supports.")}'
        return f'{what}  {e}'

    def _error(self):
        state = self._state()
        if not state.get('connected'):
            return 'camera disconnected'
        return state.get('last_error') or 'no reply'
