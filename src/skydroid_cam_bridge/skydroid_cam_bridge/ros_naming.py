"""This module names the ROS topics, services, actions and TF frames of one camera, and checks the names it is given."""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Mapping, Optional

from . import address_change

# The namespace of a camera whose file sets none; <camera> is the camera name.
NAMESPACE_TEMPLATE = '/skydroid/<camera>'
PARENT_FRAME = 'base_link'
CHILD_SUFFIX = 'camera_link'
STANDARD, INVERTED, NOSE = 'standard', 'inverted', 'nose'
MOUNT_MODES = (STANDARD, INVERTED, NOSE)
# The camera file and gimbal/set_mount name the standard mode hoisted.
MOUNT_ALIASES = {'hoisted': STANDARD, 'hoist': STANDARD}
# Frames that move the gimbal to an angle; a pitch-rate-only gimbal answers none of them.
SETPOINT_TAGS = frozenset({'GAM', 'GAY', 'GAP', 'GDM'})

TOPIC_OUT, TOPIC_IN, SERVICE, ACTION, STREAM = 'topic_out', 'topic_in', 'service', 'action', 'stream'
_TOKEN = r'[A-Za-z_][A-Za-z0-9_]*'
NAMESPACE_RE = re.compile(rf'^(/{_TOKEN})+$')
NAME_RE = re.compile(rf'^/?{_TOKEN}(/{_TOKEN})*$')
FRAME_RE = re.compile(rf'^{_TOKEN}(/{_TOKEN})*$')
# RMW_TOPIC_MAX_NAME_LENGTH; an action adds /_action/get_result to its name.
NAME_MAX = 247
ACTION_MAX = NAME_MAX - len('/_action/get_result')
# Names of the node and of ROS itself that no camera name may take.
RESERVED_NAMES = frozenset(('/tf', '/tf_static', '/rosout', '/parameter_events'))
NODE_PREFIX = '/skydroid_cam_bridge/'


@dataclass(frozen=True)
class Entity:
    """One per-camera ROS name: its default relative name, kind, ROS type, the feature it needs and its help."""
    name: str
    kind: str
    type: str
    feature: Optional[str]
    help: str


# feature is camera:<key> of camera_features, gimbal:<key> of gimbal_features, or None for every profile.
CATALOGUE = (
    Entity('status', TOPIC_OUT, 'diagnostic_msgs/DiagnosticArray', None, 'Camera state at 1 Hz.'),
    Entity('recording', TOPIC_OUT, 'std_msgs/Bool', 'camera:record', 'True while any target records.'),
    Entity('camera/status', TOPIC_OUT, 'CameraStatus', None, 'Link, model, streams, recording and card.'),
    Entity('camera/settings', TOPIC_OUT, 'CameraSettings', 'camera:settings', 'Every camera setting and its value.'),
    Entity('camera/zoom', TOPIC_OUT, 'ZoomState', 'camera:zoom_steps', 'Zoom step, factor, lens and field of view.'),
    Entity('camera/image_captured', TOPIC_OUT, 'ImageCaptured', 'camera:capture', 'One message per photo.'),
    Entity('camera/track/status', TOPIC_OUT, 'TrackStatus', 'camera:track_status', 'Image tracker state and box.'),
    Entity('camera/track/targets', TOPIC_OUT, 'TrackTargets', 'camera:track_targets', 'Targets the camera detects.'),
    Entity('camera/landing', TOPIC_OUT, 'LandingDetection', 'camera:landing', 'Precise landing result.'),
    Entity('rangefinder/range', TOPIC_OUT, 'sensor_msgs/Range', 'camera:rangefinder', 'Each laser range read.'),
    Entity('rangefinder/target', TOPIC_OUT, 'geometry_msgs/PointStamped', 'camera:rangefinder',
           'Ranged point in the world frame.'),
    Entity('zoom_cmd', TOPIC_IN, 'std_msgs/String', 'camera:zoom', 'Zoom preset by name.'),
    Entity('camera/zoom_rate', TOPIC_IN, 'std_msgs/Float32', 'camera:zoom', 'Continuous zoom rate.'),
    Entity('camera/track/point', TOPIC_IN, 'geometry_msgs/Point', 'camera:track_point',
           'Starts the image tracker at a point.'),
    Entity('capture', SERVICE, 'std_srvs/Trigger', 'camera:capture', 'One photo on the ticked targets.'),
    Entity('camera/capture', SERVICE, 'Capture', 'camera:capture', 'Photos at an interval.'),
    Entity('camera/capture_stop', SERVICE, 'std_srvs/Trigger', 'camera:capture', 'Ends an interval capture.'),
    Entity('camera/capture_to', SERVICE, 'CaptureTo', 'camera:capture', 'One photo on the targets named.'),
    Entity('record', SERVICE, 'std_srvs/SetBool', 'camera:record', 'Starts or stops the ticked targets.'),
    Entity('camera/record', SERVICE, 'std_srvs/SetBool', 'camera:record', 'Starts or stops the ticked targets.'),
    Entity('record_toggle', SERVICE, 'std_srvs/Trigger', 'camera:record', 'Stops every target, else starts them.'),
    Entity('camera/record_to', SERVICE, 'RecordTo', 'camera:record', 'Starts or stops the targets named.'),
    Entity('camera/set_zoom', SERVICE, 'SetZoom', 'camera:zoom_steps', 'Zoom to a preset, step, factor or lens.'),
    Entity('camera/set_palette', SERVICE, 'SetPalette', 'camera:palette', 'Thermal palette.'),
    Entity('camera/get_setting', SERVICE, 'GetSetting', 'camera:settings', 'Reads one setting from the camera.'),
    Entity('camera/set_setting', SERVICE, 'SetSetting', 'camera:settings', 'Writes one setting.'),
    Entity('camera/set_settings', SERVICE, 'SetSettings', 'camera:settings', 'Writes several settings.'),
    Entity('camera/list_settings', SERVICE, 'ListSettings', 'camera:settings', 'Every setting and its values.'),
    Entity('camera/correct_vignetting', SERVICE, 'std_srvs/Trigger', 'camera:vignetting',
           'One thermal vignetting correction.'),
    Entity('camera/track/start', SERVICE, 'TrackStart', 'camera:track_start', 'Starts the image tracker.'),
    Entity('camera/track/stop', SERVICE, 'std_srvs/Trigger', 'camera:track_stop', 'Ends the image tracker.'),
    Entity('camera/track/ai_enable', SERVICE, 'std_srvs/SetBool', 'camera:ai_enable', 'AI recognition on or off.'),
    Entity('rangefinder/measure', SERVICE, 'MeasureRange', 'camera:rangefinder', 'One range and its world point.'),
    Entity('rangefinder/enable', SERVICE, 'std_srvs/SetBool', 'camera:rangefinder', 'Range reads on or off.'),
    Entity('system/info', SERVICE, 'GetSystemInfo', None, 'Model, firmware and address.'),
    Entity('network/set', SERVICE, 'SetNetwork', 'camera:network_set', 'Moves the camera to a new address.'),
    Entity('network/reset', SERVICE, 'std_srvs/Trigger', 'camera:network_reset', 'Resets the camera network.'),
    Entity('camera/reboot', SERVICE, 'std_srvs/Trigger', 'camera:reboot', 'Reboots the camera.'),
    Entity('sync_time', SERVICE, 'std_srvs/Trigger', 'camera:sync_time', 'Sets the camera clock to the host clock.'),
    Entity('refresh', SERVICE, 'std_srvs/Trigger', None, 'Reads every setting again.'),
    Entity('media/list', SERVICE, 'ListMedia', None, 'Media files, newest first.'),
    Entity('media/fetch', SERVICE, 'FetchMedia', None, 'Copies card files into the media folder.'),
    Entity('media/delete', SERVICE, 'DeleteMedia', None, 'Deletes media files.'),
    Entity('firmware/status', SERVICE, 'GetFirmwareStatus', None, 'Installed and stored firmware.'),
    Entity('firmware/push', ACTION, 'PushFirmware', None, 'Pushes a firmware image.'),
    Entity('gimbal/attitude', TOPIC_OUT, 'geometry_msgs/Vector3Stamped', 'gimbal:attitude_stream', 'Gimbal attitude.'),
    Entity('gimbal/state', TOPIC_OUT, 'GimbalState', None, 'Gimbal attitude, heading, rates and mode.'),
    Entity('gimbal/info', TOPIC_OUT, 'GimbalInfo', None, 'Gimbal axes, limits and mount modes.'),
    Entity('gimbal/pointing_state', TOPIC_OUT, 'PointingState', None, 'Pointing mode, target and error.'),
    Entity('gimbal/target', TOPIC_OUT, 'geometry_msgs/Vector3Stamped', None, 'Pointing target.'),
    Entity('gimbal/orientation', TOPIC_OUT, 'geometry_msgs/QuaternionStamped', 'gimbal:feedback',
           'Camera orientation in the body frame.'),
    Entity('gimbal/orientation_world', TOPIC_OUT, 'geometry_msgs/QuaternionStamped', 'gimbal:feedback',
           'Camera orientation in the world frame.'),
    Entity('gimbal/rate_cmd', TOPIC_IN, 'geometry_msgs/Vector3', 'gimbal:rate', 'Gimbal rate.'),
    Entity('gimbal/angle_cmd', TOPIC_IN, 'geometry_msgs/Vector3', 'gimbal:angle', 'Angle in the vehicle frame.'),
    Entity('gimbal/angle', TOPIC_IN, 'GimbalAngleCmd', 'gimbal:angle', 'Angle in the vehicle or earth frame.'),
    Entity('gimbal/track', TOPIC_IN, 'geometry_msgs/PointStamped', 'gimbal:track', 'Point the gimbal tracks.'),
    Entity('gimbal/ptz', TOPIC_IN, 'std_msgs/String', 'gimbal:ptz', 'One PTZ command by name.'),
    Entity('gimbal/set_angle', SERVICE, 'SetGimbalAngle', 'gimbal:angle', 'Moves the gimbal to an angle.'),
    Entity('gimbal/move_relative', SERVICE, 'MoveGimbalRelative', 'gimbal:relative',
           'Moves the gimbal by an angle.'),
    Entity('gimbal/hold_heading', SERVICE, 'std_srvs/SetBool', 'gimbal:earth_yaw', 'Holds the camera heading.'),
    Entity('gimbal/center', SERVICE, 'std_srvs/Trigger', 'gimbal:ptz', 'Centres the gimbal.'),
    Entity('gimbal/point_down', SERVICE, 'std_srvs/Trigger', 'gimbal:point_down', 'Points the camera down.'),
    Entity('gimbal/stop', SERVICE, 'std_srvs/Trigger', 'gimbal:stop', 'Stops the gimbal.'),
    Entity('gimbal/calibrate', SERVICE, 'GimbalCalibrate', 'gimbal:calibrate', 'Gimbal calibration.'),
    Entity('gimbal/trim', SERVICE, 'GimbalTrim', 'gimbal:trim', 'Gimbal trim steps.'),
    Entity('gimbal/set_mount', SERVICE, 'SetMount', 'gimbal:mount', 'Gimbal mount.'),
    Entity('gimbal/point', ACTION, 'PointGimbal', 'gimbal:angle', 'Moves the gimbal to an angle and reports it.'),
)
# Names under each stream base: each follows the base unless ros.names renames it as <stream>/<name>.
STREAM_NAMES = (('image_raw', TOPIC_OUT), ('image_raw/compressed', TOPIC_OUT), ('camera_info', TOPIC_OUT),
                ('packets', TOPIC_OUT), ('alive', TOPIC_OUT), ('video/status', SERVICE))
CALIBRATION_NAME = ('set_camera_info', SERVICE)
# The switch of each stream name: a video.streams.<stream> key, off for a ros.off entry, '' for none.
STREAM_SWITCH = {'image_raw': 'raw', 'image_raw/compressed': 'compressed', 'camera_info': 'off', 'packets': 'packets',
                 'alive': 'off', 'video/status': 'off', 'set_camera_info': 'off'}
PARAM_PREFIX_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')


def parent_frame_of(parent=''):
    """The frame the gimbal turns in: tf.parent_frame, base_link by default."""
    return str(parent or '') or PARENT_FRAME


def child_frame_of(name, child=''):
    """The frame that turns with the gimbal: tf.child_frame when named, else <camera>_camera_link."""
    return str(child or '') or f'{name}_{CHILD_SUFFIX}'


def mount_mode(name):
    """Mount mode of a camera file, ROS or profile spelling, or None when unknown."""
    key = str(name or '').strip().lower()
    key = MOUNT_ALIASES.get(key, key)
    return key if key in MOUNT_MODES else None


def profile_mount_modes(profile):
    """Mount modes the model offers: profile mount_modes, else derived from the install angle and PTZ codes."""
    raw = getattr(profile, 'mount_modes', None)
    if raw is not None:
        names = [raw] if isinstance(raw, str) else list(raw)
        modes = []
        for mode in (mount_mode(n) for n in names):
            if mode is not None and mode not in modes:
                modes.append(mode)
        return tuple(modes)
    if 'install_angle' in ((getattr(profile, 'ai', None) or {}).get('functions') or ()):
        return (NOSE,)
    allowed = getattr(profile, 'ptz_allowed', None)
    if callable(allowed) and allowed('hoist') and allowed('inverted'):
        return (STANDARD, INVERTED)
    return ()


def _caps_of(profile):
    caps = getattr(profile, 'capabilities', None)
    if caps is None:
        return {}
    if isinstance(caps, dict):
        return dict(caps)
    return {k: getattr(caps, k) for k in dir(caps) if k.startswith(('can_', 'has_'))}


def target_presence(profile):
    """{target: present} of photo and video targets: card with CAP or REC, host with a profile stream."""
    sup = set(profile.supports)
    host = bool(getattr(profile, 'streams', None))
    return {'capture': {'card': 'CAP' in sup, 'host': host}, 'record': {'card': 'REC' in sup, 'host': host}}


def camera_features(profile):
    """Feature name to presence on the profile: every camera entity and parameter exists only when True."""
    sup = set(profile.supports)
    caps = _caps_of(profile)
    fns = set((getattr(profile, 'ai', None) or {}).get('functions', ()) or ())
    settings = getattr(profile, 'settings', None) or {}
    point = bool(caps.get('can_track_point', {'GOT', 'SUM'} <= sup))
    rect = bool(caps.get('can_track_rect', False))
    targets = target_presence(profile)
    return {
        'capture': any(targets['capture'].values()), 'record': any(targets['record'].values()),
        # A camera that zooms in and out only reports no step and takes no absolute zoom.
        'zoom': 'DZM' in sup, 'zoom_steps': 'DZM' in sup and getattr(profile, 'zoom_steps', True) is not False,
        'palette': 'palette' in settings,
        'settings': bool(settings),
        'track_point': point, 'track_start': point or rect or 'track_index' in fns, 'track_stop': point or rect,
        'track_status': point or rect or 'track' in fns, 'track_targets': 'targets' in fns,
        'landing': 'landing' in fns, 'ai_enable': bool({'ai_switch', 'track'} & fns),
        'rangefinder': bool(caps.get('has_rangefinder', 'SLR' in sup)),
        'network_set': address_change.can_change(profile), 'network_reset': 'RST' in sup,
        'reboot': 'RTF' in sup, 'sync_time': 'TIM' in sup,
        'vignetting': ('EXT' in sup and 'thermal' in (getattr(profile, 'streams', None) or {})
                       and getattr(profile, 'vignetting_correction', True) is not False),
    }


def capabilities(profile):
    """Capability booleans from profile.capabilities, else derived from the profile tags."""
    sup = set(profile.supports)
    can_angle = bool(sup & {'GAY', 'GAP', 'GAM'})
    feedback = bool(sup & {'GAA', 'IET'})
    derived = {
        'can_angle': can_angle,
        'can_earth_yaw': 'yaw' in profile.axes and (can_angle or 'GAA' in sup),
        'can_track': can_angle or 'GAA' in sup,
        'can_track_point': {'GOT', 'SUM'} <= sup,
        'can_track_rect': False,
        'has_rangefinder': 'SLR' in sup,
        'has_thermal': 'thermal' in (getattr(profile, 'streams', None) or {}),
        'has_zoom': 'DZM' in sup,
        'has_attitude_feedback': feedback,
    }
    derived.update({k: bool(v) for k, v in _caps_of(profile).items() if k in derived})
    return derived


def gimbal_features(profile):
    """Feature name to presence on the profile: every gimbal entity and parameter group exists only when True."""
    sup = set(profile.supports)
    caps = capabilities(profile)
    ptz = 'PTZ' in sup
    codes = getattr(profile, 'ptz_codes', None)
    rate = bool(sup & {'GSP', 'GSY'})
    angle_host = caps['can_angle'] or ('GSP' in sup and caps['has_attitude_feedback'])
    rate_only = ('yaw' not in profile.axes and 'GSP' in sup and not sup & SETPOINT_TAGS
                 and not caps['has_attitude_feedback'])
    down = ptz and (codes is None or 'down' in codes)
    return {
        # A pitch-rate-only gimbal keeps its angle setpoint entities; each answers the core's refusal.
        'rate': rate, 'angle': angle_host or rate_only, 'yaw': 'yaw' in profile.axes,
        'stop': 'GSP' in sup, 'track': caps['can_track'], 'earth_yaw': caps['can_earth_yaw'],
        'attitude_stream': 'GAA' in sup, 'feedback': caps['has_attitude_feedback'],
        'ptz': ptz, 'ptz_full': ptz and codes is None,
        # Calibration needs PTZ 0C and 0D, the steps it sends; trim needs the trim names.
        'calibrate': ptz and (codes is None or {'calibrate_horizontal', 'calibrate_vertical'} <= set(codes)),
        'trim': ptz and (codes is None or 'trim_clear' in codes),
        'point_down': down or bool(sup & {'GAP', 'GAM'}), 'relative': 'GDM' in sup or rate_only,
        'setpoint_refused': rate_only, 'mount': bool(profile_mount_modes(profile)),
    }


def _cfg(cfg, dotted: str):
    """A camera key of cfg, nested or flat; None when absent."""
    if not isinstance(cfg, Mapping):
        return None
    if dotted in cfg:
        return cfg[dotted]
    node = cfg
    for part in dotted.split('.'):
        if not isinstance(node, Mapping) or part not in node:
            return None
        node = node[part]
    return node


def renames_of(raw) -> dict:
    """{default name: name} of a ros.names mapping, without the entries that are empty or not text."""
    if not isinstance(raw, Mapping):
        return {}
    return {str(k): v for k, v in raw.items() if isinstance(v, str) and v}


def join(namespace: str, name: str) -> str:
    """The full name of name under namespace; a name with a leading / is already full."""
    if name.startswith('/'):
        return name
    return namespace.rstrip('/') + '/' + name


def profile_streams(profile, cfg=None) -> tuple:
    """The stream names of the profile, else those the camera block lists."""
    listed = getattr(profile, 'streams', None) if profile is not None else None
    if listed is None:
        listed = _cfg(cfg, 'video.streams')
    return tuple(str(s) for s in (listed or ()))


def calibration_streams(profile) -> tuple:
    if profile is None:
        return ()
    listed = getattr(profile, 'streams', None) or {}
    return tuple(st for st in (getattr(profile, 'calibration_streams', None) or ()) if st in listed)


def has_rangefinder(profile) -> bool:
    return profile is None or bool(camera_features(profile).get('rangefinder'))


def stream_names(profile, stream: str) -> tuple:
    """(name, kind) of every name under the base of stream; set_camera_info on a calibration stream only."""
    calibrated = profile is None or stream in calibration_streams(profile)
    return STREAM_NAMES + ((CALIBRATION_NAME,) if calibrated else ())


def offered(profile) -> list:
    """The entities of CATALOGUE the profile serves, then one stream base per profile stream; every entity without
    a profile."""
    if profile is None:
        return list(CATALOGUE)
    features = {'camera': camera_features(profile), 'gimbal': gimbal_features(profile)}
    out = []
    for e in CATALOGUE:
        if e.feature is None:
            out.append(e)
            continue
        group, _, key = e.feature.partition(':')
        if features[group].get(key):
            out.append(e)
    for stream in profile_streams(profile):
        out.append(Entity(stream, STREAM, '', None, f'Image topics of the {stream} stream.'))
    return out


def rename_keys(profile) -> tuple:
    """The ros.names keys of the profile: each name it serves, each stream base and <stream>/<name> under it."""
    out = []
    for e in offered(profile):
        out.append(e.name)
        if e.kind == STREAM:
            out += [f'{e.name}/{rel}' for rel, _ in stream_names(profile, e.name)]
    return tuple(out)


def off_keys(profile) -> tuple:
    """The ros.off entries of the profile: each name it serves and each stream name without a stream switch."""
    out = []
    for e in offered(profile):
        if e.kind != STREAM:
            out.append(e.name)
            continue
        out += [f'{e.name}/{rel}' for rel, _ in stream_names(profile, e.name) if STREAM_SWITCH.get(rel) == 'off']
    return tuple(out)


def normal_off(raw):
    """A ros.off list sorted, without repeats and without entries that are empty or not text; raw as given when it
    is no list."""
    if not isinstance(raw, (list, tuple)):
        return raw
    return sorted({v for v in raw if isinstance(v, str) and v})


def stream_switches(cfg, stream: str) -> dict:
    """{raw, compressed, packets: on} of a stream: the camera file value, else the default the video manager reads."""
    from .video_manager import _bool, stream_options
    entry = {}
    for key in ('raw', 'compressed', 'packets', 'ros', 'relay_only'):
        value = _cfg(cfg, f'video.streams.{stream}.{key}')
        if value is not None:
            entry[key] = value
    options = stream_options(entry, {'compress': _cfg(cfg, 'video.compress')})
    return {key: _bool(options[key]) for key in ('raw', 'compressed', 'packets')}


def under(name: str, namespace: str) -> bool:
    """True for a name equal to namespace or below it."""
    return name == namespace or name.startswith(namespace + '/')


class Names:
    """The ROS names, parameter prefix and published TF frames of one camera, from its camera file block."""

    def __init__(self, cfg, camera: str, profile=None, param_prefix=None):
        self.camera = str(camera)
        self.profile = profile
        ns = _cfg(cfg, 'ros.namespace')
        default = NAMESPACE_TEMPLATE.replace('<camera>', self.camera)
        self.namespace = str(ns) if isinstance(ns, str) and ns else default
        prefix = param_prefix or _cfg(cfg, 'ros.param_prefix')
        self.param_prefix = str(prefix) if isinstance(prefix, str) and PARAM_PREFIX_RE.match(prefix) else self.camera
        self.renames = renames_of(_cfg(cfg, 'ros.names'))
        off = normal_off(_cfg(cfg, 'ros.off'))
        self.off = frozenset(off if isinstance(off, list) else ())
        self.parent_frame = parent_frame_of(_cfg(cfg, 'tf.parent_frame'))
        self.child_frame = child_frame_of(self.camera, _cfg(cfg, 'tf.child_frame'))
        self._rangefinder = str(_cfg(cfg, 'tf.rangefinder_frame') or '')
        self.streams = profile_streams(profile, cfg)
        self._optical = {s: str(_cfg(cfg, f'video.streams.{s}.optical_frame') or '') for s in self.streams}
        self._switches = {s: stream_switches(cfg, s) for s in self.streams}

    def on(self, rel: str) -> bool:
        """False for a default relative name ros.off switches off: the camera creates no entity under it."""
        return rel not in self.off

    def created(self, rel: str) -> bool:
        """True for a default name the camera creates: an image name while its stream switch is on, camera_info while
        ros.off leaves it on and Raw images or Compressed images of its stream is on, any other name while ros.off
        leaves it on."""
        stream, sep, tail = rel.partition('/')
        switches = self._switches.get(stream) if sep else None
        if switches is not None:
            key = STREAM_SWITCH.get(tail)
            if key in switches:
                return switches[key]
            if tail == 'camera_info':
                return self.on(rel) and (switches['raw'] or switches['compressed'])
        return self.on(rel)

    def resolve(self, rel: str) -> str:
        """The full name of a default relative name, renamed where the camera file renames it; a stream name follows
        its stream base, image_raw/compressed its image_raw, camera_info the folder of its image_raw."""
        renamed = self.renames.get(rel)
        if renamed:
            return join(self.namespace, renamed)
        stream, sep, tail = rel.partition('/')
        if sep and stream in self.streams:
            if tail == 'image_raw/compressed':
                # Image transport subscribers find the compressed images under the image topic.
                return self.resolve(f'{stream}/image_raw') + '/compressed'
            if tail == 'camera_info':
                # Image transport camera subscribers find camera_info beside the image topic.
                return self.resolve(f'{stream}/image_raw').rpartition('/')[0] + '/camera_info'
            return self.stream_base(stream) + '/' + tail
        return join(self.namespace, rel)

    def stream_base(self, stream: str) -> str:
        return self.resolve(stream)

    def optical_frame(self, stream: str) -> str:
        return self._optical.get(stream) or f'{self.camera}_{stream}_optical'

    @property
    def rangefinder_frame(self) -> str:
        return self._rangefinder or f'{self.camera}_rangefinder'

    @property
    def status_name(self) -> str:
        """The name of the camera's diagnostic status entry."""
        return self.namespace.lstrip('/')

    def full(self) -> dict:
        """{default name: full name} of every name the camera can serve, switched on or off; a stream's names are
        keyed <stream>/<name>."""
        out = {}
        for e in offered(self.profile):
            if e.kind == STREAM:
                for rel, _ in stream_names(self.profile, e.name):
                    key = f'{e.name}/{rel}'
                    out[key] = self.resolve(key)
            else:
                out[e.name] = self.resolve(e.name)
        return out

    def active(self) -> dict:
        """{default name: full name} of the names the camera creates; a camera without one is inactive."""
        return {rel: full for rel, full in self.full().items() if self.created(rel)}

    def kinds(self) -> dict:
        """{default name: kind} of the names full() lists."""
        out = {}
        for e in offered(self.profile):
            if e.kind == STREAM:
                for rel, kind in STREAM_NAMES + (CALIBRATION_NAME,):
                    out[f'{e.name}/{rel}'] = kind
            else:
                out[e.name] = e.kind
        return out

    def published_frames(self) -> dict:
        """{camera key: frame} of the frames the camera publishes: the child, each stream's optical frame and the
        rangefinder frame on a model with a rangefinder."""
        out = {'tf.child_frame': self.child_frame}
        for s in self.streams:
            out[f'video.streams.{s}.optical_frame'] = self.optical_frame(s)
        if has_rangefinder(self.profile):
            out['tf.rangefinder_frame'] = self.rangefinder_frame
        return out


NAMESPACE_USED, NAMESPACE_UNDER, NAMESPACE_OVER = 'namespace_used', 'namespace_under', 'namespace_over'
NAME_USED, NAME_UNDER, NAME_CONTAINED = 'name_used', 'name_under', 'name_contained'
NAMESPACE_CLASHES = (NAMESPACE_USED, NAMESPACE_UNDER, NAMESPACE_OVER)


@dataclass(frozen=True)
class Clash:
    """What a camera shares with another: the kind, the other camera's namespace and, for a name, its default name and
    full name; a name_contained name is the other camera's."""
    kind: str
    namespace: str
    rel: str = ''
    full: str = ''


def clash(names: Names, other: Names) -> Optional[Clash]:
    """The first namespace or full name of names that the camera of other holds, else the first full name of other
    under the namespace of names; None while either camera is inactive or nothing is shared."""
    mine, held = names.full(), other.full()
    if not any(map(names.created, mine)) or not any(map(other.created, held)):
        return None
    ns, theirs = names.namespace, other.namespace
    if ns == theirs:
        return Clash(NAMESPACE_USED, theirs)
    if under(ns, theirs):
        return Clash(NAMESPACE_UNDER, theirs)
    if under(theirs, ns):
        return Clash(NAMESPACE_OVER, theirs)
    taken = set(held.values())
    for rel, full in mine.items():
        if full in taken:
            return Clash(NAME_USED, theirs, rel, full)
        if under(full, theirs):
            return Clash(NAME_UNDER, theirs, rel, full)
    for rel, full in held.items():
        if under(full, ns):
            return Clash(NAME_CONTAINED, theirs, rel, full)
    return None


def clash_condition(names: Names, other: str, c: Clash) -> tuple:
    """(condition, the field to set: namespace or name) of a clash of names with the camera named other."""
    ns = names.namespace
    if c.kind == NAMESPACE_USED:
        return f'namespace {ns} used by {other}', 'namespace'
    if c.kind == NAMESPACE_UNDER:
        return f'namespace {ns} under namespace {c.namespace} of {other}', 'namespace'
    if c.kind == NAMESPACE_OVER:
        return f'namespace {ns} contains namespace {c.namespace} of {other}', 'namespace'
    if c.kind == NAME_CONTAINED:
        return f'namespace {ns} contains {c.rel} name {c.full} of {other}', 'namespace'
    if c.kind == NAME_UNDER:
        return f'{c.rel} name {c.full} under namespace {c.namespace} of {other}', 'name'
    return f'{c.rel} name {c.full} used by {other}', 'name'


def namespace_refusal(value) -> str:
    """Why value is not a namespace, '' when it is one or empty."""
    if value in (None, ''):
        return ''
    if not isinstance(value, str) or not NAMESPACE_RE.match(value):
        return 'is not a ROS namespace'
    return ''


def name_refusal(value) -> str:
    """Why value is not a topic, service or action name, '' when it is one."""
    if not isinstance(value, str) or not NAME_RE.match(value):
        return 'is not a ROS name'
    return ''


def param_prefix_refusal(value) -> str:
    """Why value is not a parameter prefix, '' when it is one or empty."""
    if value in (None, ''):
        return ''
    if not isinstance(value, str) or not PARAM_PREFIX_RE.match(value):
        return 'is not a parameter prefix'
    return ''


def frame_refusal(value) -> str:
    """Why value is not a TF frame name, '' when it is one or empty."""
    if value in (None, ''):
        return ''
    if not isinstance(value, str) or not FRAME_RE.match(value):
        return 'is not a frame name'
    return ''


def reserved(full: str) -> bool:
    return full in RESERVED_NAMES or full.startswith(NODE_PREFIX)
