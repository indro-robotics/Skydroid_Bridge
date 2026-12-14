"""The JSON handlers of the web UI run over a BridgeContext; each returns ``(http_status, body)`` and never raises."""

from __future__ import annotations

import base64
import binascii
import collections
import concurrent.futures
import copy
import functools
import io
import inspect
import ipaddress
import json
import logging
import math
import os
import re
import tempfile
import threading
import time
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator, Mapping, Optional, Protocol

import yaml

from . import address_change
from . import calibration as cal
from . import config_store
# Callers outside the web layer import these store helpers from here.
from .config_store import (  # noqa: F401
    _CONTROL_CHARS, _MISSING, CAMERA_NAME_RE, MOUNT_KEYS, PRESET_NAME_MAX, RESERVED_NAMES,
    RETIRED_CAMERA_KEYS, STREAM_PLACEHOLDER, AliasRefused, PresetStore, _pop_pruned, _same_tree, get_parts, get_path,
    identity_paths, key_parts, load_untrusted_yaml, params_block, pop_parts, pop_parts_pruned, preset_header,
    preset_name_error, preset_slug, prune_empty, put_parts, retire_block, setting_parts, settings_items,
    strip_identity, strip_retired, strip_secrets, write_atomic, write_new)
from . import identity as identity_mod
from .identity import next_free_address
from . import mavlink_router
from . import ros_naming
from . import profiles as profiles_mod
from .profiles import zoom_kind_of as zoom_kind
from .camera import PTZ_MOTION, RETIRED_SETTINGS, TARGET_ON, photo_text, targets_text
from .control_plane import CALL_TIMEOUT_S
from .webui import DEFAULT_MJPEG_FPS, FrameUnavailable, PREVIEW_RUNGS

NODE_NAME = 'skydroid_cam_bridge'
ARMED_UNKNOWN = 'armed state unknown'
# Actions whose reply carries the frame the camera answered.
ANSWER_ACTIONS = ('calibrate', 'reboot', 'network_reset', 'vignetting')
# Actions that go out once with no reply awaited on a model that never answers them.
SENT_ACTIONS = ANSWER_ACTIONS + ('ptz', 'center', 'point_down')
# Actions served only where the profile in force offers the feature: (vendor_features key, words of the refusal).
FEATURE_ACTIONS = {'ai_enable': ('ai_enable', 'AI switch'),
                   'range': ('range', 'rangefinder'), 'ranging': ('range', 'rangefinder')}
SINK_RE = re.compile(r'^udp://(?P<host>[^:/\s]+):(?P<port>[0-9]{1,5})$')
SINK_EXAMPLE = '192.168.144.20:5600'
_LABEL = r'[A-Za-z0-9]([A-Za-z0-9-]{0,61}[A-Za-z0-9])?'
HOSTNAME_RE = re.compile(rf'^{_LABEL}(\.{_LABEL})*$')
NODE_SWITCH_KEYS = ('discovery.enabled',)
CAMERA_SWITCH_KEYS = ('ros.enabled', 'mavlink.enabled')
# Profile settings the camera view does not offer: the profile supplies their value.
DROPPED_SETTINGS = ('attitude_stream_hz', 'video.allow_encoder_change')
# Port the bridge re-serves every camera stream on, at /<camera>/<stream>.
RELAY_PORT = 8554
CALIBRATION_MAX_BYTES = 64 << 10
CALIBRATION_SUFFIXES = ('.yaml', '.yml')
# Wait for one decoded frame of a calibration capture.
CALIBRATION_GRAB_S = 3.0
# Calibration mode: detection rate, idle end, reopen spacing (above webui.RETRY_HOLD_S) and count, zoom lock renewal.
# Twice the preview rate: a preview frame that arrives early is still searched.
CAL_DETECT_HZ = 2.0 * DEFAULT_MJPEG_FPS
# A corners read naming the last detection waits this long for a newer one.
CAL_WAIT_S = 1.0
CAL_POLL_IDLE_S = 30.0
CAL_REOPEN_S = 2.5
CAL_REOPEN_MAX = 3
CAL_LOCK_RENEW_S = 5.0
CAL_CLOSE_WAIT_S = 30.0
# Detections a capture can name by seq: 2 s of them at the default preview rate, above a Space press's round trip.
CAL_HELD = int(2 * DEFAULT_MJPEG_FPS)
CAL_ZOOM_REASON = 'calibration running. Stop calibration to zoom.'
STREAM_NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
# Distortion coefficient count of each camera_info model the ROS image pipeline rectifies with.
DISTORTION_COUNTS = {'plumb_bob': (5,), 'rational_polynomial': (8,), 'equidistant': (4,)}
RECORD_TARGET_NAMES = ('card', 'host')
TARGET_LABELS = {'card': 'Camera SD card', 'host': 'System storage'}
# A model reads its card only where it photographs or records on it, as the capture boxes do.
CARD_REQUIRES = 'tag:CAP|tag:REC'
STREAM_SWITCH_KEYS = ('raw', 'compressed', 'packets', 'forward')
# Images per stream when the block leaves the switch out; Foxglove video stays off unless ticked.
STREAM_SWITCH_DEFAULTS = {'raw': True, 'compressed': True, 'packets': False, 'forward': True}
CAMERA_PORT_KEYS = ('port', 'camera_port', 'top.local_port', 'mavlink.endpoint.port')
TRANSPORT_KEYS = ('transport', 'camera_transport')
RECORDING_BOOL_KEYS = ('card', 'host')
RECORDING_MB_KEYS = ('max_mb', 'min_free_mb')
RECORDING_SEGMENT_RANGE = (0, 3600)
RECORDING_FORMATS = ('mp4', 'mkv')
DEFAULT_SYSTEM_ID = 1
# Bridge port of the autopilot link of a camera whose block names none.
MAVLINK_DEFAULT_PORT = 14580
DEFAULT_CAMERA_COMPONENT = 100
DEFAULT_GIMBAL_COMPONENT = 154
# MAVLink camera and gimbal component ids a ground station lists as a camera and a gimbal.
CAMERA_COMPONENT_IDS = mavlink_router.CAMERA_COMPONENT_IDS
GIMBAL_COMPONENT_IDS = mavlink_router.GIMBAL_COMPONENT_IDS
# A numeric field with this many valid values or fewer is a drop-down of them.
CHOICES_MAX = 8
DEFAULT_SUBNETS = ('192.168.144.0/24',)
DISCOVERY_MAX_HOSTS = 4096
DISCOVERY_TIMEOUT_MAX_S = 5.0
CONFIRM_ACTIONS = ('network_reset', 'reboot', 'network')
ARMED_ACTIONS = ('network_reset', 'reboot')
WHOLE_SAVE_REFUSAL = 'config  refused - whole-document save. Change one value at a time.'
ROUTER_NONE = 'MAVLink router not running'
ROUTER_ABSENT = mavlink_router.NOT_INSTALLED
ROUTER_STATUS_S = 1.0
ROUTER_CONF_KEY = 'mavlink.router_conf'
ROUTER_MANAGE_KEY = 'mavlink.router_manage'
ROUTER_TEXT_MAX = mavlink_router.FILE_MAX
ONBOARD_STEPS = ('start', 'probe', 'commit', 'cancel')
NETWORK_FIELDS = ('ip', 'gateway', 'dns', 'backup_dns')
NETWORK_LABELS = {'ip': 'IP address', 'gateway': 'Gateway', 'dns': 'DNS server', 'backup_dns': 'Backup DNS server'}
# Tags whose settings share one camera frame: a write carries every field of the tag.
FRAME_GROUP_TAGS = ('VOM', 'EXT', 'IQE', 'VID', 'AWB')
RESTART_ACTION = 'restart'
# Adapter services the web UI switches; the core service always runs.
ADAPTERS = ('ros', 'mavlink')
# Keys the running camera applies without a restart: an action sets them at runtime, or the bridge writes them itself.
LIVE_CAMERA_KEYS = ('gimbal.mount', 'ai.install_angle_deg', 'recording.card', 'recording.host', 'identity', 'settings')
CAMERA_KEY_RE = re.compile(r'^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z0-9_]+)*$')
# The control plane's own timeout error reaches the page before this: its call wait plus 2 s.
ACTION_TIMEOUT_S = CALL_TIMEOUT_S + 2.0
# Actions that block past ACTION_TIMEOUT_S: the address change verifies at the new address for up to 30 s.
ACTION_EXTRA_S = {'network': address_change.LONGEST_S}
ACTION_WORKERS = 8
# The joystick rate hold the bridge keeps without a newer rate: the page's lease_s, bounded, else the default.
RATE_LEASE_S = 0.5
RATE_LEASE_RANGE_S = (0.3, 1.0)
# The web stop after a lapsed lease backs up the bridge's own stop at the lease.
RATE_WATCH_MARGIN_S = 0.2
RATE_WATCH_TICK_S = 0.05
# Camera and client pairs whose last rate seq is kept: each page load is a new client.
RATE_CLIENTS_KEPT = 256
# Camera list changes the page event stream keeps for its clients, and the wait before the push link reconnects.
FLEET_EVENTS_KEPT = 64
FLEET_RETRY_S = 1.0
IMPORT_FILES_MAX = 64
# Bytes one import request unpacks in memory, counted as read: a zip member's declared size is unverified.
IMPORT_UNPACKED_MAX = 4 << 20
IMPORT_READ_CHUNK = 64 << 10
IMPORT_COMPRESSIONS = (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED)
IMPORT_SUFFIXES = ('.yaml', '.yml', '.json')
YAML_TYPE = 'application/yaml'
ZIP_TYPE = 'application/zip'
_DOC_SEPARATOR = re.compile(r'^---[ \t]*$', re.M)

log = logging.getLogger('skydroid_cam_bridge.web')


class CameraHandle(Protocol):
    """One configured camera; optional members: vehicle (armed()), ros, mavlink and video (streams_alive())."""

    camera: Any
    profile: Any
    cfg: dict


class BridgeContext(Protocol):
    """What the web layer reads and drives: the cameras, the config folder and its per-file calls.

    Optional: restart_camera(name) -> restarted, store_settings(name, values), record_select(name, values),
    decoded_size(name, stream) -> (width, height) of the full size preview's last frame, or None.
    """

    cameras: Mapping[str, CameraHandle]
    config_path: str

    def load_config(self) -> dict:
        """The read-only fleet view of the node file and every camera file."""

    def node_doc(self) -> dict:
        """{node: node file doc, path}."""

    def node_write(self, values: dict) -> dict:
        """Writes dotted node keys; None writes the template default. {changed, restart}."""

    def camera_list(self) -> dict:
        """{root, cameras: [{name, file, ip, port, profile, model, defaults_version, defaults}]}."""

    def camera_write(self, name: str, values: dict) -> dict:
        """Writes dotted keys into the camera file; None writes the model default. {changed, file, restart_pending}."""

    def reload(self) -> Iterable[str]:
        """Rereads the config folder; returns the cameras that changed."""

    def discover(self, subnets: list, timeout_s: float) -> list:
        """(ip, model string) of every camera answering on the subnets."""

    def profiles(self) -> Mapping[str, Any]:
        """Profile name to profiles.Profile of every loadable profile."""

    def frames(self, name: str, stream: str) -> Optional[Iterator]:
        """Iterator of the latest decoded frame (JPEG bytes or a BGR array), None when no decoded video exists.

        A context whose frames() also takes rung, one of webui.PREVIEW_RUNGS, serves the preview at that size.
        """


class BadRequest(Exception):
    pass


class _Refused(Exception):
    pass


@dataclass(frozen=True)
class Download:
    """A file reply: the bytes, their media type and the attachment file name."""

    data: bytes
    content_type: str
    filename: str


def presets_folder(config_path) -> Path:
    if not config_path:
        raise FileNotFoundError('config folder  unset. Start the bridge with a config folder.')
    return _config_base(config_path) / config_store.PRESETS_DIR


def _config_base(config_path) -> Path:
    path = Path(os.path.abspath(os.fspath(config_path)))
    return path if path.is_dir() else path.parent


def calibrations_folder(config_path) -> Path:
    if not config_path:
        raise FileNotFoundError('config folder  unset. Start the bridge with a config folder.')
    return _config_base(config_path) / config_store.CALIBRATIONS_DIR


def calibration_file_name(camera: str, stream: str) -> str:
    return f'{camera}_{stream}.yaml'


def calibration_library_folder(config_path, camera: str, stream: str) -> Path:
    """The folder of the stored calibrations of a camera stream: calibrations/<camera>/<stream>."""
    return calibrations_folder(config_path) / camera / stream


def calibration_entry_error(name) -> Optional[str]:
    """The refusal of a stored calibration name; None for a name preset_slug maps to one file of the folder."""
    why = preset_name_error(name)
    if why:
        return why.replace('saved profile', 'calibration')
    if '/' in name or '\\' in name or '..' in name:
        return 'name contains a path. Use letters, digits, spaces, _ and -.'
    return None


def calibration_subject(camera, stream) -> str:
    """'front visible calibration': the subject of a calibration reply."""
    return f'{camera} {stream} calibration'


def _calibration_key(camera, stream) -> str:
    return f'{camera}.video.streams.{stream}.calibration'


def calibration_streams(profile) -> tuple:
    """Streams that take a camera calibration: the main stream, none on a model with image stabilisation."""
    streams = getattr(profile, 'calibration_streams', None)
    if streams is None:
        main = profiles_mod.MAIN_STREAM
        listed = getattr(profile, 'streams', None) or {}
        streams = () if getattr(profile, 'eis', False) or main not in listed else (main,)
    return tuple(streams)


def calibration_absent(profile, stream: str) -> Optional[str]:
    """The refusal of a calibration on a stream the model does not calibrate; None where it does."""
    allowed = calibration_streams(profile)
    if stream in allowed:
        return None
    model = model_label(profile)
    if not allowed:
        return f'absent on {model}'
    return f'absent on stream {stream}. Calibrate stream {" or ".join(allowed)}'


def mount_error(value, profile) -> Optional[str]:
    """The refusal of a gimbal.mount value on a model; None when the model offers it or the value is unset."""
    from . import camera as camera_mod
    if value is None:
        return None
    offered = camera_mod.mount_choices(profile)
    mode = camera_mod.MOUNT_OF_MODE.get(value, value) if isinstance(value, str) else value
    if mode in offered:
        return None
    model = model_label(profile)
    if not offered:
        return f'mount choice absent on {model}'
    shown = MOUNT_LABELS.get(mode, repr(value)) if isinstance(mode, str) else repr(value)
    return f'{shown} mount absent on {model}. Choose {" or ".join(MOUNT_LABELS.get(m, m) for m in offered)}'


def calibration_name_error(name) -> Optional[str]:
    """The refusal of a video.streams.<stream>.calibration value; None for a .yaml file name."""
    if not isinstance(name, str):
        return f'{name!r} is not a file name'
    if name != Path(name).name or name.startswith('.') or Path(name).suffix.lower() not in CALIBRATION_SUFFIXES:
        return f'{name!r} is not a .yaml file name'
    return None


def _calibration_matrix(doc: dict, key: str, rows: int, cols: Optional[int]) -> list:
    m = doc.get(key)
    if not isinstance(m, dict):
        raise ValueError(f'{key} missing. Use the camera_calibration output file')
    data = m.get('data')
    want_cols = cols if cols is not None else m.get('cols')
    if m.get('rows') != rows or not _is_int(want_cols) or m.get('cols') != want_cols:
        raise ValueError(f'{key} is {m.get("rows")}x{m.get("cols")}, expected {rows}x{cols if cols else "n"}')
    if not isinstance(data, list) or len(data) != rows * want_cols or not all(_is_number(v) for v in data):
        raise ValueError(f'{key}.data is not {rows * want_cols} finite numbers')
    return [float(v) for v in data]


def parse_calibration(text: str, size: Optional[tuple] = None) -> dict:
    """{width, height, distortion_model, lens_model, camera_name, orientation} of a ROS camera_info YAML; ValueError
    names the first fault."""
    try:
        doc = load_untrusted_yaml(text)
    except (yaml.YAMLError, AliasRefused) as e:
        raise ValueError(f'not YAML: {first_line("calibration file", e)}') from None
    if not isinstance(doc, dict):
        raise ValueError('not a camera_info mapping. Use the camera_calibration output file')
    width, height = doc.get('image_width'), doc.get('image_height')
    if not (_is_int(width) and _is_int(height) and width > 0 and height > 0):
        raise ValueError(f'image size {width!r}x{height!r} is not two positive integers')
    k = _calibration_matrix(doc, 'camera_matrix', 3, 3)
    # camera_info K is [fx s cx; 0 fy cy; 0 0 1]; any other bottom row is not a pinhole matrix.
    if not (k[0] > 0 and k[4] > 0 and k[3] == 0 and k[6] == 0 and k[7] == 0 and k[8] == 1):
        raise ValueError('camera_matrix is not [fx 0 cx; 0 fy cy; 0 0 1] with fx and fy above 0')
    if not (0 <= k[2] <= width and 0 <= k[5] <= height):
        raise ValueError(f'camera_matrix centre {k[2]:g},{k[5]:g} outside the {width}x{height} image')
    model = doc.get('distortion_model')
    if model not in DISTORTION_COUNTS:
        raise ValueError(f'distortion_model {model!r} not one of {", ".join(DISTORTION_COUNTS)}')
    d = _calibration_matrix(doc, 'distortion_coefficients', 1, None)
    if len(d) not in DISTORTION_COUNTS[model]:
        raise ValueError(f'distortion_coefficients has {len(d)} values, {model} takes {DISTORTION_COUNTS[model][0]}')
    # The stream's camera_info reader refuses a file without R or P and publishes the field of view instead.
    why = (cal.rectification_error(_calibration_matrix(doc, 'rectification_matrix', 3, 3))
           or cal.projection_error(_calibration_matrix(doc, 'projection_matrix', 3, 4)))
    if why:
        raise ValueError(why)
    if size is not None and tuple(size) != (width, height):
        raise ValueError(f'image size {width}x{height}, stream {size[0]}x{size[1]}. Calibrate at the stream size')
    try:
        orientation = cal.read_entry(doc).as_dict() if cal.has_entry(doc) else None
    except ValueError as e:
        raise ValueError(str(e).replace(cal.ENTRY, 'image orientation entry')) from None
    return {'width': width, 'height': height, 'distortion_model': model, 'lens_model': cal.lens_model_of(model),
            'camera_name': str(doc.get('camera_name') or ''), 'orientation': orientation}


@dataclass(frozen=True)
class WebConfig:
    port: int = 8781
    bind: str = '0.0.0.0'
    mjpeg_fps: float = 10.0
    mjpeg_quality: int = 70
    sse_hz: float = 2.0


_WEB_DEFAULTS = WebConfig()
# The Node tab Web section: every web key of the node file.
WEB_KEYS = (
    ('web.port', _WEB_DEFAULTS.port, 'TCP port of the web UI'),
    ('web.bind', _WEB_DEFAULTS.bind, 'address the web UI listens on'),
    ('web.mjpeg_fps', _WEB_DEFAULTS.mjpeg_fps, 'preview frame rate cap, frames per second'),
    ('web.mjpeg_quality', _WEB_DEFAULTS.mjpeg_quality, 'preview JPEG quality'),
)


def jsonable(value):
    """NaN and infinity as null, tuples and sets as lists, unknown objects as text."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, Mapping):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [jsonable(v) for v in value]
    try:
        import numpy as np
        if isinstance(value, np.generic):
            return jsonable(value.item())
    except ImportError:
        pass
    return str(value)


def _flag(value, default: bool) -> bool:
    return default if not isinstance(value, bool) else value


def _is_int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _is_number(v) -> bool:
    return (isinstance(v, (int, float)) and not isinstance(v, bool)) and math.isfinite(v)


def _ipv4(text) -> bool:
    try:
        ipaddress.IPv4Address(text)
    except (ipaddress.AddressValueError, ValueError, TypeError):
        return False
    return isinstance(text, str)


def _host(text) -> bool:
    return isinstance(text, str) and (_ipv4(text) or (HOSTNAME_RE.match(text) is not None
                                                      and not re.fullmatch(r'[0-9.]+', text)))


def sink_text(sink) -> str:
    """A forwarding target as the page types it: host and port, without the udp:// form of the camera file."""
    text = sink if isinstance(sink, str) else jsonable_text(sink)
    return text[len('udp://'):] if text.startswith('udp://') else text


def sink_error(sink) -> Optional[str]:
    """Why a forwarding target is not a host and port the bridge sends to, or None."""
    m = SINK_RE.match(sink) if isinstance(sink, str) else None
    if m is None:
        return f'{sink_text(sink)} is not a host and port such as {SINK_EXAMPLE}'
    if not _host(m.group('host')):
        return f'{sink_text(sink)} host {m.group("host")} is not an IPv4 address or host name'
    if not 1 <= int(m.group('port')) <= 65535:
        return f'{sink_text(sink)} port {m.group("port")} outside 1 to 65535'
    return None


def stream_entries(raw) -> Optional[dict]:
    """video.streams as {stream: entry}; None when it is neither a list of names nor a mapping."""
    if isinstance(raw, dict):
        return {str(k): v for k, v in raw.items()}
    if isinstance(raw, list) and all(isinstance(s, str) for s in raw):
        return {s: {} for s in raw}
    return None


def errors_text(n: int) -> str:
    """'1 error' or '<n> errors'."""
    return f'{n} error' if n == 1 else f'{n} errors'


class _Errors:
    def __init__(self):
        self.items: list = []

    def add(self, path: str, message: str) -> None:
        self.items.append({'path': path, 'message': message})

    def check_bool(self, block, key: str, prefix: str) -> None:
        v = get_path(block, key)
        if v is not _MISSING and v is not None and not isinstance(v, bool):
            self.add(prefix + key, f'{v!r} is not true or false')

    def check_port(self, block, key: str, prefix: str) -> None:
        v = get_path(block, key)
        if v is not _MISSING and v is not None and not (_is_int(v) and 1 <= v <= 65535):
            self.add(prefix + key, f'{v!r} is not an integer from 1 to 65535')

    def check_choice(self, block, key: str, prefix: str, choices) -> None:
        v = get_path(block, key)
        if v is not _MISSING and v is not None and v not in choices:
            self.add(prefix + key, f'{v!r} not in {", ".join(choices)}')


def model_label(profile, name: str = '') -> str:
    """The name a camera model shows as: the profile's model string with a capital first letter and without the
    firmware suffix some cameras answer (C10Pro_1.1.0 shows as C10Pro)."""
    text = str(getattr(profile, 'model', '') or name).split('_', 1)[0] or str(name)
    return text[:1].upper() + text[1:]


def camera_label(name, model='', profile='') -> str:
    """The name a camera shows as on every page: the model alone ('C12') for a camera without a name of its own
    (none, or the model or profile id in any case), else 'NAME (MODEL)'."""
    n = str(name or '').strip()
    m = str(model or '').strip()
    if not m:
        return n
    if not n or n.lower() in (m.lower(), str(profile or '').strip().lower()):
        return m
    return f'{n} ({m})'


def model_list(profiles: Mapping) -> str:
    """'C01, C01Pro, C10' of every loadable profile, each model once."""
    return ', '.join(sorted({model_label(p, n) for n, p in profiles.items()}))


def _lookup_profile(name, profiles: Mapping):
    if name in profiles:
        return profiles[name]
    if isinstance(name, str) and (name.endswith(('.yaml', '.yml')) or '/' in name):
        try:
            return profiles_mod.load_profile(name)
        except (OSError, ValueError):
            return None
    return None


def node_errors(node) -> list:
    """Every error of a node file document as {path, message}; a key the node file does not contain is not checked."""
    errs = _Errors()
    if not isinstance(node, Mapping):
        errs.add('', f'{node!r} is not a mapping')
        return errs.items
    params = dict(node)
    for key in NODE_SWITCH_KEYS + (ROUTER_MANAGE_KEY,):
        errs.check_bool(params, key, '')
    errs.check_port(params, 'mavlink.camera_definition.http_port', '')
    _validate_web(params, errs)
    _validate_subnets(get_path(params, 'discovery.subnets'), 'discovery.subnets', errs)
    _validate_search(params, errs)
    _validate_recording(params, '', errs)
    _validate_ros_node(params, errs)
    return errs.items


def camera_errors(name: str, doc, profiles: Mapping) -> list:
    """Every error of one camera file document as {path, message}, paths under name; name and origin are no keys."""
    errs = _Errors()
    if not isinstance(doc, Mapping):
        errs.add(name, f'{doc!r} is not a mapping')
        return errs.items
    block = {k: v for k, v in doc.items() if k not in config_store.NOT_CAMERA_KEYS}
    _validate_camera(name, block, profiles, errs)
    return errs.items


def fleet_errors(cameras: Mapping, profiles: Mapping) -> list:
    """What two camera files may not share, as {path, message} under the later camera: a name equal ignoring case,
    an address and control port, a bridge port, a MAVLink component id."""
    errs = _Errors()
    folded: dict = {}
    for name in cameras:
        other = folded.setdefault(str(name).casefold(), name)
        if other != name:
            errs.add(f'{name}.name', f'name {name} is already a camera as {other}')
    _validate_shared(cameras, profiles, errs)
    return errs.items


def _validate_shared(cameras: Mapping, profiles: Mapping, errs: _Errors) -> None:
    blocks = {n: b for n, b in cameras.items() if isinstance(b, Mapping)}
    components: dict = {}
    for name, block in blocks.items():
        if not config_store.switch_on(get_path(block, 'mavlink.enabled', None)):
            continue
        _validate_components(name, block, errs, components)
    _validate_bridge_ports(blocks, errs)
    _validate_addresses(blocks, profiles, errs)
    _validate_ros_fleet(blocks, profiles, errs)


def validate_config(doc, profiles: Mapping) -> list:
    """Every error of the read-only fleet view as {path, message}: the camera list, the node keys, each camera block
    and what the cameras share; retired keys pass."""
    errs = _Errors()
    params = params_block(doc)
    if params is None:
        errs.add(f'{NODE_NAME}.ros__parameters', 'missing or not a mapping')
        return errs.items
    names = params.get('cameras')
    if not isinstance(names, list) or not all(isinstance(n, str) for n in names):
        errs.add('cameras', f'{names!r} is not a list of camera names')
        names = []
    seen = set()
    folded: dict = {}
    for i, n in enumerate(names):
        if n.lower() in folded and folded[n.lower()] != n:
            errs.add(f'cameras.{i}', f'name {n} is already a camera as {folded[n.lower()]}')
        folded.setdefault(n.lower(), n)
        if not CAMERA_NAME_RE.match(n):
            errs.add(f'cameras.{i}', f'{n!r} is not a name of letters, digits and _ starting with a letter')
        elif n in RESERVED_NAMES:
            errs.add(f'cameras.{i}', f'{n!r} is a reserved name')
        if n in seen:
            errs.add(f'cameras.{i}', f'{n!r} listed twice')
        seen.add(n)
    listed = set(names)
    node = {k: v for k, v in params.items() if k != 'cameras' and k not in listed}
    errs.items += node_errors(node)
    cameras: dict = {}
    for name in dict.fromkeys(names):
        if name in RESERVED_NAMES:
            continue
        block = params.get(name)
        if not isinstance(block, dict):
            errs.add(name, 'camera block missing')
            continue
        errs.items += camera_errors(name, block, profiles)
        cameras[name] = block
    _validate_shared(cameras, profiles, errs)
    return errs.items


def _validate_addresses(cameras: Mapping, profiles: Mapping, errs: _Errors) -> None:
    """Refuses a camera on the address and control port another camera uses: one file per address and port."""
    held: dict = {}
    for name, block in cameras.items():
        profile = _lookup_profile(block.get('profile'), profiles)
        ip = block.get('ip')
        if ip is None and profile is not None:
            ip = str(getattr(profile, 'default_ip', '') or '')
        if not isinstance(ip, str) or not _ipv4(ip):
            continue
        port = block.get('port', getattr(profile, 'port', None) if profile is not None else None)
        other = held.setdefault((ip, port), name)
        if other != name:
            errs.add(name + '.ip', f'{ip} already used by {other}')


def _validate_search(params, errs: _Errors) -> None:
    timeout = get_path(params, 'discovery.timeout_s')
    if timeout is not _MISSING and timeout is not None and not (
            _is_number(timeout) and 0 < timeout <= DISCOVERY_TIMEOUT_MAX_S):
        errs.add('discovery.timeout_s', f'{timeout!r} is not a number above 0 and up to {DISCOVERY_TIMEOUT_MAX_S:g}')


def bridge_ports(block: dict) -> list:
    """(key, port) of the autopilot and command link ports the camera binds on the bridge host, defaults included."""
    out = []
    if config_store.switch_on(get_path(block, 'mavlink.enabled', None)):
        out.append(('mavlink.endpoint.port', get_path(block, 'mavlink.endpoint.port', None) or MAVLINK_DEFAULT_PORT))
    if get_path(block, 'top.local_port', None):
        out.append(('top.local_port', get_path(block, 'top.local_port', None)))
    return [(k, v) for k, v in out if _is_int(v) and 1 <= v <= 65535]


def _validate_bridge_ports(cameras: Mapping, errs: _Errors) -> None:
    """Refuses a port on the bridge host that another camera, or another link of the same camera, uses."""
    held: dict = {}
    for name, block in cameras.items():
        for key, port in bridge_ports(block):
            owner = held.setdefault(port, (name, key))
            if owner != (name, key):
                errs.add(f'{name}.{key}', f'{port} already used by {camera_key_label(owner[1])} of {owner[0]}')


def restore_floats(doc, saved):
    """doc with every int put back to float where saved has a float at the same path."""
    # JSON.parse in the browser turns 5.0 into 5; saved as an int it declares an INTEGER ROS parameter.
    if isinstance(doc, dict) and isinstance(saved, dict):
        return {k: restore_floats(v, saved.get(k)) for k, v in doc.items()}
    if isinstance(doc, list) and isinstance(saved, list):
        return [restore_floats(v, saved[i] if i < len(saved) else None) for i, v in enumerate(doc)]
    if type(doc) is int and type(saved) is float:
        return float(doc)
    return doc


def _validate_web(params, errs: _Errors) -> None:
    bind = get_path(params, 'web.bind')
    if bind is not _MISSING and bind not in ('', None) and not _ipv4(bind):
        errs.add('web.bind', f'{bind!r} is not an IPv4 address')
    fps = get_path(params, 'web.mjpeg_fps')
    if fps is not _MISSING and not (_is_number(fps) and 0 < fps <= 30):
        errs.add('web.mjpeg_fps', f'{fps!r} is not a number above 0 and up to 30')
    q = get_path(params, 'web.mjpeg_quality')
    if q is not _MISSING and not (_is_int(q) and 1 <= q <= 100):
        errs.add('web.mjpeg_quality', f'{q!r} is not an integer from 1 to 100')


MEDIA_FOLDER_WAY_OUT = 'Enter a path such as ~/skydroid_media'
# The video node's recording location is a quoted pattern in which these characters break.
_MEDIA_FOLDER_BAD = re.compile(r'["%\\]')


def recording_folder_refusal(folder, legacy: bool = False) -> Optional[tuple]:
    """(condition, way out) of a media folder that is not an absolute path or ~/ and a path, else None.

    legacy accepts a relative path inside the workspace, which a legacy fleet document may still contain.
    """
    if not isinstance(folder, str) or not folder.strip():
        return f'{folder!r} is not a folder path', MEDIA_FOLDER_WAY_OUT
    if _CONTROL_CHARS.search(folder):
        return 'contains a line break or control character', MEDIA_FOLDER_WAY_OUT
    if _MEDIA_FOLDER_BAD.search(folder):
        return f'{folder!r} contains a quote, % or backslash', MEDIA_FOLDER_WAY_OUT
    path = folder.strip()
    rest = path[2:] if path.startswith('~/') else (path if os.path.isabs(path) else None)
    if rest is not None:
        norm = os.path.normpath('/' + rest.lstrip('/'))
        if norm == '/':
            return f'{folder!r} is the home or root folder', MEDIA_FOLDER_WAY_OUT
        return None
    if legacy and not path.startswith('~'):
        norm = os.path.normpath(path)
        if norm not in ('.', '..') and not norm.startswith('..' + os.sep):
            return None
    return f'{folder!r} is not an absolute or ~/ path', MEDIA_FOLDER_WAY_OUT


def recording_folder_error(folder, legacy: bool = True) -> Optional[str]:
    """Why folder is no media folder path, and the way out; None accepts it."""
    why = recording_folder_refusal(folder, legacy)
    return f'{why[0]}. {why[1]}.' if why else None


# Node keys the ROS adapter service reads at its start: the ROS domain and the local only switch.
ROS_DOMAIN_RANGE = (0, 101)
ROS_NODE_KEYS = (('ros.domain_id', 0, 'Other ROS programs need the same domain.'),
                 ('ros.local_only', False, 'Keeps the ROS topics on the host.'))


def _validate_ros_node(params, errs: _Errors) -> None:
    """The ROS domain and the local only switch of the node block."""
    domain = get_path(params, 'ros.domain_id')
    lo, hi = ROS_DOMAIN_RANGE
    if domain is not _MISSING and domain is not None and not (_is_int(domain) and lo <= domain <= hi):
        errs.add('ros.domain_id', f'{domain!r} is not a whole number from {lo} to {hi}')
    errs.check_bool(params, 'ros.local_only', '')


def _validate_recording(block: dict, p: str, errs: _Errors) -> None:
    """The recording block of the node (p empty: folder and file keys) or of a camera (its capture boxes)."""
    rec = block.get('recording')
    if rec is None:
        return
    rp = p + 'recording'
    if not isinstance(rec, dict):
        errs.add(rp, f'{rec!r} is not a mapping')
        return
    if p:
        for key in RECORDING_BOOL_KEYS:
            errs.check_bool(rec, key, rp + '.')
        return
    folder = rec.get('folder')
    if folder is not None:
        why = recording_folder_error(folder)
        if why:
            errs.add(rp + '.folder', why)
    for key in RECORDING_MB_KEYS:
        v = rec.get(key)
        if v is not None and not (_is_int(v) and v >= 0):
            errs.add(f'{rp}.{key}', f'{v!r} is not an integer of 0 or more')
    seg = rec.get('segment_s')
    lo, hi = RECORDING_SEGMENT_RANGE
    if seg is not None and not (_is_int(seg) and lo <= seg <= hi):
        errs.add(rp + '.segment_s', f'{seg!r} is not an integer from {lo} to {hi}')
    errs.check_choice(rec, 'format', rp + '.', RECORDING_FORMATS)


def _validate_media(block: dict, p: str, errs: _Errors) -> None:
    """The media block of a camera: card FTP port and thumbnail cache cap."""
    media = block.get('media')
    if media is None:
        return
    mp = p + 'media'
    if not isinstance(media, dict):
        errs.add(mp, f'{media!r} is not a mapping')
        return
    errs.check_port(media, 'port', mp + '.')
    cache = media.get('cache_mb')
    if cache is not None and not (_is_int(cache) and cache >= 1):
        errs.add(mp + '.cache_mb', f'{cache!r} is not an integer of 1 MB or more')


def _validate_subnets(raw, path: str, errs: _Errors) -> None:
    if raw is _MISSING or raw is None:
        return
    if not isinstance(raw, list):
        errs.add(path, f'{raw!r} is not a list of subnets')
        return
    for i, s in enumerate(raw):
        try:
            ipaddress.IPv4Network(s, strict=False)
        except (ValueError, TypeError):
            errs.add(f'{path}.{i}', f'{s!r} is not an IPv4 subnet such as 192.168.144.0/24')


def _validate_camera(name: str, block: dict, profiles: Mapping, errs: _Errors) -> None:
    p = name + '.'
    pname = block.get('profile')
    profile = _lookup_profile(pname, profiles)
    if profile is None:
        errs.add(p + 'profile', f'{pname!r} not found. Choose one of {model_list(profiles)}')
    ip = block.get('ip')
    if ip is not None and not _ipv4(ip):
        errs.add(p + 'ip', f'{ip!r} is not an IPv4 address')
    pinned = get_path(block, 'identity.pinned_ip', None)
    if pinned not in (None, '') and not _ipv4(pinned):
        errs.add(p + 'identity.pinned_ip', f'{pinned!r} is not an IPv4 address')
    for key in CAMERA_PORT_KEYS:
        errs.check_port(block, key, p)
    for key in TRANSPORT_KEYS:
        errs.check_choice(block, key, p, profiles_mod.TRANSPORT_KINDS)
    for key in CAMERA_SWITCH_KEYS:
        errs.check_bool(block, key, p)
    _validate_streams(block, profile, errs, p)
    if profile is not None:
        _validate_settings(block, profile, errs, p)
        why = mount_error(get_path(block, 'gimbal.mount', None), profile)
        if why:
            errs.add(p + 'gimbal.mount', why)
        rng = rate_max_range(profile)
        rate = get_path(block, 'gimbal.rate_max_dps', None)
        why = _number_error(rate, 'float', tuple(rng)) if rng and _is_number(rate) else None
        if why:
            errs.add(p + 'gimbal.rate_max_dps', why)
    _validate_recording(block, p, errs)
    _validate_media(block, p, errs)
    _validate_numbers(block, errs, p)
    _validate_ros_names(name, block, profile, errs)


def rate_max_range(profile) -> Optional[list]:
    """[1, fastest rate] of the full deflection rate: the model's speed ceiling times its rate unit."""
    ceiling = (getattr(profile, 'limits', {}) or {}).get('speed_max')
    unit = getattr(profile, 'rate_unit_dps', None)
    if not (_is_number(ceiling) and _is_number(unit) and ceiling * unit >= 1):
        return None
    return [1, round(float(ceiling) * float(unit), 3)]


def rate_max_spec(profile) -> Optional[dict]:
    """Range, slider step and help of the camera view's full deflection rate; the step is the model's rate unit."""
    rng = rate_max_range(profile)
    if not rng:
        return None
    return {'range': rng, 'step': float(profile.rate_unit_dps),
            'help': key_help('gimbal.rate_max_dps', '', rng=rng, unit=key_unit('gimbal.rate_max_dps'))}


def _numeric_camera_keys() -> tuple:
    """(path, type, range, length) of every number and number-list key of the camera template."""
    return _numeric_keys_of(config_store.template_text('camera'))


@functools.lru_cache(maxsize=4)
def _numeric_keys_of(text: str) -> tuple:
    camera = _template_keys('camera', text, _key_facts())
    out = []
    for path, key in camera.items():
        if STREAM_PLACEHOLDER in path:
            continue
        bounds = tuple(key['range'] or (None, None)) + (bool(key.get('min_exclusive')),)
        if key['type'] in ('int', 'float'):
            out.append((path, key['type'], bounds, None))
        elif key['type'] == 'list' and key.get('item') == 'float':
            out.append((path, 'float', bounds, key.get('length')))
    return tuple(out)


def _number_error(value, kind: str, bounds: tuple) -> Optional[str]:
    """Why value fails (low, high) or (low, high, low excluded); None when it fits."""
    if kind == 'int' and not _is_int(value):
        return f'{value!r} not a whole number'
    if not _is_number(value):
        return f'{value!r} not a number'
    lo, hi = bounds[:2]
    if len(bounds) > 2 and bounds[2] and lo is not None and value <= lo:
        return f'{value!r} not above {_number_text(lo)}'
    if lo is not None and hi is not None and not lo <= value <= hi:
        return f'{value!r} outside {_number_text(lo)} to {_number_text(hi)}'
    if lo is not None and value < lo:
        return f'{value!r} below {_number_text(lo)}'
    if hi is not None and value > hi:
        return f'{value!r} above {_number_text(hi)}'
    return None


def _validate_numbers(block: dict, errs: _Errors, p: str) -> None:
    """Every number key of the block against its schema type and range; a key already refused is skipped."""
    refused = [e['path'] for e in errs.items]
    for path, kind, bounds, length in _numeric_camera_keys():
        full = p + path
        if any(full == r or full.startswith(r + '.') for r in refused):
            continue
        value = get_path(block, path)
        if value is _MISSING or value is None:
            continue
        if length is None:
            why = _number_error(value, kind, bounds)
        elif not isinstance(value, list) or len(value) != length:
            why = f'{value!r} is not a list of {length} numbers'
        else:
            why = next((w for w in (_number_error(v, kind, bounds) for v in value) if w), None)
        if why:
            errs.add(full, why)


def _validate_streams(block: dict, profile, errs: _Errors, p: str) -> None:
    raw = get_path(block, 'video.streams')
    if raw is _MISSING or raw is None:
        return
    entries = stream_entries(raw)
    if entries is None:
        errs.add(p + 'video.streams', f'{raw!r} is not a mapping or a list of stream names')
        return
    available = list(profile.streams) if profile is not None else None
    port_of: dict = {}
    for stream, entry in entries.items():
        sp = f'{p}video.streams.{stream}'
        if available is not None and stream not in available:
            errs.add(sp, f'stream {stream} absent on {model_label(profile)}. Choose one of {", ".join(available)}')
        if entry is None:
            continue
        if not isinstance(entry, dict):
            errs.add(sp, f'{entry!r} is not a mapping')
            continue
        for key in STREAM_SWITCH_KEYS:
            errs.check_bool(entry, key, sp + '.')
        cap = entry.get('max_fps')
        if cap is not None and not (_is_number(cap) and cap >= 0):
            errs.add(sp + '.max_fps', f'{cap!r} is not a number of 0 fps or more')
        calibration = entry.get('calibration')
        if calibration not in (None, ''):
            why = calibration_name_error(calibration) or (
                calibration_absent(profile, stream) if profile is not None else None)
            if why:
                errs.add(sp + '.calibration', why)
        sinks = entry.get('sinks')
        if sinks is None:
            continue
        if not isinstance(sinks, list):
            errs.add(sp + '.sinks', f'{jsonable_text(sinks)} is not a list of host and port targets')
            continue
        for i, sink in enumerate(sinks):
            why = sink_error(sink)
            if why:
                errs.add(f'{sp}.sinks.{i}', why)
                continue
            if sink in sinks[:i]:
                errs.add(f'{sp}.sinks.{i}', f'{sink_text(sink)} repeated')
                continue
            port = SINK_RE.match(sink).group('port')
            other = port_of.setdefault(port, stream)
            if other != stream:
                errs.add(f'{sp}.sinks.{i}', f'port {port} also used by stream {other}')


def _validate_settings(block: dict, profile, errs: _Errors, p: str) -> None:
    settings = block.get('settings')
    if settings is None:
        return
    if not isinstance(settings, dict):
        errs.add(p + 'settings', f'{settings!r} is not a mapping')
        return
    for _, key, value in settings_items(settings):
        if key in DROPPED_SETTINGS or key in getattr(profile, 'retired_settings', ()):
            continue
        sp = f'{p}settings.{key}'
        setting = profile.settings.get(key)
        if setting is None:
            errs.add(sp, f'{setting_label(key, profile)[0]} absent on {model_label(profile)}')
            continue
        try:
            profiles_mod.validate(setting, value)
        except ValueError as e:
            errs.add(sp, str(e))


def values_text(values) -> str:
    """'100 to 105' or '154 or 171 to 175': the values in runs of consecutive integers."""
    runs: list = []
    for v in sorted(values):
        if runs and v == runs[-1][1] + 1:
            runs[-1][1] = v
        else:
            runs.append([v, v])
    parts = [f'{a} to {b}' if b - a > 1 else (f'{a} or {b}' if b > a else f'{a}') for a, b in runs]
    return parts[0] if len(parts) == 1 else ', '.join(parts[:-1]) + ' or ' + parts[-1]


# The camera keys that switch ROS names on or off: the ros.off list and the image switches of a stream.
HOLD_SWITCH_RE = re.compile(r'^(ros\.off|video\.streams\.[^.]+\.(raw|compressed|packets))$')
# The frame keys of a camera block that name a TF frame, besides each stream's optical frame.
FRAME_KEYS = ('tf.base_frame', 'tf.parent_frame', 'tf.child_frame', 'tf.world_frame', 'tf.rangefinder_frame')
ROS_NAME_WAY = 'Use letters, digits, _ and /, each part starting with a letter or _'


def ros_names_ok(block) -> bool:
    """True when the namespace and the renamed names of a block are well formed, so its full names can be compared."""
    raw = get_path(block, 'ros.names', None)
    return not ros_naming.namespace_refusal(get_path(block, 'ros.namespace', None)) and (
        raw is None or (isinstance(raw, Mapping) and all(
            v in (None, '') or not ros_naming.name_refusal(v) for v in raw.values())))


def _ros_name_path(names: 'ros_naming.Names', rel: str) -> str:
    """The camera key that sets the full name of rel: its ros.names entry when renamed, else the renamed entry a stream
    name follows (the image topic for its compressed images and its camera_info, then the stream base), else the
    namespace."""
    chain = [rel]
    head = rel.split('/', 1)[0]
    if head != rel and head in names.streams:
        if rel in (f'{head}/image_raw/compressed', f'{head}/camera_info'):
            chain.append(f'{head}/image_raw')
        chain.append(head)
    key = next((k for k in chain if k in names.renames), None)
    return f'ros.names.{key}' if key is not None else 'ros.namespace'


def _validate_ros_names(name: str, block: dict, profile, errs: _Errors) -> None:
    """The namespace, the topic, service and action names and the frame names of one camera."""
    p = name + '.'
    ns = get_path(block, 'ros.namespace', None)
    if ros_naming.namespace_refusal(ns):
        errs.add(p + 'ros.namespace', f'Namespace {_value_text(ns)} is not a ROS namespace. Start with /; '
                                      f'{ROS_NAME_WAY[0].lower()}{ROS_NAME_WAY[1:]}')
    raw = get_path(block, 'ros.names', None)
    if raw is not None and not isinstance(raw, Mapping):
        errs.add(p + 'ros.names', f'{jsonable_text(raw)} is not a mapping of default names to names')
    offered = set(ros_naming.rename_keys(profile))
    model = model_label(profile) if profile is not None else 'this model'
    for key, value in (raw.items() if isinstance(raw, Mapping) else ()):
        path = f'{p}ros.names.{key}'
        if key not in offered:
            if not ros_naming.retired(key):
                errs.add(path, f'{key} is not a name {model} serves')
        elif value not in (None, '') and ros_naming.name_refusal(value):
            errs.add(path, f'{key} name {_value_text(value)} is not a ROS name. {ROS_NAME_WAY}')
    off = get_path(block, 'ros.off', None)
    if off is not None and not (isinstance(off, list) and all(isinstance(v, str) for v in off)):
        errs.add(p + 'ros.off', f'{jsonable_text(off)} is not a list of names')
    elif off:
        switched = set(ros_naming.off_keys(profile))
        for entry in off:
            if entry not in switched and not ros_naming.retired(entry):
                errs.add(p + 'ros.off', f'{entry} is not a name {model} switches')
    streams = ros_naming.profile_streams(profile, block)
    for key in FRAME_KEYS + tuple(f'video.streams.{s}.optical_frame' for s in streams):
        value = get_path(block, key, None)
        if ros_naming.frame_refusal(value):
            errs.add(p + key, f'{camera_key_label(key)} {_value_text(value)} is not a frame name. {ROS_NAME_WAY}, '
                              'without a leading /')
    if not ros_names_ok(block):
        return
    names = ros_naming.Names(block, name, profile)
    kinds = names.kinds()
    held: dict = {}
    said: set = set()
    for rel, full in _defaults_first(names.full(), lambda rel: _ros_name_path(names, rel) != 'ros.namespace'):
        limit = ros_naming.ACTION_MAX if kinds.get(rel) == ros_naming.ACTION else ros_naming.NAME_MAX
        where = p + _ros_name_path(names, rel)
        if where in said:
            continue
        if len(full) > limit:
            errs.add(where, f'{rel} name {full} is {len(full)} characters. Shorten it to {limit}')
        elif ros_naming.reserved(full):
            errs.add(where, f'{rel} name {full} is reserved')
        elif held.setdefault(full, rel) != rel:
            errs.add(where, f'{rel} name {full} is also the {held[full]} name')
        else:
            continue
        said.add(where)
    own = {k: get_path(block, k, None) for k in ('tf.base_frame', 'tf.parent_frame', 'tf.world_frame')}
    seen: dict = {v: k for k, v in own.items() if isinstance(v, str) and v}
    seen.setdefault(names.parent_frame, 'tf.parent_frame')
    for key, frame in _defaults_first(names.published_frames(), lambda key: bool(get_path(block, key, None))):
        other = seen.setdefault(frame, key)
        if other != key:
            errs.add(p + key, f'{camera_key_label(key)} {frame} is also the {camera_key_label(other)}')


def _defaults_first(items: Mapping, set_by_file: Callable) -> list:
    """The items the file leaves at their default, then those it sets: a clash then names the value the file set."""
    return sorted(items.items(), key=lambda kv: bool(set_by_file(kv[0])))


def _ros_clash_error(names: 'ros_naming.Names', other: str, c: 'ros_naming.Clash') -> tuple:
    """(camera key, message) of a clash of names with the camera other."""
    condition, field = ros_naming.clash_condition(names, other, c)
    if field == 'namespace':
        return 'ros.namespace', f'{condition[0].upper()}{condition[1:]}'
    return _ros_name_path(names, c.rel), condition


def _validate_ros_fleet(cameras: Mapping, profiles: Mapping, errs: _Errors) -> None:
    """Refuses a published frame another camera uses, ROS on or off, and a namespace or a full name another active
    camera holds while the camera is active."""
    held: list = []
    frames: dict = {}
    for name, block in cameras.items():
        profile = _lookup_profile(block.get('profile'), profiles)
        if not ros_names_ok(block):
            continue
        names = ros_naming.Names(block, name, profile)
        found = [(other, c) for other, theirs in held for c in [ros_naming.clash(names, theirs)] if c]
        # A namespace clash with any camera before it is the refusal, ahead of a name clash.
        found = next((f for f in found if f[1].kind in ros_naming.NAMESPACE_CLASHES), found[0] if found else None)
        if found is not None:
            path, message = _ros_clash_error(names, *found)
            errs.add(f'{name}.{path}', message)
            if found[1].kind in ros_naming.NAMESPACE_CLASHES:
                continue
        held.append((name, names))
        for key, frame in names.published_frames().items():
            owner = frames.setdefault(frame, name)
            if owner != name:
                errs.add(f'{name}.{key}', f'{camera_key_label(key)} {frame} used by {owner}')


def _ros_clashes_last(cameras: Mapping, name: str, block, profiles: Mapping) -> list:
    """The namespace and name clash messages of camera name with block, checked after every other camera."""
    fleet = {n: b for n, b in cameras.items() if n != name}
    fleet[name] = block
    errs = _Errors()
    _validate_ros_fleet(fleet, profiles, errs)
    return [e['message'] for e in errs.items
            if e['path'] == f'{name}.ros.namespace' or e['path'].startswith(f'{name}.ros.names.')]


def normal_names(value):
    """A ros.names mapping without the entries that are empty or equal to their default; value as given when it is
    no mapping. A stream name equal to its key under a renamed entry it follows is kept: it names another full name."""
    if not isinstance(value, Mapping):
        return value
    kept = {str(k): v for k, v in value.items() if v not in (None, '')}

    def follows_rename(key: str) -> bool:
        parts = key.split('/')
        return any(kept.get(head, head) != head for head in ('/'.join(parts[:i]) for i in range(1, len(parts))))
    return {k: v for k, v in kept.items() if v != k or follows_rename(k)}


def normal_value(path: str, value):
    """value of a camera path as the bridge writes it: ros.names without default entries, ros.off sorted and unique."""
    if path == 'ros.names':
        return normal_names(value)
    if path == 'ros.off':
        return ros_naming.normal_off(value)
    return value


def _validate_components(name: str, block: dict, errs: _Errors, components: dict) -> None:
    p = name + '.mavlink.'
    # The vehicle system id comes from the autopilot heartbeat: every camera shares it.
    sys_id = DEFAULT_SYSTEM_ID
    ids = [('camera_component_id', DEFAULT_CAMERA_COMPONENT, CAMERA_COMPONENT_IDS, 'camera'),
           ('gimbal_component_id', DEFAULT_GIMBAL_COMPONENT, GIMBAL_COMPONENT_IDS, 'gimbal')]
    for key, default, allowed, kind in ids:
        comp = get_path(block, f'mavlink.{key}', default)
        if not (_is_int(comp) and comp in allowed):
            errs.add(p + key, f'{comp!r} is not a {kind} component id. Choose {values_text(allowed)}')
            continue
        owner = components.get((sys_id, comp))
        if owner is not None:
            errs.add(p + key, f'{comp} already used by {owner}')
            continue
        components[(sys_id, comp)] = f'{camera_key_label("mavlink." + key)} of {name}'


class _RateWatch:
    """Stops a camera whose last nonzero web rate command is older than its lease plus RATE_WATCH_MARGIN_S."""

    def __init__(self, stop_motion: Callable[[str], bool]):
        self._stop_motion = stop_motion
        self._until: dict = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._busy = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def note(self, name: str, moving: bool, lease_s: float = RATE_LEASE_S) -> None:
        with self._lock:
            if moving:
                self._until[name] = time.monotonic() + lease_s + RATE_WATCH_MARGIN_S
                self._busy.set()
            else:
                self._until.pop(name, None)
            if self._thread is None and moving:
                self._thread = threading.Thread(target=self._run, name='web-rate-watch', daemon=True)
                self._thread.start()

    def _run(self) -> None:
        while self._busy.wait() and not self._stop.wait(RATE_WATCH_TICK_S):
            now = time.monotonic()
            with self._lock:
                due = [n for n, t in self._until.items() if now > t]
                for n in due:
                    self._until.pop(n, None)
                if not self._until:
                    self._busy.clear()
            for n in due:
                try:
                    if self._stop_motion(n) is False:
                        raise RuntimeError('stop frames not sent')
                    log.warning(f'{n}  web rate command timeout, gimbal stopped')
                except Exception as e:
                    log.warning(f'{n}  web rate timeout stop failed: {e}')

    def close(self) -> None:
        self._stop.set()
        self._busy.set()


def _need(body: dict, key: str):
    if key not in body or body[key] is None:
        raise BadRequest(f'{key} missing')
    return body[key]


def _num(body: dict, key: str, default=_MISSING) -> float:
    v = body.get(key, default) if default is not _MISSING else _need(body, key)
    if v is None:
        return None
    if not _is_number(v):
        raise BadRequest(f'{key} {v!r} is not a finite number')
    return float(v)


def _text(body: dict, key: str) -> str:
    v = _need(body, key)
    if not isinstance(v, str):
        raise BadRequest(f'{key} {v!r} is not text')
    return v


def _boolean(body: dict, key: str) -> bool:
    v = _need(body, key)
    if not isinstance(v, bool):
        raise BadRequest(f'{key} {v!r} is not true or false')
    return v


def _rate_lease(body) -> float:
    lease = _num(body, 'lease_s', None)
    return RATE_LEASE_S if lease is None else min(max(lease, RATE_LEASE_RANGE_S[0]), RATE_LEASE_RANGE_S[1])


def _act_rate(cam, body):
    return cam.set_rate(_num(body, 'yaw_dps'), _num(body, 'pitch_dps'), hold_s=_rate_lease(body))


def _act_ptz(cam, body):
    return cam.ptz(_text(body, 'name'))


def _act_angle(cam, body):
    yaw, pitch = _num(body, 'yaw_deg', None), _num(body, 'pitch_deg', None)
    if yaw is None and pitch is None:
        raise BadRequest('yaw_deg and pitch_deg missing')
    return cam.set_angle(yaw, pitch, _num(body, 'speed_dps', None))


def _picked(chosen, offered) -> Optional[list]:
    """The entries of offered that chosen lists, in offered order; None unless chosen is a list of them, each once."""
    if (not isinstance(chosen, list) or not chosen or len(set(map(str, chosen))) != len(chosen)
            or not all(isinstance(c, str) and c in offered for c in chosen)):
        return None
    return [c for c in offered if c in chosen]


def streams_named(profile, chosen) -> list:
    """The streams a capture saves on System storage: the profile's streams, each once, in profile order."""
    offered = list(getattr(profile, 'streams', {}) or {})
    picked = _picked(chosen, offered)
    if picked is None:
        raise BadRequest(f'streams {chosen!r} is not a list of {" and ".join(offered) or "the camera streams"}')
    return picked


def _capture_kwargs(cam, body, profile=None) -> dict:
    # Over the control socket the camera serves no profile: the caller passes the handle's.
    kwargs = {} if body.get('targets') is None else {'targets': _record_targets_named(body)}
    if body.get('streams') is not None:
        table = profile if profile is not None else getattr(cam, 'profile', None)
        kwargs['streams'] = streams_named(table, body.get('streams'))
    return kwargs


def _act_capture(cam, body, profile=None):
    """The photo buttons name their targets; a capture without targets takes the camera's recording.card and host."""
    kwargs = _capture_kwargs(cam, body, profile)
    if body.get('count') is not None:
        count = _num(body, 'count')
        if not float(count).is_integer():
            raise BadRequest(f'count {count} is not an integer')
        result = cam.capture_interval(int(count), _num(body, 'interval_s'), **kwargs)
    else:
        result = cam.capture(**kwargs)
    return (photo_text(result, TARGET_LABELS) or None) if isinstance(result, dict) else result


def record_targets_of(profile, streams) -> list:
    """Record targets the camera view offers: card on a REC profile, host when the profile has a stream."""
    out = []
    if 'REC' in (getattr(profile, 'supports', set()) or set()):
        out.append('card')
    if streams:
        out.append('host')
    return out


def record_select_of(profile, streams=None) -> list:
    """Targets the camera view offers a box for: card on a CAP or REC profile, host when the profile has a stream."""
    streams = list(getattr(profile, 'streams', {}) or {}) if streams is None else streams
    supports = getattr(profile, 'supports', set()) or set()
    return [t for t, has in (('card', bool({'CAP', 'REC'} & set(supports))), ('host', bool(streams))) if has]


def record_select_values(body, profile=None) -> dict:
    """{card, host, streams} of a targets post: card and host true or false, streams the stored stream choice."""
    if not isinstance(body, dict):
        raise BadRequest('body is not a JSON object. Send card or host, true or false.')
    values = {t: body[t] for t in RECORD_TARGET_NAMES if t in body}
    if not values and body.get('streams') is None:
        raise BadRequest('card and host missing. Send card or host, true or false.')
    for t, v in values.items():
        if not isinstance(v, bool):
            raise BadRequest(f'{t} {v!r} is not true or false')
    if body.get('streams') is not None:
        if profile is not None:
            values['streams'] = streams_named(profile, body['streams'])
        elif isinstance(body['streams'], list) and body['streams'] and all(
                isinstance(x, str) for x in body['streams']):
            values['streams'] = list(dict.fromkeys(body['streams']))
        else:
            raise BadRequest(f'streams {body["streams"]!r} is not a list of the camera streams')
    return values


def record_select_refusal(name: str, profile, values) -> Optional[str]:
    """The refusal of a capture box the model lacks, in the box names; None when the model has every one asked."""
    offered = record_select_of(profile)
    absent = [t for t in RECORD_TARGET_NAMES if t in values and t not in offered]
    if not absent:
        return None
    model = model_label(profile) or 'this model'
    way = f' Tick {" or ".join(TARGET_LABELS[t] for t in offered)}.' if offered else ''
    return f'{name}.targets  refused - {TARGET_LABELS[absent[0]]} absent on {model}.{way}'


def select_record_targets(context, name: str, handle, values: dict) -> dict:
    """recording.card and recording.host of one camera: the running camera applies them, then its camera file.

    Every bare capture and record (web, ROS, MAVLink) reads the camera's recording block; a failed write restores it.
    The reply contains only the targets the model has.
    """
    profile = effective_profile(handle)
    offered = record_select_of(profile)
    why = record_select_refusal(name, profile, values)
    if why:
        raise ValueError(why)
    cam = handle.camera
    current = dict(getattr(cam, 'recording', None) or {})
    merged = dict(current, **values)
    cam.set_recording_config(merged)
    try:
        _write_camera_keys(context, name, {f'recording.{t}': v for t, v in values.items()})
    except Exception:
        cam.set_recording_config(current)
        raise
    cfg = getattr(handle, 'cfg', None)
    if isinstance(cfg, dict):
        # The reload compares the file against the running block: both now carry the selection.
        rec = cfg.get('recording')
        if not isinstance(rec, dict):
            rec = cfg['recording'] = {}
        rec.update(values)
    out = {t: bool(merged.get(t)) for t in offered}
    if 'streams' in values:
        out['streams'] = list(values['streams'])
    return out


def _dotted(key) -> str:
    return '.'.join(key) if isinstance(key, tuple) else str(key)


def _write_camera_keys(context, name: str, values: dict) -> None:
    """Sets dotted keys of camera name in its camera file through the bridge's writer, which runs its callback."""
    values = {_dotted(k): v for k, v in values.items()}
    shown = ' and '.join(camera_key_label(k) for k in values)
    writer = getattr(getattr(context, 'identity', None), 'file', None)
    if callable(getattr(writer, 'write_camera', None)):
        why = writer.write_camera(name, values)
    elif callable(getattr(context, 'camera_write', None)):
        try:
            context.camera_write(name, values)
        except Exception as e:
            why = getattr(e, 'text', '') or str(e)
        else:
            why = ''
    else:
        why = 'no camera file on this bridge'
    if why:
        where = getattr(context, 'config_path', '')
        raise config_store.StoreWriteError(f'{name}  {shown} not written: {str(why).rstrip(".")}. Check {where}.')


def camera_parts(block, key) -> tuple:
    """Path parts of a camera key given as parts or as a dotted path; settings keys as setting_parts places them."""
    if isinstance(key, tuple):
        return key
    if key.startswith('settings.'):
        return setting_parts(block, key[len('settings.'):])
    return tuple(key.split('.'))


def _listed(params: Mapping) -> list:
    """The camera names a fleet view lists, in its order."""
    names = params.get('cameras') if isinstance(params, Mapping) else None
    return [n for n in names if isinstance(n, str)] if isinstance(names, list) else []


def fleet_camera_config(doc, name: str) -> Optional[dict]:
    """The block camera name starts with from fleet document doc, as the bridge builds it; None when doc lacks it."""
    from .headless import camera_config, flatten
    params = params_block(doc)
    if params is None or name not in _listed(params):
        return None
    return camera_config(flatten(params), name)


def _restart_part(cfg) -> Optional[dict]:
    """cfg with the retired keys carried over and left out, and without the keys the camera applies at runtime."""
    if not isinstance(cfg, dict):
        return None
    out = copy.deepcopy(cfg)
    # A block the bridge started from before a write carried its retired keys over compares equal to the result.
    retire_block(out)
    for path in LIVE_CAMERA_KEYS:
        for parts in key_parts(out, path):
            pop_parts_pruned(out, parts)
    return out


def restart_waits(running, filed) -> bool:
    """True when a camera's running block differs from its file in a key the bridge reads only at its start."""
    a, b = _restart_part(running), _restart_part(filed)
    return a is None or b is None or a != b


def _recording_now(handle) -> bool:
    state = _state_of(getattr(handle, 'camera', None)) or {}
    targets = state.get('recording_targets')
    return bool(state.get('recording')) or (isinstance(targets, dict) and TARGET_ON in targets.values())


def _act_record(cam, body, profile=None):
    # A bare False result reads as 'not sent': a sent record returns text or None.
    if body.get('targets') is not None:
        kwargs = _capture_kwargs(cam, body, profile)
        on = _boolean(body, 'on')
        text = targets_text(cam.record(on, **kwargs), TARGET_LABELS)
        return text or None
    if body.get('on') is None:
        on = cam.record_toggle()
        targets = (_state_of(cam) or {}).get('recording_targets')
    else:
        on = _boolean(body, 'on')
        targets = cam.record(on)
    text = targets_text(targets, TARGET_LABELS)
    return ('on' if on else 'off') + (f', {text}' if text else '')


def _record_targets_named(body) -> list:
    """The record and photo buttons' target list: card, host or both, each once."""
    chosen = body.get('targets')
    picked = _picked(chosen, RECORD_TARGET_NAMES)
    if picked is None:
        raise BadRequest(f'targets {chosen!r} is not a list of card and host')
    return picked


def _act_zoom(cam, body):
    if body.get('continuous') is not None:
        direction = _num(body, 'continuous')
        if direction not in (-1.0, 0.0, 1.0):
            raise BadRequest(f'continuous {direction:g} is not -1, 0 or 1')
        return cam.zoom_continuous(direction)
    if body.get('preset') is not None:
        return cam.zoom_preset(_text(body, 'preset'))
    if body.get('direction') is not None:
        direction = body['direction']
        if not isinstance(direction, str):
            if not _is_number(direction) or direction not in (1, -1):
                raise BadRequest(f'direction {direction!r} is not in, out, 1 or -1')
            direction = 'in' if direction > 0 else 'out'
        return cam.zoom_step(direction)
    if body.get('step') is not None:
        # The slider's step: the reply does not wait for the camera, and a newer step retargets the move.
        step = _num(body, 'step')
        if not step.is_integer():
            raise BadRequest(f'step {step} is not an integer')
        return cam.zoom_goto(int(step))
    raise BadRequest('preset, direction, step or continuous missing')


def _frame_group(setting) -> Optional[str]:
    tag = getattr(setting, 'tag', None)
    return tag if tag in FRAME_GROUP_TAGS else None


def _requested(cam, key: str, value, profile=None):
    """value as the profile setting key normalises it, the value itself where the profile lacks key."""
    # Over the control socket the camera serves no profile: the caller passes the handle's.
    table = profile if profile is not None else getattr(cam, 'profile', None)
    setting = (getattr(table, 'settings', None) or {}).get(key)
    if setting is None:
        return value
    try:
        return profiles_mod.validate(setting, value)
    except ValueError:
        return value


class SettingReply(dict):
    """The reply of one setting write the camera answered: the value written; applied is always true."""


def _act_setting(cam, body, profile=None):
    key = _text(body, 'key')
    value = _need(body, 'value')
    written = cam.set_setting(key, value)
    return SettingReply(key=key, value=_requested(cam, key, value, profile) if written is None else written,
                        applied=True)


def _act_palette(cam, body, profile=None):
    name = _text(body, 'name')
    result = cam.set_palette(name)
    return SettingReply(key='palette', value=result if isinstance(result, str) and result else
                        _requested(cam, 'palette', name, profile), applied=True)


def _act_settings(cam, body, profile=None):
    """Per key (True, written) or (False, refusal); a frame group with one refused key writes none of its keys."""
    values = _need(body, 'values')
    if not isinstance(values, dict) or not values:
        raise BadRequest(f'values {values!r} is not a mapping of setting to value')
    table = getattr(profile if profile is not None else getattr(cam, 'profile', None), 'settings', None) or {}
    refused: dict = {}
    for key, value in values.items():
        setting = table.get(key)
        if setting is None or _frame_group(setting) is None:
            continue
        try:
            profiles_mod.validate(setting, value)
        except ValueError as e:
            refused[key] = str(e)
    blocked = {_frame_group(table[k]) for k in refused}
    results: dict = {k: (False, m) for k, m in refused.items()}
    for key in values:
        if key not in refused and key in table and _frame_group(table[key]) in blocked:
            first = setting_label(next(k for k in refused if _frame_group(table[k]) == _frame_group(table[key])))[0]
            results[key] = (False, f'{setting_label(key)[0]}  not written - {first} refused. Correct {first}.')
    rest = {k: v for k, v in values.items() if k not in results}
    if rest:
        for key, (ok, value) in cam.set_settings(rest).items():
            results[key] = (ok, value)
    return {k: results[k] for k in values if k in results}


def _failed_text(key: str, message) -> str:
    """A refused setting's message led by its subject: the key or label it already names, else the key."""
    text = str(message)
    label = setting_label(key)[0]
    if text.startswith(f'{label} '):
        return text
    if text.startswith(f'{key} '):
        return label + text[len(key):]
    return f'{label}  {text}'


def _act_mount(cam, body):
    from . import camera as camera_mod
    mode = _text(body, 'mode')
    angle = _num(body, 'install_angle_deg', None)
    readback = cam.set_mount(mode) if angle is None else cam.set_mount(mode, angle)
    state = _state_of(cam) or {}
    return {'mount': camera_mod.MOUNT_OF_MODE.get(mode, mode),
            'install_angle_deg': readback if _is_number(readback) else None,
            'gimbal_state': state.get('gimbal_state', ''), 'gimbal_state_left_s': state.get('gimbal_state_left_s')}


def _act_install_angle(cam, body, profile=None):
    """The install angle of a model without a Nose mount; the reply is the angle the camera reads back."""
    if profile is not None and not angle_alone(profile):
        raise _Refused(f'refused - Install angle goes with the Nose mount on {model_label(profile)}. '
                       'Use the mount action.' if has_install_angle(profile)
                       else f'refused - Install angle absent on {model_label(profile)}. '
                            'Send it to a camera that has Install angle.')
    try:
        angle = cam.set_install_angle(_num(body, 'install_angle_deg'))
    except Exception as e:
        # No reply or another value from the camera: the AI channel's line without its subject is the refusal.
        if any(c.__name__ == 'AiCommandError' for c in type(e).__mro__):
            raise _Refused(str(e).split('  ', 1)[-1]) from e
        raise
    return float(angle) if _is_number(angle) else None


def _act_ranging(cam, body):
    """The rangefinder reads every 500 ms while on; the reply is the switch state the camera accepted."""
    return 'on' if cam.set_ranging(_boolean(body, 'on')) else 'off'


def _act_ai_enable(cam, body):
    return cam.ai_enable(_boolean(body, 'on'))


def action_timeout_s(action: str) -> float:
    """Time the page waits for the reply of action."""
    return ACTION_TIMEOUT_S + ACTION_EXTRA_S.get(action, 0.0)


def _act_network(cam, body):
    """The address change routine moves the camera; the bridge then writes ip and identity.last_ip and moves the link.

    The gateway is the one the body names, else '': the routine keeps the camera's own where it is in the new subnet.
    """
    fields = {}
    for key in NETWORK_FIELDS:
        value = body.get(key)
        if value in (None, ''):
            continue
        if not isinstance(value, str) or not _ipv4(value.strip()):
            raise BadRequest(f'{NETWORK_LABELS[key]} {value!r} is not an IPv4 address. Enter an address such as '
                             '192.168.144.108.')
        fields[key] = value.strip()
    if 'ip' not in fields:
        raise BadRequest('IP address missing. Enter the camera address.')
    gateway = fields.get('gateway', '')
    try:
        move = cam.set_network
    except AttributeError:
        raise _Refused('network  address write not served. Update and restart skydroid_bridge.service.') from None
    move(fields['ip'], gateway, dns=fields.get('dns'), bns=fields.get('backup_dns'))


def _state_of(cam) -> Optional[dict]:
    try:
        state = cam.state
    except Exception:
        return None
    return state if isinstance(state, dict) else None


# Actions that take the profile in force as a third argument.
PROFILE_ACTIONS = ('capture', 'record', 'setting', 'palette', 'install_angle')
ACTIONS: dict = {
    'rate': _act_rate,
    'angle': _act_angle,
    'ptz': _act_ptz,
    'center': lambda cam, body: cam.center(),
    'point_down': lambda cam, body: cam.point_down(),
    'stop': lambda cam, body: cam.stop_motion(),
    'capture': _act_capture,
    'record': _act_record,
    'zoom': _act_zoom,
    'lens': lambda cam, body: cam.set_lens(_text(body, 'lens')),
    'palette': _act_palette,
    'setting': _act_setting,
    'settings': _act_settings,
    'ai_enable': _act_ai_enable,
    'range': lambda cam, body: cam.measure_range(),
    'ranging': _act_ranging,
    'refresh': lambda cam, body: cam.refresh(),
    'network_reset': lambda cam, body: cam.network_reset(),
    'network': _act_network,
    'reboot': lambda cam, body: cam.reboot(),
    'mount': _act_mount,
    'install_angle': _act_install_angle,
    'calibrate': lambda cam, body: cam.calibrate(_text(body, 'kind')),
    'vignetting': lambda cam, body: cam.correct_vignetting(),
    # The camera's recording.card and recording.host: applied by the bridge and written to the camera file.
    'targets': None,
    # The bridge's side of the camera starts again from its camera file; the camera itself does not reboot.
    RESTART_ACTION: None,
}


def disarmed_gate(handle, what: str) -> tuple:
    """(refusal or None, note): refused while armed, allowed with a note when no autopilot heartbeat was received."""
    vehicle = getattr(handle, 'vehicle', None)
    armed = None
    if vehicle is not None:
        try:
            armed = vehicle.armed()
        except Exception:
            armed = None
    if armed is True:
        return f'{what}  refused - vehicle armed. Disarm, then try again.', ''
    return None, ARMED_UNKNOWN if armed is None else ''


def _error_kind(e: Exception) -> str:
    # Matched by class name: camera.py and transport.py stay importable without the web layer.
    for cls in type(e).__mro__:
        if cls.__name__ in ('UnsupportedError', 'RefusedError', 'Refused'):
            return 'refused'
        if cls.__name__ == 'TransportError':
            return 'link'
        if cls.__name__ == 'StoreWriteError':
            return 'store'
    if isinstance(e, ValueError):
        return 'refused'
    return 'error'


def _kind_status(kind: str) -> int:
    return {'refused': 409, 'link': 502}.get(kind, 500)


def _not_found(e: Exception) -> bool:
    return any(c.__name__ == 'NotFound' for c in type(e).__mro__)


def failure_reply(what: str, e: Exception) -> tuple:
    """(status, message) of an exception at a reply site; the journal line keeps a fault's class and text."""
    kind = _error_kind(e)
    if kind in ('error', 'store'):
        log.error(f'{what}  {type(e).__name__}: {e}')
    status = _kind_status(kind)
    return status, (f'{what}  failed. Check the bridge log.' if kind == 'error' else str(e))


def first_line(what: str, e: Exception) -> str:
    """The first line of an exception's text for a page; an exception without text journals its class."""
    lines = str(e).strip().splitlines()
    if lines:
        return lines[0]
    log.warning(f'{what}  {type(e).__name__} without text')
    return 'no detail'


# Node tab sections by key head, in page order.
NODE_SECTIONS = (('ROS', ('ros',)), ('Media', ('recording',)), ('MAVLink', ('mavlink',)), ('Web UI', ('web',)))
# The Cameras area of the configuration page contains the camera list and the search keys.
CAMERAS_AREA = 'Cameras'
CAMERAS_AREA_HEADS = ('cameras', 'discovery')
# The start that applies a node key, first match by path prefix; 'now': at once, at the next capture or router sync.
NODE_UNITS = ((ROUTER_CONF_KEY, 'now'), (ROUTER_MANAGE_KEY, 'now'), ('ros', 'ros'), ('mavlink', 'mavlink'),
              ('recording', 'now'),
              ('discovery.enabled', 'bridge'), ('discovery', 'find'), ('web.port', 'listen'), ('web.bind', 'listen'),
              ('web', 'web'))


def node_section(path: str) -> str:
    """The Node tab section of a node key, CAMERAS_AREA for a key of the Cameras area, '' for any other key."""
    head = path.split('.', 1)[0]
    if head in CAMERAS_AREA_HEADS:
        return CAMERAS_AREA
    return next((name for name, heads in NODE_SECTIONS if head in heads), '')


def node_unit(path: str) -> str:
    """'bridge', 'ros', 'mavlink', 'find', 'web', 'listen' or 'now': the start that applies a node key."""
    return next((unit for p, unit in NODE_UNITS if path == p or path.startswith(p + '.')), 'bridge')


def _placed(k: dict, section: str) -> dict:
    unit = node_unit(k['path'])
    return dict(k, section=section, restart=unit, basic=bool(k.get('basic')))


def node_sections(keys: list) -> list:
    """[{name, keys}] of the Node tab in order."""
    by_name: dict = {name: [] for name, _ in NODE_SECTIONS}
    for k in keys:
        path = k.get('path')
        section = node_section(path) if isinstance(path, str) else ''
        if section in by_name and not k.get('hidden'):
            by_name[section].append(_placed(k, section))
    out = []
    for name, section in by_name.items():
        if not section:
            continue
        out.append({'name': name, 'keys': section})
    return out


def cameras_area_keys(keys: list) -> list:
    """The node keys the Cameras area writes: the search keys and the camera status rate."""
    return [_placed(k, CAMERAS_AREA) for k in keys if isinstance(k.get('path'), str) and k['path'] != 'cameras'
            and node_section(k['path']) == CAMERAS_AREA and not k.get('hidden')]


def node_values(params: dict, keys: list) -> dict:
    """path to value of every node key the file sets."""
    out = {}
    for k in keys:
        v = get_path(params, k['path'])
        if v is not _MISSING and not isinstance(v, dict):
            out[k['path']] = v
    return out


def node_value_refusal(spec: dict, value) -> Optional[tuple]:
    """(condition, way out) of value for one node key by its schema type, allowed values and range; None accepts it."""
    if value is None:
        return None
    t = spec.get('type')
    shown = _number_text(value) if _is_number(value) else jsonable_text(value)
    why = None
    if t == 'bool' and not isinstance(value, bool):
        why = f'{shown} is not true or false'
    elif t == 'int' and not _is_int(value):
        why = f'{shown} not a whole number'
    elif t == 'float' and not _is_number(value):
        why = f'{shown} not a number'
    elif t == 'list' and not isinstance(value, list):
        why = f'{shown} is not a list'
    elif t == 'names_off' and not (isinstance(value, list) and all(isinstance(v, str) for v in value)):
        why = f'{shown} is not a list of names'
    elif t in ('text', 'str', 'ipv4', 'host') and not isinstance(value, str):
        why = f'{shown} is not text'
    elif spec.get('allowed') and value not in spec['allowed']:
        why = f'{shown} not one of {", ".join(str(a) for a in spec["allowed"])}'
    if why:
        return why, ''
    rng = spec.get('range')
    if rng and _is_number(value):
        lo, hi = rng
        low = bool(spec.get('min_exclusive'))
        if (lo is not None and (value <= lo if low else value < lo)) or (hi is not None and value > hi):
            if low and lo is not None and value <= lo:
                return f'{shown} not above {_number_text(lo)}', ''
            if lo is not None and hi is not None:
                return f'{shown} outside {_number_text(lo)} to {_number_text(hi)}', ''
            return (f'{shown} below {_number_text(lo)}' if hi is None else f'{shown} above {_number_text(hi)}'), ''
    return None


def _fresh_refusal(before: list, after: list) -> Optional[tuple]:
    """(condition, way out) of the first error after contains and before does not; None when the write adds none."""
    fresh = _fresh_errors(before, after)
    return _condition_of(fresh[0]['message']) if fresh else None


def _value_text(value) -> str:
    if value is None:
        return 'default'
    if isinstance(value, str):
        return value if value else "''"
    return jsonable_text(value)


def stream_fps(h, state, streams) -> dict:
    """Frame rate of each stream: the camera's own setting on the main stream, else the decoded rate, else None."""
    settings = state.get('settings') if isinstance(state, dict) else None
    measured: dict = {}
    rates = getattr(getattr(h, 'video', None), 'frame_rates', None)
    if callable(rates):
        try:
            measured = dict(rates() or {})
        except Exception:
            measured = {}
    out = {}
    for s in streams:
        own = settings.get('video.fps') if isinstance(settings, dict) and s == profiles_mod.MAIN_STREAM else None
        out[s] = next((v for v in (own, measured.get(s)) if _is_number(v) and v > 0), None)
    return out


def is_camera_file(doc) -> bool:
    """True for one camera's file: model and address at the top level, no saved-profile or bridge-wide block."""
    return isinstance(doc, dict) and 'profile' in doc and 'ip' in doc and 'camera' not in doc \
        and params_block(doc) is None


def _hit(hit) -> tuple:
    """(address, model string) of one search reply, given as a pair or as a mapping."""
    if isinstance(hit, Mapping):
        return str(hit.get('ip') or ''), str(hit.get('model') or '')
    ip, model = (list(hit) + ['', ''])[:2]
    return str(ip or ''), str(model or '')


def found_rows(hits, listed: Mapping, profiles: Mapping, factory, prefix: str) -> list:
    """One row per camera found: listed camera, name, address mark (factory, shared or '') and proposed address.

    A listed camera carries no mark and no proposal: its address changes only in its own settings.
    """
    replies = [_hit(h) for h in hits]
    at: dict = {}
    for name, (ip, _) in listed.items():
        at.setdefault(ip, name)
    taken = set(factory) | {ip for ip, _ in listed.values() if ip} | {ip for ip, _ in replies}
    answers = collections.Counter(ip for ip, _ in replies)
    out = []
    for ip, model in replies:
        pname = profiles_mod.profile_for_model(model)
        profile = profiles.get(pname)
        own = {str(getattr(profile, 'default_ip', ''))} if profile is not None else set(factory)
        holder = at.get(ip)
        # Another model on a listed camera's address is another unit, not the listed camera.
        other = holder is not None and bool(model) and bool(listed[holder][1]) \
            and profiles_mod.profile_for_model(listed[holder][1]) != pname
        if other:
            holder = None
        shared = other or answers[ip] > 1
        mark = 'shared' if shared else ('factory' if ip in own else '')
        if holder is not None or not _ipv4(ip) or ipaddress.IPv4Address(ip).is_loopback:
            mark = ''
        proposed = next_free_address(ip, taken) if mark else None
        if proposed:
            taken.add(proposed)
        out.append({'ip': ip, 'model': model, 'profile': pname, 'configured_as': holder,
                    'suggested_name': f'{prefix}_{ip.rsplit(".", 1)[-1]}', 'address': mark, 'proposed_ip': proposed,
                    'address_write': profile is not None and address_change.can_change(profile)})
    return out


def _service_units(facts) -> Mapping:
    services = facts.get('services') if isinstance(facts, Mapping) else None
    units = services.get('units', services) if isinstance(services, Mapping) else None
    return units if isinstance(units, Mapping) else {}


def adapter_states(facts) -> dict:
    """{ros, mavlink}: True while the adapter service runs, False while it is off; absent when not reported."""
    units = _service_units(facts)
    out = {}
    for name in ADAPTERS:
        unit = units.get(name)
        state = unit.get('state') if isinstance(unit, Mapping) else None
        if isinstance(state, str) and state != 'absent':
            out[name] = state in ('running', 'starting')
    return out


_VARIANTS: dict = {}
# Profiles cached by (profile, model reply); a camera restart builds new profile objects, so the table stays small.
VARIANTS_HELD = 64


def reported_model(h) -> str:
    """The model string the camera answered, '' before its first answer."""
    return str((_state_of(getattr(h, 'camera', None)) or {}).get('model') or '')


def effective_profile(h):
    """The profile in force for a running camera: the variant its model reply selects (C12PRO on the c12 file,
    C14LITE on the c14 file), as the camera runs on it, else the handle's profile with that variant applied."""
    cam = getattr(h, 'camera', None)
    if getattr(cam, 'base_profile', None) is not None and getattr(cam, 'profile', None) is not None:
        return cam.profile
    profile = getattr(h, 'profile', None)
    model = reported_model(h)
    if profile is None or not model:
        return profile
    key = (id(profile), model_key(model))
    held = _VARIANTS.get(key)
    if held is not None and held[0] is profile:
        return held[1]
    from . import camera as camera_mod
    resolve = getattr(camera_mod, 'variant_profile', None)
    try:
        found = (resolve(profile, model) if callable(resolve) else None) or profile
    except Exception:
        found = profile
    if len(_VARIANTS) >= VARIANTS_HELD:
        _VARIANTS.clear()
    _VARIANTS[key] = (profile, found)
    return found


def model_key(text) -> str:
    """A model string in upper case without separators: C14PRO for C14Pro, C14 Pro or C14-PRO."""
    return re.sub(r'[^0-9A-Z]', '', str(text or '').upper())


def mount_restarts_camera(h, profile) -> bool:
    """True on a model whose mount change restarts the whole camera."""
    flag = getattr(profile, 'mount_restarts', None)
    if isinstance(flag, bool):
        return flag
    return model_key(reported_model(h) or getattr(profile, 'model', '')) in MOUNT_RESTART_MODELS


def mount_confirmation(name: str, profile, restarts: bool) -> Optional[dict]:
    """The one confirmation of a mount change, a title per mount the model offers; None without a mount."""
    from . import camera as camera_mod
    options = camera_mod.mount_choices(profile)
    if not options:
        return None
    body = MOUNT_CONFIRM_BODY + (f' {MOUNT_RESTART_LINE}' if restarts else '')
    return {'titles': {m: f'Change the mount of {name} to {MOUNT_LABELS.get(m, m)}?' for m in options},
            'body': body, 'confirm': 'Change mount', 'cancel': 'Cancel', 'restarts_camera': restarts}


def lens_switch(profile) -> bool:
    """True on a model with telephoto and wide lens buttons."""
    flag = getattr(profile, 'lens_switch', None)
    if isinstance(flag, bool):
        return flag
    return zoom_kind(profile) == 'hybrid' and 'DZM' in (getattr(profile, 'supports', ()) or ())


def vendor_features(profile) -> dict:
    """The vendor features a model offers, from the profile in force."""
    supports = set(getattr(profile, 'supports', ()) or ())
    functions = set((getattr(profile, 'ai', None) or {}).get('functions', ()) or ())
    settings = getattr(profile, 'settings', None) or {}
    scene = settings.get(SCENE_SETTING)
    return {
        'range': 'SLR' in supports,
        'lens': lens_switch(profile),
        'stream_format': [k for k in STREAM_FORMAT_SETTINGS if k in settings],
        'geotag': 'CAP' in supports and 'geotag_capture' in functions,
        'ai_enable': bool({'ai_switch', 'track'} & functions),
        'targets': 'targets' in functions,
        'landing': 'landing' in functions,
        'zoom_to_step': 'zoom_ratio' in functions,
        'scene_modes': list(getattr(scene, 'values', None) or ()) if scene is not None else [],
        'joystick_zoom_scale': getattr(profile, 'joystick_zoom_scale', False) is True,
    }


def rates_zoom_scaled(h, profile) -> bool:
    """True while the camera's gimbal.rate_zoom_scaled is on, as its pointer applies it, on a model with zoom steps."""
    if 'DZM' not in (getattr(profile, 'supports', ()) or ()) or not getattr(profile, 'zoom_step_max', 0):
        return False
    applied = getattr(getattr(h, 'pointer', None), 'rate_zoom_scaled', None)
    if isinstance(applied, bool):
        return applied
    cfg = getattr(h, 'cfg', None)
    gimbal = cfg.get('gimbal') if isinstance(cfg, Mapping) else None
    return isinstance(gimbal, Mapping) and gimbal.get('rate_zoom_scaled') is True


def camera_capabilities(h, name: str, profile) -> dict:
    """The capabilities of the profile in force, with the camera's own mount-aware limits where the camera serves
    them, its vendor features and its mount confirmation."""
    caps = _capabilities(profile)
    ptz = ptz_names(profile)
    caps['follow_lock'] = follow_lock(profile, ptz)
    state = _state_of(h.camera) or {}
    mount = state.get('mount')
    caps['can_calibrate'] = can_calibrate(ptz, profile, mount)
    caps['can_point_down'] = can_point_down(profile, ptz, mount)
    # The camera status carries the mount's ranges; over the control socket the camera serves no limits member.
    limits = state.get('limits')
    if isinstance(limits, Mapping):
        caps['limits'].update(limits)
    caps['features'] = vendor_features(profile)
    caps['features']['joystick_zoom_scale'] = rates_zoom_scaled(h, profile)
    caps['mount_confirm'] = mount_confirmation(name, profile, mount_restarts_camera(h, profile))
    caps['zoom_step_max'] = getattr(profile, 'zoom_step_max', 0)
    return caps


_LOST = object()


def _close(frames) -> None:
    close = getattr(frames, 'close', None)
    if callable(close):
        close()


class _CalSession:
    """Board detection on the latest decoded frame of one stream while the camera calibration mode or its board
    preview is on.

    The thread holds the frame iterator: it reopens a lost decoder, detects at the bounded rate, keeps the last
    detection for a capture, renews the zoom lock, and ends itself once no page has read the corners for
    CAL_POLL_IDLE_S. It writes no state after stop is set. A preview detects alone: it holds no zoom lock, keeps no
    frame and takes another board while it runs.
    """

    def __init__(self, api, camera: str, stream: str, h, board: tuple, zoom: bool, preview: bool = False):
        self.api = api
        self.camera, self.stream, self.h = camera, stream, h
        self.key = (camera, stream)
        self.board = board
        self.detector = cal.Captures(*board)
        self.preview = preview
        self.zoom = zoom and not preview
        self.lock = threading.Lock()
        self.changed = threading.Condition(self.lock)
        self.stop = threading.Event()
        self.phase = 'starting'
        self.frames = None
        self.thread: Optional[threading.Thread] = None
        self.seq = 0
        self.detection: Optional[dict] = None
        self.held = collections.deque(maxlen=CAL_HELD)
        self.captured_seq = 0
        self.frame_size: Optional[tuple] = None
        self.width: Optional[int] = None
        self.polled_t = time.monotonic()
        self.message = ''
        self.ended = ''
        self._closed = False
        self._jpeg = None
        self._jpeg_t = 0.0
        self._detected_t = 0.0
        self._next_detect = 0.0
        self._lock_renewed = 0.0

    def start(self, frames) -> None:
        self.frames = iter(frames)
        self.phase = 'capturing'
        self.thread = threading.Thread(target=self._run, name=f'calib-{self.camera}/{self.stream}', daemon=True)
        self.thread.start()

    def end(self, why: str) -> None:
        """Ends the session from outside the thread: the iterator closes now, the thread sees stop at its next check."""
        self.ended = self.ended or why
        self.stop.set()
        self.close_frames()

    def running(self) -> bool:
        """True from the start until a stop; a stopped session stays registered until its thread or its start ends."""
        return self.phase in ('starting', 'capturing') and not self.stop.is_set()

    def set_board(self, board: tuple) -> None:
        """Gives a preview another board; the detections of the old one leave at once."""
        with self.lock:
            self.board = board
            self.detector = cal.Captures(*board)
            self.detection = None
            self.held.clear()
            self.seq += 1
            self.changed.notify_all()

    def close_frames(self) -> None:
        with self.lock:
            # A corners read waiting for a newer detection answers once the session stops or ends.
            self.changed.notify_all()
            frames, self.frames = self.frames, None
            if self._closed or frames is None:
                return
            self._closed = True
        close = getattr(frames, 'close', None)
        if callable(close):
            try:
                close()
            except Exception:
                pass

    def poll(self, after: Optional[int] = None, wait_s: float = 0.0) -> dict:
        """The last detection for the corners route with the frame it was found in, the frame left out when after
        names that detection; a read naming the last detection waits up to wait_s for a newer one. Stamps the read
        that keeps the session alive."""
        with self.lock:
            self.polled_t = time.monotonic()
            if after is not None and wait_s > 0:
                self.changed.wait_for(lambda: self.seq != after or self.stop.is_set() or self.ended, wait_s)
            det = self.detection
            snap = {'seq': self.seq, 'found': bool(det and det['found']), 'frame_size': self.frame_size,
                    'points': list(det['points']) if det else [], 'age_s': round(time.monotonic() - det['t'], 2)
                    if det else None}
        if det is not None and det['seq'] != after:
            snap['image'] = self._image(det)
        return snap

    def detection_of(self, seq: int) -> Optional[dict]:
        """The held detection numbered seq, None once it has left; called with the lock held."""
        return next((d for d in self.held if d['seq'] == seq), None)

    @staticmethod
    def _image(det: dict) -> Optional[str]:
        """The frame of a detection as a JPEG data URL, encoded once."""
        url = det.get('image')
        if url is None:
            frame = det['jpeg']
            if isinstance(frame, (bytes, bytearray)):
                data = bytes(frame)
            else:
                import cv2
                ok, buf = cv2.imencode('.jpg', frame)
                if not ok:
                    return None
                data = buf.tobytes()
            url = det['image'] = 'data:image/jpeg;base64,' + base64.b64encode(data).decode('ascii')
        return url

    def _state(self) -> dict:
        try:
            state = self.h.camera.state
        except Exception:
            return {}
        return dict(state) if isinstance(state, Mapping) else {}

    def _reopen(self, reason: str) -> bool:
        """Opens the stream iterator again after a loss; False with the reason kept when the decoder stays lost."""
        self.message = reason
        try:
            frames = self.api.context.frames(self.camera, self.stream)
            if frames is None:
                raise FrameUnavailable(f'no decoded video of stream {self.stream}')
        except Exception as e:
            self.message = first_line(f'{self.camera}/{self.stream}  calibration', e)
            return False
        with self.lock:
            if self.stop.is_set():
                _close(frames)
                return False
            self.frames, self._closed = iter(frames), False
        self.message = ''
        return True

    def _run(self) -> None:
        reopens = 0
        try:
            while not self.stop.is_set():
                frames = self.frames
                if frames is None:
                    frame, reason = _LOST, self.message or 'decoder stopped'
                else:
                    try:
                        frame, reason = next(frames), ''
                    except StopIteration:
                        frame, reason = _LOST, 'decoder stopped'
                    except Exception as e:
                        frame, reason = _LOST, first_line(f'{self.camera}/{self.stream}  calibration', e)
                if frame is _LOST:
                    self.close_frames()
                    reopens += 1
                    if reopens > CAL_REOPEN_MAX:
                        self.message = f'{reason}. Open the stream preview, then start calibration again.'
                        self.ended = 'error'
                        break
                    if self.stop.wait(CAL_REOPEN_S):
                        break
                    self._reopen(reason)
                    continue
                now = time.monotonic()
                if frame is not None:
                    reopens = 0
                    self._jpeg, self._jpeg_t = frame, now
                if now - self.polled_t > CAL_POLL_IDLE_S:
                    self.ended = 'idle'
                    break
                if self._jpeg is not None and self._jpeg_t > self._detected_t and now >= self._next_detect:
                    self._detect(self._jpeg, self._jpeg_t)
                # A renewal after Stop unlocked the zoom would hold it for ZOOM_LOCK_TTL_S more.
                if self.zoom and not self.stop.is_set() and now - self._lock_renewed >= CAL_LOCK_RENEW_S:
                    self._lock_renewed = now
                    self.api._zoom_lock_renew(self)
        finally:
            self.close_frames()
            self.api._session_ended(self)

    def _detect(self, frame, frame_t: float) -> None:
        t0 = time.monotonic()
        self._detected_t = frame_t
        detector = self.detector
        try:
            gray, scale = cal.decode_gray(frame, cal.DETECT_WIDTH_MAX, self.width)
        except Exception as e:
            self.message = f'frame not decoded: {e}'
            self._next_detect = t0 + 1.0 / CAL_DETECT_HZ
            return
        try:
            pts = detector.detect(gray)
        except Exception as e:
            self.message = f'detection failed: {first_line(f"{self.camera}/{self.stream}  calibration", e)}'
            pts = None
        took = time.monotonic() - t0
        self._next_detect = t0 + max(1.0 / CAL_DETECT_HZ, 2.0 * took)
        if self.stop.is_set():
            return
        h, w = gray.shape[:2]
        size = cal.jpeg_size(frame) if isinstance(frame, (bytes, bytearray)) else (w, h)
        full = (int(size[0]), int(size[1])) if size else (w * scale, h * scale)
        state = self._state()
        found = pts is not None and len(pts) > 0
        points = [[round(float(x), 4), round(float(y), 4)] for x, y in ((pts + 0.5) / [w, h]).tolist()] if found \
            else []
        with self.lock:
            # A search that a board change overtook gives no detection.
            if self.stop.is_set() or self.detector is not detector:
                return
            self.seq += 1
            self.width = full[0]
            self.frame_size = full
            self.detection = {'seq': self.seq, 'jpeg': frame, 'scale': scale, 'raw': pts, 'points': points,
                              'found': found, 'orientation': cal.current_orientation(state),
                              'zoom_step': state.get('zoom_step'), 't': t0, 'took': took}
            self.held.append(self.detection)
            self.changed.notify_all()


class WebApi:
    """Route handlers of web_server over one BridgeContext."""

    def __init__(self, context: BridgeContext, config: WebConfig = WebConfig()):
        self.context = context
        self.config = config
        self.started = time.monotonic()
        self._apply_lock = threading.Lock()
        self._save_lock = threading.RLock()
        self._router_lock = threading.Lock()
        self._router_cache: Optional[tuple] = None
        self._router_probe: Optional[tuple] = None
        self._pool = concurrent.futures.ThreadPoolExecutor(max_workers=ACTION_WORKERS,
                                                           thread_name_prefix='web-action')
        self._free_workers = threading.BoundedSemaphore(ACTION_WORKERS)
        self._rate = _RateWatch(self._stop_from_watch)
        self._zoom_lock = threading.Lock()
        self._zoom_seq: dict = {}
        self._rate_seq_lock = threading.Lock()
        self._rate_seq: collections.OrderedDict = collections.OrderedDict()
        self._cal_lock = threading.Lock()
        self._cal_captures: dict = {}
        self._cal_sessions: dict = {}
        self._cal_phase: dict = {}
        self._cal_board_cache: dict = {}
        self._cal_threads: set = set()
        self._fleet_lock = threading.Lock()
        self._fleet_events: collections.deque = collections.deque(maxlen=FLEET_EVENTS_KEPT)
        self._fleet_seq = 0
        self._fleet_watched = False
        self._closing = threading.Event()

    def fleet_changed(self, body: dict) -> None:
        """Keeps one camera list change {rebuild: [names], kind} for the page event stream."""
        with self._fleet_lock:
            self._fleet_seq += 1
            self._fleet_events.append((self._fleet_seq, dict(body)))

    def _written(self) -> None:
        """Tells the pages that a setting changed: each one reads its values again."""
        self.fleet_changed({'rebuild': [], 'kind': 'written'})

    def fleet_events(self, after: int) -> tuple:
        """(newest sequence number, the changes kept after the sequence number after)."""
        with self._fleet_lock:
            return self._fleet_seq, [b for n, b in self._fleet_events if n > after]

    def watch_fleet(self) -> None:
        """Feeds fleet_changed once from the core's cfg pushes, or from the in-process context's change hook."""
        with self._fleet_lock:
            if self._fleet_watched:
                return
            self._fleet_watched = True
        subscribe = getattr(self.context, 'subscribe_pushes', None)
        if callable(subscribe):
            threading.Thread(target=self._watch_pushes, args=(subscribe,), name='web-fleet', daemon=True).start()
        elif hasattr(self.context, 'on_fleet_changed'):
            before = self.context.on_fleet_changed

            def changed(names, *kind, before=before):
                if callable(before):
                    before(names, *kind)
                change = {'rebuild': list(names or [])}
                if kind and kind[0]:
                    change['kind'] = kind[0]
                self.fleet_changed(change)
            self.context.on_fleet_changed = changed

    def _watch_pushes(self, subscribe) -> None:
        while not self._closing.is_set():
            try:
                for line in subscribe(['cfg']):
                    if self._closing.is_set():
                        return
                    if line.get('topic') == 'cfg' and isinstance(line.get('data'), dict):
                        self.fleet_changed(line['data'])
            except Exception:
                pass
            self._closing.wait(FLEET_RETRY_S)

    def close(self) -> None:
        self._closing.set()
        self._rate.close()
        with self._cal_lock:
            sessions = list(self._cal_sessions.values())
            threads = list(self._cal_threads)
        for s in sessions:
            s.end('closed')
        # A solve or detection left running inside OpenCV at interpreter exit aborts the process.
        for t in [getattr(s, 'thread', None) for s in sessions] + threads:
            if t is not None:
                t.join(CAL_CLOSE_WAIT_S)
        self._pool.shutdown(wait=False)

    def _handle(self, name: str):
        cams = getattr(self.context, 'cameras', None)
        return cams.get(name) if isinstance(cams, Mapping) else None

    def _stop_from_watch(self, name: str) -> bool:
        h = self._handle(name)
        return h.camera.stop_motion() if h is not None else False

    def _factory_addresses(self) -> frozenset:
        """The factory address of each model; profiles do not change while the page runs."""
        if getattr(self, '_factory', None) is None:
            profiles = self._profiles()
            found = frozenset(str(p.default_ip) for p in profiles.values() if getattr(p, 'default_ip', ''))
            if not profiles:
                return found
            self._factory = found
        return self._factory

    def status(self) -> tuple:
        try:
            facts = getattr(self.context, 'node_facts', None)
            extra = facts() if callable(facts) else {}
            adapters = adapter_states(extra)
            cams = {}
            for name, h in list(self.context.cameras.items()):
                cams[name] = self._camera_status(name, h, adapters)
            node = {
                'config_path': str(getattr(self.context, 'config_path', '')),
                'uptime_s': round(time.monotonic() - self.started, 1),
                'time_unix': round(time.time(), 3),
                'cameras': list(cams),
                'web': {'mjpeg_fps': self.config.mjpeg_fps, 'mjpeg_quality': self.config.mjpeg_quality,
                        'sse_hz': self.config.sse_hz},
            }
            node.update(extra or {})
            router = self._router_state()
            if router is not None:
                cfgs = [getattr(h, 'cfg', None) or {} for h in list(self.context.cameras.values())]
                linked = {mavlink_router.block_name(c.get('ip'), c.get('port') or 0) for c in cfgs if mavlink_linked(c)}
                node['mavlink_router'] = {'running': bool(router.get('running')), 'installed': router_present(router),
                                          'text': router_text(router), 'manage': router_managed(router),
                                          'foreign': router_foreign(router), 'warning': router_warning(router, linked)}
            elif self._router_present(None):
                # No running field: the web UI neither greys nor hides the MAVLink controls.
                node['mavlink_router'] = {'installed': True}
            else:
                node['mavlink_router'] = {'running': False, 'installed': False, 'text': ROUTER_ABSENT, 'manage': True,
                                          'foreign': [], 'warning': ''}
            reply = jsonable({'ok': True, 'node': node, 'cameras': cams})
            self._status_error = None
            return 200, reply
        except Exception as e:
            # Each open page polls the status twice a second: an error that holds logs once.
            if getattr(self, '_status_error', None) != str(e):
                log.error(f'status  {e}')
            self._status_error = str(e)
            return 500, {'ok': False, 'message': f'status  {e}'}

    def _camera_status(self, name: str, h, adapters: Mapping) -> dict:
        cfg = getattr(h, 'cfg', None) or {}
        profile = effective_profile(h)
        out: dict = {'name': name, 'profile': cfg.get('profile', ''),
                     'model': getattr(profile, 'model', ''), 'ip': getattr(h.camera, 'ip', cfg.get('ip', '')),
                     'zoom_kind': zoom_kind(profile)}
        try:
            out['state'] = h.camera.state
        except Exception as e:
            # A failed state read is no camera fault: the last error keeps faults and failed actions only.
            out['state'] = {'connected': False}
            out['status_error'] = str(e)
        out['port'] = getattr(h.camera, 'port', None) or cfg.get('port') or getattr(profile, 'port', None)
        # A branch acts on the camera only while its adapter service runs and the camera's own switch is on.
        out['switches'] = {
            'ros': config_store.switch_on(get_path(cfg, 'ros.enabled', None)) and getattr(h, 'ros', True) is not None
            and adapters.get('ros', True),
            'mavlink': config_store.switch_on(get_path(cfg, 'mavlink.enabled', None)) and adapters.get('mavlink', True),
            # The AI channel opens on every model whose profile has an AI block.
            'ai': bool(getattr(profile, 'ai', None)),
            # The camera's own ROS switch, whatever the ROS service.
            'ros_own': config_store.switch_on(get_path(cfg, 'ros.enabled', None)),
        }
        # Every stream the profile lists runs; the camera file only tunes them.
        streams = list(getattr(profile, 'streams', {}) or {})
        alive: dict = {s: None for s in streams}
        video = getattr(h, 'video', None)
        if video is not None and callable(getattr(video, 'streams_alive', None)):
            try:
                alive.update(video.streams_alive())
            except Exception:
                pass
        out['video'] = alive
        out['streams'] = streams
        # The camera's own address of each stream: every client pulling it receives a separate copy from the camera.
        ip = str(out['ip'] or '')
        out['stream_urls'] = {s: str(e['url']).replace('{ip}', ip)
                              for s, e in (getattr(profile, 'streams', {}) or {}).items()
                              if ip and isinstance(e, dict) and e.get('url')}
        # The host serves every stream again for any number of clients at rtsp://<host-address>:<port><path>.
        port = getattr(video, 'relay_port', None)
        out['relay_port'] = port if _is_int(port) and port > 0 else RELAY_PORT
        out['relay_paths'] = {s: f'/{name}/{s}' for s in streams}
        out['stream_fps'] = stream_fps(h, out['state'], streams)
        refusal, note = disarmed_gate(h, 'armed')
        out['armed'] = True if refusal else (None if note else False)
        out['capabilities'] = camera_capabilities(h, name, profile)
        if calibration_streams(profile):
            out['lens_calibration'] = self._lens_calibration_status(name, h, profile)
        # A variant can drop settings and streams of its profile file; the page gates on the variant's own entry.
        if profile is not None and getattr(profile, 'model', '') != getattr(getattr(h, 'profile', None), 'model', ''):
            out['entry'] = _variant_entry(out['profile'], profile)
        out['record_targets'] = record_targets_of(profile, streams)
        chosen = (out['state'] or {}).get('recording_select') or {}
        out['recording_select'] = {t: bool(chosen.get(t)) for t in record_select_of(profile, streams)}
        # The streams a capture saves without a screen behind it: the stored stream choice, else the main stream.
        stored = chosen.get('streams') if isinstance(chosen.get('streams'), list) else \
            get_path(cfg, 'recording.streams', None)
        kept = [x for x in stored if x in streams] if isinstance(stored, list) else []
        main = profiles_mod.MAIN_STREAM if profiles_mod.MAIN_STREAM in streams else (streams[:1] or [None])[0]
        out['recording_select']['streams'] = kept or ([main] if main else [])
        state = out['state'] if isinstance(out['state'], Mapping) else {}
        hit = collision_row(name, state, out['model'], out['profile'])
        offer = follow_row(name, state, out['model'], out['profile'])
        out['collision'] = hit['text'] if hit else None
        out['follow_offer'] = {'ip': offer['ip'], 'port': offer['port'], 'text': offer['text']} if offer else None
        return out

    def get_config(self) -> tuple:
        try:
            stored = self.context.load_config()
            doc = copy.deepcopy(stored)
        except Exception as e:
            return self._config_error(e)
        strip_retired(doc)
        # A camera is pending a restart on what the file contains, not on what its next write carries over.
        reply = {'ok': True, 'path': str(getattr(self.context, 'config_path', '')),
                 'config': doc, 'profiles': self._profile_summary(),
                 'calibrations': self._stored_calibrations(),
                 'restart_pending': self._restart_pending(stored)}
        listing = self._camera_files()
        if listing is not None:
            reply.update(root=listing['root'], files={e['name']: e.get('file', '') for e in listing['cameras']},
                         defaults={e['name']: self._camera_defaults(e, stored) for e in listing['cameras']})
        return 200, jsonable(reply)

    @staticmethod
    def _camera_defaults(entry: Mapping, doc) -> dict:
        """The defaults status of a listed camera with block, the keys Reset to defaults gives its model and variant."""
        out = dict(entry.get('defaults') or {})
        block = (params_block(doc) or {}).get(entry['name'])
        if isinstance(block, Mapping):
            # The variant is the model string the camera answers, else the one its file was made for.
            model = get_path(block, 'identity.model', None) or out.get('model')
            got = _model_block(str(block.get('profile') or 'generic'), model if isinstance(model, str) else None)
            if got is not None:
                out['block'] = got
        return out

    def _camera_files(self) -> Optional[dict]:
        """{root, cameras: [entry]} of the per-camera files, in name order; None on a bridge without them."""
        fn = getattr(self.context, 'camera_list', None)
        if not callable(fn):
            return None
        try:
            out = fn()
        except Exception as e:
            log.error(f'cameras  {type(e).__name__}: {e}')
            return None
        if isinstance(out, list):
            out = {'root': str(getattr(self.context, 'config_path', '')), 'cameras': out}
        if not isinstance(out, Mapping) or not isinstance(out.get('cameras'), list):
            return None
        cams = [dict(e) for e in out['cameras'] if isinstance(e, Mapping) and isinstance(e.get('name'), str)]
        return {'root': str(out.get('root') or ''), 'cameras': sorted(cams, key=lambda e: e['name'].casefold())}

    def _stored_calibrations(self) -> dict:
        """{file name: {image_size: [w, h], orientation}} of each valid calibration file of the config folder."""
        out = {}
        try:
            folder = calibrations_folder(getattr(self.context, 'config_path', ''))
            files = sorted(p for p in folder.iterdir() if p.suffix.lower() in CALIBRATION_SUFFIXES and p.is_file())
        except OSError:
            return out
        for path in files:
            try:
                facts = parse_calibration(path.read_text(encoding='utf-8'))
            except (OSError, UnicodeDecodeError, ValueError):
                continue
            out[path.name] = {'image_size': [facts['width'], facts['height']]}
            if facts['orientation'] is not None:
                out[path.name]['orientation'] = facts['orientation']
        return out

    def config_reload(self, body) -> tuple:
        """The camera and node files read again, and the key paths where they differ from the form's document."""
        body = body if isinstance(body, dict) else {}
        form = body.get('config')
        if form is not None and not isinstance(form, dict):
            return 400, {'ok': False, 'message': 'reload  config is not a JSON object. Send the form document.'}
        path = str(getattr(self.context, 'config_path', '') or '')
        try:
            invalidate = getattr(self.context, 'invalidate', None)
            if callable(invalidate):
                invalidate()
            stored = self.context.load_config()
            doc = copy.deepcopy(stored)
        except Exception as e:
            return 500, {'ok': False, 'message': f'reload  {e}. Check {path}.', 'changed': []}
        strip_retired(doc)
        changed, added, removed = [], [], []
        if form is not None:
            form = copy.deepcopy(form)
            strip_retired(form)
            fp, dp = params_block(form), params_block(doc)
            changed = _diff_paths(fp if fp is not None else form, dp if dp is not None else doc)
            before, now = _listed(fp or {}), _listed(dp or {})
            added = [n for n in now if n not in before]
            removed = [n for n in before if n not in now]
        if form is None:
            msg = f'reload  read {path}'
        elif changed:
            # A camera whose file appeared or was removed is named once, never by each of its keys.
            whole = set(added + removed)
            values = [c for c in changed if c != 'cameras' and c.split('.', 1)[0] not in whole]
            parts = [f'{", ".join(added)} added'] if added else []
            parts += [f'{", ".join(removed)} removed'] if removed else []
            if values:
                labels = [fleet_path_label(p, now) for p in values]
                shown = ', '.join(labels[:5]) + (f' and {len(labels) - 5} more' if len(labels) > 5 else '')
                count = '1 value differs' if len(values) == 1 else f'{len(values)} values differ'
                parts.append(f'{count} from the form: {shown}')
            msg = f'reload  {", ".join(parts)}' if parts else f'reload  {path} matches the form'
        else:
            msg = f'reload  {path} matches the form'
        return 200, jsonable({'ok': True, 'path': path, 'config': doc, 'changed': changed, 'added': added,
                              'removed': removed, 'message': msg, 'profiles': self._profile_summary(),
                              'restart_pending': self._restart_pending(stored)})

    def _profiles(self) -> Mapping:
        try:
            return self.context.profiles() or {}
        except Exception as e:
            log.error(f'profiles  {e}')
            return {}

    def _profile_summary(self) -> dict:
        out = {}
        for name, p in self._profiles().items():
            out[name] = {'model': p.model, 'streams': list(p.streams), 'settings': {
                k: {'type': s.type, 'values': s.values, 'range': s.range, 'default': s.default}
                for k, s in p.settings.items()}, 'default_ip': p.default_ip}
        return out

    def profiles(self) -> tuple:
        return 200, jsonable({'ok': True, 'profiles': self._profile_summary()})

    def schema(self) -> tuple:
        try:
            body = build_schema(self._profiles())
        except Exception as e:
            return self._schema_error(e)
        return 200, jsonable(dict(body, ok=True))

    def _node_keys(self) -> list:
        return _ordered(_camera_and_node_keys(_with_definition_host(_key_facts()))[0])

    def _config_error(self, e: Exception) -> tuple:
        return 500, {'ok': False, 'message': f'config  {e}. Check {getattr(self.context, "config_path", "")}.'}

    @staticmethod
    def _schema_error(e: Exception) -> tuple:
        log.error(f'schema  {e}')
        return 500, {'ok': False, 'message': f'schema  {e}. Check config/defaults.'}

    def _node_view(self) -> dict:
        """The node file document of the bridge, else the node part of its fleet view."""
        fn = getattr(self.context, 'node_doc', None)
        try:
            got = fn() if callable(fn) else None
        except Exception as e:
            # A core without the node file call still serves the fleet view.
            log.debug(f'node file  {type(e).__name__}: {e}')
            got = None
        node = got.get('node', got) if isinstance(got, Mapping) else None
        if isinstance(node, Mapping):
            return dict(node)
        params = params_block(self.context.load_config())
        if params is None:
            raise ValueError(f'{NODE_NAME}.ros__parameters missing')
        listed = set(_listed(params))
        return {k: v for k, v in params.items() if k != 'cameras' and k not in listed}

    def node_config(self) -> tuple:
        """The Node tab sections, the Cameras area search keys and the value of each node key the file sets."""
        try:
            keys = self._node_keys()
        except Exception as e:
            return self._schema_error(e)
        try:
            node = self._node_view()
        except Exception as e:
            return self._config_error(e)
        return 200, jsonable({'ok': True, 'path': str(getattr(self.context, 'config_path', '')),
                              'cameras': self._node_cameras(), 'sections': node_sections(keys),
                              'cameras_area': cameras_area_keys(keys), 'values': node_values(node, keys),
                              'running': self._web_running()})

    def _web_running(self) -> dict:
        """The web UI values this page process runs with, by node key path; a file value that differs is pending."""
        c = self.config
        return {'web.port': c.port, 'web.bind': c.bind, 'web.mjpeg_fps': c.mjpeg_fps,
                'web.mjpeg_quality': c.mjpeg_quality}

    def _node_cameras(self) -> list:
        """[{name, model, profile}] of every camera file, in name order, else of the fleet view's list."""
        profiles = self._profiles()
        listing = self._camera_files()
        if listing is not None:
            rows = [(e['name'], e.get('profile')) for e in listing['cameras']]
        else:
            params = params_block(self._saved_doc()) or {}
            rows = [(n, (params.get(n) or {}).get('profile') if isinstance(params.get(n), dict) else None)
                    for n in _listed(params)]
        out = []
        for name, pname in rows:
            profile = _lookup_profile(pname, profiles) if pname else None
            out.append({'name': name, 'model': model_label(profile) if profile is not None else str(pname or ''),
                        'profile': str(pname or '')})
        return out

    @staticmethod
    def _not_served(what: str, **extra) -> tuple:
        return 501, dict(extra, ok=False, message=f'{what}  not served. Update and restart skydroid_bridge.service.')

    def put_node_key(self, body, *, hidden: bool = False) -> tuple:
        """Writes one node key {path, value} to the node file, or with camera a key of that camera's file; null
        writes the default. hidden also takes the node keys no Node tab field shows, with the same checks."""
        if isinstance(body, dict) and 'camera' in body:
            return self.put_camera_key(body)
        if not isinstance(body, dict) or not isinstance(body.get('path'), str) or 'value' not in body:
            return 400, {'ok': False, 'message': 'node  body is not {path, value}. Send the key path and its value.'}
        path = body['path']
        try:
            specs = {k['path']: k for k in self._node_keys()}
        except Exception as e:
            return self._schema_error(e)
        spec = specs.get(path)
        # The router section's Router file field and its Manage router file switch write their hidden keys here.
        if spec is None or (spec.get('hidden') and not hidden and path not in (ROUTER_CONF_KEY, ROUTER_MANAGE_KEY)):
            return 404, {'ok': False, 'path': path,
                         'message': 'refused - no such node field'}
        if not callable(getattr(self.context, 'node_write', None)):
            return self._not_served(path, path=path)
        value = body['value']
        # JSON.parse in the browser turns 5.0 into 5; saved as an int it declares an INTEGER ROS parameter.
        if spec.get('type') == 'float' and _is_int(value):
            value = float(value)
        with self._save_lock:
            try:
                node = self._node_view()
            except Exception as e:
                return self._config_error(e)
            previous = get_path(node, path, None)
            if path in (ROUTER_CONF_KEY, ROUTER_MANAGE_KEY):
                then = ('set Router file' if path == ROUTER_CONF_KEY else
                        f'switch {mavlink_router.MANAGE_LABEL} {"on" if _flag(value, True) else "off"}')
                held = self._router_held('', then, hand=path == ROUTER_CONF_KEY)
                if held:
                    return held[0], jsonable(dict(held[1], path=path, value=previous))
            running = self._router_file_running() if path == ROUTER_CONF_KEY else None
            refusal = _node_key_refusal(path, value, running) or node_value_refusal(spec, value)
            if refusal is None and value is not None:
                after = copy.deepcopy(node)
                put_parts(after, tuple(path.split('.')), copy.deepcopy(value))
                refusal = _fresh_refusal(node_errors(node), node_errors(after))
            # No subject: the page shows the reply beside its field.
            if refusal is not None:
                return 422, jsonable({'ok': False, 'path': path, 'value': previous, 'message': refusal_text(refusal)})
            unit = node_unit(path)
            media = getattr(self.context, 'set_media_folder', None)
            if path == 'recording.folder' and callable(media) and value is not None:
                # The core checks, creates and selects the folder for the next capture, then writes the key itself.
                try:
                    text = media(value)
                except Exception as e:
                    return (_kind_status(_error_kind(e)),
                            jsonable({'ok': False, 'path': path, 'value': previous, 'message': str(e)}))
                self._written()
                return 200, jsonable({'ok': True, 'path': path, 'value': value, 'restart': unit,
                                      'message': str(text or '')})
            # An unchanged value is not written; the file and its comments are kept.
            if value is None or not _same_tree(value, previous):
                try:
                    self.context.node_write({path: value})
                except Exception as e:
                    return self._write_failed(e, path=path, value=previous)
            try:
                saved = get_path(self._node_view(), path, None)
            except Exception:
                saved = value
        if path == ROUTER_CONF_KEY:
            self._router_follow(saved)
        elif path == ROUTER_MANAGE_KEY:
            self._router_switch(saved)
        self._written()
        return 200, jsonable({'ok': True, 'path': path, 'value': saved, 'restart': unit})

    def _write_failed(self, e: Exception, **extra) -> tuple:
        """(status, reply) of a refused or failed file write; a refusal keeps the core's text."""
        text = getattr(e, 'text', '') or str(e)
        if _not_found(e):
            return 404, jsonable(dict(extra, ok=False, message=text))
        kind = _error_kind(e)
        if kind == 'error':
            log.error(f'config  {type(e).__name__}: {e}')
            return 500, jsonable(dict(extra, ok=False, message=self._save_failed(e)))
        return _kind_status(kind), jsonable(dict(extra, ok=False, message=text))

    def _camera_specs(self) -> dict:
        """Schema key of each camera block path, with <stream> for a stream name."""
        facts = dict(_key_facts(), profile={'type': 'enum', 'allowed': sorted(self._profiles())})
        return _camera_and_node_keys(facts)[1]

    def _fleet_cameras(self) -> dict:
        """{name: camera block} of the fleet view, in its order."""
        params = params_block(self.context.load_config()) or {}
        return {n: params[n] for n in _listed(params) if isinstance(params.get(n), dict)}

    def _cameras_or_none(self) -> dict:
        """The fleet view's camera blocks, empty when the fleet cannot be read; the write that follows reports that."""
        try:
            return self._fleet_cameras()
        except Exception as e:
            log.debug(f'cameras  {type(e).__name__}: {e}')
            return {}

    def _ros_name_clash(self, cameras: Mapping, name: str, block, old: Optional[str] = None) -> str:
        """The condition of the first namespace, ROS name or published frame camera name with block shares with
        another camera and did not share under the name old; '' when it shares none."""
        profiles = self._profiles()

        def shared(as_name: str) -> list:
            # Placed last, the camera takes every clash it has with the others.
            fleet = {n: b for n, b in cameras.items() if n not in (name, old)}
            fleet[as_name] = block
            errs = _Errors()
            _validate_ros_fleet(fleet, profiles, errs)
            return [e['message'] for e in errs.items if e['path'].startswith(as_name + '.')]
        before = set(shared(old)) if old is not None else set()
        return next((m for m in shared(name) if m not in before), '')

    def _camera_refusal(self, cameras: dict, name: str, path: str, value) -> Optional[tuple]:
        """(condition, way out) of the first error the write adds to the camera or to what the cameras share."""
        profiles = self._profiles()
        block = cameras[name]
        after = copy.deepcopy(block)
        put_parts(after, camera_parts(after, path), copy.deepcopy(value))
        moved = dict(cameras, **{name: after})
        refusal = _fresh_refusal(camera_errors(name, block, profiles) + fleet_errors(cameras, profiles),
                                 camera_errors(name, after, profiles) + fleet_errors(moved, profiles))
        if refusal is not None and HOLD_SWITCH_RE.match(path):
            # A switch turned on makes the camera hold its names: the clash is worded from this camera.
            was = set(_ros_clashes_last(cameras, name, block, profiles))
            mine = next((m for m in _ros_clashes_last(moved, name, after, profiles) if m not in was), None)
            if mine is not None:
                return _condition_of(mine)
        return refusal

    def put_camera_key(self, body) -> tuple:
        """Writes one key {camera, path, value} into the camera's file; null writes the model default."""
        name = body.get('camera') if isinstance(body, dict) else None
        path = body.get('path') if isinstance(body, dict) else None
        if not isinstance(name, str) or not isinstance(path, str) or 'value' not in body \
                or not CAMERA_KEY_RE.match(path):
            return 400, {'ok': False, 'message': 'camera key  body is not {camera, path, value}. '
                                                 'Send the camera, the key path and its value.'}
        value = body['value']
        if not callable(getattr(self.context, 'camera_write', None)):
            return self._not_served(f'{name}.{path}', camera=name, path=path)
        if path == 'name':
            return self._rename_camera(name, value)
        try:
            specs = self._camera_specs()
        except Exception as e:
            return self._schema_error(e)
        parts = path.split('.')
        if parts[:2] == ['video', 'streams'] and len(parts) > 2:
            parts[2] = STREAM_PLACEHOLDER
        spec = specs.get('.'.join(parts))
        if path == 'ai.install_angle_deg' and value is not None:
            sent = self._put_install_angle(name, value, spec)
            if sent is not None:
                return sent
        with self._save_lock:
            try:
                cameras = self._fleet_cameras()
            except Exception as e:
                return self._config_error(e)
            if name not in cameras:
                return 404, {'ok': False, 'camera': name, 'path': path,
                             'message': f'{name}  not configured. Add the camera first.'}
            block = cameras[name]
            previous = get_parts(block, camera_parts(block, path), None)
            # The page pins or clears the unit record; any other key the page shows has a schema key.
            known = spec is not None or parts[0] == 'identity'
            if not known and not (value is None and previous is not None):
                return 404, {'ok': False, 'camera': name, 'path': path, 'value': previous,
                             'message': f'{name}  refused - no such camera field'}
            # JSON.parse in the browser turns 5.0 into 5; saved as an int it declares an INTEGER ROS parameter.
            if _is_int(value) and ((spec or {}).get('type') == 'float' or isinstance(previous, float)):
                value = float(value)
            value = normal_value(path, value)
            if path == 'profile' and value != previous:
                return 409, jsonable({'ok': False, 'camera': name, 'path': path, 'value': previous,
                                      'message': 'refused - the model changes as a whole. Use Change model.'})
            if path in _MAVLINK_LINK_KEYS:
                return 409, jsonable({'ok': False, 'camera': name, 'path': path, 'value': previous,
                                      'message': 'refused - a MAVLink link key. Select the camera in the MAVLink '
                                                 'section of the Node tab.'})
            refusal = node_value_refusal(spec, value) if spec is not None else None
            if refusal is None and value is not None:
                refusal = self._camera_refusal(cameras, name, path, value)
            # No subject: the page shows the reply beside its field.
            if refusal is not None:
                return 422, jsonable({'ok': False, 'camera': name, 'path': path, 'value': previous,
                                      'message': refusal_text(refusal)})
            # An unchanged value is not written; the file and its comments are kept.
            if value is None or not _same_tree(value, previous):
                try:
                    self.context.camera_write(name, {path: value})
                except Exception as e:
                    return self._write_failed(e, camera=name, path=path, value=previous)
            try:
                saved_doc = self.context.load_config()
                block = (params_block(saved_doc) or {}).get(name) or {}
                saved = get_parts(block, camera_parts(block, path), None)
            except Exception:
                saved_doc, saved = None, value
        pending = self._restart_pending(saved_doc)
        self._written()
        return 200, jsonable({'ok': True, 'camera': name, 'path': path, 'value': saved, 'restart_pending': pending})

    def _put_install_angle(self, name: str, value, spec) -> Optional[tuple]:
        """The reply of an install angle written through a camera without a Nose mount; None on any other model."""
        h = self._handle(name)
        block = self._cameras_or_none().get(name) or {}
        profile = effective_profile(h) if h is not None else _lookup_profile(block.get('profile'), self._profiles())
        if profile is None or not angle_alone(profile):
            return None
        previous = get_path(block, 'ai.install_angle_deg', None)
        refusal = node_value_refusal(spec or {}, value)
        refusal = refusal or angle_fraction_refusal(value)
        why = refusal_text(refusal) if refusal is not None else self._camera_link_refusal(name, h)
        if why:
            return 422 if refusal is not None else 409, jsonable(
                {'ok': False, 'camera': name, 'path': 'ai.install_angle_deg', 'value': previous, 'message': why})
        code, reply = self.action(name, 'install_angle', {'install_angle_deg': value})
        if code != 200:
            return code, jsonable({'ok': False, 'camera': name, 'path': 'ai.install_angle_deg', 'value': previous,
                                   'message': reply.get('message')})
        self._written()
        return 200, jsonable({'ok': True, 'camera': name, 'path': 'ai.install_angle_deg', 'value': reply.get('result'),
                              'restart_pending': self._restart_pending()})

    def _rename_camera(self, name: str, value) -> tuple:
        """Renames camera name in its camera file; the file keeps its address and port."""
        if not isinstance(value, str) or not CAMERA_NAME_RE.match(value):
            return 422, jsonable({'ok': False, 'camera': name, 'path': 'name', 'value': name,
                                  'message': f'refused - name {value!r} invalid. Start with a letter; use letters, '
                                             'digits and _.'})
        if value in RESERVED_NAMES:
            return 422, jsonable({'ok': False, 'camera': name, 'path': 'name', 'value': name,
                                  'message': f'refused - {value!r} is a reserved name'})
        if value == name:
            return 200, jsonable({'ok': True, 'camera': name, 'path': 'name', 'value': name,
                                  'restart_pending': self._restart_pending(), 'message': ''})
        cameras = self._cameras_or_none()
        clash = self._ros_name_clash(cameras, value, cameras[name], name) if name in cameras else ''
        if clash:
            return 422, jsonable({'ok': False, 'camera': name, 'path': 'name', 'value': name,
                                  'message': f'refused - {clash}'})
        status, reply = self._file_call(f'{name}.name', 'camera_write', name, {'name': value})
        if status != 200:
            return status, dict(reply, camera=name, path='name', value=name)
        self._written()
        return 200, jsonable(dict(reply, camera=name, path='name', value=value, message=''))

    def _restart_pending(self, doc=None) -> list:
        """Cameras with a file that run with another start-only key than the file contains, or do not run."""
        try:
            doc = self.context.load_config() if doc is None else doc
            cams = self.context.cameras
        except Exception:
            return []
        params = params_block(doc)
        if params is None or not isinstance(cams, Mapping):
            return []
        return [n for n in _listed(params)
                if cams.get(n) is None or restart_waits(getattr(cams[n], 'cfg', None), fleet_camera_config(doc, n))]

    def restart_camera(self, name: str, body) -> tuple:
        """Stops camera name and starts it from its file; refused while it records, allowed while armed."""
        what = f'{name}.{RESTART_ACTION}'
        if not isinstance(body, dict):
            return 400, {'ok': False, 'message': f'{what}  body is not a JSON object. Send a JSON object.'}
        try:
            doc = self.context.load_config()
        except Exception as e:
            return self._config_error(e)
        h = self._handle(name)
        if h is None and name not in _listed(params_block(doc) or {}):
            return self._unknown_camera(name)
        if h is not None and _recording_now(h):
            return 409, {'ok': False, 'restarted': [],
                         'message': f'{what}  refused - camera recording. Stop recording, then restart.'}
        errors = [e for e in self.validate(doc) if e['path'] == name or e['path'].startswith(name + '.')]
        if errors:
            return 422, {'ok': False, 'restarted': [], 'errors': errors,
                         'message': f'{what}  refused - {errors_text(len(errors))} in its file. '
                                    'Fix them, then restart.'}
        if not self._apply_lock.acquire(blocking=False):
            return 409, {'ok': False, 'restarted': [],
                         'message': f'{what}  refused - restart running. Wait, then restart.'}
        try:
            fn = getattr(self.context, 'restart_camera', None)
            restarted = list((fn(name) if callable(fn) else self.context.reload()) or [])
        except Exception as e:
            status, text = failure_reply(what, e)
            return status, {'ok': False, 'restarted': [], 'message': text}
        finally:
            self._apply_lock.release()
        pending = self._restart_pending()
        return 200, jsonable({'ok': True, 'restarted': restarted, 'restart_pending': pending})

    def _save_failed(self, e: Exception) -> str:
        return f'config  save failed: {str(e).rstrip(".")}. Check {getattr(self.context, "config_path", "")}.'

    def validate(self, doc) -> list:
        return validate_config(doc, self._profiles())

    def put_config(self, doc, validate_only: bool = False) -> tuple:
        """A whole-document save: refused, each value is written to its own file."""
        return 405, {'ok': False, 'errors': [], 'message': WHOLE_SAVE_REFUSAL}

    def discover(self, body: dict) -> tuple:
        """Find cameras: each camera found, marked on a factory or shared address; set_address gives one an address."""
        if isinstance(body.get('set_address'), dict):
            return self.set_found_address(body)
        params = params_block(self._saved_doc()) or {}
        subnets = body.get('subnets') or get_path(params, 'discovery.subnets', None) or list(DEFAULT_SUBNETS)
        subnets = [subnets] if isinstance(subnets, str) else subnets
        if not isinstance(subnets, list) or not all(isinstance(s, str) for s in subnets):
            return 400, {'ok': False, 'found': [],
                         'message': f'discover  subnets {subnets!r} is not a list. Correct Subnets searched.'}
        timeout = body.get('timeout_s', get_path(params, 'discovery.timeout_s', None))
        timeout = 0.3 if timeout in (None, '') else timeout
        if not (_is_number(timeout) and 0 < timeout <= DISCOVERY_TIMEOUT_MAX_S):
            return 400, {'ok': False, 'found': [],
                         'message': f'discover  search timeout {timeout!r}, expected above 0 and up to '
                                    f'{DISCOVERY_TIMEOUT_MAX_S:g} s. Correct Search timeout.'}
        hosts = 0
        for s in subnets:
            try:
                hosts += ipaddress.IPv4Network(s, strict=False).num_addresses
            except (ValueError, TypeError):
                return 400, {'ok': False, 'found': [],
                             'message': f'discover  subnet {s!r} invalid. Correct Subnets searched.'}
        if hosts > DISCOVERY_MAX_HOSTS:
            return 400, {'ok': False, 'found': [],
                         'message': f'discover  {hosts} hosts, limit {DISCOVERY_MAX_HOSTS}. Use a /20 or smaller.'}
        try:
            hits = self.context.discover(subnets, float(timeout))
        except Exception as e:
            status, text = failure_reply('discover', e)
            return status, {'ok': False, 'found': [], 'message': text}
        prefix = get_path(params, 'discovery.name_prefix', None)
        found = found_rows(hits, self._listed_cameras(params), self._profiles(), self._factory_addresses(),
                           prefix if isinstance(prefix, str) and prefix else 'cam')
        return 200, {'ok': True, 'found': found}

    def _listed_cameras(self, params: dict) -> dict:
        """{name: (address, model)} of the running cameras and of every configured camera."""
        profiles = self._profiles()
        out: dict = {}
        for name, h in self.context.cameras.items():
            ip = str(getattr(h.camera, 'ip', '') or (h.cfg or {}).get('ip', ''))
            out[name] = (ip, getattr(getattr(h, 'profile', None), 'model', ''))
        listing = self._camera_files()
        for e in (listing or {}).get('cameras', []):
            if e['name'] not in out:
                out[e['name']] = (str(e.get('ip') or ''), str(e.get('model') or ''))
        for name in _listed(params):
            block = params.get(name)
            if name in out or not isinstance(block, dict):
                continue
            profile = _lookup_profile(block.get('profile'), profiles) if block.get('profile') else None
            ip = block.get('ip') or getattr(profile, 'default_ip', '')
            out[name] = (str(ip or ''), getattr(profile, 'model', ''))
        return out

    def set_found_address(self, body: dict) -> tuple:
        """Gives a camera found on a factory or shared address the address the search proposed."""
        req = body['set_address']
        ip, new = req.get('ip'), req.get('new_ip')
        if not (_ipv4(ip) and _ipv4(new)):
            return 400, {'ok': False, 'message': f'set address  {ip!r} or {new!r} is not an IPv4 address. '
                                                 'Send the found address and the new one.'}
        if body.get('confirm') is not True:
            return 409, {'ok': False, 'message': 'set address  refused - confirm is false. Send confirm: true.'}
        params = params_block(self._saved_doc()) or {}
        holder = next((n for n, (a, _) in self._listed_cameras(params).items() if a == new), None)
        if holder is not None or new in self._factory_addresses():
            held = f'held by {holder}' if holder else 'a factory address'
            return 409, {'ok': False, 'message': f'set address  refused - {new} is {held}.'}
        model = req.get('model')
        profile = req.get('profile') or (profiles_mod.profile_for_model(model) if isinstance(model, str) else None)
        fn = getattr(self.context, 'set_found_address', None)
        if not callable(fn):
            return 409, {'ok': False, 'message': 'set address  not served. Update and restart skydroid_bridge.service.'}
        try:
            fn(ip, new, profile)
        except Exception as e:
            kind = _error_kind(e)
            if kind == 'error':
                log.error(f'set address  {ip}: {type(e).__name__}: {e}')
            text = str(e)
            text = text if text.startswith('set address  ') else f'set address  {text}'
            return _kind_status(kind), {'ok': False, 'message': text}
        return 200, {'ok': True, 'ip': new}

    def settings(self, name: str) -> tuple:
        h = self._handle(name)
        if h is None:
            return self._unknown_camera(name)
        try:
            rows = h.camera.list_settings()
        except Exception as e:
            return 502, {'ok': False, 'message': f'{name}.settings  {e}', 'settings': []}
        profile = effective_profile(h)
        table = getattr(profile, 'settings', {}) or {}
        # A setting the camera has not read back shows the camera file value, else the model default.
        saved = {key: v for _, key, v in settings_items((self._saved_block(name) or {}).get('settings'))}
        out = []
        for row in rows:
            if not offered_setting(row.get('key'), profile):
                continue
            s = table.get(row.get('key'))
            if row.get('value') is None:
                value = saved.get(row.get('key'))
                row = dict(row, value=value if value is not None else getattr(s, 'default', None))
            if s is not None:
                labels = setting_value_labels(s.name, s)
                # Every code the camera can read back keeps its name on the page.
                names = INT_CHOICES.get(s.name)
                if names and s.type == 'int':
                    labels = dict({str(i): n for i, n in enumerate(names)}, **(labels or {}))
                row = dict(row, type=s.type, values=s.values, range=s.range, tag=s.tag, default=s.default,
                           group=_frame_group(s), labels=labels,
                           section=setting_section(s.name), choices=setting_choices(s))
            out.append(row)
        return 200, jsonable({'ok': True, 'settings': out})

    def _unknown_camera(self, name: str) -> tuple:
        return 404, {'ok': False, 'message': f'camera {name} not running'}

    def action(self, name: str, action: str, body: dict) -> tuple:
        # A camera with a file that the bridge does not run yet takes a restart too.
        if action == RESTART_ACTION:
            return self.restart_camera(name, body)
        h = self._handle(name)
        if h is None:
            return self._unknown_camera(name)
        fn = ACTIONS.get(action)
        what = f'{name}.{action}'
        if action not in ACTIONS:
            return 404, {'ok': False, 'message': f'{what}  unknown action. Use one of {", ".join(ACTIONS)}'}
        if not isinstance(body, dict):
            return 400, {'ok': False, 'message': f'{what}  body is not a JSON object. Send a JSON object.'}
        if action in CONFIRM_ACTIONS and body.get('confirm') is not True:
            return 409, {'ok': False, 'message': f'{what}  refused - confirm is false. Send confirm: true.'}
        absent = self._feature_refusal(h, what, action)
        if absent is not None:
            return absent
        if action == 'zoom' and body.get('seq') is not None:
            stale = self._zoom_stale(name, body.get('seq'))
            if stale is not None:
                return stale
        if action == 'rate':
            try:
                lease = _rate_lease(body)
            except BadRequest as e:
                return 400, {'ok': False, 'message': f'{what}  {e}'}
        if action in ('rate', 'stop') and body.get('seq') is not None:
            stale = self._rate_stale(name, action, body)
            if stale is not None:
                return stale
            if action == 'rate':
                fn = functools.partial(self._rate_then_stop, fn, (name, body.get('client')), body['seq'])
        # No queue: an action that waits behind hung calls would reach the camera after the page showed a 504.
        if not self._free_workers.acquire(blocking=False):
            return 503, {'ok': False, 'message': f'{what}  refused - {ACTION_WORKERS} camera calls pending. '
                                                 'Check the camera link.'}
        if action == 'rate':
            # Armed before the call: a rate that times out or raises may still reach the camera.
            self._rate.note(name, True, lease)
        submitted = time.monotonic()

        def call():
            try:
                if time.monotonic() - submitted > ACTION_TIMEOUT_S:
                    raise _Refused(f'{what}  refused - waited over {ACTION_TIMEOUT_S} s to run.')
                note = ''
                if action in ARMED_ACTIONS:
                    refusal, note = disarmed_gate(h, what)
                    if refusal:
                        raise _Refused(refusal)
                if action == 'targets':
                    return self._select_targets(h, name, body), note
                if action == 'settings':
                    result = fn(h.camera, body, effective_profile(h))
                    taken = {k: body['values'][k] for k, (ok, _) in result.items() if ok}
                    return result, self._stored_note(name, h, taken, note)
                if action in PROFILE_ACTIONS:
                    result = fn(h.camera, body, effective_profile(h))
                else:
                    result = fn(h.camera, body)
                if isinstance(result, SettingReply) and result['applied']:
                    requested = body['value'] if action == 'setting' else body['name']
                    note = self._stored_note(name, h, {result['key']: requested}, note)
                return result, note
            finally:
                self._free_workers.release()

        try:
            future = self._pool.submit(call)
        except RuntimeError:
            self._free_workers.release()
            return 503, {'ok': False,
                         'message': f'{what}  refused - web UI stopping. Reload the page.'}
        wait_s = action_timeout_s(action)
        try:
            result, note = future.result(timeout=wait_s)
        except concurrent.futures.TimeoutError:
            if future.cancel():
                self._free_workers.release()
            return 504, {'ok': False,
                         'message': f'{what}  no reply within {wait_s} s. Check the camera link.'}
        except BadRequest as e:
            return 400, {'ok': False, 'message': f'{what}  {e}'}
        except _Refused as e:
            # A refusal without its subject takes the action's.
            text = str(e)
            return 409, {'ok': False, 'message': text if '  ' in text else f'{what}  {text}'}
        except Exception as e:
            status, text = failure_reply(what, e)
            return status, {'ok': False, 'message': text}
        if action == 'rate' and not (body.get('yaw_dps') or body.get('pitch_dps')):
            self._rate.note(name, False)
        elif action in ('stop', 'angle', 'center', 'point_down') or (
                action == 'ptz' and body.get('name') in PTZ_MOTION):
            self._rate.note(name, False)
        return 200, self._success(what, action, result, note)

    @staticmethod
    def _feature_refusal(h, what: str, action: str) -> Optional[tuple]:
        """409 of an action whose feature the profile in force lacks; None where it has it or needs none."""
        gate = FEATURE_ACTIONS.get(action)
        if gate is None:
            return None
        profile = effective_profile(h)
        if vendor_features(profile)[gate[0]]:
            return None
        return 409, {'ok': False, 'message': f'{what}  refused - {gate[1]} absent on {model_label(profile)}.'}

    def _stored_note(self, name: str, h, requested: dict, note: str) -> str:
        """note, with the reason when the settings the camera accepted are not stored in its camera file."""
        table = getattr(effective_profile(h), 'settings', None) or {}
        values = {}
        for key, value in requested.items():
            setting = table.get(key)
            if setting is None or key in DROPPED_SETTINGS:
                continue
            try:
                values[key] = profiles_mod.validate(setting, value)
            except ValueError:
                continue
        if not values:
            return note
        try:
            store = getattr(self.context, 'store_settings', None)
            if callable(store):
                why = store(name, values)
                if isinstance(why, str) and why:
                    raise OSError(why)
            elif callable(getattr(self.context, 'record_select', None)):
                # A bridge over the control socket: its camera stores what it accepted; a second writer here races it.
                return note
            else:
                with self._save_lock:
                    _write_camera_keys(self.context, name, {f'settings.{k}': v for k, v in values.items()})
        except Exception as e:
            log.warning(f'{name}.settings  not stored in {getattr(self.context, "config_path", "")}: {e}')
            why = f'camera file not written: {str(e).rstrip(".")}'
            return ', '.join(n for n in (note, why) if n)
        return note

    def _select_targets(self, h, name: str, body: dict) -> dict:
        """{card, host} the camera's bare capture and record take after the post."""
        profile = effective_profile(h)
        values = record_select_values(body, profile)
        remote = getattr(self.context, 'record_select', None)
        if callable(remote):
            why = record_select_refusal(name, profile, values)
            if why:
                raise _Refused(why)
            result = remote(name, values)
            offered = record_select_of(profile) + ['streams']
            return {t: v for t, v in result.items() if t in offered} if isinstance(result, dict) else result
        with self._save_lock:
            return select_record_targets(self.context, name, h, values)

    def _zoom_stale(self, name: str, seq) -> Optional[tuple]:
        """The reply to a zoom post older than the newest one seen for the camera; None lets it run."""
        if not _is_number(seq):
            return 400, {'ok': False, 'message': f'{name}.zoom  seq {seq!r} is not a number'}
        with self._zoom_lock:
            last = self._zoom_seq.get(name)
            if last is not None and seq <= last:
                return 200, {'ok': True, 'superseded': True, 'result': None,
                             'message': f'{name}.zoom  superseded by seq {last:g}'}
            self._zoom_seq[name] = seq
        return None

    def _rate_stale(self, name: str, action: str, body: dict) -> Optional[tuple]:
        """The reply to a rate post not above the newest rate or stop seq of its client; None lets the post run."""
        seq, client = body.get('seq'), body.get('client')
        if action == 'stop' and not (_is_number(seq) and (client is None or isinstance(client, str))):
            # A refused stop leaves the gimbal turning until its lease ends: a stop that cannot be ordered still runs.
            return None
        if not _is_number(seq):
            return 400, {'ok': False, 'message': f'{name}.{action}  seq {seq!r} is not a number'}
        if client is not None and not isinstance(client, str):
            return 400, {'ok': False, 'message': f'{name}.{action}  client {client!r} is not text'}
        key = (name, client)
        with self._rate_seq_lock:
            last, stopped = self._rate_seq.get(key, (None, None))
            if action == 'rate' and last is not None and seq <= last:
                return 200, {'ok': True, 'superseded': True, 'result': None,
                             'message': f'{name}.rate  superseded by seq {last:g}'}
            if action == 'stop':
                stopped = seq if stopped is None else max(seq, stopped)
            self._rate_seq[key] = (seq if last is None else max(seq, last), stopped)
            self._rate_seq.move_to_end(key)
            if len(self._rate_seq) > RATE_CLIENTS_KEPT:
                self._rate_seq.popitem(last=False)
        return None

    def _rate_released(self, key: tuple, seq) -> bool:
        """True where a stop of the client came after rate seq and no rate came after that stop."""
        with self._rate_seq_lock:
            last, stopped = self._rate_seq.get(key, (None, None))
        return stopped is not None and stopped > seq and stopped == last

    def _rate_then_stop(self, fn, key: tuple, seq, cam, body):
        """fn's rate unless its client released first, then the stop again where the release came during the call."""
        if self._rate_released(key, seq):
            return None
        try:
            return fn(cam, body)
        finally:
            # The rate may reach the camera after that stop and restart the motion.
            if self._rate_released(key, seq):
                cam.stop_motion()

    @staticmethod
    def _success(what: str, action: str, result, note: str) -> dict:
        if action == 'range':
            metres = result if _is_number(result) else None
            msg = f'{what}  {metres:g} m' if metres is not None else f'{what}  no reading'
            return jsonable({'ok': True, 'message': msg, 'result': metres})
        if action == 'mount' and isinstance(result, dict):
            angle = result.get('install_angle_deg')
            msg = f'{what}  {note}' if note else ''
            return jsonable({'ok': True, 'message': msg, 'result': result, 'applied': result.get('mount'),
                             'install_angle_deg': angle, 'gimbal_state': result.get('gimbal_state', '')})
        if action in SENT_ACTIONS and result in ('', None):
            # The camera answers none of these on most models: the frame went out once and no reply is awaited.
            msg = f'{what}  {note}' if note else ''
            return jsonable({'ok': True, 'message': msg, 'result': '', 'answer': ''})
        if action == 'targets' and isinstance(result, dict):
            return jsonable({'ok': True, 'result': result, 'recording_select': result})
        if action in ANSWER_ACTIONS and isinstance(result, str):
            msg = f'{what}  {note}' if note else ''
            return jsonable({'ok': True, 'message': msg, 'result': result, 'answer': result})
        if isinstance(result, SettingReply):
            value = result['value']
            msg = f'{what}  {note}' if note else ''
            return jsonable({'ok': True, 'message': msg, 'result': value})
        if action == 'settings' and isinstance(result, dict):
            # The page shows each refusal beside its field, so each leads with the setting label.
            failed = {k: _failed_text(k, v[1]) for k, v in result.items() if not v[0]}
            applied = {k: v[1] for k, v in result.items() if v[0]}
            parts = [p for p in (f'{len(failed)} refused' if failed else '', note) if p]
            msg = f'{what}  {", ".join(parts)}' if parts else ''
            return jsonable({'ok': not failed, 'message': msg, 'applied': applied, 'failed': failed})
        if result is None or isinstance(result, bool) or (action == 'angle' and isinstance(result, (list, tuple))):
            detail = ''
        elif isinstance(result, (list, tuple)):
            detail = ' '.join(f'{v}' for v in result)
        else:
            detail = f'{result}'
        if action in ('ranging', 'zoom', 'lens', 'install_angle'):
            detail = ''
        elif action in ('record', 'capture'):
            # Only a target refusal is logged; the buttons and the Capture readouts show the rest.
            detail = detail if ' refused' in detail else ''
            if action == 'record':
                # targets_text puts a target refusal after '. '; the rest is the state the Record button shows.
                detail = detail.partition('. ')[2] or detail
        parts = [p for p in (detail, note) if p]
        msg = f'{what}  {", ".join(parts)}' if parts else ''
        return jsonable({'ok': result is not False, 'message': msg if result is not False else f'{what}  not sent',
                         'result': result})

    def preview_rungs(self) -> tuple:
        """The preview rungs of the context's frames, highest first; full alone when its frames() takes no rung."""
        try:
            takes = 'rung' in inspect.signature(self.context.frames).parameters
        except (AttributeError, TypeError, ValueError):
            takes = False
        return tuple(PREVIEW_RUNGS) if takes else ('full',)

    def frames(self, name: str, stream: str, rung: str = 'full') -> tuple:
        """(None, iterator) when video is available, else (404 body, None)."""
        h = self._handle(name)
        if h is None:
            return self._unknown_camera(name)[1], None
        profile = effective_profile(h)
        if stream not in (getattr(profile, 'streams', {}) or {}):
            return {'ok': False, 'message': f'stream {name}/{stream} absent on {model_label(profile)}'}, None
        try:
            it = self.context.frames(name, stream) if rung == 'full' else self.context.frames(name, stream, rung)
        except Exception as e:
            return {'ok': False, 'message': f'stream {name}/{stream}  {e}'}, None
        if it is None:
            return {'ok': False}, None
        return None, it

    def definition(self, profile_name: str) -> Optional[bytes]:
        profile = self._profiles().get(profile_name)
        if profile is None:
            return None
        from .tools import camera_definition
        xml, _ = camera_definition.definition(profile)
        return xml.encode('utf-8')

    def _calibration_target(self, camera: str, stream: str) -> tuple:
        """(profile, error reply) of a camera stream named in a calibration route."""
        what = _calibration_key(camera, stream)
        subject = calibration_subject(camera, stream)
        if not isinstance(camera, str) or not CAMERA_NAME_RE.match(camera):
            return None, (400, {'ok': False, 'message': f'{subject}  camera name {camera!r} invalid'})
        if not isinstance(stream, str) or not STREAM_NAME_RE.match(stream):
            return None, (400, {'ok': False, 'message': f'{subject}  stream name {stream!r} invalid'})
        h = self._handle(camera)
        profile = effective_profile(h) if h is not None else None
        if profile is None:
            block = self._saved_block(camera)
            name = block.get('profile') if isinstance(block, dict) else None
            profile = _lookup_profile(name, self._profiles()) if name is not None else None
        if profile is None:
            return None, (404, {'ok': False, 'message': f'{subject}  camera {camera} not configured. '
                                                        'Save the camera first.'})
        if stream not in (getattr(profile, 'streams', {}) or {}):
            listed = ', '.join(getattr(profile, 'streams', {}) or {})
            return None, (404, {'ok': False, 'message': f'{subject}  stream {stream} absent on {model_label(profile)}. '
                                                        f'Choose one of {listed}.'})
        absent = calibration_absent(profile, stream)
        if absent:
            return None, (404, {'ok': False, 'path': what, 'message': f'{subject}  {absent}.'})
        return profile, None

    @staticmethod
    def _stream_size(profile, stream: str) -> Optional[tuple]:
        entry = (getattr(profile, 'streams', {}) or {}).get(stream) or {}
        w, h = entry.get('width'), entry.get('height')
        return (w, h) if _is_int(w) and _is_int(h) and w > 0 and h > 0 else None

    def _calibration_path(self, camera: str, stream: str) -> Path:
        return calibrations_folder(getattr(self.context, 'config_path', '')) / calibration_file_name(camera, stream)

    def calibration_info(self, camera: str, stream: str) -> tuple:
        """The stored calibration of a camera stream: file name, image size and distortion model."""
        profile, error = self._calibration_target(camera, stream)
        if error:
            return error
        key = _calibration_key(camera, stream)
        subject = calibration_subject(camera, stream)
        try:
            path = self._calibration_path(camera, stream)
            text = path.read_text(encoding='utf-8')
        except FileNotFoundError:
            return 200, {'ok': True, 'path': key, 'file': None}
        except OSError as e:
            return 500, {'ok': False, 'path': key, 'message': f'{subject}  {e}'}
        try:
            facts = parse_calibration(text)
        except ValueError as e:
            return 200, {'ok': True, 'path': key, 'file': path.name, 'valid': False,
                         'message': f'{subject}  {path.name} invalid: {e}. Upload the file again.'}
        board, rms = self._file_board(text)
        return 200, jsonable(dict(facts, ok=True, path=key, file=path.name, valid=True, board=board, rms_px=rms,
                                  image_size=[facts['width'], facts['height']]))

    def calibration_upload(self, camera: str, stream: str, data: bytes, filename: str = '') -> tuple:
        """Validates a ROS camera_info YAML and stores it as config/calibrations/<camera>_<stream>.yaml."""
        profile, error = self._calibration_target(camera, stream)
        if error:
            return error
        key = _calibration_key(camera, stream)
        subject = calibration_subject(camera, stream)
        shown = Path(filename).name or 'file'
        try:
            text = data.decode('utf-8')
        except UnicodeDecodeError:
            return 400, {'ok': False, 'path': key, 'message': f'{subject}  {shown} is not UTF-8 text. '
                                                              'Use the camera_calibration YAML file.'}
        try:
            facts = parse_calibration(text, self._stream_size(profile, stream))
        except ValueError as e:
            return 422, {'ok': False, 'path': key, 'message': f'{subject}  {shown} refused - {e}.'}
        try:
            path = self._calibration_path(camera, stream)
            path.parent.mkdir(parents=True, exist_ok=True)
            write_atomic(str(path), text)
        except OSError as e:
            return 500, {'ok': False, 'path': key, 'message': f'{subject}  not stored: {e}'}
        return 200, jsonable(dict(facts, ok=True, path=key, file=path.name, value=path.name, valid=True,
                                  image_size=[facts['width'], facts['height']]))

    def _calibration_frame(self, camera: str, stream: str) -> tuple:
        """(grey image, None) of the next decoded frame of the stream, or (None, error reply)."""
        import cv2
        import numpy as np
        subject = calibration_subject(camera, stream)
        try:
            frames = self.context.frames(camera, stream)
        except Exception as e:
            return None, (503, {'ok': False, 'message': f'{subject}  no frame: {e}'})
        if frames is None:
            return None, (503, {'ok': False, 'message': f'{subject}  no decoded video of stream {stream}. '
                                                        'Open the stream preview, then capture again.'})
        frame, end = None, object()
        deadline = time.monotonic() + CALIBRATION_GRAB_S
        try:
            it = iter(frames)
            while frame is None and time.monotonic() < deadline:
                frame = next(it, end)
                if frame is end:
                    frame = None
                    break
        finally:
            _close(frames)
        if isinstance(frame, (bytes, bytearray)):
            frame = cv2.imdecode(np.frombuffer(bytes(frame), np.uint8), cv2.IMREAD_GRAYSCALE)
        if not isinstance(frame, np.ndarray) or frame.ndim not in (2, 3):
            return None, (504, {'ok': False, 'message': f'{subject}  no frame within {CALIBRATION_GRAB_S:g} s. '
                                                        'Check the stream preview, then capture again.'})
        return frame, None

    def _calibration_live(self, camera: str, stream: str) -> tuple:
        """(camera handle, None) of a running camera with a calibratable stream, or (None, error reply)."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return None, error
        h = self._handle(camera)
        if h is None:
            return None, (409, {'ok': False, 'message': f'{calibration_subject(camera, stream)}  camera {camera} '
                                                        'not running. Start the camera.'})
        return h, None

    @staticmethod
    def _orientation_now(h) -> cal.Orientation:
        try:
            return cal.current_orientation(dict(h.camera.state))
        except Exception:
            return cal.NATIVE

    @staticmethod
    def _zoom_refusal(h, profile, subject: str, way: str, step=None) -> Optional[tuple]:
        """409 while a model with a zoom is away from step 0 or its step is unread; None at step 0 or without zoom."""
        if zoom_kind(profile) == 'none':
            return None
        if step is None:
            step = (_state_of(h.camera) or {}).get('zoom_step')
        if _is_int(step) and step == 0:
            return None
        shown = f'zoom step {step}' if _is_int(step) and step >= 0 else 'zoom step unknown'
        return 409, {'ok': False, 'message': f'{subject}  {shown}, expected 0. Zoom out fully, then {way}.'}

    def _zoom_lock_for(self, h, profile, subject: str) -> Optional[tuple]:
        """Zooms the camera out to step 0 and locks its zoom for the calibration; the refusal when it cannot."""
        if zoom_kind(profile) == 'none':
            return None
        from . import camera as camera_mod
        lock = getattr(h.camera, 'zoom_lock', None)
        if not callable(lock):
            return 409, {'ok': False, 'message': f'{subject}  zoom lock not served. Update and restart '
                                                 'skydroid_bridge.service.'}
        try:
            reached = lock(CAL_ZOOM_REASON, camera_mod.ZOOM_LOCK_TTL_S, step=0, timeout_s=camera_mod.ZOOM_TIMEOUT_S)
        except Exception as e:
            self._zoom_unlock(h)
            return 409, {'ok': False, 'message': f'{subject}  zoom out failed: {e}'}
        if reached is not None and reached != 0:
            self._zoom_unlock(h)
            return 409, {'ok': False, 'message': f'{subject}  zoom step {reached}, expected 0. Zoom out fully, '
                                                 'then start calibration.'}
        return None

    @staticmethod
    def _zoom_unlock(h) -> None:
        unlock = getattr(h.camera, 'zoom_unlock', None)
        if callable(unlock):
            try:
                unlock()
            except Exception as e:
                log.warning(f'zoom unlock  {e}')

    def _zoom_lock_renew(self, s: _CalSession) -> None:
        from . import camera as camera_mod
        lock = getattr(s.h.camera, 'zoom_lock', None)
        if not callable(lock):
            return
        try:
            lock(CAL_ZOOM_REASON, camera_mod.ZOOM_LOCK_TTL_S)
        except Exception as e:
            log.warning(f'{s.camera}/{s.stream}  zoom lock not renewed: {e}')

    def _session_ended(self, s: _CalSession) -> None:
        """Called by the session thread last: drops the session; a run that ended itself frees the zoom and drops
        its frames."""
        with self._cal_lock:
            mine = self._cal_sessions.get(s.key) is s
            if mine:
                del self._cal_sessions[s.key]
        if mine and s.preview:
            if s.ended in ('idle', 'error'):
                log.info(f'{s.camera}/{s.stream}  calibration preview ended, {s.ended}'
                         + (f': {s.message}' if s.message else ''))
        elif mine:
            self._zoom_unlock(s.h)
            if s.ended in ('idle', 'error'):
                with self._cal_lock:
                    self._cal_captures.pop(s.key, None)
                    self._cal_phase[s.key] = {'phase': 'off', 'result': None,
                                              'message': 'calibration ended, no page read the corners'
                                              if s.ended == 'idle' else s.message}
                log.info(f'{s.camera}/{s.stream}  calibration ended, {s.ended}'
                         + (f': {s.message}' if s.message else ''))

    def calibration_mode(self, camera: str, stream: str, body) -> tuple:
        """Starts or stops the camera calibration mode: board detection on the stream for the page overlay, with
        the zoom locked at step 0, from no frame; off ends it and drops its frames. With preview true, on starts the
        board detection alone or gives a running preview the board sent, and off ends a preview: the zoom stays free
        and no frame is kept. A start of the mode takes the place of a preview."""
        h, error = self._calibration_live(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        body = body if isinstance(body, dict) else {}
        on = body.get('on')
        preview = body.get('preview') is True
        if on is False:
            return self._calibration_mode_off(h, camera, stream, preview)
        if on is not True:
            return 400, {'ok': False, 'message': f'{subject}  on is not true or false. Send on: true to start.'}
        board, why = cal.board_from(body)
        if why:
            return 400, {'ok': False, 'message': f'{subject}  {why}.'}
        profile = effective_profile(h)
        key = (camera, stream)
        replaced = None
        with self._cal_lock:
            phase = self._cal_phase.get(key)
            if phase is not None and phase['phase'] == 'solving':
                return 409, {'ok': False, 'message': f'{subject}  refused - solving. Wait for the result.'}
            s = self._cal_sessions.get(key)
            if s is not None:
                if s.phase == 'starting':
                    return 409, {'ok': False, 'message': f'{subject}  refused - calibration starting. Wait.'}
                if s.preview and preview:
                    if s.board != board:
                        s.set_board(board)
                elif s.preview:
                    replaced, s = s, None
                    replaced.ended = 'replaced'
                    replaced.stop.set()
                    del self._cal_sessions[key]
                elif not preview and not cal.same_board(s.board, board):
                    return 409, {'ok': False, 'message': f'{subject}  refused - calibration running with another '
                                                         'board. Stop calibration first.'}
            running = s
            if running is None:
                if not preview:
                    self._cal_captures[key] = cal.Captures(*board)
                    self._cal_phase.pop(key, None)
                s = _CalSession(self, camera, stream, h, board, zoom_kind(profile) != 'none', preview)
                self._cal_sessions[key] = s
        if replaced is not None:
            replaced.close_frames()
        if running is not None:
            return 200, self._mode_reply(running)
        refusal = None if preview else self._zoom_lock_for(h, profile, subject)
        if refusal:
            self._drop_session(s)
            return refusal
        try:
            frames = self.context.frames(camera, stream)
        except Exception as e:
            self._drop_session(s)
            if not preview:
                self._zoom_unlock(h)
            return 503, {'ok': False, 'message': f'{subject}  no frame: {e}'}
        if frames is None:
            self._drop_session(s)
            if not preview:
                self._zoom_unlock(h)
            return 503, {'ok': False, 'message': f'{subject}  no decoded video of stream {stream}. '
                                                 'Open the stream preview' + ('.' if preview else
                                                                              ', then start calibration.')}
        with self._cal_lock:
            cancelled = self._cal_sessions.get(key) is not s or s.stop.is_set()
            if not cancelled:
                s.start(frames)
        if cancelled:
            _close(frames)
            self._drop_session(s)
            if not preview:
                self._zoom_unlock(h)
            return 200, {'ok': True, 'mode': False, 'preview': False, 'phase': 'off',
                         'frames': self._frame_count(key)}
        log.info(f'{camera}/{stream}  calibration {"preview " if preview else ""}on, {cal.board_text(board)}')
        return 200, self._mode_reply(s)

    def _drop_session(self, s: _CalSession) -> None:
        with self._cal_lock:
            if self._cal_sessions.get(s.key) is s:
                del self._cal_sessions[s.key]

    def _frame_count(self, key: tuple) -> int:
        with self._cal_lock:
            return self._frame_count_locked(key)

    def _mode_reply(self, s: _CalSession) -> dict:
        reply = {'ok': True, 'mode': not s.preview, 'preview': s.preview, 'board': cal.board_dict(s.board),
                 'frames': self._frame_count(s.key), 'frames_min': cal.FRAMES_MIN, 'frames_max': cal.FRAMES_MAX}
        if not s.preview:
            reply['phase'] = s.phase
        return jsonable(reply)

    def _calibration_mode_off(self, h, camera: str, stream: str, preview: bool = False) -> tuple:
        """Stops the mode of the stream and drops its frames. A preview ends with nothing else changed, and preview
        true leaves a running mode on."""
        key = (camera, stream)
        with self._cal_lock:
            s = self._cal_sessions.get(key)
            run = s is not None and not s.preview
            starting = s is not None and s.phase == 'starting'
            if s is not None and not (run and preview):
                s.ended = 'stopped'
                s.stop.set()
                if not starting:
                    del self._cal_sessions[key]
            if run and not preview:
                self._cal_captures.pop(key, None)
                self._cal_phase.pop(key, None)
            phase = self._cal_phase.get(key)
            n = self._frame_count_locked(key)
        if run and preview:
            return 200, self._mode_reply(s)
        # A starting session is dropped by the on path once frames() returns: it closes the iterator and frees the zoom.
        if s is not None and not starting:
            s.close_frames()
            if run:
                self._zoom_unlock(h)
        if s is not None:
            log.info(f'{camera}/{stream}  calibration {"off" if run else "preview off"}')
        return 200, {'ok': True, 'mode': False, 'preview': False, 'phase': phase['phase'] if phase else 'off',
                     'frames': n}

    def _frame_count_locked(self, key: tuple) -> int:
        caps = self._cal_captures.get(key)
        return len(caps.corners) if caps is not None else 0

    @staticmethod
    def _solve_result(info: dict, rms: float, n: int) -> dict:
        """The result entry of a solve: error, frame count, image size, focal lengths, centre and lens model."""
        k = info['K']
        return {'rms_px': rms, 'frames': n, 'image_size': [info['width'], info['height']],
                'fx': k[0], 'fy': k[4], 'cx': k[2], 'cy': k[5], 'distortion_model': info['distortion_model'],
                'lens_model': cal.lens_model_of(info['distortion_model'])}

    def calibration_calibrate(self, camera: str, stream: str, body=None) -> tuple:
        """Calibrate: solves the frames of the running mode and stores the solved lens, with its board and image
        orientation, as the active file in place of the one before; the mode ends and its frames go. A failed solve
        leaves the mode on with its frames."""
        h, error = self._calibration_live(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        key = (camera, stream)
        with self._cal_lock:
            phase = self._cal_phase.get(key)
            if phase is not None and phase['phase'] == 'solving':
                return 409, {'ok': False, 'message': f'{subject}  refused - solving. Wait for the result.'}
            s = self._running_session(key)
            caps = self._cal_captures.get(key)
            n = len(caps.corners) if caps is not None else 0
            if s is None or s.phase != 'capturing':
                return 409, {'ok': False, 'frames': n, 'message': f'{subject}  mode off. Start calibration.'}
            if n < cal.FRAMES_MIN:
                return 409, {'ok': False, 'frames': n, 'message': f'{subject}  {cal.frames_text(n)} with the board, '
                                                                  f'{cal.FRAMES_MIN} needed. Capture more frames.'}
            self._cal_phase[key] = {'phase': 'solving', 'result': None, 'message': f'solving {n} frames'}
            self._cal_threads.add(threading.current_thread())
        failed = None
        try:
            info, rms = caps.solve(f'{camera}_{stream}')
        except cal.SolveFailed as e:
            failed = f'{e}.'
        except Exception as e:
            failed = f'not solved: {first_line(subject, e)}. Capture more frames.'
        with self._cal_lock:
            self._cal_threads.discard(threading.current_thread())
            current = (self._cal_captures.get(key) is caps and self._cal_sessions.get(key) is s
                       and not s.stop.is_set())
            if current:
                self._cal_phase.pop(key, None)
        if not current:
            return 409, {'ok': False, 'message': f'{subject}  calibration stopped, nothing stored.'}
        if failed:
            log.info(f'{camera}/{stream}  calibration {failed}')
            return 422, {'ok': False, 'frames': n, 'message': f'{subject}  {failed}'}
        try:
            path = self._calibration_path(camera, stream)
        except OSError as e:
            return 500, {'ok': False, 'message': f'{subject}  not stored: {e}'}
        text = cal.info_text(info, caps.orientation, board=cal.board_dict(caps.board), rms=rms)
        status, reply = self._write_calibration(camera, stream, path, text)
        if status != 200:
            return status, reply
        result = dict(self._solve_result(info, rms, n), path=str(path))
        with self._cal_lock:
            if self._cal_sessions.get(key) is s:
                s.ended = 'stopped'
                s.stop.set()
                del self._cal_sessions[key]
            if self._cal_captures.get(key) is caps:
                del self._cal_captures[key]
            self._cal_phase[key] = {'phase': 'saved', 'result': result, 'message': f'saved {path}, error {rms:.2f} px'}
        s.close_frames()
        self._zoom_unlock(h)
        log.info(f'{camera}/{stream}  calibration saved {path}, {cal.frames_text(n)}, error {rms:.2f} px')
        return 200, jsonable(dict(reply, mode=False, preview=False, phase='saved', frames=0, result=result))

    def calibration_corners(self, camera: str, stream: str, after=None) -> tuple:
        """The last board detection of the running calibration mode or preview, its points normalised to the frame,
        with the frame it was found in as image unless after is its seq; a read naming the last detection waits up
        to CAL_WAIT_S for a newer one."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        try:
            seen = None if after is None or after == '' else int(after)
        except (TypeError, ValueError):
            return 400, {'ok': False, 'message': f'{subject}  after {after!r} is not a seq. Send the seq of the last '
                                                 'corners reply.'}
        key = (camera, stream)
        with self._cal_lock:
            s = self._cal_sessions.get(key)
        if s is None:
            return 409, {'ok': False, 'mode': False, 'message': f'{subject}  mode off. Start calibration.'}
        snap = s.poll(seen, CAL_WAIT_S)
        return 200, jsonable(dict(snap, ok=True, mode=not s.preview, preview=s.preview, pattern=s.detector.pattern,
                                  frames=self._frame_count(key),
                                  frame_size=list(snap['frame_size']) if snap['frame_size'] else None))

    def calibration_capture(self, camera: str, stream: str, body) -> tuple:
        """Keeps the board points of one frame for the solve: the detection of the running calibration mode that seq
        names, else its last one, else the board of the request found in the next frame of the stream."""
        h, error = self._calibration_live(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        body = body if isinstance(body, dict) else {}
        key = (camera, stream)
        with self._cal_lock:
            s = self._cal_sessions.get(key)
            phase = self._cal_phase.get(key)
        # A preview keeps no frame: a capture beside it is the capture of a stream without the mode.
        if s is not None and s.preview:
            s = None
        if phase is not None and phase['phase'] == 'solving':
            return 409, {'ok': False, 'message': f'{subject}  refused - solving. Wait for the result.'}
        seq = body.get('seq')
        if seq is not None and not _is_int(seq):
            return 400, {'ok': False, 'message': f'{subject}  seq {seq!r} is not a whole number. Send the seq of a '
                                                 'corners reply.'}
        board_body = {k: v for k, v in body.items() if k != 'seq'}
        if s is not None and not board_body:
            board = s.board
        else:
            board, why = cal.board_from(board_body)
            if why:
                return 400, {'ok': False, 'message': f'{subject}  {why}.'}
        if s is not None and not cal.same_board(board, s.board):
            return 409, {'ok': False, 'message': f'{subject}  board differs from the running calibration. '
                                                 'Stop calibration first.'}
        with self._cal_lock:
            caps = self._cal_captures.get(key)
            if caps is not None and not cal.same_board(caps.board, board) and caps.corners:
                return 409, {'ok': False, 'message': f'{subject}  board differs from the captured frames. '
                                                     'Clear frames.'}
            if caps is not None and len(caps.corners) >= cal.FRAMES_MAX:
                return 409, {'ok': False, 'message': f'{subject}  frame limit {cal.FRAMES_MAX} reached. '
                                                     'Stop calibration.'}
        profile = effective_profile(h)
        refusal = self._zoom_refusal(h, profile, subject, 'capture')
        if refusal:
            return refusal
        if s is not None:
            return self._capture_from_session(s, h, subject, board, seq)
        image, error = self._calibration_frame(camera, stream)
        if error:
            return error
        orientation = self._orientation_now(h)
        gray, _ = cal.decode_gray(image)
        found = cal.Captures(*board)._find(gray)
        size = (int(gray.shape[1]), int(gray.shape[0]))
        return self._keep_points(key, board, found, size, orientation, subject)

    def _capture_from_session(self, s: _CalSession, h, subject: str, board: tuple, seq: Optional[int] = None) -> tuple:
        with s.lock:
            det = s.detection if seq is None else s.detection_of(seq)
            last = s.captured_seq
        if det is None and seq is not None:
            return 409, {'ok': False, 'message': f'{subject}  frame {seq} no longer held. Capture again.'}
        if det is None:
            return 503, {'ok': False, 'message': f'{subject}  no frame yet. Capture again.'}
        if not det['found']:
            return 422, {'ok': False, 'found': False, 'frames': self._frame_count(s.key),
                         'frames_min': cal.FRAMES_MIN,
                         'message': f'{subject}  board not in view. Show the whole board.'}
        if det['seq'] == last:
            return 409, {'ok': False, 'message': f'{subject}  same frame as the last capture. Move the board.'}
        if det['orientation'] != self._orientation_now(h):
            return 409, {'ok': False, 'message': f'{subject}  image orientation changed since the frame. '
                                                 'Capture again.'}
        try:
            gray, _ = cal.decode_gray(det['jpeg'])
        except Exception as e:
            return 503, {'ok': False, 'message': f'{subject}  frame not decoded: {e}. Capture again.'}
        import numpy as np
        size = (int(gray.shape[1]), int(gray.shape[0]))
        scratch = cal.Captures(*board)
        if scratch.pattern == 'chessboard':
            pts = (np.asarray(det['raw'], np.float32) + 0.5) * float(det['scale']) - 0.5
            found = (scratch.refine(gray, pts), None)
        else:
            found = scratch._find(gray)
        reply = self._keep_points(s.key, board, found, size, det['orientation'], subject)
        if reply[0] == 200:
            with s.lock:
                s.captured_seq = det['seq']
        return reply

    def _keep_points(self, key: tuple, board: tuple, found, size: tuple, orientation, subject: str) -> tuple:
        with self._cal_lock:
            caps = self._cal_captures.get(key)
            if caps is None or not cal.same_board(caps.board, board):
                caps = self._cal_captures[key] = cal.Captures(*board)
            n = len(caps.corners)
            if found is not None:
                try:
                    n = caps.add_points(found[0], found[1], size, orientation)
                except cal.ViewTooClose as e:
                    return 409, {'ok': False, 'found': True, 'kept': False, 'frames': n,
                                 'frames_min': cal.FRAMES_MIN, 'frames_max': cal.FRAMES_MAX,
                                 'message': f'{subject}  {e}.'}
                except ValueError as e:
                    return 409, {'ok': False, 'message': f'{subject}  {e}.'}
            coverage = caps.coverage()
        reply = {'ok': found is not None, 'found': found is not None, 'frames': n, 'frames_min': cal.FRAMES_MIN,
                 'coverage': coverage,
                 'image_size': [size[0], size[1]]}
        if found is None:
            return 422, dict(reply, message=f'{subject}  board not found, {cal.frames_text(n)} kept. '
                                            'Show the whole board.')
        return 200, reply

    def calibration_clear(self, camera: str, stream: str, body=None) -> tuple:
        """Drops the captured frames and any solve of the stream; a running calibration mode keeps running."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        key = (camera, stream)
        with self._cal_lock:
            phase = self._cal_phase.get(key)
            if phase is not None and phase['phase'] == 'solving':
                return 409, {'ok': False, 'message': f'{subject}  refused - solving. Wait for the result.'}
            self._cal_captures.pop(key, None)
            self._cal_phase.pop(key, None)
            s = self._cal_sessions.get(key)
            if s is not None and not s.preview:
                self._cal_captures[key] = cal.Captures(*s.board)
                with s.lock:
                    s.captured_seq = 0
        return 200, {'ok': True, 'frames': 0}

    def calibration_solve(self, camera: str, stream: str, body=None) -> tuple:
        """Solves the camera matrix and distortion from the captured frames; Apply writes the result."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        import cv2
        subject = calibration_subject(camera, stream)
        key = (camera, stream)
        with self._cal_lock:
            phase = self._cal_phase.get(key)
            if phase is not None and phase['phase'] == 'solving':
                return 409, {'ok': False, 'message': f'{subject}  refused - solving. Wait for the result.'}
            caps = self._cal_captures.get(key)
            n = len(caps.corners) if caps is not None else 0
            if caps is None or n < cal.FRAMES_MIN:
                return 409, {'ok': False, 'frames': n, 'message': f'{subject}  {cal.frames_text(n)} with the board, '
                                                                  f'{cal.FRAMES_MIN} needed. Capture more frames.'}
            self._cal_phase[key] = {'phase': 'solving', 'result': None, 'message': f'solving {n} frames'}
        try:
            info, rms = caps.solve(f'{camera}_{stream}')
        except (ValueError, cv2.error) as e:
            why = first_line(subject, e)
            failed = isinstance(e, cal.SolveFailed)
            with self._cal_lock:
                if self._cal_captures.get(key) is caps:
                    self._cal_phase[key] = {'phase': 'failed', 'result': None,
                                            'message': f'{why}.' if failed else f'not solved: {why}'}
            return 422, {'ok': False, 'frames': n, 'message': f'{subject}  {why}.' if failed
                         else f'{subject}  not solved: {why}. Capture more frames.'}
        result = self._solve_result(info, rms, n)
        with self._cal_lock:
            if self._cal_captures.get(key) is caps:
                self._cal_phase[key] = {'phase': 'solved', 'result': result,
                                        'message': f'solved from {n} frames, error {rms:.2f} px'}
        return 200, jsonable(dict(result, ok=True, message=f'{subject}  solved from {n} frames, error {rms:.2f} px'))

    def calibration_commit(self, camera: str, stream: str, body=None) -> tuple:
        """Stores the held solve with its board and image orientation as the active file and names the file in the
        camera file. {record_orientation: true} records the current orientation in a stored file that has none."""
        h, error = self._calibration_live(camera, stream)
        if error:
            return error
        key = _calibration_key(camera, stream)
        subject = calibration_subject(camera, stream)
        body = body if isinstance(body, dict) else {}
        with self._cal_lock:
            if self._running_session((camera, stream)) is not None:
                return 409, {'ok': False, 'path': key, 'message': f'{subject}  refused - calibration on. '
                                                                  'Stop calibration first.'}
            phase = self._cal_phase.get((camera, stream))
            if phase is not None and phase['phase'] == 'solving':
                return 409, {'ok': False, 'path': key, 'message': f'{subject}  refused - solving. '
                                                                  'Wait for the result.'}
            caps = self._cal_captures.get((camera, stream))
            solved = caps.solved if caps is not None else None
            orientation = caps.orientation if solved else None
            board = caps.board if solved else None
        try:
            path = self._calibration_path(camera, stream)
        except OSError as e:
            return 500, {'ok': False, 'path': key, 'message': f'{subject}  not stored: {e}'}
        if body.get('record_orientation') is True:
            try:
                stored = path.read_text(encoding='utf-8')
            except FileNotFoundError:
                return 404, {'ok': False, 'path': key, 'message': f'{subject}  none stored'}
            except OSError as e:
                return 500, {'ok': False, 'path': key, 'message': f'{subject}  {e}'}
            try:
                doc = load_untrusted_yaml(stored)
            except (yaml.YAMLError, AliasRefused):
                doc = None
            if cal.has_entry(doc):
                return 409, {'ok': False, 'path': key, 'message': f'{subject}  {path.name} already records its '
                                                                  'image orientation. Calibrate to replace it.'}
            orientation = self._orientation_now(h)
            text = cal.with_entry(stored, orientation)
            return self._write_calibration(camera, stream, path, text)
        if not solved:
            return 409, {'ok': False, 'path': key, 'message': f'{subject}  nothing solved. Start calibration and '
                                                              'capture frames.'}
        text = cal.info_text(solved[0], orientation, board=cal.board_dict(board), rms=solved[1])
        reply = self._write_calibration(camera, stream, path, text)
        if reply[0] == 200:
            with self._cal_lock:
                if self._cal_captures.get((camera, stream)) is caps:
                    self._cal_captures.pop((camera, stream), None)
                    self._cal_phase.pop((camera, stream), None)
        return reply

    def _write_calibration(self, camera: str, stream: str, path: Path, text: str) -> tuple:
        """Writes text as the active calibration of the stream in place of the one before and names it in the camera
        file; the reply carries the key write's restart_pending and refusal."""
        key = _calibration_key(camera, stream)
        subject = calibration_subject(camera, stream)
        try:
            facts = parse_calibration(text)
        except ValueError as e:
            return 422, {'ok': False, 'path': key, 'message': f'{subject}  refused - {e}.'}
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            write_atomic(str(path), text)
        except OSError as e:
            return 500, {'ok': False, 'path': key, 'message': f'{subject}  not stored: {e}'}
        entry = None
        status, written = self._set_calibration_key(camera, stream, path.name) if self._writes_keys() else (200, {})
        pending = written.get('restart_pending') if isinstance(written.get('restart_pending'), list) else []
        if status != 200:
            why = str(written.get('message') or '').replace('refused - ', '')
            return status, jsonable(dict(facts, ok=False, path=key, file=path.name, value=path.name, entry=entry,
                                         image_size=[facts['width'], facts['height']], restart_pending=pending,
                                         message=f'{subject}  calibration key not saved: {why}'))
        return 200, jsonable(dict(facts, ok=True, path=key, file=path.name, value=path.name, valid=True, entry=entry,
                                  image_size=[facts['width'], facts['height']], restart_pending=pending, message=''))

    def _writes_keys(self) -> bool:
        """False on a context without a camera file writer: the calibration key is left as it is."""
        return callable(getattr(self.context, 'camera_write', None))

    def _lens_file(self, camera: str, stream: str, cfg=None) -> tuple:
        """(active file name or None, its path or None) of a stream: the fixed file, else the file the camera key
        names when the stream's lookup finds it."""
        try:
            fixed = self._calibration_path(camera, stream)
        except OSError:
            return None, None
        if fixed.is_file():
            return fixed.name, fixed
        block = cfg if isinstance(cfg, Mapping) else self._saved_block(camera)
        named = get_path(block or {}, f'video.streams.{stream}.calibration', None)
        if not isinstance(named, str) or not named or calibration_name_error(named):
            return None, None
        from .video_manager import calibrations_dir as package_calibrations_dir
        for folder in (fixed.parent, Path(package_calibrations_dir())):
            if (folder / named).is_file():
                return named, folder / named
        return None, None

    def calibration_remove(self, camera: str, stream: str, body) -> tuple:
        """Remove calibration: deletes the active file and clears the camera key; the images then carry the model's
        field of view. A held solve stays for Apply."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        key = _calibration_key(camera, stream)
        subject = calibration_subject(camera, stream)
        if not isinstance(body, dict) or body.get('confirm') is not True:
            return 409, {'ok': False, 'path': key,
                         'message': f'{subject}  refused - confirm is false. Send confirm: true.'}
        name, path = self._lens_file(camera, stream)
        if name is None:
            h = self._handle(camera)
            running, _ = self._lens_file(camera, stream, getattr(h, 'cfg', None) or {}) if h is not None \
                else (None, None)
            if running:
                return 409, {'ok': False, 'path': key,
                             'message': f'{subject}  {running} removed. Restart {camera} to apply.'}
            return 404, {'ok': False, 'path': key, 'message': f'{subject}  none stored'}
        try:
            fixed = self._calibration_path(camera, stream)
            if path == fixed:
                fixed.unlink()
        except FileNotFoundError:
            pass
        except OSError as e:
            return 500, {'ok': False, 'path': key, 'message': f'{subject}  not removed: {e}'}
        status, written = self._set_calibration_key(camera, stream, None) if self._writes_keys() else (200, {})
        pending = written.get('restart_pending') if isinstance(written.get('restart_pending'), list) else []
        if status != 200 and status != 404:
            why = str(written.get('message') or '').replace('refused - ', '')
            return status, {'ok': False, 'path': key, 'file': None, 'value': '', 'restart_pending': pending,
                            'message': f'{subject}  calibration key not cleared: {why}'}
        return 200, {'ok': True, 'path': key, 'file': None, 'value': '', 'restart_pending': pending, 'message': ''}

    def _file_board(self, text: str) -> tuple:
        """(board, rms) entries of a calibration file text; (None, None) without them."""
        try:
            doc = load_untrusted_yaml(text)
        except (yaml.YAMLError, AliasRefused):
            return None, None
        return cal.read_board(doc), cal.read_rms(doc)

    def _stored_board(self, path: Optional[Path]) -> Optional[dict]:
        """The board entry of the active file, read again only when its mtime or size change."""
        if path is None:
            return None
        try:
            st = path.stat()
        except OSError:
            self._cal_board_cache.pop(str(path), None)
            return None
        stamp = (st.st_mtime_ns, st.st_size)
        held = self._cal_board_cache.get(str(path))
        if held is not None and held[0] == stamp:
            return held[1]
        try:
            board, _ = self._file_board(path.read_text(encoding='utf-8'))
        except (OSError, UnicodeDecodeError):
            board = None
        self._cal_board_cache[str(path)] = (stamp, board)
        return board

    def _lens_calibration_status(self, name: str, h, profile) -> dict:
        """{stream: {mode, preview, phase, board, frames, frames_min, frames_max, found, coverage, result, message,
        stored, file, solved}} of each calibration stream; the dictionaries are read under the lock, the files after it."""
        rows = {}
        with self._cal_lock:
            for stream in calibration_streams(profile):
                key = (name, stream)
                s, phase, caps = self._running_session(key), self._cal_phase.get(key), self._cal_captures.get(key)
                rows[stream] = (s, self._preview_session(key), dict(phase) if phase else None,
                                caps.board if caps else None, len(caps.corners) if caps else 0,
                                caps.solved if caps else None, caps.coverage() if caps else None)
        out = {}
        cfg = getattr(h, 'cfg', None) or {}
        for stream, (s, pv, phase, caps_board, n, solved, coverage) in rows.items():
            file, path = self._lens_file(name, stream, cfg)
            found, message, result = False, '', None
            if s is not None:
                phase_name = 'solving' if phase is not None and phase['phase'] == 'solving' else s.phase
                with s.lock:
                    det = s.detection
                found, message = bool(det and det['found']), s.message
            elif phase is not None:
                phase_name, message, result = phase['phase'], phase['message'], phase['result']
            else:
                phase_name = 'off'
            if pv is not None:
                with pv.lock:
                    det = pv.detection
                found, message = bool(det and det['found']), pv.message or message
            if result is None and solved and phase_name not in ('solving', 'failed'):
                result = self._solve_result(*solved, n)
                if phase_name == 'off':
                    phase_name = 'solved'
            live = s or pv
            board = cal.board_dict(live.board) if live is not None else (cal.board_dict(caps_board) if caps_board
                                                                         else None)
            if board is None:
                board = self._stored_board(path) or dict(cal.DEFAULT_BOARD)
            out[stream] = {'mode': s is not None, 'preview': pv is not None, 'phase': phase_name, 'board': board,
                           'frames': n, 'frames_min': cal.FRAMES_MIN, 'frames_max': cal.FRAMES_MAX, 'found': found,
                           'coverage': coverage,
                           'result': result, 'message': message, 'stored': file is not None, 'file': file,
                           'solved': {'rms': result['rms_px'], 'lens_model': result['lens_model']} if result else None}
        return out

    def _set_calibration_key(self, camera: str, stream: str, value: Optional[str]) -> tuple:
        """Writes video.streams.<stream>.calibration of the camera file; None writes the model default."""
        return self.put_camera_key({'camera': camera, 'path': f'video.streams.{stream}.calibration', 'value': value})

    # Activate copies a stored calibration to the active file, so the key and every reader keep the one active path.

    def _library_folder(self, camera: str, stream: str) -> Path:
        return calibration_library_folder(getattr(self.context, 'config_path', ''), camera, stream)

    @staticmethod
    def _library_path(folder: Path, stem: str) -> Path:
        """The file of a stored calibration inside folder; ValueError when the name leaves the folder."""
        path = folder / f'{stem}.yaml'
        try:
            path.resolve().relative_to(folder.resolve())
        except ValueError:
            raise ValueError(f'name {stem!r} contains a path. Use letters, digits, spaces, _ and -') from None
        return path

    def _library_entry(self, camera: str, stream: str, entry) -> tuple:
        """(path, None) of the stored calibration a route names, or (None, error reply)."""
        subject = calibration_subject(camera, stream)
        why = calibration_entry_error(entry)
        if why:
            return None, (422, {'ok': False, 'message': f'{subject}  refused - {why}'})
        try:
            folder = self._library_folder(camera, stream)
        except OSError as e:
            return None, (500, {'ok': False, 'message': f'{subject}  {e}'})
        for stem in (entry.strip(), preset_slug(entry)):
            try:
                path = self._library_path(folder, stem)
            except ValueError:
                continue
            if path.is_file():
                return path, None
        return None, (404, {'ok': False, 'message': f'{subject}  {preset_slug(entry)} not stored'})

    def _running_session(self, key: tuple) -> Optional[_CalSession]:
        """The session of key while its mode runs; called under _cal_lock."""
        s = self._cal_sessions.get(key)
        return s if s is not None and s.running() and not s.preview else None

    def _preview_session(self, key: tuple) -> Optional[_CalSession]:
        """The session of key while its board preview runs; called under _cal_lock."""
        s = self._cal_sessions.get(key)
        return s if s is not None and s.running() and s.preview else None

    def _calibration_mode_on(self, camera: str, stream: str) -> bool:
        with self._cal_lock:
            return self._running_session((camera, stream)) is not None

    def _decoded_size(self, camera: str, stream: str, profile) -> Optional[tuple]:
        """(width, height) the stream decodes now: the session frame, the kept captures, a running decoder's last
        frame, else the size the profile registers."""
        key = (camera, stream)
        with self._cal_lock:
            session = self._cal_sessions.get(key)
            sizes = [getattr(session, 'frame_size', None), getattr(self._cal_captures.get(key), 'size', None)]
        decoded = getattr(self.context, 'decoded_size', None)
        if callable(decoded):
            try:
                sizes.append(decoded(camera, stream))
            except Exception:
                pass
        for size in sizes:
            if isinstance(size, (tuple, list)) and len(size) == 2 and all(_is_int(v) and v > 0 for v in size):
                return int(size[0]), int(size[1])
        return self._stream_size(profile, stream)

    @staticmethod
    def _library_facts(text: str, size: Optional[tuple] = None) -> dict:
        """parse_calibration facts with image_size, the board and the reprojection error a solve records."""
        facts = parse_calibration(text, size)
        doc = load_untrusted_yaml(text)
        board, rms = doc.get('calibration_board'), doc.get('reprojection_error_px')
        return dict(facts, image_size=[facts['width'], facts['height']],
                    board=dict(board) if isinstance(board, Mapping) else None,
                    rms_px=float(rms) if _is_number(rms) else None)

    def _library_store(self, camera: str, stream: str, name: str, text: str) -> Path:
        """Writes text as the stored calibration name of the stream, suffixed _2, _3 while the name is taken, and
        returns its path. ValueError for a refused name, FileExistsError past the last suffix."""
        why = calibration_entry_error(name)
        if why:
            raise ValueError(why)
        folder = self._library_folder(camera, stream)
        folder.mkdir(parents=True, exist_ok=True)
        stem = preset_slug(name)
        for n in range(1, config_store.PRESET_SUFFIX_MAX + 1):
            tail = '' if n == 1 else f'_{n}'
            path = self._library_path(folder, stem[:PRESET_NAME_MAX - len(tail)] + tail)
            try:
                write_new(path, text)
            except FileExistsError:
                continue
            return path
        raise FileExistsError(f'{stem} to {stem}_{config_store.PRESET_SUFFIX_MAX} stored. Delete old ones, or '
                              'choose another name.')

    def calibration_file(self, camera: str, stream: str) -> tuple:
        """The active calibration file of a camera stream as a download."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        try:
            path = self._calibration_path(camera, stream)
            data = path.read_bytes()
        except FileNotFoundError:
            return 404, {'ok': False, 'message': f'{subject}  none stored'}
        except OSError as e:
            return 500, {'ok': False, 'message': f'{subject}  {e}'}
        return 200, Download(data, YAML_TYPE, path.name)

    def calibration_library(self, camera: str, stream: str) -> tuple:
        """The stored calibrations of a camera stream; the one whose bytes equal the active file is marked active."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        try:
            folder = self._library_folder(camera, stream)
            files = sorted(p for p in folder.iterdir()
                           if p.suffix.lower() in CALIBRATION_SUFFIXES and p.is_file()) if folder.is_dir() else []
            active_path = self._calibration_path(camera, stream)
            active_data = active_path.read_bytes() if active_path.is_file() else None
        except OSError as e:
            return 500, {'ok': False, 'message': f'{subject}  {e}'}
        active = None
        if active_data is not None:
            active = {'file': active_path.name, 'entry': None, 'valid': True, 'message': ''}
            try:
                active.update(self._library_facts(active_data.decode('utf-8')))
            except (UnicodeDecodeError, ValueError) as e:
                active.update(valid=False, message=str(e))
        entries = []
        for path in files:
            row = {'name': path.stem, 'file': path.name, 'active': False, 'valid': True, 'message': ''}
            try:
                data = path.read_bytes()
                row['modified'] = time.strftime('%Y-%m-%d %H:%M', time.localtime(path.stat().st_mtime))
                row['active'] = data == active_data
                row.update(self._library_facts(data.decode('utf-8')))
            except (OSError, UnicodeDecodeError, ValueError) as e:
                row.update(valid=False, message=str(e))
            if row['active'] and active['entry'] is None:
                active['entry'] = row['name']
            entries.append(row)
        return 200, jsonable({'ok': True, 'stream': stream, 'active': active, 'entries': entries,
                              'folder': f'{config_store.CALIBRATIONS_DIR}/{camera}/{stream}',
                              'message': f'{subject}  {len(entries)} stored'})

    def calibration_library_upload(self, camera: str, stream: str, data: bytes, filename: str = '') -> tuple:
        """Stores a ROS camera_info YAML under its name in the library of the stream; nothing becomes active."""
        profile, error = self._calibration_target(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        name = filename if isinstance(filename, str) else ''
        for suffix in CALIBRATION_SUFFIXES:
            if name.lower().endswith(suffix):
                name = name[:-len(suffix)]
                break
        shown = name.strip() or 'file'
        try:
            text = data.decode('utf-8')
        except UnicodeDecodeError:
            return 400, {'ok': False, 'message': f'{subject}  {shown} is not UTF-8 text. '
                                                 'Use the camera_calibration YAML file.'}
        why = calibration_entry_error(name)
        if why:
            return 422, {'ok': False, 'message': f'{subject}  refused - {why}'}
        try:
            facts = self._library_facts(text, self._decoded_size(camera, stream, profile))
        except ValueError as e:
            return 422, {'ok': False, 'message': f'{subject}  {shown} refused - {e}.'}
        try:
            path = self._library_store(camera, stream, name, text)
        except FileExistsError as e:
            return 409, {'ok': False, 'message': f'{subject}  {e}'}
        except OSError as e:
            return 500, {'ok': False, 'message': f'{subject}  not stored: {e}'}
        return 200, jsonable(dict(facts, ok=True, entry=path.stem, file=path.name, message=''))

    def calibration_library_download(self, camera: str, stream: str, entry: str) -> tuple:
        """One stored calibration of the stream as a download."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        path, error = self._library_entry(camera, stream, entry)
        if error:
            return error
        try:
            data = path.read_bytes()
        except OSError as e:
            return 500, {'ok': False, 'message': f'{calibration_subject(camera, stream)}  {e}'}
        return 200, Download(data, YAML_TYPE, f'{camera}_{stream}_{path.stem}.yaml')

    def calibration_library_rename(self, camera: str, stream: str, entry: str, body) -> tuple:
        """Renames a stored calibration; the active file is a copy and keeps its name."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        path, error = self._library_entry(camera, stream, entry)
        if error:
            return error
        to = body.get('to') if isinstance(body, dict) else None
        why = calibration_entry_error(to)
        if why:
            return 422, {'ok': False, 'message': f'{subject}  refused - {why}'}
        slug = preset_slug(to)
        try:
            target = self._library_path(path.parent, slug)
        except ValueError as e:
            return 422, {'ok': False, 'message': f'{subject}  refused - {e}.'}
        if target == path:
            return 200, {'ok': True, 'entry': path.stem, 'file': path.name, 'message': ''}
        if target.exists():
            return 409, {'ok': False, 'message': f'{subject}  name {slug} taken'}
        try:
            os.replace(path, target)
        except OSError as e:
            return 500, {'ok': False, 'message': f'{subject}  not renamed: {e}'}
        return 200, {'ok': True, 'entry': slug, 'file': target.name, 'message': ''}

    def calibration_library_activate(self, camera: str, stream: str, entry: str, body=None) -> tuple:
        """Copies a stored calibration to the active file of the stream and names that file in the camera file."""
        profile, error = self._calibration_target(camera, stream)
        if error:
            return error
        key = _calibration_key(camera, stream)
        subject = calibration_subject(camera, stream)
        if self._calibration_mode_on(camera, stream):
            return 409, {'ok': False, 'path': key, 'message': f'{subject}  refused - calibration running. '
                                                              'Stop calibration first.'}
        path, error = self._library_entry(camera, stream, entry)
        if error:
            return error
        try:
            text = path.read_text(encoding='utf-8')
        except UnicodeDecodeError:
            return 422, {'ok': False, 'path': key, 'message': f'{subject}  {path.stem} is not UTF-8 text. Delete it.'}
        except OSError as e:
            return 500, {'ok': False, 'path': key, 'message': f'{subject}  {e}'}
        try:
            facts = self._library_facts(text, self._decoded_size(camera, stream, profile))
        except ValueError as e:
            return 422, {'ok': False, 'path': key, 'message': f'{subject}  {path.stem} refused - {e}.'}
        try:
            active = self._calibration_path(camera, stream)
            cal.write_atomic(active, text)
        except OSError as e:
            return 500, {'ok': False, 'path': key, 'message': f'{subject}  not stored: {e}'}
        status, reply = self._set_calibration_key(camera, stream, active.name)
        if status != 200:
            why = str(reply.get('message') or '').replace('refused - ', '')
            return status, {'ok': False, 'path': key, 'file': active.name, 'entry': path.stem,
                            'message': f'{subject}  calibration key not saved: {why}'}
        pending = reply.get('restart_pending') or []
        return 200, jsonable(dict(facts, ok=True, path=key, file=active.name, value=reply.get('value'),
                                  entry=path.stem, valid=True, restart_pending=pending, message=''))

    def calibration_library_delete(self, camera: str, stream: str, entry: str, body) -> tuple:
        """Deletes a stored calibration; the active file, a copy, stays."""
        _, error = self._calibration_target(camera, stream)
        if error:
            return error
        subject = calibration_subject(camera, stream)
        if not isinstance(body, dict) or body.get('confirm') is not True:
            return 409, {'ok': False, 'message': f'{subject}  refused - confirm is false. Send confirm: true.'}
        path, error = self._library_entry(camera, stream, entry)
        if error:
            return error
        try:
            path.unlink()
        except FileNotFoundError:
            return 404, {'ok': False, 'message': f'{subject}  {path.stem} not stored'}
        except OSError as e:
            return 500, {'ok': False, 'message': f'{subject}  not deleted: {e}'}
        return 200, {'ok': True, 'entry': path.stem, 'message': ''}

    def _store(self):
        ctx = self.context
        if callable(getattr(ctx, 'preset_save', None)):
            return ctx
        folder = presets_folder(getattr(ctx, 'config_path', ''))
        with self._save_lock:
            store = getattr(self, '_local_store', None)
            if store is None or store.folder != folder:
                store = self._local_store = PresetStore(folder)
            return store

    def _store_call(self, what: str, op: str, *args, **kwargs):
        """(True, result), or (False, (status, body)) with the store's refusal."""
        try:
            return True, getattr(self._store(), op)(*args, **kwargs)
        except FileExistsError as e:
            return False, (409, {'ok': False, 'message': str(e)})
        except FileNotFoundError as e:
            return False, (404, {'ok': False, 'message': str(e)})
        except ValueError as e:
            return False, (400, {'ok': False, 'message': str(e)})
        except ConnectionError as e:
            return False, (503, {'ok': False, 'message': f'{what}  {e}'})
        except TimeoutError as e:
            return False, (504, {'ok': False, 'message': f'{what}  {e}'})
        except Exception as e:
            status, text = failure_reply(what, e)
            return False, (status, {'ok': False, 'message': text})

    def _saved_doc(self) -> dict:
        try:
            doc = self.context.load_config()
        except Exception:
            return {}
        return doc if isinstance(doc, dict) else {}

    def _saved_block(self, camera) -> Optional[dict]:
        """The camera's block of the fleet view, else its running configuration, else None."""
        if not isinstance(camera, str):
            return None
        block = (params_block(self._saved_doc()) or {}).get(camera)
        if isinstance(block, dict) and camera not in RESERVED_NAMES:
            return block
        h = self._handle(camera)
        cfg = getattr(h, 'cfg', None) if h is not None else None
        return cfg if isinstance(cfg, dict) else None

    def presets_list(self) -> tuple:
        ok, out = self._store_call('presets', 'presets_list')
        if not ok:
            return out
        return 200, jsonable({'ok': True, 'presets': list(out or [])})

    def preset_save(self, body) -> tuple:
        """body {name, camera, block?, overwrite?, include_address?}; ``block`` carries unsaved editor edits."""
        if not isinstance(body, dict):
            return 400, {'ok': False, 'message': 'preset  body is not a JSON object. Send {name, camera}.'}
        name = body.get('name')
        why = preset_name_error(name)
        if why:
            return 400, {'ok': False, 'message': f'preset  {why}'}
        camera, block = body.get('camera'), body.get('block')
        if isinstance(camera, dict) and block is None:
            camera, block = body.get('source'), camera
        include = body.get('include_address') is True
        save_from = getattr(self.context, 'preset_save_from', None)
        if block is None and isinstance(camera, str) and callable(save_from):
            return self._preset_from_file(save_from, name, camera, include, body.get('overwrite') is True)
        saved = self._saved_block(camera)
        if block is None:
            if saved is None:
                return self._unknown_camera(str(camera))
            block = saved
        if not isinstance(block, dict):
            return 400, {'ok': False, 'message': f'preset {name}  block {block!r} is not a mapping'}
        block = restore_floats(copy.deepcopy(block), saved)
        retire_block(block)
        if not include:
            strip_identity(block)
        strip_secrets(block)
        for path in MOUNT_KEYS:
            _pop_pruned(block, path)
        prune_empty(block)
        where = camera if isinstance(camera, str) and CAMERA_NAME_RE.match(camera) else 'camera'
        profiles = self._profiles()
        errors = camera_block_errors(where, block, profiles)
        if errors:
            return 422, {'ok': False, 'errors': errors,
                         'message': f'preset {name}  refused - {errors_text(len(errors))}. '
                                    'Fix them, then save again.'}
        profile = _lookup_profile(block.get('profile'), profiles)
        meta = {'model': getattr(profile, 'model', ''), 'profile': block.get('profile', ''),
                'defaults_version': getattr(profile, 'defaults_version', '')}
        if include and where != 'camera':
            meta['camera'] = where
        ok, entry = self._store_call(f'preset {name}', 'preset_save', name, block, meta,
                                     overwrite=body.get('overwrite') is True)
        if not ok:
            return entry
        return 200, jsonable({'ok': True, 'message': '', 'preset': entry})

    def _preset_from_file(self, save_from, name: str, camera: str, include: bool, overwrite: bool) -> tuple:
        """Save as from the camera file: the store writes the preset with the model and defaults version it contains."""
        what = f'preset {name}'
        try:
            reply = save_from(camera, name, include_address=include, overwrite=overwrite)
        except FileExistsError as e:
            return 409, {'ok': False, 'message': str(e)}
        except Exception as e:
            if _not_found(e):
                return self._unknown_camera(camera)
            if isinstance(e, ValueError):
                return 400, {'ok': False, 'message': getattr(e, 'text', '') or str(e)}
            status, text = failure_reply(what, e)
            return status, {'ok': False, 'message': text}
        slug = reply.get('slug') if isinstance(reply, Mapping) else reply
        ok, entries = self._store_call(what, 'presets_list')
        found = [e for e in (entries if ok else []) if e.get('slug') == slug]
        entry = found[0] if found else {'name': name, 'slug': slug, 'file': f'{slug}.yaml'}
        return 200, jsonable({'ok': True, 'message': '', 'preset': entry})

    def preset_download(self, name: str) -> tuple:
        ok, loaded = self._store_call(f'preset {name}', 'preset_load', name)
        if not ok:
            return loaded
        return 200, Download(loaded['text'].encode('utf-8'), YAML_TYPE, f'{loaded["slug"]}.yaml')

    def preset_delete(self, name: str, body) -> tuple:
        if not isinstance(body, dict) or body.get('confirm') is not True:
            return 409, {'ok': False, 'message': f'preset {name}  refused - confirm is false. Send confirm: true.'}
        ok, slug = self._store_call(f'preset {name}', 'preset_delete', name)
        if not ok:
            return slug
        return 200, {'ok': True, 'message': ''}

    def preset_load(self, camera: str, preset: str, body) -> tuple:
        """The preset's block fitted to the camera's model, identity keys the camera's unless include_address."""
        what = f'{camera}.preset {preset}'
        current = body.get('block') if isinstance(body, dict) else None
        if current is not None and not isinstance(current, dict):
            return 400, {'ok': False, 'message': f'{what}  block {current!r} is not a mapping'}
        if current is None:
            current = self._saved_block(camera)
            if current is None:
                return self._unknown_camera(camera)
        profiles = self._profiles()
        target_name = current.get('profile')
        profile = _lookup_profile(target_name, profiles)
        if profile is None:
            return 409, {'ok': False, 'message': f'{what}  refused - camera model {target_name!r} of {camera} '
                                                 f'not found. Choose a camera model first: {model_list(profiles)}.'}
        ok, loaded = self._store_call(what, 'preset_load', preset)
        if not ok:
            return loaded
        block, dropped = fit_block(loaded['block'], target_name, profile)
        keep_identity(block, current, preset_wins=isinstance(body, dict) and body.get('include_address') is True)
        keep_mount(block, current, profile)
        # A unit record names one camera; another unit's record would make rediscovery adopt that unit.
        _pop_path(block, 'identity')
        record = get_path(current, 'identity', None)
        if record is not None:
            block['identity'] = copy.deepcopy(record)
        errors = camera_block_errors(camera, block, profiles)
        source = loaded.get('model') or ''
        parts = []
        if dropped:
            parts.append(f'dropped {", ".join(camera_key_label(p) for p in dropped)}')
        if errors:
            parts.append(f'{errors_text(len(errors))}. Fix the keys listed before Apply')
        return 200, jsonable({'ok': True, 'message': f'{what}  {", ".join(parts)}' if parts else '', 'camera': camera,
                              'preset': loaded['name'], 'model': source, 'target_model': profile.model,
                              'block': block, 'dropped': dropped, 'errors': errors})

    def presets_zip(self, names: Optional[list] = None) -> tuple:
        ok, entries = self._store_call('presets.zip', 'presets_list')
        if not ok:
            return entries
        slugs = [e['slug'] for e in entries]
        if names:
            wanted = list(dict.fromkeys(preset_slug(n) for n in names if str(n).strip()))
            unknown = [n for n in wanted if n not in slugs]
            if unknown:
                return 404, {'ok': False, 'message': f'presets.zip  {", ".join(unknown)} not found. '
                                                     f'Known: {", ".join(slugs) or "none"}'}
        else:
            wanted = slugs
        if not wanted:
            return 404, {'ok': False, 'message': 'presets.zip  no saved profiles. Save one first.'}
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, 'w', zipfile.ZIP_DEFLATED) as z:
            for slug in wanted:
                ok, loaded = self._store_call(f'preset {slug}', 'preset_load', slug)
                if not ok:
                    return loaded
                z.writestr(f'{slug}.yaml', loaded['text'])
        return 200, Download(buf.getvalue(), ZIP_TYPE, 'presets.zip')

    def preset_import(self, files: list) -> tuple:
        """Stores each preset of files [(file name, bytes)]; a camera file and a document with every camera in it are
        refused."""
        if not files:
            return 400, {'ok': False, 'message': 'import  no file. Post a .yaml, .json or .zip file.',
                         'results': []}
        try:
            items = unpack_import(files)
        except BadRequest as e:
            return 400, {'ok': False, 'message': f'import  {e}', 'results': []}
        profiles = self._profiles()
        results, stored = [], []
        for label, doc, header, problem in items:
            if problem is not None:
                results.append({'file': label, 'kind': '', 'ok': False, 'message': problem, 'errors': []})
                continue
            if params_block(doc) is not None:
                results.append({'file': label, 'kind': 'fleet', 'ok': False, 'errors': [],
                                'message': 'refused - settings of every camera in one file. Run the installer to '
                                           'split it.'})
                continue
            if is_camera_file(doc):
                results.append({'file': label, 'kind': 'camera', 'ok': False, 'errors': [],
                                'message': 'refused - a camera file. Use Add camera.'})
                continue
            results.append(self._import_preset(label, doc, header, profiles, stored))
        good = sum(r['ok'] for r in results)
        parts = [f'import  {len(stored)} stored']
        if good < len(results):
            parts.append(f'{len(results) - good} refused')
        status = 200 if good else 422
        return status, jsonable({'ok': good == len(results), 'message': ', '.join(parts), 'results': results,
                                 'stored': stored})

    def _import_preset(self, label: str, doc, header: dict, profiles: Mapping, stored: list) -> dict:
        out = {'file': label, 'kind': 'preset', 'ok': False, 'errors': []}
        block = doc.get('camera') if isinstance(doc, dict) else None
        if not isinstance(block, dict):
            out.update(kind='', message='not a saved profile. Import a file this page saved.')
            return out
        name = doc.get('name') if isinstance(doc.get('name'), str) else header.get('name')
        if not name:
            name = Path(label.split('#', 1)[0]).stem or 'imported'
        why = preset_name_error(name)
        if why:
            out['message'] = why
            return out
        block = copy.deepcopy(block)
        retire_block(block)
        strip_secrets(block)
        prune_empty(block)
        out['name'] = name
        errors = camera_block_errors('camera', block, profiles)
        if errors:
            out.update(errors=errors,
                       message=f'{errors_text(len(errors))}, not stored. Fix them, then import again.')
            return out
        profile = _lookup_profile(block.get('profile'), profiles)
        meta = {'model': getattr(profile, 'model', ''), 'profile': block.get('profile', '')}
        for key in ('saved', 'defaults_version', 'camera'):
            if header.get(key):
                meta[key] = header[key]
        ok, entry = self._store_call(f'preset {name}', 'preset_import', name, block, meta)
        if not ok:
            out['message'] = entry[1]['message']
            return out
        stored.append(entry)
        out.update(ok=True, name=entry['name'], stored_as=entry['slug'],
                   renamed_from=name if entry.get('renamed_from') else '')
        out['message'] = (f'stored as {entry["slug"]}, {entry["renamed_from"]} exists' if entry.get('renamed_from')
                          else '')
        return out

    def _firmware(self):
        ctx = self.context
        if callable(getattr(ctx, 'firmware_status', None)):
            return ctx
        from .firmware_ports import service_for
        return service_for(ctx)

    def _firmware_call(self, camera: str, op: str, *args, ok_status: int = 200) -> tuple:
        try:
            result = getattr(self._firmware(), op)(camera, *args)
        except Exception as e:
            status = getattr(e, 'status', None)
            if type(e).__name__ == 'FirmwareOpError' and isinstance(status, int):
                return status, {'ok': False, 'message': str(e)}
            if isinstance(e, ConnectionError):
                return 503, {'ok': False, 'message': f'firmware {camera}  {e}'}
            if isinstance(e, TimeoutError):
                return 504, {'ok': False, 'message': f'firmware {camera}  {e}'}
            if any(c.__name__ in ('FirmwareError', 'RefusedError', 'TransportError') for c in type(e).__mro__):
                return 409, {'ok': False, 'message': str(e)}
            log.error(f'firmware {camera}  {op}: {type(e).__name__}: {e}')
            text = str(e) if _error_kind(e) == 'store' else f'firmware {camera}  failed. Check the bridge log.'
            return 500, {'ok': False, 'message': text}
        return ok_status, dict(result or {}, ok=True)

    def firmware_status(self, camera: str) -> tuple:
        return self._firmware_call(camera, 'firmware_status')

    def firmware_check(self, camera: str) -> tuple:
        return self._firmware_call(camera, 'firmware_check')

    def firmware_flash(self, camera: str, body) -> tuple:
        """Installs the selected version {image, confirm}, older or newer, as one job; 202 once it starts."""
        body = body if isinstance(body, dict) else {}
        image = body.get('image')
        if not isinstance(image, str) or not image:
            return 400, {'ok': False, 'message': f'flash {camera}  image missing. Choose a version in the list.'}
        service = self._firmware()
        if callable(getattr(service, 'firmware_flash', None)):
            return self._firmware_call(camera, 'firmware_flash', image, body.get('confirm'), ok_status=202)
        # A core without the one flash call still installs: a server row downloads, a stored row is pushed.
        if image.startswith('server:'):
            line = (image.split(':') + ['', ''])[1]
            kind = body.get('kind') or ('camera' if line.endswith('Camera') else 'gimbal')
            return self._firmware_call(camera, 'firmware_update_server', kind, body.get('confirm'), ok_status=202)
        return self._firmware_call(camera, 'firmware_restore', image, body.get('confirm'), ok_status=202)

    def firmware_upload(self, camera: str, data: bytes, filename: str) -> tuple:
        """Writes the posted file to a private temp file the bridge reads, then identifies it."""
        fd, path = tempfile.mkstemp(prefix='skydroid_fw_', suffix=Path(filename or '').suffix[:8])
        try:
            with os.fdopen(fd, 'wb') as f:
                f.write(data)
            return self._firmware_call(camera, 'firmware_upload', path, filename)
        finally:
            try:
                os.unlink(path)
            except OSError:
                pass

    def firmware_progress(self, camera: str) -> tuple:
        return self._firmware_call(camera, 'firmware_progress')

    def _armed_any(self) -> Optional[bool]:
        """True while any camera's vehicle reads armed, None when no camera reports it, else False."""
        seen = None
        try:
            handles = list(self.context.cameras.values())
        except Exception:
            return None
        for h in handles:
            refusal, note = disarmed_gate(h, '')
            if refusal:
                return True
            if not note:
                seen = False
        return seen

    def _host_call(self, what: str, op: str, *args, **kwargs) -> tuple:
        """(status, reply) of a core service or host operation; a refusal keeps the core's text."""
        fn = getattr(self.context, op, None)
        if not callable(fn):
            return self._not_served(what)
        try:
            result = fn(*args, **kwargs)
        except Exception as e:
            status, text = failure_reply(what, e)
            return status, {'ok': False, 'message': text}
        if isinstance(result, Mapping):
            return 200, jsonable(dict(result, ok=True))
        return 200, jsonable({'ok': True, 'message': str(result or '')})

    def services(self) -> tuple:
        """State of the core, ROS and MAVLink services and the ROS domain and local only the ROS adapter runs with."""
        return self._host_call('services', 'services')

    def service_set(self, name: str, body, remote=None) -> tuple:
        """Switches an adapter service {on: true|false} or restarts it {restart: true}."""
        if name not in ADAPTERS:
            return 404, {'ok': False, 'message': f'service  {name} refused - not an adapter. Switch ros or mavlink.'}
        if not isinstance(body, dict):
            return 400, {'ok': False, 'message': f'{name}  body is not a JSON object. '
                                                 'Send {on: true|false} or {restart: true}.'}
        if body.get('restart') is True:
            action = 'restart'
        elif isinstance(body.get('on'), bool):
            action = 'on' if body['on'] else 'off'
        else:
            return 400, {'ok': False, 'message': f'{name}  body is not {{on: true|false}} or {{restart: true}}. '
                                                 'Send one of them.'}
        if name == 'mavlink' and action != 'off':
            refused = self._mavlink_refusal(name, 'restart MAVLink' if action == 'restart' else 'switch MAVLink on')
            if refused:
                return refused
        return self._host_call(name, 'service_set', name, action, remote=remote, armed=self._armed_any())

    def network(self) -> tuple:
        """The camera network profile in use and the state of each camera network profile."""
        return self._host_call('network', 'network')

    def network_set(self, profile: str, body, remote=None) -> tuple:
        """Brings a camera network profile {action: up|down} up or down through the core."""
        action = body.get('action') if isinstance(body, dict) else None
        if action is None and isinstance(body, dict) and isinstance(body.get('up'), bool):
            action = 'up' if body['up'] else 'down'
        if action not in ('up', 'down'):
            return 400, {'ok': False, 'message': 'network  body is not {up: true|false}. Send up or down.'}
        return self._host_call('network', 'network_set', action, profile, remote=remote, armed=self._armed_any())

    def web_apply(self, body, remote=None) -> tuple:
        """Applies the node file's web UI address and port to the web UI listener."""
        try:
            params = self._node_view()
        except Exception as e:
            return self._config_error(e)
        bind = get_path(params, 'web.bind', None)
        port = get_path(params, 'web.port', None)
        return self._host_call('web', 'web_listen_set', bind or _WEB_DEFAULTS.bind, port or _WEB_DEFAULTS.port,
                               remote=remote)

    # Per-camera files: create, delete, change model, reset, load preset.

    def _file_call(self, what: str, op: str, *args, **kwargs) -> tuple:
        """(status, reply) of a per-file operation of the core; a refusal keeps the core's text."""
        fn = getattr(self.context, op, None)
        if not callable(fn):
            return self._not_served(what)
        try:
            result = fn(*args, **kwargs)
        except Exception as e:
            text = getattr(e, 'text', '') or str(e)
            if _not_found(e):
                return 404, {'ok': False, 'message': text}
            status, plain = failure_reply(what, e)
            return status, {'ok': False, 'message': plain if _error_kind(e) == 'error' else text}
        out = dict(result) if isinstance(result, Mapping) else {}
        # The core answers whether this camera is pending a restart; the page reads every pending camera.
        if not isinstance(out.get('restart_pending'), list):
            out['restart_pending'] = self._restart_pending()
        return 200, jsonable(dict(out, ok=True))

    @staticmethod
    def _confirmed(body, what: str) -> Optional[tuple]:
        if not isinstance(body, dict):
            return 400, {'ok': False, 'message': f'{what}  body is not a JSON object. Send {{confirm: true}}.'}
        if body.get('confirm') is not True:
            return 409, {'ok': False, 'message': f'{what}  refused - confirm is false. Send confirm: true.'}
        return None

    def _unknown_model(self, what: str, profile) -> tuple:
        return 400, {'ok': False, 'message': f'{what}  model {profile!r} unknown. Choose one of '
                                             f'{model_list(self._profiles())}.'}

    def camera_create(self, body) -> tuple:
        """Creates a camera file {name, profile, ip, port?, copy_from?} from the model defaults."""
        if not isinstance(body, dict):
            return 400, {'ok': False, 'message': 'add camera  body is not a JSON object. Send {name, profile, ip}.'}
        name, profile, ip = body.get('name'), body.get('profile'), body.get('ip')
        if not isinstance(name, str) or not CAMERA_NAME_RE.match(name):
            return 400, {'ok': False, 'message': f'add camera  name {name!r} invalid. Start with a letter; use '
                                                 'letters, digits and _.'}
        if name in RESERVED_NAMES:
            return 400, {'ok': False, 'message': f'add camera  {name!r} is a reserved name'}
        if not isinstance(profile, str) or _lookup_profile(profile, self._profiles()) is None:
            return self._unknown_model('add camera', profile)
        if not _ipv4(ip):
            return 400, {'ok': False, 'message': f'add camera  address {ip!r} is not an IPv4 address. Enter an '
                                                 'address such as 192.168.144.108.'}
        port = body.get('port')
        if port is not None and not (_is_int(port) and 0 < port < 65536):
            return 400, {'ok': False, 'message': f'add camera  port {port!r} outside 1 to 65535'}
        copy_from = body.get('copy_from') or None
        values = body.get('values') if isinstance(body.get('values'), dict) else None
        # A copy takes the ROS names and published frames of its own name, so only the values given name others.
        block = {'profile': profile}
        for key, value in (values or {}).items():
            if isinstance(key, str) and key and key != 'profile' and not key.startswith('settings.') \
                    and value is not None:
                put_parts(block, tuple(key.split('.')), copy.deepcopy(value))
        clash = self._ros_name_clash(self._cameras_or_none(), name, block)
        if clash:
            return 409, {'ok': False, 'message': f'add camera  refused - {clash}'}
        status, reply = self._file_call(f'add camera {name}', 'camera_create', name, profile, ip, port,
                                        values=values, copy_from=copy_from)
        if status == 200:
            reply.setdefault('message', '')
        return status, reply

    def camera_delete(self, name: str, body) -> tuple:
        refused = self._confirmed(body, f'{name}.remove')
        if refused:
            return refused
        status, reply = self._file_call(f'{name}.remove', 'camera_delete', name)
        if status == 200:
            reply.setdefault('message', '')
        return status, reply

    def camera_model(self, name: str, body) -> tuple:
        """Change model: the camera file rebuilt from the new model's defaults, name and address kept."""
        refused = self._confirmed(body, f'{name}.model')
        if refused:
            return refused
        profile = body.get('profile')
        if not isinstance(profile, str) or _lookup_profile(profile, self._profiles()) is None:
            return self._unknown_model(f'{name}.model', profile)
        return self._rebuilt(self._file_call(f'{name}.model', 'camera_rebuild', name, profile))

    def camera_reset(self, name: str, body) -> tuple:
        """Reset to defaults: the camera file rebuilt from its model's defaults, name and address kept."""
        refused = self._confirmed(body, f'{name}.reset')
        if refused:
            return refused
        return self._rebuilt(self._file_call(f'{name}.reset', 'camera_rebuild', name, None))

    @staticmethod
    def _rebuilt(result: tuple) -> tuple:
        status, reply = result
        if status == 200:
            reply.setdefault('message', '')
        return status, reply

    def camera_preset(self, name: str, body) -> tuple:
        """Load preset: the preset written into the camera file, fitted to its model."""
        if not isinstance(body, dict) or not isinstance(body.get('preset'), str) or not body['preset']:
            return 400, {'ok': False, 'message': f'{name}.preset  body is not {{preset}}. Send the preset name.'}
        include = body.get('include_address') is True
        status, reply = self._file_call(f'{name}.preset', 'preset_apply', name, body['preset'], include)
        if status == 200:
            reply.setdefault('message', '')
        return status, reply

    # Two cameras on one address.

    def collisions(self) -> tuple:
        """Each configured camera another camera answers for, and each known camera found at a new address."""
        out, follow = [], []
        for name, h in list(self.context.cameras.items()):
            state = _state_of(h.camera) or {}
            model = getattr(effective_profile(h), 'model', '')
            profile = (getattr(h, 'cfg', None) or {}).get('profile', '')
            row = collision_row(name, state, model, profile)
            if row is not None:
                out.append(row)
            offer = follow_row(name, state, model, profile)
            if offer is not None:
                follow.append(offer)
        return 200, jsonable({'ok': True, 'collisions': out, 'follow': follow})

    def camera_follow(self, name: str, body) -> tuple:
        """Follows a known camera to the address it now answers at: its file receives the new address."""
        refused = self._confirmed(body, f'{name}.follow')
        if refused:
            return refused
        ip = body.get('ip')
        if not _ipv4(ip):
            return 400, {'ok': False, 'message': f'{name}.follow  {ip!r} is not an IPv4 address. Send the address '
                                                 'the camera answers at.'}
        holder = self._address_holder(ip, body.get('port'), name)
        if holder:
            return 409, {'ok': False, 'message': f'{name}.follow  refused - {ip} is held by {holder}. Remove or '
                                                 'move that camera first.'}
        status, reply = self._file_call(f'{name}.follow', 'camera_follow', name, ip, body.get('port'))
        if status == 200:
            reply.setdefault('message', '')
        return status, reply

    def _taken_addresses(self, skip: str = '') -> dict:
        """{(ip, port or None): name} of every camera file, else of every running camera."""
        taken: dict = {}
        listing = self._camera_files()
        if listing is not None:
            for e in listing['cameras']:
                if e['name'] != skip and isinstance(e.get('ip'), str):
                    taken[(e['ip'], e.get('port'))] = e['name']
            return taken
        params = params_block(self._saved_doc()) or {}
        for n, (ip, _) in self._listed_cameras(params).items():
            if n != skip and ip:
                taken[(ip, None)] = n
        return taken

    def _address_holder(self, ip: str, port=None, skip: str = '') -> Optional[str]:
        for (a, p), n in self._taken_addresses(skip).items():
            if a == ip and (port is None or p is None or p == port):
                return n
        return None

    def onboard_state(self) -> tuple:
        fn = getattr(self.context, 'onboard_state', None)
        if not callable(fn):
            return 200, {'ok': True, 'onboarding': None}
        status, reply = self._file_call('add camera', 'onboard_state')
        if status != 200:
            return status, reply
        record = self._record(reply)
        return 200, jsonable({'ok': True, 'onboarding': record,
                              'message': str((record or {}).get('text') or '')})

    @staticmethod
    def _record(reply) -> Optional[dict]:
        """The onboarding record of a core reply: the record itself, or the one under 'onboarding'."""
        if not isinstance(reply, Mapping):
            return None
        record = reply.get('onboarding') if 'onboarding' in reply else reply
        return dict(record) if isinstance(record, Mapping) and record.get('id') else None

    def _onboard_call(self, op: str, *args, **kwargs) -> tuple:
        """(record, None) of one step of the core's Add camera, or (None, (status, reply)) of its refusal."""
        status, reply = self._file_call('add camera', op, *args, **kwargs)
        if status != 200:
            return None, (status, reply)
        record = self._record(reply)
        if record is None:
            return None, (409, {'ok': False, 'message': 'add camera  not open. Start Add camera again.'})
        return record, None

    def _onboard_open(self) -> Optional[dict]:
        fn = getattr(self.context, 'onboard_state', None)
        try:
            record = self._record(fn()) if callable(fn) else None
        except Exception:
            return None
        return record if record and record.get('step') not in ('done', 'failed', 'cancelled') else None

    @staticmethod
    def _onboard_reply(record: dict, **extra) -> tuple:
        out = dict(extra, ok=record.get('step') != 'failed', onboarding=record, message=str(record.get('text') or ''))
        return (502 if record.get('step') == 'failed' else 200), jsonable(out)

    def onboard(self, step: str, body) -> tuple:
        """Add camera on a held or factory address: start pauses the links there and proposes a free address,
        probe reads the one camera left, commit writes the new address once, checks it and writes the camera file."""
        what = f'add camera {step}'
        if step not in ONBOARD_STEPS:
            return 404, {'ok': False, 'message': f'add camera  step {step!r} unknown. Use one of '
                                                 f'{", ".join(ONBOARD_STEPS)}.'}
        body = body if isinstance(body, dict) else {}
        if step == 'cancel':
            record = self._onboard_open()
            if record is None:
                return 200, {'ok': True, 'onboarding': None, 'message': ''}
            record, refused = self._onboard_call('onboard_cancel', record['id'])
            return refused or self._onboard_reply(record)
        ip = body.get('ip')
        if not _ipv4(ip):
            return 400, {'ok': False, 'message': f'{what}  {ip!r} is not an IPv4 address. Send the address the '
                                                 'camera answers at.'}
        profile = body.get('profile') or None
        if profile is not None and _lookup_profile(profile, self._profiles()) is None:
            return self._unknown_model(what, profile)
        if step == 'start':
            options = {'profile': profile} if profile else {}
            record, refused = self._onboard_call('onboard_start', ip, **options)
            if refused:
                return refused
            return self._onboard_reply(record, paused=record.get('paused') or [], proposed_ip=record.get('new_ip'))
        record = self._onboard_open()
        if record is None or record.get('ip') != ip:
            return 409, {'ok': False, 'message': f'{what}  refused - no Add camera open at {ip}. Start Add camera '
                                                 'again.'}
        if step == 'probe':
            record, refused = self._onboard_call('onboard_proceed', record['id'])
            if refused:
                return refused
            if record.get('step') != 'confirm':
                return 409, jsonable({'ok': False, 'onboarding': record, 'message': str(record.get('text') or '')})
            return self._onboard_reply(record, model=record.get('model'), profile=record.get('profile'))
        refused = self._confirmed(body, what)
        if refused:
            return refused
        new, move, name = body.get('new_ip'), body.get('move') or '', body.get('name') or ''
        if not _ipv4(new):
            return 400, {'ok': False, 'message': f'{what}  {new!r} is not an IPv4 address. Send the new address.'}
        if record.get('step') != 'confirm':
            return 409, {'ok': False, 'message': f'{what}  refused - camera at {ip} not read yet. Read the camera '
                                                 'first.'}
        model = record.get('model') or ''
        mode = 'move' if move else 'new'
        wanted = (mode, new, move or name or record.get('name'))
        if (record.get('mode'), record.get('new_ip'), record.get('name')) != wanted:
            # The address, the name or the camera to move changed: the core applies them at start.
            self._onboard_call('onboard_cancel', record['id'])
            options = {'mode': mode, 'new_ip': new, 'name': wanted[2]}
            if profile or record.get('profile'):
                options['profile'] = profile or record.get('profile')
            record, refused = self._onboard_call('onboard_start', ip, **options)
            if refused:
                return refused
            record, refused = self._onboard_call('onboard_proceed', record['id'])
            if refused:
                return refused
            if record.get('step') != 'confirm':
                return 409, jsonable({'ok': False, 'onboarding': record, 'message': str(record.get('text') or '')})
        record, refused = self._onboard_call('onboard_confirm', record['id'], model)
        if refused:
            return refused
        status, reply = self._onboard_reply(record, name=record.get('name'))
        if status == 200 and record.get('step') != 'done':
            return 409, dict(reply, ok=False)
        if status == 200:
            reply['restart_pending'] = self._restart_pending()
        return status, reply

    # The MAVLink router.

    def _router(self):
        """The MAVLink router the context serves; None on a bridge without one."""
        return getattr(self.context, 'router', None)

    def _router_follow(self, conf) -> None:
        """Points the router reads and writes at the router file the node file names; '' follows the running
        router."""
        router = self._router()
        if router is not None and hasattr(router, 'path_override'):
            router.path_override = conf if isinstance(conf, str) and conf else None
        with self._router_lock:
            self._router_cache = None

    def _router_switch(self, value) -> None:
        """Hands the router file to the operator, or back to the bridge, as the node file's switch says."""
        router = self._router()
        if router is not None and hasattr(router, 'manage'):
            router.manage = mavlink_router.manage_switch(value)
        with self._router_lock:
            self._router_cache = None

    def _router_node(self, router) -> None:
        """Gives the router the router file and the switch the node file sets, as the core reads them at each sync;
        a node file that cannot be read leaves both as they are."""
        try:
            node = self._node_view()
        except Exception as e:
            log.debug(f'node file  {type(e).__name__}: {e}')
            return
        if hasattr(router, 'path_override'):
            router.path_override = router_conf(node) or None
        if hasattr(router, 'manage'):
            router.manage = router_manage(node)

    def _router_present(self, state: Optional[Mapping]) -> bool:
        """router_present of a router status; without one, whether this host has a mavlink-routerd program, process or
        mavlink-router.service unit file, probed at most once per ROUTER_STATUS_S."""
        if state is not None:
            return router_present(state)
        now = time.monotonic()
        with self._router_lock:
            probe = self._router_probe
            if probe is not None and now - probe[0] < ROUTER_STATUS_S:
                return probe[1]
        found = mavlink_router.installed()
        with self._router_lock:
            self._router_probe = (now, found)
        return found

    @staticmethod
    def _router_absent(what: str) -> tuple:
        head = f'{what}  refused' if what else 'refused'
        return 409, {'ok': False, 'message': f'{head} - {ROUTER_ABSENT}. {mavlink_router.INSTALL_FIX}'}

    def _router_held(self, what: str, then: str, hand: bool = True) -> Optional[tuple]:
        """409 while no mavlink-router is installed or, with hand, while the router file is managed by hand, the
        latter's way out ending in then; None otherwise or when no router can be read on a host with mavlink-router."""
        state = self._router_state(fresh=True)
        if not self._router_present(state):
            return self._router_absent(what)
        if state is None:
            return None
        head = f'{what}  refused' if what else 'refused'
        if hand and not router_managed(state):
            return 409, {'ok': False, 'message': f'{head} - {mavlink_router.HAND_MANAGED}. Switch '
                                                 f'{mavlink_router.MANAGE_LABEL} on, then {then}.'}
        return None

    def _router_state(self, fresh: bool = False) -> Optional[dict]:
        """The router status, read at most once per ROUTER_STATUS_S after the router takes the node file's router file
        and switch; None when no router can be read."""
        now = time.monotonic()
        with self._router_lock:
            cached = self._router_cache
            if not fresh and cached is not None and now - cached[0] < ROUTER_STATUS_S:
                return cached[1]
        router = self._router()
        # Read outside the lock: the node file comes over the control socket, which can stall while the core restarts.
        if router is not None:
            self._router_node(router)
        with self._router_lock:
            state = None
            if router is not None:
                try:
                    raw = router.status()
                    state = dict(raw) if isinstance(raw, Mapping) else None
                except Exception as e:
                    log.warning(f'router  {type(e).__name__}: {e}')
            self._router_cache = (now, state)
            return state

    def _router_file_running(self) -> Optional[str]:
        """The file of the running router; None while none runs or none can be read."""
        state = self._router_state(fresh=True) or {}
        return state.get('detected_path') or None

    def _router_reply(self, state: Optional[dict]) -> tuple:
        if state is None:
            return self._not_served('router')
        running = bool(state.get('running'))
        linked = {mavlink_router.block_name(b.get('ip'), b.get('port') or 0) for b in self._cameras_or_none().values()
                  if mavlink_linked(b)}
        out = dict(state, running=running, installed=router_present(state), text=router_text(state),
                   manage=router_managed(state), warning=router_warning(state, linked))
        out.setdefault('restart_notice', mavlink_router.RESTART_NOTICE)
        return 200, jsonable({'ok': True, 'router': out})

    def _router_call(self, what: str, op: str, *args) -> tuple:
        """(True, result) or (False, (status, reply)) of one router operation."""
        router = self._router()
        if router is None or not callable(getattr(router, op, None)):
            return False, self._not_served(what)
        try:
            return True, getattr(router, op)(*args)
        except Exception as e:
            status, text = failure_reply(what, e)
            return False, (status, {'ok': False, 'message': text})
        finally:
            with self._router_lock:
                self._router_cache = None

    def router_status(self) -> tuple:
        state = self._router_state(fresh=True)
        if not self._router_present(state):
            return self._router_absent('router')
        return self._router_reply(state)

    def router_file(self) -> tuple:
        held = self._router_held('router', 'read the router file')
        if held:
            return held
        ok, out = self._router_call('router', 'read')
        if not ok:
            return out
        state = self._router_state(fresh=True) or {}
        return 200, jsonable({'ok': True, 'text': str(out or ''), 'path': state.get('path')})

    def router_save(self, body) -> tuple:
        """Writes the router file whole {text, confirm} after a parse check; the previous file is kept as .bak. The
        router reads the file at its next start."""
        refused = self._router_held('router', 'save the router file') or self._confirmed(body, 'router')
        if refused:
            return refused
        if not isinstance(body.get('text'), str):
            return 400, {'ok': False, 'message': 'router  body is not {text}. Send the whole file.'}
        if len(body['text'].encode('utf-8')) > ROUTER_TEXT_MAX:
            return 413, {'ok': False, 'message': f'router  file over {ROUTER_TEXT_MAX} bytes. Shorten it.'}
        before = self._router_text()
        ok, out = self._router_call('router', 'save', body['text'])
        if not ok:
            return out
        return self._router_written(out, 'saved', before)

    def router_restore(self, body) -> tuple:
        """Unlinks the MAVLink camera, writes back the router file as it was before the bridge first wrote it
        {confirm}, then restarts each unlinked camera. The router reads the file at its next start."""
        refused = (self._router_held('router', 'restore the router file')
                   or self._confirmed(body, 'router'))
        if refused:
            return refused
        # A refused router file leaves every camera linked.
        named = getattr(self._router(), 'refusal', None)
        line = named() if callable(named) else None
        if line:
            return 409, {'ok': False, 'message': str(line)}
        moved = []
        if callable(getattr(self.context, 'camera_write', None)):
            with self._save_lock:
                try:
                    cameras = self._fleet_cameras()
                except Exception as e:
                    return self._config_error(e)
                for name in [n for n, b in cameras.items() if mavlink_linked(b)]:
                    try:
                        self.context.camera_write(name, {config_store.MAVLINK_LINK_KEY: False})
                    except Exception as e:
                        return self._write_failed(e, camera=name, path=config_store.MAVLINK_LINK_KEY)
                    moved.append(name)
        before = self._router_text()
        ok, out = self._router_call('router', 'restore')
        if not ok:
            return out
        status, reply = self._router_written(out, 'restored', before)
        notes = self._restart_each(moved)
        if moved:
            reply = dict(reply, message='. '.join(m for m in [reply['message']] + notes if m))
        return status, reply

    def _restart_each(self, names: list) -> list:
        """The failure line of each running camera of names that does not restart."""
        notes = []
        for name in names:
            if self._handle(name) is None:
                continue
            status, reply = self.restart_camera(name, {})
            if status != 200:
                notes.append(str(reply.get('message') or f'{name}  not restarted. Restart {name} to apply.'))
        return notes

    def _router_text(self) -> Optional[str]:
        """The router file text; None when it cannot be read."""
        ok, out = self._router_call('router', 'read')
        return str(out or '') if ok else None

    def _router_written(self, out, done: str, before: Optional[str]) -> tuple:
        """The reply of a router file write: the line names the file and when the router reads it; before is the text
        the write replaced."""
        out = dict(out) if isinstance(out, Mapping) else {'path': str(out or '')}
        where = out.get('path') or 'file'
        if before is not None and before == self._router_text():
            return 200, jsonable(dict(out, ok=True, message=f'router  {where} unchanged'))
        line = f'router  {where} {done}, read at the next mavlink-router start'
        log.info(line)
        return 200, jsonable(dict(out, ok=True, message=line))

    def _mavlink_refusal(self, what: str, then: str = 'switch MAVLink on') -> Optional[tuple]:
        """409 while no MAVLink router is installed or none runs, the latter's way out ending in then; None while one
        runs or none can be read on a host with mavlink-router."""
        state = self._router_state()
        if not self._router_present(state):
            return self._router_absent(what)
        text = router_text(state) if state is not None else ''
        if text:
            return 409, {'ok': False, 'message': f'{what}  refused - MAVLink router not running. Start '
                                                 f'mavlink-router, then {then}.'}
        return None

    # The camera linked to MAVLink, one at a time, set on the Node tab.

    def mavlink_link(self) -> tuple:
        """GET /api/mavlink: the link reply, 409 while no mavlink-router is installed."""
        if not self._router_present(self._router_state()):
            return self._router_absent('mavlink')
        return self._link_reply()

    def _link_reply(self, message: str = '') -> tuple:
        """The linked camera or None, the cameras to select from, the listening port and component ids of every
        camera, the values each takes, and whether the bridge manages the router file."""
        try:
            cameras = self._fleet_cameras()
        except Exception as e:
            return self._config_error(e)
        linked = next((n for n, b in cameras.items() if mavlink_linked(b)), None)
        state = self._router_state()
        manage = router_managed(state) if state is not None else True
        routes = {n: route_values(b) for n, b in cameras.items()}
        link = None
        if linked is not None:
            link = {'address': mavlink_router.LISTEN_ADDRESS, 'port': routes[linked]['port'],
                    'camera_component_id': routes[linked]['camera_component_id'],
                    'gimbal_component_id': routes[linked]['gimbal_component_id'],
                    'port_range': list(mavlink_router.LISTEN_PORT_RANGE),
                    'port_example': EXAMPLES['mavlink.endpoint.port'],
                    'camera_component_ids': list(CAMERA_COMPONENT_IDS),
                    'gimbal_component_ids': list(GIMBAL_COMPONENT_IDS),
                    'manage': manage}
        why = router_text(state) if state is not None else ''
        text = message or (f'mavlink  {linked} linked' if linked else 'mavlink  no camera linked')
        return 200, jsonable({'ok': True, 'camera': linked, 'cameras': self._node_cameras(), 'link': link,
                              'routes': routes, 'address': mavlink_router.LISTEN_ADDRESS,
                              'port_range': list(mavlink_router.LISTEN_PORT_RANGE),
                              'port_example': EXAMPLES['mavlink.endpoint.port'],
                              'camera_component_ids': list(CAMERA_COMPONENT_IDS),
                              'gimbal_component_ids': list(GIMBAL_COMPONENT_IDS), 'manage': manage,
                              'held': why if why == ROUTER_NONE else '', 'absent': why if why == ROUTER_ABSENT else '',
                              'message': text})

    def put_mavlink_link(self, body) -> tuple:
        """Links camera {camera} to MAVLink and unlinks every other; null links none. Each camera whose link changes
        restarts to apply it."""
        want = body.get('camera') if isinstance(body, dict) else None
        if not isinstance(body, dict) or 'camera' not in body or not (want is None or isinstance(want, str)) \
                or set(body) - {'camera', 'confirm'}:
            return 400, {'ok': False, 'message': 'mavlink  body is not {camera}. Send a camera name or null.'}
        want = want or None
        if not callable(getattr(self.context, 'camera_write', None)):
            return self._not_served('mavlink')
        with self._save_lock:
            try:
                cameras = self._fleet_cameras()
            except Exception as e:
                return self._config_error(e)
            if want is not None and want not in cameras:
                return 404, {'ok': False, 'message': f'mavlink  {want} not configured. Select a camera the list shows.'}
            on = {n: mavlink_linked(b) for n, b in cameras.items()}
            if want is not None and not on[want]:
                refused = self._mavlink_refusal(f'{want}.mavlink')
            else:
                # Without mavlink-router the Camera list is locked whole: None and the linked camera too.
                refused = self._router_held('mavlink', 'select Camera', hand=False)
            if refused:
                return refused
            writes = _link_writes(cameras, want)
            for name, value in writes:
                try:
                    self.context.camera_write(name, {config_store.MAVLINK_LINK_KEY: value})
                except Exception as e:
                    return self._write_failed(e, camera=name, path=config_store.MAVLINK_LINK_KEY)
        moved = [n for n, value in writes if on[n] != value]
        notes = self._restart_each(moved)
        text = f'mavlink  {want} linked' if want else 'mavlink  no camera linked'
        if moved and not notes:
            text += f', {" and ".join(moved)} restarted'
        status, reply = self._link_reply('. '.join([text] + notes))
        return status, dict(reply, restart_pending=self._restart_pending())

    def _route_refusal(self, block, name: str, path: str, value, previous, linked: bool,
                       router_file: Callable[[], Optional[str]], feed: range) -> Optional[tuple]:
        """(condition, way out) of a listening port or component id of camera name beyond the checks of every camera
        key; the router file and the host are checked for the camera linked after the change only. router_file gives
        the text of the router file the bridge manages after the change, None for none; feed is the relay feed
        ports."""
        for key, ids, kind in (('mavlink.camera_component_id', CAMERA_COMPONENT_IDS, 'camera'),
                               ('mavlink.gimbal_component_id', GIMBAL_COMPONENT_IDS, 'gimbal')):
            if path == key and not (_is_int(value) and value in ids):
                return f'{value!r} is not a {kind} component id', f'Choose {values_text(ids)}'
        if path != 'mavlink.endpoint.port':
            return None
        why = mavlink_router.listen_port_refusal(value, feed)
        if why:
            return f'{value} {why}', ''
        if not linked or value == previous:
            return None
        text = router_file()
        if text is not None:
            own = mavlink_router.block_name(block.get('ip'), block.get('port') or 0)
            held = mavlink_router.reserved_ports(text) | {
                p for n, p in mavlink_router.managed_blocks(text).items() if n != own}
            if value in held:
                return f'{value} already used in the router file', ''
        if not udp_port_free(value):
            return f'{CAMERA_LABELS[path]} {value} in use on this host', ''
        return None

    def _router_file_after(self, plan) -> Optional[str]:
        """The text of the router file the bridge manages once the apply is in; None while the file is managed by
        hand, no router of the bridge runs, or the file cannot be read."""
        state = self._router_state(fresh=True) or {}
        router = self._router()
        if not plan.manage or router is None or not own_router_running(state):
            return None
        try:
            if ROUTER_CONF_KEY not in plan.node and router_managed(state):
                return router.read()
            # The apply hands the file to the bridge or names another one: read the file it leaves in use.
            if ROUTER_CONF_KEY in plan.node:
                named = plan.node[ROUTER_CONF_KEY]
            else:
                named = getattr(router, 'path_override', None)
            path = named or state.get('detected_path')
            if not path or (named and router.refusal(None, named)):
                return None
            return router.read(path)
        except Exception as e:
            log.debug(f'router  {type(e).__name__}: {e}')
            return None

    # POST /api/apply: changed settings checked together against the values in force, then written, each reload once.

    def apply(self, body, remote=None, host: str = '', page: str = '') -> tuple:
        """The plan of {node, services, link, cameras, base}, or with confirm true its writes: camera-written keys,
        the node file, the camera files, the router keys, camera restarts, adapter switches and restarts, the web
        page. host and page are the address and path the page was opened at."""
        draft = ApplyDraft.parse(body)
        if draft is None:
            return 400, {'ok': False, 'message': APPLY_BODY}
        if not all(callable(getattr(self.context, op, None)) for op in ('camera_write', 'node_write')):
            return self._not_served('apply')
        with self._save_lock:
            status, reply = self._apply_checked(draft, remote, host, page)
        if draft.confirm:
            source = f', from {remote}' if remote else ''
            if reply.get('ok'):
                log.info(f'apply  {_count(len(reply.get("applied") or []), "change")} applied{source}')
            else:
                log.warning(f'{reply.get("message")}{source}')
        return status, reply

    def _apply_checked(self, draft: 'ApplyDraft', remote, host: str, page: str) -> tuple:
        """The reply of an apply under the save lock: a refusal, the plan, or with confirm true the result of its
        writes."""
        try:
            st = self._apply_state()
        except Exception as e:
            return self._config_error(e)
        conflicts = self._apply_conflicts(draft, st)
        if conflicts:
            return 409, jsonable({'ok': False, 'conflicts': conflicts,
                                  'message': f'apply  refused - {_count(len(conflicts), "setting")} changed '
                                             'elsewhere. Check them, then apply.'})
        try:
            plan = self._apply_plan(draft, st)
        except Exception as e:
            return self._schema_error(e)
        if plan.errors:
            return 422, jsonable({'ok': False, 'errors': plan.errors,
                                  'message': f'apply  refused - {_count(len(plan.errors), "refused value")}. '
                                             'Correct them, then apply.'})
        if not draft.confirm:
            return 200, jsonable({'ok': True, 'plan': {'changes': plan.changes, 'effects': plan.effects,
                                                       'confirm': plan.confirm_text()},
                                  'message': f'apply  {_count(len(plan.changes), "change")}'})
        return self._apply_run(plan, st, remote, host, page)

    def _services_on(self) -> dict:
        """{ros, mavlink: on} of each adapter service the bridge reports."""
        facts = getattr(self.context, 'node_facts', None)
        try:
            got = facts() if callable(facts) else {}
        except Exception:
            got = {}
        units = _service_units(got)
        out = {}
        for name in ADAPTERS:
            unit = units.get(name)
            if isinstance(unit, Mapping) and isinstance(unit.get('on'), bool):
                out[name] = unit['on']
        return out

    def _apply_state(self):
        cameras = self._fleet_cameras()
        return ApplyState(node=self._node_view(), cameras=cameras, services=self._services_on(),
                          linked=next((n for n, b in cameras.items() if mavlink_linked(b)), None))

    def _in_force(self, name: str, block, path: str):
        """The value in force of a camera path as the pages show it."""
        if path == 'name':
            return name
        if path in ROUTE_PATHS:
            route = route_values(block)
            return route[ROUTE_FIELDS[path]]
        if path == 'ros.names':
            return normal_names(get_path(block, path, None) or {})
        if path == 'ros.off':
            return ros_naming.normal_off(get_path(block, path, None) or [])
        return get_parts(block, camera_parts(block, path), None)

    def _apply_conflicts(self, draft: 'ApplyDraft', st: 'ApplyState') -> list:
        """The changed settings whose value in force differs from the base the page sent, with that value."""
        out = []
        for path in draft.node:
            now = get_path(st.node, path, None)
            if not _same_value(now, draft.base['node'].get(path)):
                out.append({'scope': 'node', 'path': path, 'value': now})
        for name in draft.services:
            now = st.services.get(name)
            if now is not None and now is not draft.base['services'].get(name):
                out.append({'scope': 'service', 'path': name, 'value': now})
        if draft.link_changed and st.linked != draft.base['link']:
            out.append({'scope': 'link', 'path': 'camera', 'value': st.linked})
        for cam, values in draft.cameras.items():
            block = st.cameras.get(cam)
            for path in values:
                if path == 'gateway':
                    continue
                now = None if block is None else self._in_force(cam, block, path)
                base = draft.base['cameras'][cam][path]
                if path == 'ros.names':
                    base = normal_names(base or {})
                elif path == 'ros.off':
                    base = ros_naming.normal_off(base or [])
                if block is None or not _same_value(now, base):
                    out.append({'scope': 'camera', 'camera': cam, 'path': path, 'value': now})
        return out

    def _camera_title(self, name: str, block=None) -> str:
        pname = (block or {}).get('profile') if isinstance(block, Mapping) else None
        profile = _lookup_profile(pname, self._profiles()) if pname else None
        return camera_label(name, model_label(profile) if profile is not None else '', pname or '')

    def _apply_plan(self, draft: 'ApplyDraft', st: 'ApplyState') -> 'ApplyPlan':
        plan = ApplyPlan()
        self._plan_node(draft, st, plan)
        self._plan_services(draft, st, plan)
        self._plan_link(draft, st, plan)
        self._plan_cameras(draft, st, plan)
        self._plan_adapters(st, plan)
        self._plan_effects(st, plan)
        return plan

    def _plan_node(self, draft, st, plan) -> None:
        specs = {k['path']: k for k in self._node_keys()}
        after = copy.deepcopy(st.node)
        for path, value in draft.node.items():
            spec = specs.get(path)
            if spec is None or (spec.get('hidden') and path not in (ROUTER_CONF_KEY, ROUTER_MANAGE_KEY)):
                plan.refuse('node', path, 'refused - no such node field')
                continue
            # JSON.parse in the browser turns 5.0 into 5; saved as an int it declares an INTEGER ROS parameter.
            if spec.get('type') == 'float' and _is_int(value):
                value = float(value)
            if value is not None and _same_value(value, get_path(st.node, path, None)):
                continue
            if path in (ROUTER_CONF_KEY, ROUTER_MANAGE_KEY):
                held = self._router_held('', 'apply', hand=path == ROUTER_CONF_KEY)
                if held:
                    plan.refuse('node', path, held[1]['message'])
                    continue
            running = self._router_file_running() if path == ROUTER_CONF_KEY else None
            refusal = _node_key_refusal(path, value, running) or node_value_refusal(spec, value)
            if refusal is None and path == 'recording.folder' and value is not None:
                busy = self._host_recording()
                if busy:
                    refusal = (f'{busy} records to System storage', 'Stop recording, then apply')
            if refusal is not None:
                plan.refuse('node', path, refusal_text(refusal))
                continue
            if value is not None:
                put_parts(after, tuple(path.split('.')), copy.deepcopy(value))
            plan.node[path] = value
            label = ROUTER_KEY_LABELS.get(path) or NODE_LABELS.get(path) or _fallback_label(path)
            plan.change('node', path, label, get_path(st.node, path, None), value)
        fresh = _fresh_errors(node_errors(st.node), node_errors(after))
        for e in fresh:
            path = e['path'] if e['path'] in plan.node else next(iter(plan.node), '')
            plan.refuse('node', path, refusal_text(_condition_of(e['message'])))

    def _host_recording(self) -> str:
        """The first camera recording to System storage, '' when none does."""
        for name, h in list((getattr(self.context, 'cameras', None) or {}).items()):
            targets = (_state_of(getattr(h, 'camera', None)) or {}).get('recording_targets') or {}
            if isinstance(targets, Mapping) and targets.get('host') == TARGET_ON:
                return name
        return ''

    def _plan_services(self, draft, st, plan) -> None:
        for name, on in draft.services.items():
            now = st.services.get(name)
            if now is on:
                continue
            if not on and self._armed_any():
                plan.refuse('service', name, 'refused - vehicle armed. Disarm, then apply.')
                continue
            if name == 'mavlink' and on:
                refused = self._mavlink_refusal('', 'apply')
                if refused:
                    plan.refuse('service', name, without_subject(refused[1]['message']))
                    continue
            plan.services[name] = on
            plan.change('service', name, SERVICE_LABELS[name], now, on)

    def _plan_link(self, draft, st, plan) -> None:
        if not draft.link_changed or draft.link == st.linked:
            return
        want = draft.link
        if want is not None and want not in st.cameras:
            plan.refuse('link', 'camera', f'refused - {want} not configured. Select a camera the list shows.')
            return
        if want is not None and not mavlink_linked(st.cameras[want]):
            refused = self._mavlink_refusal('', 'apply')
        else:
            # Without mavlink-router the Camera list is locked whole: None and the linked camera too.
            refused = self._router_held('', 'apply', hand=False)
        if refused:
            plan.refuse('link', 'camera', without_subject(refused[1]['message']))
            return
        plan.link = (want,)
        plan.link_writes = _link_writes(st.cameras, want)
        plan.change('link', 'camera', LINK_LABEL, st.linked, want)

    def _plan_cameras(self, draft, st, plan) -> None:
        from . import camera as camera_mod
        profiles = self._profiles()
        specs = self._camera_specs()
        after_all = {n: copy.deepcopy(b) for n, b in st.cameras.items()}
        finals = {n: n for n in st.cameras}
        for name, value in plan.link_writes:
            put_parts(after_all[name], tuple(config_store.MAVLINK_LINK_KEY.split('.')), value)
        linked_after = plan.link[0] if plan.link else st.linked
        manage = router_managed(self._router_state() or {}) if self._router() is not None else True
        # The router file checks and the router line follow Manage router file as the apply leaves it.
        if ROUTER_MANAGE_KEY in plan.node:
            manage = mavlink_router.manage_switch(plan.node[ROUTER_MANAGE_KEY])
        plan.manage = manage
        for cam, values in draft.cameras.items():
            block = st.cameras[cam]
            after = after_all[cam]
            h = self._handle(cam)
            profile = effective_profile(h) if h is not None else _lookup_profile(block.get('profile'), profiles)
            caps = _capabilities(profile) if profile is not None else {}
            mounts = tuple(camera_mod.mount_choices(profile)) if profile is not None else ()
            alone = profile is not None and angle_alone(profile)
            through = {'ip': bool(caps.get('can_change_address')), 'gateway': bool(caps.get('can_change_address')),
                       'gimbal.mount': bool(mounts), 'ai.install_angle_deg': 'nose' in mounts or alone}
            title = self._camera_title(cam, block)
            for path, value in values.items():
                previous = self._in_force(cam, block, path) if path != 'gateway' else None
                if alone and path == 'ai.install_angle_deg':
                    # The camera's own angle: the file's or the default shown is a change while it reports none.
                    previous = _reported_angle(h)
                # A value equal to the one in force is no change: nothing writes or restarts for it.
                if path != 'gateway' and _same_value(normal_value(path, value), previous):
                    continue
                why = self._camera_value_refusal(cam, path, value, specs, through, profile, h)
                if why:
                    plan.refuse('camera', path, why, cam)
                    continue
                if path == 'gateway' or (path == 'ip' and through['ip']):
                    plan.network.setdefault(cam, {'ip': block.get('ip')})[path] = value
                    if path == 'ip':
                        after['ip'] = value
                    plan.change('camera', path, f'{title} {NETWORK_LABELS[path]}', previous, value, cam)
                    continue
                if path in ('gimbal.mount', 'ai.install_angle_deg') and through[path]:
                    if alone and path == 'ai.install_angle_deg':
                        plan.angle[cam] = value
                    elif path == 'gimbal.mount':
                        plan.mount.setdefault(cam, {})['mode'] = value
                    else:
                        plan.mount.setdefault(cam, {}).update(mode='nose', install_angle_deg=value)
                    put_parts(after, tuple(path.split('.')), value)
                    plan.change('camera', path, f'{title} {camera_key_label(path)}', previous, value, cam)
                    continue
                spec = specs.get(_spec_path(path)) or {}
                if _is_int(value) and (spec.get('type') == 'float' or isinstance(previous, float)):
                    value = float(value)
                value = normal_value(path, value)
                if path == 'name':
                    finals[cam] = value
                    plan.renamed[cam] = value
                else:
                    if value is None:
                        _pop_parts_of(after, path)
                    else:
                        put_parts(after, camera_parts(after, path), copy.deepcopy(value))
                plan.files.setdefault(cam, {})[path] = value
                if path == 'ros.names':
                    for key in sorted(set(previous or {}) | set(value or {})):
                        was, to = (previous or {}).get(key), (value or {}).get(key)
                        if was != to:
                            plan.change('camera', f'ros.names.{key}', f'{title} {key} name', was, to, cam)
                elif path == 'ros.off':
                    was, to = set(previous if isinstance(previous, list) else ()), set(value or ())
                    for entry in sorted(was ^ to):
                        plan.change('camera', 'ros.off', f'{title} {entry}', 'off' if entry in was else 'on',
                                    'off' if entry in to else 'on', cam)
                else:
                    plan.change('camera', path, f'{title} {camera_key_label(path) if path != "name" else "Name"}',
                                previous, value, cam)
        for cam, body in plan.mount.items():
            if 'install_angle_deg' in body and body.get('mode') != 'nose':
                plan.refuse('camera', 'ai.install_angle_deg',
                            'refused - Install angle applies to Nose only. Choose Nose.', cam)
        self._plan_fleet(st, plan, after_all, finals, profiles)
        router_file = functools.lru_cache(maxsize=1)(functools.partial(self._router_file_after, plan))
        feed = mavlink_router.relay_feed_ports(len(after_all))
        for cam, values in plan.files.items():
            routes = [p for p in values if p in ROUTE_PATHS]
            # The linked camera's port and ids lock with the Camera list.
            held = self._mavlink_refusal('', 'apply') if routes and cam == linked_after else None
            for path in routes:
                if held:
                    plan.refuse('camera', path, without_subject(held[1]['message']), cam)
                    continue
                refusal = self._route_refusal(after_all[cam], cam, path, values[path], self._in_force(
                    cam, st.cameras[cam], path), cam == linked_after, router_file, feed)
                if refusal:
                    plan.refuse('camera', path, refusal_text(refusal), cam)
        plan.linked_after = linked_after
        waiting = self._restart_waiting(plan)
        for cam in dict.fromkeys(list(draft.cameras) + [n for n, _ in plan.link_writes]):
            kind = 'camera' if cam in waiting else self._reload_kind(cam, plan)
            plan.kinds[cam] = kind
            h = self._handle(cam)
            if kind == 'camera' and h is not None and _recording_now(h):
                plan.refuse('camera', '', f'refused - {cam} recording. Stop recording, then apply.', cam)
            elif cam in waiting and not any(e.get('camera') == cam for e in plan.errors):
                self._refuse_unstartable(plan, cam, after_all, finals, profiles)

    def _restart_waiting(self, plan) -> set:
        """The running cameras with a change in the plan that wait on Restart <camera> to apply for a change made
        outside Apply; their Apply restarts them. A camera an Add camera flow holds paused is none of them."""
        changed = {c['camera'] for c in plan.changes if c.get('camera') is not None}
        pending = [n for n in self._restart_pending() if n in changed and self._handle(n) is not None]
        if not pending:
            return set()
        held = set((self._onboard_open() or {}).get('paused') or ())
        return {n for n in pending if n not in held}

    def _refuse_unstartable(self, plan, cam: str, after_all: dict, finals: dict, profiles: Mapping) -> None:
        """Refuses the apply of a camera whose restart would be refused for errors its file keeps after the apply."""
        final = finals[cam]
        after = {finals[n]: b for n, b in after_all.items()}
        errors = [e for e in camera_errors(final, after[final], profiles) + fleet_errors(after, profiles)
                  if e['path'] == final or e['path'].startswith(final + '.')]
        if not errors:
            return
        rests = [e['path'][len(final) + 1:] for e in errors]
        fields = dict.fromkeys(f'{r[len("ros.names."):]} name' if r.startswith('ros.names.') else camera_key_label(r)
                               for r in rests if r)
        plan.refuse('camera', '', f'refused - {errors_text(len(errors))} in its file'
                                  f'{": " + ", ".join(fields) if fields else ""}. Fix them, then apply.', cam)

    def _camera_value_refusal(self, cam, path, value, specs, through, profile, h) -> str:
        """The FieldError message of one camera value, '' when the value passes the checks of its key alone."""
        if path == 'gateway':
            if not through['gateway']:
                return 'refused - no gateway on this model. Leave Gateway unchanged.'
            if value not in (None, '') and not (isinstance(value, str) and _ipv4(value.strip())):
                return f'refused - {value!r} is not an IPv4 address. Enter an address such as 192.168.144.1.'
            return self._camera_link_refusal(cam, h)
        if not CAMERA_KEY_RE.match(path):
            return 'refused - no such camera field'
        if path == 'profile':
            return 'refused - the model changes as a whole. Use Camera model.'
        if path == config_store.MAVLINK_LINK_KEY:
            return 'refused - a MAVLink link key. Use Camera in the MAVLink section.'
        if path.startswith('settings.') or path == 'identity' or path.startswith('identity.'):
            return 'refused - not a setting of the configuration page. Set it where the page shows it.'
        if path == 'name':
            if not isinstance(value, str) or not CAMERA_NAME_RE.match(value):
                return f'refused - name {value!r} invalid. Start with a letter; use letters, digits and _.'
            if value in RESERVED_NAMES:
                return f'refused - {value!r} is a reserved name'
            return ''
        if path == 'ip' and through['ip']:
            if not (isinstance(value, str) and _ipv4(value.strip())):
                return f'refused - {value!r} is not an IPv4 address. Enter an address such as 192.168.144.108.'
            return self._camera_link_refusal(cam, h)
        if path in ('gimbal.mount', 'ai.install_angle_deg') and through[path]:
            if path == 'gimbal.mount':
                why = mount_error(value, profile)
                if why:
                    return f'refused - {why.rstrip(".")}.' if '. ' in why else f'refused - {why}. Choose a mount.'
            else:
                refusal = node_value_refusal(specs.get(path) or {}, value) or angle_fraction_refusal(value)
                if refusal or value is None:
                    return refusal_text(refusal or (f'{value!r} not a number', ''))
            return self._camera_link_refusal(cam, h)
        spec = specs.get(_spec_path(path))
        if spec is None:
            return 'refused - no such camera field'
        refusal = node_value_refusal(spec, value)
        return refusal_text(refusal) if refusal else ''

    @staticmethod
    def _camera_link_refusal(cam: str, h) -> str:
        """The refusal of a value the camera writes itself while its link is down, '' while it answers."""
        state = _state_of(getattr(h, 'camera', None)) if h is not None else None
        if not (state or {}).get('connected'):
            return f'refused - {cam} not answering. Check the camera link, then apply.'
        return ''

    def _plan_fleet(self, st, plan, after_all: dict, finals: dict, profiles: Mapping) -> None:
        """Refuses what the camera changes add to any camera's errors or to what the cameras share."""
        seen: dict = {}
        for old, new in finals.items():
            other = seen.setdefault(str(new).casefold(), old)
            if other != old:
                plan.refuse('camera', 'name', f'refused - name {new} also given to {other}', old)
        # A camera file is renamed only to a name no file holds; two cameras that swap names cannot be written.
        for old, new in plan.renamed.items():
            if plan.renamed.get(new) == old:
                plan.refuse('camera', 'name', f'refused - {new} takes the name {old} in the same apply. Rename one '
                                              'camera, apply, then rename the other.', old)
        if any(e['scope'] == 'camera' and e['path'] == 'name' for e in plan.errors):
            return
        changed = set(plan.files) | set(plan.network) | set(plan.mount) | set(plan.angle) | \
            {n for n, _ in plan.link_writes}
        if not changed:
            return
        to_final = {f'{old}.': f'{new}.' for old, new in finals.items()}

        def renamed(errors: list) -> list:
            out = []
            for e in errors:
                head = e['path'].split('.', 1)[0] + '.'
                out.append({'path': to_final.get(head, head) + e['path'][len(head):] if head in to_final
                            else e['path'], 'message': e['message']})
            return out
        before = renamed([e for n in changed for e in camera_errors(n, st.cameras[n], profiles)] +
                         fleet_errors(st.cameras, profiles))
        after = {finals[n]: b for n, b in after_all.items()}
        now = ([e for n in changed for e in camera_errors(finals[n], after[finals[n]], profiles)] +
               fleet_errors(after, profiles))
        by_final = {new: old for old, new in finals.items()}
        # A new name brings the default ROS names and frames of that name.
        renames = {old: self._ros_name_clash(after, new, after[new], old) for old, new in plan.renamed.items()}

        def switched(rest: str) -> Optional[tuple]:
            """(camera, switch path, message) of a changed camera whose switch brings a namespace or name clash it did not
            have, worded from that camera; None for none."""
            if rest != 'ros.namespace' and not rest.startswith('ros.names.'):
                return None
            for c, values in plan.files.items():
                key = next((p for p in values if HOLD_SWITCH_RE.match(p)), None)
                if key is None:
                    continue
                was = set(_ros_clashes_last(st.cameras, c, st.cameras[c], profiles))
                fresh = [m for m in _ros_clashes_last(after, finals[c], after[finals[c]], profiles) if m not in was]
                if fresh:
                    return c, key, fresh[0]
            return None
        for e in _fresh_errors(before, now):
            head, _, rest = e['path'].partition('.')
            cam = by_final.get(head, head)
            path = _changed_path(rest, plan.files.get(cam, {}))
            renamed = next((old for old, clash in renames.items() if clash), None) if path is None else None
            if renamed is not None:
                plan.refuse('camera', 'name', f'refused - {renames[renamed]}', renamed)
                continue
            if path is None:
                # A clash lands on the later camera in order; the camera that changed takes it.
                cam, path = next(((c, p) for c in changed for p in [_changed_path(rest, plan.files.get(c, {}))]
                                  if p is not None), (cam, None))
            if path is None:
                hit = switched(rest)
                if hit is not None:
                    # A switch turned on makes its camera hold its names: that camera takes the clash, on the switch.
                    plan.refuse('camera', hit[1], refusal_text(_condition_of(hit[2])), hit[0])
                    continue
                path = ''
            plan.refuse('camera', path, refusal_text(_condition_of(e['message'])), cam)

    def _reload_kind(self, cam: str, plan) -> str:
        """camera when the camera restarts, ros_camera when only its ROS surfaces rebuild, else ''."""
        if cam in plan.renamed or any(n == cam for n, _ in plan.link_writes):
            return 'camera'
        paths = list(plan.files.get(cam, {}))
        if any(not (applies_live(p) or follows_running(p)) for p in paths):
            return 'camera'
        if any(headless_ros_key(p) for p in paths):
            return 'ros_camera'
        return ''

    def _plan_adapters(self, st, plan) -> None:
        for unit in ADAPTERS:
            if unit in plan.services:
                plan.adapters.append((unit, 'on' if plan.services[unit] else 'off'))
                continue
            keys = [p for p in plan.node if node_unit(p) == unit]
            if keys and st.services.get(unit):
                if self._armed_any():
                    plan.refuse('node', keys[0], 'refused - vehicle armed. Disarm, then apply.')
                    continue
                plan.adapters.append((unit, 'restart'))
        units = {node_unit(p) for p in plan.node}
        plan.web = 'move' if 'listen' in units else ('restart' if 'web' in units else None)
        plan.bridge = 'bridge' in units

    def _plan_effects(self, st, plan) -> None:
        if plan.errors:
            return
        say = plan.effect
        titles = {n: self._camera_title(n, b) for n, b in st.cameras.items()}
        for cam in plan.network:
            say('address', f'{titles[cam]} link, video and preview move to the new address.', cam)
        for cam, body in plan.mount.items():
            h = self._handle(cam)
            profile = effective_profile(h) if h is not None else None
            restarts = mount_restarts_camera(h, profile) if h is not None and profile is not None else False
            say('mount', f'{titles[cam]} mount changes. {MOUNT_CONFIRM_BODY}' +
                (f' {MOUNT_RESTART_LINE}' if restarts else ''), cam)
        for cam, kind in plan.kinds.items():
            if kind == 'camera' and not any(n == cam for n, _ in plan.link_writes):
                new = plan.renamed.get(cam)
                say('camera', f'{titles[cam]} restarts as {new}: video and control drop.' if new
                    else f'{titles[cam]} restarts: video and control drop.', cam)
            elif kind == 'ros_camera' and st.services.get('ros') is not False and \
                    config_store.switch_on(get_path(st.cameras.get(cam) or {}, 'ros.enabled', None)):
                switched_off = not config_store.switch_on(plan.files.get(cam, {}).get('ros.enabled'))
                say('ros_camera', f'{titles[cam]} ROS topics, services and images ' +
                    ('stop.' if switched_off else 'drop briefly.'), cam)
        if plan.link:
            want, was = plan.link[0], st.linked
            moved = [titles[n] for n in (was, want) if n]
            if want:
                say('link', f'{" and ".join(moved)} {"restart" if len(moved) > 1 else "restarts"}: video and '
                    'autopilot link drop.', want)
            else:
                say('link', f'{titles[was]} restarts: autopilot loses its camera and gimbal.', was)
        linked = plan.linked_after
        files = plan.files.get(linked, {}) if linked else {}
        port = files.get('mavlink.endpoint.port')
        state = self._router_state() or {}
        handed = ROUTER_MANAGE_KEY in plan.node and plan.manage and not router_managed(state)
        router_moves = bool(plan.link) or (linked and ({'ip', 'port', 'mavlink.endpoint.port'} & set(files) or
                                                       linked in plan.network)) or \
            (linked and (ROUTER_CONF_KEY in plan.node or handed))
        if router_moves and plan.manage and own_router_running(state):
            say('router', 'MAVLink router restarts: ground station link drops for about 2 s.')
        elif port is not None and not plan.manage:
            say('route_hand', f'Set Port = {port} in the router block of {titles[linked]}, then restart '
                'mavlink-router.', linked)
        if linked and 'mavlink.camera_component_id' in files:
            say('camera_id', f'Autopilot and ground station lose {titles[linked]} briefly.', linked)
        if linked and 'mavlink.gimbal_component_id' in files:
            say('gimbal_id', f'Autopilot loses the {titles[linked]} gimbal briefly.', linked)
        # The autopilot link of a camera drops when its route, the link or the camera itself restarts.
        dropped = {linked} if linked and (set(files) & set(ROUTE_PATHS) or plan.kinds.get(linked) == 'camera') \
            else set()
        if plan.link and st.linked:
            dropped.add(st.linked)
        for cam in sorted(dropped):
            h = self._handle(cam)
            if h is not None and autopilot_link_active(h):
                say('autopilot_link', f'{titles[cam]} autopilot link active.', cam)
        for unit, action in plan.adapters:
            if action == 'off' and unit in ADAPTER_OFF_TEXTS:
                say(f'{unit}_off', ADAPTER_OFF_TEXTS[unit])
            elif action == 'restart':
                say(unit, self._restart_text(unit, st, plan))
        if plan.web == 'move':
            say('web_move', f'This page reloads at {self._web_url(st, plan, "", "")}.')
        elif plan.web == 'restart':
            say('web_restart', 'The web UI restarts and this page reloads.')
        if plan.bridge:
            say('bridge', 'Search at start applies at the next skydroid_bridge.service start.')

    @staticmethod
    def _node_after(st, plan) -> dict:
        node = copy.deepcopy(st.node)
        for path, value in plan.node.items():
            if value is not None:
                put_parts(node, tuple(path.split('.')), value)
        return node

    def _restart_text(self, unit: str, st, plan) -> str:
        if unit != 'ros':
            return 'MAVLink restarts: autopilot and ground station lose every camera and gimbal briefly.'
        node = self._node_after(st, plan)
        domain = get_path(node, 'ros.domain_id', 0)
        local = get_path(node, 'ros.local_only', False) is True
        return f'ROS restarts: topics return on domain {domain}{", host only" if local else ""}.'

    def _web_url(self, st, plan, host: str, page: str) -> str:
        """The address the page reloads at once the listener moves: the web UI address, else the host the page was
        opened at."""
        node = self._node_after(st, plan)
        bind = str(get_path(node, 'web.bind', '') or _WEB_DEFAULTS.bind or '')
        port = get_path(node, 'web.port', None) or _WEB_DEFAULTS.port
        name = bind if bind and bind != '0.0.0.0' else (host.rsplit(':', 1)[0] if host else '<host>')
        return f'http://{name}:{port}{page or "/"}'

    def _router_hold(self, on: bool) -> bool:
        fn = getattr(self.context, 'router_hold', None)
        if not callable(fn):
            return False
        try:
            return bool(fn(on))
        except Exception as e:
            log.warning(f'router  hold {"on" if on else "off"} failed, {e}')
            return False

    def _apply_run(self, plan, st, remote, host: str, page: str) -> tuple:
        applied: list = []
        failed: list = []
        status = 200
        reload_after = None
        move_to = None
        held = self._router_hold(True)
        try:
            for cam, body in plan.network.items():
                code, reply = self.action(cam, 'network', dict(body, confirm=True))
                if code != 200:
                    raise ApplyFailed(code, without_subject(reply.get('message')), 'camera', 'ip', cam)
                applied += plan.changes_of('camera', cam, ('ip', 'gateway'))
            for cam, body in plan.mount.items():
                code, reply = self.action(cam, 'mount', body)
                if code != 200:
                    path = 'gimbal.mount' if 'install_angle_deg' not in body else 'ai.install_angle_deg'
                    raise ApplyFailed(code, without_subject(reply.get('message')), 'camera', path, cam)
                applied += plan.changes_of('camera', cam, ('gimbal.mount', 'ai.install_angle_deg'))
            for cam, deg in plan.angle.items():
                code, reply = self.action(cam, 'install_angle', {'install_angle_deg': deg})
                if code != 200:
                    raise ApplyFailed(code, without_subject(reply.get('message')), 'camera', 'ai.install_angle_deg',
                                      cam)
                applied += plan.changes_of('camera', cam, ('ai.install_angle_deg',))
            media = getattr(self.context, 'set_media_folder', None)
            by_media = callable(media) and plan.node.get('recording.folder') is not None
            node = {p: v for p, v in plan.node.items() if not (by_media and p == 'recording.folder')}
            if node:
                try:
                    self.context.node_write(node)
                except Exception as e:
                    raise ApplyFailed.of(e, 'node', next(iter(node))) from e
                applied += [c for c in plan.changes if c['scope'] == 'node' and c['path'] in node]
            if len(node) != len(plan.node):
                try:
                    media(plan.node['recording.folder'])
                except Exception as e:
                    raise ApplyFailed.of(e, 'node', 'recording.folder') from e
                applied += plan.changes_of('node', None, ('recording.folder',))
            for cam, values in self._camera_writes(plan):
                try:
                    self.context.camera_write(cam, values)
                except Exception as e:
                    raise ApplyFailed.of(e, 'camera', next(iter(values)), cam) from e
                applied += [c for c in plan.changes if c.get('camera') == cam and c['scope'] == 'camera'
                            and _changed_path(c['path'], values) is not None]
                if config_store.MAVLINK_LINK_KEY in values and plan.link:
                    applied += [c for c in plan.changes if c['scope'] == 'link' and c not in applied]
            if ROUTER_CONF_KEY in plan.node:
                self._router_follow(plan.node[ROUTER_CONF_KEY])
            if ROUTER_MANAGE_KEY in plan.node:
                self._router_switch(plan.node[ROUTER_MANAGE_KEY])
            if held:
                held = False
                self._router_hold(False)
            self._apply_restarts(plan)
            for unit, action in plan.adapters:
                code, reply = self._host_call(unit, 'service_set', unit, action, remote=remote,
                                              armed=self._armed_any())
                if code != 200:
                    path = unit if unit in plan.services else next(p for p in plan.node if node_unit(p) == unit)
                    raise ApplyFailed(code, without_subject(reply.get('message')), 'service' if unit in plan.services
                                      else 'node', path)
                applied += plan.changes_of('service', None, (unit,))
            if plan.web == 'move':
                url = self._web_url(st, plan, host, page)
                code, reply = self.web_apply({'confirm': True}, remote=remote)
                if code != 200:
                    raise ApplyFailed(code, without_subject(reply.get('message')), 'node', 'web.port')
                move_to = url
            elif plan.web == 'restart':
                reload_after = WEB_RELOAD_S
        except ApplyFailed as e:
            failed.append(e.field)
            status = e.status
        finally:
            if held:
                self._router_hold(False)
            if applied:
                self._written()
        restart_pending = self._restart_pending()
        common = {'applied': applied, 'effects': plan.effects, 'restart_pending': restart_pending,
                  'renamed': dict(plan.renamed)}
        if failed:
            return status, jsonable(dict(common, ok=False, failed=failed,
                                         message=f'apply  {len(applied)} of {_count(len(plan.changes), "change")} '
                                                 f'applied; {failed[0]["message"]}'))
        return 200, jsonable(dict(common, ok=True, move_to=move_to, reload_after_s=reload_after,
                                  message=''))

    @staticmethod
    def _camera_writes(plan) -> list:
        """(camera, values) of one camera file write per camera: the cameras unlinked first, the one linked last, and
        a camera that takes the old name of another after that one."""
        values: dict = {cam: dict(v) for cam, v in plan.files.items()}
        for cam, on in plan.link_writes:
            values.setdefault(cam, {})[config_store.MAVLINK_LINK_KEY] = on
        linked = {cam for cam, on in plan.link_writes if on}

        def depth(cam: str) -> int:
            n, seen = 0, {cam}
            while plan.renamed.get(cam) in plan.renamed and plan.renamed[cam] not in seen:
                cam = plan.renamed[cam]
                seen.add(cam)
                n += 1
            return n
        return sorted(values.items(), key=lambda kv: (kv[0] in linked, depth(kv[0])))

    def _apply_restarts(self, plan) -> None:
        """Restarts each camera whose changes the plan names a camera restart for and that still waits for one, a
        renamed one under its new name; a camera that waits only for changes made outside the apply keeps waiting."""
        touched = {plan.renamed.get(c, c) for c, kind in plan.kinds.items() if kind == 'camera'}
        for name in [n for n in self._restart_pending() if n in touched]:
            if self._handle(name) is None and name not in touched:
                continue
            code, reply = self.restart_camera(name, {})
            if code != 200:
                old = next((o for o, n in plan.renamed.items() if n == name), name)
                raise ApplyFailed(code, without_subject(reply.get('message')), 'camera', '', old)


def autopilot_link_active(h) -> bool:
    """True while the camera saw an autopilot heartbeat within AUTOPILOT_LINK_S; no heartbeat or no reading is false."""
    read = getattr(getattr(h, 'vehicle', None), 'heartbeat_age_s', None)
    if not callable(read):
        return False
    try:
        age = read()
    except Exception:
        return False
    return _is_number(age) and age <= AUTOPILOT_LINK_S


def mavlink_linked(block) -> bool:
    """True when the camera block is the one linked to MAVLink; an absent switch reads as on."""
    return config_store.switch_on(get_path(block, config_store.MAVLINK_LINK_KEY, None))


def _link_writes(cameras: Mapping, want: Optional[str]) -> list:
    """(camera, link switch) of each camera file write that links want alone; None unlinks every camera."""
    writes = [(n, False) for n, b in cameras.items() if mavlink_linked(b) and n != want]
    if want is not None and get_path(cameras[want], config_store.MAVLINK_LINK_KEY, None) is not True:
        writes.append((want, True))
    return writes


# The camera file keys of a camera's route: the listening port and the component ids, set on the Node tab.
ROUTE_PATHS = config_store.MAVLINK_ROUTE_KEYS
ROUTE_DEFAULTS = {'mavlink.endpoint.port': MAVLINK_DEFAULT_PORT,
                  'mavlink.camera_component_id': DEFAULT_CAMERA_COMPONENT,
                  'mavlink.gimbal_component_id': DEFAULT_GIMBAL_COMPONENT}


def route_values(block) -> dict:
    """{port, camera_component_id, gimbal_component_id} a camera block sets, the template value where it sets none."""
    got = {path: get_path(block, path, None) for path in ROUTE_PATHS}
    got = {path: ROUTE_DEFAULTS[path] if v is None else v for path, v in got.items()}
    return {'port': got['mavlink.endpoint.port'], 'camera_component_id': got['mavlink.camera_component_id'],
            'gimbal_component_id': got['mavlink.gimbal_component_id']}


# POST /api/apply.
APPLY_MEMBERS = ('node', 'services', 'link', 'cameras', 'base', 'confirm')
APPLY_BODY = ('apply  body is not {node, services, link, cameras, base, confirm}. Send the changed settings and their '
              'values in force.')
# The changes the confirm text lists by name; the rest are counted.
APPLY_LISTED = 6
# The page reloads this long after an apply that restarts the web UI.
WEB_RELOAD_S = 2.0
# Two forward periods of up to 2 s each (4 s), one status period of 0.5 s and 0.5 s of margin.
AUTOPILOT_LINK_S = 5.0
SERVICE_LABELS = {'ros': 'ROS service', 'mavlink': 'MAVLink service'}
ROUTER_KEY_LABELS = {ROUTER_CONF_KEY: 'Router file', ROUTER_MANAGE_KEY: mavlink_router.MANAGE_LABEL}
LINK_LABEL = 'MAVLink camera'
# MAVLink service off drops nothing a confirmation has to name.
ADAPTER_OFF_TEXTS = {'ros': "Every camera's ROS topics and services stop."}
# The GET /api/mavlink route field of each route key.
ROUTE_FIELDS = {'mavlink.endpoint.port': 'port', 'mavlink.camera_component_id': 'camera_component_id',
                'mavlink.gimbal_component_id': 'gimbal_component_id'}


class ApplyDraft:
    """The changes and bases of one POST /api/apply body."""

    def __init__(self):
        self.node: dict = {}
        self.services: dict = {}
        self.link_changed = False
        self.link = None
        self.cameras: dict = {}
        self.base: dict = {'node': {}, 'services': {}, 'link': None, 'cameras': {}}
        self.confirm = False

    @classmethod
    def parse(cls, body) -> Optional['ApplyDraft']:
        """The draft of body; None when body is not of the request shape or lacks a base."""
        if not isinstance(body, dict) or set(body) - set(APPLY_MEMBERS):
            return None
        d = cls()
        node, services, cameras = body.get('node') or {}, body.get('services') or {}, body.get('cameras') or {}
        base = body.get('base')
        if not (isinstance(node, dict) and isinstance(services, dict) and isinstance(cameras, dict)
                and isinstance(base, dict) and isinstance(body.get('confirm', False), bool)):
            return None
        if not all(isinstance(k, str) for k in node) or \
                not all(k in ADAPTERS and isinstance(v, bool) for k, v in services.items()):
            return None
        if not all(isinstance(c, str) and isinstance(v, dict) and all(isinstance(p, str) for p in v)
                   for c, v in cameras.items()):
            return None
        d.node, d.services, d.confirm = dict(node), dict(services), bool(body.get('confirm', False))
        d.cameras = {c: dict(v) for c, v in cameras.items() if v}
        if 'link' in body:
            if not (body['link'] is None or isinstance(body['link'], str)):
                return None
            d.link_changed, d.link = True, body['link'] or None
        if not (d.node or d.services or d.link_changed or d.cameras):
            return None
        bnode, bservices, bcameras = base.get('node') or {}, base.get('services') or {}, base.get('cameras') or {}
        if not (isinstance(bnode, dict) and isinstance(bservices, dict) and isinstance(bcameras, dict)):
            return None
        if not set(d.node) <= set(bnode) or not set(d.services) <= set(bservices):
            return None
        if d.link_changed and 'link' not in base:
            return None
        for cam, values in d.cameras.items():
            held = bcameras.get(cam)
            if not isinstance(held, dict) or not {p for p in values if p != 'gateway'} <= set(held):
                return None
        d.base = {'node': dict(bnode), 'services': dict(bservices), 'link': base.get('link') or None,
                  'cameras': {c: dict(v) for c, v in bcameras.items() if isinstance(v, dict)}}
        return d


@dataclass
class ApplyState:
    """The values in force an apply is checked against."""
    node: dict
    cameras: dict
    services: dict
    linked: Optional[str]


class ApplyPlan:
    """The checked changes of an apply: what is written where, what reloads, the refusals and the effects."""

    def __init__(self):
        self.errors: list = []
        self.changes: list = []
        self.effects: list = []
        self.node: dict = {}
        self.services: dict = {}
        self.link: Optional[tuple] = None
        self.link_writes: list = []
        self.files: dict = {}
        self.network: dict = {}
        self.mount: dict = {}
        # Install angle of a model without a Nose mount, by camera.
        self.angle: dict = {}
        self.renamed: dict = {}
        self.kinds: dict = {}
        self.adapters: list = []
        self.web: Optional[str] = None
        self.bridge = False
        self.manage = True
        self.linked_after: Optional[str] = None

    def refuse(self, scope: str, path: str, message: str, camera: Optional[str] = None) -> None:
        field = {'scope': scope, 'path': path, 'message': message}
        if camera is not None:
            field['camera'] = camera
        if field not in self.errors:
            self.errors.append(field)

    def change(self, scope: str, path: str, label: str, before, after, camera: Optional[str] = None) -> None:
        entry = {'scope': scope, 'path': path, 'label': label, 'from': before, 'to': after}
        if camera is not None:
            entry['camera'] = camera
        self.changes.append(entry)

    def effect(self, unit: str, text: str, camera: Optional[str] = None) -> None:
        entry = {'unit': unit, 'text': text}
        if camera is not None:
            entry['camera'] = camera
        if entry not in self.effects:
            self.effects.append(entry)

    def changes_of(self, scope: str, camera: Optional[str], paths) -> list:
        return [c for c in self.changes if c['scope'] == scope and c.get('camera') == camera and c['path'] in paths]

    def confirm_text(self) -> str:
        """'Apply <n> changes: <label> <value>, ...? <effect sentences>'."""
        shown = [f'{c["label"]} {_shown(c["to"])}' for c in self.changes[:APPLY_LISTED]]
        rest = len(self.changes) - len(shown)
        listed = ', '.join(shown) + (f' and {rest} more' if rest else '')
        head = f'Apply {_count(len(self.changes), "change")}: {listed}?'
        return ' '.join([head] + [e['text'] for e in self.effects])


class ApplyFailed(Exception):
    """A write of an apply that failed: its status and the FieldError of the setting it was writing."""

    def __init__(self, status: int, message: str, scope: str, path: str, camera: Optional[str] = None):
        super().__init__(message)
        self.status = status
        self.field = {'scope': scope, 'path': path, 'message': message or 'failed'}
        if camera is not None:
            self.field['camera'] = camera

    @classmethod
    def of(cls, e: Exception, scope: str, path: str, camera: Optional[str] = None) -> 'ApplyFailed':
        kind = _error_kind(e)
        status = _kind_status(kind)
        text = getattr(e, 'text', '') or str(e)
        if kind == 'error':
            log.error(f'apply  {type(e).__name__}: {e}')
        return cls(status, without_subject(text), scope, path, camera)


def _count(n: int, word: str) -> str:
    return f'{n} {word}' if n == 1 else f'{n} {word}s'


def _shown(value) -> str:
    """A value as the confirm text lists it."""
    if isinstance(value, bool):
        return 'on' if value else 'off'
    if value is None:
        return 'default'
    if isinstance(value, list):
        return ', '.join(str(v) for v in value) or 'none'
    return str(value) if value != '' else 'empty'


def _same_value(a, b) -> bool:
    """a equals b, a whole number and the same float as one: the page reads every value back from JSON."""
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same_value(a[k], b[k]) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_same_value(x, y) for x, y in zip(a, b))
    if _is_number(a) and _is_number(b):
        return a == b
    return type(a) is type(b) and a == b


def refusal_text(refusal: tuple) -> str:
    """'refused - <condition>. <way out>.' of a (condition, way out) refusal; 'refused - <condition>' without a way
    out."""
    text = '. '.join(part for part in refusal if part).rstrip('.')
    return f'refused - {text}.' if '. ' in text else f'refused - {text}'


def _condition_of(message: str) -> tuple:
    """(condition, way out) of a validator message, which may name its own way out."""
    return message, ''


def _fresh_errors(before: list, after: list) -> list:
    seen = {(e['path'], e['message']) for e in before}
    return [e for e in after if (e['path'], e['message']) not in seen]


def without_subject(message) -> str:
    """A refusal or failure line without the subject before its two spaces, as PUT /api/node answers."""
    text = str(message or '')
    return re.sub(r'^\S*\s{2}', '', text).lstrip() or text


def _spec_path(path: str) -> str:
    """The schema path of a camera path: <stream> for the stream name."""
    parts = path.split('.')
    if parts[:2] == ['video', 'streams'] and len(parts) > 3:
        parts[2] = STREAM_PLACEHOLDER
    return '.'.join(parts)


def _pop_parts_of(block: dict, path: str) -> None:
    pop_parts_pruned(block, camera_parts(block, path))


def _changed_path(rest: str, values: Mapping) -> Optional[str]:
    """The path of an error on rest that a change of values explains: rest itself, or rest under a changed path;
    None when no change explains it."""
    for path in values:
        if rest == path or rest.startswith(path + '.'):
            return rest
        if path.startswith(rest + '.'):
            return path
    return None


def headless_ros_key(path: str) -> bool:
    from .headless import ros_branch_key
    return ros_branch_key(path)


def follows_running(path: str) -> bool:
    """True for a camera key a running camera of the core service takes without a restart: a ROS branch key the core
    reads at most live, or a route key."""
    from .headless import CORE_ROS_KEYS
    return path in ROUTE_PATHS or (headless_ros_key(path) and path not in CORE_ROS_KEYS)


def applies_live(path: str) -> bool:
    """True for a camera key the camera applies at once: a pointer key, the mount, a setting, a capture target."""
    from .headless import POINTER_ATTRS
    return path in POINTER_ATTRS or any(path == k or path.startswith(k + '.') for k in LIVE_CAMERA_KEYS)


def udp_port_free(port: int, host: str = mavlink_router.LISTEN_ADDRESS) -> bool:
    """False while a socket of this host holds the UDP port."""
    import errno
    import socket
    # Without address reuse the bind fails against any holder, one that set address reuse included.
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.bind((host, int(port)))
    except OSError as e:
        return e.errno != errno.EADDRINUSE
    finally:
        probe.close()
    return True


def router_conf(doc) -> str:
    """The router file a node doc sets, '' when the running router's file applies."""
    doc = doc.get('node', doc) if isinstance(doc, Mapping) else {}
    value = get_path(doc, ROUTER_CONF_KEY, '')
    return value if isinstance(value, str) else ''


def router_manage(doc) -> bool:
    """False where a node doc sets the router file to be managed by hand."""
    doc = doc.get('node', doc) if isinstance(doc, Mapping) else {}
    return mavlink_router.manage_switch(get_path(doc, ROUTER_MANAGE_KEY, None))


def router_present(state: Mapping) -> bool:
    """False only where the router status says no mavlink-router is installed."""
    return bool(state.get('running')) or state.get('installed') is not False


def router_text(state: Mapping) -> str:
    """The line the MAVLink switches show for a router status: '' while a router runs."""
    if state.get('running'):
        return ''
    return ROUTER_NONE if router_present(state) else ROUTER_ABSENT


def router_managed(state: Mapping) -> bool:
    """False only where the router status says the router file is managed by hand."""
    return state.get('manage') is not False


def own_router_running(state: Mapping) -> bool:
    """True while a mavlink-routerd the bridge restarts runs, whichever way the router file is managed."""
    # Managed by hand, running also counts a router of another account, which the bridge never restarts.
    return bool(state.get('running')) if router_managed(state) else state.get('pid') is not None


def router_foreign(state: Mapping) -> list:
    """[{pid, account}] of each mavlink-routerd of another account that a router status reports."""
    return [{'pid': f.get('pid'), 'account': str(f.get('account') or '')}
            for f in state.get('foreign') or () if isinstance(f, Mapping)]


def router_warning(state: Mapping, linked: Iterable = ()) -> str:
    """The line of the mavlink-routerd processes of another account the bridge does not use, then the line of a router
    file without the block of a linked camera; '' when neither holds or the file is managed by hand."""
    foreign = router_foreign(state)
    if not router_managed(state):
        return ''
    runs = ', '.join(f'pid {f["pid"]} runs as {f["account"]}' for f in foreign)
    user = str(state.get('user') or 'the bridge user')
    lines = [f'mavlink-routerd  {runs}, not used. Run it as {user} or root, or switch {mavlink_router.MANAGE_LABEL} '
             'off.'] if foreign else []
    if state.get('blocks') is not None and set(linked) - set(state['blocks']):
        lines.append('router  block missing')
    return '\n'.join(lines)


def router_conf_refusal(value, running: Optional[str] = None) -> Optional[tuple]:
    """(condition, way out) of a router file path that is not absolute, is a folder, lies in a missing folder, names
    a device, pipe or oversize file, or is neither a .conf file in a MAVLink router folder nor running, the file of
    the running router; '' accepts the file of the running router."""
    if value == '':
        return None
    if not isinstance(value, str):
        return f'{jsonable_text(value)} is not text', ''
    if _CONTROL_CHARS.search(value):
        return 'contains a line break or control character', ''
    if not os.path.isabs(value):
        return f'{value} is not an absolute path', ''
    if value.endswith('/') or os.path.isdir(value):
        return f'{value} is a folder', ''
    folder = os.path.dirname(os.path.normpath(value))
    if not os.path.isdir(folder):
        return f'folder {folder} not found', 'Create the folder or enter another path'
    why = mavlink_router.file_refusal(value)
    if why:
        return f'{value} is {why}', ''
    why = mavlink_router.path_refusal(value, running=running)
    if why:
        folders = mavlink_router.folders_text(mavlink_router.router_folders())
        return f'{value} is {why}', f'Enter a .conf file in {folders}'
    return None


def collision_row(name: str, state: Mapping, model: str = '', profile: str = '') -> Optional[dict]:
    """{name, ip, model, text} when another camera answers at name's configured address; the text names the
    camera by its page label."""
    hit = state.get('collision')
    if not isinstance(hit, Mapping) or not hit.get('ip'):
        return None
    other = str(hit.get('model') or identity_mod.MODEL_UNREAD)
    return {'name': name, 'ip': str(hit['ip']), 'model': other,
            'text': identity_mod.COLLISION_TEXT.format(model=str(hit.get('model') or 'another camera'), ip=hit['ip'],
                                                       name=camera_label(name, model, profile))}


def follow_row(name: str, state: Mapping, model: str = '', profile: str = '') -> Optional[dict]:
    """{name, ip, port, text} when name's camera answers at another address; the text names the camera by its
    page label."""
    offer = state.get('follow_offer')
    ip = offer.get('ip') if isinstance(offer, Mapping) else None
    if not _ipv4(ip):
        return None
    return {'name': name, 'ip': ip, 'port': offer.get('port'),
            'text': identity_mod.FOLLOW_TEXT.format(name=camera_label(name, model, profile), ip=ip)}


def keep_mount(block: dict, held: dict, profile=None) -> None:
    """block with held's mount keys, or without them where held has none or profile does not offer them."""
    for path in MOUNT_KEYS:
        value = get_path(held, path)
        if value is _MISSING:
            _pop_pruned(block, path)
        else:
            _put_path(block, path, copy.deepcopy(value))
    if profile is None:
        return
    if mount_error(get_path(block, 'gimbal.mount', None), profile):
        _pop_pruned(block, 'gimbal.mount')
    if not has_install_angle(profile):
        _pop_pruned(block, 'ai.install_angle_deg')


def camera_block_errors(name: str, block, profiles: Mapping) -> list:
    """Every error of one camera block as {path, message}, paths under name; a block needs a profile."""
    errs = _Errors()
    if not isinstance(block, dict):
        errs.add(name, f'{block!r} is not a mapping')
        return errs.items
    if block.get('profile') is None:
        errs.add(name + '.profile', f'missing. Choose one of {model_list(profiles)}')
        return errs.items
    _validate_camera(name, block, profiles, errs)
    return errs.items


def _pop_path(d: dict, dotted: str) -> bool:
    return pop_parts(d, tuple(dotted.split('.')))


def _diff_paths(a, b, prefix: str = '') -> list:
    """Leaf paths whose values differ between two documents."""
    if isinstance(a, dict) and isinstance(b, dict):
        out = []
        for k in list(dict.fromkeys(list(a) + list(b))):
            out += _diff_paths(a.get(k, _MISSING), b.get(k, _MISSING), f'{prefix}{k}.')
        return out
    if a is _MISSING and b is _MISSING:
        return []
    if _is_number(a) and _is_number(b):
        same = a == b
    else:
        same = type(a) is type(b) and a == b
    return [] if same else [prefix.rstrip('.')]


def _put_path(d: dict, dotted: str, value) -> None:
    put_parts(d, tuple(dotted.split('.')), value)


def _node_key_refusal(path: str, value, router_running: Optional[str] = None) -> Optional[tuple]:
    """(condition, way out) of a node key whose check names its own way out; None leaves the generic checks.
    router_running is the file of the running router."""
    if path == 'recording.folder' and value is not None:
        return recording_folder_refusal(value, legacy=False)
    if path == ROUTER_CONF_KEY and value is not None:
        return router_conf_refusal(value, router_running)
    return None


def keep_identity(block: dict, current: dict, preset_wins: bool = False) -> None:
    """Puts current's identity keys into block; with preset_wins block's own keys stay and none is removed."""
    streams = get_path(block, 'video.streams', None)
    for path in dict.fromkeys(identity_paths(block) + identity_paths(current)):
        if path.startswith('video.streams.'):
            stream = path.split('.')[2]
            if not (isinstance(streams, dict) and isinstance(streams.get(stream), dict)):
                continue
        own = get_path(block, path)
        theirs = get_path(current, path)
        if preset_wins and own is not _MISSING:
            continue
        if theirs is _MISSING:
            _pop_path(block, path)
        else:
            _put_path(block, path, copy.deepcopy(theirs))


def _gates(profile) -> tuple:
    """(block key, present on this profile) for the keys only some models act on."""
    from . import camera as camera_mod
    caps = _capabilities(profile)
    supports = getattr(profile, 'supports', set()) or set()
    zoom = zoom_kind(profile) != 'none'
    mounts = camera_mod.mount_choices(profile)
    return (
        ('zoom', zoom),
        ('rangefinder', bool(caps.get('has_rangefinder'))),
        ('tf.rangefinder_frame', bool(caps.get('has_rangefinder'))),
        ('thermal', bool(caps.get('has_thermal'))),
        ('capture', 'CAP' in supports),
        ('media', 'card' in record_select_of(profile)),
        ('ai.install_angle_deg', has_install_angle(profile)),
        ('gimbal.mount', bool(mounts)),
    )


def fit_block(block: dict, profile_name: str, profile) -> tuple:
    """(block, dropped {path: reason}) with profile_name set and every key the model lacks or refuses removed."""
    out = copy.deepcopy(block)
    dropped: dict = {}
    model = model_label(profile, profile_name)

    def drop(path: str, message: str) -> None:
        dropped[path] = message

    out['profile'] = profile_name
    table = getattr(profile, 'settings', {}) or {}
    for parts, key, value in settings_items(out.get('settings')):
        setting = table.get(key)
        if setting is None:
            why = f'{setting_label(key)[0]} absent on {model}'
        else:
            try:
                profiles_mod.validate(setting, value)
                continue
            except ValueError as e:
                why = _failed_text(key, e)
        pop_parts_pruned(out, ('settings',) + parts, 1)
        drop(f'settings.{key}', why)
    raw = get_path(out, 'video.streams', None)
    available = list(getattr(profile, 'streams', {}) or {})
    if isinstance(raw, dict):
        for stream in [s for s in raw if s not in available]:
            del raw[stream]
            drop(f'video.streams.{stream}', f'{stream} stream absent on {model}')
        for stream, entry in raw.items():
            name = entry.get('calibration') if isinstance(entry, dict) else None
            absent = calibration_absent(profile, stream) if name not in (None, '') else None
            if absent:
                del entry['calibration']
                drop(f'video.streams.{stream}.calibration', f'{calibration_subject("", stream).strip()} {absent}')
    elif isinstance(raw, list):
        for stream in [s for s in raw if s not in available]:
            drop(f'video.streams.{stream}', f'{stream} stream absent on {model}')
        out['video']['streams'] = [s for s in raw if s in available]
    for key, present in _gates(profile):
        if not present and _pop_pruned(out, key):
            drop(key, f'{camera_key_label(key)} absent on {model}')
    why = mount_error(get_path(out, 'gimbal.mount', None), profile)
    if why and _pop_pruned(out, 'gimbal.mount'):
        drop('gimbal.mount', why)
    return out, dropped


class _ImportBudget:
    """Documents and unpacked bytes of one import request, counted across every file and zip it carries."""

    def __init__(self):
        self.documents = 0
        self.unpacked = 0

    def add_documents(self, n: int) -> None:
        self.documents += n
        if self.documents > IMPORT_FILES_MAX:
            raise BadRequest(f'import contains over {IMPORT_FILES_MAX} files or documents. Import them in parts.')

    def add_bytes(self, n: int) -> None:
        self.unpacked += n
        if self.unpacked > IMPORT_UNPACKED_MAX:
            raise BadRequest(f'import unpacks to over {IMPORT_UNPACKED_MAX} bytes. Import the presets in parts.')


def _documents(text: str, budget: _ImportBudget) -> list:
    """(header, document) of each YAML document in text; a document may carry its own header lines."""
    chunks = []
    for chunk in _DOC_SEPARATOR.split(text):
        stripped = '\n'.join(line for line in chunk.splitlines() if line.strip() and not line.lstrip().startswith('#'))
        if stripped.strip():
            chunks.append(chunk)
    budget.add_documents(len(chunks))
    return [(preset_header(chunk.lstrip('\n')), load_untrusted_yaml(chunk)) for chunk in chunks]


def _parse_import_text(label: str, text: str, budget: _ImportBudget) -> list:
    """(label, document, header, problem) per document of one yaml or json file."""
    stripped = text.lstrip('﻿ \t\r\n')
    if stripped.startswith(('{', '[')):
        try:
            doc = json.loads(stripped)
        except (json.JSONDecodeError, RecursionError):
            pass
        else:
            budget.add_documents(1)
            return [(label, doc, {}, None)]
    try:
        docs = _documents(text.lstrip('﻿'), budget)
    except AliasRefused as e:
        return [(label, None, {}, f'YAML {e}')]
    except (yaml.YAMLError, RecursionError) as e:
        return [(label, None, {}, f'not YAML: {e}. Import a file this page saved.')]
    if not docs:
        return [(label, None, {}, 'empty. Import a file this page saved.')]
    if len(docs) == 1:
        return [(label, docs[0][1], docs[0][0], None)]
    return [(f'{label}#{i}', doc, header, None) for i, (header, doc) in enumerate(docs, 1)]


def _decode(label: str, data: bytes):
    try:
        return data.decode('utf-8'), None
    except UnicodeDecodeError:
        return None, (label, None, {}, 'not UTF-8 text. Import a .yaml, .json or .zip file.')


def _read_member(z: zipfile.ZipFile, info: zipfile.ZipInfo, budget: _ImportBudget) -> bytes:
    parts = []
    with z.open(info) as f:
        while True:
            chunk = f.read(IMPORT_READ_CHUNK)
            if not chunk:
                return b''.join(parts)
            budget.add_bytes(len(chunk))
            parts.append(chunk)


def _unzip(label: str, data: bytes, budget: _ImportBudget) -> list:
    try:
        z = zipfile.ZipFile(io.BytesIO(data))
    except (zipfile.BadZipFile, OSError) as e:
        return [(label, None, {}, f'not a zip: {e}. Import a .yaml, .json or .zip file.')]
    out = []
    with z:
        members = [i for i in z.infolist() if not i.is_dir()]
        if len(members) > IMPORT_FILES_MAX:
            raise BadRequest(f'{label} contains {len(members)} files, limit {IMPORT_FILES_MAX}. Import them in parts.')
        if sum(i.file_size for i in members) > IMPORT_UNPACKED_MAX:
            raise BadRequest(f'{label} unpacks to over {IMPORT_UNPACKED_MAX} bytes. Import the presets in parts.')
        for info in members:
            member = f'{label}/{info.filename}'
            if not info.filename.lower().endswith(IMPORT_SUFFIXES):
                out.append((member, None, {}, 'skipped - not a .yaml, .yml or .json file'))
                continue
            if info.compress_type not in IMPORT_COMPRESSIONS:
                out.append((member, None, {}, f'compression method {info.compress_type} unsupported. '
                                              'Zip with deflate or store.'))
                continue
            try:
                raw = _read_member(z, info, budget)
            except (zipfile.BadZipFile, OSError, RuntimeError, NotImplementedError, EOFError) as e:
                out.append((member, None, {}, f'unreadable in the zip: {e}'))
                continue
            text, problem = _decode(member, raw)
            out.extend([problem] if problem else _parse_import_text(member, text, budget))
    return out


def unpack_import(files: list) -> list:
    """(label, document, header, problem) per document of [(file name, bytes)]; BadRequest past the import caps."""
    if len(files) > IMPORT_FILES_MAX:
        raise BadRequest(f'{len(files)} files, limit {IMPORT_FILES_MAX}. Import them in parts.')
    budget = _ImportBudget()
    out = []
    for i, (name, data) in enumerate(files, 1):
        label = os.path.basename(str(name or '')) or f'file {i}'
        if bytes(data[:4]) == b'PK\x03\x04' or label.lower().endswith('.zip'):
            out.extend(_unzip(label, bytes(data), budget))
            continue
        budget.add_bytes(len(data))
        text, problem = _decode(label, bytes(data))
        out.extend([problem] if problem else _parse_import_text(label, text, budget))
    return out


def import_files(content_type: str, data: bytes, filename: str = '', body=None) -> list:
    """[(file name, bytes)] of an import request: a JSON ``{files: [{name, text | base64}]}``, or one file."""
    if isinstance(body, dict) and isinstance(body.get('files'), list):
        out = []
        for i, f in enumerate(body['files'], 1):
            if not isinstance(f, dict):
                raise BadRequest(f'files.{i - 1} is not an object {{name, text}} or {{name, base64}}')
            name = f.get('name') if isinstance(f.get('name'), str) else f'file {i}'
            if isinstance(f.get('text'), str):
                out.append((name, f['text'].encode('utf-8')))
            elif isinstance(f.get('base64'), str):
                try:
                    out.append((name, base64.b64decode(f['base64'], validate=True)))
                except (binascii.Error, ValueError):
                    raise BadRequest(f'files.{i - 1}.base64 of {name} is not base64') from None
            else:
                raise BadRequest(f'files.{i - 1} of {name} carries neither text nor base64')
        return out
    return [(filename or ('import.json' if content_type == 'application/json' else 'import'), data)]


# Control links of the models with a choice when the profile states none: (transport, port) pairs.
_LINK_CHOICES = {'C10': (('tcp', 5000), ('udp', 9002)), 'Generic': 'any'}


def link_choices(profile):
    """The control links a model offers: 'any', a list of (transport, port) pairs, or () for the profile's one link."""
    raw = getattr(profile, 'link_choices', _MISSING)
    if raw is _MISSING:
        raw = _LINK_CHOICES.get(str(getattr(profile, 'model', '')), ())
    if raw == 'any':
        return 'any'
    out = []
    for item in raw or ():
        kind, port = (item.get('kind') or item.get('transport'), item.get('port')) if isinstance(item, Mapping) \
            else tuple(item)[:2]
        out.append((str(kind), int(port)))
    return out if len(out) > 1 else ()


def _capabilities(profile) -> dict:
    try:
        caps = profile.capabilities.as_dict()
    except Exception:
        caps = {}
    supports = getattr(profile, 'supports', set()) or set()
    caps['has_ptz'] = 'PTZ' in supports
    caps['has_record'] = 'REC' in supports
    caps['has_capture'] = 'CAP' in supports
    # The thermal vignetting correction is EXT X1, answered only by a model with a thermal lens.
    flag = getattr(profile, 'vignetting_correction', None)
    caps['can_correct_vignetting'] = bool(flag) if isinstance(flag, bool) else (
        'EXT' in supports and 'thermal' in (getattr(profile, 'streams', {}) or {}))
    caps[LINK_CHOICE_CAP] = bool(link_choices(profile))
    caps['motors_off'] = bool(caps.get('motors_off', getattr(profile, 'motors_off', False)))
    caps['can_reboot'] = 'RTF' in supports
    caps['can_reset_network'] = 'RST' in supports
    try:
        caps['can_change_address'] = address_change.can_change(profile)
    except Exception:
        caps['can_change_address'] = False
    caps['axes'] = list(getattr(profile, 'axes', ()))
    caps['limits'] = dict(getattr(profile, 'limits', {}) or {})
    caps['can_calibrate_lens'] = bool(calibration_streams(profile))
    return caps


CAMERA_SECTIONS = ('Camera', 'ROS', 'MAVLink', 'Gimbal', 'Video link', 'Recording and media')
# The section a section of fewer than three controls on a model joins; ROS and MAVLink never fold.
SECTION_FOLDS = {'Gimbal': 'Camera', 'Video link': 'Camera', 'Recording and media': 'Camera'}
# The switch a branch section shows alone while it is off.
SECTION_SWITCHES = {'ROS': 'ros.enabled', 'MAVLink': 'mavlink.enabled'}
STREAM_GROUP = '<Stream> stream'
# The ROS adapter names a camera's topics and services under this namespace while its Namespace is empty.
ROS_NAMESPACE = ros_naming.NAMESPACE_TEMPLATE
# Section of each camera key: the longest prefix that matches the key path.
_SECTION_PREFIXES = (
    ('gimbal.track', 'ROS'), ('state.position_hold_s', 'ROS'), ('tf', 'ROS'), ('ros', 'ROS'),
    ('video.reliable', 'ROS'), ('video.output_encoding', 'ROS'),
    ('video.streams.<stream>.raw', 'ROS'), ('video.streams.<stream>.compressed', 'ROS'),
    ('video.streams.<stream>.packets', 'ROS'), ('video.streams.<stream>.max_fps', 'ROS'),
    ('video.streams.<stream>.calibration', 'ROS'), ('video.streams.<stream>.optical_frame', 'ROS'),
    ('mavlink', 'MAVLink'),
    ('video.streams', 'Video link'), ('video.streams.<stream>.sinks', 'Video link'),
    ('video.streams.<stream>.forward', 'Video link'), ('video.rtsp_transport', 'Video link'),
    ('video.latency_ms', 'Video link'),
    ('capture', 'Recording and media'), ('media', 'Recording and media'),
    ('gimbal.mount', 'Camera'), ('ai.install_angle_deg', 'Camera'), ('gimbal', 'Gimbal'),
    ('profile', 'Camera'), ('ip', 'Camera'), ('identity', 'Camera'), ('transport', 'Camera'),
    ('camera_transport', 'Camera'), ('port', 'Camera'), ('camera_port', 'Camera'), ('top', 'Camera'),
    ('zoom', 'Camera'), ('rangefinder', 'Camera'),
)
# Page order of the keys within each section; a key the list leaves out follows in file order.
KEY_ORDER = (
    'profile', 'ip', 'transport', 'camera_transport', 'port', 'camera_port',
    'top.header_fallback', 'top.local_port',
    'zoom.continuous_hz', 'zoom.cmd_timeout_s', 'rangefinder.enabled', 'gimbal.mount', 'ai.install_angle_deg',
    'ros.enabled', 'ros.namespace', 'tf.base_frame', 'tf.world_frame', 'tf.max_age_s',
    'tf.frames.child', 'tf.parent_frame', 'tf.child_frame', 'tf.frames.rangefinder', 'tf.rangefinder_frame',
    'tf.frames.optical', 'video.streams.<stream>.optical_frame', 'ros.names', 'ros.off',
    'video.streams.<stream>.raw', 'video.streams.<stream>.compressed', 'video.streams.<stream>.packets',
    'video.streams.<stream>.max_fps', 'video.streams.<stream>.calibration',
    'video.reliable', 'video.output_encoding', 'gimbal.track.min_horiz_m', 'state.position_hold_s',
    'mavlink.enabled', 'mavlink.endpoint.port', 'mavlink.camera_component_id', 'mavlink.gimbal_component_id',
    'gimbal.follow.time_constant_s', 'gimbal.follow.deadband_deg', 'gimbal.rate_zoom_scaled',
    'gimbal.rate_cmd_timeout_s', 'gimbal.rate_max_dps', 'gimbal.slew_dps',
    'video.streams.<stream>.forward', 'video.streams.<stream>.sinks', 'video.rtsp_transport', 'video.latency_ms',
    'video.streams',
    'capture.geotag_on_camera', 'media.port', 'media.cache_mb',
    'ros.domain_id', 'ros.local_only',
    'recording.folder', 'recording.max_mb', 'recording.segment_s', 'recording.format', 'recording.min_free_mb',
    'mavlink.camera_definition.http_port', 'mavlink.camera_definition.host',
    'web.port', 'web.bind', 'web.mjpeg_fps', 'web.mjpeg_quality',
    'cameras', 'discovery.enabled', 'discovery.subnets', 'discovery.timeout_s', 'discovery.name_prefix',
)
# Camera view sections: id, title, open by default, sections a small one joins; Manual operation: live controls only.
VIEW_SECTIONS = (
    ('manual', 'Manual operation', True, ()),
    ('image', 'Image', False, ('video',)),
    ('video', 'Video', False, ('image',)),
    ('angle', 'Gimbal angle/speed', False, ()),
    ('calibration', 'Camera calibration', False, ()),
    ('maintenance', 'Maintenance', False, ()),
)
# The title a section takes once another joins it.
FOLDED_TITLES = {'image': 'Image and video', 'video': 'Image and video'}
# A key YAML reads as a boolean, such as off, is quoted in the template.
_KEY_LINE = re.compile(r'^(?P<indent> *)(?P<hash>#\s*)?(?P<quote>[\'"]?)(?P<key>[A-Za-z_][\w.]*)(?P=quote):'
                       r'(?:\s+(?P<rest>.*))?$')
_COMMENT_SPLIT = re.compile(r'(?:^|\s+)#\s?')
# A key whose comment states the profile or the camera supplies it when absent has no fixed default.
_FROM_PROFILE = ('profile', 'ip', 'port', 'transport', 'camera_port', 'camera_transport')
# The camera link keys exist only on a profile that defines camera_transport; elsewhere the gimbal link carries both.
_CAMERA_LINK_KEYS = {'camera_port': ('int', 'camera control port, apart from the gimbal link'),
                     'camera_transport': ('text', 'camera control link, udp or tcp')}
CAMERA_LINK_CAP = 'camera_link'
# A model with more than one control link and the generic profile offer link and port.
LINK_CHOICE_CAP = 'link_choice'
# Per-stream keys the bridge reads, with their comment, where the camera template lacks a line for them.
_STREAM_KEYS = {'raw': (STREAM_SWITCH_DEFAULTS['raw'], 'true publishes raw images and camera info'),
                'compressed': (STREAM_SWITCH_DEFAULTS['compressed'],
                               'true publishes compressed images and camera info'),
                'packets': (STREAM_SWITCH_DEFAULTS['packets'], 'true publishes the encoded video for Foxglove'),
                'max_fps': (0.0, 'highest image frame rate, fps; 0 publishes every frame'),
                'forward': (STREAM_SWITCH_DEFAULTS['forward'], 'true sends the stream to the forwarding targets')}
# Condition of each camera key, first match by path prefix, '' for none; on:<branch> or on:<key> holds while it is on.
_KEY_REQUIRES = (
    ('camera_port', f'cap:{CAMERA_LINK_CAP} cap:{LINK_CHOICE_CAP}'),
    ('camera_transport', f'cap:{CAMERA_LINK_CAP} cap:{LINK_CHOICE_CAP}'),
    ('transport', 'cap:' + LINK_CHOICE_CAP), ('port', 'cap:' + LINK_CHOICE_CAP),
    ('zoom', 'zoom'),
    ('capture.geotag_on_camera', 'tag:CAP ai:geotag_capture on:mavlink'), ('capture', 'tag:CAP'),
    ('rangefinder', 'cap:has_rangefinder'),
    ('media', CARD_REQUIRES),
    ('ai.install_angle_deg', 'ai:install_angle'),
    ('mavlink.enabled', ''), ('mavlink', 'on:mavlink'),
    ('gimbal.rate_zoom_scaled', 'zoom'),
    ('gimbal.slew_dps', 'cap:can_angle'),
    ('gimbal.mount', 'mount'),
    ('gimbal.follow', 'axis:yaw'),
    ('gimbal.track', 'cap:can_track on:ros'),
    ('state.position_hold_s', 'cap:can_track on:ros'),
    ('ros.enabled', ''), ('ros', 'on:ros'), ('tf.frames.optical', 'stream on:ros'),
    ('tf.frames.rangefinder', 'cap:has_rangefinder on:ros'),
    ('tf.rangefinder_frame', 'cap:has_rangefinder on:ros'),
    ('tf', 'on:ros'),
    ('video.reliable', 'stream on:ros'), ('video.output_encoding', 'stream on:ros'),
    ('video.streams.<stream>.raw', 'stream on:ros'), ('video.streams.<stream>.compressed', 'stream on:ros'),
    ('video.streams.<stream>.packets', 'stream on:ros'),
    ('video.streams.<stream>.max_fps',
     'stream on:ros on:video.streams.<stream>.raw|on:video.streams.<stream>.compressed'),
    ('video.streams.<stream>.calibration', 'stream on:ros'),
    ('video.streams.<stream>.optical_frame', 'on:ros'),
    ('video.streams.<stream>.sinks', 'stream on:video.streams.<stream>.forward'),
    ('video.streams.<stream>.forward', 'stream'),
    ('video.rtsp_transport', 'stream'), ('video.latency_ms', 'stream'),
)
# Keys written through the camera on the models the condition names: the page posts the camera action, never the key.
CAMERA_WRITE = {'ip': 'cap:can_change_address', 'gimbal.mount': 'mount', 'ai.install_angle_deg': 'ai:install_angle'}
# Common keys: a configuration or Node tab section containing one opens by default.
_BASIC_CAMERA = frozenset(('profile', 'ip', 'transport', 'camera_transport', 'gimbal.mount', 'ai.install_angle_deg',
                           'ros.enabled', 'tf.base_frame', 'tf.parent_frame', 'tf.child_frame',
                           'video.streams.<stream>.raw', 'video.streams.<stream>.compressed'))
_BASIC_NODE = frozenset(('ros.domain_id', 'ros.local_only', 'recording.folder', 'recording.max_mb'))
# Keys no config form shows: the camera view holds their one control, the bridge assigns them or the camera fixes them.
_HIDDEN_KEYS = frozenset(('rangefinder.enabled', 'control_plane.path', 'top.local_port', 'media.port'))
_NONNEGATIVE_SUFFIXES = ('_s', '_hz', '_dps', '_dps2', '_ms', '_m', '_deg', 'mjpeg_fps', 'max_fps')
_PORT_RANGE = [1, 65535]
MOUNT_LABELS = {'hoisted': 'Standard', 'inverted': 'Inverted', 'nose': 'Nose'}
MOUNT_CONFIRM_BODY = 'The gimbal moves without a command. Keep hands clear until it settles.'
MOUNT_RESTART_LINE = 'The camera restarts.'
# Models whose mount change restarts the whole camera.
MOUNT_RESTART_MODELS = frozenset(('C12PRO', 'C14PRO', 'C14LITE'))
STREAM_FORMAT_SETTINGS = ('stream.resolution', 'stream.encoding')
SCENE_SETTING = 'thermal.scene'
MOUNT_HELP = ''


ANGLE_PHRASES = {'yaw': 'Right positive', 'pitch': 'Up positive'}


def _axis_range(profile, axis: str) -> Optional[list]:
    rng = (getattr(profile, 'limits', {}) or {}).get(f'{axis}_deg')
    return list(rng) if isinstance(rng, (list, tuple)) and len(rng) == 2 and all(_is_number(v) for v in rng) else None


def angle_examples(profile) -> dict:
    """A greyed example of the yaw and pitch angle fields, inside the model's limits and not 0."""
    out = {}
    for axis in ANGLE_PHRASES:
        lo, hi = _axis_range(profile, axis) or (-90, 90)
        pick = next((v for v in (-30, 30, -10, 10) if lo <= v <= hi), None)
        if pick is not None:
            out[axis] = str(pick)
    return out


def link_choice_rows(profile):
    """[{transport, port, label}] of a model with a choice of control links, 'any' on the generic profile, else []."""
    choices = link_choices(profile)
    if choices == 'any':
        return 'any'
    return [{'transport': k, 'port': p, 'label': f'{value_label(k)} {p}'} for k, p in choices]


def angle_help(profile) -> dict:
    """Hover help of the yaw and pitch angle fields: the sign, then the profile's command range where it states one."""
    out = {}
    for axis, phrase in ANGLE_PHRASES.items():
        rng = _axis_range(profile, axis)
        out[axis] = f'{phrase}. {range_text(rng, "deg")}.' if rng else f'{phrase}.'
    return out


# The heading of each camera key; the key path never shows.
CAMERA_LABELS = {
    'profile': 'Camera model', 'ip': 'IP address', 'transport': 'Control link',
    'camera_transport': 'Camera control link',
    'port': 'Control port', 'camera_port': 'Camera control port',
    'top.header_fallback': 'Header case fallback',
    'top.local_port': 'Bridge port for camera commands',
    'zoom.continuous_hz': 'Zoom speed', 'zoom.cmd_timeout_s': 'Zoom command timeout',
    'rangefinder.enabled': 'Rangefinder',
    'ros.enabled': 'ROS topics and services', 'tf.base_frame': 'Vehicle body frame', 'tf.parent_frame': 'Mount frame',
    'tf.child_frame': 'Camera frame', 'tf.frames.child': 'Camera TF', 'tf.frames.optical': 'Optical TF',
    'tf.frames.rangefinder': 'Rangefinder TF', 'tf.world_frame': 'World frame',
    'tf.max_age_s': 'TF stale timeout', 'ros.namespace': 'Namespace', 'ros.names': 'Topic and service names',
    'ros.off': 'Names switched off',
    'tf.rangefinder_frame': 'Rangefinder frame', 'video.streams.<stream>.optical_frame': 'Optical frame',
    'video.streams.<stream>.raw': 'Raw images', 'video.streams.<stream>.compressed': 'Compressed images',
    'video.streams.<stream>.packets': 'Foxglove compressed video',
    'video.streams.<stream>.max_fps': 'Frame rate cap', 'video.streams.<stream>.calibration': 'Calibration',
    'video.reliable': 'Image delivery', 'video.output_encoding': 'Image pixel format',
    'gimbal.track.min_horiz_m': 'Tracked point hold distance',
    'state.position_hold_s': 'Aim hold on lost position',
    'mavlink.enabled': 'MAVLink camera and gimbal', 'mavlink.endpoint.port': 'Listening port',
    'mavlink.camera_component_id': 'Camera component id', 'mavlink.gimbal_component_id': 'Gimbal component id',
    'gimbal.follow.time_constant_s': 'Heading follow smoothing',
    'gimbal.follow.deadband_deg': 'Heading follow deadband',
    'gimbal.rate_zoom_scaled': 'Slow gimbal rates with zoom',
    'gimbal.rate_cmd_timeout_s': 'Rate command timeout',
    'video.streams': 'Streams', 'video.streams.<stream>.forward': 'Forward video',
    'video.streams.<stream>.sinks': 'Forward video to',
    'video.rtsp_transport': 'Camera video link', 'video.latency_ms': 'Video jitter buffer',
    'capture.geotag_on_camera': 'Geotag photos', 'media.port': 'Card FTP port',
    'media.cache_mb': 'Thumbnail cache cap',
    'gimbal.rate_max_dps': 'Full deflection rate', 'gimbal.mount': 'Mount', 'ai.install_angle_deg': 'Install angle',
    'gimbal.slew_dps': 'Angle speed',
}
NODE_LABELS = {
    'cameras': 'Cameras', 'ros.domain_id': 'ROS domain', 'ros.local_only': 'Local only',
    'mavlink.camera_definition.http_port': 'Camera definition port',
    'mavlink.camera_definition.host': 'Camera definition address',
    'discovery.enabled': 'Search at start', 'discovery.subnets': 'Subnets searched',
    'discovery.timeout_s': 'Search timeout', 'discovery.name_prefix': 'Name prefix of found cameras',
    'control_plane.path': 'Control socket path', 'web.port': 'Web UI port', 'web.bind': 'Web UI address',
    'web.mjpeg_fps': 'Preview frame rate', 'web.mjpeg_quality': 'Preview quality',
    'recording.folder': 'Media folder',
    'recording.max_mb': 'Folder size cap', 'recording.segment_s': 'Video file length',
    'recording.format': 'Video file type', 'recording.min_free_mb': 'Minimum free space',
}
# Profile settings: the lens each acts on and the heading after it; an empty lens acts on the whole camera.
SETTING_LABELS = {
    'palette': ('thermal', 'palette'), 'awb': ('visible', 'white balance'),
    'record_resolution': ('visible', 'recording resolution'),
    'video.flip_h': ('visible', 'stream horizontal flip'), 'video.flip_v': ('visible', 'stream vertical flip'),
    'video.fps': ('visible', 'stream frame rate'), 'video.gop': ('visible', 'stream keyframe interval'),
    'video.bitrate_kbps': ('visible', 'stream bitrate'),
    'stream.resolution': ('visible', 'stream resolution'), 'stream.encoding': ('visible', 'stream encoding'),
    'image.style': ('visible', 'image style'), 'image.hue': ('visible', 'hue'),
    'image.brightness': ('visible', 'brightness'),
    'image.saturation': ('visible', 'saturation'), 'image.contrast': ('visible', 'contrast'),
    'image.sharpness': ('visible', 'sharpness'), 'image.hdr': ('visible', 'sensor mode'),
    'thermal.auto_shutter_s': ('thermal', 'auto shutter interval'),
    'thermal.scene': ('thermal', 'scene mode'), 'thermal.detail': ('thermal', 'detail enhancement'),
    'thermal.brightness': ('thermal', 'brightness'), 'thermal.contrast': ('thermal', 'contrast'),
    'thermal.spatial_nr': ('thermal', 'spatial noise reduction'),
    'thermal.temporal_nr': ('thermal', 'temporal noise reduction'), 'thermal.gamma': ('thermal', 'gamma'),
    'osd': ('', 'On-screen display'), 'led': ('', 'Camera LED'), 'ai.landing': ('', 'Precise landing detection'),
}
# Names shown for enum values; a value not listed shows as its words.
VALUE_LABELS = {
    'udp': 'UDP', 'tcp': 'TCP', 'auto': 'Automatic', 'none': 'Off', 'mp4': 'MP4', 'mkv': 'MKV',
    'bgr8': 'BGR 8-bit', 'rgb8': 'RGB 8-bit',
    'mono8': 'Mono 8-bit', 'bgra8': 'BGRA 8-bit', 'h264': 'H.264', 'h265': 'H.265', 'hdr': 'HDR', 'line': 'Linear',
    '2k': '2K', '4k': '4K', 'low_temp': 'Low temperature', 'temp_measure': 'Temperature measurement',
    '720p': '720P', '1080p': '1080P', 'large': 'Large tag', 'small': 'Small tag', 'surrounding': 'Surrounding tags',
}
# Names of the two values of a switch the page shows as a choice.
BOOL_LABELS = {'video.reliable': {'true': 'Reliable', 'false': 'Best effort'}}
# Integer settings the camera codes as a choice: the name of each code, from code 0.
INT_CHOICES = {'image.style': ('Custom', 'Standard', 'Bright', 'Vivid')}
# One-line plain hover help of every node key; a camera block repeats some node paths with another meaning.
NODE_HELP = {
    'cameras': 'Camera names; each is also its ROS namespace.',
    'ros.domain_id': ROS_NODE_KEYS[0][2],
    'ros.local_only': ROS_NODE_KEYS[1][2],
    'mavlink.camera_definition.http_port': '',
    'mavlink.camera_definition.host': "Empty: the host's first address.",
    'discovery.enabled': 'Adds the cameras found at start.',
    'discovery.subnets': '',
    'discovery.timeout_s': '',
    'discovery.name_prefix': 'Prefix plus the last address number.',
    'control_plane.path': 'Socket from page to bridge; empty: standard location.',
    'web.port': '',
    'web.bind': '0.0.0.0: every network.',
    'web.mjpeg_fps': '',
    'web.mjpeg_quality': 'Higher uses more bandwidth.',
    'recording.folder': 'One subfolder per camera.',
    'recording.max_mb': '0: no cap.',
    'recording.segment_s': '0: no split.',
    'recording.format': 'MP4 plays widely; MKV is readable after a power cut.',
    'recording.min_free_mb': 'Saving stops below this.',
}
# One-line plain hover help of every camera key and profile setting; '' has none.
PLAIN_HELP = {
    'profile': '',
    'ip': '',
    'transport': '',
    'camera_transport': '',
    'port': '',
    'camera_port': '',
    'top.header_fallback': 'Resends a refused or unanswered command once in the other header case.',
    'top.local_port': 'For a camera replying to one port; empty: any.',
    'zoom.continuous_hz': '',
    'zoom.cmd_timeout_s': '',
    'rangefinder.enabled': 'Reads the laser range every 500 ms.',
    'ros.enabled': '',
    'tf.base_frame': 'Empty: no vehicle attitude or position.',
    'tf.parent_frame': 'Gimbal base frame; axes along the body.',
    'tf.child_frame': 'Turns with the gimbal.',
    'tf.frames.child': 'Publishes Mount frame to Camera frame.',
    'tf.frames.optical': 'Publishes Camera frame to each optical frame.',
    'tf.frames.rangefinder': 'Publishes Camera frame to Rangefinder frame.',
    'tf.world_frame': '',
    'tf.max_age_s': 'An older vehicle pose pauses point tracking and stops earth-frame yaw and heading follow.',
    'ros.namespace': '',
    'ros.names': 'Leading / gives a full name.',
    'ros.off': '',
    'tf.rangefinder_frame': '',
    'video.streams.<stream>.optical_frame': '',
    'video.streams.<stream>.raw': '',
    'video.streams.<stream>.compressed': '',
    'video.streams.<stream>.packets': '',
    'video.streams.<stream>.max_fps': '0: every frame.',
    'video.streams.<stream>.calibration': "Empty: the model's field of view.",
    'video.reliable': 'Reliable resends lost images; Best effort keeps delay low.',
    'video.output_encoding': '',
    'gimbal.track.min_horiz_m': 'Closer than this, yaw holds.',
    'state.position_hold_s': '',
    'mavlink.enabled': 'Presents camera and gimbal to the autopilot.',
    'mavlink.endpoint.port': 'One per camera.',
    'mavlink.camera_component_id': 'PX4 missions address 100.',
    'mavlink.gimbal_component_id': '171 for a second camera.',
    'gimbal.follow.time_constant_s': '0: at once.',
    'gimbal.follow.deadband_deg': '',
    'gimbal.rate_zoom_scaled': '',
    'gimbal.rate_cmd_timeout_s': '',
    'video.streams': '',
    'video.streams.<stream>.forward': 'Off keeps the targets.',
    'video.streams.<stream>.sinks': 'UDP receivers.',
    'video.rtsp_transport': 'UDP: low delay; TCP: resends lost packets.',
    'video.latency_ms': 'Adds this delay.',
    'capture.geotag_on_camera': '',
    'media.port': "Camera card server port; the model's card port, then 2121, then 21 by default.",
    'media.cache_mb': '',
    'gimbal.rate_max_dps': '',
    'gimbal.mount': MOUNT_HELP,
    'ai.install_angle_deg': '',
    'gimbal.slew_dps': '',
    'settings.palette': '',
    'settings.awb': '',
    'settings.image.style': '',
    'settings.image.hue': '',
    'settings.image.brightness': '',
    'settings.image.saturation': '',
    'settings.image.contrast': '',
    'settings.image.sharpness': '',
    'settings.image.hdr': '',
    'settings.thermal.scene': '',
    'settings.thermal.detail': '',
    'settings.thermal.brightness': '',
    'settings.thermal.contrast': '',
    'settings.thermal.spatial_nr': '',
    'settings.thermal.temporal_nr': '',
    'settings.thermal.gamma': '',
    'settings.osd': '',
    'settings.led': '',
    'settings.video.flip_h': '',
    'settings.video.flip_v': '',
    'settings.video.fps': '',
    'settings.video.gop': '',
    'settings.video.bitrate_kbps': '',
    'settings.stream.resolution': 'Applies after a power cycle.',
    'settings.stream.encoding': 'Applies after a power cycle.',
    'settings.record_resolution': '',
    'settings.ai.landing': '',
}
# Label and help of a key on the models where they differ: (model fact of _MODEL_FACTS, path, label, help).
MODEL_TEXTS = (
    ('camera_link', 'transport', 'Gimbal control link', ''),
    ('camera_link', 'port', 'Gimbal control port', ''),
)
# The unit record the bridge writes into a camera block: (path, heading, hover help); only pinned_ip is set by hand.
IDENTITY_FIELDS = (
    ('identity.model', 'Reported model', 'Read only; the bridge records it.'),
    ('identity.last_ip', 'Last address', 'Read only; the bridge records it.'),
    ('identity.last_seen', 'Last seen', 'Read only; the bridge records it.'),
    ('identity.pinned_ip', 'Pinned address', 'Address this camera belongs on; none by default.'),
)
# Hover help of the page controls that are no file key, by the name the page asks for.
PAGE_HELP = {
    'name': 'Letters, digits and _, letter first; part of the default ROS namespace.',
    'include_address': 'Keeps address, ports, ids, ROS names and frames, targets, calibrations.',
}
# Label and hover help of every page control that is no file key, by its element key; '' has none.
CONTROL_TEXTS = (
    ('live', 'live', ''),
    ('camera-select', 'Camera', ''),
    ('strip-link', 'Link', ''),
    ('strip-recording', 'Recording', ''),
    ('strip-range', 'Range', ''),
    ('strip-sd', 'SD card', ''),
    ('strip-host', 'System storage', ''),
    ('last-error', 'Last error', ''),
    ('stream-choice', 'Stream', 'A capture saves every stream shown.'),
    ('preview-img', 'Live preview', ''),
    ('preview-hint', '', ''),
    ('preview-stale', '', ''),
    ('stream-url', 'Stream URL', 'Any number of clients.'),
    ('camera-url', 'Camera URL', 'Each client uses camera link bandwidth.'),
    ('settings-reload', 'Reload from camera', ''),
    ('settings-hint', 'Camera settings not read', ''),
    ('joystick', 'Gimbal joystick', ''),
    ('follow-lock', 'Follow, Lock', 'Follow turns with the vehicle; Lock keeps a fixed heading.'),
    ('btn-center', 'Center gimbal', ''),
    ('btn-point-down', 'Point down', ''),
    ('mount-hoisted', 'Standard', 'Camera hangs below the vehicle.'),
    ('mount-inverted', 'Inverted', 'Camera on top of the vehicle.'),
    ('mount-nose', 'Nose', ''),
    ('angle-yaw', 'Yaw', ''),
    ('angle-pitch', 'Pitch', ''),
    ('angle-send', 'Point to angle', ''),
    ('btn-calibrate', 'Calibrate gimbal', ''),
    ('btn-calibrate-horizontal', 'Calibrate horizontal', ''),
    ('btn-calibrate-vertical', 'Calibrate vertical', ''),
    ('btn-trim-x-minus', 'Trim X minus', ''),
    ('btn-trim-x-plus', 'Trim X plus', ''),
    ('btn-trim-y-minus', 'Trim Y minus', ''),
    ('btn-trim-y-plus', 'Trim Y plus', ''),
    ('btn-trim-z-minus', 'Trim Z minus', ''),
    ('btn-trim-z-plus', 'Trim Z plus', ''),
    ('btn-trim-clear', 'Clear trims', ''),
    ('camcal-enable', 'Calibrate the lens', ''),
    ('camcal-pattern', 'Pattern', ''),
    ('camcal-lens', 'Lens model', ''),
    ('camcal-lens-pinhole', 'Pinhole', 'For most lenses.'),
    ('camcal-lens-fisheye', 'Fisheye', 'For very wide lenses.'),
    ('camcal-unit', 'Inner corners, Squares', ''),
    ('camcal-board-fields', 'Board', ''),
    ('camcal-cols', 'Columns', ''),
    ('camcal-rows', 'Rows', ''),
    ('camcal-square-mm', 'Square size', ''),
    ('camcal-marker-mm', 'Marker size', ''),
    ('camcal-dictionary', 'Dictionary', ''),
    ('btn-camcal-toggle', 'Start calibration', ''),
    ('btn-camcal-apply', 'Apply calibration', ''),
    ('btn-camcal-remove', 'Remove calibration', ''),
    ('btn-camcal-clear', 'Clear frames', ''),
    ('camcal-count', 'Frames kept', ''),
    ('camcal-state', 'Calibration state', ''),
    ('camcal-result', '', ''),
    ('cal-corners', 'Board corners', ''),
    ('cal-library', 'Stored calibrations', ''),
    ('cal-active-download', 'Download', ''),
    ('cal-active-remove', 'Remove calibration', ''),
    ('cal-record-orientation', 'Record orientation', ''),
    ('cal-entry-name', 'Name', ''),
    ('cal-entry-rename', 'Rename', ''),
    ('cal-entry-activate', 'Activate', ''),
    ('cal-entry-download', 'Download', ''),
    ('cal-entry-delete', 'Delete', 'The active file stays.'),
    ('cal-upload-drop', 'Drop a calibration file here', 'Nothing becomes active.'),
    ('cal-upload', 'Upload file', 'Nothing becomes active.'),
    ('cal-upload-name', 'Name', 'Empty: the file name.'),
    ('btn-vignetting', 'Correct thermal vignetting',
     'Lens close to a flat surface of even temperature filling the image, 5 min after power on.'),
    ('target-card', 'Camera SD card', ''),
    ('target-host', 'System storage', ''),
    ('btn-photo', 'Take photo', ''),
    ('btn-record', 'Record', ''),
    ('zoom-step', 'Zoom', ''),
    ('ranging', 'Rangefinder', ''),
    ('btn-range', 'Measure distance', ''),
    ('btn-lens-tele', 'Telephoto lens', ''),
    ('btn-lens-wide', 'Wide lens', ''),
    ('btn-zoom-in', 'Zoom in', ''),
    ('btn-zoom-out', 'Zoom out', ''),
    ('ai-enable', 'On-camera AI', ''),
    ('ai-targets', 'Targets', ''),
    ('ai-landing', 'Landing target', ''),
    ('gateway', 'Gateway', ''),
    ('btn-reboot', 'Reboot camera', ''),
    ('btn-network-reset', 'Reset network settings', ''),
    ('firmware-flash-camera', 'Flash', ''),
    ('firmware-flash-gimbal', 'Flash', ''),
    ('fw-camera-versions', 'Versions', ''),
    ('fw-gimbal-versions', 'Versions', ''),
    ('firmware-drop', 'Drop a firmware file here', ''),
    ('firmware-upload', 'Upload file', ''),
    ('log', 'Action log', ''),
    ('log-clear', 'Clear', ''),
    ('media-folder', 'Media folder', ''),
    ('media-type', 'Type', ''),
    ('media-sort', 'Sort', ''),
    ('media-rescan', 'Rescan', ''),
    ('media-host', 'System storage', ''),
    ('media-card', 'Camera storage', ''),
    ('media-select-all', 'Select all', ''),
    ('media-download', 'Download to this computer', ''),
    ('media-download-browser', '', ''),
    ('media-fetch', 'Copy to system storage', ''),
    ('media-delete', 'Delete', ''),
    ('media-viewer-close', 'Close', ''),
    ('btn-restart', 'Restart to apply', ''),
    ('apply', 'Apply', ''),
    ('discard', 'Discard changes', ''),
    ('reset-all', 'Reset all', ''),
    ('reset-defaults', 'Reset to defaults', ''),
    ('router', 'Router file text', ''),
    ('mavlink-camera', 'Camera', ''),
    ('mavlink-port', CAMERA_LABELS['mavlink.endpoint.port'], PLAIN_HELP['mavlink.endpoint.port']),
    ('mavlink-camera-id', CAMERA_LABELS['mavlink.camera_component_id'], PLAIN_HELP['mavlink.camera_component_id']),
    ('mavlink-gimbal-id', CAMERA_LABELS['mavlink.gimbal_component_id'], PLAIN_HELP['mavlink.gimbal_component_id']),
    ('router-manage', mavlink_router.MANAGE_LABEL, ''),
    ('names-gimbal', 'Gimbal Control / Topics', 'Gimbal topics, services and action. The TF frames stay.'),
    ('names-status', 'Status Information', 'Camera state, settings, zoom, recording and photo topics. The TF frames and '
     'the images stay.'),
    ('router-path', 'Router file', "Empty: the running router's file."),
    ('router-save', 'Save router file', 'The MAVLink router reads the file at its next start.'),
    ('router-restore', 'Restore router file', 'Also unlinks the MAVLink camera.'),
    ('errors-panel', 'Refused values', ''),
    ('service-ros', 'ROS service', ''),
    ('service-mavlink', 'MAVLink service', ''),
    ('service-restart-ros', 'Restart ROS to apply', ''),
    ('service-restart-mavlink', 'Restart MAVLink to apply', ''),
    ('web-apply', 'Apply web UI address', ''),
    ('web-restart', 'Restart web UI to apply', ''),
    ('camera-list', 'Cameras', ''),
    ('btn-add-open', 'Add camera', ''),
    ('add-name', 'Name', PAGE_HELP['name']),
    ('add-profile', 'Camera model', ''),
    ('add-ip', 'IP address', ''),
    ('add-copy-from', 'Copy settings from', 'Address not copied.'),
    ('btn-add', 'Create camera', ''),
    ('btn-add-cancel', 'Cancel', ''),
    ('btn-remove', 'Remove camera', ''),
    ('btn-discover', 'Find cameras', ''),
    ('found-address', 'Add with address', ''),
    ('found-add', 'Add this camera', ''),
    ('profiles-drop', 'Drop saved profiles here', ''),
    ('profile-name', 'Name', ''),
    ('include_address', 'Include address', PAGE_HELP['include_address']),
    ('save-as', 'Save as', ''),
    ('profile-load', 'Load', 'Loads into this camera; keeps its address.'),
    ('profile-load-address', 'Load with address', 'Loads the profile with the address it carries.'),
    ('profile-download', 'Download', ''),
    ('profile-delete', 'Delete', ''),
    ('profiles-download-all', 'Download all', ''),
    ('profiles-download-selected', 'Download selected', ''),
)
# Type and greyed example of each page input that is no file key; a field accepts only its type.
CONTROL_INPUTS = {
    'add-name': {'type': 'name', 'example': 'nose_cam'},
    'add-ip': {'type': 'ipv4', 'example': '192.168.144.25'},
    'gateway': {'type': 'ipv4', 'example': '192.168.144.1', 'host': address_change.GATEWAY_HOST},
    'profile-name': {'type': 'text', 'example': 'survey day'},
    'angle-yaw': {'type': 'float', 'example': '-30'},
    'angle-pitch': {'type': 'float', 'example': '-30'},
}
# An example entry an empty field shows greyed while it has the focus; never a default.
EXAMPLES = {
    'ip': '192.168.144.25', 'port': '5000', 'camera_port': '8100',
    'zoom.continuous_hz': '10', 'zoom.cmd_timeout_s': '1.0',
    'tf.base_frame': 'uav/base_link', 'tf.parent_frame': 'gimbal_mount', 'tf.child_frame': 'nose_cam_link',
    'tf.world_frame': 'odom', 'tf.max_age_s': '0.5', 'ros.namespace': '/uav/front_camera',
    'tf.rangefinder_frame': 'nose_rangefinder', 'video.streams.<stream>.optical_frame': 'nose_cam_optical',
    'video.streams.<stream>.max_fps': '10', 'gimbal.track.min_horiz_m': '5', 'state.position_hold_s': '10',
    'mavlink.endpoint.port': '14582', 'gimbal.follow.time_constant_s': '0.5',
    'gimbal.follow.deadband_deg': '2', 'gimbal.rate_cmd_timeout_s': '1.0', 'video.streams.<stream>.sinks': SINK_EXAMPLE,
    'video.latency_ms': '200', 'media.cache_mb': '200', 'media.port': '2121', 'gimbal.rate_max_dps': '30',
    'ai.install_angle_deg': '45', 'gimbal.slew_dps': '20',
    'recording.folder': '/media/nvme/skydroid_media', 'recording.max_mb': '20000', 'recording.segment_s': '300',
    'recording.min_free_mb': '1000', 'mavlink.camera_definition.http_port': '8788',
    'mavlink.camera_definition.host': '192.168.144.20', 'web.port': '8790', 'web.bind': '127.0.0.1',
    'web.mjpeg_fps': '5', 'web.mjpeg_quality': '60', 'discovery.subnets': '198.51.100.0/24',
    'discovery.timeout_s': '0.5', 'discovery.name_prefix': 'front', 'ros.domain_id': '42',
}
_UNIT_SUFFIXES = (('_dps2', 'deg/s²'), ('_dps', 'deg/s'), ('_hz', 'Hz'), ('_ms', 'ms'), ('_mb', 'MB'), ('_deg', 'deg'),
                  ('_kbps', 'kbit/s'), ('_s', 's'), ('_m', 'm'))
_UNITS = {'web.mjpeg_fps': 'fps', 'web.mjpeg_quality': '%', 'video.fps': 'fps', 'video.gop': 'frames',
          'video.streams.<stream>.max_fps': 'fps', 'zoom.continuous_hz': 'steps/s'}


def key_unit(path: str) -> str:
    """Unit of a key from its name suffix, '' for a unitless key."""
    if path in _UNITS:
        return _UNITS[path]
    last = path.rsplit('.', 1)[-1]
    return next((u for suffix, u in _UNIT_SUFFIXES if last.endswith(suffix) and len(last) > len(suffix)), '')


def setting_label(key: str, profile=None) -> tuple:
    """(label, lens) of a profile setting; the lens prefix names the lens the setting writes."""
    if key == 'led' and gimbal_led(profile):
        return GIMBAL_LED_TEXT[0], ''
    lens, text = SETTING_LABELS.get(key, ('', key.rsplit('.', 1)[-1].replace('_', ' ')))
    if lens:
        return f'{lens.capitalize()} {text}', lens
    return text[:1].upper() + text[1:], ''


# Label and help of the LED setting of a model whose AT link drives the gimbal LED alone (C20).
GIMBAL_LED_TEXT = ('Gimbal LED', '')


def gimbal_led(profile) -> bool:
    """True when the profile's LED setting drives the LED of the gimbal, not of a camera body."""
    functions = (getattr(profile, 'at', None) or {}).get('functions', ()) or ()
    return 'gimbal_led' in functions and 'led' not in functions


# Headings of the camera block mappings a model may lack as a whole.
GROUP_LABELS = {'zoom': 'Zoom options', 'rangefinder': 'Rangefinder', 'thermal': 'Thermal options',
                'capture': 'Photo options', 'media': 'Camera card', 'identity': 'Camera identity'}
_STREAM_PATH = re.compile(r'^video\.streams\.(?P<stream>[^.]+)(?:\.(?P<sub>[^.]+))?(?:\.(?P<index>\d+))?$')


def camera_key_label(path: str) -> str:
    """The heading of a camera block key path as the page names it; never the path itself."""
    if path in CAMERA_LABELS:
        return CAMERA_LABELS[path]
    if path.startswith('settings.'):
        return setting_label(path[len('settings.'):])[0]
    if path.startswith('recording.') and path[len('recording.'):] in TARGET_LABELS:
        return TARGET_LABELS[path[len('recording.'):]]
    m = _STREAM_PATH.match(path)
    if m:
        head = m.group('stream').replace('_', ' ').capitalize() + ' stream'
        sub = CAMERA_LABELS.get(f'video.streams.{STREAM_PLACEHOLDER}.{m.group("sub")}') if m.group('sub') else ''
        if m.group('sub') and not sub:
            sub = _fallback_label(m.group('sub'))
        text = f'{head} {sub[:1].lower() + sub[1:]}' if sub else head
        return f'{text} {int(m.group("index")) + 1}' if m.group('index') else text
    label = next((lab for p, lab, _ in IDENTITY_FIELDS if p == path), None) or GROUP_LABELS.get(path)
    return label or _fallback_label(path)


def fleet_path_label(path: str, cameras) -> str:
    """'front Angle speed' of a path under ros__parameters, the node key heading for a node path."""
    head, _, rest = path.partition('.')
    if head in cameras:
        return f'{head} {camera_key_label(rest)}' if rest else head
    return NODE_LABELS.get(path) or _fallback_label(path)


_YAML_LEAD = re.compile(r'(?i)(true|false):?\s+')
# A first word followed by /, : or . is a topic, URL or key, kept as written.
_PLAIN_WORD = re.compile(r'[a-z]+\b(?![/:.])')
_INTERVAL = re.compile(r',?\s*(?:in\s+)?(?:[\[(]\s*-?\d[\d.]*\s*,\s*-?\d[\d.]*\s*[\])]|-?\d[\d.]*\.\.-?\d[\d.]*)')


def plain_meaning(meaning: str) -> str:
    """A template comment as help: a leading YAML true dropped, false as Off, a plain first word capitalised."""
    text = meaning or ''
    m = _YAML_LEAD.match(text)
    if m:
        text = ('Off: ' if m.group(1).lower() == 'false' else '') + text[m.end():]
    return text[:1].upper() + text[1:] if _PLAIN_WORD.match(text) else text


def _without_bounds(text: str, unit: str) -> str:
    """text without the interval and the trailing unit a template comment states; the appended range carries both."""
    units = sorted({unit, unit.replace('²', '2')} - {''})
    after = r'(?:\s+(?:' + '|'.join(map(re.escape, units)) + r'))?' if units else ''
    text = re.sub(_INTERVAL.pattern + after, '', text).rstrip(' ,;')
    for u in units:
        if text.endswith(f', {u}'):
            text = text[:-len(u) - 2]
    return text


def key_help(path: str, meaning: str, rng=None, unit: str = '', min_exclusive: bool = False,
             node: bool = False) -> str:
    """Hover help of a key: its plain description, then the range of a number; never the key path."""
    # A help entry of '' means no description; the key's comment applies only without an entry.
    table = NODE_HELP if node and path in NODE_HELP else PLAIN_HELP
    text = (table[path] if path in table else plain_meaning(meaning)).rstrip('.')
    span = range_text(rng, unit, min_exclusive)
    if span and not _states_range(text, rng):
        text = _without_bounds(text, unit)
        text = f'{text}. {span}' if text else span
    return f'{text}.' if text else ''


def _number_text(v) -> str:
    return f'{v:g}' if isinstance(v, float) else str(v)


def range_span(rng, unit: str = '', min_exclusive: bool = False) -> str:
    """'0 to 255 Hz' of a [low, high] range, None for an open end; '' without a bound."""
    if not isinstance(rng, (list, tuple)) or len(rng) != 2 or (rng[0] is None and rng[1] is None):
        return ''
    lo, hi = rng
    tail = f' {unit}' if unit else ''
    if lo is not None and hi is not None and min_exclusive:
        return f'above {_number_text(lo)} and up to {_number_text(hi)}{tail}'
    if lo is not None and hi is not None:
        return f'{_number_text(lo)} to {_number_text(hi)}{tail}'
    if lo is not None:
        return f'above {_number_text(lo)}{tail}' if min_exclusive else f'{_number_text(lo)}{tail} or more'
    return f'up to {_number_text(hi)}{tail}'


def range_text(rng, unit: str = '', min_exclusive: bool = False) -> str:
    """'Range 0 to 255 Hz' of a [low, high] range, None for an open end; '' without a bound."""
    span = range_span(rng, unit, min_exclusive)
    return f'Range {span}' if span else ''


def _states_range(text: str, rng) -> bool:
    """True when the description already names both bounds of the range in words."""
    if not isinstance(rng, (list, tuple)) or len(rng) != 2 or None in rng:
        return False
    lo, hi = (_number_text(v) for v in rng)
    return f'{lo} to {hi}' in text


def value_label(value) -> str:
    """The name a select shows for an enum value: VALUE_LABELS, else its words."""
    text = str(value)
    if text in VALUE_LABELS:
        return VALUE_LABELS[text]
    words = text.replace('_', ' ').strip()
    return words[:1].upper() + words[1:]


def setting_value_labels(key: str, setting) -> Optional[dict]:
    """{value: name} of an enum setting or of an integer the camera codes as a choice; None for any other."""
    if getattr(setting, 'type', None) == 'enum' and getattr(setting, 'values', None):
        return {v: value_label(v) for v in setting.values}
    names = INT_CHOICES.get(key)
    rng = getattr(setting, 'range', None)
    if names and getattr(setting, 'type', None) == 'int' and rng:
        return {str(v): names[v] for v in range(int(rng[0]), int(rng[1]) + 1) if 0 <= v < len(names)}
    return None


def _key_facts() -> dict:
    """Allowed values, ranges and list item kinds the validators and consumers of each key accept."""
    from . import camera
    enums = {
        'transport': profiles_mod.TRANSPORT_KINDS, 'camera_transport': profiles_mod.TRANSPORT_KINDS,
        'gimbal.mount': tuple(camera.MOUNTS),
        'video.rtsp_transport': ('tcp', 'udp', 'auto'), 'video.output_encoding': ('bgr8', 'rgb8', 'mono8', 'bgra8'),
        'recording.format': RECORDING_FORMATS,
    }
    facts: dict = {k: {'type': 'enum', 'allowed': list(v)} for k, v in enums.items()}
    facts['gimbal.mount']['labels'] = {m: MOUNT_LABELS[m] for m in camera.MOUNTS}
    for k in CAMERA_PORT_KEYS + ('mavlink.camera_definition.http_port',):
        facts[k] = {'range': _PORT_RANGE}
    facts['mavlink.endpoint.port'] = {'range': list(mavlink_router.LISTEN_PORT_RANGE)}
    facts.update({
        'mavlink.camera_component_id': {'choices': list(CAMERA_COMPONENT_IDS)},
        'mavlink.gimbal_component_id': {'choices': list(GIMBAL_COMPONENT_IDS)},
        # The template writes whole degrees; the camera view sends decimals.
        'ai.install_angle_deg': {'type': 'float', 'range': [20, 60]},
        # The upper bound is the model's: rate_max_range.
        'gimbal.rate_max_dps': {'range': [1, None]},
        # The validator refuses 0 and the form has no open bound; below 0.1 fps a preview shows nothing.
        'web.mjpeg_fps': {'range': [0.1, 30]},
        'web.mjpeg_quality': {'range': [1, 100]},
        'web.port': {'range': _PORT_RANGE},
        'ip': {'type': 'ipv4'},
        'web.bind': {'type': 'ipv4'},
        'mavlink.camera_definition.host': {'type': 'ipv4'},
        'video.streams.<stream>.sinks': {'type': 'list', 'item': 'sink'},
        'video.streams.<stream>.max_fps': {'type': 'float', 'range': [0, None]},
        # A prefill is the value an empty key takes; <camera> is the camera name and <stream> the stream.
        'ros.namespace': {'type': 'str', 'prefill': ROS_NAMESPACE},
        'ros.names': {'type': 'names'},
        'ros.off': {'type': 'names_off'},
        'tf.parent_frame': {'prefill': ros_naming.PARENT_FRAME},
        'tf.child_frame': {'prefill': f'<camera>_{ros_naming.CHILD_SUFFIX}'},
        'tf.rangefinder_frame': {'type': 'str', 'prefill': '<camera>_rangefinder'},
        'video.streams.<stream>.optical_frame': {'type': 'str', 'prefill': '<camera>_<stream>_optical'},
        'discovery.subnets': {'type': 'list', 'item': 'subnet'},
        'discovery.timeout_s': {'range': [0, DISCOVERY_TIMEOUT_MAX_S], 'min_exclusive': True},
        'ros.domain_id': {'type': 'int', 'range': list(ROS_DOMAIN_RANGE)},
        'ros.local_only': {'type': 'bool'},
        'cameras': {'type': 'list', 'item': 'name'},
        'recording.segment_s': {'range': list(RECORDING_SEGMENT_RANGE)},
        'recording.max_mb': {'range': [0, None]},
        'recording.min_free_mb': {'range': [0, None]},
        'media.port': {'range': _PORT_RANGE},
        'media.cache_mb': {'range': [1, None]},
    })
    return facts


def commented_keys(text: str) -> list:
    """(path parts, value or _MISSING for a mapping, meaning, commented out) of every key line with a comment."""
    out = []
    stack: list = []
    for line in text.splitlines():
        m = _KEY_LINE.match(line)
        if m is None:
            continue
        rest = m.group('rest') or ''
        parts = _COMMENT_SPLIT.split(rest, maxsplit=1)
        value_text, meaning = parts[0].strip(), (parts[1].strip() if len(parts) > 1 else '')
        commented = m.group('hash') is not None
        if commented and not meaning:
            continue
        # A commented-out key sits at its # column; spaces past '# ' nest it under a commented-out mapping.
        indent = len(m.group('indent')) + (len(m.group('hash')) - 2 if commented else 0)
        while stack and stack[-1][0] >= indent:
            stack.pop()
        path = [k for _, k in stack] + [m.group('key')]
        if value_text == '':
            out.append((path, _MISSING, meaning, commented))
            stack.append((indent, m.group('key')))
            continue
        try:
            value = yaml.safe_load(value_text)
        except yaml.YAMLError:
            value = value_text
        out.append((path, value, meaning, commented))
    return out


def _value_type(value) -> str:
    if isinstance(value, bool):
        return 'bool'
    if isinstance(value, int):
        return 'int'
    if isinstance(value, float):
        return 'float'
    if isinstance(value, list):
        return 'list'
    return 'text'


def _list_item(value) -> str:
    items = [v for v in value or [] if v is not None]
    if items and all(_is_number(v) for v in items):
        return 'float'
    return 'text'


def section_of(path: str) -> str:
    """The configuration page section of a camera key: the section of its longest matching path prefix."""
    best = ('', 'Camera')
    for prefix, section in _SECTION_PREFIXES:
        if (path == prefix or path.startswith(prefix + '.')) and len(prefix) > len(best[0]):
            best = (prefix, section)
    return best[1]


def _under(path: str, prefixes) -> bool:
    return any(path == p or path.startswith(p + '.') for p in prefixes)


def _schema_key(path: str, value, meaning: str, commented: bool, facts: dict, basic: frozenset) -> dict:
    node = basic is _BASIC_NODE
    labels = NODE_LABELS if node else CAMERA_LABELS
    key = {'path': path, 'type': _value_type(value), 'default': None if commented else value,
           'allowed': None, 'range': None, 'meaning': meaning,
           'basic': path in basic,
           'label': labels.get(path) or _fallback_label(path), 'unit': key_unit(path),
           'help': key_help(path, meaning, node=node), 'hidden': path in _HIDDEN_KEYS,
           'section': node_section(path) if node else section_of(path)}
    if STREAM_PLACEHOLDER in path:
        # The heading of each stream's rows; <Stream> is the stream name with a capital first letter.
        key.update(per_stream=True, group=STREAM_GROUP)
    if path in EXAMPLES:
        key['example'] = EXAMPLES[path]
    if path in BOOL_LABELS:
        key['labels'] = dict(BOOL_LABELS[path])
    if key['type'] == 'list':
        key['item'] = _list_item(value)
    if key['type'] in ('int', 'float') and path.endswith(_NONNEGATIVE_SUFFIXES):
        key['range'] = [0, None]
    key.update(copy.deepcopy(facts.get(path, {})))
    if key['type'] != 'list':
        key.pop('item', None)
    if key['type'] in ('int', 'float') and key.get('range'):
        key['help'] = key_help(path, meaning, rng=key['range'], unit=key['unit'],
                               min_exclusive=bool(key.get('min_exclusive')), node=node)
    if key['type'] == 'enum' and key.get('allowed') and not key.get('labels'):
        key['labels'] = {v: value_label(v) for v in key['allowed']}
    return key


def _fallback_label(path: str) -> str:
    """A heading for a key no label table names: its last part in words, never the key path."""
    last = path.rsplit('.', 1)[-1]
    for suffix, _ in _UNIT_SUFFIXES:
        if last.endswith(suffix) and len(last) > len(suffix):
            last = last[:-len(suffix)]
            break
    words = last.replace('_', ' ').strip()
    return words[:1].upper() + words[1:]


def jsonable_text(value) -> str:
    return json.dumps(jsonable(value), separators=(', ', ': '))


def _expand(path: list, value, meaning: str, commented: bool) -> list:
    """zoom_factor-style flow mappings become one key per field, each carrying the mapping's meaning; an empty
    mapping such as ros.names is one key."""
    if isinstance(value, dict) and value:
        return [(path + [str(k)], v, meaning, commented) for k, v in value.items()]
    return [(path, value, meaning, commented)]


# Template keys that are no field of the configuration page; another control or the bridge sets each.
_TEMPLATE_SKIPPED = {'camera': ('name', 'origin', 'settings', 'identity', 'recording', 'gimbal.follow_mode',
                                'ai.local_port'),
                     'node': ()}
# Node keys a service switch or the router section writes: no field of the Node tab.
_NODE_CONTROL_KEYS = ('ros.enabled', 'mavlink.enabled', ROUTER_CONF_KEY, ROUTER_MANAGE_KEY)
# Camera keys of the MAVLink link, which the Node tab sets: no field of the camera settings.
_MAVLINK_LINK_KEYS = (config_store.MAVLINK_LINK_KEY, 'mavlink.endpoint.port', 'mavlink.camera_component_id',
                      'mavlink.gimbal_component_id')


def _template_body(text: str) -> str:
    """A template without its header comment lines."""
    lines = text.splitlines()
    i = 0
    while i < len(lines) and lines[i].startswith('#'):
        i += 1
    return '\n'.join(lines[i:])


def _template_keys(kind: str, text: str, facts: dict) -> dict:
    """{path: schema key} of every key line of a package template, commented-out keys included, in file order."""
    camera = kind == 'camera'
    basic = _BASIC_CAMERA if camera else _BASIC_NODE
    retired = RETIRED_CAMERA_KEYS if camera else config_store.NODE_FILE_RETIRED_KEYS
    out: dict = {}
    for parts, value, meaning, commented in commented_keys(_template_body(text)):
        rel = list(parts)
        if camera and len(rel) >= 3 and rel[:2] == ['video', 'streams']:
            rel = rel[:2] + [STREAM_PLACEHOLDER] + rel[3:]
        if value is _MISSING:
            if camera and rel == ['video', 'streams']:
                value = []
            else:
                continue
        for sub, v, mean, com in _expand(rel, value, meaning, commented):
            path = '.'.join(sub)
            if _under(path, _TEMPLATE_SKIPPED[kind]) or _under(path, retired):
                continue
            out.setdefault(path, _schema_key(path, v, mean, com, facts, basic))
    return out


def _camera_and_node_keys(facts: dict) -> tuple:
    """(node keys, {path: camera key}) of the package node and camera templates."""
    node = _template_keys('node', config_store.template_text('node'), facts)
    camera = _template_keys('camera', config_store.template_text('camera'), facts)
    for path in _NODE_CONTROL_KEYS:
        if path in node:
            node[path]['hidden'] = True
    for path in _MAVLINK_LINK_KEYS:
        if path in camera:
            camera[path].update(hidden=True, basic=False)
    node = _with_ros_keys(_with_web_keys(node, facts), facts)
    for sub, (default, meaning) in _STREAM_KEYS.items():
        path = f'video.streams.{STREAM_PLACEHOLDER}.{sub}'
        if path not in camera:
            camera[path] = _schema_key(path, default, meaning, False, facts, _BASIC_CAMERA)
    for path in _FROM_PROFILE:
        if path in camera:
            # A template value is one model's; the field shows each model's own value.
            camera[path]['default'] = None
    if 'video.streams' in camera:
        # Every profile stream runs: the form tunes each one and offers no add, remove or on and off.
        camera['video.streams'].update(type='streams', default=[], fixed=True)
        camera['video.streams'].pop('item', None)
    calibration = 'video.streams.' + STREAM_PLACEHOLDER + '.calibration'
    if calibration in camera:
        camera[calibration].update(type='calibration', default='')
    camera = _with_camera_link_keys(camera, facts)
    for path, key in camera.items():
        hit = next((req for prefix, req in _KEY_REQUIRES if path == prefix or path.startswith(prefix + '.')), '')
        if hit:
            key['requires'] = hit
        if path in CAMERA_WRITE:
            key['camera_write'] = CAMERA_WRITE[path]
    return list(node.values()), camera


_MODEL_BLOCKS: dict = {}


def _model_block(name: str, model: Optional[str] = None) -> Optional[dict]:
    """The camera keys a new camera of the model starts with, from the store; model, a model string the camera
    answers, takes its variant of the profile file; None for a profile it cannot load."""
    try:
        path = profiles_mod._resolve(name)
        stamp = (str(path), path.stat().st_mtime_ns, config_store.template_text('camera'))
    except (OSError, ValueError):
        return None
    held = _MODEL_BLOCKS.get((name, model or None))
    if held is None or held[0] != stamp:
        try:
            block = config_store.model_defaults(name, model or None).block
        except Exception as e:
            log.warning(f'schema  {name} model defaults unread: {e}')
            return None
        if len(_MODEL_BLOCKS) >= VARIANTS_HELD:
            _MODEL_BLOCKS.clear()
        held = _MODEL_BLOCKS[(name, model or None)] = (stamp, block)
    return held[1]


def _model_value(block: Optional[Mapping], path: str):
    """The value a model block gives a schema key path; a <stream> key takes the first stream that carries it."""
    if block is None:
        return None
    parts = path.split('.')
    if STREAM_PLACEHOLDER not in parts:
        return get_path(block, path, None)
    i = parts.index(STREAM_PLACEHOLDER)
    streams = get_parts(block, tuple(parts[:i]), None)
    for entry in (streams.values() if isinstance(streams, Mapping) else ()):
        value = get_parts(entry, tuple(parts[i + 1:]), None) if isinstance(entry, Mapping) else None
        if value is not None:
            return value
    return None


def _with_model_defaults(camera: dict, profiles: Mapping) -> None:
    """Each camera key whose default differs between models states the default of every model."""
    blocks = {n: _model_block(n) for n in profiles}
    stated = {n: profile_defaults(p) for n, p in profiles.items()}
    for path, key in camera.items():
        if path in ('profile', 'video.streams'):
            continue
        values = {}
        for n in profiles:
            value = _model_value(blocks[n], path)
            if value is None and blocks[n] is None:
                value = stated[n].get(path)
            values[n] = jsonable(value)
        carried = [v for v in values.values() if v is not None]
        if path in _FROM_PROFILE or any(not _same_tree(v, key['default']) for v in carried):
            key.update(default=None, from_profile=True, profile_defaults=values)


def _with_camera_link_keys(camera: dict, facts: dict) -> dict:
    """camera keys with camera_port and camera_transport after transport, from the profile like port."""
    out: dict = {}
    for path, key in camera.items():
        if path in _CAMERA_LINK_KEYS:
            continue
        out[path] = key
        if path == 'transport':
            for link, (kind, meaning) in _CAMERA_LINK_KEYS.items():
                own = camera.get(link) or _schema_key(link, None, meaning, True, facts, _BASIC_CAMERA)
                own.update(type=facts.get(link, {}).get('type', kind), default=None, from_profile=True)
                out[link] = own
    return out


def _with_ros_keys(node: dict, facts: dict) -> dict:
    """node keys with the ROS domain and local only keys first, whether or not the package file carries their lines."""
    out = {path: node.get(path) or _schema_key(path, default, meaning, False, facts, _BASIC_NODE)
           for path, default, meaning in ROS_NODE_KEYS}
    out.update((path, key) for path, key in node.items() if path not in out)
    return out


def _with_web_keys(node: dict, facts: dict) -> dict:
    """node keys with every WEB_KEYS entry in place of the web keys, at the position of the first web key."""
    web = {path: node.get(path) or _schema_key(path, default, meaning, False, facts, _BASIC_NODE)
           for path, default, meaning in WEB_KEYS}
    out: dict = {}
    for path, key in node.items():
        if path.startswith('web.'):
            out.update(web)
            if path not in web:
                out[path] = key
        else:
            out[path] = key
    out.update(web)
    return out


def ptz_names(profile) -> list:
    """PTZ names the profile answers: ptz_codes, else up, down and center when direction-only, else every code."""
    from . import camera as camera_mod, top_protocol
    if 'PTZ' not in (getattr(profile, 'supports', set()) or set()):
        return []
    codes = getattr(profile, 'ptz_codes', None)
    if codes is not None:
        return list(codes)
    if str(getattr(profile, 'model', '')).lower() in camera_mod.PTZ_DIRECTION_ONLY_MODELS:
        return list(camera_mod.PTZ_DIRECTION_CODES)
    return list(top_protocol.PTZ_CODES)


def _profile_setting_meanings(name: str) -> dict:
    try:
        path = profiles_mod._resolve(name)
        text = path.read_text(encoding='utf-8')
    except (OSError, ValueError):
        return {}
    return {parts[1]: meaning for parts, _, meaning, _ in commented_keys(text)
            if len(parts) == 2 and parts[0] == 'settings'}


def camera_link(profile) -> bool:
    """True when the profile defines camera_transport, a camera control link apart from the gimbal link."""
    return getattr(profile, 'camera_transport_kind', None) is not None


def profile_defaults(profile) -> dict:
    """Value of each profile-supplied camera key when the block leaves it out; None where the profile states none."""
    link = camera_link(profile)
    out = {
        'ip': getattr(profile, 'default_ip', None) or None,
        'port': getattr(profile, 'port', None),
        'transport': getattr(profile, 'transport_kind', None),
        'camera_port': getattr(profile, 'camera_port', None) if link else None,
        'camera_transport': getattr(profile, 'camera_transport_kind', None) if link else None,
    }
    return {k: jsonable(v) for k, v in out.items()}


def mount_schema(profile) -> Optional[dict]:
    """The Mount control of a model: its gimbal.mount values with labels, and the install angle on a nose install."""
    from . import camera as camera_mod
    options = camera_mod.mount_choices(profile)
    if not options:
        return None
    out = {'label': CAMERA_LABELS['gimbal.mount'], 'options': list(options), 'default': options[0],
           'labels': {m: MOUNT_LABELS[m] for m in options}, 'install_angle': None,
           'help': MOUNT_HELP}
    if 'nose' in options:
        out['install_angle'] = install_angle_schema(profile)
    return out


def install_angle_schema(profile) -> dict:
    """The Install angle field of a model: label, unit, the profile default, range, example and help."""
    from . import camera as camera_mod
    angle = getattr(profile, 'install_angle_deg', None) or camera_mod.INSTALL_ANGLE_DEFAULT_DEG
    rng = list(camera_mod.INSTALL_ANGLE_DEG)
    return {'label': CAMERA_LABELS['ai.install_angle_deg'], 'unit': 'deg', 'default': float(angle), 'range': rng,
            'example': number_example(rng, float(angle), False),
            'help': key_help('ai.install_angle_deg', '', rng=rng, unit='deg')}


def angle_fraction_refusal(value) -> Optional[tuple]:
    """(condition, way out) of an install angle that is not whole degrees; None for whole degrees."""
    from . import camera as camera_mod
    if not _is_number(value) or float(value).is_integer():
        return None
    lo, hi = camera_mod.INSTALL_ANGLE_DEG
    return f'{_number_text(value)} not whole degrees', f'Enter a whole number from {lo:g} to {hi:g}'


def has_install_angle(profile) -> bool:
    """True on a model whose AI channel takes the install angle."""
    return profiles_mod.NOSE_AI_FUNCTION in ((getattr(profile, 'ai', None) or {}).get('functions', ()))


def angle_alone(profile) -> bool:
    """True on a model with the AI install angle and no Nose mount: the angle is written by itself."""
    from . import camera as camera_mod
    return has_install_angle(profile) and 'nose' not in camera_mod.mount_choices(profile)


def _reported_angle(h) -> Optional[float]:
    """The install angle the camera reports, None while it reports none."""
    angle = (_state_of(getattr(h, 'camera', None)) or {}).get('install_angle_deg') if h is not None else None
    return float(angle) if _is_number(angle) else None


# Settings whose profiles differ only in the range: the plain help, and the tail a range from 0 adds.
RANGED_SETTING_HELP = {'thermal.auto_shutter_s': ('', '0: off.')}


def _setting_meaning(key: str, setting, meaning: str) -> str:
    """The help text of a profile setting before its range: one text per key, else the profile comment."""
    if key not in RANGED_SETTING_HELP:
        return meaning
    text, zero = RANGED_SETTING_HELP[key]
    rng = getattr(setting, 'range', None)
    return text + (zero if rng and rng[0] == 0 else '')


def setting_section(key: str) -> str:
    """The camera view section of a profile setting: Video or Image, never Manual operation."""
    if key in ('osd', 'led', 'record_resolution') or key.startswith(('video.', 'stream.')):
        return 'Video'
    return 'Image'


def setting_choices(setting) -> Optional[list]:
    """The values of an integer setting with few valid values, a drop-down of them; None for any other setting."""
    if getattr(setting, 'type', None) != 'int':
        return None
    values = getattr(setting, 'values', None)
    if values:
        try:
            return [int(v) for v in values]
        except (TypeError, ValueError):
            return None
    rng = getattr(setting, 'range', None)
    if rng and int(rng[1]) - int(rng[0]) + 1 <= CHOICES_MAX:
        return list(range(int(rng[0]), int(rng[1]) + 1))
    return None


# Model facts the label and help of MODEL_TEXTS turn on.
_MODEL_FACTS = {'camera_link': camera_link}


IP_WRITE_HELP = "A change sets the camera's own address."


def model_keys(profile) -> dict:
    """{path: {label, help, range, hidden}} of each camera key the model labels, bounds or places apart."""
    out: dict = {}
    for fact, path, label, help_text in MODEL_TEXTS:
        if _MODEL_FACTS[fact](profile):
            out[path] = {'label': label, 'help': help_text}
    rng = rate_max_range(profile)
    if rng:
        unit = key_unit('gimbal.rate_max_dps')
        out['gimbal.rate_max_dps'] = {'range': rng, 'help': key_help('gimbal.rate_max_dps', '', rng=rng, unit=unit)}
    if _capabilities(profile).get('can_change_address'):
        out['ip'] = {'help': IP_WRITE_HELP}
    choices = link_choices(profile)
    if choices and choices != 'any':
        out['transport'] = {'allowed': list(dict.fromkeys(k for k, _ in choices))}
        # Each port once: two links of a model may share a port (UDP and TCP 5000 on the C10).
        out['port'] = {'choices': list(dict.fromkeys(p for _, p in choices))}
    mount = mount_schema(profile)
    if mount:
        out['gimbal.mount'] = {'choices': mount['options'], 'labels': mount['labels'], 'help': mount['help']}
    if has_install_angle(profile):
        angle = install_angle_schema(profile)
        # The AI channel sends whole degrees.
        out['ai.install_angle_deg'] = dict({k: angle[k] for k in ('default', 'range', 'example', 'help')}, type='int')
    return out


# Settings the mount writes on a model with mount modes: the mount change sets both flips, so no page offers them.
MOUNT_SET_SETTINGS = ('video.flip_h', 'video.flip_v')


def offered_setting(key: str, profile) -> bool:
    """True when the pages offer the profile setting key on the model."""
    if key in RETIRED_SETTINGS or key in DROPPED_SETTINGS:
        return False
    return not (key in MOUNT_SET_SETTINGS and flips_follow_mount(profile))


def flips_follow_mount(profile) -> bool:
    """True when a mount change writes both stream flips; the nose mount writes the install angle and no flip."""
    return any(m != 'nose' for m in (getattr(profile, 'mount_modes', None) or ()))


def number_example(rng, default, integer: bool) -> Optional[str]:
    """A greyed example inside rng that is not default: the middle of the range, else a value beside it."""
    if not isinstance(rng, (list, tuple)) or len(rng) != 2 or not all(_is_number(v) for v in rng):
        return None
    lo, hi = rng
    if hi <= lo:
        return None
    mid = (lo + hi) / 2
    candidates = [mid, lo + (hi - lo) / 4, hi - (hi - lo) / 4, lo, hi]
    for v in candidates:
        v = round(v) if integer else round(v, 1)
        if lo <= v <= hi and v != default:
            return _number_text(int(v) if integer else float(v))
    return None


_ENTRIES: dict = {}


def _variant_entry(name: str, profile) -> dict:
    """profile_schema of a variant profile, built once per profile object: status polls request it twice a second."""
    key = (name, id(profile))
    held = _ENTRIES.get(key)
    if held is None or held[0] is not profile:
        if len(_ENTRIES) >= VARIANTS_HELD:
            _ENTRIES.clear()
        held = _ENTRIES[key] = (profile, profile_schema(name, profile))
    return held[1]


def profile_schema(name: str, profile) -> dict:
    from . import camera as camera_mod
    meanings = _profile_setting_meanings(name)
    settings = []
    for key, s in (getattr(profile, 'settings', {}) or {}).items():
        if not offered_setting(key, profile):
            continue
        label, lens = setting_label(key, profile)
        rng = list(s.range) if s.range else None
        labels = setting_value_labels(key, s)
        entry = {'key': key, 'path': 'settings.' + key, 'type': s.type, 'default': s.default,
                 'allowed': list(s.values) if s.values else None, 'range': rng, 'tag': s.tag,
                 'meaning': meanings.get(key, ''), 'section': setting_section(key),
                 'label': label, 'lens': lens, 'unit': key_unit(key), 'labels': labels,
                 'help': key_help('settings.' + key, _setting_meaning(key, s, meanings.get(key, '')),
                                  rng=rng if s.type == 'int' and key not in INT_CHOICES else None, unit=key_unit(key))}
        if key in INT_CHOICES and labels:
            # A named select: the values stay the camera's codes, posted as numbers.
            entry.update(type='enum', allowed=[int(v) for v in labels], value_type='int')
        elif choices := setting_choices(s):
            entry['choices'] = choices
        elif s.type in ('int', 'float') and rng:
            example = number_example(rng, s.default, s.type == 'int')
            if example is not None:
                entry['example'] = example
        settings.append(entry)
    kind = zoom_kind(profile)
    caps = _capabilities(profile)
    table = getattr(profile, 'streams', {}) or {}
    streams = list(table)
    ptz = ptz_names(profile)
    caps.update({
        'zoom_kind': kind, 'streams': streams,
        'supports': sorted(getattr(profile, 'supports', set()) or ()),
        'settings': [s['key'] for s in settings],
        'ai_functions': list((getattr(profile, 'ai', {}) or {}).get('functions', ())),
        'ptz': ptz,
        CAMERA_LINK_CAP: camera_link(profile),
        'mount_modes': list(getattr(profile, 'mount_modes', None) or ()),
        'calibration_streams': list(calibration_streams(profile)),
        'eis': bool(getattr(profile, 'eis', False)),
        'follow_lock': follow_lock(profile, ptz),
        'can_calibrate': can_calibrate(ptz),
        'can_point_down': can_point_down(profile, ptz),
        'features': vendor_features(profile),
    })
    return {
        'model': getattr(profile, 'model', ''), 'default_ip': getattr(profile, 'default_ip', ''),
        'defaults_version': getattr(profile, 'defaults_version', None),
        'streams': streams, 'settings': settings, 'zoom_kind': kind,
        'zoom_step_max': getattr(profile, 'zoom_step_max', 0),
        'zoom_switch_step': camera_mod.TELE_FROM_STEP if kind == 'hybrid' else None,
        'zoom_factor': jsonable(getattr(profile, 'zoom_factor', None)),
        # The slider posts no faster than the camera link steps the zoom.
        'zoom_command_floor_ms': round(1000.0 / camera_mod.ZOOM_CONTINUOUS_HZ),
        'mount': mount_schema(profile),
        'angle_help': angle_help(profile),
        'angle_examples': angle_examples(profile),
        'link_choices': link_choice_rows(profile),
        'calibration_streams': list(calibration_streams(profile)),
        'stream_headings': {s: f'{s.replace("_", " ").capitalize()} stream' for s in streams},
        'rate_max_range': rate_max_range(profile),
        'rate_max': rate_max_spec(profile),
        'keys': model_keys(profile),
        'capabilities': caps,
        # Every topic, service, action and stream base name the model can serve, by its default name.
        'ros_names': [ros_name_row(profile, e) for e in ros_naming.offered(profile)],
        'ros_off': list(ros_naming.off_keys(profile)),
    }


def ros_name_row(profile, e) -> dict:
    """One names row of the schema: a catalogue name, switched by ros.off, or a stream base with each name under it and
    its switch: a stream switch (raw, compressed, packets), off for ros.off, or '' for none."""
    row = {'name': e.name, 'kind': e.kind, 'type': e.type, 'help': e.help}
    if e.kind != ros_naming.STREAM:
        row['switch'] = 'off'
        return row
    row['names'] = [{'name': rel, 'kind': kind, 'switch': ros_naming.STREAM_SWITCH.get(rel, '')}
                    for rel, kind in ros_naming.stream_names(profile, e.name)]
    return row


def _ordered(keys: list) -> list:
    """keys in KEY_ORDER, the keys it leaves out after them in their own order."""
    rank = {path: i for i, path in enumerate(KEY_ORDER)}
    return sorted(keys, key=lambda k: rank.get(k['path'], len(rank)))


def follow_lock(profile, ptz) -> bool:
    """True on a model with a yaw axis that answers the follow and the lock command."""
    fn = getattr(profile, 'has_follow_lock', None)
    if callable(fn):
        return bool(fn())
    return {'follow', 'lock'} <= set(ptz) and 'yaw' in tuple(getattr(profile, 'axes', ()) or ())


def can_calibrate(ptz, profile=None, mount=None) -> bool:
    """True on a model that answers PTZ 0C and 0D, the two steps the gimbal calibration sends, on a mount where
    the gimbal runs them."""
    runs = getattr(profile, 'calibrates_on', None)
    return {'calibrate_horizontal', 'calibrate_vertical'} <= set(ptz) and (not callable(runs) or runs(mount))


def can_point_down(profile, ptz, mount=None) -> bool:
    """True on a model with PTZ down or a pitch angle frame, on any mount but the inverted one."""
    supports = getattr(profile, 'supports', set()) or set()
    return mount != 'inverted' and ('down' in ptz or bool(supports & {'GAP', 'GAM'}))


def view_schema() -> dict:
    """The camera view sections in page order: id, title, open by default, the sections each joins."""
    return {'sections': [{'id': sid, 'name': title, 'open': is_open, 'fold': list(fold),
                          'folded_title': FOLDED_TITLES.get(sid)}
                         for sid, title, is_open, fold in VIEW_SECTIONS]}


def _definition_host() -> str:
    """The address the camera definition takes while mavlink.camera_definition.host is empty, or ''."""
    try:
        from .host_ip import first_ipv4
        return first_ipv4()
    except Exception as e:
        log.debug(f'mavlink.camera_definition.host  no prefill, {e}')
        return ''


def _with_definition_host(facts: dict) -> dict:
    """facts with the prefill of mavlink.camera_definition.host, where the host has an address."""
    host = _definition_host()
    if host:
        facts['mavlink.camera_definition.host'] = dict(facts['mavlink.camera_definition.host'], prefill=host)
    return facts


def build_schema(profiles: Mapping) -> dict:
    """Page schema: node keys, camera sections, camera view sections, profiles, control texts, ROS namespace."""
    facts = _with_definition_host(_key_facts())
    names = sorted(profiles)
    # A camera model choice shows the model name alone.
    facts['profile'] = {'type': 'enum', 'allowed': names, 'labels': {n: model_label(profiles[n], n) for n in names}}
    node, camera = _camera_and_node_keys(facts)
    _with_model_defaults(camera, {n: profiles[n] for n in names})
    sections = []
    for name in CAMERA_SECTIONS:
        keys = _ordered([k for k in camera.values() if k['section'] == name])
        sections.append({'name': name, 'keys': keys, 'fold': SECTION_FOLDS.get(name),
                         'switch': SECTION_SWITCHES.get(name),
                         'basic': any(k['basic'] and not k['hidden'] for k in keys)})
    return {
        'node': _ordered(node),
        'camera': {'sections': sections},
        'view': view_schema(),
        'profiles': {n: profile_schema(n, profiles[n]) for n in names},
        'help': page_help(),
        'controls': {key: dict({'label': label, 'help': help_text}, **CONTROL_INPUTS.get(key, {}))
                     for key, label, help_text in CONTROL_TEXTS},
        'labels': {key: label for key, label, _ in CONTROL_TEXTS if label},
        'relay_port': RELAY_PORT,
        'ros_namespace': ROS_NAMESPACE,
    }


def page_help() -> dict:
    """Hover help of each page control that is no schema key: the camera name and the page controls."""
    out = dict(PAGE_HELP)
    out.update({key: help_text for key, _, help_text in CONTROL_TEXTS if help_text})
    return out
