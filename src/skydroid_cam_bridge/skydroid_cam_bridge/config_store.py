"""This module manages node.yaml, one camera file per address and port, model defaults and the split."""

from __future__ import annotations

import argparse
import contextlib
import copy
import errno
import fcntl
import ipaddress
import os
import re
import shutil
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Optional

import yaml

from . import profiles as profiles_mod

CONFIG_ENV = 'SKYDROID_CONFIG_DIR'
NODE_FILE = 'node.yaml'
CAMERAS_DIR = 'cameras'
PRESETS_DIR = 'presets'
CALIBRATIONS_DIR = 'calibrations'
LOCK_FILE = '.lock'
LEGACY_BACKUP_SUFFIX = '.bak'
NODE_NAME = 'skydroid_cam_bridge'
PARAM_BLOCK_KEYS = (NODE_NAME, '/' + NODE_NAME, '/**')
NOT_CAMERA_KEYS = ('name', 'origin')
UNIQUE_KEYS = ('ai.local_port',)
# The one camera linked to MAVLink, selected on the Node tab: a rebuild or a preset keeps each camera's value.
MAVLINK_LINK_KEY = 'mavlink.enabled'
# The listening port and component ids of the linked camera, set on the Node tab: a rebuild keeps them.
MAVLINK_ROUTE_KEYS = ('mavlink.endpoint.port', 'mavlink.camera_component_id', 'mavlink.gimbal_component_id')
PORT_BASES = {'ai.local_port': 1030}
ID_CHOICES = {'mavlink.camera_component_id': (100, 101, 102, 103, 104, 105),
              'mavlink.gimbal_component_id': (154, 171, 172, 173, 174, 175)}
NODE_HEADER = ('This file contains the bridge-wide settings; each camera has its own file in the cameras folder.',
               'Read by the core service and the ROS and MAVLink adapters at start; the Node tab writes it.')
CAMERA_HEADER = ('This file contains the settings of one camera of skydroid_bridge, built from its model defaults.',
                 'Read by the core service at start; the web UI, ROS and MAVLink write every change into it.')
CAMERA_NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
# A camera block shares the node parameter namespace of the legacy view: a camera named like a node key reads its block.
RESERVED_NAMES = frozenset(('cameras', 'ros', 'mavlink', 'discovery', 'control_plane', 'web', 'status_rate_hz',
                            'recording', 'config_path', 'video', 'ai', 'host', 'use_sim_time', 'qos_overrides'))
# Node keys of node.yaml that the legacy fleet view never carries: a legacy reader turns every camera off on a false.
NODE_SWITCHES = ('ros.enabled', 'mavlink.enabled')
SWITCH_WORDS = {'true': True, 'yes': True, 'on': True, '1': True, 'false': False, 'no': False, 'off': False, '0': False}
# Keys the bridge ignores; a split or a write drops them after migrate_retired carries their effect over.
RETIRED_NODE_KEYS = ('web.enabled', 'web.token', 'control_plane.enabled', 'ros.enabled', 'mavlink.enabled',
                     'mavlink.camera_definition.serve', 'recording.card', 'recording.host', 'status_rate_hz')
NODE_FILE_RETIRED_KEYS = tuple(k for k in RETIRED_NODE_KEYS if k not in NODE_SWITCHES)
RETIRED_CAMERA_KEYS = (
    'video.start', 'zoom_step_max', 'ai.classes', 'ai.enabled', 'ai.port', 'zoom_factor', 'debug.allow_ptz_lock',
    'gimbal.control', 'gimbal.rate_scale', 'gimbal.rate_min_dps', 'gimbal.rate_expo', 'gimbal.rate_deadband_dps',
    'gimbal.rate_unit_dps', 'gimbal.rate_frame', 'gimbal.rate_accel_limit_dps2',
    'state.attitude_source', 'state.position_source', 'state.global_source', 'state.odom_topic', 'state.pose_topic',
    'state.navsat_topic', 'state.navsat_alt_datum', 'state.attitude_timeout_s', 'state.position_timeout_s',
    'vehicle_attitude.feed_hz', 'mavlink.endpoint.mode', 'mavlink.endpoint.address', 'mavlink.gimbal_command_path',
    'mavlink.allow_fmu_roi', 'mavlink.heartbeat_hz', 'mavlink.attitude_status_hz', 'mavlink.feed_autopilot_attitude',
    'settings.video.allow_encoder_change', 'settings.attitude_stream_hz',
    'video.streams.<stream>.relay_only', 'video.streams.<stream>.ros', 'video.compress', 'video.hardware',
    'video.fallback_to_software', 'video.camera_info_path', 'video.alive_threshold', 'video.internal_retries',
    'video.stall_deadline_s', 'media.user', 'media.password', 'media.url', 'identity.mac',
    'recording.folder', 'recording.max_mb', 'recording.segment_s', 'recording.format', 'recording.min_free_mb',
    'mavlink.system_id', 'gimbal.look_at', 'identity.uid', 'rangefinder.rate_hz', 'mount.xyz', 'mount.rpy',
    'tf.prefix', 'tf.publish')
# The tf.frames switches set false where a file contains tf.publish false.
TF_FRAME_SWITCHES = ('child', 'optical', 'rangefinder')
RETIRED_SETTING_KEYS = frozenset(('video.output_enabled', 'thermal.lid_correction', 'attitude_stream_hz',
                                  'video.allow_encoder_change'))
# Capture targets of a camera whose file names none.
RECORDING_DEFAULTS = {'card': True, 'host': False}
STREAM_PLACEHOLDER = '<stream>'
# Keys of the unit's links, its mount and its forwarding: a preset carries them only with include_address.
IDENTITY_KEYS = ('ip', 'port', 'camera_port', 'top.local_port', 'ai.local_port',
                 'mavlink.endpoint.port',
                 'mavlink.camera_component_id', 'mavlink.gimbal_component_id',
                 'tf.base_frame', 'tf.parent_frame', 'tf.child_frame', 'tf.world_frame', 'tf.rangefinder_frame',
                 'ros.namespace', 'ros.param_prefix', 'ros.names', 'video.streams.<stream>.optical_frame',
                 'video.streams.<stream>.sinks', 'media.port')
# Files of one unit, such as its calibration: a preset carries them only with include_address, as the keys above.
UNIT_FILE_KEYS = ('video.streams.<stream>.calibration',)
# Per-camera ROS names, parameter prefix and TF frames: no two cameras share them, so a copy takes its own defaults.
OWN_ROS_KEYS = ('ros.namespace', 'ros.param_prefix', 'ros.names', 'tf.child_frame', 'tf.rangefinder_frame',
                'video.streams.<stream>.optical_frame')
# The unit record the bridge writes: a preset never carries it, include_address or not.
SECRET_KEYS = ('identity',)
# The installation: only its confirmed write changes it; presets, Reset to defaults and Change model keep it.
MOUNT_KEYS = ('gimbal.mount', 'ai.install_angle_deg')
# Profile mount_modes spelling to the gimbal.mount spelling of a camera file.
MOUNT_OF_MODE = {'standard': 'hoisted', 'inverted': 'inverted', 'nose': 'nose'}
# Frames a new camera takes from the first camera that has a file, so every camera shares one vehicle tree.
SHARED_TF_KEYS = ('tf.base_frame', 'tf.world_frame')
PRESET_NAME_MAX = 64
PRESET_SUFFIX_MAX = 99
FILE_COMMENT_COLUMN = 40
_SLUG_DROP = re.compile(r'[^a-z0-9_-]+')
_CONTROL_CHARS = re.compile(r'[\x00-\x1f\x7f]')
_HEADER_NAME = re.compile(r'^#\s*preset:[ \t]*(?P<name>.*?)[ \t]*$')
_HEADER_FIELD = re.compile(r'(?P<key>model|profile|saved|camera|defaults_version):[ \t]*(?P<value>\S+)')
_TEXT_KEY = re.compile(r'^(?P<indent> *)(?P<key>"[^"]*"|\'[^\']*\'|[^\s#\'"\[\]{}:,-][^\s:#]*)'
                       r':(?P<rest>\s.*)?$')
_TEMPLATE_KEY = re.compile(r'^(?P<lead> *)(?:#(?P<hidden> +))?(?P<q>\'?)(?P<key>[A-Za-z_][A-Za-z0-9_.]*)(?P=q):'
                           r'(?P<rest>.*)$')
# Column of the key comments in the package cameras.yaml.
_COMMENT_COLUMN = 49
_MISSING = object()
# Local files only: it accepts aliases, so an uploaded file goes through _NoAliasLoader.
_FILE_LOADER = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)

EXIT_DONE, EXIT_REFUSED, EXIT_HELD, EXIT_NOTHING = 0, 1, 2, 3


class ConfigError(ValueError):
    """A refused config change; .text is the refusal line shown to the operator, .key the dotted key or ''."""

    def __init__(self, text: str, key: str = ''):
        super().__init__(text)
        self.text = text
        self.key = key


class NotFound(ConfigError):
    """No camera of that name."""


class Taken(ConfigError):
    """The name, the address and port, or a unique key is held by another camera file."""


class StoreWriteError(OSError):
    """A file write that failed; the message is the line the page shows."""


# Paths and dotted keys.

def config_root() -> Path:
    """The config root: SKYDROID_CONFIG_DIR when set, else ~/.config/skydroid_bridge of the user this runs as."""
    raw = os.environ.get(CONFIG_ENV)
    if raw:
        return Path(os.path.expanduser(raw))
    return Path.home() / '.config' / 'skydroid_bridge'


def _ipv4(text) -> bool:
    try:
        ipaddress.IPv4Address(str(text))
    except ValueError:
        return False
    return True


def _port(value) -> bool:
    return not isinstance(value, bool) and isinstance(value, int) and 1 <= value <= 65535


def camera_file_name(ip: str, port: int) -> str:
    """'192.168.144.108_5000.yaml'; ConfigError on an address that is not IPv4 or a port outside 1 to 65535."""
    if not isinstance(ip, str) or not _ipv4(ip):
        raise ConfigError(f'ip  {ip!r} refused - not an IPv4 address. Enter an address such as 192.168.144.108.', 'ip')
    if not _port(port):
        raise ConfigError(f'port  {port!r} refused - not a port from 1 to 65535. Enter a port such as 5000.', 'port')
    return f'{ipaddress.IPv4Address(ip)}_{port}.yaml'


def name_error(name) -> Optional[str]:
    """Why name cannot name a camera, or None."""
    if not isinstance(name, str) or not CAMERA_NAME_RE.match(name):
        return (f'name  {name!r} refused - not a camera name. '
                'Start with a letter, then use letters, digits and _.')
    if name in RESERVED_NAMES:
        return f'name  {name} refused - a reserved name.'
    return None


def flatten(mapping: dict, prefix: str = '') -> dict:
    """{'a': {'b': 1}} as {'a.b': 1}; an empty list becomes None as the ROS parameter file loader yields it."""
    out = {}
    for key, value in (mapping or {}).items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            out.update(flatten(value, name + '.'))
        else:
            out[name] = None if isinstance(value, list) and not value else value
    return out


def get_parts(d, parts, default=_MISSING):
    """The value at the key path parts of d, default when a part is absent."""
    cur = d
    for part in parts:
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur


def get_path(d, dotted: str, default=_MISSING):
    return get_parts(d, tuple(dotted.split('.')), default)


def switch_on(value, default: bool = True) -> bool:
    """A camera switch as a bool: false, no, off and 0 off; true, yes, on and other numbers on; absent or blank the
    default; any other value off."""
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    if value is None or isinstance(value, str) and not value.strip():
        return default
    return SWITCH_WORDS.get(value.strip().lower(), False) if isinstance(value, str) else False


def switch_unclear(value) -> bool:
    """True for a switch value that switch_on reads as off only for being no bool, number, switch word or blank."""
    if value is None or isinstance(value, (bool, int, float)):
        return False
    return not isinstance(value, str) or bool(value.strip()) and value.strip().lower() not in SWITCH_WORDS


def put_parts(d: dict, parts, value) -> None:
    """Sets the key path parts of d to value, making the mappings on the way."""
    cur = d
    for part in parts[:-1]:
        nxt = cur.get(part)
        if not isinstance(nxt, dict):
            nxt = cur[part] = {}
        cur = nxt
    cur[parts[-1]] = value


def pop_parts(d: dict, parts) -> bool:
    cur = get_parts(d, tuple(parts[:-1]), None)
    if isinstance(cur, dict) and parts[-1] in cur:
        del cur[parts[-1]]
        return True
    return False


def pop_parts_pruned(d: dict, parts, floor: int = 0) -> Optional[tuple]:
    """Removes parts and each mapping its removal empties, the first floor parts kept; the parts cut, None if absent."""
    parts = tuple(parts)
    if not parts or get_parts(d, parts) is _MISSING:
        return None
    cut = len(parts)
    while cut > floor + 1 and isinstance(get_parts(d, parts[:cut - 1]), dict) \
            and len(get_parts(d, parts[:cut - 1])) == 1:
        cut -= 1
    pop_parts(d, parts[:cut])
    return parts[:cut]


def _pop_pruned(d: dict, dotted: str) -> Optional[str]:
    gone = pop_parts_pruned(d, tuple(dotted.split('.')))
    return '.'.join(gone) if gone else None


def prune_empty(d: dict) -> dict:
    """d without the mappings that contain no key, at any depth; d itself is kept."""
    for k in list(d):
        if isinstance(d[k], dict):
            prune_empty(d[k])
            if not d[k]:
                del d[k]
    return d


def _is_number(v) -> bool:
    return not isinstance(v, bool) and isinstance(v, (int, float))


def settings_items(settings) -> list:
    """(key parts under settings, setting key, value) of each value of a settings mapping, flat or nested."""
    out = []

    def walk(d: dict, parts: tuple) -> None:
        for k, v in d.items():
            here = parts + (str(k),)
            if isinstance(v, dict):
                walk(v, here)
            else:
                out.append((here, '.'.join(here), v))
    if isinstance(settings, dict):
        walk(settings, ())
    return out


def setting_parts(block, key: str) -> tuple:
    """Path parts of setting key in a camera block: where the block keeps it, flat or nested, else flat."""
    settings = block.get('settings') if isinstance(block, dict) else None
    for parts, dotted, _ in settings_items(settings):
        if dotted == key:
            return ('settings',) + parts
    return ('settings', key)


def key_parts(block, path: str) -> list:
    """Part tuples of a key path in block: one per stream for <stream>, a settings key flat or nested."""
    if not isinstance(block, dict):
        return []
    if path.startswith('settings.'):
        key = path[len('settings.'):]
        return [('settings',) + p for p, dotted, _ in settings_items(block.get('settings')) if dotted == key]
    parts = tuple(path.split('.'))
    if STREAM_PLACEHOLDER not in parts:
        return [parts] if get_parts(block, parts) is not _MISSING else []
    i = parts.index(STREAM_PLACEHOLDER)
    streams = get_parts(block, parts[:i], None)
    names = [str(s) for s, e in streams.items() if isinstance(e, dict)] if isinstance(streams, dict) else []
    found = [parts[:i] + (s,) + parts[i + 1:] for s in names]
    return [p for p in found if get_parts(block, p) is not _MISSING]


def identity_paths(block) -> list:
    """The IDENTITY_KEYS and UNIT_FILE_KEYS paths of block, with <stream> as each stream mapping of video.streams."""
    streams = get_path(block, 'video.streams', None) if isinstance(block, dict) else None
    names = [s for s, e in streams.items() if isinstance(e, dict)] if isinstance(streams, dict) else []
    out = []
    for key in IDENTITY_KEYS + UNIT_FILE_KEYS:
        if STREAM_PLACEHOLDER in key:
            out += [key.replace(STREAM_PLACEHOLDER, s) for s in names]
        else:
            out.append(key)
    return out


def strip_identity(block: dict) -> list:
    """Removes every identity key from block, and each mapping left empty; returns the paths removed."""
    return [path for path in identity_paths(block) if _pop_pruned(block, path)]


def strip_secrets(block: dict) -> list:
    """Removes the unit record from block; returns the paths removed."""
    return [path for path in SECRET_KEYS if _pop_pruned(block, path)]


def _leaf_paths(value, prefix: tuple = ()) -> list:
    if isinstance(value, dict) and value:
        return [p for k, v in value.items() for p in _leaf_paths(v, prefix + (str(k),))]
    return [prefix] if prefix else []


def _overlay(base: dict, top: Mapping) -> dict:
    """base with every leaf of top written over it; mappings merge, any other value replaces."""
    for k, v in top.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _overlay(base[k], v)
        else:
            base[k] = copy.deepcopy(v)
    return base


# Legacy fleet documents.

def params_block(doc) -> Optional[dict]:
    """The ros__parameters block of a legacy fleet document, under any PARAM_BLOCK_KEYS key."""
    if not isinstance(doc, dict):
        return None
    for key in PARAM_BLOCK_KEYS:
        block = doc.get(key)
        if isinstance(block, dict) and isinstance(block.get('ros__parameters'), dict):
            return block['ros__parameters']
    return None


def _listed(params: Mapping) -> list:
    """The camera names a fleet document lists, in its order."""
    names = params.get('cameras') if isinstance(params, Mapping) else None
    if isinstance(names, str):
        names = [names]
    return [n for n in names if isinstance(n, str)] if isinstance(names, list) else []


def _cameras_of(params: dict) -> list:
    return [n for n in dict.fromkeys(_listed(params)) if n not in RESERVED_NAMES and isinstance(params.get(n), dict)]


def _floor(params: dict, parts) -> int:
    """Leading parts a removal keeps: a camera block is kept when its last key is removed."""
    return 1 if parts and parts[0] in _listed(params) else 0


def migrate_retired(params: dict) -> list:
    """(parts, value) under ros__parameters that keep what each retired switch, target and image key did."""
    steps = []
    cams = _cameras_of(params)
    for key in NODE_SWITCHES:
        if not switch_on(get_path(params, key, None)):
            steps += [((n,) + tuple(key.split('.')), False) for n in cams if switch_on(get_path(params[n], key, None))]
    for target, default in RECORDING_DEFAULTS.items():
        node = get_path(params, f'recording.{target}', None)
        if isinstance(node, bool) and node != default:
            steps += [((n, 'recording', target), node) for n in cams
                      if not isinstance(get_path(params[n], f'recording.{target}', None), bool)]
    for n in cams:
        hold = get_path(params[n], 'gimbal.look_at.min_horiz_m', None)
        if _is_number(hold) and get_path(params[n], 'gimbal.track.min_horiz_m', None) is None:
            steps.append(((n, 'gimbal', 'track', 'min_horiz_m'), hold))
        # rangefinder.enabled reads at a fixed 500 ms, so only whether rate_hz is above 0 carries over.
        rate = get_path(params[n], 'rangefinder.rate_hz', None)
        if _is_number(rate) and get_path(params[n], 'rangefinder.enabled', None) is None:
            steps.append(((n, 'rangefinder', 'enabled'), rate > 0))
        if get_path(params[n], 'tf.publish', None) is False:
            steps += [((n, 'tf', 'frames', f), False) for f in TF_FRAME_SWITCHES
                      if get_path(params[n], f'tf.frames.{f}', None) is None]
    for n in cams:
        compress = get_path(params[n], 'video.compress', None)
        streams = get_path(params[n], 'video.streams', None)
        if not isinstance(streams, dict):
            continue
        for stream, entry in streams.items():
            if entry is not None and not isinstance(entry, dict):
                continue
            entry = entry or {}
            base = (n, 'video', 'streams', str(stream))
            ros = entry.get('ros')
            if entry.get('relay_only') is True:
                # relay_only true means no decoding: neither image output is on.
                steps += [(base + (key,), False) for key in ('raw', 'compressed') if key not in entry]
            elif isinstance(ros, bool):
                if 'raw' not in entry:
                    steps.append((base + ('raw',), ros))
                if 'compressed' not in entry:
                    steps.append((base + ('compressed',), ros and compress is not False))
            elif compress is False and 'compressed' not in entry:
                steps.append((base + ('compressed',), False))
    return steps


def retired_parts(params: dict) -> list:
    """Part tuples under ros__parameters of each retired key the node block or a camera block contains."""
    out = [p for key in RETIRED_NODE_KEYS for p in key_parts(params, key)]
    for n in _cameras_of(params):
        out += [(n,) + p for key in RETIRED_CAMERA_KEYS for p in key_parts(params[n], key)]
    return out


def _retire(params: dict) -> list:
    """Carries the retired keys over, then removes them and each mapping left empty in place; the parts removed."""
    for parts, value in migrate_retired(params):
        put_parts(params, parts, value)
    return [parts for parts in retired_parts(params)
            if pop_parts_pruned(params, parts, _floor(params, parts)) is not None]


def retire_block(block: dict) -> list:
    """Carries the retired keys of one camera block over and removes them in place; returns the paths removed."""
    return ['.'.join(parts[1:]) for parts in _retire({'cameras': ['camera'], 'camera': block})]


def strip_retired(doc) -> list:
    """Carries the retired keys over, then removes them and each mapping left empty in place; the paths removed."""
    params = params_block(doc)
    return [] if params is None else ['.'.join(parts) for parts in _retire(params)]


# File writes.

def _fsync_dir(directory) -> None:
    dfd = os.open(os.fspath(directory), os.O_RDONLY)
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)


def _write_beside(path, text: str, place) -> None:
    """Writes text to a synced temporary file beside path, then place(tmp, target); the temporary never remains."""
    target = os.path.abspath(os.fspath(path))
    directory = os.path.dirname(target)
    fd, tmp = tempfile.mkstemp(prefix='.' + os.path.basename(target) + '.', suffix='.tmp', dir=directory)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        place(tmp, target)
    finally:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(tmp)
    _fsync_dir(directory)


def _replace(tmp: str, target: str) -> None:
    with contextlib.suppress(FileNotFoundError):
        os.chmod(tmp, os.stat(target).st_mode & 0o7777)
    os.replace(tmp, target)


def write_atomic(path, text: str) -> None:
    """Replaces path with text: a reader, also after a power loss, finds the old file or the new one, never a part."""
    _write_beside(path, text, _replace)


def write_new(path, text: str) -> None:
    """Creates path with text in one step; FileExistsError when path exists, and the existing file is kept."""
    # link fails on an existing name: two creates of one name cannot both succeed, even across processes.
    _write_beside(path, text, os.link)


# Comment-keeping text edits.

def _comment_at(line: str) -> int:
    """Index of the # that opens the comment of a yaml line, -1 when it has none."""
    quote = None
    for i, ch in enumerate(line):
        if quote:
            if ch == quote:
                quote = None
        elif ch in '\'"':
            quote = ch
        elif ch == '#' and (i == 0 or line[i - 1] in ' \t'):
            return i
    return -1


def _key_lines(lines: list) -> dict:
    """Path tuple to (line index, indent) of every mapping key line; list items and continuations are skipped."""
    out: dict = {}
    stack: list = []
    for i, line in enumerate(lines):
        stripped = line.lstrip(' ')
        if not stripped or stripped.startswith('#'):
            continue
        m = _TEXT_KEY.match(line)
        if m is None:
            continue
        indent = len(m.group('indent'))
        while stack and stack[-1][0] >= indent:
            stack.pop()
        key = m.group('key')
        if key[0] in '\'"':
            key = key[1:-1]
        path = tuple(k for _, k in stack) + (key,)
        out.setdefault(path, (i, indent))
        stack.append((indent, key))
    return out


def _block_end(lines: list, i: int, indent: int) -> int:
    """Index past the last content line indented under line i; trailing comment lines stay outside."""
    last = i
    for j in range(i + 1, len(lines)):
        stripped = lines[j].lstrip(' ')
        if not stripped:
            continue
        if len(lines[j]) - len(stripped) <= indent:
            break
        if not stripped.startswith('#'):
            last = j
    return last + 1


def _flow_text(value) -> Optional[str]:
    if isinstance(value, dict):
        return '{}' if not value else None
    text = yaml.safe_dump([value], default_flow_style=True, width=1 << 30, allow_unicode=True).strip()
    return text[1:-1] if text.startswith('[') and text.endswith(']') else None


def _key_text(key) -> str:
    text = _flow_text(str(key))
    return text if text is not None and _TEXT_KEY.match(text + ': x') else repr(str(key))


def _key_line(indent: int, key: str, value_text: str, comment: str, column: int) -> str:
    head = ' ' * indent + key + ':' + (' ' + value_text if value_text else '')
    if not comment:
        return head
    return (head.ljust(column) if len(head) < column else head + ' ') + comment


def _same_tree(a, b) -> bool:
    """a equals b with every leaf of the same type: 2 and 2.0 differ, as they do as ROS parameters."""
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same_tree(a[k], b[k]) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_same_tree(x, y) for x, y in zip(a, b))
    return type(a) is type(b) and a == b


def edit_key_text(text: str, changed: dict, target: tuple, value, meanings: Mapping) -> Optional[str]:
    """text with only the line of key path target set to value, or removed for None; None on failure."""
    lines = text.split('\n')
    keys = _key_lines(lines)
    if target in keys:
        i, indent = keys[target]
        end = _block_end(lines, i, indent)
        if value is None:
            del lines[i:end]
        else:
            flow = _flow_text(value)
            if flow is None:
                return None
            c = _comment_at(lines[i])
            key = _TEXT_KEY.match(lines[i]).group('key')
            lines[i:end] = [_key_line(indent, key, flow, lines[i][c:] if c >= 0 else '', c)]
    elif value is not None:
        flow = _flow_text(value)
        if flow is None:
            return None
        depth = next((d for d in range(len(target) - 1, 0, -1) if target[:d] in keys), 0)
        if depth == 0:
            roots = [(i, ind) for p, (i, ind) in keys.items() if len(p) == 1]
            sibling = [_comment_at(lines[i]) for i, _ in roots if _comment_at(lines[i]) > 0]
            column = sibling[0] if sibling else FILE_COMMENT_COLUMN
            at = len(lines) - 1 if lines and lines[-1] == '' else len(lines)
            indent, aindent = 0, -2
        else:
            ai, aindent = keys[target[:depth]]
            head = lines[ai]
            c = _comment_at(head)
            if (head[:c] if c >= 0 else head).split(':', 1)[1].strip():
                return None
            children = [(i, ind) for p, (i, ind) in keys.items()
                        if len(p) == depth + 1 and p[:depth] == target[:depth]]
            indent = min(children)[1] if children else aindent + 2
            sibling = [_comment_at(lines[i]) for i, _ in children if _comment_at(lines[i]) >= 0]
            column = sibling[0] if sibling else (c if c >= 0 else _COMMENT_COLUMN)
            at = _block_end(lines, ai, aindent)
        new = []
        for d in range(depth, len(target)):
            meaning = _meaning_of(meanings, target[:d + 1])
            last = d == len(target) - 1
            new.append(_key_line(indent + 2 * (d - depth), _key_text(target[d]), flow if last else '',
                                 f'# {meaning}' if meaning else '', column))
        lines[at:at] = new
    out = '\n'.join(lines)
    try:
        reread = yaml.safe_load(out)
    except yaml.YAMLError:
        return None
    return out if _same_tree(reread, changed) else None


def _diff_steps(old: dict, new: dict) -> list:
    """(parts, value or None) edits that turn old into new, a removal before a set, leaves where both are mappings."""
    removals, sets = [], []

    def walk(a: dict, b: dict, pre: tuple) -> None:
        for k in a:
            if k not in b:
                removals.append((pre + (k,), None))
        for k, v in b.items():
            here = pre + (k,)
            if k not in a:
                if isinstance(v, dict) and v:
                    walk({}, v, here)
                else:
                    sets.append((here, v))
            elif isinstance(a[k], dict) and isinstance(v, dict) and (v or not a[k]):
                walk(a[k], v, here)
            elif not _same_tree(a[k], v):
                sets.append((here, v))
    walk(old, new, ())
    return removals + sets


def edit_text(text: str, old: dict, new: dict, meanings: Mapping) -> Optional[str]:
    """text carrying new, each changed line edited and every other line kept; None when a line edit fails."""
    cur = copy.deepcopy(old)
    for parts, value in _diff_steps(old, new):
        nxt = copy.deepcopy(cur)
        if value is None and get_parts(new, parts) is _MISSING:
            pop_parts(nxt, parts)
        elif value is None:
            # A null value in a file is kept as written; only a key the new doc lacks is removed.
            return None
        else:
            put_parts(nxt, parts, copy.deepcopy(value))
        text = edit_key_text(text, nxt, parts, value, meanings)
        if text is None:
            return None
        cur = nxt
    return text if _same_tree(cur, new) else None


# Templates and meanings.

def _defaults_dirs() -> list:
    out = []
    try:
        from ament_index_python.packages import get_package_share_directory
        out.append(Path(get_package_share_directory(profiles_mod.PACKAGE)) / 'config' / 'defaults')
    except Exception:
        pass
    out.append(Path(__file__).resolve().parent.parent / 'config' / 'defaults')
    return out


def template_path(kind: str) -> Path:
    """The package template of kind 'node' or 'camera': the installed share copy, else the source tree copy."""
    candidates = [d / f'{kind}.yaml' for d in _defaults_dirs()]
    return next((c for c in candidates if c.is_file()), candidates[-1])


_TEMPLATES: dict = {}


def template_text(kind: str) -> str:
    path = template_path(kind)
    stamp = path.stat().st_mtime_ns
    held = _TEMPLATES.get(path)
    if held is None or held[0] != stamp:
        held = (stamp, path.read_text(encoding='utf-8'))
        _TEMPLATES[path] = held
    return held[1]


def template(kind: str) -> dict:
    """The parsed package template of kind 'node' or 'camera'; a fresh copy on every call."""
    doc = yaml.load(template_text(kind), Loader=_FILE_LOADER)
    return doc if isinstance(doc, dict) else {}


def _template_keys(text: str) -> list:
    """(path parts, meaning, commented out) of every key line of a template, header lines skipped."""
    out = []
    stack: list = []
    lines = text.splitlines()
    start = 0
    while start < len(lines) and lines[start].startswith('#'):
        start += 1
    for line in lines[start:]:
        m = _TEMPLATE_KEY.match(line)
        if m is None:
            continue
        hidden = m.group('hidden')
        indent = len(m.group('lead')) + (len(hidden) - 1 if hidden else 0)
        rest = m.group('rest') or ''
        c = _comment_at(rest)
        meaning = rest[c + 1:].strip() if c >= 0 else ''
        while stack and stack[-1][0] >= indent:
            stack.pop()
        parts = tuple(k for _, k in stack) + (m.group('key'),)
        out.append((parts, meaning, hidden is not None))
        stack.append((indent, m.group('key')))
    return out


def _stream_key(parts: tuple) -> tuple:
    if len(parts) > 2 and parts[:2] == ('video', 'streams'):
        return parts[:2] + (STREAM_PLACEHOLDER,) + parts[3:]
    return parts


def meanings(kind: str) -> dict:
    """Dotted key to the comment of its line in the template, commented-out keys and <stream> forms included."""
    out: dict = {}
    for parts, meaning, _ in _template_keys(template_text(kind)):
        if not meaning:
            continue
        out.setdefault('.'.join(parts), meaning)
        if len(parts) > 3:
            out.setdefault('.'.join(_stream_key(parts)), meaning)
    return out


def _meaning_of(table: Mapping, parts) -> str:
    parts = tuple(str(p) for p in parts)
    found = table.get('.'.join(parts))
    if found:
        return found
    if len(parts) == 3 and parts[:2] == ('video', 'streams'):
        return f'{parts[2]} stream'
    return table.get('.'.join(_stream_key(parts)), '')


def render(kind: str, doc: Mapping) -> str:
    """Full text of doc, one key per line, each with its template comment; header lines first."""
    lines = [f'# {h}' for h in (NODE_HEADER if kind == 'node' else CAMERA_HEADER)]
    table = meanings(kind)

    def emit(d: Mapping, indent: int, pre: tuple) -> None:
        for k, v in d.items():
            here = pre + (str(k),)
            meaning = _meaning_of(table, here)
            comment = f'# {meaning}' if meaning else ''
            if isinstance(v, dict) and v:
                lines.append(_key_line(indent, _key_text(k), '', comment, FILE_COMMENT_COLUMN))
                emit(v, indent + 2, here)
            else:
                flow = _flow_text(v)
                if flow is None:
                    raise ConfigError(f'{".".join(here)}  {v!r} refused - not a plain value.', '.'.join(here))
                lines.append(_key_line(indent, _key_text(k), flow, comment, FILE_COMMENT_COLUMN))
    emit(doc, 0, ())
    return '\n'.join(lines) + '\n'


# Model defaults.

@dataclass(frozen=True)
class ModelDefaults:
    profile: str
    model: str
    version: int
    block: dict


def _load_profile(profile: str, model: Optional[str] = None):
    try:
        return profiles_mod.load_profile(profile, model=model or None)
    except FileNotFoundError:
        known = ', '.join(_profile_names()) or 'none'
        raise ConfigError(f'profile  {profile} refused - no such camera model. Choose one of {known}.',
                          'profile') from None
    except ValueError as e:
        raise ConfigError(f'profile  {profile} refused - {e}. Fix the profile file.', 'profile') from None


def _profile_names() -> list:
    names = set()
    for d in (profiles_mod._share_dir(), profiles_mod._source_dir()):
        if d is not None and d.is_dir():
            names |= {p.stem for p in d.glob('*.yaml') if p.is_file()}
    return sorted(names)


def _has_card(p) -> bool:
    return bool({'CAP', 'REC'} & set(p.supports))


def _mount_values(p) -> tuple:
    return tuple(MOUNT_OF_MODE[m] for m in (p.mount_modes or ()) if m in MOUNT_OF_MODE)


def _gates(p) -> tuple:
    """(camera key, present on this model) for the keys only some models carry."""
    return (
        ('camera_port', p.camera_port is not None),
        ('camera_transport', p.camera_port is not None),
        ('zoom', p.zoom_kind != 'none'),
        ('rangefinder', 'SLR' in p.supports),
        ('tf.rangefinder_frame', 'SLR' in p.supports),
        ('capture', 'CAP' in p.supports),
        ('media', _has_card(p)),
        ('recording.card', _has_card(p)),
        ('ai', bool(p.ai)),
        ('ai.install_angle_deg', profiles_mod.NOSE_AI_FUNCTION in p.ai.get('functions', ())),
        ('gimbal.mount', bool(_mount_values(p))),
    )


def model_defaults(profile: str, model: Optional[str] = None) -> ModelDefaults:
    """Every camera key of a new camera of this model: the camera template, then the values the profile decides.

    model is a model string the camera answers; a string of a variant of the profile file takes that variant.
    """
    p = _load_profile(profile, model)
    doc = template('camera')
    tmpl_streams = get_path(doc, 'video.streams', {}) or {}
    fallback = tmpl_streams.get('visible') or {}
    block: dict = {}
    for k, v in doc.items():
        if k in NOT_CAMERA_KEYS:
            continue
        block[k] = v
        if k == 'transport' and p.camera_port is not None:
            block['camera_port'] = p.camera_port
            block['camera_transport'] = p.camera_transport_kind
    block['profile'] = profile
    block['ip'] = p.default_ip
    block['port'] = p.port
    block['transport'] = p.transport_kind
    mounts = _mount_values(p)
    if mounts:
        put_parts(block, ('gimbal', 'mount'), mounts[0])
    streams = {}
    for name in p.streams:
        entry = copy.deepcopy(tmpl_streams.get(name) or fallback)
        entry.pop('calibration', None)
        if name in p.calibration_streams:
            entry['calibration'] = ''
        streams[str(name)] = entry
    put_parts(block, ('video', 'streams'), streams)
    if p.card and _has_card(p):
        put_parts(block, ('media', 'port'), p.card['port'])
    for key, present in _gates(p):
        if not present:
            _pop_pruned(block, key)
    block['settings'] = {}
    return ModelDefaults(profile=profile, model=p.model, version=p.defaults_version, block=block)


def _variant_model(doc: Mapping) -> Optional[str]:
    """The model string a camera file records, the camera's reply before the file's origin; None without one."""
    for path in ('identity.model', 'origin.model'):
        value = get_path(doc, path, None)
        if isinstance(value, str) and value:
            return value
    return None


def fit_block(block: Mapping, profile: str, model: Optional[str] = None) -> tuple:
    """(block, dropped dotted keys) with profile set and every key the model variant lacks or refuses removed."""
    p = _load_profile(profile, model)
    out = copy.deepcopy(dict(block))
    dropped: list = []
    out['profile'] = profile
    table = p.settings or {}
    for parts, key, value in settings_items(out.get('settings')):
        setting = table.get(key)
        ok = setting is not None and key not in RETIRED_SETTING_KEYS
        if ok:
            try:
                profiles_mod.validate(setting, value)
            except ValueError:
                ok = False
        if not ok:
            pop_parts_pruned(out, ('settings',) + parts, 1)
            dropped.append(f'settings.{key}')
    streams = get_path(out, 'video.streams', None)
    if isinstance(streams, dict):
        for name in [s for s in streams if s not in p.streams]:
            del streams[name]
            dropped.append(f'video.streams.{name}')
        for name, entry in streams.items():
            if isinstance(entry, dict) and 'calibration' in entry and name not in p.calibration_streams:
                del entry['calibration']
                dropped.append(f'video.streams.{name}.calibration')
    for key, present in _gates(p):
        if not present and _pop_pruned(out, key):
            dropped.append(key)
    mount = get_path(out, 'gimbal.mount', None)
    if mount is not None and mount not in _mount_values(p) and _pop_pruned(out, 'gimbal.mount'):
        dropped.append('gimbal.mount')
    return out, dropped


def keep_installation(block: dict, doc: Mapping, profile: str) -> None:
    """Puts the mount and the AI install angle of doc into block, each where the model of profile carries it."""
    p = _load_profile(profile)
    carried = dict(_gates(p))
    mount = get_path(doc, 'gimbal.mount', None)
    if mount is not None and mount in _mount_values(p):
        put_parts(block, ('gimbal', 'mount'), mount)
    angle = get_path(doc, 'ai.install_angle_deg', None)
    if angle is not None and carried['ai.install_angle_deg']:
        put_parts(block, ('ai', 'install_angle_deg'), copy.deepcopy(angle))


def allocate(taken: Mapping[str, set], key: str) -> int:
    """Lowest free port at or above its base; ConfigError when none is free."""
    held = set(taken.get(key) or ())
    port = PORT_BASES[key]
    while port in held:
        port += 1
    if port > 65535:
        raise ConfigError(f'{key}  refused - no free port. Remove a camera first.', key)
    return port


# Presets.

def preset_slug(name) -> str:
    """File stem of a preset name: lower case, every run of other characters than a-z, 0-9, _ and - as one _."""
    return _SLUG_DROP.sub('_', str(name).strip().lower()).strip('_-')[:PRESET_NAME_MAX]


def preset_name_error(name) -> Optional[str]:
    """Why name cannot name a preset, or None."""
    if not isinstance(name, str) or not name.strip():
        return 'name missing. Type a name for the saved profile.'
    if len(name.strip()) > PRESET_NAME_MAX:
        return f'name {len(name.strip())} characters, limit {PRESET_NAME_MAX}. Use a shorter name.'
    if _CONTROL_CHARS.search(name):
        return 'name contains a line break or control character. Use letters, digits, spaces, _ and -.'
    if not preset_slug(name):
        return f'name {name!r} has no letter or digit. Use letters, digits, spaces, _ and -.'
    return None


def _header_value(value) -> str:
    return re.sub(r'\s+', '_', str(value).strip()) or '-'


def render_preset(name: str, block: dict, meta: Mapping) -> str:
    """Text of a preset file: the two header lines, then the block under ``camera:``."""
    fields = [f'{k}: {_header_value(meta.get(k))}' for k in ('model', 'profile', 'saved')]
    for k in ('defaults_version', 'camera'):
        if meta.get(k):
            fields.append(f'{k}: {_header_value(meta[k])}')
    head = f'# preset: {name.strip()}\n# ' + '  '.join(fields) + '\n'
    return head + yaml.safe_dump({'camera': block}, sort_keys=False, allow_unicode=True)


def preset_header(text: str) -> dict:
    """name, model, profile, saved, defaults_version and camera from the leading comment lines; absent ones left out."""
    out: dict = {}
    for line in text.splitlines():
        if not line.startswith('#'):
            break
        m = _HEADER_NAME.match(line)
        if m is not None and 'name' not in out:
            out['name'] = m.group('name')
            continue
        for f in _HEADER_FIELD.finditer(line):
            if f.group('value') != '-':
                out.setdefault(f.group('key'), f.group('value'))
    return out


def _utc(seconds: Optional[float] = None) -> str:
    return time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(seconds))


class AliasRefused(ValueError):
    pass


class _NoAliasLoader(yaml.SafeLoader):
    """SafeLoader that refuses aliases: one shared node expands once per reference when the reply is built."""

    def compose_node(self, parent, index):
        if self.check_event(yaml.AliasEvent):
            raise AliasRefused('aliases unsupported. Write the values out.')
        return super().compose_node(parent, index)


def load_untrusted_yaml(text: str):
    """yaml.safe_load without aliases; AliasRefused on the first one."""
    loader = _NoAliasLoader(text)
    try:
        return loader.get_single_data()
    finally:
        loader.dispose()


class PresetStore:
    """Preset files of one folder; the folder is created on the first save. Names map to files by preset_slug."""

    def __init__(self, folder):
        self.folder = Path(folder)
        self._lock = threading.Lock()

    def _path(self, name) -> Path:
        slug = preset_slug(name) if isinstance(name, str) else ''
        if not slug:
            raise ValueError(f'preset name {name!r} has no letter or digit. Use the name the list shows.')
        return self.folder / f'{slug}.yaml'

    def _known(self) -> str:
        return ', '.join(e['slug'] for e in self.presets_list()) or 'none'

    @contextlib.contextmanager
    def _writing(self, name: str):
        """A write failure other than a taken name raises StoreWriteError with the line the page shows."""
        try:
            yield
        except FileExistsError:
            raise
        except OSError as e:
            why = str(e.strerror or e).rstrip('.')
            raise StoreWriteError(f'preset {name}  not written: {why}. Check {self.folder}.') from None

    def _entry(self, path: Path, text: str) -> dict:
        head = preset_header(text)
        try:
            date = head.get('saved') or _utc(path.stat().st_mtime)
        except OSError:
            date = ''
        return {'name': head.get('name') or path.stem, 'slug': path.stem, 'file': path.name,
                'model': head.get('model', ''), 'profile': head.get('profile', ''), 'date': date,
                'camera': head.get('camera', ''), 'defaults_version': head.get('defaults_version', '')}

    def presets_list(self) -> list:
        """One entry per preset file: name, slug, file, model, profile, date, camera, defaults_version."""
        if not self.folder.is_dir():
            return []
        out = []
        for path in sorted(self.folder.glob('*.yaml')):
            if not path.is_file() or preset_slug(path.stem) != path.stem:
                continue
            try:
                with open(path, encoding='utf-8') as f:
                    head = ''.join(f.readline() for _ in range(2))
            except (OSError, UnicodeDecodeError):
                head = ''
            out.append(self._entry(path, head))
        return out

    def preset_load(self, name) -> dict:
        """The list entry plus ``block`` (the camera block) and ``text`` (the file as stored)."""
        path = self._path(name)
        try:
            text = path.read_text(encoding='utf-8')
        except FileNotFoundError:
            raise FileNotFoundError(f'preset {name} not found. Known: {self._known()}') from None
        except UnicodeDecodeError:
            raise ValueError(f'preset {name}  {path} is not UTF-8 text. Delete it, or fix the file.') from None
        try:
            doc = load_untrusted_yaml(text)
        except AliasRefused:
            raise ValueError(f'preset {name}  {path} YAML aliases unsupported. '
                             'Write the values out, or delete it.') from None
        except yaml.YAMLError as e:
            raise ValueError(f'preset {name}  {path} is not YAML: {e}. Delete it, or fix the file.') from None
        block = doc.get('camera') if isinstance(doc, dict) else None
        if not isinstance(block, dict):
            raise ValueError(f'preset {name}  {path} has no camera: block. Delete it, or fix the file.')
        return dict(self._entry(path, text), block=block, text=text)

    def preset_save(self, name: str, block: dict, meta: Optional[Mapping] = None, overwrite: bool = False,
                    suffix: bool = False) -> dict:
        """Writes the preset; a taken slug raises FileExistsError unless overwrite or suffix is set."""
        why = preset_name_error(name)
        if why:
            raise ValueError(f'preset  {why}')
        if not isinstance(block, dict):
            raise ValueError(f'preset {name}  block is not a mapping')
        meta = dict(meta or {})
        meta.setdefault('saved', _utc())
        name = name.strip()
        with self._lock, self._writing(name):
            self.folder.mkdir(parents=True, exist_ok=True)
            first = self._path(name)
            if overwrite:
                text = render_preset(name, block, meta)
                write_atomic(first, text)
                return dict(self._entry(first, text), renamed_from='')
            candidates = [(name, first)]
            if suffix:
                candidates += [self._suffixed(name, first.stem, n) for n in range(2, PRESET_SUFFIX_MAX + 1)]
            for stored_name, path in candidates:
                if path.exists():
                    continue
                text = render_preset(stored_name, block, meta)
                try:
                    write_new(path, text)
                except FileExistsError:
                    continue
                return dict(self._entry(path, text), renamed_from='' if path == first else first.stem)
        if suffix:
            raise FileExistsError(f'preset {name}  {first.stem} to {first.stem}_{PRESET_SUFFIX_MAX} exist. '
                                  'Rename the preset in the file, or delete old ones.')
        raise FileExistsError(f'preset {name}  refused - {first.stem} exists. '
                              'Send overwrite: true.')

    def _suffixed(self, name: str, stem: str, n: int) -> tuple:
        """(stored name, path) of suffix n; the stored name maps back to the path, so Load and Delete find it."""
        tail = f'_{n}'
        slug = stem[:PRESET_NAME_MAX - len(tail)] + tail
        stored = f'{name}{tail}'
        return (stored if preset_slug(stored) == slug else slug), self.folder / f'{slug}.yaml'

    def preset_import(self, name: str, block: dict, meta: Optional[Mapping] = None) -> dict:
        """preset_save that stores a taken name under the first free suffix."""
        return self.preset_save(name, block, meta, suffix=True)

    def preset_delete(self, name) -> str:
        """Removes the preset file; returns its slug."""
        path = self._path(name)
        with self._lock:
            try:
                path.unlink()
            except FileNotFoundError:
                raise FileNotFoundError(f'preset {name} not found. Known: {self._known()}') from None
        _fsync_dir(str(self.folder))
        return path.stem


# The store.

@dataclass(frozen=True)
class CameraEntry:
    name: str
    file: str
    ip: str
    port: int
    profile: str
    model: str
    defaults_version: int

    def as_dict(self) -> dict:
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


@dataclass(frozen=True)
class DefaultsStatus:
    model: str
    file_version: int
    model_version: int


@dataclass(frozen=True)
class RebuildResult:
    entry: CameraEntry
    dropped: list


def _entry_of(doc: Mapping, file: str) -> CameraEntry:
    origin = doc.get('origin') if isinstance(doc.get('origin'), dict) else {}
    version = origin.get('defaults_version')
    return CameraEntry(name=str(doc.get('name')), file=file, ip=str(doc.get('ip')), port=doc.get('port'),
                       profile=str(doc.get('profile') or ''), model=str(origin.get('model') or ''),
                       defaults_version=version if isinstance(version, int) and not isinstance(version, bool) else 0)


def _read_doc(path: Path) -> tuple:
    """(text, doc) of a yaml file; doc {} for an empty file; ConfigError naming the file on a parse error."""
    try:
        text = path.read_text(encoding='utf-8')
    except FileNotFoundError:
        raise
    except (OSError, UnicodeDecodeError) as e:
        raise ConfigError(f'{path}  unreadable: {e}. Fix or remove the file.') from None
    try:
        doc = yaml.load(text, Loader=_FILE_LOADER)
    except yaml.YAMLError as e:
        raise ConfigError(f'{path}  not YAML: {str(e).splitlines()[0]}. Fix or remove the file.') from None
    if doc is None:
        doc = {}
    if not isinstance(doc, dict):
        raise ConfigError(f'{path}  not a mapping. Fix or remove the file.')
    ros = doc.get('ros')
    if isinstance(ros, dict) and 'off' not in ros and any(k is False for k in ros):
        # YAML 1.1 reads an unquoted off key as false.
        ros['off'] = ros.pop(False)
    return text, doc


def _dotted(key) -> str:
    return '.'.join(key) if isinstance(key, tuple) else str(key)


class ConfigStore:
    """The node file and the camera files of one config root; one lock serialises every read-modify-write."""

    def __init__(self, root=None, on_written: Optional[Callable[[str, dict], None]] = None,
                 on_changed: Optional[Callable[[str, str], None]] = None):
        self.root = Path(root) if root is not None else config_root()
        self.node_path = self.root / NODE_FILE
        self.cameras_dir = self.root / CAMERAS_DIR
        self.presets_dir = self.root / PRESETS_DIR
        self.calibrations_dir = self.root / CALIBRATIONS_DIR
        self.on_written = on_written
        self.on_changed = on_changed
        self.lock = threading.RLock()
        self._presets = PresetStore(self.presets_dir)

    def _changed(self, name: str, kind: str) -> None:
        if callable(self.on_changed):
            self.on_changed(name, kind)

    def _written(self, name: str, values: dict) -> None:
        if values and callable(self.on_written):
            self.on_written(name, values)

    # node file

    def load_node(self) -> dict:
        """node.yaml as written, template defaults under every absent key."""
        doc = template('node')
        try:
            _, own = _read_doc(self.node_path)
        except FileNotFoundError:
            own = {}
        return _overlay(doc, own)

    def write_node(self, values: Mapping[str, Any]) -> list:
        """Sets dotted node keys; None writes the template default; retired keys are dropped. The changed keys."""
        with self.lock:
            try:
                text, doc = _read_doc(self.node_path)
            except FileNotFoundError:
                self.root.mkdir(parents=True, exist_ok=True)
                text, doc = render('node', template('node')), template('node')
            defaults = template('node')
            new = copy.deepcopy(doc)
            changed = []
            for key, value in values.items():
                key = _dotted(key)
                if key in NODE_FILE_RETIRED_KEYS or key == 'cameras':
                    continue
                parts = tuple(key.split('.'))
                if value is None:
                    value = get_parts(defaults, parts)
                    if value is _MISSING:
                        if pop_parts_pruned(new, parts) is not None:
                            changed.append(key)
                        continue
                current = get_parts(new, parts)
                if current is not _MISSING and _same_tree(current, value):
                    continue
                put_parts(new, parts, copy.deepcopy(value))
                changed.append(key)
            for key in NODE_FILE_RETIRED_KEYS:
                pop_parts_pruned(new, tuple(key.split('.')))
            if _same_tree(new, doc) and self.node_path.is_file():
                return []
            out = edit_text(text, doc, new, meanings('node')) or render('node', new)
            write_atomic(self.node_path, out)
        if changed:
            self._changed('', 'node')
        return changed

    # cameras

    def _files(self) -> list:
        if not self.cameras_dir.is_dir():
            return []
        return sorted(p for p in self.cameras_dir.glob('*.yaml') if p.is_file() and not p.name.startswith('.'))

    def _docs(self) -> list:
        """(path, text, doc) of every readable camera file with a name."""
        out = []
        for path in self._files():
            try:
                text, doc = _read_doc(path)
            except (ConfigError, FileNotFoundError):
                continue
            if isinstance(doc.get('name'), str):
                out.append((path, text, doc))
        return out

    def list_cameras(self) -> list:
        """One entry per camera file, in camera name order."""
        entries = [_entry_of(doc, path.name) for path, _, doc in self._docs()]
        return sorted(entries, key=lambda e: (e.name.casefold(), e.name, e.file))

    def names(self) -> list:
        return [e.name for e in self.list_cameras()]

    def _find_doc(self, name: str) -> tuple:
        """(path, text, doc) of the camera file of name."""
        for found in self._docs():
            if found[2].get('name') == name:
                return found
        known = ', '.join(self.names()) or 'none'
        raise NotFound(f'{name}  no camera file of that name. Known: {known}.')

    def camera_path(self, name: str) -> Path:
        return self._find_doc(name)[0]

    def load_camera(self, name: str) -> dict:
        """The camera file as written, name and origin included."""
        return self._find_doc(name)[2]

    def find(self, ip: str, port: int) -> Optional[str]:
        """Name of the camera on that address and port, None when no file names it."""
        for _, _, doc in self._docs():
            if str(doc.get('ip')) == str(ip) and doc.get('port') == port:
                return doc['name']
        return None

    def _taken(self, exclude: Optional[str] = None) -> dict:
        taken: dict = {k: set() for k in UNIQUE_KEYS}
        for _, _, doc in self._docs():
            if doc.get('name') == exclude:
                continue
            for key in UNIQUE_KEYS:
                value = get_path(doc, key, None)
                if value is not None:
                    taken[key].add(value)
        return taken

    def _holder(self, key: str, value, exclude: Optional[str]) -> Optional[str]:
        for _, _, doc in self._docs():
            if doc.get('name') != exclude and get_path(doc, key, None) == value:
                return doc['name']
        return None

    def _check_name(self, name: str, exclude: Optional[str] = None) -> None:
        why = name_error(name)
        if why:
            raise ConfigError(why, 'name')
        for other in self.names():
            if other != exclude and other.casefold() == name.casefold():
                raise Taken(f'name  {name} refused - camera {other} has that name.', 'name')

    def _check_address(self, ip: str, port: int, exclude: Optional[str] = None) -> str:
        file = camera_file_name(ip, port)
        holder = self.find(ip, port)
        if holder is not None and holder != exclude:
            raise Taken(f'refused - {ip} port {port} is held by camera {holder}.', 'ip')
        if (self.cameras_dir / file).exists() and holder is None:
            raise Taken(f'refused - {file} exists and names no camera. Remove or fix that file first.', 'ip')
        return file

    def _assign_unique(self, block: dict, given: Mapping, exclude: Optional[str] = None) -> None:
        """Unique keys of block: a given value checked against the other files, else the lowest free one."""
        taken = self._taken(exclude)
        for key in UNIQUE_KEYS:
            parts = tuple(key.split('.'))
            if get_parts(block, parts) is _MISSING:
                continue
            want = given.get(key)
            if want is not None:
                if want in taken[key]:
                    holder = self._holder(key, want, exclude)
                    raise Taken(f'{key}  {want} refused - camera {holder} uses it. Leave it empty or choose another.',
                                key)
                put_parts(block, parts, want)
            else:
                put_parts(block, parts, allocate(taken, key))

    def _shared_tf(self, block: dict) -> None:
        for _, _, doc in sorted(self._docs(), key=lambda d: str(d[2].get('name')).casefold()):
            for key in SHARED_TF_KEYS:
                value = get_path(doc, key, None)
                if value is not None and get_path(block, key, None) is not None:
                    put_parts(block, tuple(key.split('.')), copy.deepcopy(value))
            return

    def _write_new_camera(self, doc: dict) -> CameraEntry:
        file = camera_file_name(doc['ip'], doc['port'])
        self.cameras_dir.mkdir(parents=True, exist_ok=True)
        try:
            write_new(self.cameras_dir / file, render('camera', doc))
        except FileExistsError:
            raise Taken(f'refused - {file} exists.', 'ip') from None
        self._changed(doc['name'], 'created')
        return _entry_of(doc, file)

    def create_camera(self, name: str, profile: str, ip: str, port: Optional[int] = None,
                      values: Optional[Mapping[str, Any]] = None, copy_from: Optional[str] = None) -> CameraEntry:
        """Creates <ip>_<port>.yaml as a full copy of the model defaults; Taken on a held name, address or key."""
        with self.lock:
            self._check_name(name)
            # A recorded model reply selects the profile variant the defaults come from.
            model = next((str(v) for k, v in (values or {}).items() if _dotted(k) == 'identity.model' and v), None)
            md = model_defaults(profile, model)
            block = md.block
            if copy_from is not None:
                source = {k: v for k, v in self.load_camera(copy_from).items() if k not in NOT_CAMERA_KEYS}
                strip_secrets(source)
                for key in ('ip', 'port', 'profile', MAVLINK_LINK_KEY) + UNIQUE_KEYS:
                    _pop_pruned(source, key)
                for key in OWN_ROS_KEYS:
                    for parts in key_parts(source, key):
                        pop_parts_pruned(source, parts)
                fitted, _ = fit_block(source, profile, model)
                _overlay(block, fitted)
            given = {}
            for key, value in (values or {}).items():
                key = _dotted(key)
                if key in UNIQUE_KEYS:
                    given[key] = value
                    continue
                if value is None or key in NOT_CAMERA_KEYS or key in ('profile', 'ip', 'port'):
                    continue
                parts = setting_parts(block, key[len('settings.'):]) if key.startswith('settings.') \
                    else tuple(key.split('.'))
                put_parts(block, parts, copy.deepcopy(value))
            port = block['port'] if port is None else port
            block['ip'], block['port'] = ip, port
            self._check_address(ip, port)
            if copy_from is None:
                self._shared_tf(block)
            self._assign_unique(block, given)
            doc = {'name': name, 'origin': {'model': md.model, 'defaults_version': md.version}, **block}
            return self._write_new_camera(doc)

    def create_from_doc(self, doc: Mapping) -> CameraEntry:
        """Create-only write of a full camera doc as split_fleet returns it; Taken on a held name, address or key."""
        with self.lock:
            doc = copy.deepcopy(dict(doc))
            name = doc.get('name')
            self._check_name(name)
            self._check_address(doc.get('ip'), doc.get('port'))
            taken = self._taken()
            for key in UNIQUE_KEYS:
                value = get_path(doc, key, None)
                if value is not None and value in taken[key]:
                    holder = self._holder(key, value, None)
                    raise Taken(f'{key}  {value} refused - camera {holder} uses it.', key)
            return self._write_new_camera(doc)

    def _apply(self, name: str, doc: dict, values: Mapping[str, Any]) -> tuple:
        """(new doc, {dotted: value} changed) after values; refusals raise before anything is written."""
        new = copy.deepcopy(doc)
        changed: dict = {}
        defaults = None
        for key, value in values.items():
            key = _dotted(key)
            if key == 'profile' or key == 'origin' or key.startswith('origin.'):
                raise ConfigError(f'{name}.{key}  refused - change the model with Change model.', key)
            if key == 'name':
                if value == doc.get('name'):
                    continue
                self._check_name(value, exclude=name)
            if key in UNIQUE_KEYS and value is not None and value != get_path(doc, key, None):
                holder = self._holder(key, value, name)
                if holder is not None:
                    raise Taken(f'{name}.{key}  {value} refused - camera {holder} uses it.', key)
            if key.startswith('settings.'):
                parts = setting_parts(new, key[len('settings.'):])
                if value is None:
                    if pop_parts_pruned(new, parts, 1) is not None:
                        changed[key] = None
                    continue
            else:
                parts = tuple(key.split('.'))
                if value is None:
                    if defaults is None:
                        defaults = model_defaults(str(doc.get('profile') or 'generic'), _variant_model(doc)).block
                    value = get_parts(defaults, parts)
                    if value is _MISSING:
                        if pop_parts_pruned(new, parts) is not None:
                            changed[key] = None
                        continue
            current = get_parts(new, parts)
            if current is not _MISSING and _same_tree(current, value):
                continue
            put_parts(new, parts, copy.deepcopy(value))
            changed[key] = value
        body = {k: v for k, v in new.items() if k not in NOT_CAMERA_KEYS}
        if retire_block(body):
            new = {**{k: new[k] for k in NOT_CAMERA_KEYS if k in new}, **body}
        return new, changed

    def _store(self, path: Path, text: str, doc: dict, new: dict) -> None:
        out = edit_text(text, doc, new, meanings('camera')) or render('camera', new)
        write_atomic(path, out)

    def write_camera(self, name: str, values: Mapping[str, Any]) -> list:
        """Sets dotted camera keys; None writes the model default (a setting None leaves the record). Changed keys.

        An ip or port value moves the file (readdress); profile and origin are refused (Change model).
        """
        values = {_dotted(k): v for k, v in values.items()}
        if 'ip' in values or 'port' in values:
            doc = self.load_camera(name)
            rest = {k: v for k, v in values.items() if k not in ('ip', 'port')}
            ip = values.get('ip') if values.get('ip') is not None else doc.get('ip')
            port = values.get('port') if values.get('port') is not None else doc.get('port')
            before = {'ip': doc.get('ip'), 'port': doc.get('port')}
            entry, changed = self._readdress(name, ip, port, rest)
            return list(dict.fromkeys(list(changed) + [k for k in ('ip', 'port') if before[k] != getattr(entry, k)]))
        with self.lock:
            for _ in range(2):
                path, text, doc = self._find_doc(name)
                new, changed = self._apply(name, doc, values)
                if _same_tree(new, doc):
                    return []
                # A file moved by hand since the lookup would come back at its old path: look it up again.
                if _same_text(path, text):
                    break
            else:
                raise ConfigError(f'{name}  not written - {path.name} changed during the write.')
            self._store(path, text, doc, new)
            renamed = new.get('name') != doc.get('name')
            self._written(new['name'], changed)
            if renamed:
                self._changed(new['name'], 'renamed')
            return list(changed)

    def readdress(self, name: str, ip: str, port: Optional[int] = None,
                  extra: Optional[Mapping[str, Any]] = None) -> CameraEntry:
        """Moves the camera to ip and port: the contents first, then the file name; Taken when another file names it."""
        return self._readdress(name, ip, port, extra)[0]

    def _readdress(self, name: str, ip: str, port: Optional[int], extra: Optional[Mapping[str, Any]]) -> tuple:
        with self.lock:
            for _ in range(2):
                path, text, doc = self._find_doc(name)
                to_port = doc.get('port') if port is None else port
                file = self._check_address(ip, to_port, exclude=name)
                values = dict(extra or {})
                values.update({'ip': ip, 'port': to_port})
                new, changed = self._apply(name, doc, values)
                # A file moved by hand since the lookup would be written and linked from its old path: look it up again.
                if _same_text(path, text):
                    break
            else:
                raise ConfigError(f'{name}  not written - {path.name} changed during the write.')
            if not _same_tree(new, doc):
                self._store(path, text, doc, new)
            target = self.cameras_dir / file
            moved = target != path
            if moved:
                try:
                    os.link(path, target)
                except FileExistsError:
                    raise Taken(f'refused - {file} exists.', 'ip') from None
                os.unlink(path)
                _fsync_dir(self.cameras_dir)
            self._written(new['name'], changed)
            if moved or new['name'] != doc['name']:
                self._changed(new['name'], 'renamed')
            return _entry_of(new, file), changed

    def rebuild(self, name: str, profile: Optional[str] = None) -> RebuildResult:
        """Rewrites the camera file from the model defaults: Reset to defaults with profile None, else Change model.

        Name, address, port, unique keys, the MAVLink link, its listening port and ids, and the installation the model
        carries are kept. The caller asks for the confirmation.
        """
        with self.lock:
            path, _, doc = self._find_doc(name)
            prof = profile or str(doc.get('profile') or 'generic')
            md = model_defaults(prof, _variant_model(doc) if prof == doc.get('profile') else None)
            block = md.block
            block['ip'], block['port'] = doc.get('ip'), doc.get('port')
            given = {k: get_path(doc, k, None) for k in UNIQUE_KEYS}
            self._assign_unique(block, {k: v for k, v in given.items() if v is not None}, exclude=name)
            keep_installation(block, doc, prof)
            for key in (MAVLINK_LINK_KEY,) + MAVLINK_ROUTE_KEYS:
                kept = get_path(doc, key, None)
                if kept is not None:
                    put_parts(block, tuple(key.split('.')), kept)
            new = {'name': doc['name'], 'origin': {'model': md.model, 'defaults_version': md.version}, **block}
            old_keys = {'.'.join(p) for p in _leaf_paths({k: v for k, v in doc.items() if k not in NOT_CAMERA_KEYS})}
            new_keys = {'.'.join(p) for p in _leaf_paths(block)}
            dropped = sorted(old_keys - new_keys)
            write_atomic(path, render('camera', new))
            self._changed(new['name'], 'rebuilt')
            return RebuildResult(entry=_entry_of(new, path.name), dropped=dropped)

    def delete_camera(self, name: str) -> None:
        with self.lock:
            path = self.camera_path(name)
            path.unlink()
            _fsync_dir(self.cameras_dir)
        self._changed(name, 'deleted')

    def defaults_status(self, name: str) -> DefaultsStatus:
        doc = self.load_camera(name)
        entry = _entry_of(doc, '')
        md = model_defaults(entry.profile or 'generic', _variant_model(doc))
        return DefaultsStatus(model=entry.model or md.model, file_version=entry.defaults_version,
                              model_version=md.version)

    # presets

    def presets(self) -> PresetStore:
        return self._presets

    def save_preset(self, camera: str, preset: str, include_address: bool = False, overwrite: bool = False) -> str:
        """Stores the camera file as a named preset; address, links and unit record only with include_address."""
        doc = self.load_camera(camera)
        block = {k: copy.deepcopy(v) for k, v in doc.items() if k not in NOT_CAMERA_KEYS}
        retire_block(block)
        if not include_address:
            strip_identity(block)
        strip_secrets(block)
        for path in MOUNT_KEYS + (MAVLINK_LINK_KEY,):
            _pop_pruned(block, path)
        prune_empty(block)
        entry = _entry_of(doc, '')
        meta = {'model': entry.model, 'profile': entry.profile, 'defaults_version': entry.defaults_version}
        if include_address:
            meta['camera'] = camera
        return self._presets.preset_save(preset, block, meta, overwrite=overwrite)['slug']

    def apply_preset(self, camera: str, preset: str, include_address: bool = False) -> RebuildResult:
        """Writes the preset, fitted to the camera's model, into the camera file for Load preset.

        Name, unique keys, mount, MAVLink link and unit record stay the camera's; address, links and frames stay the
        camera's unless include_address.
        """
        loaded = self._presets.preset_load(preset)
        with self.lock:
            path, text, doc = self._find_doc(camera)
            prof = str(doc.get('profile') or 'generic')
            md = model_defaults(prof, _variant_model(doc))
            fitted, dropped = fit_block(loaded['block'], prof, _variant_model(doc))
            block = _overlay(md.block, fitted)
            current = {k: v for k, v in doc.items() if k not in NOT_CAMERA_KEYS}
            for dotted in dict.fromkeys(identity_paths(block) + identity_paths(current)):
                if include_address and get_path(fitted, dotted) is not _MISSING and dotted not in UNIQUE_KEYS:
                    continue
                theirs = get_path(current, dotted)
                if theirs is _MISSING:
                    _pop_pruned(block, dotted)
                else:
                    put_parts(block, tuple(dotted.split('.')), copy.deepcopy(theirs))
            for dotted in MOUNT_KEYS + SECRET_KEYS + UNIQUE_KEYS + (MAVLINK_LINK_KEY,):
                theirs = get_path(current, dotted)
                if theirs is _MISSING:
                    _pop_pruned(block, dotted)
                else:
                    put_parts(block, tuple(dotted.split('.')), copy.deepcopy(theirs))
            new = {**{k: doc[k] for k in NOT_CAMERA_KEYS if k in doc}, **block}
            ip, port = new.get('ip'), new.get('port')
            if (ip, port) != (doc.get('ip'), doc.get('port')):
                self._check_address(ip, port, exclude=camera)
            changed = {'.'.join(p): get_parts(new, p) for p in _leaf_paths(new)
                       if not _same_tree(get_parts(doc, p, None), get_parts(new, p))}
            self._store(path, text, doc, new)
            file = camera_file_name(ip, port)
            if file != path.name:
                try:
                    os.link(path, self.cameras_dir / file)
                except FileExistsError:
                    raise Taken(f'refused - {file} exists.', 'ip') from None
                os.unlink(path)
                _fsync_dir(self.cameras_dir)
                self._changed(camera, 'renamed')
            self._written(camera, changed)
            return RebuildResult(entry=_entry_of(new, file), dropped=dropped)

    # views and repair

    def as_fleet(self) -> dict:
        """Read-only legacy view {'skydroid_cam_bridge': {'ros__parameters': {...}}}; never written back."""
        node = self.load_node()
        for key in NODE_SWITCHES:
            pop_parts_pruned(node, tuple(key.split('.')))
        params = dict(node)
        docs = sorted(self._docs(), key=lambda d: (d[2]['name'].casefold(), d[2]['name'], d[0].name))
        params['cameras'] = [doc['name'] for _, _, doc in docs]
        # Reversed: of two files of one name, the first in file order supplies the block.
        for _, _, doc in reversed(docs):
            params[doc['name']] = {k: v for k, v in doc.items() if k not in NOT_CAMERA_KEYS}
        return {NODE_NAME: {'ros__parameters': params}}

    def check(self) -> list:
        """Repairs the camera folder at open and returns one line per finding.

        Stray temporary files go; a file whose name disagrees with its ip and port is renamed when the target is
        free, and dropped when it is a second name of the target; two files of one name or one unique key are named.
        Of several cameras linked to MAVLink, the first in name order keeps the link.
        """
        lines = []
        with self.lock:
            for folder in (self.root, self.cameras_dir):
                if not folder.is_dir():
                    continue
                for tmp in folder.glob('.*.tmp'):
                    try:
                        tmp.unlink()
                        lines.append(f'config  removed stray {tmp.name}')
                    except OSError:
                        pass
            for path in self._files():
                try:
                    _, doc = _read_doc(path)
                except (ConfigError, FileNotFoundError) as e:
                    lines.append(getattr(e, 'text', str(e)))
                    continue
                try:
                    want = camera_file_name(doc.get('ip'), doc.get('port'))
                except ConfigError as e:
                    lines.append(f'{path.name}  {e.text}')
                    continue
                if want == path.name:
                    continue
                target = self.cameras_dir / want
                if target.exists() and os.path.samefile(target, path):
                    path.unlink()
                    lines.append(f'{path.name}  removed, {want} names the same camera')
                elif target.exists():
                    lines.append(f'{path.name}  names {doc.get("ip")} port {doc.get("port")}, as {want} does. '
                                 'Remove one of the two files.')
                else:
                    os.link(path, target)
                    path.unlink()
                    lines.append(f'{path.name}  renamed {want}')
            if self.cameras_dir.is_dir():
                _fsync_dir(self.cameras_dir)
            docs = [(path, doc) for path, _, doc in self._docs()]
            seen: dict = {}
            for path, doc in docs:
                other = seen.setdefault(doc['name'].casefold(), path)
                if other != path:
                    lines.append(f'{doc["name"]}  named in {other.name} and {path.name}. Rename or remove one.')
            for key in UNIQUE_KEYS:
                held: dict = {}
                for path, doc in docs:
                    value = get_path(doc, key, None)
                    if value is None:
                        continue
                    other = held.setdefault(value, path)
                    if other != path:
                        lines.append(f'{key}  {value} in {other.name} and {path.name}. Change one of them.')
            # An absent switch reads as on, so a file without it is linked too.
            linked = sorted((doc['name'] for _, doc in docs if switch_on(get_path(doc, MAVLINK_LINK_KEY, None))),
                            key=lambda n: (n.casefold(), n))
            for name in linked[1:]:
                try:
                    self.write_camera(name, {MAVLINK_LINK_KEY: False})
                except ConfigError as e:
                    lines.append(e.text)
                    continue
                lines.append(f'{name}  MAVLink link off, {linked[0]} keeps it')
        return lines


# Owner lock.

class OwnerLock:
    """flock on root/.lock, held for the life of the process that writes the root."""

    def __init__(self, fd: int):
        self._fd = fd

    def release(self) -> None:
        if self._fd >= 0:
            try:
                fcntl.flock(self._fd, fcntl.LOCK_UN)
            finally:
                os.close(self._fd)
                self._fd = -1


def acquire_owner(root=None) -> Optional[OwnerLock]:
    """The owner lock of root, None when another process holds it."""
    root = Path(root) if root is not None else config_root()
    root.mkdir(parents=True, exist_ok=True)
    fd = os.open(root / LOCK_FILE, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as e:
        os.close(fd)
        if e.errno in (errno.EAGAIN, errno.EACCES, errno.EWOULDBLOCK):
            return None
        raise
    return OwnerLock(fd)


# Init and migration.

def init_root(root=None) -> list:
    """Creates the root, its cameras, presets and calibrations folders and node.yaml from the template.

    Returns the paths created; an existing node.yaml is kept.
    """
    root = Path(root) if root is not None else config_root()
    made = []
    for folder in (root, root / CAMERAS_DIR, root / PRESETS_DIR, root / CALIBRATIONS_DIR):
        if not folder.is_dir():
            folder.mkdir(mode=0o755, parents=True, exist_ok=True)
            made.append(folder)
    node = root / NODE_FILE
    try:
        write_new(node, render('node', template('node')))
        made.append(node)
    except FileExistsError:
        pass
    return made


@dataclass(frozen=True)
class Split:
    node: dict
    cameras: list
    notes: list = field(default_factory=list)


def split_fleet(doc: Mapping) -> Split:
    """The node doc and full camera docs of a legacy fleet document; pure, nothing written.

    Retired keys are carried over and dropped; the node ROS and MAVLink switches are on when any camera has the
    branch on (an absent value counts as on); duplicate unique keys of a later camera are allocated afresh.
    """
    params = copy.deepcopy(params_block(doc))
    if params is None:
        raise ConfigError(f'refused - no {NODE_NAME}.ros__parameters block. Check that the file is a camera fleet '
                          'file.')
    listed = list(dict.fromkeys(_listed(params)))
    for name in listed:
        why = name_error(name)
        if why:
            raise ConfigError(why, 'name')
        if not isinstance(params.get(name), dict):
            params[name] = {}
    chosen = {}
    for name in listed:
        block = params[name]
        prof = block.get('profile')
        if not prof:
            model = get_path(block, 'identity.model', None)
            prof = profiles_mod.profile_for_model(model) if model else 'generic'
        chosen[name] = model_defaults(str(prof), _variant_model(block))
        # video.compress false covered every stream, listed or not: each profile stream gets an entry to carry it.
        if get_path(block, 'video.compress', None) is False:
            streams = get_path(block, 'video.streams', None)
            streams = streams if isinstance(streams, dict) else {}
            for stream in get_path(chosen[name].block, 'video.streams', {}):
                streams.setdefault(stream, {})
            put_parts(block, ('video', 'streams'), streams)
    _retire(params)
    notes = []
    node = template('node')
    _overlay(node, {k: v for k, v in params.items() if k != 'cameras' and k not in listed})
    for key in NODE_SWITCHES:
        on = any(switch_on(get_path(params[n], key, None)) for n in listed)
        put_parts(node, tuple(key.split('.')), on)
        notes.append(f'{key}  {"true" if on else "false"} from the camera blocks')
    cameras = []
    for name in listed:
        block = params[name]
        md = chosen[name]
        cam = _overlay(md.block, block)
        cam['profile'] = md.profile
        # A camera block without a branch switch ran that branch; the template may set it off.
        for key in NODE_SWITCHES:
            if get_path(block, key, None) is None:
                put_parts(cam, tuple(key.split('.')), True)
        if cam.get('ip') in (None, ''):
            raise ConfigError(f'{name}  refused - no address. Set {name}.ip, then run the split again.', 'ip')
        camera_file_name(cam['ip'], cam['port'])
        cameras.append({'name': name, 'origin': {'model': md.model, 'defaults_version': md.version}, **cam})
    seen: dict = {}
    for cam in cameras:
        where = (str(cam['ip']), cam['port'])
        if where in seen:
            raise ConfigError(f'refused - {where[0]} port {where[1]} is held by cameras {seen[where]} and '
                              f'{cam["name"]}. Give one of them another address, then run the split again.', 'ip')
        seen[where] = cam['name']
    for key in UNIQUE_KEYS:
        parts = tuple(key.split('.'))
        explicit = {c['name']: get_path(params[c['name']], key, None) for c in cameras}
        taken: dict = {key: set()}
        holders: dict = {}
        for cam in cameras:
            value = explicit[cam['name']]
            if value is not None and value not in taken[key] and get_parts(cam, parts) is not _MISSING:
                taken[key].add(value)
                holders[cam['name']] = value
        for cam in cameras:
            if cam['name'] in holders or get_parts(cam, parts) is _MISSING:
                continue
            value = get_parts(cam, parts)
            if value in taken[key]:
                value = allocate(taken, key)
                put_parts(cam, parts, value)
                notes.append(f'{cam["name"]}.{key}  {value}, the file value was held by another camera')
            taken[key].add(value)
    return Split(node=node, cameras=cameras, notes=notes)


@dataclass(frozen=True)
class MigrationReport:
    status: str
    text: str
    written: list = field(default_factory=list)
    kept: Optional[Path] = None
    notes: list = field(default_factory=list)


def _same_text(path: Path, text: str) -> bool:
    try:
        return path.read_text(encoding='utf-8') == text
    except (OSError, UnicodeDecodeError):
        return False


def _link_new(target: Path, text: str) -> bool:
    """Writes target create-only through a pid-named temporary; False when target exists."""
    if target.exists():
        return False
    tmp = target.with_name(f'.{target.name}.{os.getpid()}.tmp')
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    try:
        os.link(tmp, target)
    finally:
        tmp.unlink()
    return True


def _move_files(source: Path, dest: Path, refusals: list) -> None:
    if not source.is_dir():
        return
    dest.mkdir(parents=True, exist_ok=True)
    for item in sorted(source.iterdir()):
        if not item.is_file():
            continue
        target = dest / item.name
        if target.exists():
            if target.read_bytes() == item.read_bytes():
                item.unlink()
            else:
                refusals.append(f'{item}  kept - {target} exists with other contents. Merge the two by hand.')
            continue
        try:
            os.link(item, target)
            item.unlink()
        except OSError as e:
            if e.errno != errno.EXDEV:
                raise
            shutil.copy2(item, target)
            item.unlink()
    _fsync_dir(dest)


def _comparable(doc: Mapping) -> dict:
    out = {k: copy.deepcopy(v) for k, v in doc.items() if k != 'origin'}
    _pop_pruned(out, 'identity.last_seen')
    return out


def migrate(legacy, root=None, dry_run: bool = False, owner: Optional[OwnerLock] = None) -> MigrationReport:
    """Splits a legacy cameras.yaml into node.yaml and camera files under root, then keeps it as cameras.yaml.bak.

    owner is the caller's owner lock; without one the split takes it and reports 'held' when another process has it.
    """
    legacy = Path(legacy)
    root = Path(root) if root is not None else config_root()
    if not legacy.is_file():
        return MigrationReport('nothing', f'config  {legacy} absent, nothing to split')
    lock = None
    if owner is None and not dry_run:
        lock = acquire_owner(root)
        if lock is None:
            return MigrationReport('held', f'config  {root} held by the running bridge; it splits {legacy.name} '
                                   'at its start')
    try:
        try:
            _, doc = _read_doc(legacy)
            split = split_fleet(doc)
        except ConfigError as e:
            return MigrationReport('refused', f'config  {legacy} kept: {e.text}')
        folder = get_path(split.node, 'recording.folder', None)
        if isinstance(folder, str) and folder and not folder.startswith('~') and not os.path.isabs(folder):
            put_parts(split.node, ('recording', 'folder'), str(legacy.resolve().parent.parent / folder))
        store = ConfigStore(root)
        texts = [(store.cameras_dir / camera_file_name(c['ip'], c['port']), render('camera', c)) for c in split.cameras]
        node_text = render('node', split.node)
        wanted = dict(texts)
        present = [e for e in store.list_cameras()
                   if not _same_text(store.cameras_dir / e.file, wanted.get(store.cameras_dir / e.file, ''))]
        if present:
            have = {e.name: store.load_camera(e.name) for e in present}
            same = all(c['name'] in have and _same_tree(_comparable(have[c['name']]), _comparable(c))
                       for c in split.cameras)
            if not same:
                return MigrationReport('refused', f'config  {legacy} kept: {root / CAMERAS_DIR} already contains '
                                       f'camera files. Remove {legacy.name} or the camera files, then start again.')
            texts = []
        for target, text in texts:
            if target.exists() and not _same_text(target, text):
                return MigrationReport('refused', f'config  {legacy} kept: {target} exists with other contents. '
                                       'Remove it, then run the split again.')
        node_free = (not store.node_path.exists() or _same_text(store.node_path, node_text)
                     or _same_text(store.node_path, render('node', template('node'))))
        if not present and not node_free:
            return MigrationReport('refused', f'config  {legacy} kept: {store.node_path} contains settings already. '
                                   'Remove it, then run the split again.')
        if dry_run:
            names = ', '.join(t.name for t, _ in texts) or 'no camera files'
            return MigrationReport('dry-run', f'config  {legacy.name} would split into {names} and {NODE_FILE}',
                                   [t for t, _ in texts], notes=list(split.notes))
        init_root(root)
        written = []
        for target, text in texts:
            if _link_new(target, text):
                written.append(target)
        _fsync_dir(store.cameras_dir)
        if not present and not _same_text(store.node_path, node_text):
            write_atomic(store.node_path, node_text)
            written.append(store.node_path)
        refusals: list = []
        _move_files(legacy.parent / PRESETS_DIR, store.presets_dir, refusals)
        _move_files(legacy.parent / CALIBRATIONS_DIR, store.calibrations_dir, refusals)
        kept = legacy.with_name(legacy.name + LEGACY_BACKUP_SUFFIX)
        os.replace(legacy, kept)
        _fsync_dir(legacy.parent)
        n = len(split.cameras)
        text = f'config  {legacy.name} split into {n} camera file{"" if n == 1 else "s"}, kept as {kept.name}'
        return MigrationReport('split', text, written, kept, list(split.notes) + refusals)
    finally:
        if lock is not None:
            lock.release()


def main(argv: Optional[list] = None) -> int:
    """Runs init [--dir D], split <legacy> [--dir D] [--dry-run] or list [--dir D].

    Exit 0 done, 1 refused, 2 held, 3 nothing to do.
    """
    parser = argparse.ArgumentParser(prog='skydroid_core config')
    sub = parser.add_subparsers(dest='verb', required=True)
    for verb in ('init', 'split', 'list'):
        p = sub.add_parser(verb)
        p.add_argument('--dir', default=None)
        if verb == 'split':
            p.add_argument('legacy')
            p.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(argv)
    root = Path(os.path.expanduser(args.dir)) if args.dir else config_root()
    if args.verb == 'init':
        made = init_root(root)
        print(f'config  {root} created' if made else f'config  {root} present')
        return EXIT_DONE if made else EXIT_NOTHING
    if args.verb == 'list':
        try:
            store = ConfigStore(root)
            for e in store.list_cameras():
                print(f'{e.name}  {e.file}  {e.model or e.profile}  defaults {e.defaults_version}')
        except ConfigError as e:
            print(e.text)
            return EXIT_REFUSED
        return EXIT_DONE
    report = migrate(args.legacy, root, dry_run=args.dry_run)
    print(report.text)
    for note in report.notes:
        print(note)
    return {'split': EXIT_DONE, 'dry-run': EXIT_DONE, 'nothing': EXIT_NOTHING,
            'held': EXIT_HELD}.get(report.status, EXIT_REFUSED)


if __name__ == '__main__':
    sys.exit(main())
