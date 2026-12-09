"""This module runs the cameras, AI channels, pointing loops, MAVLink and video of the camera files without ROS."""

from __future__ import annotations

import argparse
import calendar
import copy
import dataclasses
import functools
import inspect
import ipaddress
import logging
import math
import os
import shutil
import signal
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional

import yaml

from . import identity as idn
from . import media, profiles
from .ai_channel import AiChannel
from .camera import (INSTALL_ANGLE_DEG, MOUNT_OF_MODE, RECORD_TARGETS, RECORDING_DEFAULTS,
                     RETIRED_SETTINGS, TARGET_ON, mount_choices)
from .camera import SkydroidCamera as TopCamera
from .config_store import switch_on
from .control_plane import start_control_plane
from .pointer import Pointer
from .vehicle_state import MAVLINK, POSITION_HOLD_S, TF, VehicleState

NODE_NAME = 'skydroid_cam_bridge'
AI_PORT = 1030
TF_MAX_AGE_S = 0.3
STATUS_RATE_HZ = 1.0
RESTART_COMMAND = 'sudo systemctl restart skydroid_bridge.service'
NO_STORE = 'refused - no config folder. Start the core with --config-dir.'
DISCOVERY_TIMEOUT_S = 0.3
DISCOVERY_PERIOD_S = 30.0
# A link loss shorter than this ends without a sweep.
REDISCOVER_DELAY_S = 2.0
REDISCOVER_PERIOD_S = 10.0
# A camera not answering this long after start is swept for; above the VER budget of 3 x 0.5 s.
REDISCOVER_START_S = 10.0
IDENTITY_TICK_S = 1.0
IDENTITY_JOIN_S = 3.0
# A link-up rewrites identity.last_seen only when the stored one is older; the camera file is not written per link-up.
LAST_SEEN_REFRESH_S = 3600.0
BYTES_PER_MB = 1024 * 1024
MEDIA_USAGE_TTL_S = 10.0
POINTER_KEYS = (
    ('gimbal.slew_dps', 'slew_dps', float),
    ('gimbal.rate_zoom_scaled', 'rate_zoom_scaled', bool),
    ('gimbal.rate_cmd_timeout_s', 'rate_cmd_timeout_s', float),
    ('gimbal.follow.time_constant_s', 'follow_time_constant_s', float),
    ('gimbal.follow.deadband_deg', 'follow_deadband_deg', float),
    ('gimbal.track.min_horiz_m', 'track_min_horiz_m', float),
    ('state.position_hold_s', 'position_hold_s', float),
)
POINTER_ATTRS = frozenset(k for k, _, _ in POINTER_KEYS)
# Camera keys only the ROS adapter reads; a change rebuilds the camera's ROS surfaces and the camera link keeps running.
ROS_BRANCH_KEYS = ('ros', 'tf', 'video.reliable', 'video.output_encoding', 'video.streams.<stream>.raw',
                   'video.streams.<stream>.compressed', 'video.streams.<stream>.packets',
                   'video.streams.<stream>.max_fps', 'video.streams.<stream>.optical_frame',
                   'video.streams.<stream>.calibration')
# ROS branch keys the core reads at a camera start; the core keeps a TF vehicle state for every camera.
CORE_ROS_KEYS = ()

# Alternate names of pointer keys, read where a camera file contains them.
POINTER_KEY_FORMER = {'gimbal.track.min_horiz_m': 'gimbal.look_at.min_horiz_m'}
# Camera mavlink keys whose behaviour is fixed; a block that still contains one passes none to the MAVLink bridge.
FIXED_MAVLINK_KEYS = ('heartbeat_hz', 'attitude_status_hz', 'gimbal_command_path', 'allow_fmu_roi',
                      'feed_autopilot_attitude')
# Settings a fleet settings block can still contain that no camera uses.
RETIRED_SETTING_KEYS = frozenset(RETIRED_SETTINGS) | {'video.allow_encoder_change'}

_TRUE = ('true', '1', 'yes', 'on')
_FALSE = ('false', '0', 'no', 'off')


def ros_branch_key(path: str) -> bool:
    """True for a camera key ROS_BRANCH_KEYS lists, a key of any stream included."""
    parts = str(path).split('.')
    if parts[:2] == ['video', 'streams'] and len(parts) > 3:
        parts[2] = '<stream>'
    dotted = '.'.join(parts)
    return any(dotted == k or dotted.startswith(k + '.') for k in ROS_BRANCH_KEYS)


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


def unflatten(flat: dict) -> dict:
    """{'a.b': 1, 'c': 2} as {'a': {'b': 1}, 'c': 2}."""
    out: dict = {}
    for key, value in flat.items():
        put_path(out, key, value)
    return out


def config_store_module():
    from . import config_store
    return config_store


def is_config_root(path) -> bool:
    """True when path is a config folder (node file and camera files); False for a legacy cameras.yaml."""
    try:
        return bool(path) and Path(path).is_dir()
    except (OSError, TypeError, ValueError):
        return False


def open_store(root):
    return config_store_module().ConfigStore(root)


def store_flat(store) -> dict:
    """Flat parameters of the node file and every camera file, in the shape read_fleet_file returns."""
    return params_flat(store.as_fleet(), str(store.root))


def config_refusal(e: BaseException) -> str:
    """The printed line of a refused config change."""
    return str(getattr(e, 'text', '') or e or type(e).__name__)


def read_fleet_file(path: str) -> dict:
    """Flat parameters of a config folder, or of node skydroid_cam_bridge (or the /** block) in a ROS parameter file."""
    if is_config_root(path):
        return store_flat(open_store(path))
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return params_flat(data, path)


def params_flat(data, path: str) -> dict:
    data = data if isinstance(data, dict) else {}
    for key in (NODE_NAME, '/' + NODE_NAME, '/**'):
        block = data.get(key)
        if isinstance(block, dict) and isinstance(block.get('ros__parameters'), dict):
            return flatten(block['ros__parameters'])
    raise ValueError(f'{path}  no {NODE_NAME}.ros__parameters block')


def flag(value, default: bool) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    text = str(value).strip().lower()
    if text in _TRUE:
        return True
    if text in _FALSE:
        return False
    raise ValueError(f'{value!r} is not a bool')


def cfg_get(cfg: dict, dotted: str, default=None):
    d: Any = cfg
    for part in dotted.split('.'):
        if not isinstance(d, dict) or part not in d:
            return default
        d = d[part]
    return default if d is None else d


def camera_config(flat: dict, name: str) -> dict:
    """Nested configuration of one camera; settings is the flat record of the changed camera settings."""
    prefix = f'{name}.'
    sub = {k[len(prefix):]: v for k, v in flat.items() if k.startswith(prefix) and v is not None}
    cfg = unflatten({k: v for k, v in sub.items() if not k.startswith('settings.')})
    cfg['settings'] = {k[len('settings.'):]: v for k, v in sub.items()
                       if k.startswith('settings.') and k[len('settings.'):] not in RETIRED_SETTING_KEYS}
    cfg['recording'] = recording_config(flat, name)
    return cfg


def recording_config(flat: dict, name: str) -> dict:
    """The RECORDING_DEFAULTS keys of one camera: targets and streams from its block, the rest from the node block.

    folder is the absolute media folder: ~ is the home folder, a relative value is relative to the workspace.
    """
    out = dict(RECORDING_DEFAULTS)
    out.update({k: flat[f'recording.{k}'] for k in RECORDING_DEFAULTS
                if k not in RECORD_TARGETS and flat.get(f'recording.{k}') is not None})
    out['folder'] = str(media.media_root(out.get('folder') or media.MEDIA_FOLDER_DEFAULT, workspace_root()))
    out.update({k: flat[f'{name}.recording.{k}'] for k in RECORD_TARGETS
                if flat.get(f'{name}.recording.{k}') is not None})
    streams = flat.get(f'{name}.recording.streams')
    if isinstance(streams, (list, tuple)) and streams:
        out['streams'] = [str(s) for s in streams]
    return out


@dataclass(frozen=True)
class NodeSwitches:
    """Parts this process runs, ROS and MAVLink, the camera search at start, and whether adapters serve the branches."""

    ros: bool = True
    mavlink: bool = True
    discovery: bool = False
    # ROS and MAVLink run as adapter services: this process stores the vehicle states they feed over the control socket.
    adapters: bool = False


@dataclass(frozen=True)
class Switches:
    ros: bool
    mavlink: bool
    ai: bool
    streams: tuple


def node_switches(flat: dict, ros: bool = True) -> NodeSwitches:
    """Process switches: ros says whether this process runs ROS; discovery.enabled is the one node key read."""
    return NodeSwitches(ros=bool(ros), discovery=flag(flat.get('discovery.enabled'), True))


def any_ros(flat: dict) -> bool:
    """True when a listed camera has ROS on; the bridge then runs its ROS node."""
    names = flat.get('cameras') or []
    if isinstance(names, str):
        names = [names]
    return any(switch_on(flat.get(f'{n}.ros.enabled')) for n in names)


def camera_switches(cfg: dict, node: NodeSwitches, profile=None) -> Switches:
    """One camera's switches: ROS and MAVLink from its block, AI where the profile has an AI block, every stream."""
    if profile is None:
        try:
            profile = load_profile(cfg)
        except Exception:
            profile = None
    return Switches(
        ros=node.ros and switch_on(cfg_get(cfg, 'ros.enabled')),
        mavlink=node.mavlink and switch_on(cfg_get(cfg, 'mavlink.enabled')),
        ai=bool(getattr(profile, 'ai', None)),
        streams=tuple(getattr(profile, 'streams', None) or ()),
    )


def switches_off(cfg: dict, node: NodeSwitches) -> list:
    """Camera file keys of the camera switches that are off."""
    return [key for key in ('ros.enabled', 'mavlink.enabled') if not switch_on(cfg_get(cfg, key))]


def call_accepting(fn: Callable, *args, **kwargs):
    """fn(*args, **kwargs) without the keyword arguments fn does not declare."""
    try:
        params = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return fn(*args, **kwargs)
    if any(p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values()):
        return fn(*args, **kwargs)
    return fn(*args, **{k: v for k, v in kwargs.items() if k in params})


def discover_configs(flat: dict, known: dict, log, store=None, skip: Optional[Callable[[str], bool]] = None) -> dict:
    """{name: config} of each camera found off the known addresses and given its camera file in store.

    skip(model) True leaves a found camera out."""
    from .discovery import discover
    subnets = idn.configured_subnets(flat.get('discovery.subnets'))
    timeout = flat.get('discovery.timeout_s')
    timeout = DISCOVERY_TIMEOUT_S if timeout in (None, '') else float(timeout)
    prefix = flat.get('discovery.name_prefix')
    prefix = prefix if isinstance(prefix, str) and prefix else 'cam'
    known_ips = {str(c.get('ip')) for c in known.values() if c.get('ip')}
    found: dict = {}
    try:
        hits = discover(subnets, timeout_s=timeout)
    except Exception as e:
        log.error(f'discovery  {e}')
        return found
    for hit in hits:
        ip, model = str(hit[0]), hit[1]
        if ip in known_ips or (skip is not None and skip(str(model))) or store is None:
            continue
        name = f'{prefix}_{ip.rsplit(".", 1)[-1]}'
        profile = profiles.profile_for_model(model)
        try:
            # The recorded model selects the profile variant the camera starts on.
            store.create_camera(name, profile, ip, values={'identity.model': str(model)})
            found[name] = camera_config(store_flat(store), name)
        except Exception as e:
            log.error(f'discovery  {name} {ip}: camera file not written, {config_refusal(e)}')
            continue
        log.info(f'discovery  {name} {ip} {model}')
    return found


def fleet_configs(flat: dict, node: NodeSwitches, log, store=None) -> dict:
    """{camera name: config} of every listed camera, plus the cameras found and written to store when one is given."""
    names = [str(n) for n in (flat.get('cameras') or [])]
    configs = {n: camera_config(flat, n) for n in names}
    if node.discovery and store is not None:
        # A listed camera that moved while the core was down gets a follow offer from its identity sweep.
        recorded = {idn.model_key(cfg_get(c, 'identity.model')) for c in configs.values()} - {''}
        found = discover_configs(flat, configs, log, store, skip=lambda model: idn.model_key(model) in recorded)
        configs.update(found)
    return configs


class CameraSearch:
    """Searches discovery.subnets every period_s while discovery.enabled is on; found(names) gets each new camera."""

    def __init__(self, read_flat: Callable[[], dict], store, found: Callable[[list], None], log,
                 hold: Callable[[], bool] = lambda: False, down: Callable[[], set] = set,
                 period_s: float = DISCOVERY_PERIOD_S):
        self.read_flat = read_flat
        self.store = store
        self.found = found
        self.log = log
        # hold() True skips a search; down() names the recorded models of the cameras without a link.
        self.hold = hold
        self.down = down
        self.period_s = period_s
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._said: set = set()

    def tick(self) -> list:
        """Runs one search and returns the names of the cameras it gave a camera file."""
        if self._stop.is_set():
            return []
        try:
            flat = self.read_flat()
        except Exception as e:
            self.log.warning(f'discovery  {config_refusal(e)}')
            return []
        if not flag(flat.get('discovery.enabled'), True) or self.hold():
            return []
        known = {str(n): camera_config(flat, str(n)) for n in (flat.get('cameras') or [])}
        down = {idn.model_key(m) for m in self.down()} - {''}
        found = sorted(discover_configs(flat, known, _OnceLog(self.log, self._said), self.store,
                                        skip=lambda model: (idn.model_key(model) in down or self.hold()
                                                            or self._stop.is_set())))
        if found and not self._stop.is_set():
            self.found(found)
        return found

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name='camera-search', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=IDENTITY_JOIN_S)

    def _run(self) -> None:
        while not self._stop.wait(self.period_s):
            try:
                self.tick()
            except Exception as e:
                self.log.error(f'discovery  {type(e).__name__}: {e}')


class _OnceLog:
    """The search log with each error line printed once; the search repeats every period."""

    def __init__(self, log, said: set):
        self.log, self.said = log, said
        self.info = log.info

    def error(self, line: str) -> None:
        if line not in self.said:
            self.said.add(line)
            self.log.error(line)


def node_mavlink_config(flat: dict) -> dict:
    """Node mavlink block: the port and address of the camera definition server."""
    sub = {k[len('mavlink.'):]: v for k, v in flat.items() if k.startswith('mavlink.') and v is not None}
    for key in ('enabled', 'camera_definition.serve'):
        sub.pop(key, None)
    return unflatten(sub)


@dataclass
class Unit:
    name: str
    profile: Any
    ip: str
    cfg: dict
    switches: Switches
    camera: Any
    # The MAVLink branch's vehicle state, fed by the autopilot; tf_vehicle is the ROS branch's, fed from TF.
    vehicle: Any = None
    tf_vehicle: Any = None
    pointer: Any = None
    ai: Any = None
    mavlink: Any = None
    surfaces: dict = field(default_factory=dict)
    # True when start_unit runs the pointer thread; false when a ROS timer or the MAVLink bridge drives it.
    pointer_thread: bool = False
    poller: Any = None
    identity: Any = None
    frame_photos: Any = None


class SkydroidCamera(TopCamera):
    """SkydroidCamera whose state recording_targets also carries card_s and host_s, s since each target started."""

    clock = staticmethod(time.monotonic)

    @functools.wraps(TopCamera.__init__)
    def __init__(self, *args, **kwargs):
        self._target_since: dict = {}
        self._target_lock = threading.Lock()
        super().__init__(*args, **kwargs)

    @property
    def state(self) -> dict:
        s = super().state
        targets = s.get('recording_targets')
        if not isinstance(targets, dict):
            return s
        now = self.clock()
        out = dict(targets)
        # A target start is stamped at the next state read: record() and every status poll read state.
        with self._target_lock:
            for t in RECORD_TARGETS:
                if targets.get(t) == TARGET_ON:
                    out[f'{t}_s'] = round(max(0.0, now - self._target_since.setdefault(t, now)), 1)
                else:
                    self._target_since.pop(t, None)
                    out[f'{t}_s'] = 0.0
        s['recording_targets'] = out
        return s


class StatusPoller:
    """Calls camera.poll_status() at a fixed rate for a camera whose status no ROS timer polls."""

    def __init__(self, name: str, camera, rate_hz: float, log):
        self.name = name
        self.camera = camera
        self.period_s = 1.0 / rate_hz
        self.log = log
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f'status-{name}', daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=5.0)

    def _run(self) -> None:
        while not self._stop.wait(self.period_s):
            try:
                self.camera.poll_status()
            except Exception as e:
                self.log.warning(f'{self.name}.status  {e}')


def load_profile(cfg: dict):
    """Profile named by cfg, with the variant of the model the camera last reported (C12PRO on the C12 profile)."""
    return profiles.load_profile(str(cfg.get('profile', 'generic')), model=cfg_get(cfg, 'identity.model') or None)


def _optional_int(value):
    return int(value) if value is not None else None


def make_camera(name: str, profile, ip: str, cfg: dict, logger):
    """The camera of one camera config; its rate frame comes from the profile."""
    return call_accepting(
        SkydroidCamera, name, profile, ip,
        port=_optional_int(cfg.get('port')),
        transport_kind=str(cfg['transport']) if cfg.get('transport') else None,
        logger=logger,
        camera_port=_optional_int(cfg.get('camera_port')),
        camera_transport_kind=str(cfg['camera_transport']) if cfg.get('camera_transport') else None,
        header_fallback=flag(cfg_get(cfg, 'top.header_fallback'), True),
        local_port=_optional_int(cfg_get(cfg, 'top.local_port')),
    )


def configure_camera(unit: 'Unit', log) -> None:
    """Writes the camera file options onto the camera object before its link comes up."""
    camera, cfg, name = unit.camera, unit.cfg, unit.name

    def put(key, attr, convert):
        value = cfg_get(cfg, key)
        if value is None:
            return
        try:
            setattr(camera, attr, convert(value))
        except (TypeError, ValueError) as e:
            log.error(f'{name}.{key}  {value!r} rejected, {e}')

    mount = cfg_get(cfg, 'gimbal.mount')
    if mount is not None:
        offered = mount_choices(unit.profile)
        mode = MOUNT_OF_MODE.get(str(mount), str(mount))
        if mode in offered:
            camera.mount = mode
        elif offered:
            log.error(f'{name}.gimbal.mount  {mount!r} rejected, expected one of {list(offered)}')
        else:
            log.error(f'{name}.gimbal.mount  absent on {unit.profile.model}. Remove the key.')
    put('gimbal.slew_dps', 'slew_dps', float)
    put('zoom.continuous_hz', 'zoom_continuous_hz', float)
    put('zoom.cmd_timeout_s', 'zoom_cmd_timeout_s', float)
    put('capture.geotag_on_camera', 'geotag_on_camera', lambda v: flag(v, False))
    camera.vehicle = unit.vehicle
    recording, set_recording = cfg.get('recording'), getattr(camera, 'set_recording_config', None)
    if callable(set_recording):
        set_recording(recording if isinstance(recording, dict) else None)
    saved, set_saved = cfg.get('settings'), getattr(camera, 'set_saved_settings', None)
    if callable(set_saved):
        dropped = set_saved(dict(saved) if isinstance(saved, dict) else {}) or {}
        for key, why in dropped.items():
            log.warning(f'{name}.settings.{key}  {why}')
    # The rangefinder switch reads the range every 500 ms; a rate above 0 turns it on.
    camera.range_poll_hz = 2.0 if flag(cfg_get(cfg, 'rangefinder.enabled'), False) else 0.0
    put('ai.install_angle_deg', 'install_angle_deg', install_angle)


def install_angle(value) -> float:
    """The nose install angle in degrees inside INSTALL_ANGLE_DEG."""
    lo, hi = INSTALL_ANGLE_DEG
    deg = float(value)
    if not lo <= deg <= hi:
        raise ValueError(f'expected {lo:g} to {hi:g}')
    return deg


def make_mavlink_vehicle() -> VehicleState:
    """Vehicle state the MAVLink branch feeds from the autopilot, at the fixed attitude and position timeouts."""
    return VehicleState(MAVLINK)


def make_tf_vehicle(name: str, cfg: dict, log) -> VehicleState:
    """Vehicle state the ROS branch feeds from the TF tree; a pose older than tf.max_age_s is stale."""
    values = {}
    for key, default in (('tf.max_age_s', TF_MAX_AGE_S), ('state.position_hold_s', POSITION_HOLD_S)):
        try:
            value = float(cfg_get(cfg, key, default))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError('expected a number of seconds >= 0')
        except (TypeError, ValueError) as e:
            log.error(f'{name}.{key}  {cfg_get(cfg, key)!r} rejected, {e}')
            value = default
        values[key] = value
    age = values['tf.max_age_s']
    return VehicleState(TF, attitude_timeout_s=age, position_timeout_s=age,
                        position_hold_s=values['state.position_hold_s'])


def unit_vehicles(unit: 'Unit') -> dict:
    """{command source: vehicle state} the pointer reads: MAVLink commands the autopilot, ROS commands TF."""
    return {'mavlink': unit.vehicle, 'ros': unit.tf_vehicle}


def make_ai(cfg: dict, profile, ip: str, logger) -> AiChannel:
    """AI channel to the profile's AI port, from the camera's AI port on the bridge."""
    port = (getattr(profile, 'ai', None) or {}).get('port') or AI_PORT
    return AiChannel(ip, port=int(port), local_port=int(cfg_get(cfg, 'ai.local_port', AI_PORT)), model=profile.model,
                     logger=logger)


def apply_pointer_config(pointer, cfg: dict, log, name: str) -> None:
    """Writes the camera file pointing keys onto the pointer; an invalid value keeps the pointer default."""
    for key, attr, kind in POINTER_KEYS:
        value = cfg_get(cfg, key)
        if value is None and key in POINTER_KEY_FORMER:
            key = POINTER_KEY_FORMER[key]
            value = cfg_get(cfg, key)
        if value is None:
            continue
        try:
            value = flag(value, False) if kind is bool else kind(value)
        except (TypeError, ValueError) as e:
            log.error(f'{name}.{key}  {value!r} rejected, {e}')
            continue
        setattr(pointer, attr, value)


def mavlink_config(unit: Unit, node_mavlink: dict) -> dict:
    """The camera mavlink block without its fixed keys, plus the camera keys the MAVLink components read."""
    cfg = unit.cfg
    mav_cfg = {k: v for k, v in (cfg.get('mavlink') or {}).items() if k not in FIXED_MAVLINK_KEYS}
    port = cfg_get(mav_cfg, 'endpoint.port')
    mav_cfg['endpoint'] = {} if port is None else {'port': port}
    mav_cfg.setdefault('rate_cmd_timeout_s', cfg_get(cfg, 'gimbal.rate_cmd_timeout_s', 0.5))
    mav_cfg.setdefault('custom_name', unit.name)
    mav_cfg['zoom'] = dict(cfg.get('zoom') or {})
    if node_mavlink.get('camera_definition'):
        mav_cfg['camera_definition'] = dict(node_mavlink['camera_definition'])
    return mav_cfg


def make_mavlink(unit: Unit, node_mavlink: dict, logger):
    try:
        from .mavlink_bridge import MavlinkCameraBridge
    except ImportError as e:
        if (e.name or '').split('.')[0] != 'pymavlink':
            raise
        from .mavlink_router import INSTALL_FIX
        raise RuntimeError(f'refused - pymavlink not installed. {INSTALL_FIX}') from None
    mav_cfg = mavlink_config(unit, node_mavlink)
    return call_accepting(MavlinkCameraBridge, unit.camera, unit.profile, mav_cfg, logger=logger,
                          pointer=unit.pointer, vehicle=unit.vehicle, ai=unit.ai)


def _step(log, label: str, fn: Callable, *args, **kwargs):
    """fn(*args, **kwargs), or None with one error line naming the part that failed."""
    try:
        return fn(*args, **kwargs)
    except Exception as e:
        log.error(f'{label}  {e}')
        return None


def make_pointer(camera, vehicles, logger):
    """Pointer over camera.gimbal_port(), or None for a camera without one."""
    make = getattr(camera, 'gimbal_port', None)
    return Pointer(make(), vehicles, logger) if callable(make) else None


def adopt_pointer(unit: Unit, pointer, log, thread: bool) -> None:
    """Makes pointer the one pointer of the unit unless the unit already has one."""
    if unit.pointer is not None or pointer is None:
        return
    unit.pointer = pointer
    unit.pointer_thread = thread
    use_vehicles, apply_profile = getattr(pointer, 'use_vehicles', None), getattr(pointer, 'apply_profile', None)
    if callable(use_vehicles):
        use_vehicles(unit_vehicles(unit))
    if callable(apply_profile):
        apply_profile(unit.profile)
    apply_pointer_config(pointer, unit.cfg, log, unit.name)


def build_unit(name: str, cfg: dict, node: NodeSwitches, logger, log) -> Unit:
    """Builds the unstarted camera unit for one camera config."""
    profile = load_profile(cfg)
    ip = str(cfg.get('ip') or profile.default_ip)
    camera = make_camera(name, profile, ip, cfg, logger)
    unit = Unit(name=name, profile=profile, ip=ip, cfg=cfg, switches=camera_switches(cfg, node, profile),
                camera=camera)
    if unit.switches.mavlink or (node.adapters and switch_on(cfg_get(cfg, 'mavlink.enabled'))):
        unit.vehicle = _step(log, f'{name}.mavlink', make_mavlink_vehicle)
    if unit.switches.ros or node.adapters:
        unit.tf_vehicle = make_tf_vehicle(name, cfg, log)
    if unit.switches.ai:
        unit.ai = _step(log, f'{name}.ai', make_ai, cfg, profile, ip, logger)
        if unit.ai is not None:
            _step(log, f'{name}.ai', camera.attach_ai, unit.ai)
    _step(log, f'{name}.camera', configure_camera, unit, log)
    adopt_pointer(unit, _step(log, f'{name}.pointer', make_pointer, camera, unit_vehicles(unit), logger), log, True)
    return unit


def attach_mavlink(unit: Unit, node_mavlink: dict, logger, log) -> None:
    """MAVLink bridge when the switches allow it; it shares the unit pointer or supplies one."""
    if not unit.switches.mavlink:
        return
    unit.mavlink = _step(log, f'{unit.name}.mavlink', make_mavlink, unit, node_mavlink or {}, logger)
    if unit.mavlink is not None:
        adopt_pointer(unit, getattr(unit.mavlink, 'pointer', None), log, False)


def start_unit(unit: Unit, log, status_rate_hz: float = STATUS_RATE_HZ) -> None:
    """Starts the camera link, then the AI channel, the pointing loop, the surfaces, MAVLink and the status poll."""
    unit.camera.start()
    name = unit.name
    if unit.ai is not None:
        _step(log, f'{name}.ai', unit.ai.start)
    if unit.pointer is not None and unit.pointer_thread:
        _step(log, f'{name}.pointer', unit.pointer.start)
    for key, surface in unit.surfaces.items():
        if hasattr(surface, 'start'):
            _step(log, f'{name}.{key}', surface.start)
    if unit.mavlink is not None:
        _step(log, f'{name}.mavlink', unit.mavlink.start)
    polled = any(callable(getattr(s, 'publish_status', None)) for s in unit.surfaces.values())
    # The camera re-links and reads REC and SDC only from poll_status; without a ROS status timer it runs here.
    if not polled and status_rate_hz > 0 and callable(getattr(unit.camera, 'poll_status', None)):
        unit.poller = StatusPoller(name, unit.camera, float(status_rate_hz), log)
        unit.poller.start()


def shutdown_units(units: list, log, video=None) -> None:
    """Stops the pointer loops and surfaces, MAVLink, gimbal motion, the video manager, then the cameras."""

    def run(label, fn):
        try:
            fn()
        except Exception as e:
            log.warning(f'{label}  {e}')

    # No sweep or address move starts while the units stop.
    for u in units:
        if getattr(u, 'identity', None) is not None:
            run(f'{u.name}.identity', u.identity.stop)
    for u in units:
        if u.poller is not None:
            run(f'{u.name}.status', u.poller.stop)
        for key, surface in reversed(list(u.surfaces.items())):
            if hasattr(surface, 'stop'):
                run(f'{u.name}.{key}', surface.stop)
        if u.pointer is not None:
            run(f'{u.name}.pointer', u.pointer.shutdown)
    for u in units:
        if u.mavlink is not None:
            run(f'{u.name}.mavlink', u.mavlink.stop)
    # The video stop can outlast the service stop budget; the gimbal halts before it.
    for u in units:
        tags = set(getattr(u.profile, 'supports', ()) or ())
        if not tags or {'GSP', 'GSY'} & tags:
            run(f'{u.name}.stop_motion', u.camera.stop_motion)
    if video is not None:
        run('video', video.shutdown)
    for u in units:
        camera = u.camera
        if 'GAA' in u.profile.supports:
            run(f'{u.name}.attitude_stream_hz', lambda c=camera: c.attitude_stream(0))
        if u.ai is not None:
            run(f'{u.name}.ai', u.ai.stop)
        run(f'{u.name}.camera', camera.stop)


WORKSPACE_ENV = 'SKYDROID_WS'


def workspace_root() -> Path:
    """Nearest parent of this package containing src and install, else the SKYDROID_WS folder run.sh sets."""
    for p in Path(__file__).resolve().parents:
        if (p / 'src').is_dir() and (p / 'install').is_dir():
            return p
    value = os.environ.get(WORKSPACE_ENV)
    if value:
        return Path(value)
    raise FileNotFoundError(f'workspace  not found above {Path(__file__).resolve().parent}. Run ./install.sh.')


def _folder_bytes(folder: Path) -> int:
    total = 0
    for dirpath, _, files in os.walk(folder):
        for f in files:
            try:
                total += os.lstat(os.path.join(dirpath, f)).st_size
            except OSError:
                continue
    return total


PHOTO_REFUSED = 'System storage photo refused - '


def photo_space_refusal(photos: Path, folder: Path, recording: dict) -> str:
    """'' when photos takes one more photo within the minimum free space and the size cap, else the refusal."""
    head = PHOTO_REFUSED
    try:
        photos.mkdir(mode=0o755, parents=True, exist_ok=True)
        st = os.statvfs(photos)
    except OSError:
        st = None
    if st is None or not os.access(photos, os.W_OK):
        return f'{head}{photos} not writable. Set Media folder on the Node tab to a writable folder.'
    free_mb = st.f_bavail * st.f_frsize // BYTES_PER_MB
    try:
        min_free, max_mb = int(recording.get('min_free_mb') or 0), float(recording.get('max_mb') or 0)
    except (TypeError, ValueError):
        min_free, max_mb = int(RECORDING_DEFAULTS['min_free_mb']), 0.0
    if free_mb < min_free:
        return f'{head}{photos} free {free_mb} MB, minimum {min_free} MB. Free disk space.'
    if max_mb > 0:
        used = _folder_bytes(folder) / BYTES_PER_MB
        if used >= max_mb:
            return f'{head}{folder} used {used:.0f} MB, size cap {max_mb:g} MB. Delete files on the Media page.'
    return ''


def stamp_time(stamp: str) -> Optional[float]:
    """Epoch seconds of a capture stamp YYYYMMDD_HHMMSS_mmm in host local time; None for another form."""
    try:
        t = time.mktime(time.strptime(str(stamp)[:15], '%Y%m%d_%H%M%S'))
        return t + int(str(stamp)[16:19] or 0) / 1000.0
    except (ValueError, OverflowError):
        return None


class FramePhotos:
    """System storage photos of one decoded frame per stream: the web UI's preview decoder, else one relay grab."""

    def __init__(self, unit: Unit, root=None, grab: Optional[Callable] = None, preview_path: str = ''):
        self.unit = unit
        self.root = Path(root) if root else workspace_root()
        self.preview_path = str(preview_path or '')
        # The camera folder of the media folder (media.camera_folders); the context sets it at each camera start.
        self.folder = unit.name
        self._grab = grab
        self._hardware: Optional[bool] = None
        self._lock = threading.Lock()

    def photo_available(self, stream: Optional[str] = None) -> bool:
        entries = getattr(self.unit.profile, 'streams', None) or {}
        names = [stream] if stream else list(entries)
        return any(isinstance(entries.get(s), dict) and bool(entries[s].get('url')) for s in names)

    def _frame(self, spec, stream: str) -> bytes:
        from . import webui
        if self.preview_path:
            jpeg = webui.preview_frame(self.preview_path, self.unit.name, stream)
            if jpeg is not None:
                return jpeg
        if self._grab is not None:
            return self._grab(spec)
        if self._hardware is None:
            self._hardware = webui.hardware_decoding()
        return webui.grab_frame(spec, self._hardware)

    def media_root(self) -> Path:
        recording = getattr(self.unit.camera, 'recording', None) or dict(RECORDING_DEFAULTS)
        return media.media_root(recording.get('folder') or media.MEDIA_FOLDER_DEFAULT, self.root)

    def _save(self, stream: str, root: Path, stamp: str) -> str:
        from . import webui
        jpeg = self._frame(webui.stream_spec(self.unit, stream), stream)
        path = media.picture_path(root, self.folder, stamp, stream)
        part = path.with_name(path.name + '.part')
        try:
            part.write_bytes(jpeg)
            os.replace(part, path)
        except OSError:
            part.unlink(missing_ok=True)
            raise
        t = stamp_time(stamp)
        if t is not None:
            # Both files of one capture carry the capture moment, so the Media page shows them side by side.
            os.utime(path, (t, t))
        return str(path)

    def photo(self, streams=None, stamp: Optional[str] = None) -> dict:
        """{ok, file, files, message, refused} of one frame per stream saved into <media>/<folder>/pictures/.

        streams defaults to the main stream; every file carries the one stamp. ok only when every stream saved.
        """
        from . import webui
        streams = [str(s) for s in (streams or [profiles.MAIN_STREAM])]
        stamp = str(stamp or media.capture_stamp())
        recording = getattr(self.unit.camera, 'recording', None) or dict(RECORDING_DEFAULTS)
        root = self.media_root()
        out = {'ok': False, 'file': '', 'files': [], 'message': '', 'refused': {}}
        # One capture at a time: a grab without a preview decoder opens a relay session of its own.
        with self._lock:
            refusal = photo_space_refusal(root / self.folder / media.PICTURES, root, recording)
            if refusal:
                out.update(message=refusal, refused={s: refusal for s in streams})
                return out
            results: dict = {}

            def take(stream):
                try:
                    results[stream] = (True, self._save(stream, root, stamp))
                except webui.FrameUnavailable as e:
                    results[stream] = (False, str(e))
                except OSError as e:
                    results[stream] = (False, f'{e.filename or root} {e.strerror or e}. '
                                              'Check free space and permissions.')
                except Exception as e:
                    results[stream] = (False, f'{type(e).__name__}: {e}')
            threads = [threading.Thread(target=take, args=(s,), name=f'photo-{self.unit.name}-{s}', daemon=True)
                       for s in streams]
            for th in threads:
                th.start()
            for th in threads:
                th.join()
        files = [results[s][1] for s in streams if results.get(s, (False,))[0]]
        refused = {s: results[s][1] if s in results else 'no result' for s in streams
                   if not results.get(s, (False,))[0]}
        out.update(ok=bool(files) and not refused, file=files[0] if files else '', files=files, refused=refused,
                   message=' '.join(f'{PHOTO_REFUSED}{s}: {m}' for s, m in refused.items()))
        return out


class HostTarget:
    """System storage target of one camera: per stream its video node while it decodes, else the frame photos."""

    def __init__(self, recorder=None, frames=None):
        self.recorder = recorder
        self.frames = frames

    def available(self) -> bool:
        available = getattr(self.recorder, 'available', None)
        return bool(available()) if callable(available) else False

    def record(self, on: bool, streams=None, stamp: Optional[str] = None):
        if streams is None and stamp is None:
            return self.recorder.record(on)
        return call_accepting(self.recorder.record, on, streams=streams, stamp=stamp)

    def photo_available(self, stream: Optional[str] = None) -> bool:
        return self._photographer(stream) is not None

    def photo(self, streams=None, stamp: Optional[str] = None) -> dict:
        """{ok, file, files, message, refused}: each stream from its first photographer, all with one stamp."""
        named = [str(s) for s in (streams or [profiles.MAIN_STREAM])]
        groups: dict = {}
        unserved = []
        for s in named:
            source = self._photographer(s if streams else None)
            if source is None:
                unserved.append(s)
            else:
                groups.setdefault(id(source), (source, []))[1].append(s)
        if not groups:
            what = 'the main stream' if not streams else ', '.join(unserved)
            message = f'{PHOTO_REFUSED}no decoded frame of {what}. Check the bridge log.'
            return {'ok': False, 'file': '', 'files': [], 'message': message,
                    'refused': {s: message for s in unserved}}
        stamp = str(stamp or media.capture_stamp())
        files, refused, messages = [], {}, []
        for source, group in groups.values():
            reply = dict(call_accepting(source.photo, streams=group, stamp=stamp) or {})
            got = reply.get('files') or ([reply['file']] if reply.get('file') else [])
            files += [f for f in got if f]
            refused.update(reply.get('refused') or ({s: reply.get('message') or 'refused' for s in group}
                                                    if not reply.get('ok') else {}))
            if reply.get('message'):
                messages.append(str(reply['message']))
        for s in unserved:
            refused[s] = 'no decoded frame. Check the bridge log.'
            messages.append(f'{PHOTO_REFUSED}{s}: no decoded frame. Check the bridge log.')
        return {'ok': bool(files) and not refused, 'file': files[0] if files else '', 'files': files,
                'message': ' '.join(messages), 'refused': refused}

    @property
    def usage(self):
        """The video node's folder usage reader; None without a video node."""
        return getattr(self.recorder, 'usage', None)

    @property
    def stopped(self):
        """The video node's recording stop reader; None without a video node."""
        return getattr(self.recorder, 'stopped', None)

    def _photographer(self, stream: Optional[str] = None):
        for source in (self.recorder, self.frames):
            available = getattr(source, 'photo_available', None)
            try:
                if callable(available) and (call_accepting(available, stream=stream) if stream else available()):
                    return source
            except Exception:
                continue
        return None


def attach_frame_photos(unit: Unit, root=None, grab: Optional[Callable] = None) -> None:
    """Gives the camera System storage photos of one decoded frame of its main stream, without recording."""
    set_recorder = getattr(unit.camera, 'set_host_recorder', None)
    if not callable(set_recorder):
        return
    unit.frame_photos = FramePhotos(unit, root, grab)
    set_recorder(HostTarget(None, unit.frame_photos))


def register_streams(unit: Unit, video, log, root=None) -> None:
    """Runs the camera's streams on the video manager, ROS-free for a camera with ROS off, and wires their targets."""
    if unit.frame_photos is None:
        attach_frame_photos(unit, root)
    if video is None or not unit.switches.streams:
        return
    try:
        from .ros_naming import Names
        call_accepting(video.add_camera, unit.name, unit.profile, unit.ip, video=unit.cfg.get('video'),
                       settings=lambda c=unit.camera: (c.state.get('settings') or {}),
                       state=lambda c=unit.camera: c.state,
                       on_alive=getattr(unit.camera, 'notify_stream_alive', None),
                       recording=unit.cfg.get('recording'), ros=unit.switches.ros,
                       names=Names(unit.cfg, unit.name, unit.profile))
    except Exception as e:
        log.error(f'{unit.name}.video  {e}')
        return
    recorder = getattr(video, 'host_recorder', None)
    set_recorder = getattr(unit.camera, 'set_host_recorder', None)
    if callable(recorder) and callable(set_recorder):
        set_recorder(HostTarget(recorder(unit.name), unit.frame_photos))
    relay = getattr(video, 'relay_sinks', None)
    if unit.mavlink is None or not callable(relay):
        return
    # VIDEO_STREAM_INFORMATION advertises a relay only for a stream the manager registered.
    unit.mavlink.relay_sinks = lambda stream, name=unit.name: relay(name, stream)
    url = getattr(video, 'relay_url', None)
    unit.mavlink.relay_url = ((lambda stream, host, name=unit.name: url(name, stream, host)) if callable(url)
                              else None)
    comp = getattr(unit.mavlink, 'camera_component', None)
    if comp is not None:
        comp.relay_sinks = unit.mavlink.relay_sinks
        if unit.mavlink.relay_url is not None:
            comp.relay_url = unit.mavlink.relay_url


def make_video(log):
    """The video manager that runs camera streams with no ROS entity, or None with one error line."""
    try:
        from .video_manager import VideoManager
        return VideoManager(None, workspace_root())
    except Exception as e:
        log.error(f'video  {e}')
        return None


def start_video(units: list, log):
    """Runs every stream of the units without ROS: relay, Forward video to and System storage recording."""
    if not any(u.switches.streams for u in units):
        return None
    video = make_video(log)
    if video is None:
        return None
    for u in units:
        register_streams(u, video, log)
    try:
        video.start()
    except Exception as e:
        log.error(f'video  {e}')
    return video


def preview_socket(flat: dict) -> str:
    """The web UI frame socket beside the control socket the bridge serves for the fleet parameters flat."""
    from .control_plane import control_plane_config, default_socket_path
    from .webui import preview_socket_path
    return preview_socket_path(control_plane_config(flat).path or default_socket_path())


def run_fleet(flat: dict, log, logger_for: Callable[[str], Any], store=None) -> list:
    """Builds and starts every configured camera without ROS; returns the started units."""
    node = node_switches(flat, ros=False)
    configs = fleet_configs(flat, node, log, store)
    if not configs:
        log.warning('cameras  none configured')
    node_mavlink = node_mavlink_config(flat)
    units = []
    for name, cfg in configs.items():
        try:
            logger = logger_for(name)
            unit = build_unit(name, cfg, node, logger, log)
            units.append(unit)
            attach_mavlink(unit, node_mavlink, logger, log)
            attach_frame_photos(unit)
            start_unit(unit, log)
        except Exception as e:
            log.error(f'{name}  {e}')
            continue
        off = switches_off(cfg, node)
        if off:
            log.info(f'{name}  switches off: {", ".join(off)}')
        log.info(f'{name}  {unit.profile.model} {unit.ip}')
    return units


class UnitStreams:
    """The video member of one camera: streams_alive(), preview_relays(), frame_rates() and relay_port."""

    def __init__(self, video, name: str):
        self._video = video
        self._name = name
        self._prefix = f'{name}/'

    @property
    def relay_port(self):
        return getattr(self._video, 'relay_port', None)

    def streams_alive(self) -> dict:
        return {key[len(self._prefix):]: bool(self._video.is_alive(key))
                for key in self._video.keys() if key.startswith(self._prefix)}

    def preview_relays(self) -> dict:
        relays = getattr(self._video, 'preview_relays', None)
        return relays(self._name) if callable(relays) else {}

    def frame_rates(self) -> dict:
        """{stream: fps} each running stream decodes or pulls at; a stream whose rate is not read yet is absent."""
        rates = getattr(self._video, 'frame_rates', None)
        return dict(rates(self._name) or {}) if callable(rates) else {}


class UnitHandle:
    """One started Unit as a web_api.CameraHandle; ros is None for a camera without a ROS surface."""

    def __init__(self, unit: Unit, video=None):
        self.name = unit.name
        self.camera = unit.camera
        self._unit = unit
        self.cfg = unit.cfg
        self.vehicle = unit.vehicle
        self.mavlink = unit.mavlink
        self.ros = unit.surfaces.get('ros_camera') or unit.surfaces.get('ros_gimbal')
        self.video = UnitStreams(video, unit.name) if video is not None and unit.switches.streams else None

    @property
    def profile(self):
        """The camera's profile: the one its model reply selected once the camera answered, else the unit's."""
        return getattr(self.camera, 'profile', None) or self._unit.profile


class FleetContext:
    """web_api.BridgeContext over the started units of one config folder."""

    def __init__(self, units: list, config, video=None):
        self.cameras = {u.name: UnitHandle(u, video) for u in units}
        if hasattr(config, 'as_fleet'):
            self.store = config
        elif is_config_root(config):
            self.store = open_store(config)
        else:
            self.store = None
        self.config_path = str(self.store.root) if self.store is not None else str(config or '')
        self._profiles: Optional[dict] = None
        try:
            flat = self.read_flat()
            self._started = self._listed(flat)
        except Exception as e:
            logging.getLogger(NODE_NAME).warning(f'config_path  {e}')
            flat, self._started = {}, {}
        preview = preview_socket(flat)
        for u in units:
            photos = getattr(u, 'frame_photos', None)
            if photos is not None:
                photos.preview_path = preview
        self.media_value = str(flat.get('recording.folder') or media.MEDIA_FOLDER_DEFAULT)
        self.media_path = media.media_root(self.media_value, workspace_root())
        self._media_usage: tuple = (0.0, None, 0.0)
        self._units_by_name = {u.name: u for u in units}
        self.folders: dict = {}
        self.place_folders(flat)
        # Called with the camera names whose description changed, so the adapters rebuild them.
        self.on_fleet_changed: Optional[Callable[[list], None]] = None
        self.identity = FleetIdentity(units, self.config_path, video=video, on_written=self._written, store=self.store)
        for u in units:
            on_event = getattr(u.camera, 'on_event', None)
            if callable(on_event):
                on_event(functools.partial(self._camera_event, u.name))
                self.profile_changed(u.name)
        self.identity.start()

    def place_folders(self, flat: Optional[dict] = None, units: Optional[dict] = None) -> dict:
        """Camera name to its folder in the media folder; every running camera's photos save there."""
        if units is not None:
            self._units_by_name = dict(units)
        if flat is None:
            try:
                flat = self.read_flat()
            except Exception:
                flat = {}
        listed = [str(n) for n in (flat.get('cameras') or [])]
        unlisted = [(n, getattr(u.profile, 'model', ''), u.ip) for n, u in self._units_by_name.items()
                    if n not in listed]
        self.folders = media.camera_folders(listed, unlisted)
        for name, u in self._units_by_name.items():
            photos = getattr(u, 'frame_photos', None)
            if photos is not None:
                photos.folder = self.folders.get(name, name)
        return self.folders

    def media_folder(self) -> dict:
        """The media folder in force: {folder, value, free_mb, used_mb, max_mb, folders}."""
        root = self.media_path
        probe = media.existing_parent(root)
        try:
            free_mb = shutil.disk_usage(probe).free // BYTES_PER_MB
        except OSError:
            free_mb = None
        now = time.monotonic()
        stamp, used, max_mb = self._media_usage
        # Cached: the status carries these at the status rate, and the folder walk reads every file.
        if used is None or now - stamp > MEDIA_USAGE_TTL_S:
            used = round(_folder_bytes(root) / BYTES_PER_MB, 1) if root.is_dir() else 0.0
            try:
                max_mb = float(self.read_flat().get('recording.max_mb') or 0)
            except Exception:
                max_mb = 0.0
            self._media_usage = (now, used, max_mb)
        return {'folder': str(root), 'value': self.media_value, 'free_mb': free_mb, 'used_mb': used,
                'max_mb': max_mb, 'folders': dict(self.folders)}

    def set_media_folder(self, value) -> str:
        """Checks, creates and takes the media folder for the next capture, then writes the fleet key."""
        why = media.folder_refusal(value)
        if why:
            raise ValueError(why)
        value = str(value).strip()
        busy = [n for n, h in self.cameras.items()
                if ((getattr(h.camera, 'state', None) or {}).get('recording_targets') or {}).get('host') == TARGET_ON]
        if busy:
            raise ValueError(f'Media folder refused - {busy[0]} records to System storage. '
                             'Stop the recording, then change the folder.')
        folder = media.media_root(value, workspace_root())
        try:
            folder.mkdir(mode=0o755, parents=True, exist_ok=True)
        except OSError:
            pass
        if not folder.is_dir() or not os.access(folder, os.W_OK):
            raise ValueError(f'Media folder refused - {folder} not writable. Choose a writable folder.')
        before = self.media_path
        for h in self.cameras.values():
            camera = h.camera
            set_recording = getattr(camera, 'set_recording_config', None)
            if callable(set_recording):
                rec = dict(getattr(camera, 'recording', None) or {})
                rec['folder'] = str(folder)
                set_recording(rec)
        self.media_path, self.media_value, self._media_usage = folder, value, (0.0, None, 0.0)
        why = write_node_key(self._path(), 'recording.folder', value, self.store)
        if why:
            logging.getLogger(NODE_NAME).warning(f'recording.folder  {value} in force, not saved: {why}')
        if before == folder:
            return f'Media folder {folder}.'
        return f'Media folder {folder}. Files saved before stay in {before}.'

    def _camera_event(self, name: str, event: str, payload=None) -> None:
        if event == 'settings_saved' and isinstance(payload, dict):
            why = self.store_settings(name, payload)
            if why:
                logging.getLogger(f'{NODE_NAME}.{name}').warning(f'settings  not saved to the camera file, {why}')
        elif event == 'block_saved' and isinstance(payload, dict) and payload:
            why = self.store_block(name, payload)
            if why:
                logging.getLogger(f'{NODE_NAME}.{name}').warning(
                    f'{", ".join(sorted(payload))}  not saved to the camera file, {why}')
        elif event == 'profile':
            self.profile_changed(name)
        elif event == 'follow_mode' and isinstance(payload, dict):
            end_hold = getattr(getattr(self._units_by_name.get(name), 'pointer', None), 'end_hold', None)
            if callable(end_hold):
                end_hold(str(payload.get('source') or ''))

    def profile_changed(self, name: str) -> None:
        """The model reply selected another profile: the unit and its pointer take it, the adapters rebuild it."""
        unit = self._units_by_name.get(name)
        profile = getattr(getattr(unit, 'camera', None), 'profile', None)
        if unit is None or profile is None or profile is unit.profile:
            return
        unit.profile = profile
        apply_profile = getattr(getattr(unit, 'pointer', None), 'apply_profile', None)
        if callable(apply_profile):
            apply_profile(profile)
        if callable(self.on_fleet_changed):
            self.on_fleet_changed([name])

    def store_block(self, name: str, values: dict) -> str:
        """Saves {dotted camera key: value} set from ROS or MAVLink to the block of camera name; '' when written."""
        values = dict(values)
        why = self.identity.file.write_camera(name, values)
        handle = self.cameras.get(name)
        if not why and handle is not None and isinstance(handle.cfg, dict):
            for path, value in values.items():
                put_path(handle.cfg, str(path), copy.deepcopy(value))
        if not why:
            self._pages_reread()
        return why

    def store_settings(self, name: str, values: dict) -> str:
        """Saves changed camera settings to the settings block of camera name; '' when written, else why not."""
        why = self.identity.file.write_camera(name, {f'settings.{k}': v for k, v in (values or {}).items()})
        handle = self.cameras.get(name)
        if not why and handle is not None and isinstance(handle.cfg, dict):
            handle.cfg.setdefault('settings', {}).update(copy.deepcopy(values))
        if not why:
            self._pages_reread()
        return why

    def _pages_reread(self) -> None:
        """Tells the pages that a setting changed outside them: each one reads its values again."""
        if callable(self.on_fleet_changed):
            self.on_fleet_changed([], 'written')

    def _written(self, name: str, values: dict) -> None:
        # The running camera already follows what the bridge wrote; reload compares against it.
        block = self._started.get(name)
        if not isinstance(block, dict):
            return
        for path, value in values.items():
            if path.startswith('settings.'):
                # camera_config keeps the settings record flat, keyed by the dotted setting name.
                block.setdefault('settings', {})[path[len('settings.'):]] = copy.deepcopy(value)
            else:
                put_path(block, path, copy.deepcopy(value))

    def _path(self) -> str:
        if not self.config_path:
            raise FileNotFoundError('config_path  unset. '
                                    'Start the bridge with config_dir:=<config-dir> or SKYDROID_CONFIG_DIR set.')
        return self.config_path

    def read_flat(self) -> dict:
        """Flat parameters of the node file and the camera files."""
        return store_flat(self._store())

    def _listed(self, flat: Optional[dict] = None) -> dict:
        flat = self.read_flat() if flat is None else flat
        return {str(n): camera_config(flat, str(n)) for n in (flat.get('cameras') or [])}

    def load_config(self) -> dict:
        return self._store().as_fleet()

    # Config folder: the ops of the control socket over the node file and the camera files.

    def _store(self):
        if self.store is None:
            raise config_store_module().ConfigError(NO_STORE)
        return self.store

    def restart_pending(self, name: str) -> bool:
        """True when the camera file of a running camera contains values the camera does not run with."""
        if name not in self.cameras:
            return False
        try:
            return self._listed().get(name) != self._started.get(name)
        except Exception:
            return False

    def node_restart(self) -> list:
        """Adapter roles running on node keys the node file no longer contains."""
        pending = getattr(self, '_restart_pending', None)
        return [r for r in ('ros', 'mavlink') if callable(pending) and pending(r)]

    def config_node(self) -> dict:
        store = self._store()
        return {'node': store.load_node(), 'path': str(store.node_path)}

    def config_node_write(self, values: dict) -> dict:
        changed = list(self._store().write_node(dict(values)) or [])
        if 'recording.folder' in changed:
            value = dict(values).get('recording.folder')
            self.media_value = str(value or media.MEDIA_FOLDER_DEFAULT)
            self.media_path = media.media_root(self.media_value, workspace_root())
        return {'changed': changed, 'restart': self.node_restart()}

    def _entry_view(self, entry) -> dict:
        out = entry.as_dict()
        try:
            out['defaults'] = dataclasses.asdict(self._store().defaults_status(entry.name))
        except Exception:
            out['defaults'] = {}
        return out

    def config_cameras(self) -> dict:
        store = self._store()
        return {'root': str(store.root), 'cameras': [self._entry_view(e) for e in store.list_cameras()]}

    def _entry(self, name: str):
        entry = next((e for e in self._store().list_cameras() if e.name == name), None)
        if entry is None:
            raise config_store_module().NotFound(f'camera {name} not configured.')
        return entry

    def config_camera(self, name: str) -> dict:
        store = self._store()
        entry = self._entry(name)
        return {'doc': store.load_camera(name), 'file': entry.file,
                'defaults': dataclasses.asdict(store.defaults_status(name)),
                'restart_pending': self.restart_pending(name)}

    def config_camera_text(self, name: Optional[str] = None, node: bool = False) -> dict:
        store = self._store()
        path = Path(store.node_path) if node else Path(store.camera_path(str(name)))
        return {'text': path.read_text(encoding='utf-8'), 'file': path.name}

    def config_camera_write(self, name: str, values: dict) -> dict:
        """Writes values into the camera file; pointer keys apply to the running camera first."""
        values = dict(values)
        live = {k: v for k, v in values.items() if k in POINTER_ATTRS}
        unit = self._units_by_name.get(name)
        pointer = getattr(unit, 'pointer', None)
        if pointer is not None and live:
            apply_pointer_config(pointer, unflatten(live), logging.getLogger(NODE_NAME), name)
        changed = list(self._store().write_camera(name, values) or [])
        # The running pointer already follows its keys; reload compares against them.
        self._written(name, {k: v for k, v in live.items() if k in changed})
        now = str(values['name']) if 'name' in changed else name
        return {'changed': changed, 'file': self._entry(now).file, 'restart_pending': self.restart_pending(now)}

    def config_camera_create(self, name: str, profile: str, ip: str, port=None, values=None,
                             copy_from: Optional[str] = None) -> dict:
        entry = self._store().create_camera(name, profile, ip, port=port, values=values, copy_from=copy_from)
        return {'entry': entry.as_dict()}

    def config_camera_delete(self, name: str) -> dict:
        self._store().delete_camera(name)
        return {}

    def config_camera_rebuild(self, name: str, profile: Optional[str] = None) -> dict:
        result = self._store().rebuild(name, profile)
        return {'entry': result.entry.as_dict(), 'dropped': list(result.dropped),
                'restart_pending': self.restart_pending(result.entry.name)}

    def config_camera_follow(self, name: str, ip: Optional[str] = None) -> dict:
        """Follows camera name to ip, or to the address its follow offer names: the file moves, then the link."""
        keeper = self.identity.keepers.get(name)
        if keeper is None:
            raise config_store_module().NotFound(f'camera {name} not running. Start it, then follow it.')
        if not ip:
            offer = (getattr(keeper.unit.camera, 'state', None) or {}).get('follow_offer') or {}
            ip = offer.get('ip') if isinstance(offer, dict) else None
        ip = idn.normalize_address(ip)
        if not ip:
            raise config_store_module().ConfigError(f'refused - no address to follow for {name}. '
                                                    'Find cameras again.')
        keeper.follow(ip)
        return {'entry': self._entry(name).as_dict() if self.store is not None else {'name': name, 'ip': ip}}

    def presets_save(self, camera: str, name: str, include_address: bool = False, overwrite: bool = False) -> dict:
        slug = self._store().save_preset(camera, name, include_address=include_address, overwrite=overwrite)
        return {'slug': slug}

    def presets_apply(self, camera: str, preset: str, include_address: bool = False) -> dict:
        result = self._store().apply_preset(camera, preset, include_address=include_address)
        return {'entry': result.entry.as_dict(), 'dropped': list(result.dropped),
                'restart_pending': self.restart_pending(result.entry.name)}

    # The names ControlPlaneClient gives these ops, so the web API runs on this context in the same process.

    def node_doc(self) -> dict:
        return self.config_node()

    def node_write(self, values: dict) -> dict:
        return self.config_node_write(values)

    def camera_list(self) -> dict:
        return self.config_cameras()

    def camera_doc(self, name: str) -> dict:
        return self.config_camera(name)

    def camera_text(self, name: Optional[str] = None, node: bool = False) -> dict:
        return self.config_camera_text(name, node)

    def camera_write(self, name: str, values: dict) -> dict:
        return self.config_camera_write(name, values)

    def camera_create(self, name: str, profile: str, ip: str, port=None, values=None, copy_from=None) -> dict:
        return self.config_camera_create(name, profile, ip, port, values, copy_from)

    def camera_delete(self, name: str) -> dict:
        return self.config_camera_delete(name)

    def camera_rebuild(self, name: str, profile: Optional[str] = None) -> dict:
        return self.config_camera_rebuild(name, profile)

    def camera_follow(self, name: str, ip: str, port=None) -> dict:
        return self.config_camera_follow(name, ip)

    def preset_save_from(self, camera: str, name: str, include_address: bool = False, overwrite: bool = False) -> dict:
        return self.presets_save(camera, name, include_address, overwrite)

    def preset_apply(self, camera: str, preset: str, include_address: bool = False) -> dict:
        return self.presets_apply(camera, preset, include_address)

    def reload(self) -> list:
        now = self._listed()
        changed = sorted(n for n in set(now) | set(self._started) if now.get(n) != self._started.get(n))
        if changed:
            raise RuntimeError(f'reload  refused - {", ".join(changed)} changed. Run {RESTART_COMMAND}.')
        return []

    def down_models(self) -> set:
        """Recorded models of running cameras without a link; their sweep offers to follow a camera of that model."""
        return {k.record.model for k in list(self.identity.keepers.values()) if k.down()}

    def discover(self, subnets: list, timeout_s: float) -> list:
        from .discovery import discover
        return list(discover(list(subnets), timeout_s=float(timeout_s)))

    def set_found_address(self, ip: str, new_ip: str, profile: Optional[str] = None) -> None:
        """Moves the camera found at ip to new_ip with the one address change routine, verified there."""
        from .address_change import AddressChangeError, change_address
        name = str(profile or 'generic')
        p = self.profiles().get(name) or profiles.load_profile(name)
        try:
            change_address(str(ip), str(new_ip), p)
        except AddressChangeError as e:
            raise ValueError(f'set address  {e}') from None

    def profiles(self) -> dict:
        if self._profiles is None:
            found = {}
            for folder in (profiles._share_dir(), profiles._source_dir()):
                if folder is None or not folder.is_dir():
                    continue
                for path in sorted(folder.glob('*.yaml')):
                    if path.stem in found:
                        continue
                    try:
                        found[path.stem] = profiles.load_profile(str(path))
                    except Exception as e:
                        logging.getLogger(NODE_NAME).warning(f'profile {path.stem}  {e}')
            self._profiles = found
        return self._profiles

    def frames(self, name: str, stream: str):
        return None


def put_path(d: dict, dotted: str, value) -> None:
    """Sets the dotted key path in d, making the mappings on the way."""
    parts = dotted.split('.')
    for part in parts[:-1]:
        nxt = d.get(part)
        if not isinstance(nxt, dict):
            nxt = d[part] = {}
        d = nxt
    d[parts[-1]] = value


def write_node_key(path: str, dotted: str, value, store=None) -> str:
    """Sets one node key in the node file of the config folder path, every other line kept; '' or the reason."""
    try:
        (store if store is not None else open_store(path)).write_node({dotted: copy.deepcopy(value)})
    except Exception as e:
        return config_refusal(e)
    return ''


class FleetFile:
    """The camera files of the running cameras; keys are set in place, other lines are unchanged."""

    def __init__(self, on_written: Optional[Callable[[str, dict], None]] = None, store=None):
        self.store = store
        self.on_written = on_written
        self.lock = getattr(store, 'lock', None) or threading.RLock()

    def write_camera(self, name: str, values: dict) -> str:
        """Sets each dotted key of values in the file of camera name; '' when written, else the reason.

        A settings key keeps the form it has in the block, flat or nested, so no second entry appears.
        """
        if self.store is None:
            return NO_STORE
        try:
            with self.lock:
                changed = self.store.write_camera(name, dict(values))
        except Exception as e:
            return config_refusal(e)
        if changed and self.on_written is not None:
            self.on_written(name, dict(values))
        return ''

    def readdress(self, name: str, ip: str, extra: Optional[dict] = None) -> str:
        """Moves camera name to ip with extra written in the same step; '' when written, else the reason."""
        extra = dict(extra or {})
        if self.store is None:
            return NO_STORE
        try:
            with self.lock:
                self.store.readdress(name, ip, extra=extra)
        except Exception as e:
            return config_refusal(e)
        if self.on_written is not None:
            self.on_written(name, {'ip': ip, **extra})
        return ''


def last_seen_age_s(stamp: str) -> Optional[float]:
    """Seconds since an identity.last_seen stamp; None when it is not one."""
    try:
        return time.time() - calendar.timegm(time.strptime(str(stamp), '%Y-%m-%dT%H:%M:%SZ'))
    except (TypeError, ValueError, OverflowError):
        return None


def in_subnets(ip, subnets) -> bool:
    try:
        addr = ipaddress.IPv4Address(str(ip))
        return any(addr in ipaddress.IPv4Network(str(s), strict=False) for s in subnets)
    except ValueError:
        return False


def sweep_port(camera) -> int:
    """UDP port the camera answers VER on: its camera port when that link is a separate UDP link, else its port."""
    if getattr(camera, 'split', False) and getattr(camera, 'camera_transport_kind', '') == 'udp':
        return int(camera.camera_port)
    return int(camera.port)


class IdentityKeeper:
    """Identity record of one camera: filled from its answers, kept in its camera file, swept for after a link loss."""

    def __init__(self, unit, fleet: 'FleetIdentity'):
        self.unit = unit
        self.name = unit.name
        self.fleet = fleet
        self.log = getattr(unit.camera, 'logger', None) or logging.getLogger(f'{NODE_NAME}.{unit.name}')
        self.record = idn.Identity.from_block(unit.cfg)
        # Held across a whole move: the camera file, the link, the AI channel and the video change together.
        self._move_lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._down_since: Optional[float] = None
        self._next_sweep = 0.0
        self._observed = False
        # Reply of a model read on a link of its own, read once per link-up; None until read.
        self._link_model: Optional[str] = None
        self._said: dict = {}
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self.unit.camera.on_event(self.on_event)
        # A camera moved or reset while the bridge was down never answers, so no link_down starts the sweep.
        now = time.monotonic()
        with self._state_lock:
            if self._down_since is None:
                self._down_since, self._next_sweep = now, now + REDISCOVER_START_S
        if self._connected():
            with self._state_lock:
                if self._down_since == now:
                    self._down_since = None
        self._publish()
        self._thread = threading.Thread(target=self._run, name=f'identity-{self.name}', daemon=True)
        self._thread.start()

    def down(self) -> bool:
        with self._state_lock:
            return self._down_since is not None

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=IDENTITY_JOIN_S)

    def on_event(self, name: str, payload=None) -> None:
        """Camera events: link_up and link_down drive the sweep; network moves the record and the link."""
        if self._stop.is_set():
            return
        if name == 'link_up':
            with self._state_lock:
                self._down_since = None
                self._observed = False
                self._link_model = None
            self._set('set_follow_offer', None)
            self._wake.set()
        elif name == 'link_down':
            now = time.monotonic()
            with self._state_lock:
                if self._down_since is None:
                    self._down_since = now
                    self._next_sweep = now + REDISCOVER_DELAY_S
            self._wake.set()
        elif name == 'network' and isinstance(payload, dict):
            ip = idn.normalize_address(payload.get('ip'))
            if ip and ip != str(self.unit.camera.ip):
                self.adopt(ip, 'set on the camera')

    def _run(self) -> None:
        while not self._stop.is_set():
            self._wake.wait(IDENTITY_TICK_S)
            self._wake.clear()
            if self._stop.is_set():
                return
            try:
                self.tick(time.monotonic())
            except Exception as e:
                self._say('tick', 'error', f'identity  {e!r}')

    def tick(self, now: float) -> None:
        with self._state_lock:
            down = self._down_since is not None
            due = down and now >= self._next_sweep
            if due:
                self._next_sweep = now + REDISCOVER_PERIOD_S
        if due:
            self.sweep()
        elif not down and self._connected():
            self.observe()

    def _connected(self) -> bool:
        try:
            return bool(self.unit.camera.state.get('connected'))
        except Exception:
            return False

    def observe(self) -> None:
        """Takes the camera's answers into the record; the camera file is written when a fact changed."""
        camera = self.unit.camera
        # Until the camera answers the model read, another unit may answer on this address.
        pending = getattr(camera, 'background_pending', None)
        unread = set(pending() or ()) if callable(pending) else set()
        if 'MOD' in unread and self.record.model:
            return
        state = camera.state
        ip = str(camera.ip)
        model = str(state.get('model') or '') or self._read_link_model(ip)
        obs = idn.observe(self.record, ip, model=model)
        if obs.conflict:
            hit = idn.collision(self.name, self.record, ip, model=model)
            if hit is not None:
                self._set('set_collision', hit.to_dict())
                self._say('conflict', 'warning', f'identity  {hit.text}')
            return
        self._set('set_collision', None)
        self._said.pop('conflict', None)
        with self._state_lock:
            first, self._observed = not self._observed, True
        age = last_seen_age_s(self.record.last_seen)
        if not obs.changed and not (first and (age is None or age >= LAST_SEEN_REFRESH_S)):
            return
        with self._move_lock:
            self.record = obs.identity
            self._write(with_ip=False)
            self._publish()
        facts = obs.filled + obs.updated
        if facts:
            self.log.info('identity  ' + ', '.join(f'{k} {getattr(obs.identity, k)}' for k in facts))

    def _read_link_model(self, ip: str) -> str:
        """The model reply on the profile's model read link, read once per link-up; '' without one."""
        if not getattr(self.unit.profile, 'model_read', None):
            return ''
        with self._state_lock:
            model = self._link_model
        if model is None:
            model = idn.read_model(ip, idn.model_link(self.unit.profile))
            with self._state_lock:
                self._link_model = model
        return model

    def sweep(self) -> None:
        """VER over discovery.subnets; a match at another address while the link is down gets a follow offer."""
        camera = self.unit.camera
        subnets = self.fleet.subnets
        here = self.record.last_ip or str(camera.ip)
        if not in_subnets(here, subnets):
            self._say('sweep', 'info', f'identity  no sweep, {here} outside the subnets searched '
                                       f'{", ".join(subnets)}. Add its subnet to Subnets searched on the Node tab.')
            return
        try:
            found = idn.rediscover(self.record, subnets, port=sweep_port(camera), timeout_s=self.fleet.timeout_s,
                                   factory_ip=str(getattr(self.unit.profile, 'default_ip', '') or ''),
                                   exclude=self.fleet.addresses(self))
        except (ValueError, OSError) as e:
            self._say('sweep', 'error', f'identity  sweep refused - {e}. Correct Subnets searched on the Node tab.')
            return
        with self._state_lock:
            down = self._down_since is not None
        if not found.ip:
            self._say('sweep', 'info', f'identity  {found.message}')
            return
        offer = idn.follow_offer(self.name, str(camera.ip), found) if down else None
        if offer is not None:
            self._set('set_follow_offer', dict(offer.to_dict(), port=int(getattr(camera, 'port', 0) or 0)))
            self._say('sweep', 'warning', f'identity  {self.name} found at {offer.ip}, configured {offer.was}. '
                                          'Press Follow on the camera page.')

    def follow(self, ip: str) -> None:
        """Follows the camera to ip: the camera file moves first, then the link."""
        self.adopt(ip, 'followed')
        self._set('set_follow_offer', None)

    def _set(self, method: str, value) -> None:
        fn = getattr(self.unit.camera, method, None)
        if callable(fn):
            fn(value)

    def adopt(self, ip: str, how: str) -> None:
        """ip becomes the camera address: the camera file first, then the link, the AI channel and the video."""
        camera = self.unit.camera
        with self._move_lock:
            old = str(camera.ip)
            self.record = idn.adopt(self.record, ip)
            self._write(with_ip=True)
            self.unit.ip = ip
            camera.readdress(ip)
            self.fleet.follow(self.unit, ip, old)
            self._publish()
        self.log.info(f'address  {ip}, was {old}, {how}')
        offer = idn.pin_offer(self.record, ip)
        if offer:
            way = ' Write the pinned address in the Camera section of the configuration page.'
            way = way if self._writes_address() else ''
            self.log.warning(f'identity  pinned address {offer}, camera on {ip}.{way}')

    def _writes_address(self) -> bool:
        from .address_change import can_change
        try:
            return can_change(self.unit.profile)
        except Exception:
            return False

    def _write(self, with_ip: bool) -> None:
        values = idn.identity_values(self.record)
        cfg = self.unit.cfg if isinstance(self.unit.cfg, dict) else {}
        moved = with_ip and self.record.last_ip
        for path, value in ({'ip': self.record.last_ip, **values} if moved else values).items():
            put_path(cfg, path, value)
        if moved:
            why = self.fleet.file.readdress(self.name, self.record.last_ip, values)
        else:
            why = self.fleet.file.write_camera(self.name, values)
        if why:
            self._say('write', 'warning', f'identity  not written to the camera file, {why}')

    def _publish(self) -> None:
        fn = getattr(self.unit.camera, 'set_identity', None)
        if callable(fn):
            fn(self.record.to_dict(), idn.pin_offer(self.record, str(self.unit.camera.ip)))

    def _say(self, topic: str, level: str, text: str) -> None:
        """One line per change of the message on a topic; a repeat is not logged."""
        if self._said.get(topic) == text:
            return
        self._said[topic] = text
        getattr(self.log, level)(text)


class FleetIdentity:
    """Identity keepers of every running camera, over the camera files and the discovery keys."""

    def __init__(self, units: list, config_path: str, video=None,
                 on_written: Optional[Callable[[str, dict], None]] = None, store=None):
        self.video = video
        self.file = FleetFile(on_written, store)
        flat: dict = {}
        try:
            if store is not None:
                flat = store_flat(store)
            elif config_path:
                flat = read_fleet_file(config_path)
        except Exception:
            flat = {}
        self.subnets = idn.configured_subnets(flat.get('discovery.subnets'))
        try:
            self.timeout_s = float(flat.get('discovery.timeout_s') or DISCOVERY_TIMEOUT_S)
        except (TypeError, ValueError):
            self.timeout_s = DISCOVERY_TIMEOUT_S
        self.keepers: dict = {}
        for u in units:
            self._keep(u)

    def _keep(self, unit):
        camera = getattr(unit, 'camera', None)
        if not (callable(getattr(camera, 'on_event', None)) and callable(getattr(camera, 'readdress', None))):
            return None
        keeper = self.keepers[unit.name] = IdentityKeeper(unit, self)
        unit.identity = keeper
        return keeper

    def start(self) -> None:
        for keeper in self.keepers.values():
            keeper.start()

    def stop(self) -> None:
        for keeper in self.keepers.values():
            keeper.stop()

    def add(self, unit) -> None:
        """Keeps the record of a unit started after the others; a keeper of the same name stops first."""
        self.drop(unit.name)
        keeper = self._keep(unit)
        if keeper is not None:
            keeper.start()

    def drop(self, name: str) -> None:
        keeper = self.keepers.pop(name, None)
        if keeper is not None:
            keeper.stop()

    def addresses(self, keeper) -> list:
        return [str(k.unit.camera.ip) for k in list(self.keepers.values()) if k is not keeper]

    def follow(self, unit, ip: str, old: str) -> None:
        """The AI channel and the video streams of unit move to ip; the video restarts off the caller's thread."""
        log = getattr(unit.camera, 'logger', None) or logging.getLogger(f'{NODE_NAME}.{unit.name}')
        ai = getattr(unit, 'ai', None)
        if ai is not None:
            move = getattr(ai, 'readdress', None)
            if callable(move):
                move(ip)
            else:
                log.warning(f'ai  channel stays on {old}. Restart skydroid_bridge.service.')
        switches = getattr(unit, 'switches', None)
        if self.video is None or not getattr(switches, 'streams', ()):
            return
        move = getattr(self.video, 'readdress', None)
        if not callable(move):
            log.warning(f'video  streams stay on {old}. Restart skydroid_bridge.service.')
            return

        def run():
            try:
                move(unit.name, ip)
            except Exception as e:
                log.error(f'video  readdress to {ip} failed: {e}')
        threading.Thread(target=run, name=f'video-readdress-{unit.name}', daemon=True).start()


def close_control_plane(server, log) -> None:
    """Closes the control plane server; a failure logs one line and the stop continues."""
    if server is None:
        return
    try:
        server.close()
    except Exception as e:
        log.warning(f'control plane  {e}')


def config_dir_refusal(path) -> str:
    """The refusal of a cameras.yaml named as the config folder; '' for a folder or a path not created yet."""
    if os.path.isfile(path):
        return (f'--config-dir  {path} is a file. Split it with skydroid_cam_bridge split-fleet {path}, '
                'then pass the folder.')
    return ''


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog='headless', description='Skydroid cameras and MAVLink without ROS.')
    parser.add_argument('--config-dir', help='config folder: node.yaml and cameras/; default the service user\'s')
    parser.add_argument('--log-level', default='info', choices=('debug', 'info', 'warning', 'error'))
    args = parser.parse_args(argv)
    logging.basicConfig(level=args.log_level.upper(), format='[%(levelname)s] [%(name)s]: %(message)s')
    log = logging.getLogger(NODE_NAME)
    root = os.path.abspath(args.config_dir or config_store_module().config_root())
    why = config_dir_refusal(root)
    if why:
        print(why, file=sys.stderr)
        return 2
    try:
        store = open_store(root)
        flat = store_flat(store)
    except Exception as e:
        log.error(f'--config-dir  {config_refusal(e)}')
        return 2
    # One process at a time drives the cameras of a config folder.
    owner = config_store_module().acquire_owner(root)
    if owner is None:
        print(f'config  {root} refused - another process holds it. Stop that process or pass '
              '--config-dir <config-dir>.', file=sys.stderr)
        return 1
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    units = run_fleet(flat, log, lambda name: logging.getLogger(f'{NODE_NAME}.{name}'), store)
    video = start_video(units, log)
    context = FleetContext(units, store, video)
    server = start_control_plane(context, flat, log)
    if server is not None:
        context.on_fleet_changed = server.hub.fleet_changed
    try:
        stop.wait()
    finally:
        # Closed first: no web action reaches a camera that is stopping.
        close_control_plane(server, log)
        shutdown_units(units, log, video)
        owner.release()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
