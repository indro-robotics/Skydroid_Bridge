"""The MAVLink adapter service runs the camera and gimbal components of every camera with MAVLink on, over the core."""

from __future__ import annotations

import copy
import logging
import math
import threading
import time
from types import SimpleNamespace
from typing import Callable, Optional
from urllib.parse import urlsplit

from .config_store import switch_on
from .control_plane import ControlPlaneClient, profile_from_wire
from .mavlink_bridge import MavlinkCameraBridge
from .pointer import Mode
from .vehicle_state import MAVLINK, VehicleState

TOPICS = ('att', 'st', 'ev', 'mode', 'cfg')
SUBSCRIBE_ID = 2
# A pointer request runs on the MAVLink receive thread, so a stalled core must not hold it longer than this.
POINTER_TIMEOUT_S = 0.5
STREAM_URLS_TTL_S = 5.0
ATTITUDE_FEED_HZ = 50.0
POSITION_FEED_HZ = 10.0
ARMED_REPEAT_S = 1.0
FIXED_MAVLINK_KEYS = ('heartbeat_hz', 'attitude_status_hz', 'gimbal_command_path', 'allow_fmu_roi', 'system_id',
                      'custom_name', 'image_buffer', 'enabled')
# Camera calls of the components; every other camera member stays in the core.
CAMERA_CALLS = frozenset({
    'capture', 'record', 'capture_targets', 'record_available', 'zoom_continuous', 'zoom_step', 'zoom_goto',
    'read_zoom', 'set_lens', 'set_setting', 'set_settings', 'get_setting', 'read_setting', 'refresh',
    'track_point', 'track_rect', 'stop_tracking', 'center', 'point_down', 'set_roll', 'capture_stop'})
# Relay, sinks and streams of a cameras entry: the core's running pipeline, refreshed at most STREAM_URLS_TTL_S old.
LIVE_ENTRY_KEYS = ('relay', 'sinks', 'streams')
# Keys of a cameras entry's router assignment: the managed endpoint block of the camera in the router file.
ROUTE_KEYS = ('listen_port', 'camera_component_id', 'gimbal_component_id')
# A camera links only with a managed block: its listening port and camera id.
ROUTE_REQUIRED = ('listen_port', 'camera_component_id')
# Camera file keys that record the router assignment; the components read the assignment itself.
ROUTED_MAVLINK_KEYS = ('endpoint', 'camera_component_id', 'gimbal_component_id')
# State keys the camera's zoom event carries, by payload key.
ZOOM_EVENT_KEYS = {'step': 'zoom_step', 'step_max': 'zoom_step_max', 'factor': 'zoom_factor', 'lens': 'lens'}
RECORD_TARGETS = ('card', 'host')
RECORD_TARGET_ON = 'on'


def _get(mapping, path: str, default=None):
    node = mapping
    for part in path.split('.'):
        if not isinstance(node, dict) or part not in node:
            return default
        node = node[part]
    return node


def route_of(entry: dict) -> dict:
    """The router assignment of a cameras entry, {key: int} for the ROUTE_KEYS it carries."""
    route = entry.get('route') if isinstance(entry, dict) else None
    if not isinstance(route, dict):
        return {}
    return {k: int(route[k]) for k in ROUTE_KEYS
            if isinstance(route.get(k), int) and not isinstance(route.get(k), bool)}


def routed(entry: dict) -> bool:
    """True when the camera has a managed router block: a listening port and a camera id assigned."""
    return all(k in route_of(entry) for k in ROUTE_REQUIRED)


def mavlink_config(entry: dict, node: dict) -> dict:
    """The MAVLink block the components read for one camera of the cameras reply; port and ids from its router block."""
    cfg = entry.get('cfg') or {}
    mav = {k: v for k, v in (cfg.get('mavlink') or {}).items()
           if k not in FIXED_MAVLINK_KEYS and k not in ROUTED_MAVLINK_KEYS}
    route = route_of(entry)
    mav['endpoint'] = {'port': route['listen_port']} if 'listen_port' in route else {}
    if 'camera_component_id' in route:
        mav['camera_component_id'] = route['camera_component_id']
    # No gimbal id in the block: the camera presents no gimbal device.
    mav['gimbal_component_id'] = route.get('gimbal_component_id')
    mav['zoom'] = dict(cfg.get('zoom') or {})
    definition = _get(node, 'mavlink.camera_definition')
    if isinstance(definition, dict):
        mav['camera_definition'] = dict(definition)
    return mav


def _result(value) -> SimpleNamespace:
    if isinstance(value, dict):
        return SimpleNamespace(success=bool(value.get('success')), message=str(value.get('message') or ''))
    return SimpleNamespace(success=bool(value), message='')


class CoreLink:
    """The current session with the core and the pooled call connections; the session changes on a new core."""

    def __init__(self, session, calls: ControlPlaneClient, fast: ControlPlaneClient):
        self.session = session
        self.calls = calls
        self.fast = fast

    @property
    def up(self) -> bool:
        lost = getattr(self.session, 'lost', None)
        return self.session is not None and not (lost is not None and lost.is_set())

    def send(self, message: dict) -> bool:
        """Sends one line on the session; False while the core is down."""
        if not self.up:
            return False
        try:
            self.session.send(message)
            return True
        except Exception:
            return False


class RemoteCamera:
    """The camera of the core as the components read it: state and events pushed, calls on request."""

    def __init__(self, name: str, link: CoreLink, cfg: dict):
        self.name = name
        self._link = link
        zoom = cfg.get('zoom') or {}
        self.zoom_continuous_hz = zoom.get('continuous_hz')
        self.zoom_cmd_timeout_s = zoom.get('cmd_timeout_s')
        self._state: dict = {}
        self._lock = threading.Lock()
        self._attitude_cbs: list = []
        self._event_cbs: list = []
        self._urls: dict = {}
        self._urls_at = -math.inf

    @property
    def state(self) -> dict:
        with self._lock:
            st = dict(self._state)
        if not self._link.up:
            st.update(connected=False, attitude_valid=False)
        return st

    def on_attitude(self, cb: Callable) -> None:
        self._attitude_cbs.append(cb)

    def on_event(self, cb: Callable) -> None:
        self._event_cbs.append(cb)

    def push_state(self, state: dict) -> None:
        with self._lock:
            self._state = dict(state)

    def push_attitude(self, yaw, pitch, roll, stamp) -> None:
        for cb in self._attitude_cbs:
            cb(yaw, pitch, roll, stamp)

    def push_event(self, name: str, payload=None) -> None:
        if name == 'zoom' and isinstance(payload, dict):
            # The state push lags the event by up to its period; the event carries the step the camera read.
            with self._lock:
                self._state.update({key: payload[k] for k, key in ZOOM_EVENT_KEYS.items() if k in payload})
        for cb in self._event_cbs:
            cb(name, payload)

    def record(self, on: bool, *args, **kwargs):
        """The core's record call; the state copy takes the targets it returns before the next state push."""
        targets = self._link.calls.invoke(self.name, 'camera', 'record', [bool(on), *args], kwargs)
        recording = (any(targets.get(t) == RECORD_TARGET_ON for t in RECORD_TARGETS) if isinstance(targets, dict)
                     else bool(on))
        with self._lock:
            since = self._state.get('recording_since_mono')
            self._state['recording'] = recording
            self._state['recording_since_mono'] = (since if since is not None else time.monotonic()) if recording \
                else None
        return targets

    @property
    def stream_urls(self) -> dict:
        now = time.monotonic()
        if now - self._urls_at < STREAM_URLS_TTL_S:
            return dict(self._urls)
        try:
            urls = self._link.calls.invoke(self.name, 'camera', 'stream_urls', read=True)
        except Exception:
            self._urls_at = now
            return dict(self._urls)
        self._urls = dict(urls or {})
        self._urls_at = now
        return dict(self._urls)

    def zoom_continuous(self, direction):
        return self._link.fast.invoke(self.name, 'camera', 'zoom_continuous', [direction])

    def __getattr__(self, attr: str):
        if attr not in CAMERA_CALLS:
            raise AttributeError(f'{attr} is not a camera call of the MAVLink adapter')

        def call(*args, **kwargs):
            return self._link.calls.invoke(self.name, 'camera', attr, list(args), kwargs)
        call.__name__ = attr
        return call


class RemotePointer:
    """The core's pointer of one camera; the core sets the source of each request from the session."""

    def __init__(self, name: str, link: CoreLink, facts: Optional[dict] = None):
        self.name = name
        self._link = link
        self.mavlink_manager: Optional[tuple] = None
        self._mode = None
        self.apply_facts(facts or {})

    def apply_facts(self, facts: dict) -> None:
        self.closed_loop = facts.get('closed_loop', True) is not False
        self._mode = facts.get('mode_name', self._mode)
        seen = facts.get('mavlink_seen')
        self.mavlink_seen = tuple(seen) if isinstance(seen, list) and len(seen) == 6 else None
        self.port = SimpleNamespace(has_angle_command=facts.get('has_angle_command', True) is not False,
                                    has_attitude_feedback=facts.get('has_attitude_feedback', True) is not False)

    @property
    def mode(self):
        try:
            return Mode(self._mode)
        except ValueError:
            return Mode.FOLLOW

    def push_mode(self, mode) -> None:
        self._mode = mode

    def _op(self, method: str, *args, **kwargs):
        return self._link.fast.invoke(self.name, 'pointer', method, list(args), kwargs)

    def _command(self, method: str, *args, **kwargs) -> SimpleNamespace:
        try:
            return _result(self._op(method, *args, **kwargs))
        except Exception as e:
            return SimpleNamespace(success=False, message=str(e))

    def command_angle(self, yaw, pitch, frame='vehicle', source='mavlink'):
        return self._command('command_angle', yaw, pitch, frame=frame)

    def command_rate(self, yaw_dps, pitch_dps, source='mavlink'):
        return self._command('command_rate', yaw_dps, pitch_dps)

    def stop(self, source='mavlink'):
        return self._command('stop')

    def release(self):
        return self._command('release')

    def mavlink_setpoint(self, yaw, pitch, yaw_rate, pitch_rate, flags, sender) -> bool:
        def num(v):
            return None if v is None or (isinstance(v, float) and math.isnan(v)) else float(v)
        try:
            return bool(self._op('mavlink_setpoint', num(yaw), num(pitch), num(yaw_rate), num(pitch_rate),
                                 int(flags), [int(sender[0]), int(sender[1])]))
        except Exception:
            return False

    def set_mavlink_manager(self, sysid: int, compid: int) -> None:
        try:
            self._op('set_mavlink_manager', int(sysid), int(compid))
        except Exception:
            return
        self.mavlink_manager = (int(sysid), int(compid))

    def forget_mavlink_setpoint(self) -> None:
        try:
            self._op('forget_mavlink_setpoint')
        except Exception:
            pass

    def note_mavlink_setpoint(self, sp, latch: bool = False) -> bool:
        seen = [None if isinstance(v, float) and math.isnan(v) else v for v in sp]
        self.mavlink_seen = tuple(seen)
        try:
            self._op('note_mavlink_setpoint', seen, latch=bool(latch))
        except Exception:
            return False
        return True


class ForwardingVehicle(VehicleState):
    """The MAVLink vehicle state of one camera, also sent to the core at the rates the pointer needs."""

    LIMITS = {'ATTITUDE': 1.0 / ATTITUDE_FEED_HZ, 'LOCAL_POSITION_NED': 1.0 / POSITION_FEED_HZ,
              'GLOBAL_POSITION_INT': 1.0 / POSITION_FEED_HZ, 'HOME_POSITION': 1.0 / POSITION_FEED_HZ}

    def __init__(self, camera: str, link: CoreLink, **kwargs):
        super().__init__(MAVLINK, **kwargs)
        self.camera = camera
        self._link = link
        self._sent: dict = {}
        self._armed_sent: Optional[bool] = None

    def feed_mavlink(self, msg, stamp: Optional[float] = None) -> bool:
        t = self._clock() if stamp is None else stamp
        changed = super().feed_mavlink(msg, t)
        if changed:
            self._forward(msg, t)
        return changed

    def _forward(self, msg, t: float) -> None:
        mtype = msg.get_type()
        if mtype == 'HEARTBEAT':
            armed = self.armed()
            if armed == self._armed_sent and t - self._sent.get(mtype, -math.inf) < ARMED_REPEAT_S:
                return
            self._armed_sent = armed
        elif t - self._sent.get(mtype, -math.inf) < self.LIMITS.get(mtype, math.inf):
            return
        self._sent[mtype] = t
        sample = {k: v for k, v in msg.to_dict().items() if k != 'mavpackettype'}
        sample.update(type=mtype, stamp=t, system=msg.get_srcSystem(), component=msg.get_srcComponent())
        self._link.send({'op': 'vehicle_feed', 'noreply': True,
                         'args': {'camera': self.camera, 'branch': MAVLINK, 'samples': [sample]}})


def without_ros_keys(cfg: dict) -> dict:
    """A copy of a camera block without the keys only the ROS adapter reads and without empty mappings, for comparing
    what two links are built from."""
    from .headless import ROS_BRANCH_KEYS
    out = copy.deepcopy(cfg)
    for key in ROS_BRANCH_KEYS:
        parts = key.split('.')
        if '<stream>' not in parts:
            _drop(out, parts)
            continue
        streams = out
        for part in parts[:parts.index('<stream>')]:
            streams = streams.get(part) if isinstance(streams, dict) else None
        for entry in (streams.values() if isinstance(streams, dict) else ()):
            _drop(entry, parts[parts.index('<stream>') + 1:])
    return _pruned(out)


def _pruned(d: dict) -> dict:
    out = {}
    for k, v in d.items():
        v = _pruned(v) if isinstance(v, dict) else v
        if v != {}:
            out[k] = v
    return out


def _drop(d, parts: list) -> None:
    for part in parts[:-1]:
        d = d.get(part) if isinstance(d, dict) else None
    if isinstance(d, dict):
        d.pop(parts[-1], None)


class MavlinkAdapter:
    """One MAVLink link with camera and gimbal components per camera with MAVLink on, rebuilt per camera."""

    def __init__(self, description: dict, session, log=None, calls: Optional[ControlPlaneClient] = None,
                 fast: Optional[ControlPlaneClient] = None):
        self.log = log or logging.getLogger('skydroid_cam_bridge.mavlink')
        path = getattr(session, 'path', None)
        calls = calls or ControlPlaneClient(path, logger=self.log)
        fast = fast or ControlPlaneClient(path, timeout_s=POINTER_TIMEOUT_S, logger=self.log)
        self.link = CoreLink(session, calls, fast)
        self._lock = threading.RLock()
        self.units: dict = {}
        self._entries: dict = {}
        self._entries_at: dict = {}
        self._unrouted: set = set()
        # Vehicle system id each camera's link learned; a link built again starts as that vehicle.
        self._system_ids: dict = {}
        self._node = self._read_node(description)
        # The hello reply goes first: the camera list read at the subscribe reply must be the last one applied.
        self._apply(description, report=False)
        self._attach(session)

    def _attach(self, session) -> None:
        """Subscribes to the core's pushed lines on the session."""
        session.on_line = self.on_line
        self.link.send({'id': SUBSCRIBE_ID, 'op': 'subscribe', 'args': {'topics': list(TOPICS)}})

    def _cameras(self, description: dict) -> dict:
        """Cameras of the hello reply, else of the cameras request."""
        cameras = description.get('cameras') if isinstance(description, dict) else None
        if not isinstance(cameras, dict):
            cameras = (self.link.calls.call('cameras') or {}).get('cameras') or {}
        return dict(cameras)

    def _read_node(self, description: dict) -> dict:
        """Node parameters this process runs with; a node key change applies at the next adapter start."""
        node = description.get('node') if isinstance(description, dict) else None
        if isinstance(node, dict):
            return node
        try:
            reply = self.link.calls.call('config_node') or {}
        except Exception as e:
            self.log.warning(f'mavlink  node file not read, {e}. The camera definition server takes its defaults.')
            return {}
        node = reply.get('node') if isinstance(reply, dict) else None
        return node if isinstance(node, dict) else {}

    def _apply(self, description: dict, rebuild: tuple = (), report: bool = True) -> None:
        """Builds, rebuilds and removes units; report False holds the missing router block line for a later read."""
        cameras = self._cameras(description)
        with self._lock:
            for name in [n for n in self.units if n not in cameras or not self._wanted(cameras[n])]:
                self._remove(name)
            self._unrouted &= set(cameras)
            for name, entry in cameras.items():
                if not self._wanted(entry):
                    if report:
                        self._say_unrouted(name, entry)
                    continue
                self._unrouted.discard(name)
                unit = self.units.get(name)
                if unit is None:
                    self._build(name, entry)
                elif name in rebuild or self._built_from(entry) != self._built_from(self._entries.get(name, {})):
                    self._remove(name)
                    self._build(name, entry)
                else:
                    unit.pointer.apply_facts(entry.get('pointer') or {})
                    self._entries[name] = entry
                    self._entries_at[name] = time.monotonic()

    @staticmethod
    def _built_from(entry: dict) -> tuple:
        """What a unit is built from; the identity record changes at every connect and the ROS branch keys belong to
        the ROS adapter: neither rebuilds the unit."""
        cfg = without_ros_keys(entry.get('cfg') or {})
        identity = cfg.get('identity')
        if isinstance(identity, dict):
            cfg['identity'] = {k: v for k, v in identity.items() if k != 'last_seen'}
        return cfg, route_of(entry)

    @staticmethod
    def _switched_on(entry: dict) -> bool:
        return switch_on(_get(entry.get('cfg') or {}, 'mavlink.enabled'))

    def _wanted(self, entry: dict) -> bool:
        return self._switched_on(entry) and routed(entry)

    def _say_unrouted(self, name: str, entry: dict) -> None:
        """One line when a camera with MAVLink on has no managed router block, again only after it had one."""
        if not self._switched_on(entry):
            self._unrouted.discard(name)
            return
        if name in self._unrouted:
            return
        self._unrouted.add(name)
        self.log.warning(f'{name}.mavlink  off - no MAVLink router block. '
                         'Check Manage router file and Router file in the MAVLink section of the Node tab.')

    def _profile(self, entry: dict):
        profile = profile_from_wire(entry.get('profile'))
        if profile is not None and getattr(profile, 'settings', None) is not None:
            return profile
        name = _get(entry.get('cfg') or {}, 'profile')
        if name:
            from .profiles import load_profile
            return load_profile(str(name))
        return profile

    def _build(self, name: str, entry: dict) -> None:
        cfg = mavlink_config(entry, self._node)
        camera = RemoteCamera(name, self.link, entry.get('cfg') or {})
        pointer = RemotePointer(name, self.link, entry.get('pointer') or {})
        vehicle = ForwardingVehicle(name, self.link)
        cfg['relay_url'] = lambda stream, host, name=name: self._relay_url(name, stream, host)
        cfg['stream_facts'] = lambda stream, name=name: self._stream_facts(name, stream)
        try:
            bridge = MavlinkCameraBridge(camera, self._profile(entry), cfg, logger=self.log, vehicle=vehicle,
                                         pointer=pointer)
            bridge.relay_sinks = lambda stream, name=name: self._sinks(name, stream)
            if name in self._system_ids:
                bridge.set_system_id(self._system_ids[name])
            bridge.start()
        except Exception as e:
            self.log.error(f'{name}.mavlink  {e}')
            return
        self.units[name] = SimpleNamespace(bridge=bridge, camera=camera, pointer=pointer, vehicle=vehicle)
        self._entries[name] = entry
        self._entries_at[name] = time.monotonic()

    def _remove(self, name: str) -> None:
        unit = self.units.pop(name, None)
        self._entries.pop(name, None)
        self._entries_at.pop(name, None)
        if unit is None:
            return
        if isinstance(unit.bridge.system_id, int):
            self._system_ids[name] = unit.bridge.system_id
        try:
            unit.bridge.stop()
        except Exception as e:
            self.log.warning(f'{name}.mavlink  stop: {e}')

    def _live(self, name: str) -> dict:
        """The camera's entry, its relay, sinks and streams read again from the core once STREAM_URLS_TTL_S old."""
        now = time.monotonic()
        if name in self._entries and now - self._entries_at.get(name, -math.inf) >= STREAM_URLS_TTL_S:
            self._entries_at[name] = now
            try:
                cameras = (self.link.calls.call('cameras') or {}).get('cameras')
            except Exception:
                cameras = None
            entry = cameras.get(name) if isinstance(cameras, dict) else None
            if isinstance(entry, dict):
                with self._lock:
                    if name in self._entries:
                        self._entries[name] = {**self._entries[name], **{k: entry.get(k) for k in LIVE_ENTRY_KEYS}}
        return self._entries.get(name, {})

    def _sinks(self, name: str, stream: str):
        """Forward video to targets of a stream the core runs; None while no ingest runs it."""
        sinks = self._live(name).get('sinks')
        if not isinstance(sinks, dict) or stream not in sinks or sinks[stream] is None:
            return None
        return list(sinks[stream])

    def _relay_url(self, name: str, stream: str, host: str) -> str:
        """The core's relay of a stream on the given address while the relay serves it, else ''."""
        url = (self._live(name).get('relay') or {}).get(stream)
        if not url:
            return ''
        parts = urlsplit(str(url))
        port = f':{parts.port}' if parts.port else ''
        return f'{parts.scheme}://{host}{port}{parts.path}'

    def _stream_facts(self, name: str, stream: str) -> dict:
        facts = (self._live(name).get('streams') or {}).get(stream)
        return dict(facts) if isinstance(facts, dict) else {}

    def on_line(self, line: dict) -> None:
        """One line of the core: the subscribe reply, or a pushed att, st, ev, mode or cfg line of a camera."""
        if not isinstance(line, dict):
            return
        topic = line.get('topic')
        if topic is None:
            if line.get('id') == SUBSCRIBE_ID and line.get('ok'):
                self._on_subscribed()
            return
        data = line.get('data') if isinstance(line.get('data'), dict) else line
        if topic == 'cfg':
            self._on_cfg(data)
            return
        unit = self.units.get(str(line.get('camera') or data.get('camera') or ''))
        if unit is None:
            return
        try:
            if topic == 'att':
                unit.camera.push_attitude(float(data['yaw']), float(data['pitch']), float(data['roll']),
                                          float(data.get('stamp', time.monotonic())))
            elif topic == 'st':
                state = data.get('state') if isinstance(data.get('state'), dict) else data
                unit.camera.push_state(state)
            elif topic == 'ev':
                unit.camera.push_event(str(data.get('name') or data.get('event') or ''), data.get('payload'))
            elif topic == 'mode':
                unit.pointer.push_mode(data.get('mode_name') or data.get('mode'))
        except (KeyError, TypeError, ValueError) as e:
            self.log.debug(f'mavlink  {topic} line dropped, {e}')

    def _on_cfg(self, data: dict) -> None:
        # A ROS branch key change rebuilds the camera's ROS surfaces only; a written setting changes no link.
        if data.get('kind') in ('ros', 'written'):
            return
        rebuild = tuple(str(n) for n in (data.get('rebuild') or data.get('cameras') or ()))
        try:
            self._apply({}, rebuild)
        except Exception as e:
            self.log.error(f'mavlink  camera list not read after a camera file change, {e}')

    def _on_subscribed(self) -> None:
        """Applies the core's camera list as it stands once pushes flow; a route assigned after the hello is in it."""
        try:
            self._apply({})
        except Exception as e:
            self.log.error(f'mavlink  camera list not read after subscribing, {e}')

    def resync(self, description: dict, session) -> None:
        """A new core instance: every link is dropped and rebuilt on it, then the session is subscribed again."""
        self.link.session = session
        with self._lock:
            rebuild = tuple(self.units)
        self._apply(description, rebuild, report=False)
        self._attach(session)

    def close(self) -> None:
        with self._lock:
            for name in list(self.units):
                self._remove(name)
        for client in (self.link.calls, self.link.fast):
            close = getattr(client, 'close', None)
            if callable(close):
                close()


def build_adapter(description: dict, session, log) -> MavlinkAdapter:
    """Builder the adapter service frame calls with the core's hello reply and the session."""
    return MavlinkAdapter(description, session, log)
