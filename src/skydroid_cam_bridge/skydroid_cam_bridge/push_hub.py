"""This module pushes core lines to adapter sessions and serves adapter calls on pointers, AI and vehicle feeds."""

from __future__ import annotations

import math
import queue
import socket
import threading
import time
import weakref
from collections.abc import Mapping
from typing import Callable, Optional

TOPICS = ('att', 'st', 'ev', 'ai', 'ptr', 'mode', 'vid', 'cfg')
TICK_S = 0.05
STATE_PERIOD_S = 0.5
# Pointer calls an adapter makes; the core names the command source from the session.
POINTER_CALLS = frozenset({'command_rate', 'command_angle', 'hold_heading', 'release', 'stop', 'track_target',
                           'end_track', 'mavlink_setpoint', 'set_mavlink_manager', 'forget_mavlink_setpoint',
                           'note_mavlink_setpoint'})
SOURCED_CALLS = frozenset({'command_rate', 'command_angle', 'hold_heading', 'release', 'stop', 'track_target'})
AI_CALLS = frozenset({'connected', 'zoom_ratio'})
# AI channel callbacks whose results go out on the ai line: (callback, the line's data of one result).
AI_PUSHED = (('on_track_result', lambda r: r), ('on_targets', lambda t: {'targets': t}),
             ('on_landing', lambda d: {'landing': d}))


def unit_of(context, name: str):
    """The started unit of camera name in the core's context, else None."""
    units = getattr(context, 'units', None)
    if isinstance(units, Mapping):
        return units.get(name)
    for u in units or ():
        if getattr(u, 'name', None) == name:
            return u
    return None


def result_wire(result):
    """A pointer CommandResult as {success, message, applied_yaw_deg, applied_pitch_deg, clamped}."""
    if not hasattr(result, 'success'):
        return result
    return {'success': bool(result.success), 'message': str(getattr(result, 'message', '') or ''),
            'applied_yaw_deg': getattr(result, 'applied_yaw_deg', None),
            'applied_pitch_deg': getattr(result, 'applied_pitch_deg', None),
            'clamped': bool(getattr(result, 'clamped', False))}


def _nan(v):
    return math.nan if v is None else v


class PushHub:
    """Subscribed connections and the lines they receive: attitude, state, events, pointer mode and fleet."""

    def __init__(self, server, send: Callable, log):
        self.context = server.context
        self._send = send
        self.log = log
        self._subs: dict = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        # Objects, not id(): a restarted camera's new objects can take the addresses of the freed ones.
        self._attached: weakref.WeakSet = weakref.WeakSet()
        self._queue: queue.SimpleQueue = queue.SimpleQueue()
        self._modes: dict = {}
        self._tracks: dict = {}
        self._locates: dict = {}

    # Subscriptions.

    def subscribe(self, conn, topics) -> list:
        wanted = [t for t in (topics or TOPICS) if t in TOPICS]
        with self._lock:
            self._subs[conn] = set(wanted)
        self._ensure_thread()
        return wanted

    def drop(self, conn) -> None:
        with self._lock:
            self._subs.pop(conn, None)

    def _targets(self, topic: str) -> list:
        with self._lock:
            return [c for c, t in self._subs.items() if topic in t]

    def push(self, topic: str, camera: str, data) -> None:
        for conn in self._targets(topic):
            try:
                self._send(conn, {'topic': topic, 'camera': camera, 'data': data})
            except OSError:
                self.drop(conn)
                # The session reconnects and subscribes again only on end of file.
                try:
                    conn.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

    def _post(self, topic: str, camera: str, data) -> None:
        """Queues a line for the push thread; camera, pointer and AI threads never wait on an adapter socket."""
        if self._targets(topic):
            self._queue.put((topic, camera, data))

    # The push thread.

    def _ensure_thread(self) -> None:
        with self._lock:
            # A closed hub starts no thread: no later close would join it.
            if not self._stop.is_set() and (self._thread is None or not self._thread.is_alive()):
                self._thread = threading.Thread(target=self._run, name='control-plane-push', daemon=True)
                self._thread.start()

    def close(self) -> None:
        with self._lock:
            self._stop.set()
            t = self._thread
        if t is not None and t is not threading.current_thread():
            t.join(timeout=2.0)

    def _flush(self, until: float) -> None:
        """Sends the queued lines until the next tick is due."""
        while time.monotonic() < until:
            try:
                line = self._queue.get(timeout=max(0.0, until - time.monotonic()))
            except queue.Empty:
                return
            self.push(*line)

    def _run(self) -> None:
        next_state = 0.0
        while not self._stop.is_set():
            self._flush(time.monotonic() + TICK_S)
            if not self._subs:
                continue
            now = time.monotonic()
            try:
                cams = dict(self.context.cameras)
            except Exception:
                continue
            for name, h in cams.items():
                self._attach(name, h)
                try:
                    self._tick_camera(name, h, now >= next_state)
                except Exception as e:
                    self.log.debug(f'push  {name} {type(e).__name__}: {e}')
            if now >= next_state:
                next_state = now + STATE_PERIOD_S

    def _attach(self, name: str, h) -> None:
        """Event and pointer state callbacks on each camera object and pointer once."""
        camera = getattr(h, 'camera', None)
        if camera is not None and callable(getattr(camera, 'on_event', None)) and camera not in self._attached:
            self._attached.add(camera)
            camera.on_event(lambda event, payload, n=name: self._post('ev', n, {'name': event, 'payload': payload}))
        unit = unit_of(self.context, name)
        pointer = getattr(unit, 'pointer', None)
        if pointer is not None and callable(getattr(pointer, 'on_state', None)) and pointer not in self._attached:
            self._attached.add(pointer)
            pointer.on_state(lambda state, n=name: self._post('ptr', n, state))
        ai = getattr(unit, 'ai', None)
        if ai is not None and ai not in self._attached:
            self._attached.add(ai)
            self._chain_ai(name, ai)

    def _chain_ai(self, name: str, ai) -> None:
        for attr, wrap in AI_PUSHED:
            before = getattr(ai, attr, None)

            def cb(value, before=before, wrap=wrap):
                if callable(before):
                    before(value)
                self._post('ai', name, wrap(value))
            try:
                setattr(ai, attr, cb)
            except AttributeError:
                pass

    def _tick_camera(self, name: str, h, state_due: bool) -> None:
        camera = getattr(h, 'camera', None)
        state = getattr(camera, 'state', None) if camera is not None else None
        if not isinstance(state, Mapping):
            return
        if state.get('attitude_valid'):
            self.push('att', name, {'yaw': state.get('yaw'), 'pitch': state.get('pitch'),
                                    'roll': state.get('roll', 0.0), 'stamp': time.monotonic()})
        if state_due:
            urls = getattr(camera, 'stream_urls', None)
            self.push('st', name, {'state': dict(state), 'stream_urls': dict(urls) if isinstance(urls, Mapping)
                                   else {}})
        pointer = getattr(unit_of(self.context, name), 'pointer', None)
        if pointer is not None:
            mode = getattr(pointer, 'mode', None)
            source = str(getattr(pointer, 'source', '') or '')
            key = (getattr(mode, 'value', mode), source)
            if self._modes.get(name) != key:
                self._modes[name] = key
                self.push('mode', name, {'mode_name': getattr(mode, 'value', str(mode)), 'source': source,
                                         'reason': '', 'code': getattr(pointer, 'mode_code', None)})

    def fleet_changed(self, names, kind: str = '') -> None:
        """Pushes the cameras to rebuild; kind is created, deleted, renamed or rebuilt when the camera list changed."""
        body = {'rebuild': list(names or [])}
        if kind:
            body['kind'] = kind
        self.push('cfg', '', body)

    # Operations of the adapters.

    def locate(self, camera: str, client: str) -> Callable:
        """The getter of the track point that client last fed for camera through vehicle_feed."""
        key = (camera, client)
        fn = self._locates.get(key)
        if fn is None:
            fn = self._locates[key] = (lambda k=key: self._tracks.get(k))
        return fn

    def pointer_call(self, camera: str, client: str, method: str, args: list, kwargs: dict):
        if method not in POINTER_CALLS:
            raise PermissionError(f'{camera}.pointer.{method}  refused - not served on the control socket. '
                                  f'Use one of {", ".join(sorted(POINTER_CALLS))}.')
        pointer = getattr(unit_of(self.context, camera), 'pointer', None)
        if pointer is None:
            raise ValueError(f'{camera}.pointer  absent on this bridge. Use another camera.')
        if method in ('track_target', 'end_track'):
            args = [self.locate(camera, client)]
        if method == 'mavlink_setpoint':
            args = [_nan(a) for a in args[:4]] + list(args[4:])
        if method == 'note_mavlink_setpoint' and args and isinstance(args[0], list):
            args = [[_nan(a) for a in args[0]]] + list(args[1:])
        if method in SOURCED_CALLS and 'source' not in kwargs:
            kwargs = dict(kwargs, source=client)
        return result_wire(getattr(pointer, method)(*args, **kwargs))

    def ai_call(self, camera: str, method: str, args: list, kwargs: dict):
        if method not in AI_CALLS:
            raise PermissionError(f'{camera}.ai.{method}  refused - not served on the control socket. '
                                  f'Use one of {", ".join(sorted(AI_CALLS))}.')
        ai = getattr(unit_of(self.context, camera), 'ai', None)
        if ai is None:
            raise ValueError(f'{camera}.ai  absent on this bridge. Use another camera.')
        value = getattr(ai, method)
        return value(*args, **kwargs) if callable(value) else value

    def vehicle_feed(self, camera: str, branch: str, samples, client: str) -> int:
        """Feeds one branch's vehicle state of a camera; returns the samples taken."""
        unit = unit_of(self.context, camera)
        if unit is None:
            return 0
        taken = 0
        vehicle = getattr(unit, 'tf_vehicle' if branch == 'tf' else 'vehicle', None)
        for s in samples if isinstance(samples, list) else []:
            if not isinstance(s, dict):
                continue
            if branch == 'tf':
                if 'track' in s:
                    self._tracks[(camera, client)] = tuple(s['track']) if s.get('track') else None
                if vehicle is not None and s.get('xyz') is not None and s.get('q') is not None:
                    taken += bool(vehicle.feed_pose(s['xyz'], s['q'], float(s.get('age_s') or 0.0)))
            elif branch == 'mavlink' and vehicle is not None and s.get('type'):
                fields = {k: v for k, v in s.items() if k not in ('type', 'stamp', 'system', 'component')}
                taken += bool(vehicle.feed_fields(str(s['type']), fields))
        return taken
