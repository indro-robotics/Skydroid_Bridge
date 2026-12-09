"""This module is the UDP client of the Skydroid AI protocol channel of one camera."""
import collections
import logging
import math
import socket
import struct
import threading
import time
from typing import Callable

from skydroid_cam_bridge import ai_protocol as ap

RESEND_INTERVAL_S = 3.0
TIMEOUT_RESENDS = 10
ERROR_RESENDS = 3
# Long enough for one resend after RESEND_INTERVAL_S and its round trip.
CALL_TIMEOUT_S = RESEND_INTERVAL_S + 1.0
LINK_TIMEOUT_S = 3.0
STOP_JOIN_S = 1.0
LOG_THROTTLE_S = 5.0
_RESULTS_KEPT = 64
# A datagram may carry several frames, so the read takes the largest UDP payload.
_RX_BYTES = 65535


def stream_code(stream) -> int:
    if isinstance(stream, str):
        for code, name in ap.STREAM_NAMES.items():
            if name == stream:
                return code
        raise ValueError(f'stream  {stream!r}, expected one of {sorted(ap.STREAM_NAMES.values())}')
    code = int(stream)
    if code not in ap.STREAM_NAMES:
        raise ValueError(f'stream  {code}, expected one of {sorted(ap.STREAM_NAMES)}')
    return code


def _norm(name: str, v: float) -> float:
    v = float(v)
    if not 0.0 <= v <= 1.0:
        raise ValueError(f'{name}  {v}, expected 0 to 1')
    return v


def target_type(kind) -> int:
    if isinstance(kind, str):
        for code, name in ap.TARGET_CLASSES.items():
            if name == kind:
                return code
        raise ValueError(f'target type  {kind!r}, expected one of {", ".join(ap.TARGET_CLASSES.values())}')
    code = int(kind)
    if not 0 <= code <= 0xFF:
        raise ValueError(f'target type  {code}, expected 0 to 255')
    return code


class AiCommandError(RuntimeError):
    """Blocking command the camera refused or left unanswered; status is the last ACK status or None."""

    def __init__(self, message: str, status: int | None = None):
        super().__init__(message)
        self.status = status


_MISSING = object()


# Camera properties whose second byte is the operation; a reply repeats the sub-command and that byte.
_OP_PROPS = (ap.PROP_HDR, ap.PROP_INSTALL_ANGLE, ap.PROP_AI_SWITCH, ap.PROP_CLASSES, ap.PROP_IP, ap.PROP_GATEWAY,
             ap.PROP_STREAM_RESOLUTION, ap.PROP_STREAM_ENCODING, ap.PROP_ZOOM)


_QUIET_KINDS = ('view_switch', 'trace', 'vision_area', 'trace_index', 'app_state', 'hdr', 'install_angle', 'version',
                'capture_geo', 'classes', 'ip', 'gateway', 'stream_resolution', 'stream_encoding', 'zoom',
                'landing_enable', 'landing_pose', 'landing_laser', 'landing_alive')


class AiChannel:

    def __init__(self, camera_ip: str, port: int = ap.PORT, local_host: str = '', local_port: int = ap.PORT,
                 model: str = '', logger=None,
                 on_track_result: Callable[[dict], None] | None = None,
                 on_targets: Callable[[list], None] | None = None,
                 on_view_angle: Callable[[float], None] | None = None,
                 on_landing: Callable[[dict], None] | None = None,
                 resend_interval_s: float = RESEND_INTERVAL_S, timeout_resends: int = TIMEOUT_RESENDS,
                 error_resends: int = ERROR_RESENDS, link_timeout_s: float = LINK_TIMEOUT_S,
                 call_timeout_s: float = CALL_TIMEOUT_S):
        self.camera_ip = camera_ip
        self.port = int(port)
        self.local_host = local_host
        self.local_port = int(local_port)
        self.model = model
        self.logger = logger or logging.getLogger('skydroid_cam_bridge.ai')
        self.on_track_result = on_track_result
        self.on_targets = on_targets
        self.on_view_angle = on_view_angle
        self.on_landing = on_landing
        self.resend_interval_s = resend_interval_s
        self.timeout_resends = timeout_resends
        self.error_resends = error_resends
        self.link_timeout_s = link_timeout_s
        self.call_timeout_s = call_timeout_s
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._running = threading.Event()
        self._lock = threading.Lock()
        self._acked = threading.Condition(self._lock)
        self._next_index = 0
        # One frame awaits its ACK at a time; a new command replaces it.
        self._pending: dict | None = None
        self._results: collections.OrderedDict = collections.OrderedDict()
        self._last_rx: float | None = None
        # ACKs and commands follow the address the camera last sent from; ai.port is only the first target.
        self._peer: tuple[str, int] = (camera_ip, self.port)
        self._stats = collections.Counter()
        self._logged: dict[str, float] = {}
        self._call_lock = threading.Lock()
        self._waiters: list[dict] = []
        # Set frames whose reply carried another value, index to (sent, reported), until the call ends.
        self._echo_differs: dict[int, tuple] = {}
        self._target_kinds: dict[int, tuple[int, int]] = {}
        self._camera_state: int | None = None

    def start(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind((self.local_host, self.local_port))
        except OSError as e:
            sock.close()
            raise OSError(f'ai channel bind  {self.local_host or "0.0.0.0"}:{self.local_port} failed: '
                          f'{e.strerror}. Free the port.') from e
        sock.settimeout(0.05)
        self._sock = sock
        self.local_port = sock.getsockname()[1]
        self._running.set()
        self._thread = threading.Thread(target=self._rx_loop, name=f'ai-{self.camera_ip}', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=STOP_JOIN_S)
            if thread.is_alive():
                self.logger.warning(f'ai channel rx thread {thread.name}  still running {STOP_JOIN_S} s after stop')
        with self._lock:
            sock, self._sock = self._sock, None
            self._drop_pending('superseded')
        if sock is not None:
            sock.close()

    def readdress(self, ip: str) -> bool:
        """Sends to and accepts from ip; False when ip is already the address in use."""
        with self._lock:
            if ip == self.camera_ip:
                return False
            old, self.camera_ip = self.camera_ip, ip
            self._peer = (ip, self.port)
            self._last_rx = None
            self._drop_pending('superseded')
        self.logger.info(f'ai channel  {ip}:{self.port}, was {old}')
        return True

    def connected(self) -> bool:
        with self._lock:
            return self._last_rx is not None and time.monotonic() - self._last_rx < self.link_timeout_s

    def stats(self) -> dict:
        with self._lock:
            out = {k: self._stats[k] for k in (
                'tx_frames', 'rx_frames', 'rx_invalid', 'rx_foreign', 'rx_unknown', 'acks_rx', 'acks_tx',
                'acked', 'resends_timeout', 'resends_error', 'dropped', 'superseded', 'abandoned',
                'targets_truncated', 'tx_failed', 'app_states_tx')}
            out['peer'] = self._peer
            out['rx_age_s'] = None if self._last_rx is None else time.monotonic() - self._last_rx
            out['pending'] = None if self._pending is None else self._pending['index']
            out['ai_status'] = self._stats.get('ai_status')
            out['camera_state'] = self._camera_state
            return out

    def enable_ai(self, on: bool) -> int:
        """AI recognition on or off, plus the 9.4 AI switch on C11; returns the index for wait_ack."""
        frames = [(ap.FR_TRACE, ap.trace_payload(ap.TRACE_AI_ON if on else ap.TRACE_AI_OFF))]
        if self.model.upper().startswith('C11'):
            frames.append((ap.FR_CAMERA_PROPERTY, ap.ai_switch_payload(ap.OP_SET, int(bool(on)))))
        return self._send_chain(frames)

    def track_rectangle(self, stream, x0: float, y0: float, x1: float, y1: float) -> int:
        code = stream_code(stream)
        xs = sorted((_norm('x0', x0), _norm('x1', x1)))
        ys = sorted((_norm('y0', y0), _norm('y1', y1)))
        px = [round(v * ap.FRAME_W) for v in xs]
        py = [round(v * ap.FRAME_H) for v in ys]
        if px[0] == px[1] or py[0] == py[1]:
            raise ValueError(f'rectangle  {px[1] - px[0]}x{py[1] - py[0]} px, needs at least 1x1')
        return self._send(ap.FR_SET_VISION_AREA, ap.vision_area_payload(code, px[0], py[0], px[1], py[1]))

    def cancel(self) -> int:
        return self._send(ap.FR_TRACE, ap.trace_payload(ap.TRACE_CANCEL))

    def enable_view_angle(self, on: bool) -> int:
        return self._send(ap.FR_CAMERA_PROPERTY, ap.view_switch_payload(1 if on else 0))

    # Camera properties (FrCode 9) and track by index block until the ACK or the reply.

    def set_hdr(self, mode) -> None:
        """HDR mode, 'hdr' or 'line' (C11)."""
        self._call('set_hdr', ap.FR_CAMERA_PROPERTY, ap.hdr_payload(ap.OP_SET, mode))

    def read_hdr(self) -> str:
        reply = self._call('read_hdr', ap.FR_CAMERA_PROPERTY, ap.hdr_payload(ap.OP_READ), self._reply(ap.PROP_HDR))
        return ap.HDR_MODES.get(reply['value'], str(reply['value']))

    def set_install_angle(self, deg: float) -> None:
        """Camera install angle in degrees, 20 to 60, sent in whole degrees (C01)."""
        if not math.isfinite(float(deg)):
            raise ValueError(f'install angle  {deg} deg, expected a finite number')
        self._call('set_install_angle', ap.FR_CAMERA_PROPERTY, ap.install_angle_payload(ap.OP_SET, round(deg)))

    def read_install_angle(self) -> float:
        reply = self._call('read_install_angle', ap.FR_CAMERA_PROPERTY, ap.install_angle_payload(ap.OP_READ),
                           self._reply(ap.PROP_INSTALL_ANGLE))
        return float(reply['value'])

    def read_version(self) -> dict:
        """Camera software and hardware versions, keyed 'software' and 'hardware' (C01)."""
        reply = self._call('read_version', ap.FR_CAMERA_PROPERTY, ap.version_payload(),
                           self._reply(ap.PROP_VERSION))
        return {'software': reply['software'], 'hardware': reply['hardware']}

    def read_hardware(self) -> str:
        return self.read_version()['hardware']

    def capture_geotag(self, lat_deg: float, lon_deg: float) -> None:
        """One photo tagged with a known WGS84 latitude and longitude in degrees, else ValueError (C14)."""
        self._call('capture_geotag', ap.FR_CAMERA_PROPERTY, ap.capture_geo_payload(lat_deg, lon_deg))

    def set_stream_resolution(self, value) -> None:
        self._call('set_stream resolution', ap.FR_CAMERA_PROPERTY,
                   ap.stream_payload(ap.PROP_STREAM_RESOLUTION, ap.OP_SET, value))

    def set_stream_encoding(self, value) -> None:
        self._call('set_stream encoding', ap.FR_CAMERA_PROPERTY,
                   ap.stream_payload(ap.PROP_STREAM_ENCODING, ap.OP_SET, value))

    def read_stream(self) -> dict:
        """Stream resolution and encoding, keyed 'resolution' and 'encoding' (C12PRO, C14PRO, C14LITE)."""
        out = {}
        for key, prop, table in (('resolution', ap.PROP_STREAM_RESOLUTION, ap.RESOLUTIONS),
                                 ('encoding', ap.PROP_STREAM_ENCODING, ap.ENCODINGS)):
            reply = self._call(f'read_stream {key}', ap.FR_CAMERA_PROPERTY, ap.stream_payload(prop, ap.OP_READ),
                               self._reply(prop))
            out[key] = table.get(reply['value'], str(reply['value']))
        return out

    def set_zoom_step(self, step: int) -> None:
        """Absolute zoom step on the DZM step scale (C11, C12, C13 and C14 class)."""
        self._call('zoom_step', ap.FR_CAMERA_PROPERTY, ap.zoom_payload(ap.ZOOM_SET_STEP, step))

    def zoom_ratio(self, ratio: float) -> None:
        """Absolute zoom factor such as 2.5, sent as ratio x100 (C11)."""
        ratio = float(ratio)
        if not (math.isfinite(ratio) and ratio >= 1.0):
            raise ValueError(f'zoom ratio  {ratio}, expected 1.0 or more')
        self._call('zoom_ratio', ap.FR_CAMERA_PROPERTY, ap.zoom_payload(ap.ZOOM_SET_RATIO, round(ratio * 100)))

    def set_landing(self, mode) -> None:
        """Precise landing detection: 'off', 'large', 'small', 'surrounding' or 0 to 3; results reach on_landing."""
        # Sent on the AI channel at UDP 1030, not on the autopilot link.
        self._call('set_landing', ap.FR_LANDING, ap.landing_enable_payload(mode))

    def track_index(self, index: int, stream=None, kind=None) -> None:
        """Locks the multi-target entry with this index (C14Pro); stream and type default to its last report."""
        index = int(index)
        with self._lock:
            seen = self._target_kinds.get(index)
        code = stream_code(stream) if stream is not None else (seen[1] if seen else ap.STREAM_VISIBLE)
        kind_code = target_type(kind) if kind is not None else (seen[0] if seen else 0)
        self._call('track_index', ap.FR_TRACE, ap.trace_index_payload(code, kind_code, index))

    def wait_ack(self, frame_index: int, timeout_s: float) -> int | None:
        """ACK status of a sent command: 0 accepted, nonzero refused; None in timeout_s ends its resends."""
        end = time.monotonic() + timeout_s
        with self._acked:
            while frame_index not in self._results:
                left = end - time.monotonic()
                if left <= 0:
                    self._abandon(frame_index)
                    return self._results.get(frame_index)
                self._acked.wait(left)
            return self._results[frame_index]

    @staticmethod
    def _reply(prop: int) -> Callable[[ap.Frame], bool]:
        return lambda frame: frame.code == ap.FR_CAMERA_PROPERTY and frame.subcmd == prop

    def _call(self, what: str, code: int, payload: bytes, reply: Callable[[ap.Frame], bool] | None = None):
        """Sends one frame; returns the decoded reply when reply matches one, else None after the ACK."""
        if threading.current_thread() is self._thread:
            raise RuntimeError(f'ai {what}  called from the receive thread. Call it from another thread.')
        timeout_s = self.call_timeout_s
        with self._call_lock:
            waiter = {'match': reply, 'frame': None}
            with self._lock:
                if reply is not None:
                    self._waiters.append(waiter)
            index = None
            try:
                index = self._send(code, payload, self._echo_key(code, payload))
                return self._await(what, index, waiter, timeout_s)
            finally:
                with self._lock:
                    if waiter in self._waiters:
                        self._waiters.remove(waiter)
                    self._echo_differs.pop(index, None)

    @staticmethod
    def _echo_key(code: int, payload: bytes) -> tuple | None:
        """Sub-command, operation and set value a property reply must repeat to answer this frame; None for no reply."""
        if code != ap.FR_CAMERA_PROPERTY or not payload:
            return None
        sub = payload[0]
        if sub not in _OP_PROPS:
            return (sub, None, None)
        op = payload[1]
        if sub == ap.PROP_ZOOM and op in (ap.ZOOM_SET_STEP, ap.ZOOM_SET_RATIO):
            # A zoom reply carries the step in force, not the step sent: only the ACK answers a zoom set.
            return None
        value = ap.decode_property(payload).get('value') if op == ap.OP_SET else None
        return (sub, op, value)

    def _await(self, what: str, index: int, waiter: dict, timeout_s: float):
        end = time.monotonic() + timeout_s
        with self._acked:
            while True:
                if waiter['frame'] is not None:
                    return ap.decode_property(waiter['frame'].payload)
                result = self._results.get(index, _MISSING)
                if result is not _MISSING:
                    if result is None:
                        raise AiCommandError(f'ai {what}  no acknowledgement from {self._peer[0]}:{self._peer[1]}. '
                                             f'Check the AI link and the camera AI port.')
                    if result != 0:
                        raise self._refused(what, result)
                    if waiter['match'] is None:
                        return None
                left = end - time.monotonic()
                if left <= 0:
                    # A command reported failed must not take effect later through a resend.
                    self._abandon(index)
                    status = self._results.get(index)
                    if status:
                        raise self._refused(what, status)
                    differs = self._echo_differs.get(index)
                    if differs is not None:
                        raise AiCommandError(f'ai {what}  no matching reply in {timeout_s:.1f} s, sent {differs[0]}, '
                                             f'camera reports {differs[1]}. Send it again.')
                    got = 'no reply' if result is not _MISSING else 'no acknowledgement'
                    raise AiCommandError(f'ai {what}  {got} in {timeout_s:.1f} s from '
                                         f'{self._peer[0]}:{self._peer[1]}. Check the AI link and the camera AI port.')
                self._acked.wait(left)

    def _refused(self, what: str, status: int) -> AiCommandError:
        return AiCommandError(f'ai {what}  refused by the camera, status {status}.', status)

    def _send(self, code: int, payload: bytes, echo: tuple | None = None) -> int:
        return self._send_chain([(code, payload)], echo)

    def _send_chain(self, frames: list[tuple[int, bytes]], echo: tuple | None = None) -> int:
        """Sends frames one at a time, each after the previous one is accepted; returns the last index."""
        with self._lock:
            if self._sock is None:
                raise RuntimeError('ai channel  stopped. Check the bridge log.')
            chain = []
            for code, payload in frames:
                index = self._next_index
                self._next_index = (self._next_index + 1) & 0xFFFF
                self._results.pop(index, None)
                chain.append((index, code, ap.encode_frame(code, index, payload)))
            self._drop_pending('superseded')
            self._start_pending(chain, echo if len(chain) == 1 else None)
            return chain[-1][0]

    def _start_pending(self, chain: list, echo: tuple | None = None) -> None:
        index, code, data = chain[0]
        self._pending = {'index': index, 'code': code, 'data': data, 'sent': time.monotonic(),
                         'timeouts': 0, 'errors': 0, 'then': chain[1:], 'echo': echo}
        self._write(data)

    def _write(self, data: bytes, addr: tuple[str, int] | None = None, what: str = 'send') -> bool:
        """Caller holds self._lock."""
        addr = addr or self._peer
        sock = self._sock
        if sock is None:
            return False
        try:
            sock.sendto(data, addr)
        except OSError as e:
            self._stats['tx_failed'] += 1
            self._log_throttled(what, logging.WARNING, f'ai channel {what}  {addr[0]}:{addr[1]} failed: {e.strerror}')
            return False
        self._stats['tx_frames'] += 1
        return True

    def _log_throttled(self, key: str, level: int, msg: str) -> None:
        now = time.monotonic()
        if now - self._logged.get(key, -math.inf) >= LOG_THROTTLE_S:
            self._logged[key] = now
            self.logger.log(level, msg)

    def _finish(self, index: int, result: int | None) -> None:
        self._results[index] = result
        while len(self._results) > _RESULTS_KEPT:
            self._results.popitem(last=False)
        self._acked.notify_all()

    def _drop_pending(self, reason: str) -> None:
        p = self._pending
        if p is None:
            return
        self._pending = None
        self._stats[reason] += 1
        result = p.get('status') if reason in ('dropped', 'abandoned') else None
        self._finish(p['index'], result)
        for index, _, _ in p['then']:
            self._finish(index, result)

    def _abandon(self, index: int) -> None:
        """Caller holds self._lock; ends the resends of the pending chain that holds index."""
        p = self._pending
        if p is not None and (p['index'] == index or any(i == index for i, _, _ in p['then'])):
            self._drop_pending('abandoned')

    def _rx_loop(self) -> None:
        while self._running.is_set():
            sock = self._sock
            if sock is None:
                return
            try:
                raw, addr = sock.recvfrom(_RX_BYTES)
            except socket.timeout:
                raw = None
            except OSError:
                if not self._running.is_set():
                    return
                raw = None
            try:
                if raw is not None:
                    self._on_datagram(raw, addr)
                self._poll_resend()
            except Exception as e:
                with self._lock:
                    self._log_throttled('rx', logging.ERROR, f'ai channel rx  {e!r}')

    def _poll_resend(self) -> None:
        with self._lock:
            p = self._pending
            if p is None or time.monotonic() - p['sent'] < self.resend_interval_s:
                return
            if p['timeouts'] >= self.timeout_resends:
                self.logger.warning(f'ai channel frame {p["index"]} code {p["code"]}  dropped, '
                                    f'no acknowledgement after {p["timeouts"]} resends')
                self._drop_pending('dropped')
                return
            p['timeouts'] += 1
            p['sent'] = time.monotonic()
            self._stats['resends_timeout'] += 1
            self._write(p['data'])

    def _on_datagram(self, raw: bytes, addr) -> None:
        if addr[0] != self.camera_ip:
            with self._lock:
                self._stats['rx_foreign'] += 1
            return
        frames, errors = ap.decode_frames(raw)
        if errors:
            with self._lock:
                self._stats['rx_invalid'] += len(errors)
            self.logger.debug(f'ai channel rx  {errors[0]}')
        if not frames:
            return
        with self._lock:
            self._last_rx = time.monotonic()
            self._peer = (addr[0], addr[1])
            self._stats['rx_frames'] += len(frames)
        for frame in frames:
            self._on_frame(frame)

    def _on_frame(self, frame: ap.Frame) -> None:
        kind = ap.classify(frame)
        if kind == 'ack':
            self._on_ack(frame)
            return
        with self._lock:
            ack = ap.encode_frame(ap.FR_ACK, frame.index, ap.ack_payload(frame.code, 0))
            if self._write(ack, self._peer, 'ack'):
                self._stats['acks_tx'] += 1
            for w in self._waiters:
                if w['frame'] is None and w['match'](frame):
                    w['frame'] = frame
                    self._acked.notify_all()
            self._on_echo(frame)
        try:
            self._dispatch(kind, frame)
        except Exception as e:
            self._log_throttled(f'callback {kind}', logging.ERROR, f'ai channel callback {kind}  {e!r}')

    def _on_echo(self, frame: ap.Frame) -> None:
        """Caller holds self._lock; a property reply that repeats the pending frame answers it as an ACK does."""
        p = self._pending
        echo = p.get('echo') if p is not None else None
        if echo is None or frame.code != ap.FR_CAMERA_PROPERTY or frame.subcmd != echo[0]:
            return
        if echo[1] is not None and (len(frame.payload) < 2 or frame.payload[1] != echo[1]):
            return
        if p.get('status'):
            # A frame the camera refused by ACK ends on the ACK path: a resend or the refusal.
            return
        if echo[2] is not None:
            try:
                got = ap.decode_property(frame.payload).get('value')
            except (ValueError, struct.error):
                return
            if got != echo[2]:
                # An ACK may still accept the frame; without one the call reports both values.
                self._echo_differs[p['index']] = (echo[2], got)
                return
        self._stats['acked'] += 1
        self._pending = None
        self._finish(p['index'], 0)

    def _on_ack(self, frame: ap.Frame) -> None:
        try:
            code, status = ap.decode_ack(frame.payload)
        except ap.FrameError:
            with self._lock:
                self._stats['rx_invalid'] += 1
            return
        with self._lock:
            self._stats['acks_rx'] += 1
            p = self._pending
            if p is None or frame.index != p['index'] or code != p['code']:
                return
            if status == 0:
                self._stats['acked'] += 1
                self._pending = None
                self._finish(p['index'], 0)
                if p['then']:
                    self._start_pending(p['then'])
                return
            p['status'] = status
            if p['errors'] >= self.error_resends:
                self.logger.warning(f'ai channel frame {p["index"]} code {p["code"]}  dropped, '
                                    f'status {status} after {p["errors"]} resends')
                self._drop_pending('dropped')
                return
            p['errors'] += 1
            p['sent'] = time.monotonic()
            self._stats['resends_error'] += 1
            self._write(p['data'])

    def _dispatch(self, kind: str, frame: ap.Frame) -> None:
        if kind == 'app_trace':
            self._emit_result(self._app_result(ap.decode_app_trace(frame.payload)))
        elif kind == 'uav_trace':
            self._emit_result(self._uav_result(ap.decode_uav_trace(frame.payload)))
        elif kind == 'targets':
            head, items, num = ap.decode_multi_target(frame.payload)
            with self._lock:
                if len(items) < num:
                    self._stats['targets_truncated'] += 1
                for t in items:
                    self._target_kinds[t['index']] = (t['type'], head['stream'])
            if self.on_targets is not None:
                self.on_targets([self._target(head, t) for t in items])
        elif kind == 'view_angle':
            if self.on_view_angle is not None:
                self.on_view_angle(float(ap.decode_view_angle(frame.payload)))
        elif kind == 'landing':
            if self.on_landing is not None:
                self.on_landing(self._landing_result(ap.decode_landing(frame.payload)))
        elif kind == 'ai_switch':
            with self._lock:
                self._stats['ai_status'] = ap.PROP_BYTE.unpack(frame.payload)[2]
        elif kind == 'camera_state':
            self._answer_state(ap.decode_state(frame.payload)[1])
        elif kind not in _QUIET_KINDS:
            with self._lock:
                self._stats['rx_unknown'] += 1

    def _answer_state(self, state: int) -> None:
        with self._lock:
            self._camera_state = state
            index = self._next_index
            self._next_index = (self._next_index + 1) & 0xFFFF
            # Untracked: a tracked frame would supersede the pending command, and the next report repeats it.
            if self._write(ap.encode_frame(ap.FR_DEBUG, index, ap.state_payload(ap.STATE_APP, ap.STATE_MAIN_VISIBLE)),
                           self._peer, 'app state'):
                self._stats['app_states_tx'] += 1

    def _emit_result(self, result: dict | None) -> None:
        if result is not None and self.on_track_result is not None:
            self.on_track_result(result)

    def _state(self, cmd: int) -> str | None:
        if cmd == ap.RESULT_TRACKING:
            return 'tracking'
        if cmd == ap.RESULT_LOST:
            return 'lost'
        with self._lock:
            self._stats['rx_unknown'] += 1
        return None

    @staticmethod
    def _box(box) -> dict:
        # Inbound coordinates are quantized to 720P whatever the stream resolution (AI protocol 4.2.2).
        x0, y0, x1, y1 = box
        return {'x0': x0 / ap.FRAME_W, 'y0': y0 / ap.FRAME_H, 'x1': x1 / ap.FRAME_W, 'y1': y1 / ap.FRAME_H}

    def _range(self, telemeter: int) -> float:
        # The field is reserved on the C12 series.
        if self.model.upper().startswith('C12') or telemeter == ap.TELEMETER_INVALID:
            return math.nan
        return telemeter / 10.0

    def _app_result(self, d: dict) -> dict | None:
        state = self._state(d['cmd'])
        if state is None:
            return None
        r = {'source': 'ai', 'format': 'app', 'state': state, 'stream': ap.STREAM_NAMES.get(d['stream'], ''),
             'confidence': d['quality'] / 100.0, **self._box(d['box'])}
        r['x'] = (r['x0'] + r['x1']) / 2
        r['y'] = (r['y0'] + r['y1']) / 2
        r['offset_yaw_deg'] = r['offset_pitch_deg'] = math.nan
        roll, pitch, yaw = d['gimbal']
        r.update(gimbal_roll_deg=roll / 100.0, gimbal_pitch_deg=pitch / 100.0, gimbal_yaw_deg=yaw / 100.0,
                 range_m=self._range(d['telemeter']), raw_box=d['raw_box'], stamp=time.monotonic())
        return r

    def _uav_result(self, d: dict) -> dict | None:
        state = self._state(d['cmd'])
        if state is None:
            return None
        x = d['center'][0] / ap.FRAME_W
        y = d['center'][1] / ap.FRAME_H
        sw, sh = d['sensor']
        hw = d['size'][0] / sw / 2 if sw else math.nan
        hh = d['size'][1] / sh / 2 if sh else math.nan
        roll, pitch, yaw = d['gimbal']
        return {'source': 'ai', 'format': 'uav', 'state': state, 'stream': ap.STREAM_NAMES.get(d['stream'], ''),
                'confidence': d['quality'] / 100.0, 'x': x, 'y': y,
                'x0': x - hw, 'y0': y - hh, 'x1': x + hw, 'y1': y + hh,
                'offset_yaw_deg': d['offset'][0] / 100.0, 'offset_pitch_deg': d['offset'][1] / 100.0,
                'gimbal_roll_deg': roll / 100.0, 'gimbal_pitch_deg': pitch / 100.0,
                'gimbal_yaw_deg': yaw / 100.0, 'range_m': self._range(d['telemeter']), 'raw_box': None,
                'stamp': time.monotonic()}

    @staticmethod
    def _landing_result(d: dict) -> dict:
        # Bit n of the mask marks area n + 1; a centre past 1280x720, 0xFFFF included, or an angle past 360 is no data.
        x, y = d['center']
        return {'source': 'ai', 'areas': [n + 1 for n in range(8) if d['mask'] >> n & 1],
                'x': x / ap.FRAME_W if x <= ap.FRAME_W else math.nan,
                'y': y / ap.FRAME_H if y <= ap.FRAME_H else math.nan,
                'offset_deg': tuple(float(a) if a <= ap.LANDING_ANGLE_MAX_DEG else math.nan for a in d['angles']),
                'stamp': time.monotonic()}

    def _target(self, head: dict, t: dict) -> dict:
        return {'index': t['index'], 'class': ap.TARGET_CLASSES.get(t['type'], str(t['type'])), 'type': t['type'],
                'confidence': t['quality'] / 100.0, 'stream': ap.STREAM_NAMES.get(head['stream'], ''),
                'dev_id': head['dev_id'], **self._box(t['box'])}
