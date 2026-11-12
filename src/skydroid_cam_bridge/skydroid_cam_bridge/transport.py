"""This module carries TOP frames over a socket: request and reply matching, retries and the unsolicited stream."""

import logging
import socket
import threading
import time
from collections import deque
from typing import Callable, Deque, Dict, List, Optional, Tuple

from skydroid_cam_bridge import top_protocol
from skydroid_cam_bridge.top_protocol import Frame

CONNECTED_WINDOW_S = 3.0
RX_BUFFER_MAX = 4096
RECONNECT_MIN_S = 0.2
RECONNECT_MAX_S = 2.0
UNREPLIED_MAX = 64


_BLANK = b'\r\n\t\0 '


class TransportError(Exception):
    """TOP link failure: socket closed, send failed, no reply or ERE."""


def _frame_end(data: bytes, start: int) -> int | None:
    """End of the TOP frame opening at start, or None when no length and checksum fit."""
    if len(data) - start < 6 or chr(data[start + 5]) not in '0123456789ABCDEFabcdef':
        return None
    n = int(chr(data[start + 5]), 16)
    for end in (start + top_protocol.FRAME_OVERHEAD + n, start + top_protocol.FRAME_OVERHEAD + 2 * n):
        if end <= len(data):
            try:
                top_protocol.parse(data[start:end])
                return end
            except top_protocol.ProtocolError:
                continue
    return None


def split_text(data: bytes) -> tuple[bytes, bytes]:
    """(text, top) of one received chunk: bytes outside whole TOP frames, and the frames with any partial tail."""
    # On TCP a text reply can share one read with TOP frames on either side of it.
    text, top, pos = bytearray(), bytearray(), 0
    while pos < len(data):
        start = top_protocol.find_header(data, pos)
        if start < 0:
            text += data[pos:]
            break
        text += data[pos:start]
        end = _frame_end(data, start)
        if end is None:
            nxt = top_protocol.find_header(data, start + 1)
            if nxt < 0:
                top += data[start:]
                break
            top += data[start:nxt]
            pos = nxt
            continue
        top += data[start:end]
        pos = end
    return bytes(text), bytes(top)


class Transport:

    def __init__(self, host: str, port: int = 5000, kind: str = 'udp', timeout: float = 0.5,
                 retries: int = 2, local_port: int = 0):
        if kind not in ('udp', 'tcp'):
            raise ValueError(f'transport kind {kind!r}, expected udp or tcp')
        self.host = host
        self.port = int(port)
        self.kind = kind
        self.timeout = float(timeout)
        self.retries = max(0, int(retries))
        self.local_port = int(local_port)
        self._log = logging.getLogger(__name__)
        self._sock: Optional[socket.socket] = None
        self._sock_lock = threading.Lock()
        self._request_lock = threading.Lock()
        self._pending_lock = threading.Lock()
        self._pending: Optional[Frame] = None
        self._pending_written = 0.0
        # Per device: (written, tag, deadline) of each frame whose reply or ERE may still come.
        self._unreplied: Dict[str, Deque[Tuple[float, str, float]]] = {}
        self._reply: Optional[Frame] = None
        self._reply_event = threading.Event()
        self._callbacks: List[Callable[[Frame], None]] = []
        self._running = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._buf = b''
        self._peer_ip: Optional[str] = None
        self._tx = 0
        self._rx = 0
        self._timeouts = 0
        self._errors = 0
        self._last_rx: Optional[float] = None
        self._tcp_up = False
        self._raw_reply: Optional[bytes] = None
        self._raw_event: Optional[threading.Event] = None
        self._raw_match: Optional[bytes] = None

    def start(self) -> None:
        if self._running.is_set():
            return
        self._running.set()
        if self.kind == 'udp':
            self._open_udp()
        else:
            self._open_tcp(log_failure=True)
        self._thread = threading.Thread(target=self._reader, name=f'top-{self.host}', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        self._close()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        self._thread = None

    def on_unsolicited(self, cb: Callable[[Frame], None]) -> None:
        self._callbacks.append(cb)

    @property
    def connected(self) -> bool:
        last = self._last_rx
        if last is None or time.monotonic() - last > CONNECTED_WINDOW_S:
            return False
        return self.kind == 'udp' or self._tcp_up

    @property
    def stats(self) -> dict:
        return {
            'tx': self._tx,
            'rx': self._rx,
            'timeouts': self._timeouts,
            'errors': self._errors,
            'last_rx_monotonic': self._last_rx,
        }

    def send(self, frame: Frame) -> None:
        with self._pending_lock:
            self._expect_reply(frame.dst, time.monotonic(), frame.tag, self.timeout)
        try:
            self._write(frame.encode())
        except TransportError:
            self._errors += 1
            raise

    def send_raw(self, payload: bytes) -> None:
        """Writes payload as is and waits on no reply."""
        self._write(bytes(payload))

    def request(self, frame: Frame, retries: Optional[int] = None, timeout: Optional[float] = None) -> Frame:
        """Writes frame and returns its reply; timeout replaces the link's reply wait for this request."""
        tries = self.retries if retries is None else max(0, int(retries))
        wait = self.timeout if timeout is None else float(timeout)
        with self._request_lock:
            with self._pending_lock:
                self._pending = frame
                self._reply = None
                self._reply_event.clear()
            try:
                for _ in range(tries + 1):
                    with self._pending_lock:
                        self._pending_written = time.monotonic()
                    self._write(frame.encode())
                    if self._reply_event.wait(wait):
                        reply = self._reply
                        if top_protocol.is_error_reply(reply):
                            self._errors += 1
                            raise TransportError(f'{frame.tag}  ERE from {self.host}')
                        return reply
                self._timeouts += 1
                raise TransportError(
                    f'{frame.tag}  no reply from {self.host}:{self.port} in '
                    f'{tries + 1} x {wait:.2f} s')
            finally:
                with self._pending_lock:
                    # A late ERE for an unanswered request must not fail the next one.
                    if not self._reply_event.is_set():
                        self._expect_reply(frame.dst, time.monotonic(), frame.tag, wait)
                    self._pending = None

    def request_raw(self, payload: bytes, timeout: Optional[float] = None, match: Optional[bytes] = None) -> bytes:
        """Writes payload as is and returns the first non-TOP reply; with match, the text from the last match on."""
        wait = self.timeout if timeout is None else float(timeout)
        with self._request_lock:
            event = threading.Event()
            with self._pending_lock:
                self._raw_reply = None
                self._raw_match = None if match is None else bytes(match)
                self._raw_event = event
            try:
                self._write(bytes(payload))
                if not event.wait(wait):
                    raise TransportError(f'{payload.strip().decode("ascii", "replace")}  no reply from '
                                         f'{self.host}:{self.port} in {wait:.2f} s')
                with self._pending_lock:
                    return self._raw_reply or b''
            finally:
                with self._pending_lock:
                    self._raw_event = None
                    self._raw_match = None

    def _take_raw(self, data: bytes) -> bytes:
        """Takes the text outside TOP frames as the raw reply; returns the TOP bytes."""
        text, frames = split_text(data)
        if not text.strip(_BLANK):
            return data
        with self._pending_lock:
            event = self._raw_event
            if event is None or event.is_set():
                return data
            match = self._raw_match
            at = 0 if match is None else text.rfind(match)
            # Text without the match answers an earlier request: the camera is heard and the reply is still due.
            if at >= 0:
                self._raw_reply = text[at:]
                event.set()
        self._last_rx = time.monotonic()
        return frames

    def _open_udp(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Port 0 with SO_REUSEADDR can draw a port another link holds; that socket then takes both links' replies.
        if self.local_port:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('', self.local_port))
        sock.settimeout(0.2)
        try:
            self._peer_ip = socket.gethostbyname(self.host)
        except OSError:
            self._peer_ip = self.host
        with self._sock_lock:
            self._sock = sock

    def _open_tcp(self, log_failure: bool) -> bool:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(max(self.timeout, 0.5))
        try:
            if self.local_port:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(('', self.local_port))
            sock.connect((self.host, self.port))
        except OSError as exc:
            sock.close()
            if log_failure:
                self._log.warning(f'tcp {self.host}:{self.port}  connect failed: {exc}')
            return False
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(0.2)
        with self._sock_lock:
            self._sock = sock
        self._buf = b''
        self._tcp_up = True
        self._log.info(f'tcp {self.host}:{self.port}  connected')
        return True

    def _close(self) -> None:
        with self._sock_lock:
            sock, self._sock = self._sock, None
        self._tcp_up = False
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def _write(self, data: bytes) -> None:
        with self._sock_lock:
            sock = self._sock
            if sock is None:
                raise TransportError(f'{self.kind} {self.host}:{self.port}  not open')
            try:
                if self.kind == 'udp':
                    sock.sendto(data, (self.host, self.port))
                else:
                    sock.sendall(data)
            except OSError as exc:
                raise TransportError(f'{self.kind} {self.host}:{self.port}  send failed: {exc}')
        self._tx += 1

    def _reader(self) -> None:
        backoff = RECONNECT_MIN_S
        while self._running.is_set():
            sock = self._sock
            if sock is None:
                if self.kind == 'udp' or not self._running.is_set():
                    break
                if not self._open_tcp(log_failure=False):
                    time.sleep(backoff)
                    backoff = min(backoff * 2, RECONNECT_MAX_S)
                continue
            try:
                if self.kind == 'udp':
                    data, addr = sock.recvfrom(2048)
                    # The camera may reply from a source port other than the one written to.
                    if addr[0] != self._peer_ip:
                        continue
                else:
                    data = sock.recv(2048)
                    if not data:
                        raise ConnectionResetError('peer closed')
            except socket.timeout:
                continue
            except OSError as exc:
                if not self._running.is_set():
                    break
                if self.kind == 'tcp':
                    self._log.warning(f'tcp {self.host}:{self.port}  lost: {exc}')
                    self._close()
                    # A peer that accepts and closes at once would otherwise reconnect in a busy loop.
                    time.sleep(backoff)
                    backoff = min(backoff * 2, RECONNECT_MAX_S)
                    continue
                time.sleep(0.05)
                continue
            backoff = RECONNECT_MIN_S
            if self._raw_event is not None:
                data, self._buf = self._take_raw(self._buf + data), b''
                if not data:
                    continue
            self._feed(data)

    def _feed(self, data: bytes) -> None:
        self._buf += data
        frames, self._buf = top_protocol.parse_stream(self._buf)
        if len(self._buf) > RX_BUFFER_MAX:
            self._buf = b''
        for f in frames:
            self._rx += 1
            self._last_rx = time.monotonic()
            if not self._match(f):
                self._dispatch(f)

    def _expect_reply(self, dst: str, written: float, tag: str, wait: float) -> None:
        q = self._unreplied.get(dst)
        if q is None:
            q = self._unreplied[dst] = deque(maxlen=UNREPLIED_MAX)
        q.append((written, tag, written + wait))

    def _unreplied_for(self, f: Frame, now: float) -> Deque[Tuple[float, str, float]]:
        device = f.dst if f.src == top_protocol.HOST else f.src
        q = self._unreplied.get(device)
        if q is None:
            return deque()
        if any(deadline <= now for _, _, deadline in q):
            kept = [e for e in q if e[2] > now]
            q.clear()
            q.extend(kept)
        return q

    def _match(self, f: Frame) -> bool:
        now = time.monotonic()
        with self._pending_lock:
            q = self._unreplied_for(f, now)
            p = self._pending
            if top_protocol.is_error_reply(f):
                return self._match_error(f, p, q)
            for i, (_, tag, _) in enumerate(q):
                if tag == f.tag:
                    del q[i]
                    break
            if p is None or self._reply_event.is_set():
                return False
            if f.tag != p.tag or f.rw != p.rw:
                return False
            # Firmware replies with src/dst either swapped or in request order.
            if (f.src, f.dst) not in ((p.dst, p.src), (p.src, p.dst)):
                return False
            self._reply = f
            self._reply_event.set()
            return True

    def _match_error(self, f: Frame, p: Optional[Frame], q: Deque[Tuple[float, str, float]]) -> bool:
        """Takes an ERE as the pending reply, or drops it as the answer to an earlier frame."""
        # ERE has no tag: it answers the oldest unanswered frame written before the pending one.
        if q and (p is None or q[0][0] < self._pending_written):
            _, tag, _ = q.popleft()
            self._errors += 1
            self._log.debug(f'ERE from {f.src}  dropped, answers {tag}')
            return True
        if p is None or self._reply_event.is_set() or p.dst not in (f.src, f.dst):
            return False
        self._reply = f
        self._reply_event.set()
        return True

    def _dispatch(self, f: Frame) -> None:
        for cb in list(self._callbacks):
            try:
                cb(f)
            except Exception as exc:
                self._log.error(f'unsolicited {f.tag}  callback raised {exc!r}')
