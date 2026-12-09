"""Console script skydroid_webui serves the web UI of the bridge in its own process, over the control socket."""

from __future__ import annotations

import argparse
import html
import json
import logging
import math
import os
import re
import select
import signal
import socket
import ssl
import stat
import subprocess
import sys
import threading
import time
import urllib.parse
from typing import Callable, Iterator, NamedTuple, Optional

import yaml

from .control_plane import (CALL_TIMEOUT_S, SUN_PATH_MAX, ControlPlaneClient, ControlPlaneError, _peer_uid,
                            control_plane_config, owner_allowed, peer_allowed, resolve_socket_path)

DEFAULT_PORT = 8781
DEFAULT_BIND = '0.0.0.0'
DEFAULT_TLS_PORT = 8782
TLS_CERT_FILE = 'webui.crt'
TLS_KEY_FILE = 'webui.key'
# A client that opens the https port and never finishes the handshake occupies one request thread for this long.
TLS_HANDSHAKE_S = 10.0
# Hosts a browser treats as secure over plain http: the folder picker works there without https.
LOCAL_HOSTS = ('localhost', '127.0.0.1', '::1')
DEFAULT_MJPEG_FPS = 10.0
DEFAULT_MJPEG_QUALITY = 70
FRAME_WAIT_S = 1.0
FRAME_STALL_S = 5.0
STATUS_PROBE_S = 2.0
# A browser that loses its stream for a moment must find the server still up; the page reconnects within seconds.
DEFAULT_IDLE_TIMEOUT_S = 60.0
IDLE_ENV = 'SKYDROID_WEBUI_IDLE_S'
MJPEG_FPS_MAX = 30.0
FLEET_BLOCKS = ('skydroid_cam_bridge', '/skydroid_cam_bridge', '/**')
IDLE_POLL_S = 1.0
SD_LISTEN_FDS_START = 3
EXIT_NO_SOCKET = 2
EXIT_PORT = 1
CONFIG_ENV = 'SKYDROID_CONFIG_DIR'
NODE_FILE = 'node.yaml'
# Above StartLimitIntervalSec / StartLimitBurst of the unit (30 s / 10): no request rate reaches the start limit.
BRIDGE_DOWN_LIFE_S = 5.0
BRIDGE_DOWN_READ_S = 1.0

GST_LAUNCH = 'gst-launch-1.0'
GST_INSPECT = 'gst-inspect-1.0'
HARDWARE_ELEMENTS = ('nvv4l2decoder', 'nvvidconv', 'nvjpegenc')
DECODER_BOUNDARY = 'skydroidframe'
RTSP_TRANSPORTS = ('tcp', 'udp', 'auto')
RTSP_TCP_TIMEOUT_US = 5_000_000
# gst-launch parses its arguments as one pipeline: whitespace or '!' in a URL would add elements.
RTSP_URL_RE = re.compile(r'rtsp://[^\s!"\'\\,;]+')
RELAY_URL_RE = re.compile(r'rtsp://127\.0\.0\.1:([1-9][0-9]{0,4})/([A-Za-z0-9_]+)/([A-Za-z0-9_]+)')
RELAY_ENCODINGS = ('h264', 'h265')
FIRST_FRAME_S = 8.0
# A failed open answers the page's follow-up reason request without a second camera session.
RETRY_HOLD_S = 2.0
ADDRESS_POLL_S = 1.0
RESTART_S = 1.0
STOP_GRACE_S = 2.0
INSPECT_TIMEOUT_S = 10.0
WAY_OUT = 'Check the camera power and IP address.'
GRAB_FPS = 5.0
GRAB_QUALITY = 95
GRAB_TIMEOUT_S = 4.0
PREVIEW_SOCKET_SUFFIX = '.preview.sock'
PREVIEW_SOCKET_MODE = 0o600
# The bridge waits this long past its frame bound for the answer, then opens its own camera session.
PREVIEW_ANSWER_SLACK_S = 1.0
PREVIEW_REQUEST_MAX_BYTES = 4096
PREVIEW_ACCEPT_TICK_S = 0.5
# Preview rungs, highest first: divisor of the stream width and height, JPEG quality cap.
PREVIEW_RUNGS = {'full': (1, 100), 'half': (2, 55), 'quarter': (4, 45), 'eighth': (8, 35)}

log = logging.getLogger('skydroid_webui')


class FrameUnavailable(Exception):
    pass


def absent_line() -> str:
    return 'bridge  not running. Start skydroid_bridge.service.'


STATUS_FAILED = 'bridge  status failed. Check the bridge log.'


def _client_line(e: Exception) -> str:
    text = str(e)
    # Local client errors already name the socket, the op or the bridge; a remote error carries only the bridge message.
    return text if isinstance(e, ControlPlaneError) and text.startswith(('control ', 'bridge  ')) else ''


def status_failure_line(e: Exception) -> str:
    """Journal line of a failed status probe."""
    return _client_line(e) or f'control plane  status refused - {type(e).__name__}: {e}. Check skydroid_bridge.service.'


def status_refusal(e: Exception) -> str:
    """Page line of a failed status probe: the client's own line, else one plain line."""
    return _client_line(e) or STATUS_FAILED


class PreviewSpec(NamedTuple):
    """What one preview decoder opens: the bridge's relay of the stream, else the camera's RTSP URL.

    width and height are the stream size the profile registers, 0 when it registers none.
    """
    url: str
    transport: str = 'tcp'
    latency_ms: int = 0
    encoding: str = ''
    relay: bool = False
    width: int = 0
    height: int = 0


def way_out(spec: PreviewSpec, label: str) -> str:
    if spec.relay:
        m = RELAY_URL_RE.fullmatch(spec.url)
        label = label or (f'{m.group(2)}/{m.group(3)}' if m else '')
        return f'Check run_logs/video/{label.replace("/", "_")}/.'
    return WAY_OUT


def failure_text(spec: PreviewSpec, reason: str) -> str:
    """What a failed preview shows: the reason after the camera URL; the loopback relay URL only reaches the log."""
    return reason if spec.relay else f'{spec.url}  {reason}'


def relay_spec(handle, stream: str) -> Optional[PreviewSpec]:
    """The bridge's relay of a camera stream on this host, None while the relay server does not serve it."""
    video = getattr(handle, 'video', None)
    try:
        relays = video.preview_relays() if video is not None else None
    except Exception:
        return None
    entry = relays.get(stream) if isinstance(relays, dict) else None
    if not isinstance(entry, dict):
        return None
    url, encoding = str(entry.get('url') or ''), str(entry.get('encoding') or '').lower()
    m = RELAY_URL_RE.fullmatch(url)
    if m is None or int(m.group(1)) > 65535 or encoding not in RELAY_ENCODINGS:
        return None
    return PreviewSpec(url, 'tcp', 0, encoding, True)


def _video_key(cfg: dict, key: str, default):
    video = cfg.get('video')
    if isinstance(video, dict) and key in video:
        return video[key]
    return cfg.get(f'video.{key}', default)


def _stream_size(entry: dict) -> dict:
    """width and height of a profile stream entry; 0 for a value that is not a positive integer."""
    size = {}
    for key in ('width', 'height'):
        value = entry.get(key)
        size[key] = value if isinstance(value, int) and not isinstance(value, bool) and value > 0 else 0
    return size


def stream_spec(handle, stream: str) -> PreviewSpec:
    """The bridge's relay of a camera stream, else the camera RTSP URL at its current address while it is down."""
    profile = getattr(handle, 'profile', None)
    model = getattr(profile, 'model', '') or '?'
    entry = (getattr(profile, 'streams', None) or {}).get(stream)
    if not isinstance(entry, dict) or not entry.get('url'):
        raise FrameUnavailable(f'stream {stream} absent on {model}')
    size = _stream_size(entry)
    relay = relay_spec(handle, stream)
    if relay is not None:
        return relay._replace(**size)
    cfg = getattr(handle, 'cfg', None) or {}
    try:
        ip = getattr(getattr(handle, 'camera', None), 'ip', None)
    except Exception:
        ip = None
    ip = str(ip or cfg.get('ip') or getattr(profile, 'default_ip', '') or '')
    if not ip:
        raise FrameUnavailable('camera IP address  unset. Set it on the Configuration page.')
    url = str(entry['url']).replace('{ip}', ip)
    if not RTSP_URL_RE.fullmatch(url):
        raise FrameUnavailable(f'{url!r}  not an rtsp:// URL. Correct the camera IP address.')
    transport = str(_video_key(cfg, 'rtsp_transport', 'tcp')).lower()
    if transport not in RTSP_TRANSPORTS:
        transport = 'tcp'
    try:
        latency = max(0, int(_video_key(cfg, 'latency_ms', 0)))
    except (TypeError, ValueError):
        latency = 0
    return PreviewSpec(url, transport, latency, **size)


def preview_socket_path(control_path: str) -> str:
    """The socket the web UI serves preview frames on, beside the bridge control socket at control_path."""
    path = str(control_path)
    return (path[:-len('.sock')] if path.endswith('.sock') else path) + PREVIEW_SOCKET_SUFFIX


def preview_frame(path: str, name: str, stream: str, timeout_s: float = GRAB_TIMEOUT_S) -> Optional[bytes]:
    """The next JPEG of the web UI's running preview decoder of the stream; None when no web UI decodes it.

    FrameUnavailable when the decoder runs and gives no frame within its bound.
    """
    if not path or not owner_allowed(path):
        return None
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(float(timeout_s) + PREVIEW_ANSWER_SLACK_S)
    reader = None
    try:
        sock.connect(path)
        sock.sendall(json.dumps({'camera': name, 'stream': stream, 'timeout_s': float(timeout_s)}).encode() + b'\n')
        reader = sock.makefile('rb')
        head = json.loads(reader.readline(PREVIEW_REQUEST_MAX_BYTES) or b'null')
        if not isinstance(head, dict):
            return None
        size = head.get('bytes')
        if head.get('ok') and isinstance(size, int) and not isinstance(size, bool) and size > 0:
            body = reader.read(size)
            return body if len(body) == size else None
        if head.get('running') and not head.get('ok'):
            raise FrameUnavailable(str(head.get('message') or f'preview {name}/{stream}  no frame'))
        return None
    except (OSError, ValueError):
        return None
    finally:
        if reader is not None:
            reader.close()
        sock.close()


def client_resolver(client) -> Callable[[str, str], PreviewSpec]:
    """PreviewSpec of a camera stream read over the control socket; follows the camera's address in the bridge."""
    def resolve(name: str, stream: str) -> PreviewSpec:
        handle = client.cameras.get(name)
        if handle is None:
            raise FrameUnavailable(f'camera {name} absent from the bridge')
        return stream_spec(handle, stream)
    return resolve


def rung_size(spec: PreviewSpec, rung: str) -> tuple:
    """(width, height) of the rung's frames, even, at the registered aspect ratio; (0, 0) keeps the decoded size."""
    divisor = PREVIEW_RUNGS[rung][0]
    if divisor == 1 or spec.width <= 0 or spec.height <= 0:
        return 0, 0
    width = spec.width // divisor // 2 * 2
    return width, round(spec.height * width / spec.width / 2) * 2


def decoder_command(spec: PreviewSpec, fps: float, quality: int, hardware: bool, rung: str = 'full') -> list:
    """gst-launch argv: the relay or the camera RTSP, decoded, as multipart JPEG on stdout at the rung's size."""
    src = ['rtspsrc', f'location={spec.url}', f'latency={int(spec.latency_ms)}', 'drop-on-latency=true',
           f'tcp-timeout={RTSP_TCP_TIMEOUT_US}']
    if spec.transport in ('tcp', 'udp'):
        src.append(f'protocols={spec.transport}')
    # A fixed output rate without repeats: drop-only aborts on a stream that carries no frame rate.
    cap = max(1, math.ceil(fps))
    rate = f'framerate={cap}/1'
    videorate = ['videorate', f'max-duplication-time={1_000_000_000 // cap}']
    quality = min(int(quality), PREVIEW_RUNGS[rung][1])
    width, height = rung_size(spec, rung)
    size = f',width={width},height={height}' if width else ''
    if hardware:
        decode = ['parsebin', '!', 'nvv4l2decoder', '!', 'nvvidconv', '!',
                  f'video/x-raw(memory:NVMM),format=I420{size}', '!', *videorate, '!',
                  f'video/x-raw(memory:NVMM),{rate}', '!', 'nvjpegenc', f'quality={quality}']
    else:
        scale = ['!', 'videoscale', '!', f'video/x-raw{size}'] if width else []
        decode = ['decodebin', '!', 'videoconvert', '!', *videorate, '!', f'video/x-raw,{rate}', *scale,
                  '!', 'jpegenc', f'quality={quality}']
    return [GST_LAUNCH, '-q', *src, '!', *decode, '!', 'multipartmux', f'boundary={DECODER_BOUNDARY}',
            '!', 'fdsink', 'fd=1']


def hardware_decoding(inspect: str = GST_INSPECT) -> bool:
    """True when the Jetson decoder, converter and JPEG encoder elements are installed."""
    for name in HARDWARE_ELEMENTS:
        try:
            # --exists alone also requires the GStreamer core version, which the Jetson plugins do not carry.
            done = subprocess.run([inspect, '--exists', '--atleast-version=0.0.0', name], stdin=subprocess.DEVNULL,
                                  stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL, timeout=INSPECT_TIMEOUT_S)
        except (OSError, subprocess.TimeoutExpired):
            return False
        if done.returncode != 0:
            return False
    return True


def read_parts(stream, boundary: str = DECODER_BOUNDARY) -> Iterator[bytes]:
    """Bodies of a multipart stream, each read by its Content-Length; ends at EOF or at a truncated part."""
    mark = f'--{boundary}'.encode()
    while True:
        line = stream.readline()
        if not line:
            return
        if line.strip() != mark:
            continue
        length = None
        while True:
            header = stream.readline()
            if not header:
                return
            header = header.strip()
            if not header:
                break
            key, _, value = header.partition(b':')
            if key.strip().lower() == b'content-length':
                try:
                    length = int(value.strip())
                except ValueError:
                    length = None
        if length is None or length < 0:
            continue
        body = stream.read(length)
        if len(body) < length:
            return
        yield body


def error_reason(lines: list) -> str:
    """The first gst-launch ERROR line without its element path, or ''."""
    for line in lines:
        if not line.startswith('ERROR: '):
            continue
        text = line[len('ERROR: '):]
        if text.startswith('from element '):
            text = text.split(': ', 1)[-1]
        return text.strip().rstrip('.')
    return ''


def _popen(cmd: list):
    return subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            close_fds=True)


def _kill_if_running(proc) -> None:
    if proc.poll() is None:
        try:
            proc.kill()
        except OSError:
            pass


def _interrupt(proc, grace_s: float = STOP_GRACE_S) -> None:
    """SIGINT once, then SIGKILL after grace_s; SIGINT lets gst-launch send the RTSP TEARDOWN to the camera."""
    if proc is None or proc.poll() is not None or getattr(proc, 'interrupted', False):
        return
    proc.interrupted = True
    try:
        proc.send_signal(signal.SIGINT)
    except OSError:
        return
    timer = threading.Timer(grace_s, _kill_if_running, (proc,))
    timer.daemon = True
    timer.start()


def _collect_errors(pipe, out: list) -> None:
    try:
        for raw in iter(pipe.readline, b''):
            line = raw.decode('utf-8', 'replace').rstrip()
            if line.startswith('ERROR: ') and len(out) < 8:
                out.append(line)
    except (OSError, ValueError):
        pass


def _reap(proc, grace_s: float, drain: Optional[threading.Thread] = None) -> None:
    try:
        proc.wait(grace_s + 1.0)
    except subprocess.TimeoutExpired:
        _kill_if_running(proc)
        proc.wait()
    if drain is not None:
        # A pipe closed under the error reader loses the error lines it has not read yet.
        drain.join(grace_s)
    for pipe in (proc.stdout, proc.stderr):
        try:
            pipe.close()
        except (OSError, AttributeError):
            pass


def grab_frame(spec: PreviewSpec, hardware: bool, timeout_s: float = GRAB_TIMEOUT_S, quality: int = GRAB_QUALITY,
               launch: Optional[Callable] = None, grace_s: float = STOP_GRACE_S) -> bytes:
    """One JPEG of the stream at its decoded size from a decoder of its own; FrameUnavailable with the reason."""
    cmd = decoder_command(spec, GRAB_FPS, quality, hardware)
    try:
        proc = (launch or _popen)(cmd)
    except OSError as e:
        raise FrameUnavailable(f'{cmd[0]} {e.strerror or e}. Install gstreamer1.0-tools.') from None
    frames: list = []
    errors: list = []
    drain = threading.Thread(target=_collect_errors, args=(proc.stderr, errors), daemon=True)
    drain.start()

    def first() -> None:
        try:
            for jpeg in read_parts(proc.stdout):
                frames.append(jpeg)
                return
        except (OSError, ValueError):
            pass

    reader = threading.Thread(target=first, daemon=True)
    reader.start()
    reader.join(timeout_s)
    waited = reader.is_alive()
    _interrupt(proc, grace_s)
    if frames:
        threading.Thread(target=_reap, args=(proc, grace_s, drain), daemon=True).start()
        return frames[0]
    _reap(proc, grace_s, drain)
    reason = error_reason(errors) or (f'no frame within {timeout_s:g} s' if waited
                                      else f'decoder exit {proc.returncode}')
    raise FrameUnavailable(failure_text(spec, f'{reason}. {way_out(spec, "")}'))


class FrameIterator:
    """Iterator of new JPEG frames of one feed; ``close()`` releases the feed once, started or not."""

    def __init__(self, source: 'PreviewSource', key: tuple, feed: '_Decoder', wait_s: float, stall_s: float):
        self._source = source
        self._key = key
        self._feed = feed
        self._wait_s = wait_s
        self._stall_s = stall_s
        self._seen = 0
        self._last_new = time.monotonic()
        self._closed = False
        self._lock = threading.Lock()

    def __iter__(self):
        return self

    def __next__(self) -> Optional[bytes]:
        if self._closed:
            raise StopIteration
        feed = self._feed
        with feed.cond:
            feed.cond.wait_for(lambda: feed.seq > self._seen or self._closed, timeout=self._wait_s)
            if self._closed:
                raise StopIteration
            if feed.seq > self._seen:
                self._seen = feed.seq
                self._last_new = time.monotonic()
                return feed.jpeg
        if time.monotonic() - self._last_new > self._stall_s:
            self.close()
            raise StopIteration
        # None lets the MJPEG loop check for shutdown while the stream is quiet.
        return None

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        with self._feed.cond:
            self._feed.cond.notify_all()
        self._source.release(self._key)


class _Decoder:
    """One gst-launch process decoding a camera stream and its latest JPEG, restarted while previews read it."""

    def __init__(self, source: 'PreviewSource', key: tuple, spec: PreviewSpec):
        self.cond = threading.Condition()
        self.jpeg: Optional[bytes] = None
        self.seq = 0
        self.last_t = -math.inf
        self.readers = 0
        self.source = source
        self.key = key
        self.label = f'{key[0]}/{key[1]}'
        self.rung = key[2]
        self.spec = spec
        self.error = ''
        self.exits = 0
        self.stopping = threading.Event()
        self._proc = None
        self._thread = threading.Thread(target=self._run, name=f'preview-{self.label}-{self.rung}', daemon=True)

    def start(self) -> None:
        self._thread.start()

    def join(self, timeout: float) -> None:
        self._thread.join(timeout)

    def push(self, jpeg: bytes) -> None:
        with self.cond:
            self.jpeg = jpeg
            self.seq += 1
            self.last_t = time.monotonic()
            self.cond.notify_all()

    def retarget(self, spec: PreviewSpec) -> bool:
        """Restarts the decoder on spec when it differs from the running one."""
        with self.cond:
            if spec == self.spec:
                return False
            old, self.spec = self.spec, spec
            proc = self._proc
        self.source.log.info(f'preview  {self.label}  {spec.url}, was {old.url}')
        _interrupt(proc, self.source.grace_s)
        return True

    def stop(self) -> None:
        self.stopping.set()
        with self.cond:
            proc = self._proc
            self.cond.notify_all()
        _interrupt(proc, self.source.grace_s)

    def _launch(self, spec: PreviewSpec) -> tuple:
        """(process, '') or (None, refusal)."""
        cmd = decoder_command(spec, self.source.fps, self.source.quality, self.source.hardware(), self.rung)
        try:
            return self.source.launch(cmd), ''
        except OSError as e:
            return None, f'{cmd[0]} {e.strerror or e}. Install gstreamer1.0-tools.'

    def _decode(self, proc, spec: PreviewSpec) -> str:
        """Pushes every frame of proc until it ends; the refusal it ended with."""
        errors: list = []
        drain = threading.Thread(target=_collect_errors, args=(proc.stderr, errors), daemon=True)
        drain.start()
        try:
            for jpeg in read_parts(proc.stdout):
                self.push(jpeg)
                if self.stopping.is_set():
                    break
        except (OSError, ValueError):
            pass
        _interrupt(proc, self.source.grace_s)
        _reap(proc, self.source.grace_s, drain)
        reason = error_reason(errors) or f'decoder exit {proc.returncode}'
        return f'{reason}. {way_out(spec, self.label)}'

    def _run(self) -> None:
        warned = None
        while not self.stopping.is_set():
            with self.cond:
                spec = self.spec
            proc, refusal = self._launch(spec)
            if proc is not None:
                with self.cond:
                    self._proc = proc
                if self.stopping.is_set() or spec != self.spec:
                    _interrupt(proc, self.source.grace_s)
                refusal = self._decode(proc, spec)
            with self.cond:
                self._proc = None
                if spec != self.spec:
                    continue
                self.error = refusal
                self.exits += 1
                self.cond.notify_all()
            if self.stopping.is_set():
                return
            if (spec.url, refusal) != warned:
                warned = (spec.url, refusal)
                self.source.log.warning(f'preview  {self.label}  {spec.url}  {refusal}')
            self.stopping.wait(self.source.restart_s)


def _no_frame(feed: _Decoder, exits: int, wait_s: float) -> str:
    """The refusal of a preview without a new frame: the decoder exit reason after an exit, else the wait."""
    reason = feed.error if feed.exits > exits else (f'no frame within {float(wait_s):g} s. '
                                                    f'{way_out(feed.spec, feed.label)}')
    return failure_text(feed.spec, reason)


class PreviewSource:
    """One decoder per camera stream and rung on its relay or RTSP URL, started by the first preview of the rung,
    stopped after its last."""

    def __init__(self, resolve: Optional[Callable[[str, str], PreviewSpec]] = None, fps: float = DEFAULT_MJPEG_FPS,
                 quality: int = DEFAULT_MJPEG_QUALITY, launch: Optional[Callable] = None,
                 hardware: Optional[Callable[[], bool]] = None, first_frame_s: float = FIRST_FRAME_S,
                 frame_wait_s: float = FRAME_WAIT_S, stall_s: float = FRAME_STALL_S, poll_s: float = ADDRESS_POLL_S,
                 restart_s: float = RESTART_S, hold_s: float = RETRY_HOLD_S, grace_s: float = STOP_GRACE_S,
                 logger=None):
        self.resolve = resolve
        self.fps = fps
        self.quality = quality
        self.launch = launch or _popen
        self._hardware_probe = hardware or hardware_decoding
        self._hardware: Optional[bool] = None
        self.first_frame_s = first_frame_s
        self.frame_wait_s = frame_wait_s
        self.stall_s = stall_s
        self.poll_s = poll_s
        self.restart_s = restart_s
        self.hold_s = hold_s
        self.grace_s = grace_s
        self.log = logger or log
        self._feeds: dict = {}
        self._held: dict = {}
        self._lock = threading.Lock()
        self._probe_lock = threading.Lock()
        self._closed = threading.Event()
        self._watcher: Optional[threading.Thread] = None
        self._frame_server: Optional['FrameServer'] = None

    def hardware(self) -> bool:
        with self._probe_lock:
            if self._hardware is None:
                self._hardware = bool(self._hardware_probe())
                self.log.info('preview  decoder hardware' if self._hardware else
                              f'preview  decoder software, {" ".join(HARDWARE_ELEMENTS)} absent')
            return self._hardware

    def _spec(self, name: str, stream: str) -> PreviewSpec:
        if self.resolve is None:
            raise FrameUnavailable('preview  not ready. Reload the page.')
        return self.resolve(name, stream)

    def frames(self, name: str, stream: str, rung: str = 'full') -> FrameIterator:
        """Iterator of the stream's JPEG frames at the rung once the first one decodes; FrameUnavailable with the
        reason. A stream without a registered size decodes at its own size on every rung."""
        if self._closed.is_set():
            raise FrameUnavailable('preview stopped')
        spec = self._spec(name, stream)
        if rung not in PREVIEW_RUNGS or spec.width <= 0 or spec.height <= 0:
            rung = 'full'
        key = (name, stream, rung)
        now = time.monotonic()
        with self._lock:
            feed = self._feeds.get(key)
            held = self._held.get(key)
            if feed is None and held is not None and held[0] == spec.url and now < held[2]:
                raise FrameUnavailable(held[1])
            if feed is None:
                feed = _Decoder(self, key, spec)
                self._feeds[key] = feed
                feed.start()
                self.log.debug(f'preview  {feed.label}  {spec.url} opened')
                if self._watcher is None:
                    self._watcher = threading.Thread(target=self._watch, name='preview-address', daemon=True)
                    self._watcher.start()
            feed.readers += 1
        it = FrameIterator(self, key, feed, self.frame_wait_s, self.stall_s)
        with feed.cond:
            seq, exits = feed.seq, feed.exits
            live = seq > 0 and now - feed.last_t < self.stall_s
            if not live:
                feed.cond.wait_for(lambda: feed.seq > seq or feed.exits > exits or feed.stopping.is_set(),
                                   timeout=self.first_frame_s)
                live = feed.seq > seq
            url = feed.spec.url
            message = _no_frame(feed, exits, self.first_frame_s)
        if live:
            return it
        it.close()
        with self._lock:
            self._held[key] = (url, message, time.monotonic() + self.hold_s)
        raise FrameUnavailable(message)

    def release(self, key: tuple) -> None:
        with self._lock:
            feed = self._feeds.get(key)
            if feed is None:
                return
            feed.readers -= 1
            if feed.readers > 0:
                return
            del self._feeds[key]
        feed.stop()
        self.log.debug(f'preview  {feed.label}  closed')

    def decoded_size(self, name: str, stream: str) -> Optional[tuple]:
        """(width, height) of the last frame of the stream's running full rung decoder; None without one."""
        from .calibration import jpeg_size
        with self._lock:
            feed = self._feeds.get((name, stream, 'full'))
        if feed is None:
            return None
        with feed.cond:
            jpeg = feed.jpeg
        return jpeg_size(jpeg) if jpeg is not None else None

    def frame(self, name: str, stream: str, timeout_s: float = GRAB_TIMEOUT_S) -> Optional[bytes]:
        """The next JPEG the running full rung decoder of the stream decodes; FrameUnavailable when none comes in
        timeout_s.

        None when no preview decodes the stream at the full rung, or when its frame interval is longer than timeout_s.
        """
        with self._lock:
            feed = self._feeds.get((name, stream, 'full'))
        if feed is None or not self.fps > 0 or 1.0 / self.fps > timeout_s:
            return None
        with feed.cond:
            seq, exits = feed.seq, feed.exits
            feed.cond.wait_for(lambda: feed.seq > seq or feed.stopping.is_set(), timeout=float(timeout_s))
            if feed.seq > seq:
                return feed.jpeg
            if feed.stopping.is_set():
                return None
            message = _no_frame(feed, exits, timeout_s)
        raise FrameUnavailable(message)

    def serve_frames(self, path: str) -> Optional['FrameServer']:
        """Starts the frame socket at path for the bridge's host photos; None with one warning when it cannot."""
        if self._frame_server is not None:
            return self._frame_server
        try:
            self._frame_server = FrameServer(self, path, self.log).start()
        except OSError as e:
            self.log.warning(f'preview frames  {path} {e.strerror or e}. Photos to system storage open a camera '
                             f'session of their own.')
            return None
        return self._frame_server

    def _watch(self) -> None:
        while not self._closed.wait(self.poll_s):
            with self._lock:
                feeds = list(self._feeds.values())
            for feed in feeds:
                try:
                    spec = self._spec(*feed.key[:2])
                except Exception:
                    continue
                feed.retarget(spec)

    def close(self) -> None:
        self._closed.set()
        server, self._frame_server = self._frame_server, None
        if server is not None:
            server.close()
        with self._lock:
            feeds, self._feeds = list(self._feeds.values()), {}
        for feed in feeds:
            feed.stop()
        for feed in feeds:
            feed.join(self.grace_s + 2.0)


class FrameServer:
    """Answers the bridge's photo requests with a frame of a running preview decoder, on a socket of mode 0600.

    One JSON line {camera, stream, timeout_s} in; one JSON line {ok, bytes} and the JPEG, or {ok, running, message}
    out; running false means no preview decodes the stream.
    """

    def __init__(self, source: PreviewSource, path: str, logger=None):
        self.source = source
        self.path = str(path)
        self.log = logger or log
        self._sock: Optional[socket.socket] = None
        self._inode = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> 'FrameServer':
        if len(os.fsencode(self.path)) > SUN_PATH_MAX:
            raise OSError(f'over {SUN_PATH_MAX} bytes')
        self._claim()
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.bind(self.path)
            os.chmod(self.path, PREVIEW_SOCKET_MODE)
            sock.listen(8)
        except OSError:
            sock.close()
            raise
        sock.settimeout(PREVIEW_ACCEPT_TICK_S)
        self._inode = os.stat(self.path).st_ino
        self._sock = sock
        self._thread = threading.Thread(target=self._accept_loop, name='preview-frames', daemon=True)
        self._thread.start()
        return self

    def _claim(self) -> None:
        """Removes a socket a stopped web UI left at path; OSError when another process uses it."""
        try:
            st = os.lstat(self.path)
        except FileNotFoundError:
            return
        if not stat.S_ISSOCK(st.st_mode):
            raise OSError('exists and is not a socket')
        if st.st_uid != os.getuid():
            raise OSError(f'owned by uid {st.st_uid}')
        probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        probe.settimeout(PREVIEW_ACCEPT_TICK_S)
        try:
            probe.connect(self.path)
        except (ConnectionRefusedError, FileNotFoundError, socket.timeout):
            os.unlink(self.path)
            return
        finally:
            probe.close()
        raise OSError('in use by another web UI')

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            sock = self._sock
            if sock is None:
                return
            try:
                conn, _ = sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            threading.Thread(target=self._serve, args=(conn,), name='preview-frame', daemon=True).start()

    def _serve(self, conn: socket.socket) -> None:
        try:
            if not peer_allowed(_peer_uid(conn), os.getuid()):
                return
            conn.settimeout(PREVIEW_ANSWER_SLACK_S)
            line = b''
            while b'\n' not in line and len(line) < PREVIEW_REQUEST_MAX_BYTES:
                chunk = conn.recv(PREVIEW_REQUEST_MAX_BYTES)
                if not chunk:
                    break
                line += chunk
            conn.sendall(self.answer(line.split(b'\n', 1)[0]))
        except OSError:
            pass
        finally:
            conn.close()

    def answer(self, line: bytes) -> bytes:
        """The reply bytes of one request line."""
        try:
            req = json.loads(line or b'null')
        except ValueError:
            req = None
        if not (isinstance(req, dict) and isinstance(req.get('camera'), str) and isinstance(req.get('stream'), str)):
            return json.dumps({'ok': False, 'running': False}).encode() + b'\n'
        timeout_s = req.get('timeout_s')
        if not isinstance(timeout_s, (int, float)) or isinstance(timeout_s, bool) or not 0 <= timeout_s <= 60:
            timeout_s = GRAB_TIMEOUT_S
        try:
            jpeg = self.source.frame(req['camera'], req['stream'], float(timeout_s))
        except FrameUnavailable as e:
            return json.dumps({'ok': False, 'running': True, 'message': str(e)}).encode() + b'\n'
        if jpeg is None:
            return json.dumps({'ok': False, 'running': False}).encode() + b'\n'
        return json.dumps({'ok': True, 'bytes': len(jpeg)}).encode() + b'\n' + jpeg

    def close(self) -> None:
        self._stop.set()
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(PREVIEW_ACCEPT_TICK_S + 1.0)
        try:
            if self._inode is not None and os.stat(self.path).st_ino == self._inode:
                os.unlink(self.path)
        except OSError:
            pass


class Activity:
    """Requests in progress and the time the last one started or ended."""

    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self.active = 0
        self.last = clock()

    def enter(self) -> None:
        with self._lock:
            self.active += 1
            self.last = self._clock()

    def leave(self) -> None:
        with self._lock:
            self.active -= 1
            self.last = self._clock()

    def idle_s(self) -> float:
        with self._lock:
            return 0.0 if self.active > 0 else self._clock() - self.last


def inherited_sockets(env=None) -> list:
    """The listening sockets systemd passes from fd 3 on, in the unit's order; [] when LISTEN_PID names another
    process."""
    env = os.environ if env is None else env
    try:
        count = int(env.get('LISTEN_FDS', '0'))
        pid = int(env.get('LISTEN_PID', '0'))
    except ValueError:
        return []
    if count < 1 or pid != os.getpid():
        return []
    # A child process that inherits these variables would take fd 3 as its own listening socket.
    for key in ('LISTEN_FDS', 'LISTEN_PID', 'LISTEN_FDNAMES'):
        env.pop(key, None)
    socks = []
    for fd in range(SD_LISTEN_FDS_START, SD_LISTEN_FDS_START + count):
        probe = socket.socket(fileno=fd)
        family = probe.family
        probe.detach()
        socks.append(socket.fromfd(fd, family, socket.SOCK_STREAM))
        os.close(fd)
    return socks


def tls_context(cert: str, key: str) -> Optional[ssl.SSLContext]:
    """The server context of the certificate and key files; None when the certificate is absent, OSError when
    unreadable."""
    if not cert or not os.path.exists(cert):
        return None
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(cert, key or None)
    return ctx


def load_tls(args: argparse.Namespace, expected: bool) -> Optional[ssl.SSLContext]:
    """The https context of the arguments, or None; an absent certificate is logged only when expected."""
    cert, key = getattr(args, 'cert', ''), getattr(args, 'key', '')
    if getattr(args, 'no_tls', False) or not cert:
        return None
    try:
        ctx = tls_context(cert, key)
    except OSError as e:
        log.warning(f'https  {cert} {e.strerror or e}. Run ./install.sh.')
        return None
    if ctx is None and expected:
        log.warning(f'https  {cert} absent. Run ./install.sh.')
    return ctx


def https_media_url(host_header: Optional[str], tls_port: Optional[int]) -> str:
    """The https address of the Media page for the host the browser used; '' without https or on a host the browser
    trusts over http."""
    if not tls_port or not host_header:
        return ''
    try:
        name = urllib.parse.urlsplit(f'//{host_header.strip()}').hostname or ''
    except ValueError:
        return ''
    if not name or name in LOCAL_HOSTS or name.endswith('.localhost') or name.startswith('127.'):
        return ''
    return f'https://{f"[{name}]" if ":" in name else name}:{tls_port}/media'


def with_https_note(page: str, url: str) -> str:
    """The Media page with the one-line note at the top of its main area, naming the https address the folder picker
    needs."""
    note = (f'<p id="media-https-note" class="mp-folder readout">Folder picker  '
            f'<a href="{html.escape(url, quote=True)}">{html.escape(url)}</a></p>')
    main = page.find('<main')
    end = page.find('>', main) if main >= 0 else -1
    if end < 0:
        return page
    at = end + 1
    return f'{page[:at]}\n  {note}{page[at:]}'


class Drain:
    """Accepts and closes every connection of a listening socket this process does not serve.

    A connection left queued on an inherited socket starts the unit again the moment this process exits.
    """

    def __init__(self, sock: socket.socket):
        self._sock = sock
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='drain', daemon=True)
        self._thread.start()

    def _run(self) -> None:
        self._sock.settimeout(IDLE_POLL_S)
        while not self._stop.is_set():
            try:
                conn, _ = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn.close()

    def close(self) -> None:
        self._stop.set()
        self._sock.close()


def node_of(client) -> Optional[dict]:
    """The node file doc the bridge runs; None on a bridge that cannot be queried."""
    node_doc = getattr(client, 'node_doc', None)
    if not callable(node_doc):
        return None
    try:
        node = node_doc()
    except Exception:
        return None
    node = node.get('node', node) if isinstance(node, dict) else None
    return node if isinstance(node, dict) else None


def fleet_web(client) -> dict:
    """The web block of the node file the bridge runs, else of its fleet view; {} when neither has one."""
    node = node_of(client)
    if node is not None:
        web = node.get('web')
        return dict(web) if isinstance(web, dict) else {}
    try:
        doc = client.load_config() or {}
    except Exception as e:
        log.warning(f'web  node file unreadable over the control socket: {e}')
        return {}
    for key in FLEET_BLOCKS:
        block = doc.get(key) if isinstance(doc, dict) else None
        params = block.get('ros__parameters') if isinstance(block, dict) else None
        if not isinstance(params, dict):
            continue
        web = params.get('web')
        if isinstance(web, dict):
            return dict(web)
        return {k[len('web.'):]: v for k, v in params.items() if isinstance(k, str) and k.startswith('web.')}
    return {}


def attach_router(client, factory: Optional[Callable] = None) -> None:
    """Gives the client this host's MAVLink router, at the configured file, when the core serves none."""
    if getattr(client, 'router', None) is not None:
        return
    from .mavlink_router import MavlinkRouter
    from .web_api import router_conf, router_manage
    node = node_of(client) or {}
    client.router = (factory or MavlinkRouter)(path=router_conf(node) or None)
    if hasattr(client.router, 'manage'):
        client.router.manage = router_manage(node)


def _fps_of(value) -> Optional[float]:
    """value as a frame rate above 0 and up to MJPEG_FPS_MAX, else None."""
    try:
        fps = float(value)
    except (TypeError, ValueError):
        return None
    return fps if 0.0 < fps <= MJPEG_FPS_MAX else None


def fleet_mjpeg_fps(web: dict) -> Optional[float]:
    """web.mjpeg_fps of the node web block, or None when it has none or an invalid one."""
    value = web.get('mjpeg_fps')
    if value is None:
        return None
    fps = _fps_of(value)
    if fps is None:
        log.warning(f'web.mjpeg_fps  {value!r} rejected, expected a number above 0 and up to {MJPEG_FPS_MAX:g}')
    return fps


def fleet_mjpeg_quality(web: dict) -> Optional[int]:
    """web.mjpeg_quality of the node web block, or None when it has none or an invalid one."""
    value = web.get('mjpeg_quality')
    if value is None:
        return None
    if isinstance(value, int) and not isinstance(value, bool) and 1 <= value <= 100:
        return value
    log.warning(f'web.mjpeg_quality  {value!r} rejected, expected an integer from 1 to 100')
    return None


def config_root(env=None) -> str:
    """The config folder of the service user: SKYDROID_CONFIG_DIR, else ~/.config/skydroid_bridge."""
    env = os.environ if env is None else env
    return os.path.expanduser(env.get(CONFIG_ENV) or os.path.join('~', '.config', 'skydroid_bridge'))


def fleet_socket_path(path: Optional[str]) -> str:
    """control_plane.path of the node file in the config folder at path; '' when absent."""
    if not path or not os.path.isdir(path):
        return ''
    try:
        with open(os.path.join(path, NODE_FILE), encoding='utf-8') as f:
            doc = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        return ''
    return control_plane_config(doc).path if isinstance(doc, dict) else ''


def web_server_factory(activity: Activity, listen_sock: Optional[socket.socket] = None,
                       tls_sock: Optional[socket.socket] = None) -> Callable:
    """Server factory for ``build``: the web_server page over the context, counting requests into ``activity``.

    The page is served on listen_sock, else bound to --port; with a certificate also on tls_sock, else bound to
    --tls-port. A tls_sock without a certificate is drained.
    """
    from . import web_server as ws
    from .web_api import WebConfig

    class Handler(ws._Handler):
        def _dispatch(self, method: str) -> None:
            activity.enter()
            try:
                super()._dispatch(method)
            finally:
                activity.leave()

        def h_page(self) -> None:
            if self.url_path == '/media' and not getattr(self.server, 'tls', False):
                url = https_media_url(self.headers.get('Host'), self.web.tls_port)
                target = self.web.static_dir / ws.PAGES['/media']
                if url and target.is_file():
                    page = with_https_note(target.read_text(encoding='utf-8'), url)
                    self._send(200, page.encode('utf-8'), ws.CONTENT_TYPES['.html'])
                    return
            super().h_page()

    class TlsServer(ws._Server):
        """_Server whose connections use TLS; the handshake runs in the request thread, never in the accept loop."""
        tls = True
        ssl_context = None

        def get_request(self):
            conn, addr = self.socket.accept()
            return self.ssl_context.wrap_socket(conn, server_side=True, do_handshake_on_connect=False), addr

        def finish_request(self, request, client_address) -> None:
            request.settimeout(TLS_HANDSHAKE_S)
            try:
                request.do_handshake()
            except OSError:
                # A browser that has not accepted the certificate yet ends the handshake itself: no request follows.
                return
            super().finish_request(request, client_address)

    def adopt(server_class, sock: socket.socket):
        httpd = server_class(sock.getsockname()[:2], Handler, bind_and_activate=False)
        httpd.socket.close()
        httpd.socket = sock
        httpd.address_family = sock.family
        httpd.server_address = sock.getsockname()
        return httpd

    class Server(ws.WebServer):
        def __init__(self, context, config: WebConfig, tls_port: int, tls_ctx: Optional[ssl.SSLContext]):
            self.tls_port: Optional[int] = None
            self._tls_httpd = None
            self._tls_thread = None
            self._drain = None
            # tls_port is set before the http port serves the queued request that started this process.
            if tls_ctx is None:
                if tls_sock is not None:
                    self._drain = Drain(tls_sock)
            elif tls_sock is not None:
                self._tls_httpd = adopt(TlsServer, tls_sock)
            else:
                try:
                    self._tls_httpd = TlsServer((config.bind, int(tls_port)), Handler)
                except OSError as e:
                    log.warning(f'https  port {tls_port} {e.strerror or e}. Stop the process on that port, or pass '
                                f'--tls-port.')
            if self._tls_httpd is not None:
                self._tls_httpd.ssl_context = tls_ctx
                self._tls_httpd.web = self
                self.tls_port = self._tls_httpd.server_address[1]
            try:
                super().__init__(context, config)
            except OSError:
                if self._tls_httpd is not None:
                    self._tls_httpd.server_close()
                if self._drain is not None:
                    self._drain.close()
                raise
            if self._tls_httpd is not None:
                # One client bound for both ports: the streams of one page count the same over either.
                self._tls_httpd.stream_slots = self._httpd.stream_slots
                self._tls_thread = threading.Thread(target=self._tls_httpd.serve_forever, name='web-tls', daemon=True)
                self._tls_thread.start()

        def _make_httpd(self, config: WebConfig):
            if listen_sock is None:
                return ws._Server((config.bind, int(config.port)), Handler)
            return adopt(ws._Server, listen_sock)

        def close(self) -> None:
            if self._tls_httpd is not None:
                self._tls_httpd.shutdown()
                self._tls_httpd.server_close()
            if self._drain is not None:
                self._drain.close()
            super().close()
            if self._tls_thread is not None:
                self._tls_thread.join(timeout=2.0)

    def factory(ctx, a):
        config = WebConfig(port=a.port, bind=a.bind, mjpeg_fps=a.mjpeg_fps,
                           mjpeg_quality=getattr(a, 'mjpeg_quality', None) or DEFAULT_MJPEG_QUALITY)
        return Server(ctx, config, getattr(a, 'tls_port', DEFAULT_TLS_PORT), load_tls(a, tls_sock is not None))
    return factory


def _fps(text: str) -> float:
    fps = _fps_of(text)
    if fps is None:
        raise argparse.ArgumentTypeError(f'{text!r} is not a number above 0 and up to {MJPEG_FPS_MAX:g}')
    return fps


def default_idle_s(env=None) -> float:
    """SKYDROID_WEBUI_IDLE_S of the environment when it is a number of 0 or more, else DEFAULT_IDLE_TIMEOUT_S."""
    try:
        value = float((os.environ if env is None else env).get(IDLE_ENV, ''))
    except ValueError:
        return DEFAULT_IDLE_TIMEOUT_S
    return value if value >= 0.0 and math.isfinite(value) else DEFAULT_IDLE_TIMEOUT_S


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog='skydroid_webui', description='Web UI of skydroid_bridge on demand.')
    p.add_argument('--port', type=int, default=DEFAULT_PORT, help='HTTP port')
    p.add_argument('--bind', default=DEFAULT_BIND, help='HTTP bind address')
    p.add_argument('--tls-port', type=int, default=DEFAULT_TLS_PORT, help='HTTPS port')
    p.add_argument('--cert', default=os.path.join(config_root(), TLS_CERT_FILE),
                   help='certificate of the HTTPS port; no HTTPS while the file is absent')
    p.add_argument('--key', default=os.path.join(config_root(), TLS_KEY_FILE), help='private key of the certificate')
    p.add_argument('--no-tls', dest='no_tls', action='store_true', help='no HTTPS port')
    p.add_argument('--socket', default='', help='control socket of the bridge')
    p.add_argument('--mjpeg-fps', type=_fps, default=None,
                   help=f'preview frame rate cap; default web.mjpeg_fps of the node file, else {DEFAULT_MJPEG_FPS:g}')
    p.add_argument('--no-preview', dest='no_preview', action='store_true', help='no camera video preview')
    p.add_argument('--idle-timeout-s', type=float, default=default_idle_s(),
                   help=f'exit after this many seconds with no request and no stream client; 0 never; default '
                        f'{IDLE_ENV} of the environment, else {DEFAULT_IDLE_TIMEOUT_S:g}')
    p.add_argument('--log-level', default='info', choices=('debug', 'info', 'warning', 'error'))
    return p.parse_args(argv)


def build(args: argparse.Namespace, source_factory: Optional[Callable[[], PreviewSource]] = None,
          server_factory=None):
    """(exit code, None) on a refusal, else (None, parts) with the client, the preview source and the web server."""
    path = resolve_socket_path(args.socket or fleet_socket_path(config_root()) or None)
    if not os.path.exists(path):
        args.refusal = absent_line()
        print(args.refusal, file=sys.stderr)
        return EXIT_NO_SOCKET, None
    source = None if args.no_preview else (source_factory or PreviewSource)()
    client = ControlPlaneClient(path, timeout_s=CALL_TIMEOUT_S,
                                frames=source.frames if source is not None else None,
                                decoded_size=getattr(source, 'decoded_size', None))
    try:
        client.call('status', timeout_s=STATUS_PROBE_S)
    except Exception as e:
        print(status_failure_line(e), file=sys.stderr)
        args.refusal = status_refusal(e)
        client.close()
        if source is not None:
            source.close()
        return EXIT_NO_SOCKET, None
    web = fleet_web(client)
    attach_router(client)
    if args.mjpeg_fps is None:
        args.mjpeg_fps = fleet_mjpeg_fps(web) or DEFAULT_MJPEG_FPS
    args.mjpeg_quality = fleet_mjpeg_quality(web) or DEFAULT_MJPEG_QUALITY
    if source is not None:
        source.resolve = client_resolver(client)
        source.fps = args.mjpeg_fps
        source.quality = args.mjpeg_quality
        source.serve_frames(preview_socket_path(client.path))
    client.start_status_stream()
    if server_factory is None:
        server_factory = web_server_factory(Activity())
    try:
        server = server_factory(client, args)
    except OSError as e:
        print(f'webui  port {args.port} {e.strerror or e}. Stop the process on that port, or pass --port.',
              file=sys.stderr)
        client.close()
        if source is not None:
            source.close()
        return EXIT_PORT, None
    return None, (client, source, server)


def _answer_unavailable(conn: socket.socket, body: bytes, tls_ctx: Optional[ssl.SSLContext] = None) -> None:
    try:
        conn.settimeout(BRIDGE_DOWN_READ_S)
        if tls_ctx is not None:
            conn = tls_ctx.wrap_socket(conn, server_side=True)
        head = b''
        while b'\r\n\r\n' not in head and len(head) < 65536:
            chunk = conn.recv(4096)
            if not chunk:
                break
            head += chunk
        conn.sendall(b'HTTP/1.1 503 Service Unavailable\r\nContent-Type: application/json\r\n'
                     b'Content-Length: %d\r\nConnection: close\r\n\r\n' % len(body) + body)
    except OSError:
        pass
    finally:
        conn.close()


def serve_unavailable(listeners: list, message: str, life_s: float = BRIDGE_DOWN_LIFE_S) -> None:
    """Answers every request on the (socket, SSLContext or None) listeners with 503 and the refusal for life_s."""
    body = json.dumps({'ok': False, 'message': message}).encode()
    contexts = dict(listeners)
    for sock in contexts:
        sock.settimeout(IDLE_POLL_S)
    end = time.monotonic() + life_s
    while True:
        left = end - time.monotonic()
        if left <= 0:
            return
        try:
            ready, _, _ = select.select(list(contexts), [], [], min(left, IDLE_POLL_S))
        except (OSError, ValueError):
            return
        for sock in ready:
            try:
                conn, _ = sock.accept()
            except OSError:
                continue
            threading.Thread(target=_answer_unavailable, args=(conn, body, contexts[sock]), daemon=True).start()


def url_host(listen_sock: Optional[socket.socket], bind: str) -> str:
    """Host part of the served URL: the inherited socket's address when there is one, else bind; IPv6 in brackets."""
    host = listen_sock.getsockname()[0] if listen_sock is not None else bind
    return f'[{host}]' if ':' in host else host


def wait_idle(stop: threading.Event, activity: Activity, idle_s: float) -> bool:
    """Blocks until stop is set (False) or no request has been in progress for idle_s (True); 0 waits for stop."""
    if idle_s <= 0:
        stop.wait()
        return False
    while not stop.wait(min(IDLE_POLL_S, idle_s)):
        if activity.idle_s() >= idle_s:
            return True
    return False


def main(argv=None) -> int:
    args = parse_args(argv)
    logging.basicConfig(level=args.log_level.upper(), format='[%(levelname)s] [%(name)s]: %(message)s')
    activity = Activity()
    # The socket unit lists the http port first and the https port second.
    socks = inherited_sockets()
    listen_sock = socks[0] if socks else None
    tls_sock = socks[1] if len(socks) > 1 else None
    drains = [Drain(sock) for sock in socks[2:]]
    code, parts = build(args, server_factory=web_server_factory(activity, listen_sock, tls_sock))
    if parts is None:
        if socks:
            # The queued connection that started this process is answered; an unanswered one restarts it at once.
            if code == EXIT_NO_SOCKET:
                listeners = [(listen_sock, None)]
                if tls_sock is not None:
                    listeners.append((tls_sock, load_tls(args, True)))
                serve_unavailable(listeners, getattr(args, 'refusal', ''), BRIDGE_DOWN_LIFE_S)
            for sock in socks:
                sock.close()
        return code
    client, source, server = parts
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    # Restart the web UI: this process ends, and the socket starts a new one on the next request.
    server.restart = stop.set
    port = getattr(server, 'port', args.port)
    tls_port = getattr(server, 'tls_port', None)
    https = f' https://{url_host(tls_sock, args.bind)}:{tls_port}' if tls_port else ''
    log.info(f'webui  http://{url_host(listen_sock, args.bind)}:{port}{https} socket {client.path} '
             f'preview {"on" if source else "off"} '
             f'listen {"inherited" if socks else "bound"}')
    idle_s = max(0.0, args.idle_timeout_s)
    try:
        if wait_idle(stop, activity, idle_s):
            log.info(f'webui  idle {idle_s:g} s, exiting')
    finally:
        server.close()
        if source is not None:
            source.close()
        client.close()
        for drain in drains:
            drain.close()
        log.info('webui  stopped')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
