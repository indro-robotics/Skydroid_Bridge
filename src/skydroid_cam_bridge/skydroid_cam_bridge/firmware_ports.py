"""This module contains the transport ports and the per-camera firmware service behind the web firmware page."""

import ftplib
import hashlib
import json
import logging
import os
import re
import select
import socket
import threading
import time
import urllib.request
from pathlib import Path
from typing import Callable, Dict, Optional, Tuple

from . import address_change
from . import firmware as fw
from . import identity
from .tools import firmware_fetch as ff

log = logging.getLogger('skydroid_cam_bridge.firmware')

# FTP timings of the camera image transfer.
FTP_TIMEOUT_MS = 60000
FTP_CONNECT_TIMEOUT_MS = 60000
FTP_DATA_TIMEOUT_MS = 180000
FTP_RETRY_TIMEOUT_MS = 20000
FTP_RETRY_DATA_TIMEOUT_MS = 300000
FTP_REPLY_POLL_MS = 500
FTP_REPLY_TIMEOUT_MS = 60000
FTP_RECONNECT_LOGOUT_WAIT_MS = 500
FTP_RECONNECT_WAIT_MS = 1000
FTP_CLOSE_SETTLE_MS = 1000
FTP_CLOSE_LOGOUT_WAIT_MS = 500
FTP_CLOSE_WAIT_MS = 1000
FTP_ENCODING = 'utf-8'

# C10Pro version read: AT+INFO on the camera control port, reply argument V.
C10_CMD_INFO = 'AT+INFO\r\n'
C10_VERSION_ARG = 'V'
C10_INFO_TIMEOUT_MS = 2500
C10_INFO_TRIES = 2
UDP_RECV_BYTES = 2048

# Four times the largest stored image, rounded to 64 MiB.
UPLOAD_MAX_BYTES = 64 << 20
UPLOAD_SUFFIXES = {'.zip': fw.KIND_CAMERA, '.pkg': fw.KIND_CAMERA, '.bin': fw.KIND_GIMBAL}
GIMBAL_FILE_RE = re.compile(r'^([A-Za-z0-9_]+)-(\d+(?:\.\d+)?)\.bin$')
UPLOAD_NOTE = 'uploaded from this computer'
INDEX_COPY = 'index.json'
FLASH_RUNNING = 'flash refused - flash in progress. Wait for the result line.'
INDEX_TIMEOUT_S = 10.0
ORIGIN_PACKAGE = 'package'
ORIGIN_RUNTIME = 'downloaded'
ORIGIN_UPLOADED = 'uploaded'
RUNTIME_SUBDIR = ('run_logs', 'firmware')
JOB_IDLE, JOB_RUNNING, JOB_DONE, JOB_FAILED = 'idle', 'running', 'done', 'failed'
MODEL_READ_S = 1.0
RESET_TEXT = 'camera at {ip}. Run Add camera.'


class FirmwareOpError(fw.FirmwareError):
    """A firmware operation answered with an HTTP status: 400 bad request, 404 unknown, 409 refused, 413 too large."""

    def __init__(self, status, message: Optional[str] = None):
        if message is None:
            status, message = 500, str(status)
        super().__init__(message)
        self.status = int(status)


def _ms(value_ms: float) -> float:
    return value_ms / 1000.0


# Camera side.

def parse_gimbal_report(text) -> Optional[fw.GimbalReport]:
    """Name and version of an 'AT+OK -b<n> -h<name> -v<ver>' reply; None for any other text."""
    if not isinstance(text, str):
        return None
    reply = text.strip('\r\n\t\0 ').replace('-b1', '-b0')
    if not reply.startswith(fw.GIMBAL_VERSION_PREFIX):
        return None
    m = re.fullmatch(r'-b0 -h(.*) -v(\d+)', reply[6:].replace('\r', ''), re.S)
    if m is None or not m.group(1):
        return None
    return fw.GimbalReport(m.group(1), int(m.group(2)) / fw.GIMBAL_VERSION_SCALE)


def t31_argument(reply: str, arg: str) -> Optional[str]:
    """First blank-separated token containing arg in any case, with every arg removed."""
    for token in reply.strip().split(' '):
        if arg.lower() in token.lower():
            return re.sub(re.escape(arg), '', token, flags=re.IGNORECASE).strip()
    return None


def read_c10_version(ip: str, port: int = fw.CAM_CTRL_UDP_PORT,
                     timeout_s: float = _ms(C10_INFO_TIMEOUT_MS), tries: int = C10_INFO_TRIES) -> Optional[str]:
    """Camera version of a C10Pro by the T31 AT+INFO request; None when no reply carries one."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('', 0))
        for _ in range(max(1, int(tries))):
            try:
                sock.sendto(C10_CMD_INFO.encode('ascii'), (ip, int(port)))
            except OSError as e:
                log.debug(f'C10 AT+INFO  {e}')
                return None
            end = time.monotonic() + timeout_s
            while True:
                left = end - time.monotonic()
                if left <= 0:
                    break
                sock.settimeout(left)
                try:
                    data, _ = sock.recvfrom(UDP_RECV_BYTES)
                except socket.timeout:
                    break
                except OSError:
                    return None
                value = t31_argument(data.decode('ascii', 'replace'), C10_VERSION_ARG)
                if value:
                    return value
        return None
    finally:
        sock.close()


class CameraFirmwareSide:
    """fw.CameraSide over a SkydroidCamera; every read is fresh and returns None when it fails."""

    def __init__(self, camera, *, armed: Optional[Callable[[], Optional[bool]]] = None,
                 ip: Optional[str] = None, ctrl_port: int = fw.CAM_CTRL_UDP_PORT,
                 c10_timeout_s: float = _ms(C10_INFO_TIMEOUT_MS)):
        self.camera = camera
        self._armed = armed
        self.ip = ip
        self.ctrl_port = int(ctrl_port)
        self.c10_timeout_s = float(c10_timeout_s)

    def _read(self, what: str, method: str, *args):
        fn = getattr(self.camera, method, None)
        if not callable(fn):
            return None
        try:
            return fn(*args)
        except Exception as e:
            log.debug(f'firmware {what}  {type(e).__name__}: {e}')
            return None

    def _text(self, what: str, method: str) -> Optional[str]:
        value = self._read(what, method)
        return None if value is None else str(value).strip()

    def read_model(self) -> Optional[str]:
        return self._text('MOD', 'read_model_name') or None

    def read_version(self) -> Optional[str]:
        return self._text('VER', 'read_firmware_version') or None

    def read_hardware(self) -> Optional[str]:
        return self._text('HWV', 'read_hardware_version')

    def read_hal_version(self) -> Optional[str]:
        return self._text('halVer', 'read_hal_version')

    def read_c10_version(self) -> Optional[str]:
        ip = self.ip or getattr(self.camera, 'ip', None)
        if not ip:
            return None
        return read_c10_version(ip, self.ctrl_port, self.c10_timeout_s)

    def read_sd_capacity(self) -> Optional[Tuple[int, int]]:
        value = self._read('SDC', 'read_sd_capacity')
        if not value:
            return None
        total, free = value
        return int(total), int(free)

    def read_gimbal(self) -> Optional[fw.GimbalReport]:
        readable = getattr(self.camera, 'gimbal_version_readable', None)
        if callable(readable) and not readable():
            return None
        return parse_gimbal_report(self._read('gimbal version', 'read_gimbal_version'))

    def is_armed(self) -> Optional[bool]:
        """The camera's armed flag; an unknown state counts as disarmed while the MAVLink branch is off."""
        fn = self._armed if self._armed is not None else getattr(self.camera, 'armed', None)
        if not callable(fn):
            return None
        try:
            value = fn()
        except Exception:
            value = None
        if value is None and self._armed is None and getattr(self.camera, 'vehicle', 'absent') is None:
            return False
        return None if value is None else bool(value)

    def is_recording(self) -> bool:
        fn = getattr(self.camera, 'is_recording', None)
        if callable(fn):
            return bool(fn())
        return bool((getattr(self.camera, 'state', None) or {}).get('recording'))

    def is_link_up(self) -> bool:
        return bool((getattr(self.camera, 'state', None) or {}).get('connected'))


# Camera image transport.

class _Ftp(ftplib.FTP):
    """FTP in the passive order the camera expects: EPSV first on IPv4, PASV when EPSV is refused."""

    def makepasv(self):
        try:
            port = ftplib.parse229(self.sendcmd('EPSV'), self.sock.getpeername())[1]
            return self.sock.getpeername()[0], port
        except (ftplib.error_perm, ftplib.error_reply, ftplib.error_temp):
            return super().makepasv()


class CameraFtpPushPort:
    """fw.CameraPushPort to one camera; close it after the push."""

    def __init__(self, ip: str, *, ftp_port: int = fw.CAM_FTP_PORT, ctrl_port: int = fw.CAM_CTRL_UDP_PORT,
                 ver_port: int = fw.CAM_VER_UDP_PORT, local_ctrl_port: int = fw.CAM_CTRL_UDP_PORT,
                 local_ver_port: int = fw.CAM_VER_UDP_PORT, default_video_ip: Optional[str] = fw.CAM_DEFAULT_VIDEO_IP,
                 user: str = fw.CAM_FTP_USER, password: str = fw.CAM_FTP_PASSWORD,
                 timing: Optional[Dict[str, float]] = None, sleep: Callable[[float], None] = time.sleep):
        self.ip = ip
        self.ftp_port = int(ftp_port)
        self.ctrl_port = int(ctrl_port)
        self.ver_port = int(ver_port)
        self.local_ctrl_port = int(local_ctrl_port)
        self.local_ver_port = int(local_ver_port)
        self.user, self.password = user, password
        self.sleep = sleep
        t = {k: v for k, v in globals().items() if k.startswith('FTP_') and k.endswith('_MS')}
        t.update(timing or {})
        self.t = t
        self.ver_peers = [(ip, self.ver_port)]
        if default_video_ip and ip != default_video_ip and not _loopback(ip):
            self.ver_peers.append((default_video_ip, self.ver_port))
        self.ftp: Optional[_Ftp] = None
        self._ctrl: Optional[socket.socket] = None
        self._ver: Optional[socket.socket] = None

    def __enter__(self) -> 'CameraFtpPushPort':
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # UDP links.

    def open(self) -> None:
        if self._ctrl is None:
            self._ctrl = _udp_bound(self.local_ctrl_port, 'AT channel')
        if self._ver is None:
            self._ver = _udp_bound(self.local_ver_port, 'VER channel')

    def send_control(self, line: str) -> None:
        self.open()
        self._ctrl.sendto(line.encode('ascii'), (self.ip, self.ctrl_port))

    def send_top(self, line: str) -> None:
        self.open()
        for peer in self.ver_peers:
            self._ver.sendto(line.encode('ascii'), peer)

    def recv(self, timeout_s: float) -> Optional[Tuple[int, str, str]]:
        self.open()
        socks = {self._ctrl: fw.CAM_CTRL_UDP_PORT, self._ver: fw.CAM_VER_UDP_PORT}
        hosts = {self.ip} | {host for host, _ in self.ver_peers}
        end = time.monotonic() + max(0.0, timeout_s)
        while True:
            left = end - time.monotonic()
            ready, _, _ = select.select(list(socks), [], [], max(0.0, left))
            for sock in ready:
                try:
                    data, addr = sock.recvfrom(UDP_RECV_BYTES)
                except OSError:
                    continue
                if addr[0] in hosts:
                    return socks[sock], data.decode('ascii', 'replace'), addr[0]
            if time.monotonic() >= end:
                return None

    # FTP.

    def _client(self, retry: bool) -> _Ftp:
        connect_ms = self.t['FTP_RETRY_TIMEOUT_MS'] if retry else self.t['FTP_CONNECT_TIMEOUT_MS']
        default_ms = self.t['FTP_RETRY_TIMEOUT_MS'] if retry else self.t['FTP_TIMEOUT_MS']
        ftp = _Ftp(encoding=FTP_ENCODING)
        ftp.connect(self.ip, self.ftp_port, timeout=_ms(connect_ms))
        ftp.sock.settimeout(_ms(default_ms))
        ftp.timeout = _ms(default_ms)
        ftp.login(self.user, self.password)
        self._data_timeout_s = _ms(self.t['FTP_RETRY_DATA_TIMEOUT_MS' if retry else 'FTP_DATA_TIMEOUT_MS'])
        return ftp

    def ftp_login(self) -> None:
        self.open()
        self.ftp = self._client(retry=False)

    def _reconnect(self) -> None:
        self._quit(self.t['FTP_RECONNECT_LOGOUT_WAIT_MS'], self.t['FTP_RECONNECT_WAIT_MS'])
        self.ftp = self._client(retry=True)

    def _quit(self, after_logout_ms: float, after_close_ms: float) -> None:
        ftp, self.ftp = self.ftp, None
        if ftp is None:
            return
        try:
            ftp.quit()
        except (OSError, EOFError, ftplib.Error):
            pass
        self.sleep(_ms(after_logout_ms))
        ftp.close()
        self.sleep(_ms(after_close_ms))

    def ftp_store(self, target: str, data: bytes, progress: Callable[[int, int], None]) -> None:
        """Up to FTP_ATTEMPTS attempts, each passive then active after a reconnect. Raises the last error."""
        last: Optional[BaseException] = None
        for attempt in range(fw.FTP_ATTEMPTS):
            for passive in (True, False):
                try:
                    if self.ftp is None or attempt > 0 or not passive:
                        self._reconnect()
                    self._store_once(target, data, progress, passive)
                    return
                except (OSError, EOFError, ftplib.Error) as e:
                    last = e
                    mode = 'passive' if passive else 'active'
                    log.warning(f'firmware FTP {self.ip}  {mode} upload, attempt {attempt + 1} of '
                                f'{fw.FTP_ATTEMPTS}: {e}')
        raise last if last is not None else OSError('FTP upload not attempted')

    def _store_once(self, target: str, data: bytes, progress, passive: bool) -> None:
        ftp = self.ftp
        if passive:
            try:
                ftp.sendcmd('PASV')
            except (OSError, EOFError, ftplib.Error):
                pass
        ftp.set_pasv(passive)
        names = []
        ftp.retrlines('LIST', names.append)
        if any(line.split()[-1:] == [target] for line in names):
            ftp.delete(target)
        ftp.voidcmd('TYPE I')
        conn = ftp.transfercmd(f'STOR {target}')
        total = len(data)
        try:
            conn.settimeout(self._data_timeout_s)
            sent = 0
            for i in range(0, total, fw.FTP_CHUNK):
                chunk = data[i:i + fw.FTP_CHUNK]
                conn.sendall(chunk)
                sent += len(chunk)
                progress(sent, total)
        finally:
            conn.close()
        self._await_reply()

    def _await_reply(self) -> None:
        end = time.monotonic() + _ms(self.t['FTP_REPLY_TIMEOUT_MS'])
        sock = self.ftp.sock
        while not select.select([sock], [], [], _ms(self.t['FTP_REPLY_POLL_MS']))[0]:
            if time.monotonic() >= end:
                raise TimeoutError(f'no transfer reply within {_ms(self.t["FTP_REPLY_TIMEOUT_MS"]):.0f} s')
        self.ftp.voidresp()

    def ftp_close(self) -> None:
        if self.ftp is None:
            return
        self.sleep(_ms(self.t['FTP_CLOSE_SETTLE_MS']))
        self._quit(self.t['FTP_CLOSE_LOGOUT_WAIT_MS'], self.t['FTP_CLOSE_WAIT_MS'])

    def close(self) -> None:
        ftp, self.ftp = self.ftp, None
        if ftp is not None:
            try:
                ftp.close()
            except OSError:
                pass
        for attr in ('_ctrl', '_ver'):
            sock = getattr(self, attr)
            setattr(self, attr, None)
            if sock is not None:
                sock.close()


def _loopback(ip: str) -> bool:
    return str(ip).startswith('127.') or ip in ('localhost', '::1')


def _udp_bound(port: int, what: str) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('', int(port)))
    except OSError as e:
        sock.close()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('', 0))
        log.info(f'firmware {what}  local port {port}: {e.strerror}, using {sock.getsockname()[1]}')
    return sock


# Gimbal image transport.

class GimbalAtPort:
    """fw.GimbalPushPort over UDP to the camera's AT channel."""

    def __init__(self, ip: str, port: int, kind: str = 'udp'):
        if kind != 'udp':
            raise FirmwareOpError(409, f'flash refused - gimbal channel {kind}, not udp. '
                                       'Flash with the vendor app.')
        self.peer = (ip, int(port))
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(('', 0))
        self._lines: list = []
        self._partial = b''

    def __enter__(self) -> 'GimbalAtPort':
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def send_at(self, line: str) -> None:
        self._sock.sendto(line.encode('ascii'), self.peer)

    def send_frame(self, frame: bytes) -> None:
        self._sock.sendto(bytes(frame), self.peer)

    def recv_at(self, timeout_s: float) -> Optional[str]:
        end = time.monotonic() + max(0.0, timeout_s)
        while not self._lines:
            left = end - time.monotonic()
            ready, _, _ = select.select([self._sock], [], [], max(0.0, left))
            if not ready:
                if self._partial:
                    # A datagram reply without LF is one whole line.
                    self._lines.append(self._partial)
                    self._partial = b''
                    break
                return None
            try:
                data, addr = self._sock.recvfrom(UDP_RECV_BYTES)
            except OSError:
                return None
            if addr[0] != self.peer[0]:
                continue
            parts = (self._partial + data).split(b'\n')
            self._lines.extend(parts[:-1])
            self._partial = parts[-1]
            if self._partial and not self._lines:
                self._lines.append(self._partial)
                self._partial = b''
        return self._lines.pop(0).decode('ascii', 'replace')

    def close(self) -> None:
        self._sock.close()


# Vendor index over HTTP.

class UrllibFetcher:
    """fw.IndexFetcher over urllib."""

    def fetch(self, url: str, timeout_s: float) -> bytes:
        with urllib.request.urlopen(url, timeout=timeout_s) as resp:
            return resp.read()

    def download(self, url: str, timeout_s: float) -> fw.Download:
        with urllib.request.urlopen(url, timeout=timeout_s) as resp:
            length = resp.headers.get('Content-Length')
            data = resp.read()
            return fw.Download(data, int(length) if length is not None else None,
                               resp.headers.get('Last-Modified') or '', resp.headers.get('Content-MD5') or '')


# The service.

def package_manifest_path() -> Path:
    """firmware/manifest.json of the package source tree."""
    here = Path(__file__).resolve().parents[1] / ff.FIRMWARE_DIRNAME / ff.MANIFEST
    if here.is_file():
        return here
    from .video_manager import find_workspace_root
    return Path(find_workspace_root()) / 'src' / 'skydroid_cam_bridge' / ff.FIRMWARE_DIRNAME / ff.MANIFEST


def runtime_folder() -> Path:
    from .video_manager import find_workspace_root
    return Path(find_workspace_root()).joinpath(*RUNTIME_SUBDIR)


def image_id(origin: str, image: fw.Image) -> str:
    return f'{ORIGIN_PACKAGE if origin == ORIGIN_PACKAGE else ORIGIN_RUNTIME}:{image.name}:{image.version}'


def _modified_date(text) -> str:
    """YYYY-MM-DD of a Last-Modified header value; '' when it does not parse."""
    from email.utils import parsedate_to_datetime
    try:
        return parsedate_to_datetime(str(text)).strftime('%Y-%m-%d') if text else ''
    except (TypeError, ValueError, IndexError):
        return ''


def _brief_date(text) -> str:
    """YYYY-MM-DD of the leading YYYY.MM.DD of a server brief; '' without one."""
    m = re.match(r'\s*(\d{4})\.(\d{2})\.(\d{2})', str(text or ''))
    return f'{m.group(1)}-{m.group(2)}-{m.group(3)}' if m else ''


def _now_unix() -> float:
    return round(time.time(), 3)


class _RuntimeStore(fw.Manifest):
    """The runtime manifest every camera's manager shares; appends from all threads hold one lock."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.lock = threading.RLock()

    def append(self, image: fw.Image) -> None:
        with self.lock:
            super().append(image)


class _Job:
    def __init__(self, camera: str, action: str, image: dict):
        self.camera, self.action, self.image = camera, action, image
        self.state, self.phase, self.percent = JOB_RUNNING, 'STARTING', 0
        self.message = ''
        self.result: Optional[dict] = None
        self.started = _now_unix()
        self.finished: Optional[float] = None
        self.direction = ''
        self.from_version = ''

    def view(self) -> dict:
        return {'camera': self.camera, 'action': self.action, 'image': dict(self.image), 'state': self.state,
                'phase': self.phase, 'percent': self.percent, 'message': self.message,
                'result': dict(self.result) if self.result else None, 'started_unix': self.started,
                'finished_unix': self.finished, 'direction': self.direction, 'from_version': self.from_version}


class FirmwareService:
    """Firmware operations of every camera of a bridge context; one push at a time per camera."""

    def __init__(self, context, *, package_manifest=None, runtime_dir=None, fetcher=None,
                 index_timeout_s: float = INDEX_TIMEOUT_S, change=None, models_at=None):
        self.context = context
        self.change = change or address_change.change_address
        self.models_at = models_at or (lambda ip, port: identity.read_address(ip, port, MODEL_READ_S).models)
        self.package_path = Path(package_manifest) if package_manifest else package_manifest_path()
        own_dir = getattr(context, 'firmware_dir', None)
        self.runtime_dir = Path(runtime_dir or own_dir or runtime_folder())
        self.fetcher = fetcher if fetcher is not None else UrllibFetcher()
        self.index_timeout_s = float(index_timeout_s)
        self._lock = threading.Lock()
        self._managers: dict = {}
        self._jobs: Dict[str, _Job] = {}
        # The kept vendor index: one fetch at a time, the last good copy in memory and in index.json.
        self._fetch_lock = threading.Lock()
        self._index_lock = threading.Lock()
        self._lines_lock = threading.Lock()
        self._index: Optional[dict] = None
        self._index_loaded = False
        self._attempt: dict = {}
        self._package: Optional[fw.Manifest] = None
        self._runtime: Optional[_RuntimeStore] = None

    # Stores and managers.

    def _stores(self) -> tuple:
        with self._lock:
            if self._package is None:
                self._package = fw.Manifest.load(self.package_path, read_only=True)
            if self._runtime is None:
                self._runtime = _RuntimeStore.open_runtime(self.runtime_dir, self._package.source or ff.INDEX_URL)
            return self._package, self._runtime

    def _handle(self, camera):
        cams = getattr(self.context, 'cameras', None) or {}
        h = cams.get(camera) if isinstance(camera, str) else None
        if h is None:
            raise FirmwareOpError(404, f'camera {camera} not running')
        return h

    def _side(self, name: str, h):
        hook = getattr(self.context, 'firmware_side', None)
        if callable(hook):
            side = hook(name, h)
            if side is not None:
                return side
        ep = self._endpoints(name, h)
        # A camera with its own armed read gets none here: the side counts its MAVLink-off state as disarmed.
        armed = None
        if not callable(getattr(h.camera, 'armed', None)):
            armed = getattr(getattr(h, 'vehicle', None), 'armed', None)
        return CameraFirmwareSide(h.camera, armed=armed if callable(armed) else None, ip=ep['ip'],
                                  ctrl_port=ep['ctrl_port'])

    def _endpoints(self, name: str, h) -> dict:
        cam = h.camera
        ep = {'ip': str(getattr(cam, 'ip', '') or ''), 'ftp_port': fw.CAM_FTP_PORT,
              'ctrl_port': fw.CAM_CTRL_UDP_PORT, 'ver_port': fw.CAM_VER_UDP_PORT,
              'local_ctrl_port': fw.CAM_CTRL_UDP_PORT, 'local_ver_port': fw.CAM_VER_UDP_PORT,
              'default_video_ip': fw.CAM_DEFAULT_VIDEO_IP, 'gimbal_port': int(getattr(cam, 'port', 0) or 0),
              'gimbal_kind': str(getattr(cam, 'transport_kind', 'udp') or 'udp'), 'timing': {}, 'ftp_timing': {}}
        hook = getattr(self.context, 'firmware_endpoints', None)
        if callable(hook):
            ep.update(hook(name, h) or {})
        return ep

    def _manager(self, name: str):
        h = self._handle(name)
        package, runtime = self._stores()
        side = self._side(name, h)
        with self._lock:
            entry = self._managers.get(name)
            if entry is None or entry[0] is not h.camera:
                mgr = fw.FirmwareManager(package, side, fetcher=self.fetcher, index_timeout_s=self.index_timeout_s,
                                         runtime=runtime)
                mgr.remembered = lambda name=name: self._lines().get(name)
                entry = self._managers[name] = (h.camera, mgr)
            entry[1].camera = side
            return h, entry[1]

    def _origin(self, mgr, image: fw.Image) -> str:
        if mgr.is_recovery(image):
            return ORIGIN_PACKAGE
        return ORIGIN_UPLOADED if not image.url else ORIGIN_RUNTIME

    def _row(self, mgr, image: Optional[fw.Image], selected=()) -> Optional[dict]:
        if image is None:
            return None
        origin = self._origin(mgr, image)
        return {'id': image_id(origin, image), 'name': image.name, 'kind': image.kind, 'version': image.version,
                'file': Path(image.file).name, 'size': image.size, 'sha256': image.sha256, 'notes': image.notes,
                'last_modified': image.last_modified, 'origin': origin, 'recovery': origin == ORIGIN_PACKAGE,
                'matches': image.name in selected}

    def _image(self, mgr, image_ref) -> fw.Image:
        origin, name, version = _split_ref(image_ref)
        store = mgr.manifest if origin == ORIGIN_PACKAGE else mgr.runtime if origin == ORIGIN_RUNTIME else None
        image = store.find(name, version) if store is not None else None
        if image is None:
            raise FirmwareOpError(404, f'flash refused - {image_ref} is not stored. Select a version.')
        return image

    # Release line memory: run_logs/firmware/lines.json, {camera: {model, line, version, source, time}}.

    def _lines_path(self) -> Path:
        return self.runtime_dir / 'lines.json'

    def _lines(self) -> dict:
        try:
            data = json.loads(self._lines_path().read_text(encoding='utf-8'))
        except (OSError, ValueError):
            return {}
        return data if isinstance(data, dict) else {}

    def _remember_line(self, camera: str, model: Optional[str], choice, version: str) -> None:
        """Records the line a vendor identity, the installed version or a verified flash decided."""
        if not choice.name or choice.source == 'remembered' or not model or not version:
            return
        # Every camera shares lines.json and its part file; an unlocked writer drops another camera's record.
        with self._lines_lock:
            data = self._lines()
            want = {'model': model, 'line': choice.name, 'version': fw.strip_v(version), 'source': choice.source}
            if {k: (data.get(camera) or {}).get(k) for k in want} == want:
                return
            data[camera] = dict(want, time=_now_unix())
            path = self._lines_path()
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                part = path.with_name(f'.{path.name}.part')
                part.write_text(json.dumps(data, indent=1), encoding='utf-8')
                os.replace(part, path)
            except OSError as e:
                log.warning(f'firmware {camera}  release line not recorded: {e.strerror}')

    # The kept index: run_logs/firmware/index.json, {source, fetched, fetched_unix, entries}.

    def _index_path(self) -> Path:
        return self.runtime_dir / INDEX_COPY

    def _kept_index(self) -> Optional[dict]:
        """The last good index copy; the file is read once, at first use."""
        with self._index_lock:
            if not self._index_loaded:
                self._index_loaded = True
                path = self._index_path()
                try:
                    data = json.loads(path.read_text(encoding='utf-8'))
                    if not isinstance(data, dict) or not isinstance(data.get('entries'), list):
                        raise ValueError('no entries list')
                    self._index = data
                except FileNotFoundError:
                    pass
                except (OSError, ValueError) as e:
                    log.warning(f'firmware  {path} unreadable: {e}; copy ignored')
            return self._index

    def refresh_index(self) -> dict:
        """Fetches the vendor index once; a call during a fetch takes that fetch's result. Returns index_view()."""
        if not self._fetch_lock.acquire(blocking=False):
            with self._fetch_lock:
                return self.index_view()
        try:
            package, _ = self._stores()
            source = package.source or ff.INDEX_URL
            got = fw.fetch_index(self.fetcher, source, self.index_timeout_s)
            now = _now_unix()
            self._kept_index()
            if not isinstance(got, list):
                with self._index_lock:
                    self._attempt = {'checked_unix': now, 'offline': got.reason}
                return self.index_view()
            copy = {'source': source, 'fetched': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(now)),
                    'fetched_unix': now, 'entries': got}
            path = self._index_path()
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                part = path.with_name(f'.{path.name}.part')
                part.write_text(json.dumps(copy), encoding='utf-8')
                os.replace(part, path)
            except OSError as e:
                log.warning(f'firmware  index copy not written to {path}: {e.strerror}')
            with self._index_lock:
                self._index = copy
                self._attempt = {'checked_unix': now, 'offline': ''}
            return self.index_view()
        finally:
            self._fetch_lock.release()

    def index_view(self) -> dict:
        """{fetched_unix of the kept copy, checked_unix of the last attempt, offline reason of that attempt}."""
        kept = self._kept_index()
        with self._index_lock:
            attempt = dict(self._attempt)
        fetched = kept.get('fetched_unix') if kept else None
        return {'fetched_unix': fetched, 'checked_unix': attempt.get('checked_unix', fetched),
                'offline': attempt.get('offline', '')}

    def _entries(self) -> Optional[list]:
        kept = self._kept_index()
        return kept['entries'] if kept else None

    def _gimbal_line(self, mgr, gimbal, entries: Optional[list]) -> tuple:
        """(line, line_from, line_reason): the reported gimbal name when a stored or server release has it."""
        if not gimbal:
            return '', '', 'gimbal model not read'
        names = {img.name for img in mgr._stored(fw.KIND_GIMBAL)} | fw.server_names(entries or [], fw.KIND_GIMBAL)
        if gimbal.name in names:
            return gimbal.name, 'model', ''
        return '', '', f'no gimbal release named {gimbal.name}'

    # Operations.

    def firmware_status(self, camera: str) -> dict:
        h, mgr = self._manager(camera)
        job = self._jobs.get(camera)
        entries = self._entries()
        mgr.server_rows = _server_rows(entries)
        out = {'camera': camera, 'model': _model_of(h), 'job': job.view() if job else None,
               'latest': None, 'upload_max_bytes': UPLOAD_MAX_BYTES, 'index': self.index_view()}
        if job is not None and job.state == JOB_RUNNING:
            out.update(busy=True, camera_firmware=None, gimbal_firmware=None,
                       images=[self._row(mgr, i) for i in mgr._stored(fw.KIND_CAMERA) + mgr._stored(fw.KIND_GIMBAL)],
                       push_refusal=FLASH_RUNNING)
            return out
        reads = mgr.camera_reads()
        installed = mgr.camera.read_version() or ''
        choice = mgr.camera_line(reads, installed)
        self._remember_line(camera, reads.mod, choice, installed)
        name = choice.name
        status = mgr.camera_status(reads, installed)
        gimbal = mgr.camera.read_gimbal()
        gstatus = mgr.gimbal_status(gimbal)
        gline, gfrom, greason = self._gimbal_line(mgr, gimbal, entries)
        selected = {n for n in (name, gline) if n}
        images = [self._row(mgr, i, selected) for i in status.stored + gstatus.stored]
        out.update(
            busy=False,
            camera_firmware={'installed': status.installed, 'product_name': name or '',
                             'line': name or '', 'line_from': choice.source, 'line_reason': choice.reason,
                             'reads': {'model': reads.mod, 'hardware': reads.hwv, 'hal_version': reads.hal,
                                       'c10_version': reads.c10},
                             'entry': self._row(mgr, status.entry, selected), 'offered': status.offered},
            gimbal_firmware={'installed': gstatus.installed, 'name': gimbal.name if gimbal else '',
                             'line': gline, 'line_from': gfrom, 'line_reason': greason,
                             'entry': self._row(mgr, gstatus.entry, selected), 'offered': gstatus.offered},
            images=images, push_refusal=self._refusal(mgr))
        index = out['index']
        latest = {'checked_unix': index['checked_unix']} if index['checked_unix'] is not None else None
        for kind, part, stored in ((fw.KIND_CAMERA, out['camera_firmware'], status.stored),
                                   (fw.KIND_GIMBAL, out['gimbal_firmware'], gstatus.stored)):
            server = self._server_of(mgr, camera, kind, part['line'], entries, index['offline'])
            if latest is not None:
                latest[kind] = server
            part['latest'] = self._latest_of(part['line'], server)
            part['versions'] = self._versions(mgr, kind, part['line'], stored, part['latest'], part['installed'])
        out['latest'] = latest
        return out

    @staticmethod
    def _server_of(mgr, camera: str, kind: str, line: str, entries: Optional[list], offline: str) -> dict:
        """The kept index's entry for the line; offline carries the reason when the entry or the check failed."""
        if not line:
            return {'offline': f'no {kind} release line known on {camera}'}
        if entries is None:
            return {'name': line, 'offline': offline or 'server not checked'}
        got = mgr.check_server(line, index=entries)
        if not isinstance(got, fw.Image):
            return {'name': line, 'offline': got.reason}
        out = {'name': got.name, 'version': got.version, 'url': got.url, 'notes': got.notes,
               'stored': mgr.find(got.name, got.version) is not None}
        if offline:
            out['offline'] = offline
        return out

    @staticmethod
    def _latest_of(line: str, server: dict) -> Optional[dict]:
        """The line's version on the server at the last check, else None."""
        if not line or server.get('name') != line or not server.get('version'):
            return None
        return {'name': line, 'version': fw.strip_v(server['version']), 'date': _brief_date(server.get('notes')),
                'url': server.get('url', '')}

    def _versions(self, mgr, kind: str, line: str, stored, latest: Optional[dict], installed: str) -> list:
        """Every stored row of the line and its server version, one row per version, newest first."""
        if not line:
            return []
        rows: dict = {}
        for image in stored:
            if image.name != line:
                continue
            v = fw.strip_v(image.version)
            origin = self._origin(mgr, image)
            if v in rows and rows[v]['origin'] == ORIGIN_PACKAGE:
                continue
            rows[v] = {'id': image_id(origin, image), 'name': image.name, 'kind': kind, 'version': v,
                       'date': _modified_date(image.last_modified), 'notes': image.notes, 'stored': True,
                       'server': False, 'origin': origin}
        if latest:
            v = latest['version']
            if v in rows:
                rows[v]['server'] = True
            else:
                rows[v] = {'id': f'server:{line}:{v}', 'name': line, 'kind': kind, 'version': v,
                           'date': latest.get('date', ''), 'notes': '', 'stored': False, 'server': True,
                           'origin': 'server'}
        inst = fw.strip_v(installed) if installed else ''
        for v, row in rows.items():
            row['installed'] = bool(inst) and fw._version_equal(v, inst)
            row['latest'] = bool(latest) and v == latest['version']
        return sorted(rows.values(), key=lambda r: fw._sort_key(r['version']), reverse=True)

    @staticmethod
    def _refusal(mgr) -> str:
        try:
            mgr._guard_state()
        except fw.Refused as e:
            return str(e)
        return ''

    def firmware_check(self, camera: str) -> dict:
        """Fetches the vendor index, then answers firmware_status filled from it."""
        self._handle(camera)
        self.refresh_index()
        return self.firmware_status(camera)

    def _names(self, mgr) -> dict:
        reads = mgr.camera_reads()
        entries = self._entries()
        mgr.server_rows = _server_rows(entries)
        return {fw.KIND_CAMERA: mgr.camera_line(reads).name,
                fw.KIND_GIMBAL: self._gimbal_line(mgr, mgr.camera.read_gimbal(), entries)[0]}

    def firmware_flash(self, camera: str, image, confirm) -> dict:
        """Installs one listed version by row id; a server:<name>:<version> row is downloaded first."""
        h, mgr = self._manager(camera)
        origin, name, version = _split_ref(image)
        want = _confirm(confirm)
        if (name, fw.strip_v(version)) != (want[0], fw.strip_v(want[1])):
            raise FirmwareOpError(409, f'flash refused - the confirmation names {want[0]} {want[1]}, the row is '
                                       f'{name} {version}. Confirm the version shown.')
        self._preflight(camera, mgr)
        names = self._names(mgr)
        kind = fw.KIND_GIMBAL if name == names[fw.KIND_GIMBAL] else fw.KIND_CAMERA
        installed = (mgr.camera.read_version() or '') if kind == fw.KIND_CAMERA else mgr.gimbal_status().installed
        if not installed:
            raise FirmwareOpError(409, 'flash refused - installed version not read. Reopen this section.')
        direction = fw.version_direction(installed, version)
        if origin == 'server':
            line = names[kind]
            if not line:
                raise FirmwareOpError(409, f'flash refused - release line not known on {camera}. '
                                           'Flash with the vendor app.')
            if name != line:
                raise FirmwareOpError(409, fw.release_line_refusal(name, line))

            def run(job: _Job):
                job.phase = 'CHECKING'
                latest = mgr.check_server(name)
                if not isinstance(latest, fw.Image) or fw.strip_v(latest.version) != fw.strip_v(version):
                    reason = getattr(latest, 'reason', '') or f'server lists {latest.version}'
                    raise fw.FirmwareError(f'flash refused - {version} not on the server: {reason}. '
                                           'Reopen this section and select a listed version.')
                job.phase = 'DOWNLOADING'
                row = mgr.update_from_server(name, latest)
                job.image = self._row(mgr, row)
                return row, True
            image_row = {'name': name, 'version': version, 'kind': kind}
            prepare = run
        else:
            img = self._image(mgr, image)
            try:
                mgr.guard_match(img)
            except fw.Refused as e:
                raise FirmwareOpError(409, str(e)) from None
            image_row = self._row(mgr, img)
            prepare = (lambda job: (img, False))
        view = self._start(camera, h, mgr, 'flash', image_row, prepare)
        job = self._jobs.get(camera)
        if job is not None:
            job.direction, job.from_version = direction, installed
            view = job.view()
        return view

    def firmware_update_server(self, camera: str, kind: str, confirm) -> dict:
        h, mgr = self._manager(camera)
        if kind not in (fw.KIND_CAMERA, fw.KIND_GIMBAL):
            raise FirmwareOpError(400, f'flash refused - kind {kind!r} unknown. Send camera or gimbal.')
        want = _confirm(confirm)
        self._preflight(camera, mgr)
        name = self._names(mgr)[kind]
        if not name:
            raise FirmwareOpError(409, f'flash refused - no {kind} release line known on {camera}. '
                                       'Check the camera link, then reopen this section.')
        if want[0] != name:
            raise FirmwareOpError(409, f'flash refused - the confirmation names {want[0]}, the camera selects '
                                       f'{name}. Reopen this section and confirm again.')

        def run(job: _Job):
            job.phase = 'CHECKING'
            latest = mgr.check_server(name)
            if not isinstance(latest, fw.Image):
                raise fw.FirmwareError(f'flash refused - {latest.reason}. Check the internet link, then flash again.')
            if (latest.name, fw.strip_v(latest.version)) != (want[0], fw.strip_v(want[1])):
                raise fw.FirmwareError(f'flash refused - the server lists {latest.name} {latest.version}, the '
                                       f'confirmation {want[0]} {want[1]}. Reopen this section and confirm again.')
            job.phase = 'DOWNLOADING'
            row = mgr.update_from_server(name, latest)
            job.image = self._row(mgr, row)
            return row, True

        return self._start(camera, h, mgr, 'update', {'name': want[0], 'version': want[1], 'kind': kind}, run)

    def firmware_restore(self, camera: str, image, confirm) -> dict:
        h, mgr = self._manager(camera)
        img = self._image(mgr, image)
        want = _confirm(confirm)
        if (img.name, img.version) != want:
            raise FirmwareOpError(409, f'flash refused - the confirmation names {want[0]} {want[1]}, the row is '
                                       f'{img.name} {img.version}. Confirm the version shown.')
        self._preflight(camera, mgr)
        try:
            mgr.guard_match(img)
        except fw.Refused as e:
            raise FirmwareOpError(409, str(e)) from None
        return self._start(camera, h, mgr, 'restore', self._row(mgr, img), lambda job: (img, False))

    def firmware_upload(self, camera: str, path, filename: str) -> dict:
        """Stores an uploaded image unflashed, identified by sha256, zip release history or <name>-<version>.bin."""
        h, mgr = self._manager(camera)
        name = Path(str(filename or '')).name
        kind = UPLOAD_SUFFIXES.get(Path(name).suffix.lower())
        if kind is None:
            raise FirmwareOpError(400, f'upload refused - {name or "file"} is not a .zip, .pkg or .bin image. '
                                       'Choose a firmware file.')
        try:
            size = os.path.getsize(path)
            if size > UPLOAD_MAX_BYTES:
                raise FirmwareOpError(413, f'upload refused - {size} bytes, limit {UPLOAD_MAX_BYTES}. '
                                           'Choose a firmware file.')
            data = Path(path).read_bytes()
        except OSError as e:
            raise FirmwareOpError(400, f'upload refused - {name} not readable: {e.strerror}. Upload it again.')
        if not data:
            raise FirmwareOpError(400, f'upload refused - {name} is empty. Choose a firmware file.')
        sha = hashlib.sha256(data).hexdigest()
        for store in mgr.stores:
            for img in store.images:
                if img.sha256 == sha and img.size == len(data) and store.verify(img):
                    return {'camera': camera, 'image': self._row(mgr, img, self._selected(mgr)), 'stored': False}
        if Path(name).suffix.lower() == '.zip':
            version, blocks = fw.release_history(data)
            if version:
                return self._upload_camera_zip(camera, mgr, name, version, blocks, data, sha)
        m = GIMBAL_FILE_RE.match(name)
        if kind == fw.KIND_GIMBAL and m is None:
            raise FirmwareOpError(409, f'upload refused - {name} is not named <gimbal>-<version>.bin. '
                                       'Choose the vendor gimbal file.')
        if kind != fw.KIND_GIMBAL:
            raise FirmwareOpError(409, f'upload refused - {name} matches no known release. '
                                       'Choose a firmware file for this camera.')
        gname, version = m.group(1), str(float(m.group(2)))
        rel = f'{ff.FIRMWARE_DIRNAME}/{fw.KIND_GIMBAL}/{gname}/{name}'
        row = self._store_upload(mgr, name, fw.KIND_GIMBAL, gname, version, rel, data, sha)
        return {'camera': camera, 'image': self._row(mgr, row, self._selected(mgr)), 'stored': True}

    def _upload_camera_zip(self, camera, mgr, name, version, blocks, data, sha) -> dict:
        """Stores a camera zip under the one release line of the camera's model its history matches."""
        mgr.server_rows = _server_rows(self._entries())
        choice = fw.identify_camera_history(blocks, mgr.camera_lines(mgr.camera_reads().mod))
        if not choice.name:
            if choice.reason == 'matches two release lines':
                raise FirmwareOpError(409, f'upload refused - {name} matches two release lines. '
                                           'Flash with the vendor app.')
            raise FirmwareOpError(409, f'upload refused - {name} {choice.reason}. '
                                       'Choose a firmware file for this camera.')
        file = f'{version.replace(".", "_")}_{ff.CAMERA_GENERIC_FILE}'
        rel = f'{ff.FIRMWARE_DIRNAME}/{fw.KIND_CAMERA}/{choice.name}/{file}'
        row = self._store_upload(mgr, name, fw.KIND_CAMERA, choice.name, version, rel, data, sha)
        return {'camera': camera, 'image': self._row(mgr, row, self._selected(mgr)), 'stored': True}

    @staticmethod
    def _store_upload(mgr, name, kind, line, version, rel, data, sha) -> fw.Image:
        runtime = mgr.runtime
        # The name check and the append hold the store lock, so two uploads of one name cannot both store.
        with runtime.lock:
            existing = runtime.find(line, version) or mgr.manifest.find(line, version)
            if existing is not None and existing.sha256 != sha:
                raise FirmwareOpError(409, f'upload refused - {line} {version} is stored with other contents. '
                                           'Flash the stored version.')
            dest = runtime.root / rel
            if dest.exists() and existing is None:
                raise FirmwareOpError(409, f'upload refused - {dest.name} exists in {dest.parent}. '
                                           'Move it aside, then upload again.')
            dest.parent.mkdir(parents=True, exist_ok=True)
            part = dest.with_name(f'.{dest.name}.part')
            part.write_bytes(data)
            os.replace(part, dest)
            row = fw.Image(name=line, kind=kind, version=version, file=rel, url='', size=len(data),
                           sha256=sha, notes=UPLOAD_NOTE)
            runtime.append(row)
        return row

    def _selected(self, mgr) -> set:
        return {n for n in self._names(mgr).values() if n}

    def firmware_progress(self, camera: str) -> dict:
        self._handle(camera)
        job = self._jobs.get(camera)
        return job.view() if job else {'camera': camera, 'state': JOB_IDLE}

    # Jobs.

    def _preflight(self, camera: str, mgr) -> None:
        job = self._jobs.get(camera)
        if job is not None and job.state == JOB_RUNNING:
            raise FirmwareOpError(409, FLASH_RUNNING)
        try:
            mgr._guard_state()
        except fw.Refused as e:
            raise FirmwareOpError(409, str(e)) from None

    def _start(self, camera: str, h, mgr, action: str, image: dict, prepare) -> dict:
        with self._lock:
            job = self._jobs.get(camera)
            if job is not None and job.state == JOB_RUNNING:
                raise FirmwareOpError(409, FLASH_RUNNING)
            job = self._jobs[camera] = _Job(camera, action, image)
        ep = self._endpoints(camera, h)
        threading.Thread(target=self._run, args=(job, h, mgr, ep, prepare), name=f'firmware-{camera}',
                         daemon=True).start()
        return job.view()

    def _run(self, job: _Job, h, mgr, ep: dict, prepare) -> None:
        def progress(value: int, state: str) -> None:
            job.percent, job.phase = int(value), state
        try:
            image, from_server = prepare(job)
            if image.kind == fw.KIND_CAMERA:
                port = CameraFtpPushPort(ep['ip'], ftp_port=ep['ftp_port'], ctrl_port=ep['ctrl_port'],
                                         ver_port=ep['ver_port'], local_ctrl_port=ep['local_ctrl_port'],
                                         local_ver_port=ep['local_ver_port'],
                                         default_video_ip=ep['default_video_ip'], timing=ep.get('ftp_timing'))
            else:
                port = GimbalAtPort(ep['ip'], ep['gimbal_port'], ep['gimbal_kind'])
            timing = dict(ep.get('timing') or {})
            link = self._model_link(h)
            if image.kind == fw.KIND_GIMBAL:
                timing = {k: v for k, v in timing.items() if k in ('retry_s', 'enter_wait_s')}
            else:
                timing = {k: v for k, v in timing.items() if k not in ('retry_s', 'enter_wait_s')}
                shared = self._shared_factory(job.camera, ep)
                if shared and link:
                    timing.update(shared_ip=shared, models_at=lambda ip: self.models_at(ip, link[1]))
            with port:
                result = mgr.push(image, port, from_server=from_server, progress=progress, **timing)
            job.result = {'version': result.version, 'verified': result.verified, 'detail': result.detail}
            note = ''
            if result.verified and image.kind == fw.KIND_CAMERA:
                self._remember_line(job.camera, result.model or mgr.camera.read_model(),
                                    fw.LineChoice(image.name, 'flash'), result.version)
                job.result['address'], note = self._move_home(job, h, ep, result, link)
            job.state, job.percent = JOB_DONE, 100
            job.phase = 'VERIFIED' if result.verified else 'UNVERIFIED'
            text = (f'{image.name} {image.version}  installed{note}'
                    if result.verified else f'{image.name} {image.version}  unverified: {result.detail}')
            job.message = note.removeprefix('; ') if result.verified else text
            log.info(f'firmware {job.camera}  {text}')
        except Exception as e:  # the job reports every failure; nothing propagates out of the thread
            job.state = JOB_FAILED
            job.message = str(e) or type(e).__name__
            if isinstance(e, fw.UpgradeError):
                job.result = {'code': e.code, 'started': e.started}
            log.warning(f'firmware {job.camera}  {job.action} failed: {job.message}')
        finally:
            job.finished = _now_unix()

    @staticmethod
    def _model_link(h) -> tuple:
        """(kind, port) of the camera's model read where it is UDP, the link two cameras on one address answer on."""
        cam = h.camera
        link = identity.model_link(getattr(h, 'profile', None), port=getattr(cam, 'port', None),
                                   kind=getattr(cam, 'transport_kind', None))
        return link if link and link[0] == 'udp' else ()

    def _shared_factory(self, name: str, ep: dict) -> str:
        """The factory address while another configured camera uses it and this camera does not; '' otherwise."""
        factory = ep.get('default_video_ip') or ''
        if not factory or ep['ip'] == factory:
            return ''
        cams = getattr(self.context, 'cameras', None) or {}
        held = any(str(getattr(other.camera, 'ip', '')) == factory for n, other in cams.items() if n != name)
        return factory if held else ''

    def _move_home(self, job: _Job, h, ep: dict, result: fw.PushResult, link: tuple) -> tuple:
        """(address, job note) after a verified update; a camera reset to another address is moved back."""
        home, there = ep['ip'], result.host
        if not there or there == home:
            return home, ''
        models = self.models_at(there, link[1]) if link else ()
        if len(models) == 1 and identity.model_key(models[0]) == identity.model_key(result.model):
            job.phase = 'RESTORING'
            cam = h.camera
            try:
                self.change(there, home, h.profile, model=models[0], port=getattr(cam, 'port', None),
                            kind=getattr(cam, 'transport_kind', None))
                log.info(f'firmware {job.camera}  address {home} restored from {there}')
                return home, ''
            except address_change.AddressChangeError as e:
                log.warning(f'firmware {job.camera}  address {home} not restored: {e}')
        return there, '; ' + RESET_TEXT.format(ip=there)


def _server_rows(entries: Optional[list]) -> list:
    """The kept index entries as server images; their versions join the release lines."""
    rows = []
    for entry in entries or ():
        img, _reason = ff.image_from_entry(entry)
        if img is not None:
            rows.append(img)
    return rows


def _split_ref(image_ref) -> list:
    """[origin, name, version] of a version row id."""
    if not isinstance(image_ref, str) or image_ref.count(':') < 2:
        raise FirmwareOpError(400, f'flash refused - {image_ref!r} is not a listed version. '
                                   'Select a version.')
    return image_ref.split(':', 2)


def _confirm(confirm) -> tuple:
    if not isinstance(confirm, dict) or not confirm.get('name') or not confirm.get('version'):
        raise FirmwareOpError(400, 'flash refused - confirmation missing. Confirm the version shown.')
    return str(confirm['name']), str(confirm['version'])


def _model_of(h) -> str:
    profile = getattr(h, 'profile', None)
    return str(getattr(profile, 'model', '') or '')


_SERVICES: dict = {}
_SERVICES_LOCK = threading.Lock()


def service_for(context) -> FirmwareService:
    """The context's own FirmwareService (attribute firmware), else one made on first use for it."""
    own = getattr(context, 'firmware', None)
    if isinstance(own, FirmwareService):
        return own
    with _SERVICES_LOCK:
        svc = _SERVICES.get(id(context))
        if svc is None or svc.context is not context:
            svc = _SERVICES[id(context)] = FirmwareService(context)
        return svc
