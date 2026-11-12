"""This module checks, updates, restores and pushes the firmware of Skydroid cameras and gimbals."""

import base64
import binascii
import hashlib
import io
import json
import logging
import math
import os
import re
import struct
import threading
import time
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, NamedTuple, Optional, Protocol, Tuple

from .identity import model_key
from .tools import firmware_fetch as ff

log = logging.getLogger('skydroid_cam_bridge.firmware')

# Camera FTP upload and AT upgrade channel.
CAM_CTRL_UDP_PORT = 12580
CAM_VER_UDP_PORT = 5000
CAM_FTP_PORT = 21
CAM_FTP_USER = 'root'
CAM_FTP_PASSWORD = 'solokey'
CAM_TARGET_PKG = 'upgrade.pkg'
CAM_TARGET_ZIP = 'update.zip'
CAM_DEFAULT_VIDEO_IP = '192.168.144.108'
CAM_CMD_INFO = 'AT+INFO\r\n'
CAM_CMD_VER_POLL = '#TPUD2rVER0051\r\n'
CAM_VER_REPLY_START = 10
CAM_VER_REPLY_END = 16
FTP_CHUNK = 1024
FTP_ATTEMPTS = 3
REBOOT_WAIT_MS = 30000
POLL_PERIOD_MS = 1000
POLL_DEADLINE_MS = 600000            # bound on the version poll after a flash
AT_UPGRADE_TIMEOUT_MS = 18000
ZIP_VERSION_ENTRY = 'version'

# Gimbal AT block transfer.
GIMBAL_FRAME_SIZE = 256
GIMBAL_FRAME_HEADER = 'AT+UPDATA -f%05d -n%03d -d'
GIMBAL_PAD_BYTE = 0xFF
GIMBAL_RETRY_MS = 2000
GIMBAL_ENTER_WAIT_MS = 1000
GIMBAL_CMD_VER = 'AT+VER -?'
GIMBAL_CMD_BOOT = 'AT+VER -b1'
GIMBAL_CMD_KEY = 'AT+VER -k123456'
GIMBAL_ACK_BOOT = 'AT+KEY\r'
GIMBAL_ACK_KEY = 'AT+OK\r'
GIMBAL_ACK_BLOCK_OK = 'AT+OK -n'
GIMBAL_ACK_BLOCK_ERR = 'AT+ERR -n'
GIMBAL_VERSION_PREFIX = 'AT+OK -b'
GIMBAL_VERSION_SCALE = 10.0
GIMBAL_HANDSHAKE_RETRIES = 50        # bound on the boot-mode handshake
GIMBAL_BLOCK_RESEND_MAX = 50         # bound on the resends of one block
GIMBAL_TRANSFER_DEADLINE_MS = 900000  # bound on the whole image transfer

# SD card gate before a camera push.
SD_RULE_ANY = 'total or remaining non-zero'
SD_RULE_BOTH = 'total and remaining non-zero'
SD_RULES = {'C13': SD_RULE_ANY, 'C13_1.1.0': SD_RULE_ANY, 'C14': SD_RULE_ANY,
            'C14PRO': SD_RULE_ANY, 'C14LITE': SD_RULE_ANY, 'C11': SD_RULE_BOTH,
            'C12': SD_RULE_BOTH, 'C12PRO': SD_RULE_BOTH}

# Models whose productName depends on the AI halVer read.
HAL_VERSION_MODELS = ('C12', 'C13', 'C01', 'C01PRO')

# Error codes.
ERR_UPGRADE = 5000
ERR_CONNECT = 5001
ERR_TRANSFER = 5002
ERR_RESPONSE_TIMEOUT = 5003
ERR_RESPONSE_NO = 5004
ERR_TARGET_VERSION = 5005

KIND_CAMERA = 'camera'
KIND_GIMBAL = 'gimbal'

_REBOOT_HINT = 'Wait for the camera to restart, then reopen this section.'
_BOOT_HINT = 'Gimbal in boot mode. Flash the same version again.'


class FirmwareError(Exception):
    """Any firmware routine failure."""


class Refused(FirmwareError):
    """A push the guards reject. condition names which guard; the way out is in the message."""

    def __init__(self, condition: str, message: str):
        super().__init__(message)
        self.condition = condition


class VerifyError(FirmwareError):
    """A size or sha256 check that did not match."""


class UpgradeError(FirmwareError):
    """The device rejected or did not confirm the image; started is True once it may be applying it."""

    def __init__(self, code: int, message: str, started: bool = False):
        super().__init__(message)
        self.code = code
        self.started = started


class OfflineResult:
    """A check-for-updates result when the index was not reached; it is falsy."""

    def __init__(self, reason: str):
        self.reason = reason

    def __bool__(self) -> bool:
        return False

    def __repr__(self) -> str:
        return f'OfflineResult({self.reason!r})'


# Ports: the caller supplies these; the routine never opens a socket itself.

class CameraSide(Protocol):
    """Reads and vehicle state for one camera; a failed read returns None, an empty halVer ''."""

    def read_model(self) -> Optional[str]: ...        # MOD
    def read_version(self) -> Optional[str]: ...       # VER
    def read_hardware(self) -> Optional[str]: ...      # HWV
    def read_hal_version(self) -> Optional[str]: ...   # AI halVer
    def read_c10_version(self) -> Optional[str]: ...   # C10 Pro AT+INFO version
    def read_sd_capacity(self) -> Optional[Tuple[int, int]]: ...  # (total, remaining)
    def read_gimbal(self) -> Optional['GimbalReport']: ...
    def is_armed(self) -> Optional[bool]: ...          # None when the armed state is unknown
    def is_recording(self) -> bool: ...
    def is_link_up(self) -> bool: ...


class CameraPushPort(Protocol):
    """FTP, AT control and VER channels to one camera; recv returns (local port, datagram, sender) or None."""

    ip: str

    def ftp_login(self) -> None: ...
    def ftp_store(self, target: str, data: bytes, progress: Callable[[int, int], None]) -> None: ...
    def ftp_close(self) -> None: ...
    def send_control(self, line: str) -> None: ...
    def send_top(self, line: str) -> None: ...
    def recv(self, timeout_s: float) -> Optional[Tuple[int, str, str]]: ...


class GimbalPushPort(Protocol):
    """AT channel to one gimbal; recv_at returns one reply line with its CR and without LF, or None."""

    def send_at(self, line: str) -> None: ...
    def send_frame(self, frame: bytes) -> None: ...
    def recv_at(self, timeout_s: float) -> Optional[str]: ...


@dataclass(frozen=True)
class Download:
    data: bytes
    content_length: Optional[int]
    last_modified: str = ''
    content_md5: str = ''


def md5_matches(data: bytes, content_md5: str) -> bool:
    """True when content_md5, base64 or hex of the MD5 digest, is the digest of data."""
    text = str(content_md5 or '').strip()
    digest = hashlib.md5(bytes(data)).digest()
    if re.fullmatch(r'[0-9A-Fa-f]{32}', text):
        return text.lower() == digest.hex()
    try:
        return base64.b64decode(text, validate=True) == digest
    except (binascii.Error, ValueError):
        return False


class IndexFetcher(Protocol):
    """Fetch of the vendor index and of an image. Raises on any network failure."""

    def fetch(self, url: str, timeout_s: float) -> bytes: ...
    def download(self, url: str, timeout_s: float) -> Download: ...


@dataclass(frozen=True)
class GimbalReport:
    name: str
    version: float


@dataclass(frozen=True)
class Image:
    """One manifest entry. file is relative to the root of its store (firmware/<kind>/<name>/<file>)."""

    name: str
    kind: str
    version: str
    file: str
    url: str
    size: int
    sha256: str
    last_modified: str = ''
    notes: str = ''

    @classmethod
    def from_dict(cls, d: dict) -> 'Image':
        return cls(name=d['name'], kind=d['kind'], version=d['version'],
                   file=d['file'], url=d['url'], size=int(d['size']),
                   sha256=d['sha256'], last_modified=d.get('last_modified', ''),
                   notes=d.get('notes', ''))

    def to_dict(self) -> dict:
        return {'name': self.name, 'kind': self.kind, 'version': self.version,
                'file': self.file, 'url': self.url, 'size': self.size,
                'sha256': self.sha256, 'last_modified': self.last_modified,
                'notes': self.notes}


def _file_digest(path, h):
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h


def sha256_file(path: Path) -> str:
    return _file_digest(path, hashlib.sha256()).hexdigest()


def md5_upper(data) -> str:
    """MD5 of the whole image (bytes or a path) as uppercase hex."""
    if isinstance(data, (bytes, bytearray)):
        return hashlib.md5(data).hexdigest().upper()
    return _file_digest(data, hashlib.md5()).hexdigest().upper()


def expected_zip_version(data) -> str:
    """Zip entry 'version' content, else the first entry starting with V, else empty."""
    src = io.BytesIO(data) if isinstance(data, (bytes, bytearray)) else data
    try:
        with zipfile.ZipFile(src) as z:
            names = z.namelist()
            if ZIP_VERSION_ENTRY in names:
                return z.read(ZIP_VERSION_ENTRY).decode('utf-8', 'replace').strip()
            for n in names:
                base = n.rsplit('/', 1)[-1]
                if base[:1].upper() == 'V':
                    return base
    except (zipfile.BadZipFile, OSError):
        return ''
    return ''


def strip_v(version) -> str:
    """The version text without surrounding blanks and without one leading V before a digit."""
    text = str(version if version is not None else '').strip()
    if text[:1] in ('V', 'v') and text[1:2].isdigit():
        return text[1:]
    return text


def reply_has_version(reply: str, want: str) -> bool:
    """True when want is empty or the reply contains want as a whole version token, case and leading V ignored."""
    if not want:
        return True
    core = strip_v(want)
    pattern = r'(?<![0-9A-Za-z.])[Vv]?' + re.escape(core) + r'(?![0-9]|\.[0-9])'
    return re.search(pattern, reply, re.IGNORECASE) is not None


def decode_ver_reply(reply: str) -> str:
    """Version text of a '#TP' VER reply; an unparseable reply is returned whole."""
    s = reply[CAM_VER_REPLY_START:CAM_VER_REPLY_END]
    if len(reply) < CAM_VER_REPLY_END:
        return reply
    if '.' in s:
        return s
    try:
        return f'{int(s[0:2], 16)}.{int(s[2:4], 16)}.{int(s[4:6], 16)}'
    except ValueError:
        return reply


class Manifest:
    """A firmware/manifest.json and the images under the same firmware directory."""

    def __init__(self, path: Path, data: dict, images: list, read_only: bool = False):
        self.path = Path(path)
        self.base_dir = self.path.parent
        self.root = self.base_dir.parent
        self.source = data.get('source', '')
        self.read_only = bool(read_only)
        self._raw = data
        self.images = list(images)

    @classmethod
    def load(cls, path, read_only: bool = False) -> 'Manifest':
        path = Path(path)
        data = json.loads(path.read_text(encoding='utf-8'))
        images = [Image.from_dict(d) for d in data.get('images', [])]
        return cls(path, data, images, read_only=read_only)

    @classmethod
    def open_runtime(cls, folder, source: str = ff.INDEX_URL) -> 'Manifest':
        """The writable store <folder>/manifest.json, created empty; rows resolve above a folder named firmware."""
        folder = Path(folder)
        if folder.name != ff.FIRMWARE_DIRNAME:
            raise FirmwareError(f'runtime store {folder} is not named {ff.FIRMWARE_DIRNAME}; '
                                f'use <workspace>/run_logs/{ff.FIRMWARE_DIRNAME}')
        path = folder / 'manifest.json'
        if path.is_file():
            return cls.load(path)
        folder.mkdir(parents=True, exist_ok=True)
        data = {'source': source, 'fetched': '', 'images': []}
        tmp = path.with_name(f'.{path.name}.part')
        tmp.write_text(json.dumps(data, indent=1), encoding='utf-8')
        os.replace(tmp, path)
        return cls(path, data, [])

    def rows(self, name: str) -> list:
        return [img for img in self.images if img.name == name]

    def by_name(self, name: str) -> Optional[Image]:
        """Newest stored version of name by compare_versions; the last row when versions do not parse."""
        rows = self.rows(name)
        if not rows:
            return None
        try:
            best = rows[0]
            for img in rows[1:]:
                if compare_versions(img.version, best.version) >= 0:
                    best = img
            return best
        except ValueError:
            return rows[-1]

    def find(self, name: str, version: str) -> Optional[Image]:
        for img in self.images:
            if img.name == name and img.version == version:
                return img
        return None

    def for_kind(self, kind: str) -> list:
        return [img for img in self.images if img.kind == kind]

    def path_of(self, image: Image) -> Path:
        return self.root / image.file

    def contains(self, path: Path) -> bool:
        try:
            Path(path).resolve().relative_to(self.base_dir.resolve())
            return True
        except ValueError:
            return False

    def read_verified(self, image: Image) -> Optional[bytes]:
        """The stored bytes when the file is under the firmware directory and its size and sha256 match."""
        p = self.path_of(image)
        if not self.contains(p) or not p.is_file():
            return None
        data = p.read_bytes()
        if len(data) != image.size or hashlib.sha256(data).hexdigest() != image.sha256:
            return None
        return data

    def verify(self, image: Image) -> bool:
        """True when the stored file exists and its size and sha256 match the manifest."""
        p = self.path_of(image)
        if not self.contains(p) or not p.is_file() or p.stat().st_size != image.size:
            return False
        return sha256_file(p) == image.sha256

    def append(self, image: Image) -> None:
        """Replace the row with the same name and version, else insert after the last row of that name."""
        if self.read_only:
            raise FirmwareError(f'manifest {self.path} is read-only at runtime; '
                                'store new images in run_logs/firmware')
        same = [i for i, img in enumerate(self.images)
                if img.name == image.name and img.version == image.version]
        if same:
            self.images[same[0]] = image
        else:
            last = max((i for i, img in enumerate(self.images) if img.name == image.name),
                       default=None)
            if last is None:
                self.images.append(image)
            else:
                self.images.insert(last + 1, image)
        out = dict(self._raw)
        out['images'] = [img.to_dict() for img in self.images]
        tmp = self.path.with_name(f'.{self.path.name}.part')
        tmp.write_text(json.dumps(out, indent=1, ensure_ascii=False), encoding='utf-8')
        os.replace(tmp, self.path)
        self._raw = out


# Selection.

def compare_versions(local: str, server: str) -> int:
    """-1, 0 or 1 by dotted integer parts, leading V ignored; raises ValueError on a non-numeric part."""
    a = [int(p) for p in strip_v(local).split('.')]
    b = [int(p) for p in strip_v(server).split('.')]
    n = max(len(a), len(b))
    a += [0] * (n - len(a))
    b += [0] * (n - len(b))
    for x, y in zip(a, b):
        if x != y:
            return -1 if x < y else 1
    return 0


def version_direction(installed: str, target: str) -> str:
    """upgrade, downgrade or reinstall from the installed version to the target; '' when either is unreadable."""
    try:
        c = compare_versions(installed, target)
    except ValueError:
        try:
            a, b = float(strip_v(installed)), float(strip_v(target))
        except ValueError:
            return ''
        c = (a > b) - (a < b)
    return {-1: 'upgrade', 0: 'reinstall', 1: 'downgrade'}[c]


# Release lines: the model reply's line base; a line is the base itself or the base, '_' and a suffix.
LINE_BASES = {
    'C12': 'C12Camera', 'C13': 'C13Camera', 'C13_1.1.0': 'C13Camera', 'C01': 'C01Camera', 'C01PRO': 'C01PROCamera',
    'C10P': 'C10Pro', 'C10Pro_1.1.0': 'C10Pro', 'C11': 'C11Camera', 'C12PRO': 'C12PROCamera', 'C14': 'C14Camera',
    'C14PRO': 'C14PROCamera', 'C14LITE': 'C14LITECamera', 'C20': 'C20Camera',
}
# Models whose line the camera names by its model reply alone.
ONE_LINE_MODELS = frozenset({'C11', 'C12PRO', 'C14', 'C14PRO', 'C14LITE', 'C20', 'C13_1.1.0', 'C10P', 'C10Pro_1.1.0'})
_HISTORY_HEADER = re.compile(r'^\s*[Vv]?(\d+\.\d+\.\d+)\s*$')
_HISTORY_RULE = re.compile(r'^\s*=+\s*$')
_HISTORY_ENTRY = re.compile(r'(?:^|/)SOFTWAREVER_[Vv]?(\d+\.\d+\.\d+)\.txt$')


@dataclass(frozen=True)
class LineChoice:
    """The release line of a camera, what decided it (hardware, model, version, remembered, history, flash)
    or why none."""
    name: str
    source: str
    reason: str = ''


def model_lines(mod: Optional[str], names) -> list:
    """Release line names of the model among names."""
    base = LINE_BASES.get(mod or '')
    if not base:
        return []
    return sorted({n for n in names if n == base or n.startswith(base + '_')})


def release_history(src) -> tuple:
    """(version, [(version, notes)]) of a camera zip's release history; ('', []) without one or for a non-zip."""
    try:
        zf = zipfile.ZipFile(io.BytesIO(src) if isinstance(src, (bytes, bytearray)) else src)
    except (zipfile.BadZipFile, OSError, TypeError):
        return '', []
    with zf:
        entry = next((n for n in zf.namelist() if _HISTORY_ENTRY.search(n)), None)
        if entry is None:
            return '', []
        version = _HISTORY_ENTRY.search(entry).group(1)
        text = zf.read(entry).decode('utf-8', 'replace')
    blocks: list = []
    for line in text.splitlines():
        m = _HISTORY_HEADER.match(line)
        if m:
            blocks.append([m.group(1), []])
        elif blocks and line.strip() and not _HISTORY_RULE.match(line):
            blocks[-1][1].append(' '.join(line.split()))
    return version, [(v, ' '.join(notes)) for v, notes in blocks]


def select_camera_line(reads, installed: Optional[str], lines: dict, remembered: Optional[dict] = None) -> LineChoice:
    """The camera's release line by vendor identity, else its installed version, else a remembered line."""
    mod = getattr(reads, 'mod', None)
    if not mod:
        return LineChoice('', '', 'model not read')
    if mod in ONE_LINE_MODELS or (mod in HAL_VERSION_MODELS and getattr(reads, 'hal', None)):
        name = camera_product_name(mod, hwv=getattr(reads, 'hwv', None), hal_ver=getattr(reads, 'hal', None),
                                   c10_cam_version=getattr(reads, 'c10', None))
        if not name or name not in lines:
            return LineChoice('', '', f'{name or mod} has no known release line')
        return LineChoice(name, 'hardware' if mod in HAL_VERSION_MODELS else 'model')
    if not installed:
        return LineChoice('', '', 'installed version not read')
    v = strip_v(installed)
    holding = [n for n, line in lines.items() if any(_version_equal(v, x) for x in line.get('versions', ()))]
    unknown_above = [n for n, line in lines.items() if not line.get('history') and n not in holding
                     and _at_or_above(line.get('newest', ''), v)]
    if len(holding) == 1 and not unknown_above:
        return LineChoice(holding[0], 'version')
    if remembered and remembered.get('model') == mod and _version_equal(str(remembered.get('version', '')), v):
        name = remembered.get('line', '')
        line = lines.get(name)
        if line is not None and (name in holding or not line.get('history')):
            return LineChoice(name, 'remembered')
    if len(holding) > 1:
        return LineChoice('', '', f'{v} is in two release lines')
    if unknown_above:
        return LineChoice('', '', f'{v} release line unknown')
    return LineChoice('', '', f'{v} is in no known release line')


def _at_or_above(newest: str, v: str) -> bool:
    try:
        return bool(newest) and compare_versions(newest, v) >= 0
    except ValueError:
        return False


def identify_camera_history(blocks: list, lines: dict) -> LineChoice:
    """The one stored line whose history starts at the zip's first version and agrees on every shared version."""
    if not blocks:
        return LineChoice('', '', 'no release history')
    first = blocks[0][0]
    notes = dict(blocks)
    matches = []
    for name, line in lines.items():
        hist = line.get('blocks') or []
        if not hist or hist[0][0] != first:
            continue
        if all(notes[v] == n for v, n in hist if v in notes):
            matches.append(name)
    if len(matches) == 1:
        return LineChoice(matches[0], 'history')
    return LineChoice('', '', 'matches two release lines' if matches else 'matches no stored image')


def fetch_index(fetcher, source: str, timeout_s: float) -> object:
    """The vendor index at source as a list, or an OfflineResult."""
    if fetcher is None:
        return OfflineResult('no server access')
    try:
        raw = fetcher.fetch(source, timeout_s)
    except Exception as e:
        return OfflineResult(f'index not reached: {e}')
    try:
        index = json.loads(raw)
    except Exception as e:
        return OfflineResult(f'index not parsed: {e}')
    if not isinstance(index, list):
        return OfflineResult(f'index not parsed: {type(index).__name__}, expected a list')
    return index


def server_entry(index: list, name: str):
    """The index entry named name as an ff.Image: the first camera match, the last gimbal match; else None."""
    best = None
    for entry in index:
        img, _reason = ff.image_from_entry(entry)
        if img is None or img.name != name:
            continue
        if img.kind == KIND_CAMERA:
            if best is None:
                best = img
        else:
            best = img
    return best


def server_names(index: list, kind: str) -> set:
    """Names of the index entries of one kind."""
    out = set()
    for entry in index or ():
        img, _reason = ff.image_from_entry(entry)
        if img is not None and img.kind == kind:
            out.add(img.name)
    return out


def camera_update_offered(local: str, server: str) -> bool:
    """True when local is non-empty, differs from server, and is older."""
    if not strip_v(local):
        return False
    if strip_v(local).upper() == strip_v(server).upper():
        return False
    try:
        return compare_versions(local, server or '0.0.0') == -1
    except ValueError:
        return False


def gimbal_update_offered(local: float, server: str) -> bool:
    """True when the local gimbal version is below the entry version."""
    try:
        return float(local) < float(server)
    except (TypeError, ValueError):
        return False


_PRODUCT_NAMES = {'C11': 'C11Camera', 'C12PRO': 'C12PROCamera', 'C13_1.1.0': 'C13Camera_1.1.0', 'C14': 'C14Camera',
                  'C14PRO': 'C14PROCamera', 'C14LITE': 'C14LITECamera', 'C20': 'C20Camera'}


def camera_product_name(mod: Optional[str], *, hwv: Optional[str] = None,
                        hal_ver: Optional[str] = None,
                        c10_cam_version: Optional[str] = None) -> Optional[str]:
    """The index productName for the camera reads, or None when the reads name no entry."""
    if mod == 'C10P':
        return 'C10Pro' if c10_cam_version else None
    if mod == 'C10Pro_1.1.0':
        return f'C10Pro_{hwv}' if hwv else None
    if mod == 'C12':
        return f'C12Camera_{hal_ver}' if hal_ver else 'C12Camera'
    if mod == 'C13':
        return 'C13Camera_1.1.0' if hal_ver == '1.0.0' else 'C13Camera'
    if mod == 'C01':
        return f'C01Camera_{hal_ver}' if hal_ver else 'C01Camera'
    if mod == 'C01PRO':
        return f'C01PROCamera_{hal_ver}' if hal_ver else None
    return _PRODUCT_NAMES.get(mod)


def select_gimbal_entry(images: list, name: str) -> Optional[Image]:
    """The last gimbal entry whose name matches exactly, or None."""
    found = None
    for img in images:
        if img.kind == KIND_GIMBAL and img.name == name:
            found = img
    return found


def sd_capacity_ok(mod: Optional[str], capacity: Optional[Tuple[int, int]]) -> bool:
    """True when the SD card passes the push gate; models outside SD_RULES always pass."""
    rule = SD_RULES.get(mod or '')
    if rule is None:
        return True
    if capacity is None:
        return False
    total, remaining = capacity
    if rule == SD_RULE_ANY:
        return not (total == 0 and remaining == 0)
    return total > 0 and remaining > 0


def camera_push_target(mod: Optional[str], hwv: Optional[str], from_server: bool) -> str:
    """The file a camera push stores on the camera."""
    if (from_server and mod and mod.startswith('C10') and not hwv) or (not from_server and mod == 'C10P'):
        return CAM_TARGET_PKG
    return CAM_TARGET_ZIP


# Camera push routine.

class VersionAnswer(NamedTuple):
    """The version reply that decided a push and the address it came from."""

    text: str
    host: str


def push_camera_image(port: CameraPushPort, data: bytes, target: str,
                      expected_version: str,
                      progress: Optional[Callable[[int, str], None]] = None,
                      reboot_wait_s: float = REBOOT_WAIT_MS / 1000.0,
                      poll_period_s: float = POLL_PERIOD_MS / 1000.0,
                      poll_deadline_s: float = POLL_DEADLINE_MS / 1000.0,
                      upgrade_timeout_s: float = AT_UPGRADE_TIMEOUT_MS / 1000.0,
                      clock: Callable[[], float] = time.monotonic, shared_ip: str = '',
                      model_at: Optional[Callable[[], bool]] = None) -> VersionAnswer:
    """Upload and apply a verified camera image; returns the reply that confirms the expected version."""
    if not data:
        raise UpgradeError(ERR_UPGRADE, 'flash refused - image empty. Select a version.')
    md5 = md5_upper(bytes(data))
    _emit(progress, 1, 'INITIALIZING')

    try:
        port.ftp_login()
    except Exception as e:
        _close(port)
        raise UpgradeError(ERR_CONNECT, f'flash failed - camera login: {e}. Check the camera link, then flash again.') from e
    try:
        def on_bytes(sent: int, total: int) -> None:
            pct = int(sent / total * 100) if total else 100
            p = int(99 * pct / 100)
            _emit(progress, int(p / 100 * 96) + 1, 'TRANSFERRING')
        port.ftp_store(target, bytes(data), on_bytes)
    except Exception as e:
        raise UpgradeError(ERR_TRANSFER, f'flash failed - upload to the camera: {e}. Flash again.') from e
    finally:
        _close(port)
    _emit(progress, 98, 'TRANSFER_SUCCESS')

    try:
        port.send_control(f'AT+UPGRADE/{md5}/{target}\r\n')
    except Exception as e:
        raise UpgradeError(ERR_UPGRADE, f'flash failed - install request not sent: {e}. Flash again.') from e

    end = clock() + upgrade_timeout_s
    while True:
        left = end - clock()
        if left <= 0:
            raise UpgradeError(ERR_RESPONSE_TIMEOUT,
                               f'flash failed - no install answer. {_REBOOT_HINT}',
                               started=True)
        got = port.recv(left)
        if got is None:
            continue
        chan, reply, _ = got
        up = reply.upper()
        if chan != CAM_CTRL_UDP_PORT or 'AT+UPGRADE' not in up:
            continue
        if 'OK' not in up:
            raise UpgradeError(ERR_RESPONSE_NO, f'flash refused - the camera refused the image: {reply.strip()}. '
                               'Select a version.')
        break
    _emit(progress, 99, 'UPGRADING')

    # The first version reply on either channel decides the push.
    _sleep(reboot_wait_s, clock)
    deadline = clock() + poll_deadline_s
    while clock() < deadline:
        _send_quiet(port.send_control, CAM_CMD_INFO)
        _send_quiet(port.send_top, CAM_CMD_VER_POLL)
        tick = min(deadline, clock() + poll_period_s)
        while True:
            left = tick - clock()
            if left <= 0:
                break
            got = port.recv(left)
            if got is None:
                break
            chan, reply, host = got
            up = reply.upper()
            if chan == CAM_CTRL_UDP_PORT and 'AT+INFO' in up:
                seen = reply
            elif chan == CAM_VER_UDP_PORT and '#TP' in up and 'VER' in up:
                seen = decode_ver_reply(reply)
            else:
                continue
            matches = reply_has_version(seen, expected_version)
            # Another camera answers on shared_ip too: its reply counts only with the version and the flashed model.
            if shared_ip and host == shared_ip and not (matches and model_at is not None and model_at()):
                continue
            if matches:
                _emit(progress, 100, 'UPGRADE_SUCCESS')
                return VersionAnswer(seen.strip(), host)
            raise UpgradeError(ERR_TARGET_VERSION,
                               f'flash failed - camera reports {seen.strip()!r}, expected {expected_version}. '
                               f'{_REBOOT_HINT}', started=True)
    raise UpgradeError(ERR_RESPONSE_TIMEOUT,
                       f'flash failed - no version answer in {poll_deadline_s:.0f} s. {_REBOOT_HINT}', started=True)


def _close(port) -> None:
    try:
        port.ftp_close()
    except Exception as e:  # a close failure after the upload never decides the push
        log.warning('FTP close  %s', e)


def _send_quiet(send, line: str) -> None:
    try:
        send(line)
    except OSError as e:  # UDP sends raise ConnectionRefusedError while the camera reboots
        log.debug('poll send  %s', e)


# Gimbal push routine.

def gimbal_frame(data: bytes, file_len: int, block: int) -> bytes:
    """One 286-byte block: 26-byte header, 256 payload padded 0xFF, 2-byte sum, CR LF."""
    start = block * GIMBAL_FRAME_SIZE
    payload = bytearray(data[start:start + GIMBAL_FRAME_SIZE])
    payload += bytes([GIMBAL_PAD_BYTE]) * (GIMBAL_FRAME_SIZE - len(payload))
    header = (GIMBAL_FRAME_HEADER % (file_len, block)).encode('ascii')
    checksum = sum(payload) & 0xFFFF
    return bytes(header) + bytes(payload) + struct.pack('>H', checksum) + b'\r\n'


def gimbal_is_version(reply: str, b: int) -> bool:
    """True when the reply is a gimbal version report with boot flag b."""
    if not reply.startswith(GIMBAL_VERSION_PREFIX):
        return False
    return re.fullmatch(f'-b{b} -h(.*) -v(.*)', reply[6:].replace('\r', ''), re.S) is not None


def _block_index(ack: str) -> Optional[int]:
    m = re.search(r'-n\s*(\d+)', ack)
    return int(m.group(1)) if m else None


def push_gimbal_image(port: GimbalPushPort, data: bytes,
                      progress: Optional[Callable[[int, str], None]] = None,
                      retry_s: float = GIMBAL_RETRY_MS / 1000.0,
                      enter_wait_s: float = GIMBAL_ENTER_WAIT_MS / 1000.0,
                      max_retries: int = GIMBAL_HANDSHAKE_RETRIES,
                      block_resend_max: int = GIMBAL_BLOCK_RESEND_MAX,
                      deadline_s: float = GIMBAL_TRANSFER_DEADLINE_MS / 1000.0,
                      clock: Callable[[], float] = time.monotonic) -> None:
    """Handshake the gimbal into boot mode, then send 256-byte blocks until each is acked."""
    if not data:
        raise UpgradeError(ERR_UPGRADE, 'flash refused - image empty. Select a version.')
    _handshake_until(port, GIMBAL_CMD_VER,
                     lambda r: gimbal_is_version(r.replace('-b1', '-b0'), 0), None,
                     retry_s, max_retries, clock, 'version read', False)
    _handshake_until(port, GIMBAL_CMD_BOOT, lambda r: r.rstrip('\n') == GIMBAL_ACK_BOOT, None,
                     retry_s, max_retries, clock, 'enter boot', True)
    _handshake_until(port, GIMBAL_CMD_KEY, lambda r: r.rstrip('\n') == GIMBAL_ACK_KEY, None,
                     retry_s, max_retries, clock, 'send key', True)
    _sleep(enter_wait_s, clock)
    _handshake_until(port, GIMBAL_CMD_VER, lambda r: gimbal_is_version(r, 1),
                     lambda r: gimbal_is_version(r, 0),
                     retry_s, max_retries, clock, 'confirm boot', True)

    file_len = len(data)
    total = math.ceil(file_len / GIMBAL_FRAME_SIZE)
    end = clock() + deadline_s
    block = 0
    sends = 0
    while block < total:
        if clock() >= end:
            raise UpgradeError(ERR_RESPONSE_TIMEOUT,
                               f'flash failed - gimbal block {block} of {total} past the transfer deadline '
                               f'{deadline_s:.0f} s. {_BOOT_HINT}', started=True)
        if sends >= block_resend_max:
            raise UpgradeError(ERR_RESPONSE_TIMEOUT,
                               f'flash failed - gimbal block {block} of {total} unanswered after {sends} sends. '
                               f'{_BOOT_HINT}', started=True)
        _emit(progress, int(block / total * 100), 'UPGRADING')
        port.send_frame(gimbal_frame(data, file_len, block))
        sends += 1
        window = clock() + retry_s
        while True:
            ack = port.recv_at(max(0.0, window - clock()))
            if ack is None:
                break
            if GIMBAL_ACK_BLOCK_OK in ack:
                n = _block_index(ack)
                if n is None or n == block:
                    block += 1
                    sends = 0
                    break
            elif GIMBAL_ACK_BLOCK_ERR in ack:
                n = _err_block(ack, block, total)
                if n != block:
                    block, sends = n, 0
                break
            if clock() >= window:
                break
    _emit(progress, 100, 'UPGRADE_SUCCESS')


def _err_block(ack: str, block: int, total: int) -> int:
    """The block to resend after AT+ERR: the reported one, else the current one; raises when outside the image."""
    n = _block_index(ack)
    if n is None:
        return block
    if not 0 <= n < total:
        raise UpgradeError(ERR_UPGRADE,
                           f'flash failed - gimbal asked for block {n}, image has 0 to {total - 1}. {_BOOT_HINT}',
                           started=True)
    return n


def _handshake_until(port, line, ok, err, retry_s, max_retries, clock, what, started) -> str:
    for _ in range(max_retries):
        port.send_at(line + '\r\n')
        window = clock() + retry_s
        while True:
            reply = port.recv_at(max(0.0, window - clock()))
            if reply is None:
                break
            if 'AT+' in reply:
                if ok(reply):
                    return reply
                if err is not None and err(reply):
                    raise UpgradeError(ERR_UPGRADE, 'flash failed - the gimbal '
                                       'stays in application mode. Power-cycle the gimbal, then flash again.',
                                       started=started)
            if clock() >= window:
                break
    hint = _BOOT_HINT if started else 'Check the camera link, then flash again.'
    raise UpgradeError(ERR_RESPONSE_TIMEOUT,
                       f'flash failed - gimbal {what} unanswered after {max_retries} sends. {hint}', started=started)


def _emit(progress, value: int, state: str) -> None:
    if progress is not None:
        progress(value, state)


def _sleep(seconds: float, clock) -> None:
    if seconds <= 0:
        return
    end = clock() + seconds
    while clock() < end:
        time.sleep(min(0.05, max(0.0, end - clock())))


def _sort_key(version: str) -> tuple:
    try:
        return tuple(int(p) for p in strip_v(version).split('.'))
    except ValueError:
        return ()


def _version_equal(a: str, b: str) -> bool:
    a, b = strip_v(a), strip_v(b)
    try:
        return compare_versions(a, b) == 0
    except ValueError:
        return a.upper() == b.upper()


# Firmware service.

# A gimbal report of None is a failed read, so a separate default marks the report not yet read.
_UNREAD = object()


def release_line_refusal(image_line: str, camera_line: str) -> str:
    return (f'flash refused - the image is on release line {image_line}, the camera on {camera_line}. '
            'Reopen this section and select a listed version.')


@dataclass
class UpdateStatus:
    kind: str
    installed: str
    entry: Optional[Image]
    stored: list = field(default_factory=list)
    offered: bool = False


@dataclass(frozen=True)
class PushResult:
    """The version reported after a push, whether it confirms the image, why not, its sender and prior model."""

    version: str
    verified: bool
    detail: str = ''
    host: str = ''
    model: str = ''


@dataclass(frozen=True)
class CameraReads:
    mod: Optional[str]
    hwv: Optional[str]
    hal: Optional[str]
    c10: Optional[str]


class FirmwareManager:
    """One camera's firmware view: what is installed, what is stored, what the server has."""

    def __init__(self, manifest: Manifest, camera: CameraSide,
                 fetcher: Optional[IndexFetcher] = None,
                 index_timeout_s: float = 10.0,
                 clock: Callable[[], float] = time.monotonic,
                 runtime: Optional[Manifest] = None):
        self.manifest = manifest
        self.runtime = runtime
        self.camera = camera
        self.fetcher = fetcher
        self.index_timeout_s = index_timeout_s
        self.clock = clock
        self.server_rows: list = []
        self.remembered: Optional[Callable[[], Optional[dict]]] = None
        self._lock = threading.Lock()
        self._busy_until = None
        self._histories: dict = {}

    # The two stores: runtime downloads first, then the package recovery images.

    @property
    def stores(self) -> list:
        return [m for m in (self.runtime, self.manifest) if m is not None]

    def store_of(self, image: Image) -> Optional[Manifest]:
        for store in self.stores:
            if image in store.rows(image.name):
                return store
        return None

    def is_recovery(self, image: Image) -> bool:
        """True when the package manifest contains the image and the runtime store does not."""
        return self.store_of(image) is self.manifest

    def path_of(self, image: Image) -> Path:
        store = self.store_of(image) or self.manifest
        return store.path_of(image)

    def find(self, name: str, version: str) -> Optional[Image]:
        for store in self.stores:
            img = store.find(name, version)
            if img is not None:
                return img
        return None

    def _newest(self, candidates: list) -> Optional[Image]:
        best = None
        for img in candidates:
            if img is None:
                continue
            if best is None:
                best = img
                continue
            try:
                if compare_versions(img.version, best.version) > 0:
                    best = img
            except ValueError:
                continue
        return best

    # Selection and status.

    def camera_reads(self) -> CameraReads:
        mod = self.camera.read_model()
        return CameraReads(mod=mod, hwv=self.camera.read_hardware(),
                           hal=self.camera.read_hal_version(),
                           c10=self.camera.read_c10_version() if mod == 'C10P' else None)

    def camera_entry(self, reads: Optional[CameraReads] = None, installed: Optional[str] = None) -> Optional[Image]:
        """Newest stored row of the camera's release line, or None when the line is not known."""
        r = reads or self.camera_reads()
        if r.mod in HAL_VERSION_MODELS and not r.hal:
            name = self.camera_line(r, installed).name
        else:
            name = camera_product_name(r.mod, hwv=r.hwv, hal_ver=r.hal, c10_cam_version=r.c10)
        if not name:
            return None
        return self._newest([store.by_name(name) for store in self.stores])

    def history_of(self, image: Image) -> list:
        """Release history blocks of a stored camera image, read once per file size and time."""
        path = self.path_of(image)
        try:
            st = path.stat()
        except OSError:
            return []
        key = (str(path), st.st_size, st.st_mtime)
        if key not in self._histories:
            self._histories[key] = release_history(str(path))[1] if path.suffix.lower() == '.zip' else []
        return self._histories[key]

    def camera_lines(self, mod: Optional[str]) -> dict:
        """The model's release lines: versions stored, on the kept server index and in the stored histories."""
        rows = self._stored(KIND_CAMERA)
        server = [img for img in self.server_rows if img.kind == KIND_CAMERA]
        names = model_lines(mod, [img.name for img in rows + server])
        out = {}
        for name in names:
            mine = [img for img in rows if img.name == name]
            versions = {strip_v(img.version) for img in mine + [i for i in server if i.name == name]}
            blocks: list = []
            for img in sorted(mine, key=lambda i: _sort_key(i.version)):
                hist = self.history_of(img)
                if len(hist) > len(blocks):
                    blocks = hist
            versions |= {v for v, _ in blocks}
            newest = max(versions, key=_sort_key) if versions else ''
            out[name] = {'versions': versions, 'history': bool(blocks), 'newest': newest, 'blocks': blocks}
        return out

    def camera_line(self, reads: Optional[CameraReads] = None, installed: Optional[str] = None) -> LineChoice:
        r = reads or self.camera_reads()
        if installed is None:
            installed = self.camera.read_version() or ''
        memory = self.remembered() if callable(self.remembered) else None
        return select_camera_line(r, installed, self.camera_lines(r.mod), memory)

    def gimbal_entry(self, report: Optional[GimbalReport] = None) -> Optional[Image]:
        report = report or self.camera.read_gimbal()
        if not report:
            return None
        return self._newest([select_gimbal_entry(store.images, report.name) for store in self.stores])

    def camera_status(self, reads: Optional[CameraReads] = None, installed: Optional[str] = None) -> UpdateStatus:
        """Installed version, selected row and stored rows of the camera; reads and installed replace the reads."""
        if installed is None:
            installed = self.camera.read_version() or ''
        entry = self.camera_entry(reads, installed)
        offered = bool(entry) and camera_update_offered(installed, entry.version)
        return UpdateStatus(KIND_CAMERA, installed, entry,
                            stored=self._stored(KIND_CAMERA), offered=offered)

    def gimbal_status(self, report: object = _UNREAD) -> UpdateStatus:
        """Installed version, selected row and stored rows of the gimbal; a report, None included, replaces the read."""
        if report is _UNREAD:
            report = self.camera.read_gimbal()
        entry = self.gimbal_entry(report) if report else None
        installed = f'{report.version:.1f}' if report else ''
        offered = bool(entry) and report is not None and \
            gimbal_update_offered(report.version, entry.version)
        return UpdateStatus(KIND_GIMBAL, installed, entry,
                            stored=self._stored(KIND_GIMBAL), offered=offered)

    def _stored(self, kind: str) -> list:
        return [img for store in self.stores for img in store.for_kind(kind)
                if store.path_of(img).is_file()]

    # Vendor index check.

    def check_server(self, name: str, index: Optional[list] = None) -> object:
        """Index entry for name as an Image without size or sha256, or an OfflineResult; index skips the fetch."""
        if index is None:
            index = fetch_index(self.fetcher, self.manifest.source, self.index_timeout_s)
            if not isinstance(index, list):
                return index
        try:
            best = server_entry(index, name)
        except Exception as e:
            return OfflineResult(f'index not parsed: {e}')
        if best is None:
            return OfflineResult(f'no server entry named {name}')
        stored = self.find(best.name, best.version)
        return Image(name=best.name, kind=best.kind, version=best.version,
                     file=stored.file if stored else best.rel, url=best.url,
                     size=0, sha256='', notes=best.notes)

    # Update from server; older rows stay in the manifest.

    def update_from_server(self, name: str, latest: Optional[Image] = None) -> Image:
        """Download the newest server image for name into the runtime store; an intact stored row skips the download."""
        if self.fetcher is None:
            raise FirmwareError('flash refused - no server access configured. Flash a stored version.')
        if self.runtime is None or self.runtime.read_only:
            raise FirmwareError('flash refused - firmware folder not writable. Check run_logs/firmware, then flash again.')
        if latest is None:
            latest = self.check_server(name)
        if not isinstance(latest, Image):
            raise FirmwareError(
                f'flash refused - {getattr(latest, "reason", "server not reached")}. '
                'Check the internet link, then flash again.')
        existing = self.find(latest.name, latest.version)
        if existing is not None and self.store_of(existing).verify(existing):
            return existing
        rel = Path(latest.file)
        dest = self.runtime.root / rel
        if not self.runtime.contains(dest):
            raise FirmwareError(f'flash refused - {latest.file} is outside the firmware folder. '
                                'Flash a stored version.')
        try:
            dl = self.fetcher.download(latest.url, self.index_timeout_s)
        except Exception as e:
            raise FirmwareError(f'flash failed - download: {e}. Check the internet link, then flash again.') from e
        blob = bytes(dl.data)
        if getattr(dl, 'content_md5', '') and not md5_matches(blob, dl.content_md5):
            raise VerifyError(f'flash refused - the download of {latest.name} {latest.version} fails the server '
                              'checksum. Flash again.')
        if dl.content_length is None:
            raise VerifyError('flash refused - the server sent no file size. Flash again.')
        if len(blob) != dl.content_length or not blob:
            raise VerifyError(f'flash refused - download {len(blob)} bytes, server size '
                              f'{dl.content_length}. Flash again.')
        got = hashlib.sha256(blob).hexdigest()
        if existing is not None and got != existing.sha256:
            raise VerifyError(f'flash refused - the download differs from the stored copy of {latest.name} {latest.version}. '
                              'Flash again.')
        intact = dest.exists() and sha256_file(dest) == got
        if dest.exists() and not intact and (existing is None or self.store_of(existing) is not self.runtime
                                             or self.runtime.path_of(existing) != dest):
            raise FirmwareError(f'flash refused - {dest.name} exists with other contents. '
                                'Move it aside, then flash again.')
        if not intact:
            dest.parent.mkdir(parents=True, exist_ok=True)
            part = dest.with_name(f'.{dest.name}.part')
            part.write_bytes(blob)
            os.replace(part, dest)
        row = Image(name=latest.name, kind=latest.kind, version=latest.version,
                    file=latest.file, url=latest.url, size=len(blob), sha256=got,
                    last_modified=dl.last_modified or '', notes=latest.notes)
        self.runtime.append(row)
        return row

    # Push, with the guards.

    def push(self, image: Image, push_port, *, from_server: bool = False,
             progress: Optional[Callable[[int, str], None]] = None, shared_ip: str = '',
             models_at: Optional[Callable[[str], tuple]] = None, **timing) -> PushResult:
        """Push one stored image after the guards pass; models_at(ip) reads the models answering on shared_ip."""
        if not self._lock.acquire(blocking=False):
            raise Refused('push in progress',
                          'flash refused - flash in progress. Wait for the result line.')
        try:
            if image.kind == KIND_CAMERA and shared_ip and models_at is not None:
                timing = dict(timing, shared_ip=shared_ip, models_at=models_at)
            return self._push_locked(image, push_port, from_server, progress, timing)
        finally:
            self._lock.release()

    def _push_locked(self, image, push_port, from_server, progress, timing) -> PushResult:
        self._guard_state()
        store = self.store_of(image)
        if store is None:
            raise Refused('not a stored image',
                          f'flash refused - {image.name} {image.version} is not stored. '
                          'Select a version.')
        data = store.read_verified(image)
        if data is None:
            raise Refused('sha256 mismatch',
                          f'flash refused - stored {image.name} {image.version} is damaged. '
                          'Upload the file again or flash the server version.')
        try:
            if image.kind == KIND_CAMERA:
                return self._push_camera(image, data, push_port, from_server, progress, timing)
            if image.kind == KIND_GIMBAL:
                return self._push_gimbal(image, data, push_port, progress, timing)
        except UpgradeError as e:
            if e.started:
                self._busy_until = self.clock() + REBOOT_WAIT_MS / 1000.0
            raise
        raise Refused('unknown kind', f'flash refused - {image.kind!r} is neither camera nor gimbal firmware. '
                      'Select a version.')

    def guard_match(self, image: Image) -> Optional[CameraReads]:
        """Raises Refused when image is not the one the camera or gimbal selects; returns the camera reads."""
        if image.kind == KIND_GIMBAL:
            self._guard_row(image, self.gimbal_entry(), 'gimbal model')
            return None
        reads = self.camera_reads()
        if reads.mod is None:
            raise Refused('model read failed',
                          'flash refused - camera model not read. Check the camera link, then flash again.')
        choice = self.camera_line(reads)
        if not choice.name:
            raise Refused('release line not known', f'flash refused - {choice.reason}. Flash with the vendor app.')
        if image.name != choice.name:
            raise Refused('another release line', release_line_refusal(image.name, choice.name))
        self._guard_row(image, self.camera_entry(reads), 'model and revision')
        return reads

    def _push_camera(self, image, data, port, from_server, progress, timing) -> PushResult:
        reads = self.guard_match(image)
        capacity = self.camera.read_sd_capacity()
        if capacity is None and reads.mod in SD_RULES:
            raise Refused('SD card', 'flash refused - SD card not read. Check the camera link, then flash again.')
        if not sd_capacity_ok(reads.mod, capacity):
            raise Refused('SD card', f'flash refused - SD card {"absent" if capacity[0] == 0 else "full"}. '
                          'Insert a card with free space, then flash again.')
        target = camera_push_target(reads.mod, reads.hwv, from_server)
        if Path(image.file).suffix.lower() != Path(target).suffix.lower():
            raise Refused('file type mismatch',
                          f'flash refused - {Path(image.file).name} is not a {Path(target).suffix} '
                          f'image for this camera. Select a version.')
        embedded = expected_zip_version(data)
        models_at = timing.pop('models_at', None)
        if models_at is not None:
            shared = timing['shared_ip']
            timing['model_at'] = lambda: model_key(reads.mod) in {model_key(m) for m in models_at(shared)}
        answer = push_camera_image(port, data, target, embedded, progress=progress, **timing)
        mod = reads.mod or ''
        if answer.host and answer.host != port.ip:
            # Answer from the factory address after the reset: the camera link cannot read the camera there.
            if embedded:
                return PushResult(embedded, True, host=answer.host, model=mod)
            if reply_has_version(answer.text, image.version):
                return PushResult(image.version, True, host=answer.host, model=mod)
            return PushResult(answer.text, False, f'camera reports {answer.text} on {answer.host}, image '
                              f'{image.version}', answer.host, mod)
        ver = self.camera.read_version()
        if not embedded:
            # Image without a version of its own: only the VER read after the reboot confirms it.
            if ver is None:
                return PushResult('', False, 'camera VER read failed after the reboot', port.ip, mod)
            if not _version_equal(ver, image.version):
                return PushResult(ver, False, f'camera VER {ver}, image {image.version}', port.ip, mod)
            return PushResult(ver, True, host=port.ip, model=mod)
        if ver is None:
            raise UpgradeError(ERR_RESPONSE_TIMEOUT, f'flash failed - version not read after the install. {_REBOOT_HINT}',
                               started=True)
        if not _version_equal(ver, image.version):
            raise UpgradeError(ERR_TARGET_VERSION,
                               f'flash failed - camera reports {ver}, expected {image.version}. {_REBOOT_HINT}',
                               started=True)
        return PushResult(ver, True, host=port.ip, model=mod)

    def _push_gimbal(self, image, data, port, progress, timing) -> PushResult:
        self.guard_match(image)
        push_gimbal_image(port, data, progress=progress, **timing)
        report = self.camera.read_gimbal()
        if report is None:
            raise UpgradeError(ERR_RESPONSE_TIMEOUT,
                               'flash failed - gimbal version not read after the install. '
                               'Reopen this section to read it.', started=True)
        try:
            want = float(image.version)
        except ValueError:
            want = None
        if report.name != image.name or want is None or abs(report.version - want) > 0.05:
            raise UpgradeError(ERR_TARGET_VERSION,
                               f'flash failed - gimbal reports {report.name} {report.version:.1f}, expected {image.name} '
                               f'{image.version}. Flash the same version again.', started=True)
        return PushResult(f'{report.version:.1f}', True)

    def _guard_state(self) -> None:
        armed = self.camera.is_armed()
        if armed is None:
            raise Refused('armed state unknown',
                          'flash refused - armed state unknown. Restore vehicle telemetry, then flash again.')
        if armed:
            raise Refused('armed', 'flash refused - vehicle armed. Disarm, then flash again.')
        if self.camera.is_recording():
            raise Refused('recording', 'flash refused - recording. Stop recording, then flash again.')
        if not self.camera.is_link_up():
            raise Refused('link down', 'flash refused - link down. Check the camera link, then flash again.')
        if self._busy_until is not None and self.clock() < self._busy_until:
            left = self._busy_until - self.clock()
            raise Refused('update may be running',
                          f'flash refused - the camera may still be installing. Wait {left:.0f} s, '
                          'then reopen this section.')

    def _guard_row(self, image: Image, want: Optional[Image], where: str) -> None:
        if want is None or want.name != image.name:
            got = want.name if want else 'none'
            raise Refused('model or revision mismatch',
                          f'flash refused - {image.name} does not match the camera {where}, which selects {got}. '
                          'Select a version.')
        if self.store_of(image) is None:
            raise Refused('not a stored image',
                          f'flash refused - {image.name} {image.version} is not stored. '
                          'Select a version.')
