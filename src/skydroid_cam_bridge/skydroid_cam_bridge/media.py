"""This module lays out the media folder and indexes a camera folder and the camera card; refusals raise MediaError."""

import contextlib
import email.utils
import errno
import ftplib
import hashlib
import itertools
import logging
import mimetypes
import os
import re
import shutil
import socket
import stat
import tempfile
import threading
import time
import zipfile
from collections import Counter
from dataclasses import dataclass
from datetime import datetime, timedelta
from pathlib import Path
from typing import Callable, Iterable, Iterator, Mapping, Optional

log = logging.getLogger('skydroid_cam_bridge.media')

# Card video formats: TS on C11, C13 and C14, AVI on C20, raw H264 or H265 on C10 and C12, plus MOV, FLV and WMV.
VIDEO_EXT = frozenset({'.mp4', '.mkv', '.ts', '.avi', '.h264', '.h265', '.mov', '.flv', '.wmv'})
PHOTO_EXT = frozenset({'.jpg', '.jpeg'})
THUMB_SUFFIX = '.thumb.jpg'
THUMB_WIDTH = 320
RAW_SCAN_BYTES = 8 * 1024 * 1024
CHUNK = 64 * 1024
# Zip bytes per entry beside the name twice: local 30 + zip64 20, central 46 + zip64 28; end 22 + zip64 56 + locator 20.
ZIP_ENTRY_OVERHEAD = 30 + 20 + 46 + 28
ZIP_END_OVERHEAD = 22 + 56 + 20
DISK_FULL = frozenset({errno.ENOSPC, errno.EDQUOT})
SORTS = ('newest', 'oldest', 'name', 'size')
KINDS = ('video', 'photo')
SOURCE_HOST = 'host'
SOURCE_CAMERA = 'camera'
SOURCES = (SOURCE_HOST, SOURCE_CAMERA)
MEDIA_FOLDER_DEFAULT = '~/skydroid_media'
LEGACY_FOLDER = 'run_logs/media'
LEGACY_SNAPSHOTS = 'run_logs/snapshots'
PICTURES = 'pictures'
VIDEOS = 'videos'
TYPES = (PICTURES, VIDEOS)
TYPE_OF_KIND = {'photo': PICTURES, 'video': VIDEOS}
# Thumbnails of every camera folder, under the workspace: <THUMBNAILS>/<folder>/host/<type>/ and card/.
THUMBNAILS = Path('run_logs') / 'thumbnails'
# Item names of card files are card/<key>; a card file's stream is card unless its name maps a sensor.
CARD_STREAM = 'card'
CARD_KEY_DIR = 'card'
# Card file name parts that name a sensor, per model.
CARD_SENSORS = {'C12': {'mipi3': 'visible', 'dvp1': 'thermal', 'mipi': 'visible', 'dvp': 'thermal'}}
DEFAULT_CACHE_MB = 500
# Card server ports tried after media.port and the profile card port.
CARD_PORTS = (2121, 21)
# Card folder listed where the profile names none.
CARD_ROOT = '/'
FTP_TIMEOUT_S = 10.0
# A card walk stops at this depth and entry count; a looping or huge tree must not block the control plane.
CARD_WALK_DEPTH = 8
CARD_WALK_MAX = 20000
# Wall-clock bounds per card operation: the socket timeout bounds one read, not a reply that arrives slowly.
CARD_WALK_S = 120.0
CARD_COMMAND_S = 30.0
# A transfer may take CARD_COMMAND_S plus its size at this rate: 1 Mbit/s, a 4 GiB clip about 9 h.
CARD_MIN_RATE_BPS = 128 * 1024
# One character per byte, so a GBK or Latin-1 FAT name round-trips into RETR and DELE unchanged.
CARD_WIRE_ENCODING = 'latin-1'
CARD_STAMP_FROM = 'server'
WARN_INTERVAL_S = 60.0
# A card thumbnail reads the clip head, then whole clips up to the size the fetch limit holds at the card link rate.
CARD_THUMB_RATE_BPS = 2 * 1024 * 1024
CARD_THUMB_HEAD_MB = 2
CARD_THUMB_FETCH_S = 20.0
CARD_THUMB_MAX_MB = int(CARD_THUMB_FETCH_S * CARD_THUMB_RATE_BPS / (1024 * 1024))
CARD_THUMB_RETRY_S = 60.0
CONTENT_TYPES = {'.mp4': 'video/mp4', '.mkv': 'video/x-matroska', '.ts': 'video/mp2t', '.avi': 'video/x-msvideo',
                 '.h264': 'video/h264', '.h265': 'video/h265', '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg'}
FOLDER_EXAMPLE = 'Enter a path such as ~/skydroid_media.'

_SAFE_COMPONENT = re.compile(r'^[A-Za-z0-9][A-Za-z0-9._-]*$')
_RANGE = re.compile(r'^\s*bytes\s*=\s*(\d*)\s*-\s*(\d*)\s*$')
# <folder>_<YYYYMMDD>_<HHMMSS>_<mmm>_<stream>[_n].jpg and <folder>_<YYYYMMDD>_<HHMMSS>_<stream>_<nnn>.<ext>.
_PICTURE_NAME = re.compile(r'^(?P<folder>.+?)_\d{8}_\d{6}_\d{3}_(?P<stream>[A-Za-z0-9]+)(?:_\d+)?\.jpe?g$', re.I)
_VIDEO_NAME = re.compile(r'^(?P<folder>.+?)_\d{8}_\d{6}_(?P<stream>[A-Za-z0-9]+)_\d{3,}(?:_\d+)?\.[A-Za-z0-9]+$')
_FOLDER_REFUSED_CHARS = re.compile(r'[\x00-\x1f\x7f"%\\]')


class MediaError(Exception):
    """A refused media operation; ``status`` is the HTTP status the web route answers with."""

    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status = status
        self.message = message


@dataclass
class MediaItem:
    name: str
    stream: str
    file: str
    kind: str
    stamp: float
    stamp_from: str
    size: int
    duration: Optional[float]
    resolution: Optional[tuple]
    thumbnail: Optional[str]
    source: str = SOURCE_HOST
    path: Optional[str] = None
    mtime_ns: int = 0
    folder: str = ''
    remote: Optional[str] = None
    type: str = ''
    card: bool = False

    def to_dict(self) -> dict:
        return {
            'name': self.name, 'stream': self.stream, 'file': self.file, 'kind': self.kind,
            'type': self.type or TYPE_OF_KIND.get(self.kind, ''), 'card': self.card,
            'stamp': self.stamp, 'time': datetime.fromtimestamp(self.stamp).isoformat(timespec='seconds'),
            'stamp_from': self.stamp_from, 'size': self.size, 'duration': self.duration,
            'resolution': list(self.resolution) if self.resolution else None,
            'thumbnail': self.thumbnail is not None, 'source': self.source, 'folder': self.folder,
        }


def kind_of(file_name: str) -> Optional[str]:
    lower = file_name.lower()
    if lower.endswith(THUMB_SUFFIX):
        return None
    ext = os.path.splitext(lower)[1]
    if ext in VIDEO_EXT:
        return 'video'
    if ext in PHOTO_EXT:
        return 'photo'
    return None


# Layout of the media folder: <root>/<camera folder>/pictures and videos.

def home_folder() -> Path:
    """The home folder of the user this process runs as: HOME, else the user database."""
    home = os.environ.get('HOME')
    if home:
        return Path(home)
    import pwd
    return Path(pwd.getpwuid(os.getuid()).pw_dir)


def media_root(value=None, workspace=None) -> Path:
    """The media folder a fleet value names: ~ is the home folder, a relative value sits under the workspace."""
    raw = str(value).strip() if value not in (None, '') else MEDIA_FOLDER_DEFAULT
    if raw == '~':
        return home_folder()
    if raw.startswith('~/'):
        return home_folder() / raw[2:]
    path = Path(raw)
    if path.is_absolute():
        return path
    return (Path(workspace) if workspace else Path.cwd()) / path


def folder_refusal(value) -> Optional[str]:
    """Why a media folder value written from a page is refused, else None."""
    if not isinstance(value, str) or not value.strip():
        return f'Media folder refused - no folder given. {FOLDER_EXAMPLE}'
    v = value.strip()
    bad = _FOLDER_REFUSED_CHARS.search(v)
    if bad:
        shown = repr(bad.group(0)) if bad.group(0) not in '"%\\' else bad.group(0)
        return f'Media folder refused - {v!r} contains the character {shown}. {FOLDER_EXAMPLE}'
    if v == '~':
        return f'Media folder refused - ~ is the home folder itself. {FOLDER_EXAMPLE}'
    if v.startswith('~') and not v.startswith('~/'):
        return f'Media folder refused - {v} names another user\'s home folder. {FOLDER_EXAMPLE}'
    if not v.startswith('~/') and not v.startswith('/'):
        return f'Media folder refused - {v} is a relative path. {FOLDER_EXAMPLE}'
    path = Path(os.path.normpath(str(media_root(v))))
    if path == Path('/'):
        return f'Media folder refused - {v} is the root folder. {FOLDER_EXAMPLE}'
    try:
        if path == Path(os.path.normpath(str(home_folder()))):
            return f'Media folder refused - {v} is the home folder itself. {FOLDER_EXAMPLE}'
    except (KeyError, OSError):
        pass
    return None


def _plain_folder(text: str) -> str:
    plain = _UNSAFE_CHARS.sub('_', str(text or '')).strip('._-')
    return plain if plain and _SAFE_COMPONENT.match(plain) else 'Generic'


def camera_folders(listed: Iterable, unlisted: Iterable = ()) -> dict:
    """Camera name to folder name: a listed camera's own name; an unlisted one its model, made unique ignoring case.

    unlisted contains (runtime name, model, address) of each camera found at start and running without a camera file.
    """
    listed = [str(n) for n in listed]
    out = {n: n for n in listed}
    used = {n.lower() for n in listed}
    found = [(str(n), _plain_folder(m), str(ip or '')) for n, m, ip in unlisted]
    per_model = Counter(model.lower() for _, model, _ in found)
    for name, model, ip in found:
        octets = [o for o in ip.split('.') if o.isdigit()]
        candidates = []
        if model.lower() not in used and per_model[model.lower()] == 1:
            candidates.append(model)
        if octets:
            candidates.append(f'{model}_{octets[-1]}')
        if len(octets) >= 2:
            candidates.append(f'{model}_{octets[-2]}_{octets[-1]}')
        folder = next((c for c in candidates if c.lower() not in used), None)
        n = 2
        while folder is None:
            c = f'{candidates[-1] if candidates else model}_{n}'
            folder = c if c.lower() not in used else None
            n += 1
        used.add(folder.lower())
        out[name] = folder
    return out


def capture_stamp(t: Optional[float] = None) -> str:
    """YYYYMMDD_HHMMSS_mmm of host local time t, the one stamp every file of a capture carries."""
    t = time.time() if t is None else float(t)
    ms = int(round((t - int(t)) * 1000))
    if ms == 1000:
        t, ms = int(t) + 1, 0
    return time.strftime('%Y%m%d_%H%M%S', time.localtime(int(t))) + f'_{ms:03d}'


def _numbered(name: str) -> Iterator[str]:
    """name, then name with _2, _3 before the extension."""
    stem, ext = os.path.splitext(name)
    yield name
    for n in itertools.count(2):
        yield f'{stem}_{n}{ext}'


def free_path(path: Path) -> Path:
    """path, else path with _2, _3 before the extension, the first name not taken."""
    path = Path(path)
    return next(c for c in map(path.with_name, _numbered(path.name)) if not os.path.lexists(c))


def picture_path(root, folder: str, stamp: str, stream: str) -> Path:
    """<root>/<folder>/pictures/<folder>_<stamp>_<stream>.jpg, or the first free _2, _3 form of it."""
    return free_path(Path(root) / folder / PICTURES / f'{folder}_{stamp}_{stream}.jpg')


def video_stem(root, folder: str, stamp: str, stream: str) -> Path:
    """<root>/<folder>/videos/<folder>_<YYYYMMDD>_<HHMMSS>_<stream>; the recorder appends _<nnn>.<ext>."""
    return Path(root) / folder / VIDEOS / f'{folder}_{str(stamp)[:15]}_{stream}'


def card_copy_name(folder: str, key: str) -> str:
    return f'{folder}_card_{key}'


def card_sensor(file_name: str, sensors: Optional[Mapping] = None) -> Optional[str]:
    """The stream a card file name maps to through a model's sensor names, else None."""
    for part, stream in (sensors or {}).items():
        if re.search(r'(^|_)' + re.escape(part) + r'(_|\.|$)', file_name):
            return stream
    return None


def stream_of(file_name: str, folder: str, sensors: Optional[Mapping] = None) -> str:
    """The stream a System storage file name carries; card for a card copy without a mapped sensor; '' if none."""
    prefix = card_copy_name(folder, '')
    if file_name.startswith(prefix):
        return card_sensor(file_name[len(prefix):], sensors) or CARD_STREAM
    rest = 'x_' + file_name[len(folder) + 1:] if file_name.startswith(folder + '_') else file_name
    m = _PICTURE_NAME.match(rest) or _VIDEO_NAME.match(rest)
    return m.group('stream') if m else ''


def _check_source(source) -> None:
    if source is not None and source not in SOURCES:
        raise MediaError(400, f'media  refused - source {source!r} unknown. Use host or camera.')


def _cv2():
    import cv2
    return cv2


def probe(path: Path, kind: str):
    """(duration, resolution, first frame or image) for a media file; parts that cannot be read are None."""
    cv2 = _cv2()
    if kind == 'photo':
        img = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if img is None:
            return None, None, None
        return None, (int(img.shape[1]), int(img.shape[0])), img
    cap = cv2.VideoCapture(str(path))
    try:
        if not cap.isOpened():
            return None, None, None
        duration, size = _video_head(cap, cv2)
        for _ in range(_pictures_before_parameter_sets(path)):
            if not cap.grab():
                return duration, None, None
        ok, frame = cap.read()
        if not ok or frame is None:
            return duration, None, None
        return duration, size or (int(frame.shape[1]), int(frame.shape[0])), frame
    finally:
        cap.release()


def _pictures_before_parameter_sets(path: Path) -> int:
    """Pictures ahead of the first parameter sets of a raw H.264 or H.265 stream; 0 for any other file."""
    # The C12 card thermal file opens with pictures before its first parameter sets; they decode as flat grey.
    try:
        with open(path, 'rb') as f:
            data = f.read(4)
            if not data.startswith((b'\x00\x00\x01', b'\x00\x00\x00\x01')):
                return 0
            data += f.read(RAW_SCAN_BYTES - len(data))
    except OSError:
        return 0
    starts = []
    i = data.find(b'\x00\x00\x01')
    while 0 <= i and i + 5 < len(data):
        starts.append(i + 3)
        i = data.find(b'\x00\x00\x01', i + 3)
    for n, s in enumerate(starts):
        if data[s + 1] == 0x01 and (data[s] >> 1) & 0x3f in (32, 33, 34):
            # H.265: a picture starts at a slice (type 0 to 31) with first_slice_segment_in_pic_flag set.
            return sum(1 for p in starts[:n] if (data[p] >> 1) & 0x3f < 32 and data[p + 2] & 0x80)
        if data[s] & 0x9f == 0x07:
            # H.264: a picture starts at a slice (type 1 to 5) with first_mb_in_slice 0.
            return sum(1 for p in starts[:n] if 1 <= data[p] & 0x1f <= 5 and data[p + 1] & 0x80)
    return 0


def _video_head(cap, cv2) -> tuple:
    """(duration, (width, height)) as the container states them; a part it does not state is None."""
    frames = cap.get(cv2.CAP_PROP_FRAME_COUNT)
    fps = cap.get(cv2.CAP_PROP_FPS)
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    return (round(frames / fps, 3) if frames > 0 and fps > 0 else None), ((w, h) if w > 0 and h > 0 else None)


def video_meta(path: Path) -> tuple:
    """(duration, resolution, opens) of a video, read from its container without decoding a frame."""
    cv2 = _cv2()
    cap = cv2.VideoCapture(str(path))
    try:
        return (*_video_head(cap, cv2), True) if cap.isOpened() else (None, None, False)
    finally:
        cap.release()


def write_thumbnail(image, dest: Path, source_mtime_ns: Optional[int] = None) -> bool:
    """Write a scaled thumbnail; source_mtime_ns becomes its mtime, the stamp thumbnail_fresh compares."""
    cv2 = _cv2()
    h, w = image.shape[:2]
    if w > THUMB_WIDTH:
        image = cv2.resize(image, (THUMB_WIDTH, max(1, round(h * THUMB_WIDTH / w))), interpolation=cv2.INTER_AREA)
    # Unique hidden name per writer: two processes may write one thumbnail, scans skip dot files, cv2 encodes by .jpg.
    tmp = None
    try:
        tmp = _temp_beside(dest, '.jpg')
        if not cv2.imwrite(str(tmp), image):
            return False
        if source_mtime_ns is not None:
            os.utime(tmp, ns=(time.time_ns(), source_mtime_ns))
        os.replace(tmp, dest)
        tmp = None
        return True
    except OSError:
        return False
    finally:
        _unlink_quiet(tmp)


def thumbnail_fresh(path: Path, thumb: Path) -> bool:
    # Equality, not >=: a file replaced by one with an older mtime (cp -p, rsync -t) must regenerate.
    try:
        return thumb.stat().st_mtime_ns == path.stat().st_mtime_ns
    except OSError:
        return False


def _under(child: Path, parent: Path) -> bool:
    try:
        child.relative_to(parent)
        return True
    except ValueError:
        return False


def existing_parent(path: Path) -> Path:
    """path, else its nearest parent that exists."""
    while not path.exists() and path != path.parent:
        path = path.parent
    return path


def _temp_beside(dest: Path, suffix: str = '.part') -> Path:
    """A new empty file next to dest; the leading dot keeps it out of the scan."""
    fd, name = tempfile.mkstemp(dir=dest.parent, prefix='.' + dest.name + '.', suffix=suffix)
    os.close(fd)
    return Path(name)


def _publish(tmp: Path, dest: Path) -> None:
    """Move a finished temp file to dest; FileExistsError when a file appeared at dest, which stays."""
    try:
        os.link(tmp, dest)
    except FileExistsError:
        raise
    except OSError as e:
        if e.errno not in (errno.EPERM, errno.ENOTSUP, errno.EOPNOTSUPP, errno.EXDEV, errno.EMLINK):
            raise
        # Filesystems without hard links: the exists check and the rename leave a small overwrite window.
        if os.path.lexists(dest):
            raise FileExistsError(errno.EEXIST, 'File exists', str(dest)) from None
        os.replace(tmp, dest)
        return
    tmp.unlink()


def _unlink_quiet(path: Optional[Path]) -> None:
    if path is None:
        return
    try:
        path.unlink(missing_ok=True)
    except OSError:
        pass


def _error_text(e: BaseException) -> str:
    return getattr(e, 'message', None) or str(e) or type(e).__name__


class CameraSource:
    """Interface of the camera card; FtpCardSource implements it."""

    model = ''
    camera = ''
    backend = ''
    can_delete = False
    card_target = True

    def available(self) -> bool:
        return False

    def reason(self) -> str:
        if not self.card_target:
            return f'{self.model or "This model"} offers no camera card access.'
        return 'Card not reached. Rescan.'

    def list(self) -> list:
        """MediaItem entries with source camera, path None, keyed ``card/<file>``; one walk per call."""
        raise MediaError(501, self.reason())

    def fetch(self, item: MediaItem, dest: Path) -> Path:
        """Download one camera file to exactly dest, overwriting it, and return dest."""
        raise MediaError(501, self.reason())

    def fetch_head(self, item: MediaItem, dest: Path, size: int, seconds: float) -> int:
        """The first size bytes of a camera file written to dest within seconds; the count, the whole file when
        shorter."""
        self.fetch(item, dest)
        return Path(dest).stat().st_size

    def fetch_rest(self, item: MediaItem, dest: Path, have: int, seconds: float) -> int:
        """The bytes after the first have appended to dest within seconds, the whole file written again where the
        camera cannot resume; the size of dest."""
        self.fetch(item, dest)
        return Path(dest).stat().st_size

    def delete(self, item: MediaItem) -> dict:
        raise MediaError(501, CARD_NO_DELETE)


CARD_NO_DELETE = 'card delete  refused - not offered on this card. Pull the card to delete files.'


class UnavailableCameraSource(CameraSource):
    """No card: card_target False for a model without one, else a card no port answered on."""

    def __init__(self, model: str = '', camera: str = '', card_target: bool = True, why: str = ''):
        self.model = model
        self.camera = camera
        self.card_target = bool(card_target)
        self.why = why

    def reason(self) -> str:
        return self.why or super().reason()


def names_card_server(profile) -> bool:
    """False for a profile without a card block; a camera without a profile keeps the card search."""
    return profile is None or isinstance(getattr(profile, 'card', None), Mapping)


def no_card_server(model: str = '') -> UnavailableCameraSource:
    """The refused card of a model whose profile names no card server."""
    return UnavailableCameraSource(model, card_target=False, why=f'card refused - no card server in the '
                                   f'{model or "camera"} profile. Pull the card to read its files.')


# LIST lines: the Unix ls -l form of BusyBox and most servers, then the MS-DOS form.
_LIST_UNIX = re.compile(r'^(?P<type>[-dlbcps])[-rwxsStT]{9}[+.@]?\s+\d+\s+(?:\S+\s+){1,2}(?P<size>\d+)\s+'
                        r'(?P<mon>[A-Za-z]{3})\s+(?P<day>\d{1,2})\s+(?:(?P<hh>\d{1,2}):(?P<mm>\d{2})|(?P<year>\d{4}))'
                        r'\s+(?P<name>.+)$')
_LIST_DOS = re.compile(r'^(?P<mo>\d{2})-(?P<day>\d{2})-(?P<year>\d{2,4})\s+(?P<hh>\d{1,2}):(?P<mm>\d{2})\s*'
                       r'(?P<ap>[AaPp][Mm])?\s+(?P<size><DIR>|\d+)\s+(?P<name>.+)$')
_MONTHS = {m: n for n, m in enumerate(('jan', 'feb', 'mar', 'apr', 'may', 'jun', 'jul', 'aug', 'sep', 'oct', 'nov',
                                       'dec'), 1)}
_UNSAFE_CHARS = re.compile(r'[^A-Za-z0-9._-]+')


def parse_list_line(line: str, now: Optional[datetime] = None) -> Optional[tuple]:
    """(type d, f or l, size, epoch seconds, name) of one LIST line, else None.

    A listed time is the camera clock that TIM sets to host local time, read in the host zone.
    """
    now = now or datetime.now()
    m = _LIST_UNIX.match(line)
    try:
        if m:
            mon = _MONTHS.get(m.group('mon').lower())
            if mon is None:
                return None
            kind = {'d': 'd', '-': 'f', 'l': 'l'}.get(m.group('type'), 'o')
            day = int(m.group('day'))
            if m.group('year'):
                when = datetime(int(m.group('year')), mon, day)
            else:
                # ls omits the year for the last six months; a date ahead of the clock is last year's.
                when = datetime(now.year, mon, day, int(m.group('hh')), int(m.group('mm')))
                if when > now + timedelta(days=1):
                    when = when.replace(year=now.year - 1)
            return kind, int(m.group('size')), when.timestamp(), m.group('name')
        m = _LIST_DOS.match(line)
        if m:
            year = int(m.group('year'))
            year += 2000 if year < 70 else (1900 if year < 100 else 0)
            hh = int(m.group('hh')) % 12 if m.group('ap') else int(m.group('hh'))
            if (m.group('ap') or '').lower() == 'pm':
                hh += 12
            when = datetime(year, int(m.group('mo')), int(m.group('day')), hh, int(m.group('mm')))
            is_dir = m.group('size') == '<DIR>'
            return ('d' if is_dir else 'f'), (0 if is_dir else int(m.group('size'))), when.timestamp(), m.group('name')
    except (ValueError, OverflowError):
        return None
    return None


def card_file_key(name: str) -> str:
    """A plain file name for a card file: unsafe characters become _, the extension stays."""
    key = _UNSAFE_CHARS.sub('_', name).lstrip('._-')
    while '..' in key:
        key = key.replace('..', '.')
    ext = os.path.splitext(name)[1]
    if not key or (ext and _SAFE_COMPONENT.match('x' + ext) and not key.endswith(ext)):
        # A name of only unsafe characters, a GBK one for instance, keeps its extension and so its kind.
        key = 'file' + (ext if _SAFE_COMPONENT.match('x' + ext) else '')
    return key


def card_items(entries: Iterable, sensors: Optional[Mapping] = None) -> list:
    """MediaItem rows of (remote path, size, stamp) card files; each key names at most one remote path."""
    entries = [e for e in sorted(entries, key=lambda e: e[0]) if kind_of(e[0].rpartition('/')[2]) is not None]
    plain = [card_file_key(remote.rpartition('/')[2]) for remote, _, _ in entries]
    counts = Counter(plain)
    keys = [card_file_key(remote.replace('/', '_')) if counts[k] > 1 else k
            for k, (remote, _, _) in zip(plain, entries)]
    counts = Counter(keys)
    for i, (remote, _, _) in enumerate(entries):
        if counts[keys[i]] > 1:
            stem, ext = os.path.splitext(keys[i])
            digest = hashlib.sha1(remote.encode('utf-8', 'surrogatepass')).hexdigest()[:8]
            keys[i] = f'{stem}_{digest}{ext}'
    counts = Counter(keys)
    out = []
    for key, (remote, size, stamp) in zip(keys, entries):
        if counts[key] > 1:
            log.warning('media  card file %s skipped: key %s names two card files. Rename it on the card.',
                        remote, key)
            continue
        folder, _, base = remote.rpartition('/')
        kind = kind_of(base)
        out.append(MediaItem(name=f'{CARD_KEY_DIR}/{key}', stream=card_sensor(key, sensors) or CARD_STREAM, file=key,
                             kind=kind, stamp=float(stamp), stamp_from=CARD_STAMP_FROM, size=int(size or 0),
                             duration=None, resolution=None, thumbnail=None, source=SOURCE_CAMERA,
                             folder=folder or '/', remote=remote, type=TYPE_OF_KIND[kind], card=True))
    return out


def _ftp_close(ftp) -> None:
    try:
        ftp.quit()
    except Exception:
        try:
            ftp.close()
        except Exception:
            pass


def _shutdown(sock) -> None:
    # shutdown, not close: it wakes a recv blocked in another thread.
    try:
        sock.shutdown(socket.SHUT_RDWR)
    except (OSError, AttributeError):
        pass


def _wire_text(name: str) -> str:
    """A card name as read from the wire, shown as UTF-8 where it is."""
    try:
        return name.encode(CARD_WIRE_ENCODING).decode('utf-8', 'replace')
    except UnicodeEncodeError:
        return name


class _Deadline:
    """Wall-clock bound of one card operation; past it the watched sockets shut down and checks raise MediaError 504."""

    def __init__(self, seconds: float, what: str, name: str):
        self.what, self.name = what, name
        self.ftp = None
        self.expired = False
        self._socks: list = []
        self._lock = threading.Lock()
        self._timer: Optional[threading.Timer] = None
        self.reset(seconds)

    def reset(self, seconds: float) -> None:
        self.cancel()
        self.limit = seconds
        self.end = time.monotonic() + seconds
        self._timer = threading.Timer(seconds, self.expire)
        self._timer.daemon = True
        self._timer.start()

    def cancel(self) -> None:
        if self._timer is not None:
            self._timer.cancel()

    def watch(self, sock) -> None:
        with self._lock:
            self._socks.append(sock)
            expired = self.expired
        if expired:
            _shutdown(sock)

    def expire(self) -> None:
        with self._lock:
            self.expired = True
            socks = list(self._socks) + [getattr(self.ftp, 'sock', None)]
        for s in socks:
            if s is not None:
                _shutdown(s)

    def error(self) -> MediaError:
        return MediaError(504, f'media {self.what}  {self.name} took over {self.limit:g} s. '
                               f'Check the camera link, then retry.')

    def check(self) -> None:
        if not self.expired and time.monotonic() < self.end:
            return
        self.expire()
        raise self.error()


class _CardCache:
    """The rows of the last walk, by key; a fetch or delete looks its item up without a new walk."""

    def __init__(self):
        self._lock = threading.Lock()
        self._items: dict = {}

    def store(self, rows: list) -> list:
        with self._lock:
            self._items = {i.name: i for i in rows}
        return rows

    def remote(self, item: MediaItem, what: str) -> str:
        remote = getattr(item, 'remote', None)
        if not remote:
            with self._lock:
                hit = self._items.get(getattr(item, 'name', None))
            remote = hit.remote if hit is not None else None
        if not remote:
            raise MediaError(404, f'media {what}  {getattr(item, "name", item)} not on the camera card. Rescan.')
        return remote

    def drop(self, name: str) -> None:
        with self._lock:
            self._items.pop(name, None)


class FtpCardSource(CameraSource):
    """The camera card over FTP: one session per walk, fetch or delete."""

    backend = 'ftp'
    can_delete = True

    def __init__(self, host: str, port: int = CARD_PORTS[0], model: str = '', timeout_s: float = FTP_TIMEOUT_S,
                 ftp_factory: Optional[Callable] = None, *, walk_s: float = CARD_WALK_S,
                 command_s: float = CARD_COMMAND_S, min_rate_bps: float = CARD_MIN_RATE_BPS, root: str = CARD_ROOT):
        self.host = str(host)
        self.port = int(port)
        self.root = str(root or CARD_ROOT)
        self.model = model
        self.timeout_s = timeout_s
        self.walk_s = walk_s
        self.command_s = command_s
        self.min_rate_bps = min_rate_bps
        self.error = ''
        self.failure: Optional[BaseException] = None
        self._factory = ftp_factory or ftplib.FTP
        self._up = False
        self._cache = _CardCache()

    def __repr__(self) -> str:
        return f'FtpCardSource({self.host}:{self.port})'

    def available(self) -> bool:
        return self._up

    def connect(self, deadline: Optional[_Deadline] = None):
        ftp = self._factory()
        ftp.encoding = CARD_WIRE_ENCODING
        if deadline is not None:
            deadline.ftp = ftp
        try:
            ftp.connect(self.host, self.port, timeout=self.timeout_s)
            # The card server is sent an empty password, only on a 3xx to USER; login() would send anonymous@.
            resp = ftp.sendcmd('USER anonymous')
            if resp[0] == '3':
                resp = ftp.sendcmd('PASS ')
            if resp[0] != '2':
                raise ftplib.error_reply(resp)
            ftp.set_pasv(True)
            ftp.voidcmd('TYPE I')
        except BaseException:
            _ftp_close(ftp)
            raise
        return ftp

    @contextlib.contextmanager
    def _session(self, seconds: float, what: str, name: str):
        """(ftp, deadline) of one logged-in session; a socket error after the deadline becomes its 504."""
        deadline = _Deadline(seconds, what, name)
        ftp = None
        try:
            ftp = self.connect(deadline)
            yield ftp, deadline
        except MediaError:
            raise
        except Exception:
            if deadline.expired:
                raise deadline.error() from None
            raise
        finally:
            if ftp is not None:
                if deadline.expired:
                    ftp.close()
                else:
                    _ftp_close(ftp)
            deadline.cancel()

    def _transfer(self, ftp, cmd: str, write: Callable, deadline: _Deadline, rest: Optional[int] = None,
                  stop: Optional[int] = None) -> int:
        """The data of cmd through write, from the REST offset rest, cut after stop bytes; the count written."""
        conn = ftp.transfercmd(cmd) if rest is None else ftp.transfercmd(cmd, rest)
        deadline.watch(conn)
        got = 0
        with conn:
            while stop is None or got < stop:
                deadline.check()
                data = conn.recv(CHUNK if stop is None else min(CHUNK, stop - got))
                if not data:
                    break
                write(data)
                got += len(data)
        deadline.check()
        if stop is not None and got >= stop:
            # The reply to a transfer the client cut may wait for the server's write to fail; the session drops instead.
            ftp.close()
        else:
            ftp.voidresp()
        return got

    def _list_lines(self, ftp, folder: str, deadline: _Deadline) -> list:
        buf = bytearray()
        self._transfer(ftp, 'LIST ' + folder, buf.extend, deadline)
        return bytes(buf).decode(CARD_WIRE_ENCODING).splitlines()

    def probe(self) -> bool:
        """Login and LIST of the card folder; the result is what available() answers until the next probe."""
        try:
            with self._session(self.command_s, 'probe', 'card') as (ftp, deadline):
                self._list_lines(ftp, self.root, deadline)
        except (OSError, EOFError, ftplib.Error, UnicodeError, MediaError) as e:
            self._up, self.error, self.failure = False, _error_text(e), e
            return False
        self._up, self.error, self.failure = True, '', None
        return True

    def _walk(self, ftp, deadline: _Deadline) -> list:
        found, dirs, seen, count = [], [(self.root, 0)], {self.root}, 0
        while dirs:
            folder, depth = dirs.pop(0)
            try:
                lines = self._list_lines(ftp, folder, deadline)
            except (ftplib.error_perm, ftplib.error_temp, UnicodeError) as e:
                if folder == self.root:
                    raise
                log.warning('media %s  card folder %s skipped: %s', self.host, _wire_text(folder), _error_text(e))
                continue
            for line in lines:
                parsed = parse_list_line(line)
                if parsed is None:
                    continue
                kind, size, stamp, name = parsed
                # A CR or LF in a name would end the FTP command it is sent in.
                if name in ('.', '..') or '/' in name or '\r' in name or '\n' in name:
                    continue
                count += 1
                if count > CARD_WALK_MAX:
                    log.warning('media %s  card walk stopped at %d entries', self.host, CARD_WALK_MAX)
                    return found
                path = folder.rstrip('/') + '/' + name
                if kind == 'd' and depth + 1 < CARD_WALK_DEPTH and path not in seen:
                    seen.add(path)
                    dirs.append((path, depth + 1))
                elif kind == 'f' and kind_of(name) is not None:
                    found.append((path, size, stamp))
        return found

    def list(self) -> list:
        with self._session(self.walk_s, 'list', 'card') as (ftp, deadline):
            entries = []
            for path, listed, stamp in self._walk(ftp, deadline):
                deadline.check()
                try:
                    size = ftp.size(path)
                except ftplib.Error:
                    size = None
                entries.append((path, listed if size is None else size, stamp))
        rows = card_items(entries, CARD_SENSORS.get(str(self.model or '').upper()))
        for row in rows:
            row.folder = _wire_text(row.folder)
        return self._cache.store(rows)

    def fetch(self, item: MediaItem, dest: Path) -> Path:
        remote = self._cache.remote(item, 'fetch')
        dest = Path(dest)
        tmp = _temp_beside(dest)
        try:
            with self._session(self.command_s, 'fetch', item.name) as (ftp, deadline):
                expected = int(item.size or 0)
                if not expected:
                    # A listing that shows 0 bytes cannot distinguish a truncated transfer from a complete one.
                    try:
                        expected = ftp.size(remote)
                    except ftplib.Error:
                        expected = None
                if expected is None:
                    raise MediaError(502, f'media fetch  refused - {item.name} size unknown. Pull the card to read it.')
                deadline.reset(self.command_s + expected / self.min_rate_bps)
                with open(tmp, 'wb') as fh:
                    self._transfer(ftp, 'RETR ' + remote, fh.write, deadline)
            got = tmp.stat().st_size
            if got != expected:
                raise MediaError(502, f'media fetch  {item.name} {got} of {expected} bytes received. '
                                      f'Check the camera link, then retry.')
            os.replace(tmp, dest)
            tmp = None
        finally:
            _unlink_quiet(tmp)
        return dest

    def fetch_head(self, item: MediaItem, dest: Path, size: int, seconds: float) -> int:
        remote = self._cache.remote(item, 'thumbnail')
        with self._session(seconds, 'thumbnail', item.name) as (ftp, deadline), open(dest, 'wb') as fh:
            return self._transfer(ftp, 'RETR ' + remote, fh.write, deadline, stop=size)

    def fetch_rest(self, item: MediaItem, dest: Path, have: int, seconds: float) -> int:
        remote = self._cache.remote(item, 'thumbnail')
        with self._session(seconds, 'thumbnail', item.name) as (ftp, deadline):
            try:
                with open(dest, 'ab') as fh:
                    self._transfer(ftp, 'RETR ' + remote, fh.write, deadline, rest=have or None)
            except ftplib.error_perm:
                # REST refused: the whole file again.
                with open(dest, 'wb') as fh:
                    self._transfer(ftp, 'RETR ' + remote, fh.write, deadline)
        return Path(dest).stat().st_size

    def delete(self, item: MediaItem) -> dict:
        remote = self._cache.remote(item, 'delete')
        with self._session(self.command_s, 'delete', item.name) as (ftp, _):
            try:
                ftp.delete(remote)
            except ftplib.Error as e:
                code = str(e)[:3]
                raise MediaError(409, f'refused - card answered {code}. Pull the card to delete files.') from None
        self._cache.drop(item.name)
        return {'deleted': item.name}


def card_root(profile=None) -> str:
    """The card folder the profile names, else CARD_ROOT."""
    card = getattr(profile, 'card', None)
    folder = card.get('folder') if isinstance(card, Mapping) else None
    return folder if isinstance(folder, str) and folder.startswith('/') else CARD_ROOT


def card_ports(cfg: Optional[Mapping] = None, profile=None) -> tuple:
    """The ports the card server is looked for on: media.port, the profile card port, then CARD_PORTS, each once."""
    cfg = cfg if isinstance(cfg, Mapping) else {}
    card = getattr(profile, 'card', None)
    card_port = card.get('port') if isinstance(card, Mapping) else None
    ports = []
    for p in [cfg.get('port'), card_port] + list(CARD_PORTS):
        try:
            p = int(p)
        except (TypeError, ValueError):
            continue
        if 0 < p < 65536 and p not in ports:
            ports.append(p)
    return tuple(ports)


def _link_down(e: Optional[BaseException]) -> bool:
    """A failure every other port would repeat: no route or no answer at all from the address."""
    if isinstance(e, (socket.timeout, TimeoutError)):
        return True
    return isinstance(e, OSError) and e.errno in (errno.EHOSTUNREACH, errno.ENETUNREACH, errno.EHOSTDOWN)


def discover_card_source(camera: str = '', ip: str = '', model: str = '', cfg: Optional[Mapping] = None,
                         handle=None, *, ftp_factory: Optional[Callable] = None, timeout_s: float = FTP_TIMEOUT_S,
                         ports: Optional[Iterable] = None) -> CameraSource:
    """The card source of one camera: anonymous FTP on the first port that lists the profile's card folder.

    ports defaults to card_ports(cfg, profile), profile read from handle.
    """
    profile = getattr(handle, 'profile', None)
    ports = card_ports(cfg, profile) if ports is None else tuple(int(p) for p in ports)
    if not names_card_server(profile):
        return no_card_server(model)
    tried = []
    if ip:
        for port in ports:
            tried.append(port)
            ftp = FtpCardSource(ip, port, model=model, timeout_s=timeout_s, ftp_factory=ftp_factory,
                                root=card_root(profile))
            if ftp.probe():
                log.info('media %s  card ftp %s:%s', camera, ip, port)
                return ftp
            log.info('media %s  card ftp %s:%s %s', camera, ip, port, ftp.error)
            if _link_down(ftp.failure):
                break
        log.info('media %s  card none, no answer from %s on ports %s', camera, ip, ', '.join(map(str, tried)))
    return UnavailableCameraSource(model, camera)


class FileBody:
    """The body of one served file, read from start for length bytes and closed at the end.

    A caller that does not iterate it out calls close().
    """

    def __init__(self, fh, start: int, length: int, name: str):
        self._fh = fh
        self.start = start
        self.length = length
        self.name = name

    def __iter__(self) -> Iterator[bytes]:
        try:
            self._fh.seek(self.start)
            left = self.length
            while left > 0:
                chunk = self._fh.read(min(CHUNK, left))
                if not chunk:
                    # The headers promised length bytes: a raise ends the connection, so no reply stalls short of them.
                    raise OSError(errno.EIO, f'{self.name} shrank while sent, {left} bytes short')
                left -= len(chunk)
                yield chunk
        finally:
            self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def close(self) -> None:
        if not self._fh.closed:
            self._fh.close()


class TempStream(FileBody):
    """A file body backed by an unlinked temp file; iterating yields chunks and closes it at the end.

    A caller that may not iterate to the end uses it as a context manager or calls close().
    """

    def __init__(self, fh, size: int, filename: str, content_type: str):
        super().__init__(fh, 0, size, filename)
        self.size = size
        self.filename = filename
        self.content_type = content_type

    def __enter__(self):
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def headers(self) -> dict:
        return {'Content-Type': self.content_type, 'Content-Length': str(self.size),
                'Content-Disposition': f'attachment; filename="{self.filename}"'}


class MediaIndex:
    """Index of one camera folder ``<media root>/<folder>/`` (pictures and videos) and of its camera's card.

    camera names the camera saving to the folder, '' for a folder no camera saves to. Thumbnails sit under
    ``<cache_root>/<folder>/``, outside the media folder.
    """

    def __init__(self, root, folder: str, *, camera: str = '', camera_source: Optional[CameraSource] = None,
                 model: str = '', cache_root=None, cache_mb=None, tmp_dir=None):
        if not isinstance(folder, str) or not _SAFE_COMPONENT.match(folder):
            raise MediaError(400, f'media  refused - folder {folder!r} is not a plain folder name. '
                                  f'Use a folder name the Media page lists.')
        self.root = Path(root).expanduser().absolute()
        self.folder = folder
        self.camera = camera or ''
        self.model = model or ''
        self.media_dir = self.root / folder
        self.camera_source = (camera_source if camera_source is not None
                              else UnavailableCameraSource(model, self.camera or folder))
        self.tmp_dir = Path(tmp_dir) if tmp_dir else None
        cache_root = Path(cache_root) if cache_root else Path(tempfile.gettempdir()) / 'skydroid_thumbnails'
        self.cache_dir = cache_root / folder
        self.cache_mb = DEFAULT_CACHE_MB if cache_mb is None else cache_mb
        self.sensors = CARD_SENSORS.get(self.model.upper())
        # _lock guards the tables and is never held across disk or network work; _scan_lock serializes scans.
        self._lock = threading.RLock()
        self._scan_lock = threading.Lock()
        self._cache_lock = threading.Lock()
        self._items: dict = {}
        self._scanned = False
        self._dropped: Optional[set] = None
        self._card: dict = {}
        self._card_listed = False
        self._card_error: Optional[str] = None
        self._card_meta: dict = {}
        self._thumb_locks: dict = {}
        self._thumb_failed: dict = {}
        self._warned: dict = {}

    def _warn(self, key: str, fmt: str, *args) -> None:
        now = time.monotonic()
        last = self._warned.get(key)
        if last is not None and now - last < WARN_INTERVAL_S:
            return
        if len(self._warned) > 1000:
            self._warned.clear()
        self._warned[key] = now
        log.warning(fmt, *args)

    # index

    def _refresh_card(self) -> None:
        cards, err = {}, None
        try:
            if self.camera_source.available():
                cards = {i.name: i for i in self.camera_source.list()}
        except Exception as e:
            err = _error_text(e)
            self._warn('card list', 'media %s  card list failed: %s', self.folder, err)
        for item in cards.values():
            meta = self._card_meta.get(self._card_key(item))
            if meta is not None:
                item.duration, item.resolution = meta
            thumb = self._card_thumb(item)
            if thumb is not None and thumb.is_file():
                item.thumbnail = str(thumb)
        with self._lock:
            self._card, self._card_error, self._card_listed = cards, err, err is None

    def rescan(self, source: Optional[str] = None) -> int:
        """Reads System storage (host), the card (camera) or both (None).

        The count is the card files for camera, else the System storage files.
        """
        _check_source(source)
        if source == SOURCE_CAMERA:
            self._refresh_card()
            with self._lock:
                return len(self._card)
        with self._scan_lock:
            return self._rescan(card=source is None)

    def _rescan(self, card: bool = False) -> int:
        if card:
            self._refresh_card()
        with self._lock:
            old = dict(self._items)
            self._dropped = set()
        found = {}
        media = self.media_dir.resolve() if self.media_dir.exists() else self.media_dir
        for type_ in TYPES:
            tdir = self.media_dir / type_
            if tdir.is_symlink() or not tdir.is_dir():
                continue
            try:
                files = sorted(tdir.iterdir())
            except OSError as e:
                self._warn(str(tdir), 'media %s  skipped: %s', tdir, e)
                continue
            for f in files:
                kind = kind_of(f.name)
                if kind is None:
                    continue
                if not _SAFE_COMPONENT.match(f.name):
                    if not f.name.startswith('.'):
                        self._warn(str(f), 'media %s  skipped: name is not a plain file name. '
                                           'Rename it with letters, digits, dot, dash or underscore.', f)
                    continue
                key = f'{type_}/{f.name}'
                try:
                    if not f.is_file():
                        continue
                    if f.is_symlink() and not _under(f.resolve(), media):
                        self._warn(str(f), 'media %s  skipped: resolves outside %s', f, media)
                        continue
                    found[key] = self._index_file(f, type_, kind, old.get(key))
                except OSError as e:
                    self._warn(str(f), 'media %s  skipped: %s', f, e)
        with self._lock:
            # A delete made during the walk takes precedence over the walk's older view of the folder.
            for n in self._dropped:
                found.pop(n, None)
            self._dropped = None
            self._items = found
            self._scanned = True
        return len(found)

    def _index_file(self, path: Path, type_: str, kind: str, prev: Optional[MediaItem]) -> MediaItem:
        """Metadata for one file; the thumbnail itself is written on the first thumbnail() call."""
        st = path.stat()
        if prev is not None and prev.mtime_ns == st.st_mtime_ns and prev.size == st.st_size:
            return prev
        thumb = self._host_thumb(type_, path.name)
        if kind == 'video':
            # thumbnail() decodes the first frame and clears the thumbnail when that frame is unreadable.
            duration, resolution, has_thumb = video_meta(path)
        else:
            duration, resolution, image = probe(path, kind)
            has_thumb = image is not None
        return MediaItem(
            name=f'{type_}/{path.name}', stream=stream_of(path.name, self.folder, self.sensors), file=path.name,
            kind=kind, stamp=st.st_mtime, stamp_from='mtime', size=st.st_size, duration=duration,
            resolution=resolution, thumbnail=str(thumb) if has_thumb else None, path=str(path),
            mtime_ns=st.st_mtime_ns, type=type_, card=path.name.startswith(card_copy_name(self.folder, '')))

    def _ensure(self) -> None:
        if not self._scanned:
            with self._scan_lock:
                if not self._scanned:
                    self._rescan()

    def items(self) -> list:
        self._ensure()
        with self._lock:
            return list(self._items.values())

    def list(self, sort: str = 'newest', type: Optional[str] = None, source: Optional[str] = None,
             stream: Optional[str] = None, *, kind: Optional[str] = None) -> list:
        """Rows of one source, or with source None the host files and the listed card files without a host copy.

        Listing walks nothing: rescan reads the folder or the card. kind (video or photo) maps to its type.
        """
        if sort not in SORTS:
            raise MediaError(400, f'media list  refused - sort {sort!r} unknown. Use one of {", ".join(SORTS)}.')
        if type in (None, '') and kind not in (None, ''):
            if kind not in KINDS:
                raise MediaError(400, f'media list  refused - kind {kind!r} unknown. Use one of {", ".join(KINDS)}.')
            type = TYPE_OF_KIND[kind]
        if type in ('', None):
            type = None
        elif type not in TYPES:
            raise MediaError(400, f'media list  refused - type {type!r} unknown. Use one of {", ".join(TYPES)}.')
        _check_source(source)
        self._ensure()
        with self._lock:
            host = list(self._items.values()) if source != SOURCE_CAMERA else []
            card = [i for i in self._card.values()
                    if source == SOURCE_CAMERA or (source is None and not self._copied(i))]
        items = [i for i in host + card
                 if (stream is None or i.stream == stream) and (type is None or i.type == type)]
        if sort == 'newest':
            items.sort(key=lambda i: (i.stamp, i.name), reverse=True)
        elif sort == 'oldest':
            items.sort(key=lambda i: (i.stamp, i.name))
        elif sort == 'name':
            items.sort(key=lambda i: i.file)
        else:
            items.sort(key=lambda i: (i.size, i.name), reverse=True)
        return [i.to_dict() for i in items]

    def card_reason(self) -> str:
        """'available', or why the card does not list, with the way out."""
        with self._lock:
            err = self._card_error
        if err is not None:
            return f'card list failed: {err}. Check the camera link, then rescan.'
        try:
            return 'available' if self.camera_source.available() else self.camera_source.reason()
        except Exception as e:
            return f'card check failed: {_error_text(e)}. Check the camera link, then rescan.'

    def status(self) -> dict:
        items = self.items()
        return {'folder': self.folder, 'camera': self.camera, 'host_files': len(items),
                'host_bytes': sum(i.size for i in items), 'camera_source': self.card_reason()}

    # lookup

    def _item(self, name, source: Optional[str] = None) -> MediaItem:
        _check_source(source)
        if not isinstance(name, str) or name.count('/') != 1 or '\\' in name or '\x00' in name:
            raise MediaError(400, f'media  refused - name {name!r} is not <type>/<file>. Use a name from the list.')
        part, file_name = name.split('/')
        if not _SAFE_COMPONENT.match(part) or not _SAFE_COMPONENT.match(file_name) or '..' in file_name:
            raise MediaError(400, f'media  refused - name {name!r} is not a plain <type>/<file>. '
                                  f'Use a name from the list.')
        self._ensure()
        with self._lock:
            host = self._items.get(name) if source != SOURCE_CAMERA else None
            item = host or (self._card.get(name) if source != SOURCE_HOST else None)
        if item is None:
            where = f'the camera card of {self.camera or self.folder}' if source == SOURCE_CAMERA else self.folder
            raise MediaError(404, f'media  {name} not on {where}. Rescan.')
        return item

    def _host_path(self, item: MediaItem) -> Path:
        if item.source != SOURCE_HOST or not item.path:
            raise MediaError(409, f'media  refused - {item.name} is on the camera card. '
                                  f'Copy it to system storage first.')
        path = Path(item.path)
        if not path.is_file():
            raise MediaError(404, f'media  {item.name} no longer on disk. Rescan.')
        if not _under(path.resolve(), self.media_dir.resolve()):
            raise MediaError(403, f'media  refused - {item.name} resolves outside {self.media_dir}. '
                                  f'Use a file inside the media folder.')
        return path

    def copy_path(self, item: MediaItem) -> Path:
        """Where Copy to system storage writes a card file: its type folder, <folder>_card_<key>."""
        return self.media_dir / (item.type or TYPE_OF_KIND.get(item.kind, PICTURES)) / card_copy_name(self.folder,
                                                                                                      item.file)

    # thumbnail cache

    def _host_thumb(self, type_: str, file_name: str) -> Path:
        return self.cache_dir / SOURCE_HOST / type_ / (file_name + THUMB_SUFFIX)

    @staticmethod
    def _card_key(item: MediaItem) -> tuple:
        return item.file, int(item.size or 0), int(item.stamp or 0)

    def _card_thumb(self, item: MediaItem) -> Optional[Path]:
        """Thumbnail path of a card file; size and time in the name make a changed card file a new entry."""
        file_name, size, stamp = self._card_key(item)
        if not _SAFE_COMPONENT.match(str(file_name)) or '..' in str(file_name):
            return None
        return self.cache_dir / CARD_KEY_DIR / f'{file_name}.{size}.{stamp}{THUMB_SUFFIX}'

    @staticmethod
    def _touch(path: Path) -> None:
        # The access time orders eviction; the modification time is the freshness stamp and stays.
        try:
            os.utime(path, ns=(time.time_ns(), path.stat().st_mtime_ns))
        except OSError:
            pass

    def _evict(self, keep: Optional[Path] = None) -> None:
        """Removes least recently used thumbnails until the cache uses at most cache_mb."""
        try:
            cap = max(0.0, float(self.cache_mb)) * 1024 * 1024
        except (TypeError, ValueError):
            cap = DEFAULT_CACHE_MB * 1024 * 1024
        with self._cache_lock:
            entries = []
            for p in self.cache_dir.rglob('*') if self.cache_dir.is_dir() else ():
                if p.name.startswith('.'):
                    continue
                try:
                    st = p.lstat()
                except OSError:
                    continue
                if stat.S_ISREG(st.st_mode):
                    entries.append((st.st_atime_ns, str(p), st.st_size))
            total = sum(e[2] for e in entries)
            for _, p, size in sorted(entries):
                if total <= cap:
                    break
                if keep is not None and p == str(keep):
                    continue
                try:
                    os.unlink(p)
                    total -= size
                except OSError:
                    pass

    def _make_dir(self, folder: Path, name: str) -> None:
        try:
            folder.mkdir(parents=True, exist_ok=True)
        except OSError:
            raise MediaError(404, f'media  {name} has no thumbnail: write to {folder} failed. '
                                  f'Check free space and permissions on {folder}.') from None

    def thumbnail(self, name, source: Optional[str] = None) -> Path:
        """The thumbnail of a listed file, written on its first request; a failure is logged once a minute per file."""
        item = self._item(name, source)
        try:
            return self._card_thumbnail(item) if item.source == SOURCE_CAMERA else self._host_thumbnail(item)
        except MediaError as e:
            self._warn('thumbnail ' + item.name, 'media %s  %s', self.folder, e.message.split('  ', 1)[-1])
            raise

    def _host_thumbnail(self, item: MediaItem) -> Path:
        name = item.name
        path = self._host_path(item)
        thumb = self._host_thumb(item.type, item.file)
        if thumbnail_fresh(path, thumb):
            self._touch(thumb)
            return thumb
        try:
            mtime_ns = path.stat().st_mtime_ns
        except OSError:
            raise MediaError(404, f'media  {name} no longer on disk. Rescan, then select a listed file.') from None
        _, _, image = probe(path, item.kind)
        if image is None:
            with self._lock:
                item.thumbnail = None
            raise MediaError(404, f'media  {name} has no thumbnail: first frame unreadable. '
                                  f'Download the file to inspect it.')
        self._make_dir(thumb.parent, name)
        if not write_thumbnail(image, thumb, mtime_ns):
            raise MediaError(404, f'media  {name} has no thumbnail: write to {thumb.parent} failed. '
                                  f'Check free space and permissions on {thumb.parent}.')
        self._evict(keep=thumb)
        with self._lock:
            item.thumbnail = str(thumb)
        return thumb

    def _require_card(self, what: str) -> None:
        try:
            available = self.camera_source.available()
        except Exception as e:
            raise MediaError(502, f'media {what}  card check failed: {_error_text(e)}. '
                                  f'Check the camera link, then retry.') from None
        if not available:
            raise MediaError(501, self.camera_source.reason())

    def _host_copy(self, item: MediaItem) -> Optional[Path]:
        """The System storage copy of a card file of the card file's size, under its name or a _2, _3 form."""
        path = self.copy_path(item)
        for candidate in map(path.with_name, _numbered(path.name)):
            if not os.path.lexists(candidate):
                return None
            try:
                if candidate.is_file() and candidate.stat().st_size == int(item.size or 0):
                    return candidate
            except OSError:
                pass

    def _copied(self, item: MediaItem) -> bool:
        """True when System storage contains a copy of this card file of its size; the caller holds _lock."""
        type_ = item.type or TYPE_OF_KIND.get(item.kind, PICTURES)
        for name in _numbered(card_copy_name(self.folder, item.file)):
            host = self._items.get(f'{type_}/{name}')
            if host is None:
                return False
            if host.size == item.size:
                return True

    def _fetch_temp(self, item: MediaItem, folder: Path, what: str) -> Path:
        """The card file downloaded to a hidden temp file in folder; the caller removes it."""
        self._require_card(what)
        self._scratch_room(folder, what, int(item.size or 0))
        tmp = _temp_beside(folder / item.file)
        try:
            self.camera_source.fetch(item, tmp)
        except BaseException as e:
            _unlink_quiet(tmp)
            if isinstance(e, MediaError):
                raise
            if isinstance(e, Exception):
                raise MediaError(502, f'media {what}  {item.name} card read failed: {_error_text(e)}. '
                                      f'Check the camera link, then retry.') from None
            raise
        return tmp

    def _scratch(self) -> Path:
        return self.tmp_dir or Path(tempfile.gettempdir())

    @staticmethod
    def _scratch_room(folder: Path, what: str, needed: int) -> None:
        """Makes the scratch folder and refuses 507 when it holds less than needed bytes."""
        try:
            folder.mkdir(parents=True, exist_ok=True)
            free = shutil.disk_usage(folder).free
        except OSError as e:
            raise MediaError(500, f'media {what}  {folder} unusable: {e}. Check permissions on {folder}.') from None
        if needed > free:
            raise MediaError(507, f'media {what}  refused - {needed} bytes needed, {free} free in {folder}. '
                                  f'Free disk space.')

    def _card_clip_frame(self, item: MediaItem, folder: Path) -> tuple:
        """(duration, resolution, first frame) of a card video from its first CARD_THUMB_HEAD_MB, then from the whole
        clip while CARD_THUMB_FETCH_S and CARD_THUMB_MAX_MB allow it."""
        self._require_card('thumbnail')
        size, head = int(item.size or 0), int(CARD_THUMB_HEAD_MB * 1024 * 1024)
        end = time.monotonic() + CARD_THUMB_FETCH_S
        way_out = 'Copy the file to system storage to view it.'

        def too_long() -> MediaError:
            return MediaError(404, f'media  {item.name} has no thumbnail: card read took over '
                                   f'{CARD_THUMB_FETCH_S:g} s. {way_out}')

        self._scratch_room(folder, 'thumbnail', min(size, head) if size else head)
        tmp = _temp_beside(folder / item.file)
        try:
            try:
                have = self.camera_source.fetch_head(item, tmp, head, end - time.monotonic())
                duration, resolution, image = probe(tmp, item.kind)
                if image is not None or (have >= size if size else have < head):
                    return duration, resolution, image
                if size > CARD_THUMB_MAX_MB * 1024 * 1024:
                    raise MediaError(404, f'media  {item.name} has no thumbnail: start of the clip unreadable, '
                                          f'{size / 1048576:.0f} MB over the {CARD_THUMB_MAX_MB} MB read cap. '
                                          f'{way_out}')
                self._scratch_room(folder, 'thumbnail', max(0, size - have))
                left = end - time.monotonic()
                if left <= 0:
                    raise too_long()
                self.camera_source.fetch_rest(item, tmp, have, left)
            except MediaError as e:
                if e.status == 504:
                    raise too_long() from None
                raise
            except Exception as e:
                raise MediaError(404, f'media  {item.name} has no thumbnail: card read failed: {_error_text(e)}. '
                                      f'Check the camera link, then rescan.') from None
            return probe(tmp, item.kind)
        finally:
            _unlink_quiet(tmp)

    def _thumb_failure(self, key: tuple) -> Optional[MediaError]:
        """The failure remembered for a card file within CARD_THUMB_RETRY_S, else None."""
        now = time.monotonic()
        with self._lock:
            if len(self._thumb_failed) > 1000:
                self._thumb_failed = {k: v for k, v in self._thumb_failed.items() if now - v[0] < CARD_THUMB_RETRY_S}
            failed = self._thumb_failed.get(key)
        if failed is None or now - failed[0] >= CARD_THUMB_RETRY_S:
            return None
        return MediaError(failed[1].status, failed[1].message)

    @contextlib.contextmanager
    def _thumb_lock(self, path: str):
        """Holds the lock of one thumbnail path; the entry is dropped when its last holder leaves."""
        with self._lock:
            entry = self._thumb_locks.setdefault(path, [threading.Lock(), 0])
            entry[1] += 1
        try:
            with entry[0]:
                yield
        finally:
            with self._lock:
                entry[1] -= 1
                if not entry[1]:
                    del self._thumb_locks[path]

    def _card_thumbnail(self, item: MediaItem) -> Path:
        thumb = self._card_thumb(item)
        if thumb is None:
            raise MediaError(400, f'media  refused - card name {item.file} is not a plain file name. '
                                  f'Rename it on the card.')
        if thumb.is_file():
            self._touch(thumb)
            return thumb
        key = self._card_key(item)
        # One download per card file: a second request waits for the first and reads its thumbnail.
        with self._thumb_lock(str(thumb)):
            if thumb.is_file():
                self._touch(thumb)
                return thumb
            src = self._host_copy(item)
            if src is None:
                failed = self._thumb_failure(key)
                if failed is not None:
                    raise failed
            tmp = None
            try:
                if src is not None:
                    duration, resolution, image = probe(src, item.kind)
                else:
                    # The scratch folder, not the cache: a clip in transfer is no thumbnail and outside cache_mb.
                    folder = self._scratch()
                    if item.kind == 'video':
                        duration, resolution, image = self._card_clip_frame(item, folder)
                    else:
                        tmp = self._fetch_temp(item, folder, 'thumbnail')
                        duration, resolution, image = probe(tmp, item.kind)
                if image is None:
                    raise MediaError(404, f'media  {item.name} has no thumbnail: first frame unreadable. '
                                          f'Download the file to inspect it.')
                self._make_dir(thumb.parent, item.name)
                if not write_thumbnail(image, thumb):
                    raise MediaError(404, f'media  {item.name} has no thumbnail: write to {thumb.parent} failed. '
                                          f'Check free space and permissions on {thumb.parent}.')
            except MediaError as e:
                # A card unreached or a full disk is no fact about the file; other failures wait CARD_THUMB_RETRY_S.
                if src is None and e.status not in (501, 507):
                    with self._lock:
                        self._thumb_failed[key] = (time.monotonic(), e)
                raise
            finally:
                _unlink_quiet(tmp)
            self._evict(keep=thumb)
            with self._lock:
                self._card_meta[key] = (duration, resolution)
                item.duration, item.resolution, item.thumbnail = duration, resolution, str(thumb)
        return thumb

    def serve(self, name, range_header: Optional[str] = None, *, download: bool = False,
              if_range: Optional[str] = None, source: Optional[str] = None):
        """(status, headers, body); with source camera a card file is read whole through a temp file, answered 200."""
        item = self._item(name, source)
        if item.source == SOURCE_CAMERA and source == SOURCE_CAMERA:
            body = self._card_body(item)
            headers = body.headers()
            headers['Accept-Ranges'] = 'none'
            if not download:
                del headers['Content-Disposition']
            return 200, headers, body
        path = self._host_path(item)
        return serve_range(path, range_header, download_name=path.name if download else None, if_range=if_range)

    def _card_body(self, item: MediaItem) -> TempStream:
        tmp = self._fetch_temp(item, self._scratch(), 'download')
        try:
            fh = open(tmp, 'rb')
            size = os.fstat(fh.fileno()).st_size
        finally:
            _unlink_quiet(tmp)
        return TempStream(fh, size, item.file, content_type(item.file))

    def _resolve_names(self, names, what: str, source: Optional[str] = None) -> list:
        if isinstance(names, str):
            names = [names]
        if not names:
            raise MediaError(400, f'media {what}  refused - no files selected. Select at least one file.')
        seen, items = set(), []
        for n in names:
            if n not in seen:
                seen.add(n)
                items.append(self._item(n, source))
        return items

    # actions

    def zip(self, names, source: Optional[str] = None) -> TempStream:
        """A stored zip of the selection; the caller closes the returned stream if it does not iterate it out."""
        items = self._resolve_names(names, 'zip', source)
        paths = [(i, self._host_path(i) if i.source == SOURCE_HOST else None) for i in items]
        card = [int(i.size or 0) for i, p in paths if p is None]
        need = ZIP_END_OVERHEAD + max(card, default=0) + sum(
            (self._size(i, p) if p is not None else int(i.size or 0)) + ZIP_ENTRY_OVERHEAD + 2 * len(i.file.encode())
            for i, p in paths)
        tmp_dir = self._scratch()
        tmp_dir.mkdir(parents=True, exist_ok=True)
        free = shutil.disk_usage(tmp_dir).free
        if need > free:
            raise MediaError(507, f'media zip  refused - {need} bytes needed, {free} free in {tmp_dir}. '
                                  f'Select fewer files or free disk space.')
        fh = tempfile.TemporaryFile(dir=tmp_dir)
        current = None
        try:
            with zipfile.ZipFile(fh, 'w', compression=zipfile.ZIP_STORED, allowZip64=True) as zf:
                for item, path in paths:
                    current = item
                    if path is not None:
                        zf.write(path, arcname=item.file)
                        continue
                    tmp = self._fetch_temp(item, tmp_dir, 'zip')
                    try:
                        zf.write(tmp, arcname=item.file)
                    finally:
                        _unlink_quiet(tmp)
            size = fh.tell()
        except BaseException as e:
            fh.close()
            if isinstance(e, OSError) and e.errno in DISK_FULL:
                raise MediaError(507, f'media zip  failed - {tmp_dir} filled while writing. '
                                      f'Select fewer files or free disk space.') from None
            if isinstance(e, FileNotFoundError) and current is not None:
                raise MediaError(404, f'media  {current.name} no longer on disk. Rescan.') from None
            if isinstance(e, OSError):
                raise MediaError(500, f'media zip  failed - {_error_text(e)}. '
                                      f'Check free space and permissions on {tmp_dir}.') from None
            raise
        stamp = time.strftime('%Y%m%d_%H%M%S')
        where = 'camera_card' if all(i.source == SOURCE_CAMERA for i in items) else 'system_storage'
        return TempStream(fh, size, f'{self.folder}_{where}_{stamp}.zip', 'application/zip')

    def _size(self, item: MediaItem, path: Path) -> int:
        try:
            return path.stat().st_size
        except OSError:
            raise MediaError(404, f'media  {item.name} no longer on disk. Rescan.') from None

    def _card_delete_refusal(self) -> Optional[str]:
        src = self.camera_source
        try:
            up = bool(src.available())
        except Exception:
            up = False
        if not up:
            return f'refused - {src.reason()}'
        if not getattr(src, 'can_delete', False) or not callable(getattr(src, 'delete', None)):
            return CARD_NO_DELETE
        return None

    def delete(self, names, source: Optional[str] = None, busy: Iterable = ()) -> dict:
        """Delete host and card files; busy names the files a running recording still writes, which are refused.

        A card file is removed from the list only after the camera confirms the delete.
        """
        items = self._resolve_names(names, 'delete', source)
        writing = {Path(str(b)).name for b in busy or () if b}
        deleted, failed, host, card = [], [], [], []
        for item in items:
            if item.source != SOURCE_HOST:
                refusal = self._card_delete_refusal()
                if refusal:
                    failed.append({'name': item.name, 'message': refusal})
                    continue
                try:
                    self.camera_source.delete(item)
                except MediaError as e:
                    failed.append({'name': item.name, 'message': e.message})
                    continue
                except Exception as e:
                    failed.append({'name': item.name, 'message': f'delete failed: {_error_text(e)}. '
                                                                 f'Check the camera link, then rescan.'})
                    continue
                thumb = self._card_thumb(item)
                if thumb is not None:
                    _unlink_quiet(thumb)
                card.append(item.name)
                deleted.append(item.name)
                continue
            if item.file in writing:
                failed.append({'name': item.name, 'message': f'Delete refused - {item.file} is being recorded. '
                                                             f'Stop the recording, then delete it.'})
                continue
            try:
                path = self._host_path(item)
                path.unlink()
                self._host_thumb(item.type, item.file).unlink(missing_ok=True)
                host.append(item.name)
                deleted.append(item.name)
            except MediaError as e:
                failed.append({'name': item.name, 'message': e.message})
            except OSError as e:
                failed.append({'name': item.name, 'message': f'delete failed: {e}. Check the folder permissions.'})
        with self._lock:
            for n in host:
                self._items.pop(n, None)
            for n in card:
                self._card.pop(n, None)
            if self._dropped is not None:
                self._dropped.update(host)
        msg = f'media delete  {len(deleted)} of {len(items)} deleted' if failed else ''
        return {'ok': not failed, 'message': msg, 'deleted': deleted, 'failed': failed}

    def fetch(self, names) -> dict:
        """Copies card files into the folder's pictures or videos as <folder>_card_<key>; files maps name to path.

        A copy of the card file's size already there counts as copied; a file of another size under that name
        makes the copy take the next free _2, _3 name.
        """
        wanted = list(dict.fromkeys([names] if isinstance(names, str) else list(names or [])))
        if not wanted:
            raise MediaError(400, 'media fetch  refused - no files selected. Select at least one file.')
        self._require_card('fetch')
        with self._lock:
            stale = self._card_error is not None or not self._card_listed or any(n not in self._card for n in wanted)
        if stale:
            self._refresh_card()
        with self._lock:
            remote, err = dict(self._card), self._card_error
        if err is not None:
            raise MediaError(502, f'media fetch  card list failed: {err}. Check the camera link, then retry.')
        fetched, failed, todo, files = [], [], [], {}
        for n in wanted:
            item = remote.get(n)
            if item is None:
                failed.append({'name': n, 'message': 'not on the camera card. Rescan.'})
            elif not _SAFE_COMPONENT.match(str(item.file)) or '..' in str(item.file):
                failed.append({'name': n, 'message': f'refused - card name {item.file} is not a plain '
                                                     f'file name. Rename it on the card.'})
            else:
                todo.append(item)
        self.media_dir.mkdir(parents=True, exist_ok=True)
        need = sum(int(i.size or 0) for i in todo)
        free = shutil.disk_usage(self.media_dir).free
        if need > free:
            raise MediaError(507, f'media fetch  refused - {need} bytes selected, {free} free in {self.media_dir}. '
                                  f'Select fewer files or free disk space.')
        media = self.media_dir.resolve()
        full = {'message': f'disk full in {self.media_dir}. Free disk space.'}
        for k, item in enumerate(todo):
            dest = self.copy_path(item)
            type_dir = media / dest.parent.name
            # The scan skips a symlinked type folder, so a file fetched through one would never be listed.
            linked = {'name': item.name, 'message': f'refused - {dest.parent} is a link, not a folder. '
                                                    f'Replace it with a plain folder.'}
            tmp = None
            try:
                if dest.parent.is_symlink() or (dest.parent.exists() and dest.parent.resolve() != type_dir):
                    failed.append(linked)
                    continue
                dest.parent.mkdir(parents=True, exist_ok=True)
                if dest.parent.is_symlink() or dest.parent.resolve() != type_dir:
                    failed.append(linked)
                    continue
                held = self._host_copy(item)
                if held is not None:
                    fetched.append(item.name)
                    files[item.name] = str(held)
                    continue
                dest = free_path(dest)
                tmp = _temp_beside(dest)
                self.camera_source.fetch(item, tmp)
                if item.stamp:
                    # The copy is listed with the card time.
                    os.utime(tmp, (item.stamp, item.stamp))
                _publish(tmp, dest)
                fetched.append(item.name)
                files[item.name] = str(dest)
            except FileExistsError:
                failed.append({'name': item.name, 'message': f'{dest} appeared while copying. Copy again.'})
            except Exception as e:
                if (isinstance(e, OSError) and e.errno in DISK_FULL) or getattr(e, 'status', None) == 507:
                    failed.extend({'name': i.name, **full} for i in todo[k:])
                    break
                if isinstance(e, MediaError):
                    failed.append({'name': item.name, 'message': e.message})
                else:
                    failed.append({'name': item.name,
                                   'message': f'fetch failed: {_error_text(e)}. Rescan, then retry.'})
            finally:
                _unlink_quiet(tmp)
        with self._scan_lock:
            self._rescan()
        msg = f'media fetch  {len(fetched)} of {len(wanted)} copied' if failed else ''
        return {'ok': not failed, 'message': msg, 'fetched': fetched, 'failed': failed, 'files': files}


def content_type(path) -> str:
    ext = os.path.splitext(str(path))[1].lower()
    return CONTENT_TYPES.get(ext) or mimetypes.guess_type(str(path))[0] or 'application/octet-stream'


def parse_range(range_header: Optional[str], size: int):
    """(start, end inclusive) for a single bytes range; None to serve the whole file; 'unsatisfiable' for 416."""
    if not range_header:
        return None
    m = _RANGE.match(range_header)
    # RFC 9110: a Range the server does not understand, multi-range included, is ignored and answered 200.
    if not m:
        return None
    first, last = m.group(1), m.group(2)
    if first == '' and last == '':
        return None
    if first == '':
        n = int(last)
        if n == 0 or size == 0:
            return 'unsatisfiable'
        return max(0, size - n), size - 1
    start = int(first)
    end = int(last) if last != '' else size - 1
    if last != '' and end < start:
        return None
    if start >= size:
        return 'unsatisfiable'
    return start, min(end, size - 1)


def serve_range(path, range_header: Optional[str] = None, *, download_name: Optional[str] = None,
                if_range: Optional[str] = None):
    """(status, headers, body) for a GET of path honouring one bytes Range and an If-Range validator."""
    path = Path(path)
    missing = f'{path.name} not found. Rescan.'.encode()
    gone = 404, {'Content-Type': 'text/plain; charset=utf-8', 'Content-Length': str(len(missing))}, iter([missing])
    try:
        fh = open(path, 'rb')
    except (FileNotFoundError, IsADirectoryError, NotADirectoryError):
        return gone
    try:
        st = os.fstat(fh.fileno())
    except OSError:
        fh.close()
        return gone
    size = st.st_size
    last_modified = email.utils.formatdate(st.st_mtime, usegmt=True)
    etag = f'"{st.st_ino:x}-{st.st_size:x}-{st.st_mtime_ns:x}"'
    headers = {'Accept-Ranges': 'bytes', 'Content-Type': content_type(path), 'Last-Modified': last_modified,
               'ETag': etag}
    if download_name:
        headers['Content-Disposition'] = f'attachment; filename="{download_name}"'
    # RFC 9110 13.1.5: a range is honoured only while the validator still names this version of the file.
    if if_range is not None and if_range.strip() not in (etag, last_modified):
        range_header = None
    rng = parse_range(range_header, size)
    if rng == 'unsatisfiable':
        fh.close()
        headers.update({'Content-Range': f'bytes */{size}', 'Content-Length': '0'})
        return 416, headers, iter(())
    if rng is None:
        headers['Content-Length'] = str(size)
        return 200, headers, FileBody(fh, 0, size, path.name)
    start, end = rng
    length = end - start + 1
    headers.update({'Content-Range': f'bytes {start}-{end}/{size}', 'Content-Length': str(length)})
    return 206, headers, FileBody(fh, start, length, path.name)


# Move of the files the old layout contains: <ws>/run_logs/media/<camera>/<stream>/ and <ws>/run_logs/snapshots/.

_LEGACY_PHOTO = re.compile(r'^(?P<rest>.+)_(?P<day>\d{8})_(?P<time>\d{6})_(?P<ms>\d{3})\.jpe?g$', re.I)
_LEGACY_VIDEO = re.compile(r'^(?P<day>\d{8})_(?P<time>\d{6})_(?P<n>\d+)(?P<ext>\.[A-Za-z0-9]+)$')
LEGACY_EXPORT = 'export'
LEGACY_PHOTOS = 'photos'
LEGACY_CARD = 'card'
LEGACY_CACHE = 'cache'


def legacy_move_applies(workspace, legacy_path, value) -> bool:
    """True when the legacy cameras.yaml is in the workspace's config folder and value is the old default."""
    try:
        ws = Path(workspace).resolve()
        in_config = Path(legacy_path).resolve().parent == ws / 'config'
    except (OSError, TypeError, ValueError):
        return False
    if not in_config or not isinstance(value, str):
        return False
    v = value.strip()
    v = v[2:] if v.startswith('./') else v
    return v.rstrip('/') == LEGACY_FOLDER


def _split_stream(rest: str, streams: Iterable) -> Optional[tuple]:
    """(camera, stream) of '<camera>_<stream>' where stream is one of streams, else None."""
    for s in sorted({str(x) for x in streams}, key=len, reverse=True):
        if rest.endswith('_' + s) and len(rest) > len(s) + 1:
            return rest[:-len(s) - 1], s
    return None


def _legacy_plan(workspace: Path, streams: Iterable) -> tuple:
    """(moves [(source, folder, type, name)], kept [path], drop [folder]) of the old layout."""
    legacy = workspace / LEGACY_FOLDER
    snaps = workspace / LEGACY_SNAPSHOTS
    moves, kept, drop = [], [], []

    def media_file(f: Path) -> bool:
        return f.is_file() and not f.is_symlink() and not f.name.startswith('.')

    def by_type(f: Path, camera: str, name: Optional[str] = None) -> None:
        kind = kind_of(f.name)
        if kind is None:
            kept.append(f)
        else:
            moves.append((f, camera, TYPE_OF_KIND[kind], name or f.name))

    def photo(f: Path, camera_hint: Optional[str]) -> bool:
        m = _LEGACY_PHOTO.match(f.name)
        split = _split_stream(m.group('rest'), streams) if m else None
        if split is None or (camera_hint is not None and split[0] != camera_hint):
            return False
        camera, stream = split
        moves.append((f, camera, PICTURES, f'{camera}_{m.group("day")}_{m.group("time")}_{m.group("ms")}_{stream}.jpg'))
        return True

    for cam in sorted(legacy.iterdir()) if legacy.is_dir() else ():
        if cam.name == LEGACY_EXPORT or cam.name.startswith('.'):
            if cam.name == LEGACY_EXPORT:
                kept.append(cam)
            continue
        if not cam.is_dir() or cam.is_symlink():
            if cam.is_file():
                kept.append(cam)
            continue
        if not _SAFE_COMPONENT.match(cam.name):
            kept.append(cam)
            continue
        for sub in sorted(cam.iterdir()):
            if sub.name == LEGACY_CACHE and sub.is_dir():
                drop.append(sub)
                continue
            if sub.is_file():
                if media_file(sub):
                    by_type(sub, cam.name)
                continue
            if not sub.is_dir() or sub.is_symlink():
                kept.append(sub)
                continue
            for f in sorted(sub.rglob('*')):
                if not media_file(f):
                    if f.is_file():
                        kept.append(f)
                    continue
                if sub.name == LEGACY_PHOTOS and photo(f, cam.name):
                    continue
                if sub.name == LEGACY_CARD:
                    by_type(f, cam.name, card_copy_name(cam.name, card_file_key(f.name)))
                    continue
                m = _LEGACY_VIDEO.match(f.name)
                if m and f.parent == sub and kind_of(f.name) == 'video':
                    moves.append((f, cam.name, VIDEOS, f'{cam.name}_{m.group("day")}_{m.group("time")}_{sub.name}_'
                                                       f'{int(m.group("n")):03d}{m.group("ext")}'))
                    continue
                by_type(f, cam.name)
    for f in sorted(snaps.iterdir()) if snaps.is_dir() else ():
        if media_file(f) and kind_of(f.name) == 'photo' and photo(f, None):
            continue
        if f.is_file() or f.is_dir():
            kept.append(f)
    return moves, kept, drop


def _same_device(a: Path, b: Path) -> bool:
    b = existing_parent(b)
    try:
        return a.stat().st_dev == b.stat().st_dev
    except OSError:
        return False


def _remove_empty(folder: Path, stop: Path) -> None:
    """Removes folder and each empty parent up to, not including, stop."""
    for d in sorted((p for p in folder.rglob('*') if p.is_dir() and not p.is_symlink()), key=lambda p: -len(p.parts)):
        with contextlib.suppress(OSError):
            d.rmdir()
    while folder != stop and _under(folder, stop):
        try:
            folder.rmdir()
        except OSError:
            return
        folder = folder.parent


def move_legacy_media(workspace, legacy_path, root, streams: Iterable = ('visible', 'thermal'),
                      log_line: Optional[Callable] = None, *, value=LEGACY_FOLDER) -> dict:
    """Moves the old layout into root once, by the rules of the media folder; nothing on the card is moved.

    Applies only when legacy_move_applies(workspace, legacy_path, value). The reply carries applies, ok, moved,
    kept, message and folder, the folder to save in from now on: root, or the old folder when the move was refused.
    """
    say = log_line or log.info
    workspace = Path(workspace).resolve()
    root = Path(root)
    legacy = workspace / LEGACY_FOLDER
    reply = {'applies': False, 'ok': True, 'moved': 0, 'kept': [], 'message': '', 'folder': str(root)}
    if not legacy_move_applies(workspace, legacy_path, value):
        return reply
    reply['applies'] = True
    moves, kept, drop = _legacy_plan(workspace, streams)
    reply['kept'] = [str(k) for k in kept]
    if moves:
        need = 0
        if not _same_device(workspace, root):
            need = sum(f.stat().st_size for f, *_ in moves)
            free = shutil.disk_usage(existing_parent(root)).free
            if need > free:
                reply.update(ok=False, folder=str(legacy),
                             message=f'media  not moved: {need // (1 << 20) + 1} MB needed, {free // (1 << 20)} MB '
                                     f'free in {root}. Free disk space, then restart the bridge.')
                say(reply['message'])
                return reply
    try:
        root.mkdir(mode=0o755, parents=True, exist_ok=True)
    except OSError as e:
        reply.update(ok=False, folder=str(legacy), message=f'media  not moved: {root} not created: {e}. '
                                                           f'Set Media folder on the Node tab to a writable folder.')
        say(reply['message'])
        return reply
    moved = 0
    for src, camera, type_, name in moves:
        dest = free_path(root / camera / type_ / name)
        try:
            dest.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
            try:
                os.rename(src, dest)
            except OSError as e:
                if e.errno != errno.EXDEV:
                    raise
                try:
                    shutil.copy2(src, dest)
                except OSError:
                    _unlink_quiet(dest)
                    raise
                src.unlink()
            moved += 1
        except OSError as e:
            reply['kept'].append(str(src))
            say(f'media  {src} not moved: {e}. Move it manually into {dest.parent}.')
    for d in drop:
        shutil.rmtree(d, ignore_errors=True)
    for k in kept:
        say(f'media  {k} left in place: not a picture or video of a camera.')
    for top in (legacy, workspace / LEGACY_SNAPSHOTS):
        if top.is_dir():
            _remove_empty(top, workspace / 'run_logs')
    reply['moved'] = moved
    reply['message'] = (f'media  moved {moved} files from {legacy} and {LEGACY_SNAPSHOTS} to {root}' if moved
                        else f'media  nothing to move from {legacy} and {LEGACY_SNAPSHOTS}')
    say(reply['message'])
    return reply
