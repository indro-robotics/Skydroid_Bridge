"""Camera calibration covers image orientation, its calibration file entry, oriented intrinsics and the board solve."""

import math
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# Key of the orientation entry; camera_info readers read their own keys and pass over it.
ENTRY = 'image_orientation'
FLIP_KEYS = ('video.flip_h', 'video.flip_v')
# Models whose tangential terms sit at index 2 and 3; equidistant carries radial terms only.
TANGENTIAL_MODELS = ('plumb_bob', 'rational_polynomial')

CORNERS_RANGE = (3, 30)
SQUARE_MM_RANGE = (1.0, 500.0)
FRAMES_MIN = 6
FRAMES_MAX = 40
# Patterns of the ROS camera_calibration tool; each names its counts and its square or spacing field.
PATTERNS = {'chessboard': ('corners', 'square size'), 'circles': ('circles', 'spacing'),
            'acircles': ('circles', 'spacing'), 'charuco': ('squares', 'square size')}
# The camera_info distortion model each lens model solves for.
LENS_MODELS = {'pinhole': 'plumb_bob', 'fisheye': 'equidistant'}
COUNT_UNITS = ('corners', 'squares')
# The unit a board without count_unit was counted in; a circle grid counts circles in either unit.
NATIVE_UNITS = {'chessboard': 'corners', 'circles': 'corners', 'acircles': 'corners', 'charuco': 'squares'}
# The ROS calibrator keeps a view only when its summed x, y, size and skew differences to each kept view exceed this.
DISTINCT_MIN = 0.2
# Span of x, y, size and skew over the kept views at which the ROS calibrator calls each one covered.
COVERAGE_SPANS = {'x': 0.7, 'y': 0.7, 'size': 0.4, 'skew': 0.5}
TOO_CLOSE = 'frame not kept, too close to a kept view. Move or tilt the board'
SOLVE_FAILED = 'solve failed. Add frames with the board near the image edges'
SOLVE_REFUSED = 'solve refused - {why}. Add frames with the board tilted, near the image edges and corners'
# A pinhole solve is kept when fx and fy held this factor off, either way, raise its error by FOCAL_RISE_MIN or more.
FOCAL_OFF = 1.25
# Rise of the squared reprojection error in noise variances: two standard deviations.
FOCAL_RISE_MIN = 4.0
# Iterations of each held solve from the solved camera; stopping early can only overstate the rise.
FOCAL_ITERATIONS = 10
# The fisheye solve starts with the image corner at this angle off the axis at most, in radians.
FISHEYE_START_RAD = 1.4
DICTIONARIES = ('aruco_orig', '4x4_50', '4x4_100', '4x4_250', '4x4_1000', '5x5_50', '5x5_100', '5x5_250',
                '5x5_1000', '6x6_50', '6x6_100', '6x6_250', '6x6_1000', '7x7_50', '7x7_100', '7x7_250', '7x7_1000')
# Fewer ChArUco corners than this can fall on one line, which leaves the view's homography undetermined.
CHARUCO_CORNERS_MIN = 6
# Board detection for the preview overlay runs on a decode reduced to this width at most.
DETECT_WIDTH_MAX = 960
DEFAULT_BOARD = {'pattern': 'chessboard', 'cols': 9, 'rows': 6, 'square_mm': 25.0, 'marker_mm': 18.0,
                 'dictionary': 'aruco_orig', 'count_unit': 'corners', 'lens_model': 'pinhole'}
# Optional entries of a stored file; camera_info readers pass over them as they do over ENTRY.
BOARD_ENTRY = 'calibration_board'
RMS_ENTRY = 'reprojection_error_px'
REDUCTIONS = (1, 2, 4, 8)
# A rotation written to 5 decimals reads back within 1e-5 of orthonormal.
ROTATION_TOLERANCE = 1e-3


class ViewTooClose(ValueError):
    """A capture refused because its view repeats a kept one; the count stays."""


class SolveFailed(ValueError):
    """A solve that gives no lens; the text carries the way out."""


def lens_model_of(distortion_model) -> str:
    """'fisheye' for an equidistant camera_info, else 'pinhole'."""
    return 'fisheye' if distortion_model == LENS_MODELS['fisheye'] else 'pinhole'


@dataclass(frozen=True)
class Orientation:
    """Image orientation against the camera's native image: a horizontal mirror, then clockwise quarter turns."""

    quarter_turns: int = 0
    mirror: bool = False

    def matrix(self) -> np.ndarray:
        """2x2 map of centred pixel coordinates, x right and y down."""
        turn = np.array([[0, -1], [1, 0]])
        m = np.diag([-1, 1]) if self.mirror else np.eye(2, dtype=int)
        return np.linalg.matrix_power(turn, self.quarter_turns % 4) @ m

    def relative_to(self, base: 'Orientation') -> 'Orientation':
        """The orientation d with self = d applied after base."""
        return from_matrix(self.matrix() @ np.round(np.linalg.inv(base.matrix())).astype(int))

    def as_dict(self) -> dict:
        return {'quarter_turns': self.quarter_turns % 4, 'mirror': bool(self.mirror)}


NATIVE = Orientation()
ALL = tuple(Orientation(q, m) for m in (False, True) for q in range(4))


def from_matrix(a) -> Orientation:
    a = np.asarray(a)
    return next(o for o in ALL if np.array_equal(o.matrix(), a))


def from_flips(flip_h: bool, flip_v: bool) -> Orientation:
    """A vertical flip is a mirror turned twice; both flips are two turns."""
    if flip_h and flip_v:
        return Orientation(2, False)
    if flip_v:
        return Orientation(2, True)
    return Orientation(0, bool(flip_h))


def current_orientation(state: dict) -> Orientation:
    """Orientation of the stream from the camera state: its two flips, else the mount while a flip is unread."""
    settings = (state or {}).get('settings') or {}
    flips = [settings.get(k) for k in FLIP_KEYS]
    # The core writes both flips with the inverted mount; an unread flip follows the mount.
    inverted = (state or {}).get('mount') == 'inverted'
    return from_flips(*(f if isinstance(f, bool) else inverted for f in flips))


def read_entry(doc: dict) -> Orientation:
    """The stored orientation of a calibration document; a file without the entry reads as native."""
    raw = doc.get(ENTRY) if isinstance(doc, dict) else None
    if raw is None:
        return NATIVE
    turns, mirror = (raw.get('quarter_turns'), raw.get('mirror')) if isinstance(raw, dict) else (None, None)
    if not (isinstance(turns, int) and not isinstance(turns, bool) and 0 <= turns <= 3 and isinstance(mirror, bool)):
        raise ValueError(f'{ENTRY} is not quarter_turns 0 to 3 and mirror true or false')
    return Orientation(turns, mirror)


def has_entry(doc) -> bool:
    return isinstance(doc, dict) and ENTRY in doc


def entry_text(o: Orientation) -> str:
    return f'{ENTRY}:\n  quarter_turns: {o.quarter_turns % 4}\n  mirror: {"true" if o.mirror else "false"}\n'


def with_entry(text: str, o: Orientation) -> str:
    """The file text with the orientation entry appended, every other byte as stored."""
    return text + ('' if not text or text.endswith('\n') else '\n') + entry_text(o)


def write_atomic(path, text: str) -> None:
    """Replaces path with text in one step, creating its folder."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix='.' + path.name + '.', suffix='.tmp', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


# ---- camera_info -----------------------------------------------------------------------------------------------

def info_from_doc(doc: dict) -> dict:
    """Intrinsics of a camera_info YAML document; a missing rectification or projection reads as identity and [K|0]."""
    k = [float(v) for v in doc['camera_matrix']['data']]
    r = doc.get('rectification_matrix')
    p = doc.get('projection_matrix')
    return {
        'width': int(doc['image_width']), 'height': int(doc['image_height']),
        'camera_name': str(doc.get('camera_name') or ''),
        'distortion_model': str(doc.get('distortion_model') or 'plumb_bob'),
        'K': k,
        'D': [float(v) for v in doc['distortion_coefficients']['data']],
        'R': [float(v) for v in r['data']] if isinstance(r, dict) else [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
        'P': [float(v) for v in p['data']] if isinstance(p, dict) else k[:3] + [0.0] + k[3:6] + [0.0] + k[6:] + [0.0],
    }


def rectification_error(r) -> str | None:
    """The refusal of a camera_info R that is not a rotation; None for a rotation."""
    m = np.reshape(np.asarray(r, float), (3, 3))
    if np.linalg.det(m) > 0 and np.abs(m @ m.T - np.eye(3)).max() <= ROTATION_TOLERANCE:
        return None
    return 'rectification_matrix is not a rotation'


def projection_error(p) -> str | None:
    """The refusal of a camera_info P that does not project the rectified image; None for one that does."""
    p = [float(v) for v in p]
    if p[0] > 0 and p[5] > 0 and p[4] == 0 and p[8:] == [0.0, 0.0, 1.0, 0.0]:
        return None
    return "projection_matrix is not [fx' 0 cx' Tx; 0 fy' cy' Ty; 0 0 1 0] with fx' and fy' above 0"


def camera_error(k, d, size) -> str | None:
    """The refusal a stored calibration file gets for a solved K and D, in its words: a value not finite, fx or fy
    not above 0, or the centre outside the image; None when they hold."""
    k, d = np.asarray(k, np.float64).ravel(), np.asarray(d, np.float64).ravel()
    w, h = size
    if not np.isfinite(k).all():
        return 'camera_matrix.data is not 9 finite numbers'
    if not np.isfinite(d).all():
        return f'distortion_coefficients.data is not {len(d)} finite numbers'
    if not (k[0] > 0 and k[4] > 0):
        return 'camera_matrix is not [fx 0 cx; 0 fy cy; 0 0 1] with fx and fy above 0'
    if not (0 <= k[2] <= w and 0 <= k[5] <= h):
        return f'camera_matrix centre {k[2]:g},{k[5]:g} outside the {w}x{h} image'
    return None


def focal_rise(objects, corners, size, k, d, rms: float) -> float:
    """The least rise of the squared reprojection error, in noise variances, of the pinhole solve again with fx and
    fy held FOCAL_OFF times off either way; near 0 when the views leave the focal length free."""
    import cv2
    dof = 2 * sum(len(c) for c in corners) - 9 - 6 * len(corners)
    if not (rms > 0 and dof > 0):
        return math.inf
    flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH
    criteria = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, FOCAL_ITERATIONS, 1e-16)
    rise = math.inf
    for s in (FOCAL_OFF, 1.0 / FOCAL_OFF):
        held = np.array(k, np.float64).reshape(3, 3)
        held[0, 0] *= s
        held[1, 1] *= s
        try:
            r = cv2.calibrateCamera(objects, corners, size, held, np.array(d, np.float64).reshape(1, -1), flags=flags,
                                    criteria=criteria)[0]
        except cv2.error:
            continue
        if math.isfinite(r):
            rise = min(rise, dof * (r * r / (rms * rms) - 1.0))
    return rise


def fisheye_covers(k, d, size) -> bool:
    """True when an equidistant K and D give each pixel out to the farthest image corner one ray: fx, fy above 0, the
    centre inside the image and the distorted angle rising with the ray angle up to that corner."""
    k, d = np.reshape(np.asarray(k, np.float64), (3, 3)), np.asarray(d, np.float64).ravel()
    w, h = size
    if not (np.isfinite(k).all() and np.isfinite(d).all() and len(d) == 4 and k[0, 0] > 0 and k[1, 1] > 0
            and 0 <= k[0, 2] <= w and 0 <= k[1, 2] <= h):
        return False
    reach = max(math.hypot((x - k[0, 2]) / k[0, 0], (y - k[1, 2]) / k[1, 1]) for x in (0, w) for y in (0, h))
    t = np.linspace(0.0, math.pi, 3601)
    td = t * (1.0 + d[0] * t ** 2 + d[1] * t ** 4 + d[2] * t ** 6 + d[3] * t ** 8)
    beyond = np.flatnonzero(td >= reach)
    return bool(len(beyond)) and bool((np.diff(td[:beyond[0] + 1]) > 0).all())


def _matrix_text(name, rows, cols, data) -> str:
    return f'{name}:\n  rows: {rows}\n  cols: {cols}\n  data: [{", ".join(repr(float(v)) for v in data)}]\n'


def board_entry_text(board: dict) -> str:
    keys = ('pattern', 'cols', 'rows', 'square_mm', 'marker_mm', 'dictionary', 'count_unit', 'lens_model')
    lines = ''.join(f'  {k}: {board[k]!r}\n' if isinstance(board[k], str) else f'  {k}: {board[k]}\n'
                    for k in keys if board.get(k) is not None)
    return f'{BOARD_ENTRY}:\n{lines}'


def info_text(info: dict, o: Orientation, board: dict = None, rms: float = None) -> str:
    """camera_info YAML in the layout camera_calibration writes, with the orientation entry and, when given, the
    board and the reprojection error."""
    return (f'image_width: {int(info["width"])}\nimage_height: {int(info["height"])}\n'
            f'camera_name: {info.get("camera_name") or "camera"}\n'
            + _matrix_text('camera_matrix', 3, 3, info['K'])
            + f'distortion_model: {info["distortion_model"]}\n'
            + _matrix_text('distortion_coefficients', 1, len(info['D']), info['D'])
            + _matrix_text('rectification_matrix', 3, 3, info['R'])
            + _matrix_text('projection_matrix', 3, 4, info['P'])
            + entry_text(o)
            + (board_entry_text(board) if board else '')
            + (f'{RMS_ENTRY}: {float(rms)!r}\n' if rms is not None else ''))


def read_board(doc) -> dict | None:
    """The board entry of a calibration document as board_dict gives it; None when absent or malformed."""
    raw = doc.get(BOARD_ENTRY) if isinstance(doc, dict) else None
    if not isinstance(raw, dict):
        return None
    board, why = board_from(raw)
    return None if why else board_dict(board)


def read_rms(doc) -> float | None:
    raw = doc.get(RMS_ENTRY) if isinstance(doc, dict) else None
    return float(raw) if _number(raw) else None


def _mirror(info: dict) -> dict:
    w = info['width']
    k, p, d, r = list(info['K']), list(info['P']), list(info['D']), list(info['R'])
    k[1], k[2] = -k[1], w - 1 - k[2]
    p[1], p[2], p[3] = -p[1], w - 1 - p[2], -p[3]
    if info['distortion_model'] in TANGENTIAL_MODELS and len(d) > 3:
        d[3] = -d[3]
    m = np.diag([-1.0, 1.0, 1.0])
    r = list((m @ np.reshape(r, (3, 3)) @ m).ravel())
    return dict(info, K=k, P=p, D=d, R=r)


def _turn(info: dict) -> dict:
    """One clockwise quarter turn; a skew term reads 0 after it."""
    h = info['height']
    k, p, d, r = info['K'], info['P'], list(info['D']), info['R']
    k2 = [k[4], 0.0, h - 1 - k[5], 0.0, k[0], k[2], 0.0, 0.0, 1.0]
    p2 = [p[5], 0.0, h - 1 - p[6], -p[7], 0.0, p[0], p[2], p[3], 0.0, 0.0, 1.0, 0.0]
    if info['distortion_model'] in TANGENTIAL_MODELS and len(d) > 3:
        d[2], d[3] = d[3], -d[2]
    t = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    r2 = list((t @ np.reshape(r, (3, 3)) @ t.T).ravel())
    return dict(info, width=info['height'], height=info['width'], K=k2, P=p2, D=d, R=r2)


def oriented(info: dict, stored: Orientation, current: Orientation) -> dict:
    """Intrinsics of a calibration taken at stored, for an image now at current."""
    d = current.relative_to(stored)
    out = _mirror(info) if d.mirror else dict(info)
    for _ in range(d.quarter_turns):
        out = _turn(out)
    return out


def oriented_text(text: str, current: Orientation, load) -> str:
    """The calibration file text for an image at current; load parses YAML text."""
    doc = load(text)
    stored = read_entry(doc)
    if stored == current:
        return text
    return info_text(oriented(info_from_doc(doc), stored, current), current)


def optical_turn(base: Orientation, current: Orientation) -> tuple:
    """Quaternion (x, y, z, w) of the optical frame of an image at current in that of an image at base.

    A mirror has no rotation equivalent: the frame stays unturned and only the intrinsics follow it.
    """
    d = current.relative_to(base)
    if d.mirror:
        return (0.0, 0.0, 0.0, 1.0)
    half = -math.pi / 4.0 * d.quarter_turns
    return (0.0, 0.0, math.sin(half), math.cos(half))


# ---- calibration board -----------------------------------------------------------------------------------------

def _aruco_dictionary(name: str):
    import cv2
    const = 'DICT_ARUCO_ORIGINAL' if name == 'aruco_orig' else 'DICT_' + name.upper()
    return cv2.aruco.Dictionary_get(getattr(cv2.aruco, const))


def _number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _unit(pattern, count_unit) -> str:
    return count_unit or NATIVE_UNITS.get(pattern, 'corners')


def detector_counts(pattern, count_unit, cols, rows) -> tuple:
    """(cols, rows) as the detector counts them: inner corners of a chessboard, squares of a ChArUco board."""
    unit = _unit(pattern, count_unit)
    if pattern == 'chessboard' and unit == 'squares':
        return cols - 1, rows - 1
    if pattern == 'charuco' and unit == 'corners':
        return cols + 1, rows + 1
    return cols, rows


def _count_range(pattern, unit) -> tuple:
    """(lowest, highest) count in the unit entered: CORNERS_RANGE in the detector count, 3 inner corners at least."""
    lo, hi = CORNERS_RANGE
    if pattern == 'chessboard' and unit == 'squares':
        return lo + 1, hi + 1
    if pattern == 'charuco':
        return (lo + 1, hi) if unit == 'squares' else (lo, hi - 1)
    return lo, hi


def board_error(cols, rows, square_mm, pattern='chessboard', marker_mm=None, dictionary=None, lens_model='pinhole',
                count_unit=None):
    """The refusal of a board description; None when it holds. Counts are in count_unit, the pattern's own unit when
    None; a circle grid counts circles."""
    if pattern not in PATTERNS:
        return f'pattern {pattern!r}, expected {", ".join(PATTERNS)}'
    if (lens_model or 'pinhole') not in LENS_MODELS:
        return f'lens model {lens_model!r}, expected {" or ".join(LENS_MODELS)}'
    unit = _unit(pattern, count_unit)
    if unit not in COUNT_UNITS:
        return f'count unit {count_unit!r}, expected {" or ".join(COUNT_UNITS)}'
    counts, size_name = PATTERNS[pattern]
    counts = counts if counts == 'circles' else unit
    lo, hi = _count_range(pattern, unit)
    for name, v in ((f'{counts} across', cols), (f'{counts} down', rows)):
        if not (isinstance(v, int) and not isinstance(v, bool) and lo <= v <= hi):
            return f'{name} {v!r}, expected {lo} to {hi}'
    lo, hi = SQUARE_MM_RANGE
    if not (_number(square_mm) and lo <= square_mm <= hi):
        return f'{size_name} {square_mm!r} mm, expected {lo:g} to {hi:g}'
    if pattern != 'charuco':
        return None
    if not (_number(marker_mm) and 0 < marker_mm < square_mm):
        return f'marker size {marker_mm!r} mm, expected above 0 and below the square size {square_mm:g}'
    if dictionary not in DICTIONARIES:
        return f'dictionary {dictionary!r}, expected one of {", ".join(DICTIONARIES)}'
    squares = detector_counts(pattern, unit, cols, rows)
    markers, size = squares[0] * squares[1] // 2, len(_aruco_dictionary(dictionary).bytesList)
    if markers > size:
        return f'{markers} markers on the board, dictionary {dictionary} holds {size}'
    return None


def board_args(cols, rows, square_mm, pattern='chessboard', marker_mm=None, dictionary=None, lens_model='pinhole',
               count_unit=None) -> tuple:
    """The Captures arguments of a valid board, counts as entered. A pinhole board in its pattern's own unit is
    (cols, rows, square_mm), plus the pattern for a circle grid and the marker and dictionary for ChArUco; any other
    is (cols, rows, square_mm, pattern, marker_mm, dictionary, lens_model, count_unit)."""
    lens, unit = lens_model or 'pinhole', _unit(pattern, count_unit)
    board = (int(cols), int(rows), float(square_mm))
    marker = (float(marker_mm), str(dictionary)) if pattern == 'charuco' else (None, None)
    if lens != 'pinhole' or unit != NATIVE_UNITS[pattern]:
        return board + (pattern,) + marker + (lens, unit)
    if pattern == 'charuco':
        return board + (pattern,) + marker
    return board if pattern == 'chessboard' else board + (pattern,)


def board_dict(board: tuple) -> dict:
    """{pattern, cols, rows, square_mm[, marker_mm, dictionary], count_unit, lens_model} of Captures arguments: the
    inverse of board_args."""
    pattern = board[3] if len(board) > 3 else 'chessboard'
    lens, unit = (board[6], board[7]) if len(board) > 7 else ('pinhole', NATIVE_UNITS[pattern])
    out = {'pattern': pattern, 'cols': int(board[0]), 'rows': int(board[1]), 'square_mm': float(board[2])}
    if pattern == 'charuco':
        out.update(marker_mm=float(board[4]), dictionary=str(board[5]))
    out.update(count_unit=unit, lens_model=lens)
    return out


def board_text(board: tuple) -> str:
    """'9x6 chessboard 25 mm': the board as a log line names it, with a count unit other than the pattern's own and a
    lens model other than pinhole."""
    d = board_dict(board)
    native = d['count_unit'] == NATIVE_UNITS[d['pattern']] or PATTERNS[d['pattern']][0] == 'circles'
    unit = '' if native else f' {d["count_unit"]}'
    lens = f', {d["lens_model"]}' if d['lens_model'] != 'pinhole' else ''
    return f'{d["cols"]}x{d["rows"]}{unit} {d["pattern"]} {d["square_mm"]:g} mm{lens}'


def same_board(a: tuple, b: tuple) -> bool:
    """True when two Captures arguments name one board as the detector sees it, whatever unit each counts in."""
    da, db = board_dict(a), board_dict(b)
    for d in (da, db):
        d['cols'], d['rows'] = detector_counts(d['pattern'], d.pop('count_unit'), d['cols'], d['rows'])
    return da == db


def frames_text(n: int) -> str:
    """'1 frame' or 'n frames'."""
    return '1 frame' if n == 1 else f'{n} frames'


def board_from(body) -> tuple:
    """(Captures arguments, None) of a capture request, or (None, refusal); no pattern is a chessboard, no lens_model
    is pinhole and no count_unit is the pattern's own unit."""
    body = body if isinstance(body, dict) else {}
    args = (body.get('cols'), body.get('rows'), body.get('square_mm'), body.get('pattern') or 'chessboard',
            body.get('marker_mm'), body.get('dictionary'), body.get('lens_model') or 'pinhole',
            body.get('count_unit') or None)
    why = board_error(*args)
    return (None, why) if why else (board_args(*args), None)


def jpeg_size(data) -> tuple | None:
    """(width, height) from the frame header of JPEG bytes; None for anything else."""
    buf = bytes(data)
    if len(buf) < 4 or buf[:2] != b'\xff\xd8':
        return None
    i = 2
    while i + 9 < len(buf):
        if buf[i] != 0xFF:
            i += 1
            continue
        marker = buf[i + 1]
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        if marker == 0xFF:
            i += 1
            continue
        length = int.from_bytes(buf[i + 2:i + 4], 'big')
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            return int.from_bytes(buf[i + 7:i + 9], 'big'), int.from_bytes(buf[i + 5:i + 7], 'big')
        if marker == 0xDA or length < 2:
            return None
        i += 2 + length
    return None


def decode_gray(data, max_width=None, width=None) -> tuple:
    """(grey image, reduction) of JPEG bytes or a BGR or grey array; the reduction is the smallest of REDUCTIONS that
    keeps the width at or under max_width, from the width given or read from the JPEG header."""
    import cv2
    if isinstance(data, np.ndarray):
        return (data if data.ndim == 2 else cv2.cvtColor(data, cv2.COLOR_BGR2GRAY)), 1
    raw = bytes(data)
    buf = np.frombuffer(raw, np.uint8)
    scale = 1
    if max_width:
        if not width:
            size = jpeg_size(raw)
            width = size[0] if size else None
        if width:
            scale = next((r for r in REDUCTIONS if width / r <= max_width), REDUCTIONS[-1])
    flags = {1: cv2.IMREAD_GRAYSCALE, 2: cv2.IMREAD_REDUCED_GRAYSCALE_2, 4: cv2.IMREAD_REDUCED_GRAYSCALE_4,
             8: cv2.IMREAD_REDUCED_GRAYSCALE_8}
    gray = cv2.imdecode(buf, flags[scale])
    if gray is None:
        raise ValueError('frame is not a JPEG image')
    return gray, scale


class Captures:
    """Board points of the distinct views captured for one stream, all at one size and one orientation, and their
    solve in the board's lens model."""

    def __init__(self, cols: int, rows: int, square_mm: float, pattern: str = 'chessboard',
                 marker_mm: float = None, dictionary: str = None, lens_model: str = 'pinhole',
                 count_unit: str = None):
        why = board_error(cols, rows, square_mm, pattern, marker_mm, dictionary, lens_model, count_unit)
        if why:
            raise ValueError(why)
        self.board = board_args(cols, rows, square_mm, pattern, marker_mm, dictionary, lens_model, count_unit)
        self.pattern = pattern
        self.lens_model = lens_model or 'pinhole'
        self.cols, self.rows = detector_counts(pattern, count_unit, int(cols), int(rows))
        self.square_mm = float(square_mm)
        self.size = None
        self.orientation = None
        self.corners = []
        self.objects = []
        self.views = []
        self.solved = None
        self._charuco = None

    def _grid(self) -> np.ndarray:
        """Board points in metres, row by row; an asymmetric row sits one spacing right of the row above."""
        cols, rows, s = self.cols, self.rows, self.square_mm / 1000.0
        c, r = np.meshgrid(np.arange(cols), np.arange(rows))
        x = 2 * c + r % 2 if self.pattern == 'acircles' else c
        return np.column_stack([x.ravel() * s, r.ravel() * s, np.zeros(cols * rows)]).astype(np.float32)

    def refine(self, gray, points) -> np.ndarray:
        """Chessboard corners moved to sub-pixel accuracy in the grey image; other patterns return as given."""
        import cv2
        pts = np.ascontiguousarray(np.asarray(points, np.float32).reshape(-1, 1, 2))
        if self.pattern != 'chessboard':
            return pts
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
        return cv2.cornerSubPix(gray, pts, (5, 5), (-1, -1), criteria)

    def detect(self, gray) -> np.ndarray | None:
        """(N, 2) float32 image points of the board in a grey image without refinement, or None; keeps nothing."""
        found = self._find(gray, refine=False)
        return None if found is None else np.asarray(found[0], np.float32).reshape(-1, 2)

    def _find(self, gray, refine: bool = True) -> tuple:
        """(image points, board points) of the board in a grey image, or None."""
        import cv2
        cols, rows = self.cols, self.rows
        if self.pattern == 'chessboard':
            # No CALIB_CB_FAST_CHECK: it rejects a far board, squares of about 12 px.
            flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
            found, corners = cv2.findChessboardCorners(gray, (cols, rows), flags=flags)
            if not found:
                return None
            return (self.refine(gray, corners) if refine else corners), self._grid()
        if self.pattern in ('circles', 'acircles'):
            params = cv2.SimpleBlobDetector_Params()
            # The default bound of 5000 px drops the circles of a board held close to the lens.
            params.maxArea = float(gray.size) / 4.0
            grid = cv2.CALIB_CB_SYMMETRIC_GRID if self.pattern == 'circles' else cv2.CALIB_CB_ASYMMETRIC_GRID
            found, centres = cv2.findCirclesGrid(gray, (cols, rows), flags=grid,
                                                 blobDetector=cv2.SimpleBlobDetector_create(params))
            return (centres, self._grid()) if found else None
        if self._charuco is None:
            marker_mm, dictionary = self.board[4], self.board[5]
            d = _aruco_dictionary(dictionary)
            self._charuco = (d, cv2.aruco.CharucoBoard_create(cols, rows, self.square_mm / 1000.0, marker_mm / 1000.0,
                                                              d))
        d, board = self._charuco
        markers, ids, _ = cv2.aruco.detectMarkers(gray, d)
        if ids is None or not len(ids):
            return None
        n, corners, corner_ids = cv2.aruco.interpolateCornersCharuco(markers, ids, gray, board)
        if corners is None or n < CHARUCO_CORNERS_MIN:
            return None
        obj = np.asarray(board.chessboardCorners, np.float32)[corner_ids.ravel()]
        # Corners on one board row or column fix no homography: the solve fails while such a view is kept.
        if np.linalg.matrix_rank(obj[:, :2] - obj[:, :2].mean(0)) < 2:
            return None
        return corners, obj

    def _check(self, size: tuple, orientation: Orientation) -> None:
        if self.size is not None and size != self.size:
            raise ValueError(f'frame {size[0]}x{size[1]}, captures {self.size[0]}x{self.size[1]}. Clear frames')
        if self.orientation is not None and orientation != self.orientation:
            raise ValueError('image orientation changed since the first capture. Clear frames')

    def _top_first(self, pts: np.ndarray) -> np.ndarray:
        """Chessboard corners in the order the ROS calibrator measures them: the first row on top, and on a square
        grid the last corner right of and below the first. Other patterns return as given."""
        if self.pattern != 'chessboard':
            return pts
        if self.cols != self.rows:
            return pts[::-1] if pts[0, 1] > pts[-1, 1] else pts
        right, down = pts[-1] - pts[0] >= 0
        if right and down:
            return pts
        if not right and not down:
            return pts[::-1]
        return np.rot90(pts.reshape(self.rows, self.cols, 2), 1 if right else 3).reshape(-1, 2)

    def _outside(self, pts: np.ndarray, obj: np.ndarray) -> tuple:
        """(up_left, up_right, down_right, down_left) image points of the board as the ROS calibrator takes them: the
        grid's outer corners, for ChArUco the corners of the largest rectangle of seen corners."""
        if self.pattern != 'charuco':
            pts = self._top_first(pts)
            return pts[0], pts[self.cols - 1], pts[-1], pts[-self.cols]
        s = self.square_mm / 1000.0
        seen = {(int(round(x / s)) - 1, int(round(y / s)) - 1): i for i, (x, y, _) in enumerate(obj)}
        by_row = {}
        for u, v in seen:
            by_row.setdefault(v, set()).add(u)
        rows = sorted(by_row)
        best, rect = 0, None
        for i, y1 in enumerate(rows):
            for y2 in rows[i:]:
                xs = by_row[y1] & by_row[y2]
                area = (max(xs) - min(xs) + 1) * (y2 - y1 + 1) if xs else 0
                if area > best:
                    best, rect = area, (min(xs), max(xs), y1, y2)
        x1, x2, y1, y2 = rect
        return tuple(pts[seen[k]] for k in ((x1, y2), (x2, y2), (x2, y1), (x1, y1)))

    def view(self, points, objects, size: tuple) -> tuple:
        """(x, y, size, skew) of a view, each 0 to 1, as the ROS calibrator measures a sample; objects None takes the
        whole grid."""
        pts = np.asarray(points, np.float64).reshape(-1, 2)
        obj = self._grid() if objects is None else np.asarray(objects, np.float64).reshape(-1, 3)
        ul, ur, dr, dl = self._outside(pts, obj)
        p, q = (dr - ur) + (dl - dr), (ur - ul) + (dr - ur)
        area = abs(p[0] * q[1] - p[1] * q[0]) / 2.0
        a, b = ul - ur, dr - ur
        norm = float(np.linalg.norm(a) * np.linalg.norm(b))
        angle = math.acos(max(-1.0, min(1.0, float(np.dot(a, b)) / norm))) if norm > 0 else math.pi / 2.0
        border = math.sqrt(area)
        w, h = float(size[0]), float(size[1])
        x = min(1.0, max(0.0, (float(pts[:, 0].mean()) - border / 2.0) / max(1.0, w - border)))
        y = min(1.0, max(0.0, (float(pts[:, 1].mean()) - border / 2.0) / max(1.0, h - border)))
        return x, y, math.sqrt(area / (w * h)), min(1.0, 2.0 * abs(math.pi / 2.0 - angle))

    def coverage(self) -> dict:
        """{x, y, size, skew}, each 0 to 1: the span of the kept views over COVERAGE_SPANS, as the ROS calibrator
        fills its bars; size and skew span from 0."""
        out = {}
        for i, (name, span) in enumerate(COVERAGE_SPANS.items()):
            values = [v[i] for v in self.views]
            low = 0.0 if name in ('size', 'skew') else min(values, default=0.0)
            out[name] = round(min(1.0, (max(values, default=0.0) - low) / span), 3)
        return out

    def add_points(self, points, objects, size: tuple, orientation: Orientation) -> int:
        """Keeps found image points with their board points for a frame of size; the count kept. ValueError for a
        mixed size or orientation, ViewTooClose for a view within DISTINCT_MIN of a kept one. objects None takes the
        whole grid."""
        size = (int(size[0]), int(size[1]))
        self._check(size, orientation)
        pts = np.ascontiguousarray(np.asarray(points, np.float32).reshape(-1, 1, 2))
        obj = self._grid() if objects is None else np.asarray(objects, np.float32).reshape(-1, 3)
        if len(pts) != len(obj) or not len(pts):
            raise ValueError(f'{len(pts)} image points for {len(obj)} board points')
        view = self.view(pts, obj, size)
        if any(sum(abs(a - b) for a, b in zip(view, kept)) <= DISTINCT_MIN for kept in self.views):
            raise ViewTooClose(TOO_CLOSE)
        self.size, self.orientation = size, orientation
        self.corners.append(pts)
        self.objects.append(obj)
        self.views.append(view)
        self.solved = None
        return len(self.corners)

    def solve(self, camera_name: str = '') -> tuple:
        """(camera_info dict, RMS reprojection error in px) of the captured frames: plumb_bob with five terms for a
        pinhole lens, equidistant with four for a fisheye lens. P is [K|0] for a pinhole lens and, for a fisheye lens,
        the rectified camera keeping no invalid pixel. SolveFailed for a camera a stored file would be refused for, and
        for a pinhole camera whose focal length the views do not fix within FOCAL_OFF."""
        import cv2
        if len(self.corners) < FRAMES_MIN:
            raise ValueError(f'{frames_text(len(self.corners))} with the board, need {FRAMES_MIN}. Capture more frames')
        if self.lens_model == 'fisheye':
            rms, k, d, p = self._solve_fisheye()
        else:
            rms, k, d, _, _ = cv2.calibrateCamera(self.objects, self.corners, self.size, None, None)
            d = np.asarray(d, np.float64).ravel()[:5]
            # Views close to facing the camera leave the focal length and centre free to drift outside the image.
            why = camera_error(k, d, self.size)
            if why:
                raise SolveFailed(SOLVE_REFUSED.format(why=why))
            # Such views also fit a focal length several times off as well as the true one, the centre inside.
            if focal_rise(self.objects, self.corners, self.size, k, d, rms) < FOCAL_RISE_MIN:
                why = f'focal length {k[0, 0]:.0f} px not determined within {(FOCAL_OFF - 1) * 100:.0f} %'
                raise SolveFailed(SOLVE_REFUSED.format(why=why))
            p = k
        k = [float(v) for v in np.asarray(k).ravel()]
        p = [float(v) for v in np.asarray(p).ravel()]
        info = {'width': self.size[0], 'height': self.size[1], 'camera_name': camera_name or 'camera',
                'distortion_model': LENS_MODELS[self.lens_model], 'K': k,
                'D': [float(v) for v in np.asarray(d).ravel()],
                'R': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                'P': p[:3] + [0.0] + p[3:6] + [0.0] + p[6:] + [0.0]}
        self.solved = (info, float(rms))
        return self.solved

    def _solve_fisheye(self) -> tuple:
        """(rms, K, D, new K) of the equidistant solve; SolveFailed when its lens does not cover the image."""
        import cv2
        objects = [np.asarray(o, np.float64).reshape(-1, 1, 3) for o in self.objects]
        corners = [np.asarray(c, np.float64).reshape(-1, 1, 2) for c in self.corners]
        w, h = self.size
        # OpenCV's own start, f = max(w, h) / pi, puts the image corners past 90 degrees and a view there fails.
        f0 = math.hypot(w, h) / 2.0 / FISHEYE_START_RAD
        k0 = np.array([[f0, 0.0, w / 2.0], [0.0, f0, h / 2.0], [0.0, 0.0, 1.0]])
        flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
                 | cv2.fisheye.CALIB_USE_INTRINSIC_GUESS)
        criteria = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 100, 1e-9)
        try:
            rms, k, d, _, _ = cv2.fisheye.calibrate(objects, corners, self.size, k0, np.zeros((4, 1)),
                                                    flags=flags, criteria=criteria)
            k, d = np.asarray(k, np.float64), np.asarray(d, np.float64).ravel()[:4]
            if not (math.isfinite(rms) and fisheye_covers(k, d, self.size)):
                raise SolveFailed(SOLVE_FAILED)
            p = np.asarray(cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
                k, d, self.size, np.eye(3), balance=0.0), np.float64)
        except cv2.error:
            raise SolveFailed(SOLVE_FAILED) from None
        if not (np.isfinite(p).all() and p[0, 0] > 0 and p[1, 1] > 0 and 0 <= p[0, 2] <= w and 0 <= p[1, 2] <= h):
            raise SolveFailed(SOLVE_FAILED)
        return float(rms), k, d, p
