"""This module holds the Skydroid TOP protocol frames, checksums, builders and reply parsers.

TOP protocol V1.1.8 and V1.2.0; the tags each camera model answers are in its profile.
"""

from __future__ import annotations

import dataclasses
import datetime
import math
from dataclasses import dataclass
from typing import NamedTuple

ADDRESSES = frozenset('UMDEG')
HOST = 'U'
GIMBAL = 'G'
SYSTEM = 'D'
HEADER_FIXED = '#TP'
HEADER_VARIABLE = '#tp'
HEADERS = (HEADER_FIXED, HEADER_VARIABLE)
MAX_DATA = 0xF
CRLF = '\r\n'
FRAME_OVERHEAD = 12

G_TAGS = frozenset({
    'PTZ', 'GSY', 'GSP', 'GSR', 'GSM', 'GAY', 'GAP', 'GAR', 'GAM', 'GDM', 'GAA',
    'GAC', 'SUM', 'GOT', 'FAE', 'FAI', 'IET',
})
VARIABLE_TAGS = frozenset({
    'IPV', 'GTW', 'DNS', 'BNS', 'TIM', 'VOM', 'VER', 'EXT', 'UID',
})
# Reads of these tags use '#tp' although the request data is '00'.
VARIABLE_READ_TAGS = frozenset({'IPV', 'GTW', 'DNS', 'BNS'})
# These variable tags go out with the '#TP' header whatever their data length.
SDK_FIXED_HEADER_TAGS = frozenset({'TIM', 'VOM', 'IPV', 'GTW'})
THERMAL_TAGS = frozenset({
    'TSM', 'TAS', 'TDI', 'TIB', 'TIC', 'TAR', 'TTR', 'TGM',
})

PTZ_CODES: dict[str, int] = {
    'stop': 0x00, 'up': 0x01, 'down': 0x02, 'left': 0x03, 'right': 0x04,
    'center': 0x05, 'follow': 0x06, 'lock': 0x07, 'follow_lock_toggle': 0x08,
    'calibrate': 0x09, 'hoist': 0x0A, 'inverted': 0x0B,
    'calibrate_horizontal': 0x0C, 'calibrate_vertical': 0x0D,
    'trim_x_plus': 0x0E, 'trim_x_minus': 0x0F, 'trim_y_plus': 0x10,
    'trim_y_minus': 0x11, 'trim_z_plus': 0x12, 'trim_z_minus': 0x13,
    'trim_clear': 0x14,
}
PALETTES: dict[str, str] = {
    'white_hot': '01', 'sepia': '03', 'ironbow': '04', 'rainbow': '05',
    'night': '06', 'aurora': '07', 'red_hot': '08', 'jungle': '09',
    'medical': '0A', 'black_hot': '0B', 'glory_hot': '0C',
}
AWB_MODES: dict[str, str] = {
    'auto': '0', 'night': '1', 'incandescent': '2', 'fluorescent': '3',
    'warm_fluorescent': '4', 'daylight': '5', 'cloudy': '6', 'twilight': '7',
    'shade': '8', 'awb_plus': 'A', 'awb_minus': 'B',
}
ZOOM_PRESETS: dict[str, str] = {
    'original': '00', '0x': '00', '1x': '01', '2x': '02', '3x': '03',
    '4x': '04', 'in': '0A', 'out': '0B', 'tele': '0C', 'wide': '0D',
}
RECORD_RESOLUTIONS: dict[str, str] = {
    '720p': '0', '1080p': '1', '2k': '2', '4k': '3',
}
THERMAL_SCENES: dict[str, str] = {
    'general': '00', 'patrol': '01', 'manual': '02', 'low_temp': '03', 'linear': '04',
    'low_contrast': '05', 'high_contrast': '06', 'highlight': '07', 'reserve_1': '08',
    'reserve_2': '09', 'reserve_3': '0A', 'reserve_4': '0B', 'rescue': '0C', 'urban': '0D',
    'temp_measure': '0E', 'outdoors': '0F',
}
FAI_MODES: dict[str, str] = {'vtol': '00', 'fixed_wing': '01'}
SD_CAPACITY_DATA = ('00', '01')
# The capacity read sends 01; a reply of five N chars means no card.
SD_CAPACITY_REQUEST = '01'
SD_NO_CARD = 'NNNNN'
NO_LENS = 'N'
# Single-lens units read only the main char; '0' goes in the other.
UNUSED_LENS = '0'
SECONDARY_CHARS = (NO_LENS, UNUSED_LENS)
RECORD_ACTIONS: dict[str, str] = {'stop': '00', 'start': '01', 'toggle': '0A'}
TRACK_FRAME_W = 1280
TRACK_FRAME_H = 720
ANGLE_LIMIT_CDEG = 9000
SPEED_MAX = 127
ANGLE_SPEED_MAX = 127
GAM_SPEED_MAX = 99
GDM_SPEED_MAX = 99
STREAM_RATE_MAX_HZ = 100
BITRATE_RANGE_KBPS = (100, 10240)
LASER_RANGE_DM = (0x0032, 0x2710)
GIMBAL_VERSION_REQUEST = b'AT+VER -?\r\n'
AT_END = b'\r\n'

_HEX = frozenset('0123456789ABCDEFabcdef')


class ProtocolError(ValueError):
    pass


def checksum(body: str) -> str:
    return '%02X' % (sum(body.encode('ascii')) & 0xFF)


def _header(header: str | None, variable: bool) -> str:
    if header is None:
        return HEADER_VARIABLE if variable else HEADER_FIXED
    if header not in HEADERS:
        allowed = ', '.join(HEADERS)
        raise ProtocolError(f'header  {header!r}, allowed {allowed}')
    return header


@dataclass(frozen=True)
class Frame:
    src: str
    dst: str
    rw: str
    tag: str
    data: str
    variable: bool
    # C12 firmware VER replies: the length char counts bytes of hex data.
    byte_count: bool = False
    crlf: bool = False

    def __post_init__(self):
        if self.src not in ADDRESSES or self.dst not in ADDRESSES:
            raise ProtocolError(f'address  {self.src}{self.dst}')
        if self.rw not in ('w', 'r'):
            raise ProtocolError(f'rw  {self.rw!r}')
        if len(self.tag) != 3:
            raise ProtocolError(f'tag  {self.tag!r}')
        if self.byte_count:
            if (len(self.data) % 2 or len(self.data) > 2 * MAX_DATA
                    or any(c not in _HEX for c in self.data)):
                raise ProtocolError(f'byte count data  {self.data!r}')
        elif len(self.data) > MAX_DATA:
            raise ProtocolError(
                f'data length  {len(self.data)}, max {MAX_DATA}')
        if not self.data.isascii() or '#' in self.data:
            raise ProtocolError(f'data  {self.data!r}')

    def body(self, header: str | None = None) -> str:
        head = _header(header, self.variable)
        n = len(self.data) // 2 if self.byte_count else len(self.data)
        return (f'{head}{self.src}{self.dst}{n:X}'
                f'{self.rw}{self.tag}{self.data}')

    def encode(self, header: str | None = None) -> bytes:
        """Wire bytes; header HEADER_FIXED or HEADER_VARIABLE overrides the frame header case."""
        body = self.body(header)
        end = CRLF if self.crlf else ''
        return (body + checksum(body) + end).encode('ascii')


def parse(raw: bytes) -> Frame:
    try:
        text = raw.decode('ascii').strip()
    except UnicodeDecodeError as exc:
        raise ProtocolError('frame  non-ascii') from exc
    header = text[:3]
    if header not in HEADERS:
        raise ProtocolError(f'header  {header!r}')
    if len(text) < FRAME_OVERHEAD:
        raise ProtocolError(
            f'frame length  {len(text)}, min {FRAME_OVERHEAD}')
    length_char = text[5]
    if length_char not in _HEX:
        raise ProtocolError(f'length  {length_char!r}')
    n = int(length_char, 16)
    byte_count = n > 0 and len(text) == FRAME_OVERHEAD + 2 * n
    if len(text) != FRAME_OVERHEAD + n and not byte_count:
        raise ProtocolError(
            f'frame length  {len(text)}, expected {FRAME_OVERHEAD + n}'
            + (f' or {FRAME_OVERHEAD + 2 * n}' if n else ''))
    body, cs = text[:-2], text[-2:]
    if cs.upper() != checksum(body):
        raise ProtocolError(f'checksum  {cs}, expected {checksum(body)}')
    return Frame(src=text[3], dst=text[4], rw=text[6], tag=text[7:10],
                 data=text[10:-2], variable=header == HEADER_VARIABLE,
                 byte_count=byte_count)


def find_header(buf: bytes, start: int = 0) -> int:
    """Index of the first '#TP' or '#tp' at or after start, -1 without one."""
    i = buf.find(b'#', start)
    while i >= 0 and buf[i + 1:i + 3] not in (b'TP', b'tp'):
        i = buf.find(b'#', i + 1)
    return i


def _partial_header_tail(buf: bytes) -> bytes:
    for k in (2, 1):
        tail = buf[-k:]
        if len(tail) == k and (b'#TP'.startswith(tail)
                               or b'#tp'.startswith(tail)):
            return tail
    return b''


def parse_stream(buf: bytes) -> tuple[list[Frame], bytes]:
    frames: list[Frame] = []
    pos = 0
    while True:
        start = find_header(buf, pos)
        if start < 0:
            return frames, _partial_header_tail(buf[pos:])
        if len(buf) - start < 6:
            return frames, buf[start:]
        length_char = chr(buf[start + 5])
        if length_char not in _HEX:
            pos = start + 1
            continue
        n = int(length_char, 16)
        ends = [start + FRAME_OVERHEAD + n]
        if n:
            ends.append(start + FRAME_OVERHEAD + 2 * n)
        frame, end, short = None, 0, False
        for end in ends:
            if end > len(buf):
                short = True
                break
            try:
                frame = parse(buf[start:end])
                break
            except ProtocolError:
                continue
        if frame is not None:
            frames.append(frame)
            pos = end
            continue
        # Data never carries '#': a later header means a lost tail.
        if short and find_header(buf, start + 1) < 0:
            return frames, buf[start:]
        pos = start + 1


def is_error_reply(f: Frame) -> bool:
    return f.tag == 'ERE'


def hexn(v: int, n: int) -> str:
    v = int(v)
    if not 0 <= v < 16 ** n:
        raise ValueError(f'value  {v}, expected 0 to {16 ** n - 1}')
    return '%0*X' % (n, v)


def u8(v: int) -> str:
    return hexn(v, 2)


def u16(v: int) -> str:
    return hexn(v, 4)


def s8(v: int) -> str:
    v = int(v)
    if not -0x80 <= v <= 0x7F:
        raise ValueError(f'value  {v}, expected -128 to 127')
    return '%02X' % (v & 0xFF)


def s16(v: int) -> str:
    v = int(v)
    if not -0x8000 <= v <= 0x7FFF:
        raise ValueError(f'value  {v}, expected -32768 to 32767')
    return '%04X' % (v & 0xFFFF)


def to_int(s: str) -> int:
    if not s or any(c not in _HEX for c in s):
        raise ProtocolError(f'hex  {s!r}')
    return int(s, 16)


def _to_signed(s: str, chars: int) -> int:
    if len(s) != chars:
        raise ProtocolError(f'hex  {s!r}, expected {chars} chars')
    v = to_int(s)
    bits = chars * 4
    return v - (1 << bits) if v >= 1 << (bits - 1) else v


def to_s8(s: str) -> int:
    return _to_signed(s, 2)


def to_s16(s: str) -> int:
    return _to_signed(s, 4)


def command(tag: str, rw: str, data: str, dst: str) -> Frame:
    if dst == GIMBAL or tag not in VARIABLE_TAGS or tag in SDK_FIXED_HEADER_TAGS:
        variable = False
    else:
        variable = len(data) != 2 or tag in VARIABLE_READ_TAGS
    return Frame(src=HOST, dst=dst, rw=rw, tag=tag, data=data,
                 variable=variable)


def _g(tag: str, data: str) -> Frame:
    return command(tag, 'w', data, GIMBAL)


def _dw(tag: str, data: str) -> Frame:
    return command(tag, 'w', data, SYSTEM)


def _dr(tag: str, data: str = '00') -> Frame:
    return command(tag, 'r', data, SYSTEM)


def _flag(on: bool) -> str:
    return '1' if on else '0'


def _check_range(name: str, v: int, lo: int, hi: int) -> int:
    v = int(v)
    if not lo <= v <= hi:
        raise ValueError(f'{name}  {v}, expected {lo} to {hi}')
    return v


def _cdeg(deg: float, limit: int | None = ANGLE_LIMIT_CDEG) -> int:
    if not math.isfinite(deg):
        raise ValueError(f'angle  {deg}')
    v = int(round(deg * 100))
    if limit is not None and abs(v) > limit:
        lim = f'{limit / 100:g}'
        raise ValueError(f'angle  {deg} deg, expected -{lim} to {lim}')
    return v


def _lookup(name: str, value: str, table: dict[str, str],
            extra: tuple[str, ...] = ()) -> str:
    if value in table:
        return table[value]
    if value in extra:
        return value
    allowed = ', '.join(list(table) + list(extra))
    raise ValueError(f'{name}  {value!r}, allowed {allowed}')


def _code(name: str, code: str, table: dict[str, str]) -> str:
    code = code.upper()
    if code not in table.values():
        allowed = ', '.join(dict.fromkeys(table.values()))
        raise ValueError(f'{name}  {code!r}, allowed {allowed}')
    return code


def _lens_char(name: str, value: str | None, table: dict[str, str]) -> str:
    if value is None:
        return UNUSED_LENS
    codes = tuple(dict.fromkeys(table.values()))
    return _lookup(name, value, table, SECONDARY_CHARS + codes)


def ptz(code: int) -> Frame:
    if code not in PTZ_CODES.values():
        raise ValueError(
            f'ptz code  {code}, expected 0 to {max(PTZ_CODES.values())}')
    return _g('PTZ', u8(code))


def _speed(v: int) -> str:
    return s8(_check_range('speed', v, -SPEED_MAX, SPEED_MAX))


def speed_yaw(v: int) -> Frame:
    return _g('GSY', _speed(v))


def speed_pitch(v: int) -> Frame:
    return _g('GSP', _speed(v))


def _angle_data(deg: float, speed: int, speed_max: int) -> str:
    return s16(_cdeg(deg)) + u8(
        _check_range('angle speed', speed, 0, speed_max))


def angle_yaw(deg: float, speed: int) -> Frame:
    return _g('GAY', _angle_data(deg, speed, ANGLE_SPEED_MAX))


def angle_pitch(deg: float, speed: int) -> Frame:
    return _g('GAP', _angle_data(deg, speed, ANGLE_SPEED_MAX))


def angle_roll(deg: float, speed: int) -> Frame:
    return _g('GAR', _angle_data(deg, speed, ANGLE_SPEED_MAX))


def angle_yaw_pitch(yaw_deg: float, yaw_speed: int, pitch_deg: float,
                    pitch_speed: int) -> Frame:
    return _g('GAM', _angle_data(yaw_deg, yaw_speed, GAM_SPEED_MAX)
              + _angle_data(pitch_deg, pitch_speed, GAM_SPEED_MAX))


def relative_yaw_pitch(dyaw_deg: float, dpitch_deg: float, speed: int) -> Frame:
    """GDM frame turning yaw and pitch by the given degrees at one speed."""
    return _g('GDM', _angle_data(dyaw_deg, speed, GDM_SPEED_MAX)
              + _angle_data(dpitch_deg, speed, GDM_SPEED_MAX))


def attitude_stream(rate_hz: int) -> Frame:
    rate = _check_range('rate', rate_hz, 0, STREAM_RATE_MAX_HZ)
    return _g('GAA', u8(rate))


def track_confirm(on: bool) -> Frame:
    return _g('SUM', '0' + _flag(on))


def track_point(x_px: int, y_px: int) -> Frame:
    x = _check_range('x', x_px, 0, TRACK_FRAME_W)
    y = _check_range('y', y_px, 0, TRACK_FRAME_H)
    return _g('GOT', u16(x) + u16(y))


def _wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _fai_mode(mode: str | int | None) -> str:
    if mode is None:
        return ''
    if isinstance(mode, bool) or not isinstance(mode, (str, int)):
        raise ValueError(f'fai mode  {mode!r}')
    if isinstance(mode, int):
        if mode not in (0, 1):
            raise ValueError(f'fai mode  {mode}, allowed 0, 1')
        return u8(mode)
    return _lookup('fai mode', mode, FAI_MODES)


def autopilot_attitude(yaw_deg: float, pitch_deg: float, roll_deg: float,
                       mode: str | int | None = None) -> Frame:
    data = ''.join(s16(_cdeg(_wrap180(d), limit=None))
                   for d in (yaw_deg, pitch_deg, roll_deg))
    return _g('FAI', data + _fai_mode(mode))


def exposure_get() -> Frame:
    return Frame(src=HOST, dst=GIMBAL, rw='r', tag='IET', data='0000',
                 variable=True)


def record(action: str) -> Frame:
    return _dw('REC', _lookup('record action', action, RECORD_ACTIONS))


def record_status() -> Frame:
    return _dr('REC')


def capture(crlf: bool = False) -> Frame:
    return dataclasses.replace(_dw('CAP', '01'), crlf=bool(crlf))


def record_resolution_set(main: str,
                          secondary: str | None = UNUSED_LENS) -> Frame:
    x = _lens_char('secondary resolution', secondary, RECORD_RESOLUTIONS)
    y = _lookup('main resolution', main, RECORD_RESOLUTIONS, (NO_LENS,))
    return _dw('VID', x + y)


def record_resolution_get() -> Frame:
    return _dr('VID')


def sd_capacity(data: str = '00') -> Frame:
    if data not in SD_CAPACITY_DATA:
        raise ValueError(
            f'sdc data  {data!r}, allowed {", ".join(SD_CAPACITY_DATA)}')
    return _dr('SDC', data)


def awb_set(main: str, secondary: str | None = UNUSED_LENS) -> Frame:
    x = _lens_char('secondary awb', secondary, AWB_MODES)
    y = _lookup('main awb', main, AWB_MODES, (NO_LENS,))
    return _dw('AWB', x + y)


def awb_plus(secondary: str | None = UNUSED_LENS) -> Frame:
    return awb_set('awb_plus', secondary)


def awb_minus(secondary: str | None = UNUSED_LENS) -> Frame:
    return awb_set('awb_minus', secondary)


def awb_get() -> Frame:
    return _dr('AWB')


def image_quality_set(lens: int, style: int, hue: int, brightness: int,
                      saturation: int, contrast: int,
                      sharpness: int) -> Frame:
    levels = (hue, brightness, saturation, contrast, sharpness)
    data = (hexn(lens, 1) + hexn(_check_range('style', style, 0, 3), 1)
            + ''.join(u8(v) for v in levels))
    return _dw('IQE', data)


def image_quality_get() -> Frame:
    return _dr('IQE')


def time_set(dt: datetime.datetime) -> Frame:
    data = f'{dt:%H%M%S}.{dt.microsecond // 10000:02d}{dt:%d%m%y}'
    return _dw('TIM', data)


def zoom_set(code: str) -> Frame:
    return _dw('DZM', _code('zoom code', code, ZOOM_PRESETS))


def zoom_get() -> Frame:
    return _dr('DZM')


def palette_set(code: str) -> Frame:
    return _dw('IMG', _code('palette code', code, PALETTES))


def palette_get() -> Frame:
    return _dr('IMG')


def _address(ip: str) -> str:
    if (not ip or len(ip) > MAX_DATA
            or any(c not in '0123456789.' for c in ip)):
        raise ValueError(f'address  {ip!r}')
    return ip


def ip_get() -> Frame:
    return _dr('IPV')


def ip_set(ip: str) -> Frame:
    return _dw('IPV', _address(ip))


def gateway_get() -> Frame:
    return _dr('GTW')


def gateway_set(ip: str) -> Frame:
    return _dw('GTW', _address(ip))


def dns_set(ip: str) -> Frame:
    return _dw('DNS', _address(ip))


def backup_dns_set(ip: str) -> Frame:
    return _dw('BNS', _address(ip))


def video_output_set(flip_h: bool, flip_v: bool, fps: int, gop: int,
                     bitrate_kbps: int, enabled: bool) -> Frame:
    bitrate = _check_range('bitrate_kbps', bitrate_kbps, *BITRATE_RANGE_KBPS)
    data = (_flag(flip_h) + _flag(flip_v) + u8(fps) + u8(gop) + u16(bitrate)
            + _flag(enabled))
    return _dw('VOM', data)


def video_output_get() -> Frame:
    return _dr('VOM')


def version_get() -> Frame:
    return _dr('VER')


def hardware_version_get() -> Frame:
    return _dr('HWV')


def ext_set(lid_calibrate: bool, osd: bool, led: bool) -> Frame:
    return _dw('EXT', '0' + _flag(lid_calibrate) + _flag(osd) + _flag(led))


def ext_get() -> Frame:
    return _dr('EXT')


def uid_get() -> Frame:
    return _dr('UID')


def _thermal_tag(tag: str) -> str:
    if tag not in THERMAL_TAGS:
        allowed = ', '.join(sorted(THERMAL_TAGS))
        raise ValueError(f'thermal tag  {tag!r}, allowed {allowed}')
    return tag


def thermal_set(tag: str, value: int) -> Frame:
    return _dw(_thermal_tag(tag), u8(value))


def thermal_get(tag: str) -> Frame:
    return _dr(_thermal_tag(tag))


def laser_range_get() -> Frame:
    return _dr('SLR')


def model_get() -> Frame:
    return _dr('MOD')


def network_reset() -> Frame:
    return _dw('RST', '00')


def reboot() -> Frame:
    return _dw('RTF', '01')


# Hazard: RTF may also restore the factory settings.
factory_reset = reboot


def gimbal_version_request() -> bytes:
    """Raw gimbal version query; the reply is not a TOP frame."""
    return GIMBAL_VERSION_REQUEST


def parse_gimbal_version(raw: bytes) -> str:
    text = raw.decode('ascii', 'replace').strip('\r\n\t\0 ')
    if not text:
        raise ProtocolError('gimbal version  empty reply')
    return text


def at_command(text: str) -> bytes:
    """An AT text command: the text and CR LF."""
    return text.encode('ascii') + AT_END


def _expect(f: Frame, tags: tuple[str, ...],
            length: int | None = None) -> str:
    if f.tag not in tags:
        raise ProtocolError(f'reply tag  {f.tag}, expected {"/".join(tags)}')
    if length is not None and len(f.data) != length:
        raise ProtocolError(
            f'{f.tag} data length  {len(f.data)}, expected {length}')
    return f.data


def parse_attitude(f: Frame) -> tuple[float, float, float]:
    d = _expect(f, ('GAC', 'GAA'), 12)
    return (to_s16(d[0:4]) / 100.0, to_s16(d[4:8]) / 100.0,
            to_s16(d[8:12]) / 100.0)


def parse_record_status(f: Frame) -> bool:
    return to_int(_expect(f, ('REC',), 2)) == 1


def parse_sd_capacity(f: Frame) -> tuple[int, int]:
    """(free MB, total MB); the no-card reply reads as (0, 0)."""
    if f.tag == 'SDC' and f.data.upper() == SD_NO_CARD:
        return 0, 0
    d = _expect(f, ('SDC',), 10)
    return to_int(d[0:5]), to_int(d[5:10])


def _bit(c: str) -> bool:
    if c not in '01':
        raise ProtocolError(f'flag  {c!r}')
    return c == '1'


def parse_video_output(f: Frame) -> dict:
    d = _expect(f, ('VOM',))
    if len(d) not in (11, 12):
        raise ProtocolError(f'VOM data length  {len(d)}, expected 11 or 12')
    # The C12 answers 12 chars; the 12th is ignored.
    return {
        'flip_h': _bit(d[0]), 'flip_v': _bit(d[1]), 'fps': to_int(d[2:4]),
        'gop': to_int(d[4:6]), 'bitrate_kbps': to_int(d[6:10]),
        'enabled': _bit(d[10]),
    }


def parse_image_quality(f: Frame) -> dict:
    d = _expect(f, ('IQE',), 12)
    return {
        'lens': to_int(d[0]), 'style': to_int(d[1]), 'hue': to_int(d[2:4]),
        'brightness': to_int(d[4:6]), 'saturation': to_int(d[6:8]),
        'contrast': to_int(d[8:10]), 'sharpness': to_int(d[10:12]),
    }


def parse_ext(f: Frame) -> dict:
    d = _expect(f, ('EXT',), 4)
    return {'lid_calibrate': _bit(d[1]), 'osd': _bit(d[2]),
            'led': _bit(d[3])}


# PGM x5x6 gimbal status of TOP V1.1.8 section 3.4.
PGM_STATUS: dict[str, str] = {
    '00': 'normal', '01': 'self_test', '02': 'calibrating', '03': 'limit_warning', '04': 'protection',
}


def parse_gimbal_mode(f: Frame) -> dict:
    """grip, mode, status and action of a PGM frame; status is a PGM_STATUS word, '' for an unknown code."""
    d = _expect(f, ('PGM',), 8)
    if any(c not in _HEX for c in d):
        raise ProtocolError(f'PGM data  {d!r}')
    return {'grip': to_int(d[0:2]), 'mode': to_int(d[2:4]),
            'status': PGM_STATUS.get(d[4:6].upper(), ''), 'action': to_int(d[6:8])}


class Version(NamedTuple):
    raw: str
    decoded: str


def decode_version(data: str) -> str:
    """A 'V' string as is; even-length hex data as byte values joined with dots."""
    if (not data or data[0] in 'Vv' or len(data) % 2
            or any(c not in _HEX for c in data)):
        return data
    return '.'.join(str(int(data[i:i + 2], 16))
                    for i in range(0, len(data), 2))


def parse_version(f: Frame) -> Version:
    raw = _expect(f, ('VER',))
    return Version(raw, decode_version(raw))


def parse_hardware_version(f: Frame) -> str:
    return _expect(f, ('HWV',))


def parse_model(f: Frame) -> str:
    return _expect(f, ('MOD',))
