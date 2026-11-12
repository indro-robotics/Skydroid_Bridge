"""This module encodes and decodes the frames of the Skydroid AI protocol on UDP port 1030."""
import binascii
import math
import struct
from dataclasses import dataclass

HEADER = 0xA5AA
TAIL = 0xCD
MAX_PAYLOAD = 1400
PORT = 1030
FRAME_W = 1280
FRAME_H = 720
TELEMETER_INVALID = 0xFFFF

FR_SET_VISION_AREA = 1
FR_TRACE = 2
FR_LANDING = 6
FR_DEBUG = 7
FR_CAMERA_PROPERTY = 9
FR_ACK = 23

TRACE_CANCEL = 2
TRACE_AI_ON = 1
TRACE_AI_OFF = 3
RESULT_TRACKING = 1
RESULT_LOST = 3
SUB_MULTI_TARGET = 4
SUB_TRACE_INDEX = 5
STATE_CAMERA = 5
STATE_APP = 6
STATE_AI_ENABLED = 0x1
STATE_MAIN_VISIBLE = 0x1

PROP_HDR = 1
PROP_INSTALL_ANGLE = 2
PROP_VERSION = 3
PROP_AI_SWITCH = 4
PROP_VIEW = 5
PROP_CAPTURE_GEO = 6
PROP_CLASSES = 7
PROP_IP = 8
PROP_GATEWAY = 9
PROP_STREAM_RESOLUTION = 11
PROP_STREAM_ENCODING = 12
PROP_ZOOM = 13
OP_READ = 0
OP_SET = 1
ZOOM_READ_STEP = 0
ZOOM_SET_STEP = 1
ZOOM_READ_RATIO = 2
ZOOM_SET_RATIO = 3

HDR_MODES = {0: 'hdr', 1: 'line'}
RESOLUTIONS = {0: '720p', 1: '1080p'}
ENCODINGS = {0: 'h265', 1: 'h264'}
INSTALL_ANGLE_DEG = (20, 60)
INSTALL_ANGLE_FALLBACK_DEG = 30
# Bit n of the 9.7 mask is AI_CLASSES[n].
AI_CLASSES = ('person', 'bicycle', 'car', 'motorcycle', 'bus', 'train', 'truck', 'boat', 'fixed_wing_drone',
              'multi_rotor_drone', 'helicopter')
HEMI_EAST = 1
HEMI_WEST = 2
HEMI_SOUTH = 1
HEMI_NORTH = 2

LANDING_POSE = 1
LANDING_LASER = 2
LANDING_ENABLE = 3
LANDING_RESULT = 4
LANDING_ALIVE = 5
LANDING_MODES = {0: 'off', 1: 'large', 2: 'small', 3: 'surrounding'}
LANDING_ANGLE_MAX_DEG = 360

STREAM_VISIBLE = 0
STREAM_THERMAL = 1
STREAM_NAMES = {STREAM_VISIBLE: 'visible', STREAM_THERMAL: 'thermal'}
TARGET_CLASSES = {0: 'multirotor', 1: 'fixed_wing', 2: 'person', 3: 'vehicle'}

ERR_LENGTH = 100001
ERR_HEADER = 100002
ERR_TAIL = 100003
ERR_CRC = 100004

_HEAD = struct.Struct('<HHHB')
_END = struct.Struct('<HB')
OVERHEAD = _HEAD.size + _END.size
_MAGIC = struct.pack('<H', HEADER)

VISION_AREA = struct.Struct('<BHHHH')
TRACE = struct.Struct('<BBHHHH')
APP_TRACE = struct.Struct('<BBBHHHHhhhHHHHH')
UAV_TRACE = struct.Struct('<BhhhhhBHHhhHHBBHHHHH6s')
MULTI_HEAD = struct.Struct('<BBBB')
MULTI_ITEM = struct.Struct('<HHHHHHBB')
PROP_BYTE = struct.Struct('<BBbb')
VERSION = struct.Struct('<8B')
CAPTURE_GEO = struct.Struct('<BBBBHBBBH')
CLASSES = struct.Struct('<BBHH')
ADDRESS = struct.Struct('<BB4BH')
STREAM_PROP = struct.Struct('<BHHB')
TRACE_INDEX = struct.Struct('<BBBH')
STATE_MACHINE = struct.Struct('<BI3s')
VIEW_SWITCH = struct.Struct('<Bb')
VIEW_ANGLE = struct.Struct('<Bhb')
ACK = struct.Struct('<Bb')
LANDING_ENABLE_SET = struct.Struct('<BB')
LANDING_APP = struct.Struct('<BBHH4H12x')
LANDING_POSE_OUT = struct.Struct('<BBiiiiH')
LANDING_LASER_OUT = struct.Struct('<BBhh')
LANDING_ALIVE_OUT = struct.Struct('<BH')


class FrameError(ValueError):

    def __init__(self, code: int, message: str):
        super().__init__(message)
        self.code = code


@dataclass(frozen=True)
class Frame:
    code: int
    index: int
    payload: bytes

    @property
    def subcmd(self) -> int | None:
        return self.payload[0] if self.payload else None


def crc16_xmodem(data: bytes, crc: int = 0) -> int:
    return binascii.crc_hqx(data, crc)


def encode_frame(code: int, index: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f'payload  {len(payload)} bytes, max {MAX_PAYLOAD}')
    body = _HEAD.pack(HEADER, len(payload), index & 0xFFFF, code & 0xFF) + payload
    return body + _END.pack(crc16_xmodem(body), TAIL)


def decode_frame(raw: bytes) -> Frame:
    if len(raw) < OVERHEAD:
        raise FrameError(ERR_LENGTH, f'frame  {len(raw)} bytes, min {OVERHEAD}')
    header, length, index, code = _HEAD.unpack_from(raw, 0)
    if header != HEADER:
        raise FrameError(ERR_HEADER, f'frame header  0x{header:04X}, expected 0x{HEADER:04X}')
    check, tail = _END.unpack_from(raw, len(raw) - _END.size)
    if tail != TAIL:
        raise FrameError(ERR_TAIL, f'frame tail  0x{tail:02X}, expected 0x{TAIL:02X}')
    if OVERHEAD + length != len(raw):
        raise FrameError(ERR_LENGTH, f'frame length  {len(raw)} bytes, header says {OVERHEAD + length}')
    calc = crc16_xmodem(raw[:len(raw) - _END.size])
    if calc != check:
        raise FrameError(ERR_CRC, f'frame crc  0x{check:04X}, computed 0x{calc:04X}')
    return Frame(code, index, bytes(raw[_HEAD.size:_HEAD.size + length]))


def decode_frames(raw: bytes) -> tuple[list[Frame], list[FrameError]]:
    """Every valid frame of a datagram in order, and the error of each header that starts no valid frame."""
    raw = bytes(raw)
    frames: list[Frame] = []
    errors: list[FrameError] = []
    start = raw.find(_MAGIC)
    if start < 0 and raw:
        errors.append(FrameError(ERR_HEADER, f'datagram  {len(raw)} bytes, no frame header 0x{HEADER:04X}'))
    while start >= 0:
        try:
            if len(raw) - start < OVERHEAD:
                raise FrameError(ERR_LENGTH, f'frame  {len(raw) - start} bytes, min {OVERHEAD}')
            length = _HEAD.unpack_from(raw, start)[1]
            end = start + OVERHEAD + length
            if end > len(raw):
                raise FrameError(ERR_LENGTH, f'frame length  {OVERHEAD + length} bytes, '
                                             f'{len(raw) - start} left in the datagram')
            frames.append(decode_frame(raw[start:end]))
        except FrameError as e:
            errors.append(e)
            # A header inside a bad frame may start the next good one, so the search resumes one byte on.
            start = raw.find(_MAGIC, start + 1)
            continue
        start = raw.find(_MAGIC, end)
    return frames, errors


def _u16(name: str, v: int) -> int:
    v = int(v)
    if not 0 <= v <= 0xFFFF:
        raise ValueError(f'{name}  {v}, expected 0 to 65535')
    return v


def vision_area_payload(stream: int, x0: int, y0: int, x1: int, y1: int) -> bytes:
    return VISION_AREA.pack(stream, _u16('x0', x0), _u16('y0', y0), _u16('x1', x1), _u16('y1', y1))


def trace_payload(cmd: int, index: int = 0, x0: int = 0, y0: int = 0, x1: int = 0, y1: int = 0) -> bytes:
    return TRACE.pack(cmd, index, x0, y0, x1, y1)


def ai_switch_payload(operation: int, status: int) -> bytes:
    return PROP_BYTE.pack(PROP_AI_SWITCH, operation, status, 0)


def view_switch_payload(status: int) -> bytes:
    return VIEW_SWITCH.pack(PROP_VIEW, status)


def view_angle_payload(angle: int) -> bytes:
    return VIEW_ANGLE.pack(PROP_VIEW, angle, 0)


def ack_payload(code: int, status: int) -> bytes:
    return ACK.pack(code, status)


def _op(operation: int) -> int:
    if operation not in (OP_READ, OP_SET):
        raise ValueError(f'operation  {operation}, expected {OP_READ} read or {OP_SET} set')
    return operation


def _code_of(name: str, table: dict, value) -> int:
    if isinstance(value, str):
        for code, label in table.items():
            if label == value:
                return code
        raise ValueError(f'{name}  {value!r}, expected one of {", ".join(table.values())}')
    code = int(value)
    if code not in table:
        raise ValueError(f'{name}  {code}, expected one of {sorted(table)}')
    return code


def hdr_payload(operation: int, mode=0) -> bytes:
    return PROP_BYTE.pack(PROP_HDR, _op(operation), _code_of('hdr mode', HDR_MODES, mode), 0)


def install_angle_payload(operation: int, angle_deg: int = 0) -> bytes:
    angle = int(angle_deg)
    lo, hi = INSTALL_ANGLE_DEG
    if operation == OP_SET and not lo <= angle <= hi:
        raise ValueError(f'install angle  {angle} deg, expected {lo} to {hi}')
    return PROP_BYTE.pack(PROP_INSTALL_ANGLE, _op(operation), angle if operation == OP_SET else 0, 0)


def version_payload(software: tuple = (0, 0, 0), hardware: tuple = (0, 0, 0)) -> bytes:
    return VERSION.pack(PROP_VERSION, *software, *hardware, 0)


def _dms(value: float, limit: float) -> tuple[int, int, int]:
    # Rounding works on whole centiseconds so 59.995 s carries into the minute, never encoding 6000.
    total = round(abs(value) * 360000)
    if total > limit * 360000:
        raise ValueError(f'coordinate  {value}, expected -{limit:g} to {limit:g}')
    return total // 360000, total % 360000 // 6000, total % 6000


def capture_geo_payload(lat_deg: float, lon_deg: float) -> bytes:
    for name, v in (('latitude', lat_deg), ('longitude', lon_deg)):
        if not (isinstance(v, (int, float)) and math.isfinite(v)):
            raise ValueError(f'{name}  {v}, expected a finite number')
    lon = _dms(lon_deg, 180)
    lat = _dms(lat_deg, 90)
    return CAPTURE_GEO.pack(PROP_CAPTURE_GEO, HEMI_WEST if lon_deg < 0 else HEMI_EAST, *lon,
                            HEMI_SOUTH if lat_deg < 0 else HEMI_NORTH, *lat)


def classes_mask(classes) -> int:
    if isinstance(classes, int):
        if not 0 <= classes < 1 << len(AI_CLASSES):
            raise ValueError(f'classes mask  0x{classes:X}, expected 0 to 0x{(1 << len(AI_CLASSES)) - 1:X}')
        return classes
    mask = 0
    for name in classes:
        if name not in AI_CLASSES:
            raise ValueError(f'class  {name!r}, expected one of {" ".join(AI_CLASSES)}')
        mask |= 1 << AI_CLASSES.index(name)
    return mask


def ipv4_octets(address: str) -> tuple[int, int, int, int]:
    parts = str(address).split('.')
    if len(parts) != 4 or not all(p.isdigit() and int(p) <= 255 for p in parts):
        raise ValueError(f'address  {address!r}, expected dotted IPv4 such as 192.168.144.108')
    return tuple(int(p) for p in parts)


def stream_payload(prop: int, operation: int, value=0) -> bytes:
    tables = {PROP_STREAM_RESOLUTION: ('resolution', RESOLUTIONS), PROP_STREAM_ENCODING: ('encoding', ENCODINGS)}
    if prop not in tables:
        raise ValueError(f'stream property  {prop}, expected {PROP_STREAM_RESOLUTION} or {PROP_STREAM_ENCODING}')
    name, table = tables[prop]
    code = _code_of(name, table, value) if operation == OP_SET else 0
    return STREAM_PROP.pack(prop, _op(operation), code, 0)


def zoom_payload(state: int, value: int = 0) -> bytes:
    if state not in (ZOOM_READ_STEP, ZOOM_SET_STEP, ZOOM_READ_RATIO, ZOOM_SET_RATIO):
        raise ValueError(f'zoom state  {state}, expected 0 to 3')
    return STREAM_PROP.pack(PROP_ZOOM, state, _u16('zoom', value), 0)


def trace_index_payload(stream: int, kind: int, index: int) -> bytes:
    return TRACE_INDEX.pack(SUB_TRACE_INDEX, stream, kind, _u16('index', index))


def landing_enable_payload(mode) -> bytes:
    """Precise landing detection: 'off', 'large' tag, 'small' tag, 'surrounding' smaller tags, or 0 to 3."""
    return LANDING_ENABLE_SET.pack(LANDING_ENABLE, _code_of('landing mode', LANDING_MODES, mode))


def landing_payload(mask: int, center: tuple, angles: tuple) -> bytes:
    return LANDING_APP.pack(LANDING_RESULT, mask, *(_u16('center', v) for v in center),
                            *(_u16('angle', v) for v in angles))


def state_payload(cmd: int, state: int) -> bytes:
    return STATE_MACHINE.pack(cmd, state & 0xFFFFFFFF, bytes(3))


def app_trace_payload(cmd: int, stream: int, quality: int, box: tuple, gimbal: tuple = (0, 0, 0),
                      raw_box: tuple | None = None, telemeter: int = TELEMETER_INVALID) -> bytes:
    raw_box = box if raw_box is None else raw_box
    return APP_TRACE.pack(cmd, stream, quality, *box, *gimbal, *raw_box, telemeter)


def uav_trace_payload(cmd: int, center: tuple, gimbal: tuple, stream: int, crop: tuple, offset: tuple,
                      size: tuple, quality: int, focal_x10: int, sensor: tuple, fov_x100: tuple,
                      telemeter: int = TELEMETER_INVALID) -> bytes:
    return UAV_TRACE.pack(cmd, *center, *gimbal, stream, *crop, *offset, *size, quality, focal_x10,
                          *sensor, *fov_x100, telemeter, bytes(6))


def multi_target_payload(stream: int, targets: list, dev_id: int = 0) -> bytes:
    out = MULTI_HEAD.pack(SUB_MULTI_TARGET, dev_id, stream, len(targets))
    for t in targets:
        out += MULTI_ITEM.pack(t['index'], *t['box'], t['quality'], t['type'], 0)
    return out


def decode_ack(payload: bytes) -> tuple[int, int]:
    if len(payload) != ACK.size:
        raise FrameError(ERR_LENGTH, f'ACK payload  {len(payload)} bytes, expected {ACK.size}')
    return ACK.unpack(payload)


def decode_app_trace(payload: bytes) -> dict:
    v = APP_TRACE.unpack(payload)
    return {'cmd': v[0], 'stream': v[1], 'quality': v[2], 'box': v[3:7], 'gimbal': v[7:10],
            'raw_box': v[10:14], 'telemeter': v[14]}


def decode_uav_trace(payload: bytes) -> dict:
    v = UAV_TRACE.unpack(payload)
    return {'cmd': v[0], 'center': v[1:3], 'gimbal': v[3:6], 'stream': v[6], 'crop': v[7:9],
            'offset': v[9:11], 'size': v[11:13], 'quality': v[13], 'focal_x10': v[14],
            'sensor': v[15:17], 'fov_x100': v[17:19], 'telemeter': v[19]}


def decode_multi_target(payload: bytes) -> tuple[dict, list, int]:
    """Multi-target header, its complete items and the item count the header announces."""
    _, dev_id, stream, num = MULTI_HEAD.unpack_from(payload, 0)
    items = []
    off = MULTI_HEAD.size
    while len(items) < num and off + MULTI_ITEM.size <= len(payload):
        index, x0, y0, x1, y1, quality, kind, _ = MULTI_ITEM.unpack_from(payload, off)
        items.append({'index': index, 'box': (x0, y0, x1, y1), 'quality': quality, 'type': kind})
        off += MULTI_ITEM.size
    return {'dev_id': dev_id, 'stream': stream}, items, num


def decode_view_angle(payload: bytes) -> int:
    return VIEW_ANGLE.unpack(payload)[1]


def decode_property(payload: bytes) -> dict:
    """Fields of a FrCode 9 frame other than the view angle; 'value' is the property in protocol units."""
    sub = payload[0]
    if sub in (PROP_HDR, PROP_INSTALL_ANGLE, PROP_AI_SWITCH, PROP_CLASSES, PROP_STREAM_RESOLUTION,
               PROP_STREAM_ENCODING, PROP_ZOOM):
        _, op, value, _ = _PROPERTY_KINDS[sub][1].unpack(payload)
        return {'cmd': sub, 'operation': op, 'value': value}
    if sub == PROP_VERSION:
        v = VERSION.unpack(payload)
        return {'cmd': sub, 'software': '.'.join(map(str, v[1:4])), 'hardware': '.'.join(map(str, v[4:7]))}
    if sub == PROP_CAPTURE_GEO:
        return {'cmd': sub, **decode_capture_geo(payload)}
    if sub in (PROP_IP, PROP_GATEWAY):
        v = ADDRESS.unpack(payload)
        return {'cmd': sub, 'operation': v[1], 'value': '.'.join(map(str, v[2:6]))}
    raise ValueError(f'camera property  {sub}, expected 1 to 4, 6 to 9 or 11 to 13')


def decode_capture_geo(payload: bytes) -> dict:
    _, lon_h, lon_d, lon_m, lon_cs, lat_h, lat_d, lat_m, lat_cs = CAPTURE_GEO.unpack(payload)
    lon = lon_d + lon_m / 60 + lon_cs / 360000
    lat = lat_d + lat_m / 60 + lat_cs / 360000
    return {'lat_deg': -lat if lat_h == HEMI_SOUTH else lat, 'lon_deg': -lon if lon_h == HEMI_WEST else lon}


def decode_trace_index(payload: bytes) -> dict:
    _, stream, kind, index = TRACE_INDEX.unpack(payload)
    return {'stream': stream, 'type': kind, 'index': index}


def decode_state(payload: bytes) -> tuple[int, int]:
    cmd, state, _ = STATE_MACHINE.unpack(payload)
    return cmd, state


def decode_landing(payload: bytes) -> dict:
    """Landing result fields in protocol units: area mask, centre in 1280x720 pixels, offset angles A to D."""
    _, mask, x, y, *angles = LANDING_APP.unpack(payload)
    return {'mask': mask, 'center': (x, y), 'angles': tuple(angles)}


def classify(frame: Frame) -> str:
    """Message kind of a valid frame, or 'unknown'."""
    n = len(frame.payload)
    if frame.code == FR_ACK:
        return 'ack'
    if frame.code == FR_TRACE:
        if frame.subcmd == SUB_MULTI_TARGET and n >= MULTI_HEAD.size:
            return 'targets'
        if frame.subcmd == SUB_TRACE_INDEX and n == TRACE_INDEX.size:
            return 'trace_index'
        if n == UAV_TRACE.size:
            return 'uav_trace'
        if n == APP_TRACE.size:
            return 'app_trace'
        if n == TRACE.size:
            return 'trace'
        return 'unknown'
    if frame.code == FR_SET_VISION_AREA and n == VISION_AREA.size:
        return 'vision_area'
    if frame.code == FR_LANDING:
        kind = _LANDING_KINDS.get(frame.subcmd)
        return kind[0] if kind is not None and n == kind[1].size else 'unknown'
    if frame.code == FR_DEBUG and n == STATE_MACHINE.size:
        if frame.subcmd == STATE_CAMERA:
            return 'camera_state'
        if frame.subcmd == STATE_APP:
            return 'app_state'
    if frame.code == FR_CAMERA_PROPERTY:
        if frame.subcmd == PROP_VIEW and n == VIEW_ANGLE.size:
            return 'view_angle'
        if frame.subcmd == PROP_VIEW and n == VIEW_SWITCH.size:
            return 'view_switch'
        kind = _PROPERTY_KINDS.get(frame.subcmd)
        if kind is not None and n == kind[1].size:
            return kind[0]
    return 'unknown'


_PROPERTY_KINDS = {
    PROP_HDR: ('hdr', PROP_BYTE), PROP_INSTALL_ANGLE: ('install_angle', PROP_BYTE), PROP_VERSION: ('version', VERSION),
    PROP_AI_SWITCH: ('ai_switch', PROP_BYTE), PROP_CAPTURE_GEO: ('capture_geo', CAPTURE_GEO),
    PROP_CLASSES: ('classes', CLASSES), PROP_IP: ('ip', ADDRESS), PROP_GATEWAY: ('gateway', ADDRESS),
    PROP_STREAM_RESOLUTION: ('stream_resolution', STREAM_PROP), PROP_STREAM_ENCODING: ('stream_encoding', STREAM_PROP),
    PROP_ZOOM: ('zoom', STREAM_PROP),
}

_LANDING_KINDS = {
    LANDING_POSE: ('landing_pose', LANDING_POSE_OUT), LANDING_LASER: ('landing_laser', LANDING_LASER_OUT),
    LANDING_ENABLE: ('landing_enable', LANDING_ENABLE_SET), LANDING_RESULT: ('landing', LANDING_APP),
    LANDING_ALIVE: ('landing_alive', LANDING_ALIVE_OUT),
}
