"""This module is the MAVLink camera component of one Skydroid camera.

Camera protocol v2 over MAVLink 2, common dialect: CAMERA_INFORMATION with a served camera definition, PARAM_EXT
settings, capture, video and storage status for QGC 4.4 or later and PX4 1.13 or later.
Camera models: every profile in config/profiles; the profile's capabilities set the definition parameters and the
commands accepted.
"""

from __future__ import annotations

import collections
import errno
import fcntl
import http.server
import ipaddress
import logging
import math
import os
import queue
import re
import socket
import struct
import threading
import time

os.environ.setdefault('MAVLINK20', '1')

from pymavlink.dialects.v20 import common as m  # noqa: E402

from skydroid_cam_bridge import pointing as pt  # noqa: E402
from skydroid_cam_bridge.mavlink_bridge import (DEFAULT_CAMERA_COMPONENT, DEFAULT_GIMBAL_COMPONENT,  # noqa: E402
                                                _BadParam, _Reply, _action, _finite, _firmware_u32, _int_param,
                                                _is_refused, _is_unsupported, _nan)
from skydroid_cam_bridge.profiles import zoom_kind_of as zoom_kind  # noqa: E402
from skydroid_cam_bridge.mavlink_scheduler import IntervalScheduler  # noqa: E402
from skydroid_cam_bridge.tools import camera_definition as cd  # noqa: E402

DEFINITION_PORT = 8780
# close() waits up to one poll period for the serve loop to end.
SERVER_POLL_S = 0.05
VISIBLE_STREAM = 'visible'
TARGET_BOXES = {'card': 'Camera storage', 'host': 'System storage'}
CAPTURE_MIN_SPACING_S = 0.5
CONTINUOUS_HZ = 25.0
CONTINUOUS_REFRESH_S = 0.2
CONTINUOUS_CMD_TIMEOUT_S = 0.5
IMAGE_BUFFER = 64
LOG_THROTTLE_S = 5.0
RESOLVE_PERIOD_S = 5.0
INT32_MAX = 2**31 - 1
URI_LEN = 140
FILE_URL_LEN = 205
UINT16_MAX = 65535
# Laser range limits of TOP SLR, 0x0032..0x2710 decimetres.
RANGE_MIN_M = 5.0
RANGE_MAX_M = 1000.0
# A ray this close to the horizon has no ground intersection worth reporting.
MIN_DEPRESSION_SIN = math.sin(math.radians(0.5))

MSG_CAMERA_INFORMATION = m.MAVLINK_MSG_ID_CAMERA_INFORMATION
MSG_CAMERA_SETTINGS = m.MAVLINK_MSG_ID_CAMERA_SETTINGS
MSG_STORAGE_INFORMATION = m.MAVLINK_MSG_ID_STORAGE_INFORMATION
MSG_CAPTURE_STATUS = m.MAVLINK_MSG_ID_CAMERA_CAPTURE_STATUS
MSG_IMAGE_CAPTURED = m.MAVLINK_MSG_ID_CAMERA_IMAGE_CAPTURED
MSG_VIDEO_STREAM_INFORMATION = m.MAVLINK_MSG_ID_VIDEO_STREAM_INFORMATION
MSG_VIDEO_STREAM_STATUS = m.MAVLINK_MSG_ID_VIDEO_STREAM_STATUS
MSG_FOV_STATUS = m.MAVLINK_MSG_ID_CAMERA_FOV_STATUS
MSG_TRACKING_IMAGE_STATUS = m.MAVLINK_MSG_ID_CAMERA_TRACKING_IMAGE_STATUS
MSG_TRACKING_GEO_STATUS = m.MAVLINK_MSG_ID_CAMERA_TRACKING_GEO_STATUS
MSG_DISTANCE_SENSOR = m.MAVLINK_MSG_ID_DISTANCE_SENSOR

LEGACY_REQUESTS = {
    m.MAV_CMD_REQUEST_CAMERA_INFORMATION: MSG_CAMERA_INFORMATION,
    m.MAV_CMD_REQUEST_CAMERA_SETTINGS: MSG_CAMERA_SETTINGS,
    m.MAV_CMD_REQUEST_STORAGE_INFORMATION: MSG_STORAGE_INFORMATION,
    m.MAV_CMD_REQUEST_CAMERA_CAPTURE_STATUS: MSG_CAPTURE_STATUS,
    m.MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION: MSG_VIDEO_STREAM_INFORMATION,
    m.MAV_CMD_REQUEST_VIDEO_STREAM_STATUS: MSG_VIDEO_STREAM_STATUS,
}

TRACK_IDLE, TRACK_COMMANDED, TRACK_TRACKING, TRACK_LOST = 0, 1, 2, 3
TRACK_POINT, TRACK_RECT = 0, 1
# Command sources besides MAVLink, as the camera's zoom_command and interval events name them.
OTHER_SURFACES = ('web', 'cli', 'ros')
TRACK_CONFIRM_S = 3.0
_TRACK_STATES = {'idle': TRACK_IDLE, 'commanded': TRACK_COMMANDED, 'tracking': TRACK_TRACKING,
                 'lost': TRACK_LOST}
_TRACK_MODES = {'point': TRACK_POINT, 'rect': TRACK_RECT, 'rectangle': TRACK_RECT}


def _f(v, default=math.nan) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _name_bytes(s: str) -> list:
    b = str(s).encode('ascii', 'replace')[:32]
    return list(b) + [0] * (32 - len(b))


def _absent(reason) -> bool:
    """The camera's reason for a setting the model lacks: '<key> absent on <model>'."""
    return ' absent' in str(reason)


def _command_name(cmd: int) -> str:
    entry = m.enums['MAV_CMD'].get(cmd)
    return entry.name if entry is not None else f'MAV_CMD {cmd}'


def _sign(v: float) -> int:
    return 0 if _nan(v) or v == 0 else (1 if v > 0 else -1)


def first_ipv4() -> str:
    """First non-loopback IPv4 address of the host, link-local only when nothing else is up, or ''."""
    link_local = ''
    for _, ifname in socket.if_nameindex():
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                packed = fcntl.ioctl(s.fileno(), 0x8915, struct.pack('256s', ifname[:15].encode()))
        except OSError:
            continue
        ip = socket.inet_ntoa(packed[20:24])
        if ip.startswith('127.'):
            continue
        # A 169.254 address has no route from the GCS subnet.
        if ip.startswith('169.254.'):
            link_local = link_local or ip
            continue
        return ip
    return link_local


def _udp_target(text) -> tuple | None:
    """(host, port) of a udp://<host>:<port> target, else None."""
    text = str(text).strip()
    if not text.startswith('udp://'):
        return None
    host, _, port = text[len('udp://'):].rpartition(':')
    if not host or not port.isdigit() or not 0 < int(port) < 65536:
        return None
    return host, int(port)


def offset_latlon(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    """WGS84 point at a local north and east offset; exact to centimetres within a few kilometres."""
    lat = math.radians(lat_deg)
    s2 = math.sin(lat) ** 2
    r_m = pt.WGS84_A * (1 - pt.WGS84_E2) / (1 - pt.WGS84_E2 * s2) ** 1.5
    r_n = pt.WGS84_A / math.sqrt(1 - pt.WGS84_E2 * s2)
    return (lat_deg + math.degrees(north_m / r_m),
            lon_deg + math.degrees(east_m / (r_n * math.cos(lat))))


class _Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):  # noqa: N802
        body = self.server.documents.get(self.path.split('?', 1)[0])
        if body is None:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'application/xml')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        pass


class DefinitionServer:
    """Threaded HTTP server for camera definition documents, one per bind address and port."""

    _shared: dict = {}
    _shared_lock = threading.Lock()

    def __init__(self, bind: str = '', port: int = DEFINITION_PORT):
        self._httpd = http.server.ThreadingHTTPServer((bind, int(port)), _Handler)
        self._httpd.daemon_threads = True
        self._httpd.documents = {}
        self.port = self._httpd.server_address[1]
        self._users = 0
        self._thread = threading.Thread(target=self._httpd.serve_forever, kwargs={'poll_interval': SERVER_POLL_S},
                                        name='camera_definition', daemon=True)
        self._thread.start()

    def put(self, path: str, body: bytes) -> None:
        self._httpd.documents[path] = bytes(body)

    def remove(self, path: str) -> None:
        self._httpd.documents.pop(path, None)

    def close(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        self._thread.join(timeout=2.0)

    @classmethod
    def acquire(cls, bind: str, port: int) -> 'DefinitionServer':
        key = (bind, int(port))
        with cls._shared_lock:
            srv = cls._shared.get(key) if int(port) != 0 else None
            if srv is None:
                srv = cls(bind, port)
                if int(port) != 0:
                    cls._shared[key] = srv
            srv._users += 1
            return srv

    @classmethod
    def release(cls, srv: 'DefinitionServer') -> None:
        with cls._shared_lock:
            srv._users -= 1
            if srv._users > 0:
                return
            for k, v in list(cls._shared.items()):
                if v is srv:
                    del cls._shared[k]
        srv.close()


class MavlinkCamera:

    def __init__(self, mav, camera, profile, scheduler: IntervalScheduler | None = None, cfg: dict | None = None,
                 logger=None):
        cfg = dict(cfg or {})
        self.mav = mav
        self.camera = camera
        self.profile = profile
        self.vehicle = cfg.get('vehicle_state')
        self.log = logger or logging.getLogger('skydroid_cam_bridge.mavlink_camera')
        self.system_id = int(getattr(mav, 'srcSystem', 1))
        self.component_id = int(getattr(mav, 'srcComponent', DEFAULT_CAMERA_COMPONENT))
        self.name = re.sub(r'[^A-Za-z0-9_.-]', '_', str(cfg.get('name') or getattr(profile, 'model', 'camera')))
        gimbal = cfg.get('gimbal_component_id', DEFAULT_GIMBAL_COMPONENT)
        # 0 names no gimbal device: the router assigned the camera no gimbal id.
        self.gimbal_component_id = 0 if gimbal is None else int(gimbal)
        zoom = cfg.get('zoom') or {}
        self.continuous_hz = max(float(zoom.get('continuous_hz', CONTINUOUS_HZ)), 0.1)
        self.relay_sinks = cfg.get('relay_sinks')
        self.relay_url = cfg.get('relay_url')
        self.stream_facts = cfg.get('stream_facts')
        start_settings = cfg.get('settings')
        self._start_settings = dict(start_settings) if isinstance(start_settings, dict) else None
        dcfg = cfg.get('camera_definition') or {}
        self.definition_host = str(dcfg.get('host', '') or '')
        self._tx_lock = cfg.get('tx_lock') or threading.Lock()
        self._lock = threading.Lock()
        self._boot = time.monotonic()
        self._log_times: dict = {}

        self._mode = cd.MODE_VIDEO
        self._images = collections.deque(maxlen=IMAGE_BUFFER)
        # Core indexes of the photos this component commanded: their capture events are not another surface's.
        self._own_captures = collections.deque(maxlen=IMAGE_BUFFER)
        self._image_index = 0
        self._last_capture = None
        self._last_capture_seq = None
        self._unnumbered_capture = None
        self._trigger_arrival: dict = {}
        self._job_arrival = None
        self._interval = None
        self._interval_stops = 0
        self._shooting = False
        self._continuous = None
        self._track = None
        self._storage_key = None
        self._recording = None
        self._capture_status_restore = None

        self._queue: queue.Queue = queue.Queue()
        self._worker = None
        self._closed = False
        # DISTANCE_SENSOR goes out at each range read while its interval is the default.
        self._range_per_read = True

        self.scheduler = scheduler if scheduler is not None else IntervalScheduler(logger=self.log)
        emitters = {
            MSG_CAMERA_SETTINGS: self._send_settings,
            MSG_STORAGE_INFORMATION: self._emitter(self.storage_information),
            MSG_CAPTURE_STATUS: self._emitter(self.capture_status),
            MSG_FOV_STATUS: self._emitter(self.fov_status),
            MSG_TRACKING_IMAGE_STATUS: self._emitter(self.tracking_image_status),
            MSG_VIDEO_STREAM_STATUS: lambda: [self._send(x) for x in self.video_stream_status(0)],
        }
        if self.has('has_rangefinder'):
            emitters[MSG_TRACKING_GEO_STATUS] = self._emitter(self.tracking_geo_status)
            emitters[MSG_DISTANCE_SENSOR] = self._emitter(self.distance_sensor)
        for msg_id, emit in emitters.items():
            self.scheduler.register(msg_id, emit)

        self._params: list = []
        self._by_name: dict = {}
        self.definition_xml = ''
        self.definition_version = 0
        self.definition_uri = ''
        self._server = None
        self._resolve_at = None
        self._server_path = f'/{self.name}.xml'
        self._build_definition()
        self._serve(int(dcfg.get('http_port', DEFINITION_PORT)))

        on_event = getattr(camera, 'on_event', None)
        if callable(on_event):
            on_event(self._on_event)

    def _ms(self) -> int:
        return int((time.monotonic() - self._boot) * 1000) & 0xFFFFFFFF

    def _throttled(self, key: str, level: str, text: str) -> None:
        now = time.monotonic()
        if now - self._log_times.get(key, -LOG_THROTTLE_S) < LOG_THROTTLE_S:
            return
        self._log_times[key] = now
        getattr(self.log, level)(text)

    def _send(self, msg) -> None:
        # system_id 0: the link has no vehicle system id yet and sends nothing until the autopilot heartbeat.
        if msg is None or not self.system_id:
            return
        with self._tx_lock:
            try:
                self.mav.send(msg)
            except OSError as e:
                self._throttled(f'send {msg.get_type()}', 'warning', f'mavlink send  {msg.get_type()} {e}')

    def _emitter(self, build):
        return lambda: self._send(build())

    def _send_settings(self) -> None:
        self._send(self.camera_settings())
        self._send(self.fov_status())

    def _submit(self, job) -> None:
        if self._closed:
            return
        with self._lock:
            if self._worker is None:
                self._worker = threading.Thread(target=self._work, name=f'mavlink_camera_{self.name}', daemon=True)
                self._worker.start()
        self._queue.put(job)

    def _work(self) -> None:
        while True:
            job = self._queue.get()
            if job is None:
                return
            try:
                job()
            except Exception as e:
                self._throttled(f'job {e}', 'error', f'mavlink camera job  {e}')

    def close(self) -> None:
        self._closed = True
        if self._worker is not None:
            self._queue.put(None)
            self._worker.join(timeout=2.0)
        if self._server is not None:
            self._server.remove(self._server_path)
            DefinitionServer.release(self._server)
            self._server = None

    def _state(self) -> dict:
        try:
            return self.camera.state or {}
        except Exception:
            return {}

    def _connected(self) -> bool:
        return bool(self._state().get('connected', False))

    def _require_connected(self) -> None:
        if not self._connected():
            raise _Reply(m.MAV_RESULT_DENIED)

    def _supports(self, *tags: str) -> bool:
        supports = getattr(self.profile, 'supports', None) or ()
        return all(t in supports for t in tags)

    def _can_record(self) -> bool:
        """A record target is ticked: camera.record_available, else the card (REC)."""
        available = getattr(self.camera, 'record_available', None)
        if callable(available):
            try:
                return bool(available())
            except Exception:
                return False
        return self._supports('REC')

    def _fleet_targets(self) -> dict | None:
        """The ticked capture targets of the camera state, {'card': bool, 'host': bool}, or None."""
        select = self._state().get('recording_select')
        return select if isinstance(select, dict) else None

    def _photo_targets(self) -> tuple:
        """Targets camera.capture() takes a photo on under the camera's recording.card and recording.host defaults."""
        targets = getattr(self.camera, 'capture_targets', None)
        if callable(targets):
            try:
                return tuple(str(t) for t in targets())
            except Exception:
                return ()
        fleet = self._fleet_targets()
        card = self._supports('CAP') and (fleet is None or bool(fleet.get('card')))
        return ('card',) if card else ()

    def _host_present(self, view: str) -> bool:
        """The host target of state photo_targets or recording_targets exists on this bridge."""
        targets = self._state().get(view)
        return isinstance(targets, dict) and targets.get('host', 'absent') != 'absent'

    def _present(self, kind: str) -> list:
        """Photo or record targets the model and the host have, ticked or not."""
        tag, view = ('CAP', 'photo_targets') if kind == 'capture' else ('REC', 'recording_targets')
        return [t for t, there in (('card', self._supports(tag)), ('host', self._host_present(view))) if there]

    def _photo_present(self) -> bool:
        return bool(self._present('capture') or self._photo_targets())

    def _record_present(self) -> bool:
        return bool(self._present('record') or self._can_record())

    def _refuse_selection(self, kind: str) -> None:
        """Logs the refusal of a selection that ticks no present target and answers DENIED."""
        present = self._present(kind)
        boxes = ' and '.join(TARGET_BOXES[t] for t in present)
        way = 'Tick one on the camera page.' if len(present) > 1 else 'Tick it on the camera page.'
        self._throttled(f'{kind} selection', 'warning', f'{kind} refused - {boxes} not ticked. {way}')
        raise _Reply(m.MAV_RESULT_DENIED)

    def _require_photo_target(self) -> None:
        """A photo target is ticked; the camera link is required only without the host target."""
        if not self._photo_present():
            raise _Reply(m.MAV_RESULT_UNSUPPORTED)
        targets = self._photo_targets()
        if not targets:
            self._refuse_selection('capture')
        if 'host' not in targets:
            self._require_connected()

    def _require_record_target(self) -> None:
        """A record target is ticked: UNSUPPORTED where none exists, DENIED where none is ticked."""
        if not self._record_present():
            raise _Reply(m.MAV_RESULT_UNSUPPORTED)
        if not self._can_record():
            self._refuse_selection('record')

    def _record(self, on: bool) -> None:
        """The camera record fan-out; a camera link is required unless recording.host picks a host stream."""
        host = self._host_present('recording_targets')
        fleet = self._fleet_targets()
        if fleet is not None:
            host = host and bool(fleet.get('host'))
        if not host:
            self._require_connected()
        try:
            self.camera.record(on)
        except Exception as e:
            if _is_refused(e):
                self._throttled('record', 'warning', f'record  {e}')
                raise _Reply(m.MAV_RESULT_DENIED)
            raise

    def has(self, name: str) -> bool:
        """Profile capability, from profile.capabilities or derived from the supported tags."""
        caps = getattr(self.profile, 'capabilities', None)
        if isinstance(caps, dict) and name in caps:
            return bool(caps[name])
        if caps is not None and not isinstance(caps, dict) and hasattr(caps, name):
            return bool(getattr(caps, name))
        fallback = {
            'has_zoom': lambda: self._supports('DZM'),
            'can_track_point': lambda: self._supports('GOT', 'SUM'),
            'can_track_rect': lambda: self._supports('GOT', 'SUM'),
            'has_rangefinder': lambda: self._supports('SLR'),
            'has_thermal': lambda: 'thermal' in (getattr(self.profile, 'streams', None) or {}),
        }.get(name)
        return bool(fallback()) if fallback else False

    def can_track_rect(self) -> bool:
        """Rectangle tracking: the AI channel, or GOT at the rectangle centre on point trackers."""
        return self.has('can_track_rect') or self.has('can_track_point')

    def _build_definition(self) -> None:
        xml, version = cd.definition(self.profile)
        params = cd.build_params(self.profile)
        with self._lock:
            self.definition_xml, self.definition_version = xml, version
            self._params = params
            self._by_name = {p.name: p for p in params}

    def _serve(self, port: int) -> None:
        try:
            self._server = DefinitionServer.acquire(self.definition_host, port)
        except OSError as e:
            if e.errno == errno.EADDRNOTAVAIL:
                self.log.error(f'camera definition  address {self.definition_host} not on this host. '
                               'Set Camera definition address on the Node tab.')
            else:
                self.log.error(f'camera definition  http port {port} unavailable, {e.strerror or e}. '
                               'Free the port or change Camera definition port on the Node tab.')
            return
        self._server.put(self._server_path, self.definition_xml.encode('utf-8'))
        if not self._resolve_uri():
            self.log.warning('camera definition  no IPv4 address on the host. '
                             'Set Camera definition address on the Node tab.')
            self._resolve_at = time.monotonic() + RESOLVE_PERIOD_S

    def _address(self) -> str:
        """Address a ground station reaches the bridge on: the camera definition address, else the first IPv4."""
        return self.definition_host or first_ipv4()

    def _resolve_uri(self) -> bool:
        """Set definition_uri on the camera definition address; False while no address is up."""
        address = self._address()
        if not address:
            return False
        uri = f'http://{address}:{self._server.port}{self._server_path}'
        if len(uri.encode()) > URI_LEN:
            self.log.error(f'camera definition  uri {len(uri.encode())} bytes, limit {URI_LEN}. '
                           'Shorten the camera name on the config page or Camera definition address '
                           'on the Node tab.')
            return True
        with self._lock:
            self.definition_uri = uri
        return True

    def _tick_resolve(self, now: float) -> None:
        """A definition address that came up after the start: the bridge's link line named no definition."""
        if self._resolve_at is None or now < self._resolve_at or self._server is None:
            return
        if self._resolve_uri():
            self._resolve_at = None
            if self.definition_uri:
                self.log.info(f'camera definition  {self.definition_uri} version {self.definition_version}')
            self._send(self.camera_information())
        else:
            self._resolve_at = now + RESOLVE_PERIOD_S

    @property
    def params(self) -> list:
        with self._lock:
            return list(self._params)

    def _scope(self, msg) -> str | None:
        if getattr(msg, 'target_system', 0) not in (0, self.system_id):
            return None
        tc = getattr(msg, 'target_component', 0)
        if tc == self.component_id:
            return 'ours'
        return 'broadcast' if tc == 0 else None

    def handle(self, msg) -> bool:
        """True when msg is for this component; camera work runs on the worker thread, so handle never blocks."""
        mtype = msg.get_type()
        if mtype in ('COMMAND_LONG', 'COMMAND_INT'):
            return self._command(msg)
        if mtype in ('PARAM_EXT_REQUEST_LIST', 'PARAM_EXT_REQUEST_READ', 'PARAM_EXT_SET'):
            if self._scope(msg) != 'ours':
                return False
            fn = {'PARAM_EXT_REQUEST_LIST': self._param_list, 'PARAM_EXT_REQUEST_READ': self._param_read,
                  'PARAM_EXT_SET': self._param_set}[mtype]
            self._submit(lambda: fn(msg))
            return True
        return False

    def tick(self, now: float | None = None) -> None:
        now = time.monotonic() if now is None else float(now)
        self._tick_resolve(now)
        self._tick_interval(now)
        self._tick_continuous(now)
        self._tick_changes()
        self.scheduler.tick(now)

    def _command(self, msg) -> bool:
        scope = self._scope(msg)
        if scope is None:
            return False
        if msg.get_type() == 'COMMAND_INT':
            p = (msg.param1, msg.param2, msg.param3, msg.param4, float(msg.x), float(msg.y), msg.z)
        else:
            p = (msg.param1, msg.param2, msg.param3, msg.param4, msg.param5, msg.param6, msg.param7)
        cmd = msg.command
        arrived = time.monotonic()
        try:
            handler = self._handler(cmd, p)
        except _BadParam as e:
            self._submit(lambda e=e: self._ack(msg, cmd, self._refuse_param(cmd, e)))
            return True
        if handler is None:
            if scope == 'ours':
                self._submit(lambda: self._ack(msg, cmd, m.MAV_RESULT_UNSUPPORTED))
            return scope == 'ours'
        self._submit(lambda: self._run(msg, cmd, handler, p, arrived))
        return True

    def _run(self, msg, cmd, handler, p, arrived: float | None = None) -> None:
        out: list = []
        self._job_arrival = time.monotonic() if arrived is None else arrived
        try:
            with _action(self.camera, _command_name(cmd)):
                result = handler(p, out, msg)
        except _Reply as r:
            result = r.result
        except _BadParam as e:
            result = self._refuse_param(cmd, e)
        except Exception as e:
            if _is_refused(e):
                self._throttled(f'refused {cmd}', 'warning', f'{_command_name(cmd)}  {e}')
                result = m.MAV_RESULT_DENIED
            elif _is_unsupported(e):
                result = m.MAV_RESULT_UNSUPPORTED
            else:
                self._throttled(f'failed {cmd}', 'warning', f'{_command_name(cmd)}  {e}')
                result = m.MAV_RESULT_FAILED
            out = []
        self._ack(msg, cmd, result)
        if result == m.MAV_RESULT_ACCEPTED:
            for x in out:
                self._send(x)

    def _ack(self, msg, cmd, result, progress: int = 0) -> None:
        self._send(m.MAVLink_command_ack_message(cmd, result, progress, 0, msg.get_srcSystem(),
                                                 msg.get_srcComponent()))

    def _refuse_param(self, cmd, e: _BadParam) -> int:
        self._throttled(f'param {cmd}', 'warning', f'{_command_name(cmd)}  refused - {e}. Send a finite {e.param}.')
        return m.MAV_RESULT_DENIED

    def _handler(self, cmd, p):
        if cmd == m.MAV_CMD_REQUEST_MESSAGE or cmd in LEGACY_REQUESTS:
            msg_id = LEGACY_REQUESTS.get(cmd)
            if msg_id is None and not _nan(p[0]):
                msg_id = _int_param(p, 0)
            arg = 0 if cmd in (m.MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION,
                               m.MAV_CMD_REQUEST_VIDEO_STREAM_STATUS) else 1
            build = self._request_builders().get(msg_id)
            if build is None:
                return None
            return lambda p_, out, msg: self._cmd_request(build, p_, arg, out)
        return {
            m.MAV_CMD_SET_MESSAGE_INTERVAL: self._cmd_interval,
            m.MAV_CMD_IMAGE_START_CAPTURE: self._cmd_image_start,
            m.MAV_CMD_IMAGE_STOP_CAPTURE: self._cmd_image_stop,
            m.MAV_CMD_DO_DIGICAM_CONTROL: self._cmd_digicam,
            m.MAV_CMD_VIDEO_START_CAPTURE: self._cmd_video_start,
            m.MAV_CMD_VIDEO_STOP_CAPTURE: self._cmd_video_stop,
            m.MAV_CMD_VIDEO_START_STREAMING: self._cmd_streaming,
            m.MAV_CMD_VIDEO_STOP_STREAMING: self._cmd_streaming,
            m.MAV_CMD_SET_CAMERA_MODE: self._cmd_mode,
            m.MAV_CMD_DO_CONTROL_VIDEO: self._cmd_control_video,
            m.MAV_CMD_SET_CAMERA_ZOOM: self._cmd_zoom,
            m.MAV_CMD_CAMERA_TRACK_POINT: self._cmd_track_point,
            m.MAV_CMD_CAMERA_TRACK_RECTANGLE: self._cmd_track_rect,
            m.MAV_CMD_CAMERA_STOP_TRACKING: self._cmd_stop_tracking,
            m.MAV_CMD_RESET_CAMERA_SETTINGS: self._cmd_reset,
            m.MAV_CMD_SET_CAMERA_SOURCE: self._cmd_unsupported,
        }.get(cmd)

    def _request_builders(self) -> dict:
        """a(default) converts the argument only in a builder that reads it: an unused parameter is never refused."""
        builders = {
            MSG_CAMERA_INFORMATION: lambda a: [self.camera_information()],
            MSG_CAMERA_SETTINGS: lambda a: [self.camera_settings(), self.fov_status()],
            MSG_STORAGE_INFORMATION: lambda a: [self.storage_information()],
            MSG_CAPTURE_STATUS: lambda a: [self.capture_status()],
            MSG_IMAGE_CAPTURED: lambda a: self._image_by_index(a(-1)),
            MSG_VIDEO_STREAM_INFORMATION: lambda a: self.video_stream_information(a(0)),
            MSG_VIDEO_STREAM_STATUS: lambda a: self.video_stream_status(a(0)),
            MSG_FOV_STATUS: lambda a: [self.fov_status()],
            MSG_TRACKING_IMAGE_STATUS: lambda a: [self.tracking_image_status()],
        }
        if self.has('has_rangefinder'):
            builders[MSG_TRACKING_GEO_STATUS] = lambda a: [self.tracking_geo_status()]
            builders[MSG_DISTANCE_SENSOR] = lambda a: [self.distance_sensor()]
        return builders

    def _cmd_request(self, build, p, arg: int, out):
        msgs = [x for x in build(lambda default: default if _nan(p[arg]) else _int_param(p, arg)) if x is not None]
        if not msgs:
            return m.MAV_RESULT_FAILED
        out.extend(msgs)
        return m.MAV_RESULT_ACCEPTED

    def _cmd_unsupported(self, p, out, msg):
        return m.MAV_RESULT_UNSUPPORTED

    def _cmd_interval(self, p, out, msg):
        if _nan(p[0]) or _nan(p[1]):
            return m.MAV_RESULT_DENIED
        msg_id = _int_param(p, 0)
        if not self.scheduler.supports(msg_id):
            return m.MAV_RESULT_UNSUPPORTED
        if not self.scheduler.set_interval(msg_id, p[1]):
            return m.MAV_RESULT_DENIED
        if msg_id == MSG_DISTANCE_SENSOR:
            # The default interval of DISTANCE_SENSOR is one message per range read.
            self._range_per_read = int(p[1]) == 0
        return m.MAV_RESULT_ACCEPTED

    def _cmd_image_start(self, p, out, msg):
        if not (_nan(p[0]) or _int_param(p, 0) in (0, self.component_id)):
            return m.MAV_RESULT_DENIED
        self._require_photo_target()
        interval = 0.0 if _nan(p[1]) else float(p[1])
        count = 1 if _nan(p[2]) else _int_param(p, 2)
        if count == 1:
            seq = int(p[3]) if _finite(p[3]) and p[3] > 0 else None
            if seq is None:
                return self._capture_once(out)
            arrived = self._arrival()
            self._trigger_arrival[(msg.get_srcSystem(), msg.get_srcComponent())] = arrived
            # camera_trigger numbers its shots from 1 and resends a shot with the same number.
            if seq == self._last_capture_seq:
                return m.MAV_RESULT_ACCEPTED
            self._last_capture_seq = seq
            first, self._unnumbered_capture = self._unnumbered_capture, None
            # The navigator's DO_DIGICAM_CONTROL leads camera_trigger's numbered shot by about 15 ms: one photo.
            if first is not None and arrived - first < CAPTURE_MIN_SPACING_S:
                return m.MAV_RESULT_ACCEPTED
            self._last_capture = arrived
            self._shoot(report=False)
            return m.MAV_RESULT_ACCEPTED
        if count < 0 or interval < CAPTURE_MIN_SPACING_S:
            return m.MAV_RESULT_DENIED
        self._stop_camera_interval()
        with self._lock:
            self._interval = {'period': interval, 'remaining': count if count > 0 else None,
                              'next': time.monotonic()}
        out.append(self.capture_status())
        return m.MAV_RESULT_ACCEPTED

    def _cmd_image_stop(self, p, out, msg):
        with self._lock:
            self._interval = None
            self._interval_stops += 1
        self._stop_camera_interval()
        out.append(self.capture_status())
        return m.MAV_RESULT_ACCEPTED

    def _stop_camera_interval(self) -> None:
        """Ends the interval capture the web page, ROS or the CLI started: the latest capture command wins."""
        stop = getattr(self.camera, 'capture_stop', None)
        if not callable(stop):
            return
        try:
            stop()
        except Exception as e:
            self._throttled('interval stop', 'warning', f'capture_stop  {e}')

    def _arrival(self) -> float:
        return time.monotonic() if self._job_arrival is None else self._job_arrival

    def _cmd_digicam(self, p, out, msg):
        if _nan(p[4]) or _int_param(p, 4) != 1:
            return m.MAV_RESULT_ACCEPTED
        arrived = self._arrival()
        sent = self._trigger_arrival.get((msg.get_srcSystem(), msg.get_srcComponent()))
        # PX4 camera_trigger follows each numbered IMAGE_START_CAPTURE with this NaN copy of the shot.
        if all(_nan(v) for v in p[:4]) and sent is not None and arrived - sent < CAPTURE_MIN_SPACING_S:
            return m.MAV_RESULT_ACCEPTED
        self._require_photo_target()
        return self._capture_once(out)

    def _capture_once(self, out):
        now = self._arrival()
        # Spacing runs on arrival times: a slow CAP exchange delays the next job, not the next command.
        if self._last_capture is not None and now - self._last_capture < CAPTURE_MIN_SPACING_S:
            return m.MAV_RESULT_ACCEPTED
        self._last_capture = self._unnumbered_capture = now
        msg = self._shoot()
        if msg is not None:
            out.append(msg)
        return m.MAV_RESULT_ACCEPTED

    def _shoot(self, report: bool = True):
        """One photo on the default targets; its CAMERA_IMAGE_CAPTURED, kept for REQUEST_MESSAGE, or None."""
        pose = self._capture_pose()
        self._shooting = True
        file_url = ''
        try:
            result = self.camera.capture()
            ok = 1
            if isinstance(result, dict):
                file_url = str(result.get('host_file') or '')
                index = result.get('index')
                if isinstance(index, int) and not isinstance(index, bool) and index > 0:
                    with self._lock:
                        self._own_captures.append(index)
        except Exception as e:
            if _is_refused(e):
                self._throttled('capture', 'warning', f'capture  {e}')
                raise _Reply(m.MAV_RESULT_DENIED)
            if _is_unsupported(e):
                raise
            self._throttled('capture', 'warning', f'capture  {e}')
            ok = 0
        finally:
            self._shooting = False
        return self._captured(pose, ok, file_url) if report else self._count_image()

    def _count_image(self) -> None:
        with self._lock:
            self._image_index += 1

    def _captured(self, pose, ok: int, file_url: str = ''):
        """CAMERA_IMAGE_CAPTURED for a shot, file_url its first System storage file; zero coordinates without a fix."""
        with self._lock:
            index = self._image_index
            self._image_index += 1
        lat, lon, alt, rel, q = pose if pose is not None else (0, 0, 0, 0, [math.nan] * 4)
        url = file_url.encode('utf-8')
        # A cut path names another file, so a path over the field size is not sent.
        url = url if len(url) <= FILE_URL_LEN else b''
        msg = m.MAVLink_camera_image_captured_message(self._ms(), int(time.time() * 1e6), 0, lat, lon, alt, rel,
                                                      q, index, ok, url)
        with self._lock:
            self._images.append(msg)
        return msg

    def _capture_pose(self):
        g = self._global()
        if g is None:
            return None
        lat, lon = int(round(g.lat * 1e7)), int(round(g.lon * 1e7))
        alt = int(round(g.alt_amsl * 1000)) if _finite(g.alt_amsl) else 0
        rel = int(round(g.alt_rel * 1000)) if _finite(g.alt_rel) else 0
        r = self._camera_ned()
        q = [math.nan] * 4 if r is None else self._quat_wxyz(r)
        return lat, lon, alt, rel, q

    def _image_by_index(self, index: int) -> list:
        with self._lock:
            images = list(self._images)
        if not images:
            return []
        if index < 0:
            return [images[-1]]
        return [x for x in images if x.image_index == index]

    def _tick_interval(self, now: float) -> None:
        with self._lock:
            iv = self._interval
            if iv is None or now < iv['next'] or self._shooting:
                return
            iv['next'] = max(iv['next'] + iv['period'], now)
            if iv['remaining'] is not None:
                iv['remaining'] -= 1
                if iv['remaining'] <= 0:
                    self._interval = None
            self._shooting = True
            stops = self._interval_stops
        self._submit(lambda: self._interval_shot(stops))

    def _interval_shot(self, stops: int) -> None:
        # An IMAGE_STOP_CAPTURE queued ahead of this shot has already run and acknowledged the stop.
        if stops != self._interval_stops:
            self._shooting = False
            return
        try:
            msg = self._shoot()
            if msg is not None:
                self._send(msg)
        except _Reply:
            with self._lock:
                self._interval = None
        except Exception as e:
            self._throttled('interval capture', 'warning', f'interval capture  {e}')
            with self._lock:
                self._interval = None
        finally:
            self._shooting = False
        if self._interval is None:
            self._send(self.capture_status())

    def _cmd_video_start(self, p, out, msg):
        self._require_record_target()
        self._record(True)
        hz = 0.0 if _nan(p[1]) else float(p[1])
        if hz > 0:
            if self._capture_status_restore is None:
                self._capture_status_restore = self.scheduler.interval_us(MSG_CAPTURE_STATUS)
            self.scheduler.set_interval(MSG_CAPTURE_STATUS, int(1e6 / hz))
        out.append(self.capture_status())
        return m.MAV_RESULT_ACCEPTED

    def _cmd_video_stop(self, p, out, msg):
        self._require_record_target()
        self._record(False)
        self._restore_capture_status()
        out.append(self.capture_status())
        return m.MAV_RESULT_ACCEPTED

    def _restore_capture_status(self) -> None:
        if self._capture_status_restore is not None:
            self.scheduler.set_interval(MSG_CAPTURE_STATUS, self._capture_status_restore)
            self._capture_status_restore = None

    def _cmd_streaming(self, p, out, msg):
        sid = 0 if _nan(p[0]) else _int_param(p, 0)
        if sid != 0 and sid not in [s[0] for s in self._streams()]:
            return m.MAV_RESULT_DENIED
        # Video output is always on: start writes nothing and stop is not possible.
        if msg.command != m.MAV_CMD_VIDEO_START_STREAMING:
            return m.MAV_RESULT_UNSUPPORTED
        self._require_connected()
        out.extend(self.video_stream_status(sid))
        return m.MAV_RESULT_ACCEPTED

    def _cmd_mode(self, p, out, msg):
        mode = None if _nan(p[1]) else _int_param(p, 1)
        if mode not in (cd.MODE_PHOTO, cd.MODE_VIDEO, cd.MODE_SURVEY):
            return m.MAV_RESULT_UNSUPPORTED
        self._mode = mode
        out.extend((self.camera_settings(), self.fov_status()))
        params = self.params
        p = self._by_name.get(cd.MODE_PARAM)
        if p is not None:
            # QGC exclusions follow the CAM_MODE value, not CAMERA_SETTINGS.mode_id.
            out.append(self._param_value(p, params.index(p), len(params)))
        return m.MAV_RESULT_ACCEPTED

    def _cmd_control_video(self, p, out, msg):
        record = None if _nan(p[3]) else _int_param(p, 3)
        if record in (0, 1, 2) and self._record_present():
            self._require_record_target()
            self._record(record != 0)
        out.append(self.capture_status())
        return m.MAV_RESULT_ACCEPTED

    def _zoom_state(self) -> tuple:
        st = self._state()
        step = st.get('zoom_step')
        step_max = st.get('zoom_step_max') or getattr(self.profile, 'zoom_step_max', None)
        factor = _f(st.get('zoom_factor'))
        step = int(step) if _finite(step) and step >= 0 else None
        step_max = int(step_max) if _finite(step_max) and step_max > 0 else None
        return step, step_max, factor

    def _zoom_formula(self):
        zf = getattr(self.profile, 'zoom_factor', None)
        if isinstance(zf, dict) and _finite(zf.get('num'), zf.get('per_step')):
            return float(zf['num']), float(zf['per_step'])
        return None

    def _cmd_zoom(self, p, out, msg):
        if not self.has('has_zoom'):
            return m.MAV_RESULT_UNSUPPORTED
        self._require_connected()
        ztype = None if _nan(p[0]) else _int_param(p, 0)
        value = 0.0 if _nan(p[1]) else float(p[1])
        step, step_max, _ = self._zoom_state()
        if ztype == m.ZOOM_TYPE_CONTINUOUS:
            direction = _sign(value)
            if direction and step is not None and (
                    (direction < 0 and step <= 0) or (direction > 0 and step_max is not None and step >= step_max)):
                direction = 0
            now = time.monotonic()
            with self._lock:
                was_active = self._continuous is not None
                self._continuous = None if direction == 0 else {
                    'dir': direction, 'next': now + self._continuous_refresh_s(),
                    'until': now + (step_max or 150) / self._continuous_rate() + 1.0}
            self.camera.zoom_continuous(direction)
            # A stopped zoom reports through the zoom event of the camera's read; an idle one reports now.
            if direction == 0 and not was_active:
                self._send_settings()
            return m.MAV_RESULT_ACCEPTED
        self._stop_continuous()
        if ztype == m.ZOOM_TYPE_STEP:
            direction = _sign(value)
            if direction:
                self.camera.zoom_step('in' if direction > 0 else 'out')
                self._submit(self._zoom_report)
            return m.MAV_RESULT_ACCEPTED
        if ztype == m.ZOOM_TYPE_RANGE:
            if not 0.0 <= value <= 100.0:
                return m.MAV_RESULT_DENIED
            if step_max is None:
                return m.MAV_RESULT_UNSUPPORTED
            # The camera reaches the step, over its absolute zoom where the model has one; its read reports it.
            self.camera.zoom_goto(int(round(value / 100.0 * step_max)))
            return m.MAV_RESULT_ACCEPTED
        if ztype == m.ZOOM_TYPE_FOCAL_LENGTH:
            if zoom_kind(self.profile) != 'optical':
                return m.MAV_RESULT_UNSUPPORTED
            f0 = _f(self._optics().get('focal_length_mm'), 0.0)
            formula = self._zoom_formula()
            if f0 <= 0 or formula is None or step_max is None:
                return m.MAV_RESULT_UNSUPPORTED
            if value < f0:
                return m.MAV_RESULT_DENIED
            num, per_step = formula
            target = int(round(num * (1.0 - f0 / value) / per_step))
            self.camera.zoom_goto(min(max(target, 0), step_max))
            return m.MAV_RESULT_ACCEPTED
        return m.MAV_RESULT_UNSUPPORTED

    def _zoom_report(self) -> None:
        read = getattr(self.camera, 'read_zoom', None)
        if callable(read):
            try:
                read()
            except Exception as e:
                self._throttled('zoom read', 'warning', f'zoom read  {e}')
        self._send_settings()

    def _continuous_rate(self) -> float:
        hz = getattr(self.camera, 'zoom_continuous_hz', None)
        return float(hz) if _finite(hz) and hz > 0 else self.continuous_hz

    def _continuous_refresh_s(self) -> float:
        timeout = getattr(self.camera, 'zoom_cmd_timeout_s', None)
        timeout = float(timeout) if _finite(timeout) and timeout > 0 else CONTINUOUS_CMD_TIMEOUT_S
        # The camera stops a continuous zoom that goes unrefreshed for its command timeout.
        return min(CONTINUOUS_REFRESH_S, timeout / 2.0)

    def _stop_continuous(self) -> None:
        with self._lock:
            active, self._continuous = self._continuous is not None, None
        if active:
            self.camera.zoom_continuous(0)

    def _tick_continuous(self, now: float) -> None:
        with self._lock:
            c = self._continuous
            if c is None or now < c['next']:
                return
            if now >= c['until']:
                self._continuous, c['expired'] = None, True
                self._throttled('zoom continuous', 'warning',
                                'zoom continuous  stopped after full travel without ZOOM_TYPE_CONTINUOUS 0. '
                                'Send value 0 to end a zoom.')
            else:
                c['next'] = now + self._continuous_refresh_s()
        self._submit(lambda: self._continuous_refresh(c))

    def _continuous_refresh(self, c: dict) -> None:
        with self._lock:
            active, idle = self._continuous is c, self._continuous is None and 'expired' in c
        if active or idle:
            try:
                self.camera.zoom_continuous(c['dir'] if active else 0)
            except Exception as e:
                with self._lock:
                    if self._continuous is c:
                        self._continuous = None
                self._throttled('zoom continuous', 'warning', f'zoom continuous  {e}')

    def _cmd_track_point(self, p, out, msg):
        if not self.has('can_track_point'):
            return m.MAV_RESULT_UNSUPPORTED
        self._require_connected()
        x, y = _f(p[0]), _f(p[1])
        if not (_finite(x, y) and 0.0 <= x <= 1.0 and 0.0 <= y <= 1.0):
            return m.MAV_RESULT_DENIED
        self.camera.track_point(x, y)
        radius = _f(p[2])
        with self._lock:
            self._track = {'state': TRACK_COMMANDED, 'mode': TRACK_POINT, 'x': x, 'y': y,
                           'radius': radius if _finite(radius) else math.nan, 't': time.monotonic()}
        return m.MAV_RESULT_ACCEPTED

    def _cmd_track_rect(self, p, out, msg):
        if not self.can_track_rect():
            return m.MAV_RESULT_UNSUPPORTED
        self._require_connected()
        x0, y0, x1, y1 = (_f(v) for v in p[:4])
        if not (_finite(x0, y0, x1, y1) and 0.0 <= x0 <= x1 <= 1.0 and 0.0 <= y0 <= y1 <= 1.0):
            return m.MAV_RESULT_DENIED
        self.camera.track_rect(x0, y0, x1, y1)
        with self._lock:
            self._track = {'state': TRACK_COMMANDED, 'mode': TRACK_RECT, 'x': (x0 + x1) / 2, 'y': (y0 + y1) / 2,
                           't': time.monotonic(), 'x0': x0, 'y0': y0, 'x1': x1, 'y1': y1}
        return m.MAV_RESULT_ACCEPTED

    def _cmd_stop_tracking(self, p, out, msg):
        self._require_connected()
        self.camera.stop_tracking()
        with self._lock:
            self._track = None
        return m.MAV_RESULT_ACCEPTED

    def _tracking(self) -> dict | None:
        tr = self._state().get('tracking')
        with self._lock:
            mine = dict(self._track) if self._track else None
        if not isinstance(tr, dict) or 'state' not in tr:
            if mine is None:
                return None
            tr = {}
        out = dict(mine or {})
        out.update({k: v for k, v in tr.items() if v is not None})
        state = out.get('state')
        # The camera reports idle until it confirms a track command; the command stays active for that window.
        if (mine is not None and str(state).lower() == 'idle'
                and time.monotonic() - mine.get('t', 0.0) < TRACK_CONFIRM_S):
            state = TRACK_COMMANDED
        out['state'] = _TRACK_STATES.get(str(state).lower(), state) if isinstance(state, str) else state
        mode = out.get('mode')
        out['mode'] = _TRACK_MODES.get(str(mode).lower(), TRACK_POINT) if isinstance(mode, str) else mode
        return out

    def _cmd_reset(self, p, out, msg):
        if not _nan(p[0]) and _int_param(p, 0) != 1:
            return m.MAV_RESULT_ACCEPTED
        self._require_connected()
        self._ack(msg, msg.command, m.MAV_RESULT_IN_PROGRESS)
        defaults = {q.key: q.setting.default for q in self.params if q.setting is not None}
        failed = []
        # One frame per tag; each default written is saved to the camera file as a changed setting.
        for key, (ok, why) in self._write_settings(defaults).items():
            if not ok and not _absent(why):
                failed.append(key)
                self._throttled(f'reset {key}', 'warning', f'reset {key}  {why}')
        refresh = getattr(self.camera, 'refresh', None)
        if callable(refresh):
            refresh()
        if failed:
            return m.MAV_RESULT_FAILED
        return m.MAV_RESULT_ACCEPTED

    def _write_settings(self, values: dict) -> dict:
        """{key: (ok, applied value or reason)} of one camera set_settings, else one set_setting per key."""
        if not values:
            return {}
        write_all = getattr(self.camera, 'set_settings', None)
        if callable(write_all):
            return {k: (bool(v[0]), v[1]) for k, v in dict(write_all(dict(values)) or {}).items()}
        out = {}
        for key, value in values.items():
            try:
                applied = self.camera.set_setting(key, value)
                out[key] = (True, value if applied is None else applied)
            except Exception as e:
                out[key] = (False, str(e) if not _is_unsupported(e) or _is_refused(e) else f'{key} absent')
        return out

    def _param_value(self, p, index: int, count: int, wire: int | None = None):
        return m.MAVLink_param_ext_value_message(p.name.encode(),
                                                 cd.encode_value(p, self._wire(p) if wire is None else wire),
                                                 p.ext_type, count, index)

    def _event_wire(self, p, value) -> int | None:
        """Wire value of a settings event value; None, the state's value, when the event carries none."""
        if value is None:
            return None
        try:
            return cd.to_wire(p, value)
        except (ValueError, TypeError):
            return None

    def _param_ack(self, p, wire: int, result: int, name: bytes | None = None, ext_type: int | None = None,
                   raw: bytes = b''):
        if p is None:
            return m.MAVLink_param_ext_ack_message(name or b'', raw, ext_type or 0, result)
        return m.MAVLink_param_ext_ack_message(p.name.encode(), cd.encode_value(p, wire), p.ext_type, result)

    def _wire(self, p) -> int:
        if p.key == cd.MODE_KEY:
            return self._mode
        st = self._state()
        if p.key == cd.LENS_KEY:
            lens = st.get('lens') or cd.LENSES[0]
            return cd.LENSES.index(lens) if lens in cd.LENSES else 0
        value = (st.get('settings') or {}).get(p.key)
        if value is None:
            value = p.setting.default
        try:
            return cd.to_wire(p, value)
        except (ValueError, TypeError):
            return p.default

    def _param_list(self, msg) -> None:
        params = self.params
        for i, p in enumerate(params):
            self._send(self._param_value(p, i, len(params)))

    def _param_read(self, msg) -> None:
        params = self.params
        index = int(msg.param_index)
        if index >= 0:
            p = params[index] if index < len(params) else None
        else:
            p = self._by_name.get(msg.param_id)
        if p is None:
            self._throttled(f'read {msg.param_id}', 'warning', f'PARAM_EXT read  {msg.param_id or index} unknown')
            return
        self._send(self._param_value(p, params.index(p), len(params)))

    def _param_set(self, msg) -> None:
        params = self.params
        p = self._by_name.get(msg.param_id)
        raw = bytes(getattr(msg, '_param_value_raw', None) or msg.param_value.encode('latin-1'))
        if p is None:
            self._send(self._param_ack(None, 0, m.PARAM_ACK_VALUE_UNSUPPORTED, msg.param_id.encode(),
                                       msg.param_type, raw[:8]))
            return
        current = self._wire(p)
        if msg.param_type != p.ext_type:
            self._send(self._param_ack(p, current, m.PARAM_ACK_VALUE_UNSUPPORTED))
            return
        try:
            value = cd.from_wire(p, cd.decode_value(p, raw))
        except ValueError:
            self._send(self._param_ack(p, current, m.PARAM_ACK_VALUE_UNSUPPORTED))
            return
        # A value equal to the one shown is written too: the camera may have lost it, and the write saves it.
        self._send(self._param_ack(p, current, m.PARAM_ACK_IN_PROGRESS))
        try:
            with _action(self.camera, f'PARAM_EXT_SET {p.name}'):
                applied = self._apply(p, value)
        except Exception as e:
            result = m.PARAM_ACK_VALUE_UNSUPPORTED if _is_unsupported(e) else m.PARAM_ACK_FAILED
            self._throttled(f'set {p.name}', 'warning', f'{p.name}  {e}')
            self._send(self._param_ack(p, self._wire(p), result))
            return
        try:
            wire = cd.to_wire(p, applied)
        except (ValueError, TypeError):
            wire = cd.to_wire(p, value)
        held = self._readback(p, wire)
        if held != wire:
            # VALUE_UNSUPPORTED makes QGC show the value of the ACK; FAILED makes it send the write again.
            self._throttled(f'kept {p.name}', 'warning', f'{p.name}  camera kept {held}, {wire} sent')
            self._send(self._param_ack(p, held, m.PARAM_ACK_VALUE_UNSUPPORTED))
        else:
            self._send(self._param_ack(p, wire, m.PARAM_ACK_ACCEPTED))
        for name in p.updates:
            q = self._by_name.get(name)
            if q is None:
                continue
            self._read_camera(q)
            self._send(self._param_value(q, params.index(q), len(params)))

    def _read_camera(self, p):
        """The camera's value of a definition setting read now; None when the read fails or answers nothing."""
        if p.setting is None:
            return None
        read = getattr(self.camera, 'read_setting', None)
        if not callable(read):
            read = getattr(self.camera, 'get_setting', None)
        if not callable(read):
            return None
        try:
            return read(p.key)
        except Exception as e:
            self._throttled(f'read {p.name}', 'warning', f'{p.name}  {e}')
            return None

    def _readback(self, p, wire: int) -> int:
        """Wire value the camera holds after a write; the written value when the read fails."""
        value = self._read_camera(p)
        if value is None:
            return wire
        try:
            return cd.to_wire(p, value)
        except (ValueError, TypeError):
            return wire

    def _apply(self, p, value):
        if p.key == cd.MODE_KEY:
            self._mode = int(value)
            self._submit(self._send_settings)
            return value
        if p.key == cd.LENS_KEY:
            self.camera.set_lens(cd.LENSES[int(value)])
            return value
        applied = self.camera.set_setting(p.key, value)
        return value if applied is None else applied

    def _on_event(self, name: str, payload=None) -> None:
        if self._closed:
            return
        if name == 'zoom':
            self._send_settings()
            lens = payload.get('lens') if isinstance(payload, dict) else None
            if lens in cd.LENSES:
                params = self.params
                for i, p in enumerate(params):
                    if p.key == cd.LENS_KEY:
                        self._send(self._param_value(p, i, len(params), cd.LENSES.index(lens)))
        elif name == 'interval' and isinstance(payload, dict) and payload.get('source') in OTHER_SURFACES:
            with self._lock:
                ended, self._interval = self._interval is not None, None
            if ended:
                self._send(self.capture_status())
        elif name == 'zoom_command' and isinstance(payload, dict) and payload.get('source') in OTHER_SURFACES:
            # The latest zoom from another surface wins over a ground station zoom still refreshed here.
            with self._lock:
                self._continuous = None
        elif name == 'range' and isinstance(payload, dict):
            if self._range_per_read and self.has('has_rangefinder'):
                self._send(self.distance_sensor(_f(payload.get('range_m'))))
        elif name == 'capture' and isinstance(payload, dict) and not self._shooting:
            with self._lock:
                own = payload.get('index') in self._own_captures
            if not own and payload.get('success', True):
                file_url = str(payload.get('host_file') or '')
                self._submit(lambda: self._send(self._captured(self._capture_pose(), 1, file_url)))
        elif name == 'track' and isinstance(payload, dict) and 'state' in payload:
            with self._lock:
                self._track = dict(payload)
        elif name == 'settings' and isinstance(payload, dict):
            params = self.params
            # The event carries the value applied; the state copy an adapter reads lags it by a push period.
            for i, p in enumerate(params):
                if p.key in payload:
                    self._send(self._param_value(p, i, len(params), self._event_wire(p, payload[p.key])))

    def _tick_changes(self) -> None:
        st = self._state()
        # A host recording starts and stops without the camera link.
        recording = bool(st.get('recording', False))
        if self._recording is not None and recording != self._recording:
            self._send(self.capture_status())
            # A stop on another surface sends no VIDEO_STOP_CAPTURE to restore the rate VIDEO_START_CAPTURE raised.
            if not recording:
                self._restore_capture_status()
        self._recording = recording
        if not st.get('connected', False):
            return
        total = int(st.get('sd_total_mb', 0) or 0)
        present = bool(st.get('sd_present', total > 0))
        key = (present, total)
        if self._storage_key is not None and key != self._storage_key:
            self._send(self.storage_information())
        self._storage_key = key

    def _global(self):
        v = self.vehicle
        if v is None:
            return None
        try:
            g = v.global_position()
            if g is None or v.global_status() == 'lost':
                return None
        except Exception:
            return None
        return g if _finite(g.lat, g.lon) else None

    def _vehicle_attitude(self):
        v = self.vehicle
        if v is None:
            return None
        try:
            a = v.attitude()
        except Exception:
            return None
        return a if a is not None and _finite(a.roll, a.pitch, a.yaw) else None

    def _camera_ned(self):
        """Camera rotation in NED (FRD body), gimbal yaw from the nose and pitch from the horizon."""
        st = self._state()
        if not st.get('attitude_valid', False):
            return None
        pitch = _f(st.get('pitch'))
        yaw = _f(st.get('yaw'), 0.0)
        roll = _f(st.get('roll'), 0.0)
        if not _finite(yaw):
            yaw = 0.0
        if not _finite(roll):
            roll = 0.0
        a = self._vehicle_attitude()
        if a is None or not _finite(pitch):
            return None
        return pt.euler_zyx_to_matrix(roll, pitch, pt.wrap360(a.yaw + yaw))

    @staticmethod
    def _quat_wxyz(r) -> list:
        q = pt.matrix_to_quat(r)
        return [q.w, q.x, q.y, q.z]

    def _ground_point(self, r, g):
        """Ground intersection of the optical axis at home altitude; None above the horizon."""
        f = r[:, 0]
        if f[2] < MIN_DEPRESSION_SIN:
            return None
        h = g.alt_rel
        if not _finite(h):
            try:
                home = self.vehicle.home()
            except Exception:
                home = None
            if home is None or not _finite(g.alt_amsl, home.alt_amsl):
                return None
            h = g.alt_amsl - home.alt_amsl
        if h <= 0:
            return None
        t = h / f[2]
        lat, lon = offset_latlon(g.lat, g.lon, t * f[0], t * f[1])
        return lat, lon, g.alt_amsl - h

    def _optics(self) -> dict:
        """Focal length and field of view of the visible lens: the profile's visible stream entry."""
        visible = (getattr(self.profile, 'streams', None) or {}).get(VISIBLE_STREAM)
        return visible if isinstance(visible, dict) else {}

    def _fov(self) -> tuple[float, float]:
        optics = self._optics()
        h0, v0 = _f(optics.get('hfov_deg'), 0.0), _f(optics.get('vfov_deg'), 0.0)
        step, _, factor = self._zoom_state()
        if not _finite(factor):
            factor = 1.0 if step in (None, 0) else math.nan

        def scaled(fov):
            if not 0 < fov < 180 or not _finite(factor) or factor <= 0:
                return math.nan
            return math.degrees(2 * math.atan(math.tan(math.radians(fov) / 2) / factor))
        return scaled(h0), scaled(v0)

    @staticmethod
    def _valid_range(r: float) -> float:
        return r if _finite(r) and RANGE_MIN_M <= r <= RANGE_MAX_M else math.nan

    def _range_m(self) -> float:
        """The last range read while the rangefinder is on; NaN once it is off, since the read is then stale."""
        st = self._state()
        if st.get('ranging') is False:
            return math.nan
        return self._valid_range(_f(st.get('range_m')))

    def camera_information(self):
        mv = getattr(self.profile, 'mavlink', None) or {}
        st = self._state()
        flags = 0
        for present, flag in (
                (self._photo_present(), m.CAMERA_CAP_FLAGS_CAPTURE_IMAGE
                 | m.CAMERA_CAP_FLAGS_CAN_CAPTURE_IMAGE_IN_VIDEO_MODE),
                (self._record_present(), m.CAMERA_CAP_FLAGS_CAPTURE_VIDEO
                 | m.CAMERA_CAP_FLAGS_CAN_CAPTURE_VIDEO_IN_IMAGE_MODE),
                (zoom_kind(self.profile) in ('digital', 'hybrid'), m.CAMERA_CAP_FLAGS_HAS_BASIC_ZOOM),
                (zoom_kind(self.profile) == 'optical', m.CAMERA_CAP_FLAGS_HAS_BASIC_FOCUS),
                (bool(getattr(self.profile, 'streams', None)), m.CAMERA_CAP_FLAGS_HAS_VIDEO_STREAM),
                (self.has('can_track_point'), m.CAMERA_CAP_FLAGS_HAS_TRACKING_POINT),
                (self.can_track_rect(), m.CAMERA_CAP_FLAGS_HAS_TRACKING_RECTANGLE),
                (self.has('has_rangefinder') and self.has('can_track_point'),
                 m.CAMERA_CAP_FLAGS_HAS_TRACKING_GEO_STATUS)):
            if present:
                flags |= flag
        with self._lock:
            version, uri = self.definition_version, self.definition_uri
        return m.MAVLink_camera_information_message(
            self._ms(), _name_bytes(str(mv.get('vendor', 'Skydroid'))),
            _name_bytes(str(getattr(self.profile, 'model', ''))),
            _firmware_u32(st.get('firmware', '')), _f(self._optics().get('focal_length_mm'), 0.0),
            _f(mv.get('sensor_w_mm'), 0.0), _f(mv.get('sensor_h_mm'), 0.0),
            *self._resolution(), 0, flags,
            version if uri else 0, uri.encode()[:URI_LEN], self.gimbal_component_id)

    def _resolution(self) -> tuple[int, int]:
        """Photo size from the profile, else the first stream size; QGC derives the vertical FOV from it."""
        mv = getattr(self.profile, 'mavlink', None) or {}
        w, h = int(mv.get('image_w', 0) or 0), int(mv.get('image_h', 0) or 0)
        if w > 0 and h > 0:
            return w, h
        for spec in (getattr(self.profile, 'streams', None) or {}).values():
            w, h = int((spec or {}).get('width', 0) or 0), int((spec or {}).get('height', 0) or 0)
            if w > 0 and h > 0:
                return w, h
        return 0, 0

    def camera_settings(self):
        step, step_max, _ = self._zoom_state()
        level = math.nan if step is None or not step_max else 100.0 * step / step_max
        return m.MAVLink_camera_settings_message(self._ms(), self._mode, level, math.nan)

    def storage_information(self):
        if not self._supports('SDC'):
            return m.MAVLink_storage_information_message(
                self._ms(), 1, 0, m.STORAGE_STATUS_NOT_SUPPORTED, 0.0, 0.0, 0.0, math.nan, math.nan,
                m.STORAGE_TYPE_UNKNOWN, b'')
        st = self._state()
        total = float(st.get('sd_total_mb', 0) or 0)
        free = float(st.get('sd_free_mb', 0) or 0)
        present = bool(st.get('sd_present', total > 0))
        status = m.STORAGE_STATUS_READY if present and total > 0 else m.STORAGE_STATUS_EMPTY
        if status == m.STORAGE_STATUS_EMPTY:
            total = free = 0.0
        return m.MAVLink_storage_information_message(
            self._ms(), 1, 1, status, total, max(total - free, 0.0), free, math.nan, math.nan,
            m.STORAGE_TYPE_MICROSD, b'microSD')

    def capture_status(self):
        st = self._state()
        recording = bool(st.get('recording', False))
        rec_ms = 0
        since = st.get('recording_since_mono')
        if recording and _finite(since):
            rec_ms = max(int((time.monotonic() - float(since)) * 1000), 0)
        with self._lock:
            iv = self._interval
            interval = iv['period'] if iv else 0.0
            count = self._image_index
        if iv:
            image_status = 3 if self._shooting else 2
        else:
            image_status = 1 if self._shooting else 0
        return m.MAVLink_camera_capture_status_message(
            self._ms(), image_status, 1 if recording else 0, float(interval), rec_ms,
            float(st.get('sd_free_mb', 0) or 0), count)

    def fov_status(self):
        hfov, vfov = self._fov()
        g = self._global()
        r = self._camera_ned()
        lat_c = lon_c = alt_c = INT32_MAX
        lat_i = lon_i = alt_i = INT32_MAX
        if g is not None:
            lat_c, lon_c = int(round(g.lat * 1e7)), int(round(g.lon * 1e7))
            alt_c = int(round(g.alt_amsl * 1000)) if _finite(g.alt_amsl) else INT32_MAX
            hit = self._ground_point(r, g) if r is not None else None
            if hit is not None:
                lat_i, lon_i = int(round(hit[0] * 1e7)), int(round(hit[1] * 1e7))
                alt_i = int(round(hit[2] * 1000)) if _finite(hit[2]) else INT32_MAX
        q = [math.nan] * 4 if r is None else self._quat_wxyz(r)
        return m.MAVLink_camera_fov_status_message(self._ms(), lat_c, lon_c, alt_c, lat_i, lon_i, alt_i, q,
                                                   hfov, vfov)

    def tracking_image_status(self):
        tr = self._tracking()
        nan = math.nan
        if not tr or tr.get('state', TRACK_IDLE) == TRACK_IDLE:
            return m.MAVLink_camera_tracking_image_status_message(
                m.CAMERA_TRACKING_STATUS_FLAGS_IDLE, m.CAMERA_TRACKING_MODE_NONE, 0, nan, nan, nan,
                nan, nan, nan, nan)
        status = (m.CAMERA_TRACKING_STATUS_FLAGS_ERROR if tr.get('state') == TRACK_LOST
                  else m.CAMERA_TRACKING_STATUS_FLAGS_ACTIVE)
        box = [_f(tr.get(k)) for k in ('x0', 'y0', 'x1', 'y1')]
        rect = tr.get('mode') == TRACK_RECT or _finite(*box)
        mode = m.CAMERA_TRACKING_MODE_RECTANGLE if rect else m.CAMERA_TRACKING_MODE_POINT
        x, y = _f(tr.get('x')), _f(tr.get('y'))
        if rect and not _finite(x, y) and _finite(*box):
            x, y = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        if not rect:
            box = [nan] * 4
        return m.MAVLink_camera_tracking_image_status_message(
            status, mode, m.CAMERA_TRACKING_TARGET_DATA_IN_STATUS, x, y, _f(tr.get('radius')), *box)

    def tracking_geo_status(self):
        nan = math.nan
        rng = self._range_m()
        g = self._global()
        r = self._camera_ned()
        if not _finite(rng) or g is None or r is None:
            return m.MAVLink_camera_tracking_geo_status_message(
                m.CAMERA_TRACKING_STATUS_FLAGS_IDLE, 0, 0, nan, nan, nan, nan, nan, nan, nan, nan, nan, nan)
        f = r[:, 0]
        lat, lon = offset_latlon(g.lat, g.lon, rng * f[0], rng * f[1])
        alt = g.alt_amsl - rng * f[2] if _finite(g.alt_amsl) else nan
        return m.MAVLink_camera_tracking_geo_status_message(
            m.CAMERA_TRACKING_STATUS_FLAGS_ACTIVE, int(round(lat * 1e7)), int(round(lon * 1e7)), alt,
            nan, nan, nan, nan, nan, nan, rng, nan, nan)

    def distance_sensor(self, range_m: float | None = None):
        """DISTANCE_SENSOR of one range read, else of the camera's current range; UINT16_MAX without a distance."""
        rng = self._range_m() if range_m is None else self._valid_range(range_m)
        current = int(round(rng * 100)) if _finite(rng) and rng * 100 < UINT16_MAX else UINT16_MAX
        q = [0.0, 0.0, 0.0, 0.0]
        st = self._state()
        if st.get('attitude_valid', False) and _finite(_f(st.get('pitch'))):
            yaw = _f(st.get('yaw'), 0.0)
            q = self._quat_wxyz(pt.euler_zyx_to_matrix(0.0, _f(st.get('pitch')), yaw if _finite(yaw) else 0.0))
        # Custom orientation: PX4 fuses only downward-facing range sensors, never this one.
        return m.MAVLink_distance_sensor_message(
            self._ms(), int(RANGE_MIN_M * 100), UINT16_MAX - 1, current, m.MAV_DISTANCE_SENSOR_LASER, 0,
            m.MAV_SENSOR_ROTATION_CUSTOM, 255, 0.0, 0.0, q, 0)

    def _streams(self) -> list:
        streams = getattr(self.profile, 'streams', None) or {}
        try:
            urls = dict(self.camera.stream_urls or {})
        except Exception:
            urls = {}
        return [(i + 1, name, spec or {}, urls.get(name, (spec or {}).get('url', '')))
                for i, (name, spec) in enumerate(streams.items())]

    def _encoding(self, name: str, spec: dict) -> str:
        """Encoding the video node decodes; the visible stream takes stream.encoding of the start or live settings."""
        settings = self._start_settings
        if settings is None:
            settings = self._state().get('settings') or {}
        if name == VISIBLE_STREAM and settings.get('stream.encoding'):
            return str(settings['stream.encoding']).lower()
        return str(spec.get('encoding', 'h264')).lower()

    def _forward_targets(self, name: str) -> list | None:
        """Forward video to targets the video pipeline runs for a stream; None while no pipeline runs it."""
        if not callable(self.relay_sinks):
            return None
        try:
            targets = self.relay_sinks(name)
            return None if targets is None else list(targets)
        except Exception as e:
            self._throttled(f'relay {name}', 'warning', f'video {name}  forward targets not read, {e}')
            return None

    def _served_relay(self, name: str) -> str:
        """The relay URL of a stream on the camera definition address while the relay serves it, else ''."""
        hook = self.relay_url
        address = self._address()
        if not callable(hook) or not address:
            return ''
        try:
            return str(hook(name, address) or '')
        except Exception as e:
            self._throttled(f'relay url {name}', 'warning', f'video {name}  relay address not read, {e}')
            return ''

    def _stream_target(self, name: str, camera_uri: str, h265: bool) -> tuple:
        """Type and uri of a stream: the first Forward video to target, else the relay, else the camera."""
        targets = self._forward_targets(name)
        if targets is None:
            return m.VIDEO_STREAM_TYPE_RTSP, camera_uri
        sink = _udp_target(targets[0]) if targets else None
        if sink is not None:
            # QGC binds its own udpsrc on the port it reads from uri and picks udp265 from the encoding.
            return m.VIDEO_STREAM_TYPE_RTPUDP, self._sink_uri(sink[0], sink[1], h265)
        return m.VIDEO_STREAM_TYPE_RTSP, self._served_relay(name) or camera_uri

    @staticmethod
    def _sink_uri(host: str, port: int, h265: bool) -> str:
        """The port alone, or the full group URI for a multicast sink so that QGC joins the group."""
        try:
            multicast = ipaddress.ip_address(host).is_multicast
        except ValueError:
            multicast = False
        if not multicast:
            return str(port)
        return f'{"udp265" if h265 else "udp"}://{host}:{port}'

    def _stream_fields(self, name: str, spec: dict) -> tuple:
        state = self._state()
        settings = state.get('settings') or {}
        thermal = name == 'thermal'
        flags = m.VIDEO_STREAM_STATUS_FLAGS_RUNNING if state.get('connected') else 0
        if thermal:
            flags |= m.VIDEO_STREAM_STATUS_FLAGS_THERMAL
        bitrate = 0 if thermal else int(settings.get('video.bitrate_kbps', 0) or 0) * 1000
        # The mount change writes both flips to turn the inverted image upright; QGC must not rotate it again.
        flips_follow_mount = 'inverted' in (getattr(self.profile, 'mount_modes', None) or ())
        both_flips = settings.get('video.flip_h') and settings.get('video.flip_v')
        rotation = 180 if both_flips and not flips_follow_mount else 0
        hfov = 0
        if not thermal:
            h, _ = self._fov()
            hfov = int(round(h)) if _finite(h) else 0
        decoded = self._decoded(name)
        fps = _f(settings.get('video.fps')) if name == VISIBLE_STREAM else math.nan
        for candidate in (decoded.get('fps'), spec.get('fps')):
            if not (_finite(fps) and fps > 0):
                fps = _f(candidate)
        width, height = (int(decoded[k]) if _finite(decoded.get(k)) and decoded[k] > 0 else int(spec.get(k, 0) or 0)
                         for k in ('width', 'height'))
        return flags, fps if _finite(fps) and fps > 0 else 0.0, width, height, bitrate, rotation, hfov

    def _decoded(self, name: str) -> dict:
        """Frame rate, width and height the video pipeline reads from a stream, where it knows them."""
        if not callable(self.stream_facts):
            return {}
        try:
            facts = self.stream_facts(name)
        except Exception as e:
            self._throttled(f'facts {name}', 'warning', f'video {name}  stream facts not read, {e}')
            return {}
        return dict(facts) if isinstance(facts, dict) else {}

    def video_stream_information(self, stream_id: int = 0) -> list:
        streams = self._streams()
        out = []
        for sid, name, spec, uri in streams:
            if stream_id not in (0, sid):
                continue
            flags, fps, w, h, bitrate, rot, hfov = self._stream_fields(name, spec)
            enc = (m.VIDEO_STREAM_ENCODING_H265 if self._encoding(name, spec) == 'h265'
                   else m.VIDEO_STREAM_ENCODING_H264)
            kind, target = self._stream_target(name, str(uri), enc == m.VIDEO_STREAM_ENCODING_H265)
            out.append(m.MAVLink_video_stream_information_message(
                sid, len(streams), kind, flags, fps, w, h, bitrate, rot, hfov, name.encode()[:32],
                target.encode()[:160], enc))
        return out

    def video_stream_status(self, stream_id: int = 0) -> list:
        out = []
        for sid, name, spec, _ in self._streams():
            if stream_id not in (0, sid):
                continue
            flags, fps, w, h, bitrate, rot, hfov = self._stream_fields(name, spec)
            out.append(m.MAVLink_video_stream_status_message(sid, flags, fps, w, h, bitrate, rot, hfov))
        return out
