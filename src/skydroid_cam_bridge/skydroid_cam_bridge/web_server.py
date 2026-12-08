"""The HTTP server of the web page serves its routes, static files, server-sent events and MJPEG streams."""

from __future__ import annotations

import http.server
import ipaddress
import json
import logging
import math
import os
import re
import shutil
import socket
import sys
import threading
import time
import urllib.parse
from collections.abc import Mapping
from pathlib import Path
from typing import Callable, Optional

from . import about
from . import media as media_mod
from .media import MediaError
from .web_api import (CALIBRATION_MAX_BYTES, BadRequest, Download, WebApi, WebConfig, get_path, import_files, jsonable,
                      params_block, record_select_of)

STATIC_DIR = Path(__file__).resolve().parent / 'static'
MAX_BODY_BYTES = 1 << 20
# A zip of presets or several files in one drop; each file is a few kB, the limit bounds the memory a request takes.
IMPORT_MAX_BODY_BYTES = 4 << 20
# A firmware image from the browser; the bound is the service's upload limit.
FIRMWARE_UPLOAD_TYPES = ('application/octet-stream', 'application/zip', 'application/x-zip-compressed')
SSE_RETRY_MS = 2000
MJPEG_BOUNDARY = 'skydroidframe'
REQUEST_TIMEOUT_S = 10.0
STREAM_WRITE_TIMEOUT_S = 5.0
STREAM_CLIENTS_MAX = 8
# Unsent bytes before a stream write waits: about one 4.6 kB status event, so a dead client blocks the next write.
STREAM_UNSENT_BYTES = 4096
# Unacknowledged sent bytes abort the connection after this: twice the write bound, so the blocked write ends first.
STREAM_ACK_TIMEOUT_MS = int(2 * STREAM_WRITE_TIMEOUT_S * 1000)
RUNG_HOLD_S = 3.0
# Each rung switch starts a decoder: a link that keeps stepping down waits longer on the lower rung.
RUNG_UP_HOLD_MAX_S = 30.0
RUNG_STEADY_S = 120.0
RUNG_SLOW_WRITES = 2
RUNG_FAST_WRITES = 10
JSON_TYPE = 'application/json'
# None of these is a CORS-safelisted type, so a cross-site page cannot send one without a preflight.
IMPORT_TYPES = (JSON_TYPE, 'application/yaml', 'application/x-yaml', 'text/yaml', 'text/x-yaml', 'application/zip',
                'application/x-zip-compressed', 'application/octet-stream')
FILENAME_HEADER = 'X-Filename'
# A camera_info YAML, raw or as JSON {name, text}; no text/plain, which a cross-site form may send.
CALIBRATION_TYPES = (JSON_TYPE, 'application/yaml', 'application/x-yaml', 'text/yaml', 'text/x-yaml',
                     'application/octet-stream')
CONTENT_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.json': 'application/json',
    '.svg': 'image/svg+xml',
    '.png': 'image/png',
    '.ico': 'image/x-icon',
    '.woff2': 'font/woff2',
    '.woff': 'font/woff',
    '.ttf': 'font/ttf',
    '.txt': 'text/plain; charset=utf-8',
}
PAGES = {'/': 'index.html', '/media': 'media.html', '/config': 'config.html', '/node': 'node.html'}

log = logging.getLogger('skydroid_cam_bridge.web')

# Method, path template, handler method name. <name> matches one path segment, <path> the rest of the path.
ROUTES = tuple(('GET', page, 'page') for page in PAGES) + (
    ('GET', '/static/<path>', 'static'),
    ('GET', '/api/status', 'api_status'),
    ('GET', '/api/events', 'api_events'),
    ('GET', '/api/config', 'api_get_config'),
    ('PUT', '/api/config', 'api_put_config'),
    ('GET', '/api/profiles', 'api_profiles'),
    ('GET', '/api/schema', 'api_schema'),
    ('GET', '/api/node', 'api_node'),
    ('PUT', '/api/node', 'api_put_node'),
    ('POST', '/api/config/reload', 'api_config_reload'),
    ('POST', '/api/discover', 'api_discover'),
    ('GET', '/api/cameras/<name>/settings', 'api_settings'),
    ('GET', '/api/cameras/<name>/calibration/<stream>', 'api_calibration'),
    ('POST', '/api/cameras/<name>/calibration/<stream>', 'api_calibration_upload'),
    ('DELETE', '/api/cameras/<name>/calibration/<stream>', 'api_calibration_remove'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/capture', 'api_calibration_capture'),
    ('DELETE', '/api/cameras/<name>/calibration/<stream>/capture', 'api_calibration_clear'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/solve', 'api_calibration_solve'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/calibrate', 'api_calibration_calibrate'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/commit', 'api_calibration_commit'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/mode', 'api_calibration_mode'),
    ('GET', '/api/cameras/<name>/calibration/<stream>/corners', 'api_calibration_corners'),
    ('GET', '/api/cameras/<name>/calibration/<stream>/file', 'api_calibration_file'),
    ('GET', '/api/cameras/<name>/calibration/<stream>/library', 'api_calibration_library'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/library', 'api_calibration_library_upload'),
    ('GET', '/api/cameras/<name>/calibration/<stream>/library/<entry>.yaml', 'api_calibration_library_download'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/library/<entry>/rename', 'api_calibration_library_rename'),
    ('POST', '/api/cameras/<name>/calibration/<stream>/library/<entry>/activate', 'api_calibration_library_activate'),
    ('DELETE', '/api/cameras/<name>/calibration/<stream>/library/<entry>', 'api_calibration_library_delete'),
    ('POST', '/api/cameras', 'api_camera_create'),
    ('DELETE', '/api/cameras/<name>', 'api_camera_delete'),
    ('POST', '/api/cameras/<name>/model', 'api_camera_model'),
    ('POST', '/api/cameras/<name>/reset', 'api_camera_reset'),
    ('POST', '/api/cameras/<name>/preset', 'api_camera_preset'),
    ('POST', '/api/cameras/<name>/follow', 'api_camera_follow'),
    ('POST', '/api/cameras/<name>/<action>', 'api_action'),
    ('GET', '/api/collisions', 'api_collisions'),
    ('GET', '/api/onboard', 'api_onboard_state'),
    ('POST', '/api/onboard/<step>', 'api_onboard'),
    ('GET', '/api/router', 'api_router'),
    ('GET', '/api/router/file', 'api_router_file'),
    ('PUT', '/api/router/file', 'api_router_save'),
    ('POST', '/api/router/restore', 'api_router_restore'),
    ('GET', '/api/mavlink', 'api_mavlink'),
    ('PUT', '/api/mavlink', 'api_mavlink_put'),
    ('GET', '/api/presets', 'api_presets'),
    ('POST', '/api/presets', 'api_preset_save'),
    ('GET', '/api/presets.zip', 'api_presets_zip'),
    ('POST', '/api/presets/import', 'api_preset_import'),
    ('GET', '/api/presets/<name>.yaml', 'api_preset_download'),
    ('DELETE', '/api/presets/<name>', 'api_preset_delete'),
    ('POST', '/api/cameras/<name>/presets/<preset>/load', 'api_preset_load'),
    ('GET', '/api/media', 'api_media_overview'),
    ('GET', '/api/media/<name>', 'api_media_list'),
    ('GET', '/api/media/<name>/access', 'api_media_access'),
    ('GET', '/api/media/<name>/thumbnail', 'api_media_thumbnail'),
    ('GET', '/api/media/<name>/download', 'api_media_download'),
    ('GET', '/api/media/<name>/zip', 'api_media_zip'),
    ('POST', '/api/media/<name>/rescan', 'api_media_rescan'),
    ('POST', '/api/media/<name>/fetch', 'api_media_fetch'),
    ('POST', '/api/media/<name>/delete', 'api_media_delete'),
    ('GET', '/api/firmware/<name>', 'api_firmware_status'),
    ('POST', '/api/firmware/<name>/check', 'api_firmware_check'),
    ('POST', '/api/firmware/<name>/flash', 'api_firmware_flash'),
    ('POST', '/api/firmware/<name>/upload', 'api_firmware_upload'),
    ('GET', '/api/firmware/<name>/progress', 'api_firmware_progress'),
    ('GET', '/api/services', 'api_services'),
    ('POST', '/api/services/<name>', 'api_service_set'),
    ('GET', '/api/network', 'api_network'),
    ('POST', '/api/network/<name>', 'api_network_set'),
    ('POST', '/api/web/apply', 'api_web_apply'),
    ('POST', '/api/web/restart', 'api_web_restart'),
    ('POST', '/api/apply', 'api_apply'),
    ('GET', '/stream/<name>/<stream>.mjpg', 'stream'),
    ('GET', '/definition/<profile>.xml', 'definition'),
)

# Routes answered by the WebApi method named here, called with the path parameters in template order.
API_REPLIES = {
    'api_status': 'status', 'api_get_config': 'get_config', 'api_profiles': 'profiles', 'api_schema': 'schema',
    'api_node': 'node_config', 'api_calibration': 'calibration_info', 'api_calibration_file': 'calibration_file',
    'api_calibration_library': 'calibration_library',
    'api_calibration_library_download': 'calibration_library_download', 'api_settings': 'settings',
    'api_collisions': 'collisions', 'api_onboard_state': 'onboard_state', 'api_router': 'router_status',
    'api_router_file': 'router_file', 'api_mavlink': 'mavlink_link', 'api_presets': 'presets_list',
    'api_preset_download': 'preset_download', 'api_firmware_status': 'firmware_status',
    'api_firmware_progress': 'firmware_progress', 'api_services': 'services', 'api_network': 'network',
}
# Routes answered by the WebApi method named here, called with the path parameters and the JSON body.
API_BODY_REPLIES = {
    'api_put_node': 'put_node_key', 'api_config_reload': 'config_reload',
    'api_calibration_remove': 'calibration_remove', 'api_calibration_capture': 'calibration_capture',
    'api_calibration_clear': 'calibration_clear', 'api_calibration_solve': 'calibration_solve',
    'api_calibration_commit': 'calibration_commit', 'api_calibration_mode': 'calibration_mode',
    'api_calibration_calibrate': 'calibration_calibrate',
    'api_calibration_library_rename': 'calibration_library_rename',
    'api_calibration_library_activate': 'calibration_library_activate',
    'api_calibration_library_delete': 'calibration_library_delete', 'api_camera_create': 'camera_create',
    'api_camera_delete': 'camera_delete', 'api_camera_model': 'camera_model', 'api_camera_reset': 'camera_reset',
    'api_camera_preset': 'camera_preset', 'api_camera_follow': 'camera_follow', 'api_onboard': 'onboard',
    'api_router_save': 'router_save', 'api_router_restore': 'router_restore', 'api_mavlink_put': 'put_mavlink_link',
    'api_preset_save': 'preset_save', 'api_firmware_flash': 'firmware_flash',
}


def _compile(template: str):
    parts = re.split(r'(<[a-z_]+>)', template)
    rx = ''
    for p in parts:
        if p.startswith('<') and p.endswith('>'):
            key = p[1:-1]
            rx += f'(?P<{key}>.+)' if key == 'path' else f'(?P<{key}>[^/]+?)'
        else:
            rx += re.escape(p)
    return re.compile('^' + rx + '$')


_COMPILED = [(m, _compile(t), h) for m, t, h in ROUTES]


def match_route(method: str, path: str):
    """(handler name, params) for a match, ('', None) for a known path with another method, None for no path."""
    other_method = False
    for m, rx, handler in _COMPILED:
        hit = rx.match(path)
        if hit is None:
            continue
        if m == method:
            return handler, {k: urllib.parse.unquote(v) for k, v in hit.groupdict().items()}
        other_method = True
    return ('', None) if other_method else None


def request_subject(path: str) -> str:
    """Subject a reply opens with: '<camera>.<action>' on a camera route, else the first word of the path."""
    parts = [urllib.parse.unquote(p) for p in path.split('/') if p]
    if parts[:1] == ['api']:
        parts = parts[1:]
    if len(parts) > 2 and parts[0] == 'cameras':
        return f'{parts[1]}.{parts[2]}'
    return parts[0] if parts else 'page'


def _host_name(host_header: str) -> str:
    """Host header without its port, lower case, IPv6 brackets removed."""
    host = host_header.strip().lower()
    if host.startswith('['):
        return host[1:host.find(']')] if ']' in host else host
    return host.rpartition(':')[0] if host.count(':') == 1 else host


def default_host_names() -> set:
    """Names the Host header may carry besides an IP literal: localhost and the names of this host."""
    names = {'localhost'}
    try:
        for n in (socket.gethostname(), socket.getfqdn()):
            if n:
                names.add(n.lower())
                names.add(n.lower().split('.')[0] + '.local')
    except OSError:
        pass
    return names


class _Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    server_version = 'skydroid_cam_bridge'

    def setup(self) -> None:
        # A client that stops sending would otherwise block its server thread indefinitely.
        self.timeout = REQUEST_TIMEOUT_S
        super().setup()

    def log_message(self, fmt, *args):
        pass

    def do_GET(self):  # noqa: N802
        self._dispatch('GET')

    def do_HEAD(self):  # noqa: N802
        self._dispatch('HEAD')

    def do_PUT(self):  # noqa: N802
        self._dispatch('PUT')

    def do_POST(self):  # noqa: N802
        self._dispatch('POST')

    def do_DELETE(self):  # noqa: N802
        self._dispatch('DELETE')

    @property
    def web(self) -> 'WebServer':
        return self.server.web

    def end_headers(self) -> None:
        self.headers_sent = True
        super().end_headers()

    def _has_body(self) -> bool:
        if self.headers.get('Transfer-Encoding'):
            return True
        return (self.headers.get('Content-Length') or '0').strip() != '0'

    def _dispatch(self, method: str) -> None:
        self.headers_sent = False
        self.stream_since = None
        self.body_read = False
        self.head_only = method == 'HEAD'
        path = '?'
        try:
            url = urllib.parse.urlsplit(self.path)
            self.query = urllib.parse.parse_qs(url.query)
            self.raw_query = url.query
            path = self.url_path = url.path
            refusal = self._origin_refusal()
            if refusal is not None:
                self._json(403, {'ok': False, 'message': refusal})
                return
            found = match_route('GET' if self.head_only else method, path)
            if found is None:
                self._json(404, {'ok': False, 'message': f'{path}  not found'})
                return
            handler, params = found
            if params is None:
                self._json(405, {'ok': False, 'message': f'{method} {path}  method not allowed'})
            elif handler in API_REPLIES:
                self._reply(getattr(self.web.api, API_REPLIES[handler])(*params.values()))
            elif handler in API_BODY_REPLIES:
                fn = getattr(self.web.api, API_BODY_REPLIES[handler])
                self._with_body(lambda body: fn(*params.values(), body))
            else:
                getattr(self, 'h_' + handler)(**params)
        except (BrokenPipeError, ConnectionResetError, TimeoutError) as e:
            self.close_connection = True
            # A stream write past its bound is the one journal line that dates a lost client.
            if self.stream_since is not None and isinstance(e, TimeoutError):
                log.info(f'{path}  {self._remote()} write timeout after {time.monotonic() - self.stream_since:.0f} s')
        except Exception as e:
            log.error(f'{method} {path}  {type(e).__name__}: {e}')
            if self.headers_sent:
                self.close_connection = True
                return
            try:
                self._json(500, {'ok': False, 'message': f'{request_subject(path)}  failed. Check the bridge log.'})
            except OSError:
                self.close_connection = True
        finally:
            # Unread body bytes on a kept-alive connection would be parsed as the next request.
            if not self.body_read and self._has_body():
                self.close_connection = True

    def _origin_refusal(self) -> Optional[str]:
        host = self.headers.get('Host')
        if host:
            name = _host_name(host)
            try:
                ipaddress.ip_address(name)
            except ValueError:
                if name not in self.server.host_names:
                    return f'Host {host}  refused - not a name of this host. Open the page by IP address.'
        origin = self.headers.get('Origin')
        if origin is not None:
            netloc = urllib.parse.urlsplit(origin).netloc.lower()
            if not host or netloc != host.strip().lower():
                return f'Origin {origin}  refused - differs from Host {host}. Open the page from its own address.'
        return None

    def _send(self, status: int, body: bytes, content_type: str, extra: Optional[dict] = None) -> None:
        self._send_body(status, {'Content-Type': content_type, 'Content-Length': str(len(body)), **(extra or {})},
                        (body,))

    def _send_body(self, status: int, headers: dict, body) -> None:
        """Status and headers, then the chunks of body unless HEAD; body is closed either way."""
        try:
            self.send_response(status)
            for k, v in headers.items():
                self.send_header(k, v)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            if not self.head_only:
                for chunk in body:
                    self.wfile.write(chunk)
        finally:
            close = getattr(body, 'close', None)
            if callable(close):
                close()

    def _json(self, status: int, body) -> None:
        data = json.dumps(jsonable(body), allow_nan=False).encode('utf-8')
        self._send(status, data, 'application/json')

    def _reply(self, result) -> None:
        status, body = result
        if isinstance(body, Download):
            disposition = f'attachment; filename="{body.filename}"'
            self._send(status, body.data, body.content_type, {'Content-Disposition': disposition})
            return
        self._json(status, body)

    def _raw_body(self, limit: int, types: tuple) -> tuple:
        """(media type, bytes) of the request body, refused past limit or with a type outside types."""
        length = self.headers.get('Content-Length')
        if self.headers.get('Transfer-Encoding', '').lower() == 'chunked':
            raise _BadBody(411, 'body  chunked encoding unsupported. Send Content-Length.')
        try:
            n = int(length or 0)
        except ValueError:
            raise _BadBody(400, f'body  Content-Length {length!r} invalid') from None
        if n < 0:
            raise _BadBody(400, f'body  Content-Length {length!r} invalid')
        if n > limit:
            raise _BadBody(413, f'body  {n} bytes, limit {limit}')
        # A browser sends a cross-site POST without a preflight only as text/plain or a form type.
        ctype = (self.headers.get('Content-Type') or '').split(';')[0].strip().lower()
        if n > 0 and ctype not in types:
            raise _BadBody(415, f'body  Content-Type {ctype or "missing"}, expected {", ".join(types)}')
        raw = self.rfile.read(n) if n > 0 else b''
        self.body_read = True
        return ctype, raw

    @staticmethod
    def _parse_json(raw: bytes):
        if not raw.strip():
            return None
        try:
            return json.loads(raw.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError, RecursionError) as e:
            raise _BadBody(400, f'body  not JSON: {e}') from None

    def _body(self):
        _, raw = self._raw_body(MAX_BODY_BYTES, (JSON_TYPE,))
        return self._parse_json(raw)

    def _with_body(self, fn: Callable) -> Optional[tuple]:
        """Replies with fn(body) of the JSON body and returns it; None once a refused body is answered."""
        try:
            body = self._body()
        except _BadBody as e:
            self._json(e.status, {'ok': False, 'message': e.message})
            return None
        result = fn(body)
        self._reply(result)
        return result

    def _file(self, path: Path) -> None:
        ctype = CONTENT_TYPES.get(path.suffix.lower(), 'application/octet-stream')
        self._send(200, path.read_bytes(), ctype)

    def h_page(self) -> None:
        target = self.web.static_dir / PAGES[self.url_path]
        if not target.is_file():
            self._json(404, {'ok': False, 'message': f'{self.url_path}  {target.name} missing. Run ./install.sh.'})
            return
        self._file(target)

    def h_static(self, path: str) -> None:
        root = self.web.static_dir.resolve()
        try:
            target = (root / path).resolve()
            target.relative_to(root)
        except (ValueError, OSError):
            target = None
        if target is None or not target.is_file():
            self._json(404, {'ok': False, 'message': f'/static/{path}  not found'})
            return
        if target == root / 'about.html':
            self._send(200, about.page(target.read_text(encoding='utf-8')).encode('utf-8'), CONTENT_TYPES['.html'])
            return
        self._file(target)

    def _period(self, key: str, rate) -> Optional[float]:
        """1 / rate, or None after answering 500 when the rate is not a positive number."""
        try:
            hz = float(rate)
        except (TypeError, ValueError):
            hz = float('nan')
        if math.isfinite(hz) and hz > 0:
            return 1.0 / hz
        self._json(500, {'ok': False, 'message': f'web.{key}  {rate!r}, expected > 0'})
        return None

    def _stream_slot(self) -> bool:
        """Takes a stream client slot, or answers 503 when every slot is taken."""
        if self.server.stream_slots.acquire(blocking=False):
            return True
        self._json(503, {'ok': False, 'message': f'streams  {STREAM_CLIENTS_MAX} clients open, limit '
                                                 f'{STREAM_CLIENTS_MAX}. Close a page or stream.'})
        return False

    def _start_stream(self, content_type: str) -> None:
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        # A stalled client blocks the write at the unsent bound; the write timeout ends it, the ack timeout the link.
        self.connection.settimeout(STREAM_WRITE_TIMEOUT_S)
        for option, value in (('TCP_NOTSENT_LOWAT', STREAM_UNSENT_BYTES), ('TCP_USER_TIMEOUT', STREAM_ACK_TIMEOUT_MS)):
            number = getattr(socket, option, None)
            if number is not None:
                try:
                    self.connection.setsockopt(socket.IPPROTO_TCP, number, value)
                except OSError:
                    pass
        self.stream_since = time.monotonic()

    def h_api_events(self) -> None:
        period = self._period('sse_hz', self.web.config.sse_hz)
        if period is None:
            return
        if self.head_only:
            self._start_stream('text/event-stream')
            return
        if not self._stream_slot():
            return
        try:
            self._start_stream('text/event-stream')
            self.wfile.write(f'retry: {SSE_RETRY_MS}\n\n'.encode())
            # A camera list change after this client connected follows the next status as a cfg event.
            seen, _ = self.web.api.fleet_events(-1)
            self.web.api.watch_fleet()
            next_t = time.monotonic()
            while not self.web.stopping.is_set():
                _, body = self.web.api.status()
                data = json.dumps(jsonable(body), allow_nan=False, separators=(',', ':'))
                self.wfile.write(f'event: status\ndata: {data}\n\n'.encode('utf-8'))
                seen, changes = self.web.api.fleet_events(seen)
                for change in changes:
                    data = json.dumps(jsonable(change), allow_nan=False, separators=(',', ':'))
                    self.wfile.write(f'event: cfg\ndata: {data}\n\n'.encode('utf-8'))
                self.wfile.flush()
                next_t += period
                delay = next_t - time.monotonic()
                if delay < 0:
                    next_t = time.monotonic()
                    delay = 0
                if self.web.stopping.wait(delay):
                    break
        finally:
            self.server.stream_slots.release()

    def h_api_put_config(self) -> None:
        only = any(self.query.get(k, ['0'])[0] in ('1', 'true') for k in ('validate', 'dry_run'))
        self._with_body(lambda body: self.web.api.put_config(body, validate_only=only))

    def _calibration_body(self, name: str, stream: str) -> Optional[tuple]:
        """(YAML bytes, file name) of a calibration upload body, or None once its refusal has been sent."""
        shown = Path(urllib.parse.unquote(self.headers.get(FILENAME_HEADER) or '')).name or 'file'
        try:
            # JSON escapes every newline, so the JSON form of the largest file needs twice the room.
            ctype, raw = self._raw_body(2 * CALIBRATION_MAX_BYTES, CALIBRATION_TYPES)
            if ctype == JSON_TYPE:
                shown, raw = self._calibration_json(raw, shown)
            if len(raw) > CALIBRATION_MAX_BYTES:
                raise _BadBody(413, f'body  {len(raw)} bytes, limit {CALIBRATION_MAX_BYTES}')
        except _BadBody as e:
            self._json(e.status, {'ok': False, 'message': f'{name}.video.streams.{stream}.calibration  {shown} '
                                                          f'refused - {e.message}'})
            return None
        if not raw.strip():
            self._json(400, {'ok': False, 'message': f'{name}.video.streams.{stream}.calibration  {shown} is empty. '
                                                     'Drop the camera_calibration YAML file.'})
            return None
        return raw, shown

    def h_api_calibration_upload(self, name: str, stream: str) -> None:
        got = self._calibration_body(name, stream)
        if got is not None:
            self._reply(self.web.api.calibration_upload(name, stream, *got))

    def _calibration_json(self, raw: bytes, shown: str) -> tuple:
        """(name, YAML bytes) of a JSON calibration body {name, text}; the name as sent, else shown."""
        body = self._parse_json(raw)
        if not isinstance(body, dict) or not isinstance(body.get('text'), str):
            raise _BadBody(400, 'body  text missing. Send {name, text} with the file contents as text.')
        name = body.get('name')
        return (name if isinstance(name, str) and name.strip() else shown), body['text'].encode('utf-8')

    def h_api_calibration_corners(self, name: str, stream: str) -> None:
        self._reply(self.web.api.calibration_corners(name, stream, self.query.get('after', [None])[0]))

    def h_api_calibration_library_upload(self, name: str, stream: str) -> None:
        got = self._calibration_body(name, stream)
        if got is not None:
            self._reply(self.web.api.calibration_library_upload(name, stream, *got))

    def h_api_discover(self) -> None:
        self._with_body(lambda body: self.web.api.discover(body if isinstance(body, dict) else {}))

    def h_api_action(self, name: str, action: str) -> None:
        self._with_body(lambda body: self.web.api.action(name, action, {} if body is None else body))

    def h_api_presets_zip(self) -> None:
        # Split before decoding: a name may contain a comma, which the page sends as %2C.
        names = []
        for pair in self.raw_query.split('&'):
            key, _, value = pair.partition('=')
            if urllib.parse.unquote_plus(key) == 'names':
                names += [n for n in (urllib.parse.unquote_plus(v) for v in value.split(',')) if n.strip()]
        self._reply(self.web.api.presets_zip(names or None))

    def h_api_preset_import(self) -> None:
        try:
            ctype, raw = self._raw_body(IMPORT_MAX_BODY_BYTES, IMPORT_TYPES)
            body = self._parse_json(raw) if ctype == JSON_TYPE else None
        except _BadBody as e:
            self._json(e.status, {'ok': False, 'message': e.message, 'results': []})
            return
        if not raw.strip():
            self._json(400, {'ok': False, 'message': 'import  body empty. Post a .yaml, .json or .zip file.',
                             'results': []})
            return
        filename = urllib.parse.unquote(self.headers.get(FILENAME_HEADER) or '')
        try:
            files = import_files(ctype, raw, filename, body)
        except BadRequest as e:
            self._json(400, {'ok': False, 'message': f'import  {e}', 'results': []})
            return
        self._reply(self.web.api.preset_import(files))

    def h_api_preset_delete(self, name: str) -> None:
        confirm = self.query.get('confirm', [''])[0] in ('1', 'true')

        def run(body):
            body = body if isinstance(body, dict) else {}
            return self.web.api.preset_delete(name, dict(body, confirm=True) if confirm else body)
        self._with_body(run)

    def h_api_preset_load(self, name: str, preset: str) -> None:
        self._with_body(lambda body: self.web.api.preset_load(name, preset, {} if body is None else body))

    # Media routes take a camera folder name; a file is named by the query parameter name, never by the path.

    def _media(self, fn: Callable) -> None:
        """Runs fn and answers a MediaError with its own HTTP status and message."""
        try:
            fn()
        except MediaError as e:
            if self.headers_sent:
                raise
            self._json(e.status, {'ok': False, 'message': e.message})

    def _media_source(self) -> Optional[str]:
        return _check_media_source(self.query.get('source', [''])[0])

    def _media_name(self) -> str:
        name = self.query.get('name', [''])[0]
        if not name:
            raise MediaError(400, 'media  refused - name missing. Select a file from the list.')
        return name

    def _media_body(self, fn: Callable) -> None:
        def run(body):
            if body is None:
                body = {}
            if not isinstance(body, dict):
                raise MediaError(400, 'media  refused - body is not a JSON object. Send {"names": [...]}.')
            return fn(body)
        self._with_body(run)

    def h_api_media_overview(self) -> None:
        self._media(lambda: self._json(200, media_hub(self.web).overview()))

    def h_api_media_list(self, name: str) -> None:
        def run():
            source = self._media_source() or media_mod.SOURCE_HOST
            sort = self.query.get('sort', ['newest'])[0] or 'newest'
            type_ = self.query.get('type', [''])[0] or None
            hub = media_hub(self.web)
            idx = hub.index(name, card=source == media_mod.SOURCE_CAMERA)
            if source == media_mod.SOURCE_CAMERA:
                hub.require_card(idx)
            idx.rescan(source)
            rows = idx.list(sort, type_, source)
            status = idx.status()
            if source == media_mod.SOURCE_CAMERA and status.get('camera_source') != 'available':
                raise MediaError(502, f'media {name}  {status.get("camera_source")}')
            self._json(200, {'ok': True, 'folder': name, 'camera': idx.camera, 'source': source, 'sort': sort,
                             'type': type_ or '', 'items': rows, 'status': status})
        self._media(run)

    def h_api_media_access(self, name: str) -> None:
        self._media(lambda: self._json(200, media_hub(self.web).access(name)))

    def h_api_media_thumbnail(self, name: str) -> None:
        def run():
            source = self._media_source()
            idx = media_hub(self.web).index(name, card=source == media_mod.SOURCE_CAMERA)
            thumb = idx.thumbnail(self._media_name(), source)
            self._send(200, Path(thumb).read_bytes(), 'image/jpeg')
        self._media(run)

    def h_api_media_download(self, name: str) -> None:
        def run():
            source = self._media_source()
            inline = self.query.get('inline', ['0'])[0] in ('1', 'true')
            idx = media_hub(self.web).index(name, card=source == media_mod.SOURCE_CAMERA)
            status, headers, body = idx.serve(self._media_name(), self.headers.get('Range'), download=not inline,
                                              if_range=self.headers.get('If-Range'), source=source)
            self._send_body(status, headers, body)
        self._media(run)

    def h_api_media_zip(self, name: str) -> None:
        def run():
            source = self._media_source()
            names = [n for n in self.query.get('name', []) if n]
            idx = media_hub(self.web).index(name, card=source == media_mod.SOURCE_CAMERA)
            with idx.zip(names, source) as stream:
                self._send_body(200, stream.headers(), stream)
        self._media(run)

    def h_api_media_rescan(self, name: str) -> None:
        def run(body):
            source = _check_media_source(body.get('source')) or media_mod.SOURCE_HOST
            idx = media_hub(self.web).index(name, card=source == media_mod.SOURCE_CAMERA)
            count = idx.rescan(source)
            status = idx.status()
            reply = {'ok': True, 'count': count, 'status': status}
            if source == media_mod.SOURCE_CAMERA and status.get('camera_source') != 'available':
                return 502, dict(reply, ok=False, message=f'media {name}  {status.get("camera_source")}')
            return 200, reply
        self._media(lambda: self._media_body(run))

    def h_api_media_fetch(self, name: str) -> None:
        self._media(lambda: self._media_body(
            lambda body: _batch_reply(media_hub(self.web).index(name, card=True).fetch(body.get('names')))))

    def h_api_media_delete(self, name: str) -> None:
        def run(body):
            if body.get('confirm') is not True:
                raise MediaError(409, 'media delete  refused - confirm is false. Send confirm: true.')
            source = _check_media_source(body.get('source'))
            hub = media_hub(self.web)
            idx = hub.index(name, card=source == media_mod.SOURCE_CAMERA)
            return _batch_reply(idx.delete(body.get('names'), source, busy=hub.writing_files(idx.camera)))
        self._media(lambda: self._media_body(run))

    def h_api_firmware_check(self, name: str) -> None:
        self._with_body(lambda body: self.web.api.firmware_check(name))

    def _remote(self) -> str:
        return self.client_address[0] if self.client_address else ''

    def h_api_service_set(self, name: str) -> None:
        self._with_body(lambda body: self.web.api.service_set(name, body, remote=self._remote()))

    def h_api_network_set(self, name: str) -> None:
        self._with_body(lambda body: self.web.api.network_set(name, body, remote=self._remote()))

    def h_api_web_apply(self) -> None:
        self._with_body(lambda body: self.web.api.web_apply(body, remote=self._remote()))

    def h_api_apply(self) -> None:
        page = urllib.parse.urlsplit(self.headers.get('Referer') or '').path
        result = self._with_body(lambda body: self.web.api.apply(body, remote=self._remote(),
                                                                 host=self.headers.get('Host') or '', page=page))
        restart = getattr(self.web, 'restart', None)
        # The reply is sent first; the page reloads once the new page process listens.
        if result is not None and isinstance(result[1], Mapping) and result[1].get('reload_after_s') \
                and callable(restart):
            threading.Timer(0.5, restart).start()

    def h_api_web_restart(self) -> None:
        restart = getattr(self.web, 'restart', None)
        if not callable(restart):
            self._json(501, {'ok': False, 'message': 'web page restart  not served. Restart skydroid_webui.service.'})
            return
        self._json(200, {'ok': True})
        # The reply is sent first; the next request starts a new page process.
        threading.Timer(0.5, restart).start()

    def h_api_firmware_upload(self, name: str) -> None:
        from .firmware_ports import UPLOAD_MAX_BYTES, UPLOAD_SUFFIXES
        filename = urllib.parse.unquote(self.headers.get(FILENAME_HEADER) or '')
        shown = Path(filename).name or 'file'
        # The name is checked before the body is read, so a wrong file costs no read and no temp file.
        if Path(shown).suffix.lower() not in UPLOAD_SUFFIXES:
            self._json(400, {'ok': False, 'message': f'upload refused - {shown} is not a .zip, .pkg or .bin image. '
                                                     'Choose a firmware file.'})
            return
        try:
            _, raw = self._raw_body(UPLOAD_MAX_BYTES, FIRMWARE_UPLOAD_TYPES)
        except _BadBody as e:
            self._json(e.status, {'ok': False, 'message': self._upload_refusal(e, shown, UPLOAD_MAX_BYTES)})
            return
        if not raw:
            self._json(400, {'ok': False,
                             'message': f'upload refused - {shown} is empty. Choose a firmware file.'})
            return
        self._reply(self.web.api.firmware_upload(name, raw, filename))

    def _upload_refusal(self, e: '_BadBody', shown: str, limit: int) -> str:
        """The refusal of a firmware upload body as 'upload refused - <condition>. <Way out>.'"""
        if e.status == 411:
            return 'upload refused - chunked encoding unsupported. Send the file with a Content-Length.'
        if e.status == 413:
            size = int(self.headers.get('Content-Length'))
            return (f'upload refused - {shown} is {size / (1 << 20):.1f} MB, limit {limit / (1 << 20):.1f} MB. '
                    'Choose a firmware file.')
        if e.status == 415:
            ctype = (self.headers.get('Content-Type') or '').split(';')[0].strip() or 'missing'
            return f'upload refused - Content-Type {ctype}. Send the file as {FIRMWARE_UPLOAD_TYPES[0]}.'
        return (f'upload refused - Content-Length {self.headers.get("Content-Length")!r} invalid. '
                'Upload the file again.')

    def h_stream(self, name: str, stream: str) -> None:
        cfg = self.web.config
        period = self._period('mjpeg_fps', cfg.mjpeg_fps)
        if period is None:
            return
        # The slot comes first: a client past the limit starts no decoder.
        if not self.head_only and not self._stream_slot():
            return
        control = RungControl(self.web.api.preview_rungs(), period, time.monotonic())
        served = control.rung
        it = switch = None
        try:
            refusal, frames = self.web.api.frames(name, stream, served)
            if frames is None:
                self._json(404, refusal)
                return
            it = iter(frames)
            self._start_stream(f'multipart/x-mixed-replace; boundary={MJPEG_BOUNDARY}')
            if self.head_only:
                return
            # A browser shows a part once the next part's headers arrive: each frame write ends with them.
            next_part = f'--{MJPEG_BOUNDARY}\r\nContent-Type: image/jpeg\r\n\r\n'.encode()
            self.wfile.write(next_part)
            self.wfile.flush()
            next_t = time.monotonic()
            while not self.web.stopping.is_set():
                delay = next_t - time.monotonic()
                if delay > 0 and self.web.stopping.wait(delay):
                    break
                next_t = max(next_t + period, time.monotonic())
                if switch is not None and switch.done.is_set():
                    if switch.result[1] is not None:
                        _close(it)
                        it, served = iter(switch.result[1]), switch.rung
                        log.info(f'preview  {name}/{stream}  {self.client_address[0]} {served}')
                    control.move(served, time.monotonic())
                    switch = None
                try:
                    frame = next(it)
                except StopIteration:
                    break
                jpeg = encode_jpeg(frame, cfg.mjpeg_quality)
                if jpeg is None:
                    continue
                start = time.monotonic()
                self.wfile.write(jpeg + b'\r\n' + next_part)
                self.wfile.flush()
                end = time.monotonic()
                if switch is None and control.wrote(end - start, end) != served:
                    switch = _RungSwitch(self.web.api, name, stream, control.rung)
        finally:
            if not self.head_only:
                self.server.stream_slots.release()
            if switch is not None:
                switch.drop()
            _close(it)

    def h_definition(self, profile: str) -> None:
        body = self.web.api.definition(profile)
        if body is None:
            self._json(404, {'ok': False, 'message': f'definition {profile}  profile not found'})
            return
        self._send(200, body, 'application/xml')


class _BadBody(Exception):
    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status = status
        self.message = message


def _check_media_source(source) -> Optional[str]:
    """host, camera, or None for both; a missing or empty source is None."""
    if source in (None, ''):
        return None
    if source not in (media_mod.SOURCE_HOST, media_mod.SOURCE_CAMERA):
        raise MediaError(400, f'media  refused - source {source!r} unknown. Use host or camera.')
    return source


def _batch_reply(result: dict) -> tuple:
    """200 when every file succeeded, else 409 with the first failure and its way out in the message."""
    if result.get('ok'):
        return 200, result
    failed = result.get('failed') or []
    if failed:
        first = failed[0]
        result = dict(result, message=f'{result.get("message")}. {first.get("name")}  {first.get("message")}')
    return 409, result


# The media and camera folders as the core serves them, cached this long: one read serves a whole thumbnail grid.
MEDIA_LAYOUT_TTL_S = 2.0
_HUB_LOCK = threading.Lock()


def _state(h) -> dict:
    try:
        state = getattr(getattr(h, 'camera', None), 'state', None)
    except Exception:
        return {}
    return state if isinstance(state, Mapping) else {}


def _folder_counts(folder: Path) -> dict:
    """{pictures, videos, bytes} of the pictures and videos folders of one camera folder."""
    out = {'pictures': 0, 'videos': 0, 'bytes': 0}
    for type_ in media_mod.TYPES:
        try:
            entries = list(os.scandir(folder / type_))
        except OSError:
            continue
        for e in entries:
            if e.name.startswith('.') or media_mod.kind_of(e.name) is None:
                continue
            try:
                if not e.is_file(follow_symlinks=False):
                    continue
                out['bytes'] += e.stat(follow_symlinks=False).st_size
            except OSError:
                continue
            out[type_] += 1
    return out


class MediaHub:
    """One media.MediaIndex per camera folder of the media folder, over the folder and camera map the core serves."""

    def __init__(self, context):
        self.context = context
        self._lock = threading.Lock()
        self._indexes: dict = {}
        self._layout = (None, -math.inf)

    def cameras(self) -> dict:
        cams = self.context.cameras
        return dict(cams) if isinstance(cams, Mapping) else {}

    @staticmethod
    def workspace() -> Path:
        from .video_manager import find_workspace_root
        return Path(find_workspace_root())

    def _served(self) -> dict:
        """The core's node media fact: {folder, value, free_mb, used_mb, max_mb, folders}; {} before it serves one."""
        for name in ('media_folder', 'node_facts'):
            fn = getattr(self.context, name, None)
            if not callable(fn):
                continue
            try:
                got = fn()
            except Exception as e:
                log.warning(f'media  {name} read failed: {e}')
                continue
            if name == 'node_facts' and isinstance(got, Mapping):
                got = got.get('media')
            if isinstance(got, Mapping) and got.get('folder'):
                return dict(got)
        return {}

    def _fleet_node(self) -> dict:
        """The node file of the bridge with the camera list of its fleet view; {} when neither reads."""
        try:
            params = params_block(self.context.load_config()) or {}
        except Exception as e:
            log.warning(f'media  node file read failed: {e}. Using the media folder {media_mod.MEDIA_FOLDER_DEFAULT}.')
            return {}
        fn = getattr(self.context, 'node_doc', None)
        try:
            got = fn() if callable(fn) else None
        except Exception:
            got = None
        node = got.get('node', got) if isinstance(got, Mapping) else None
        return dict(node, cameras=params.get('cameras')) if isinstance(node, Mapping) else params

    def layout(self) -> dict:
        """{folder: Path, value, free_mb, used_mb, max_mb, folders: {camera: folder}}, cached for MEDIA_LAYOUT_TTL_S."""
        cached, at = self._layout
        if cached is not None and time.monotonic() - at < MEDIA_LAYOUT_TTL_S:
            return cached
        served = self._served()
        cams = self.cameras()
        node = None
        value = served.get('value')
        folder = served.get('folder')
        if not folder:
            node = self._fleet_node()
            value = get_path(node, 'recording.folder', None) or media_mod.MEDIA_FOLDER_DEFAULT
            folder = media_mod.media_root(value, self.workspace())
        folders = {str(k): str(v) for k, v in (served.get('folders') or {}).items() if v}
        missing = [n for n in cams if n not in folders]
        if missing:
            if node is None:
                node = self._fleet_node()
            # A bridge without a camera list runs every camera as listed.
            raw = node.get('cameras')
            listed = [str(n) for n in raw] if isinstance(raw, (list, tuple)) else list(cams)
            unlisted = [(n, self.model(cams[n]),
                         _state(cams[n]).get('ip') or getattr(getattr(cams[n], 'camera', None), 'ip', ''))
                        for n in cams if n not in listed]
            mapped = media_mod.camera_folders([n for n in cams if n in listed], unlisted)
            for n in missing:
                folders[n] = str(_state(cams[n]).get('media_folder') or mapped.get(n) or n)
        if served.get('max_mb') is None and node is None:
            node = self._fleet_node()
        layout = {'folder': Path(str(folder)), 'value': value, 'free_mb': served.get('free_mb'),
                  'used_mb': served.get('used_mb'),
                  'max_mb': served.get('max_mb') if served.get('max_mb') is not None
                  else get_path(node or {}, 'recording.max_mb', 0),
                  'folders': folders}
        self._layout = (layout, time.monotonic())
        return layout

    def camera_of(self, folder: str) -> str:
        """The running camera that saves to folder, '' when none does."""
        folders = self.layout()['folders']
        cams = self.cameras()
        for name, f in folders.items():
            if name in cams and f.lower() == str(folder).lower():
                return name
        return ''

    @staticmethod
    def model(h) -> str:
        """The profile model string (C12, C01), which the card texts name."""
        profile = getattr(h, 'profile', None)
        name = (getattr(profile, 'model', None) or getattr(profile, 'name', None)
                or get_path(getattr(h, 'cfg', None) or {}, 'model', None))
        return str(name or '')

    @staticmethod
    def has_card(h) -> bool:
        profile = getattr(h, 'profile', None)
        return 'card' in record_select_of(profile) and media_mod.names_card_server(profile)

    def handle(self, folder: str, card: bool = False):
        """(camera, handle) saving to folder, ('', None) for a folder without one; card refuses that and a model
        without a card."""
        camera = self.camera_of(folder)
        h = self.cameras().get(camera) if camera else None
        if card:
            if h is None:
                raise MediaError(404, f'media {folder}  no camera. Rescan.')
            if not self.has_card(h):
                raise MediaError(501, '')
        return camera, h

    @staticmethod
    def cache_mb(h):
        """The thumbnail cache cap of the camera's file, MB; the package default where the file sets none."""
        value = get_path(getattr(h, 'cfg', None) or {}, 'media.cache_mb', None)
        return media_mod.DEFAULT_CACHE_MB if value is None else value

    def index(self, folder: str, card: bool = False):
        camera, h = self.handle(folder, card)
        if not camera:
            raise MediaError(404, f'media {folder}  no camera. Rescan.')
        lay = self.layout()
        folder = lay['folders'].get(camera, folder)
        root = lay['folder']
        model = self.model(h)
        cache_mb = self.cache_mb(h)
        key = (str(root), camera, model, cache_mb)
        with self._lock:
            hit = self._indexes.get(folder)
            if hit is not None and hit[0] == key:
                return hit[1]
            source = None
            source_of = getattr(self.context, 'media_source', None)
            if camera and callable(source_of):
                source = source_of(camera)
            idx = media_mod.MediaIndex(root, folder, camera=camera, camera_source=source, model=model,
                                       cache_root=self.workspace() / media_mod.THUMBNAILS, cache_mb=cache_mb)
            self._indexes[folder] = (key, idx)
            return idx

    @staticmethod
    def require_card(idx) -> None:
        src = idx.camera_source
        if not src.available():
            raise MediaError(501, src.reason())

    def writing_files(self, camera: str) -> list:
        """The System storage files a running recording of camera still writes."""
        h = self.cameras().get(camera) if camera else None
        state = _state(h) if h is not None else {}
        rt = state.get('recording_targets') or {}
        if not isinstance(rt, Mapping) or rt.get('host') != 'on':
            return []
        files = rt.get('host_files') or ([rt.get('host_file')] if rt.get('host_file') else [])
        return [str(f) for f in files if f]

    def access(self, folder: str) -> dict:
        camera, h = self.handle(folder, card=True)
        src = self.index(folder, card=True).camera_source
        reply = {'ok': True, 'folder': folder, 'camera': camera}
        value = None
        ask = getattr(self.context, 'media_access', None)
        if callable(ask):
            got = ask(camera)
            if isinstance(got, Mapping):
                reply.update(got)
                value = got.get('card_access')
            else:
                value = got
        if value in (None, ''):
            value = _state(h).get('card_access')
        if value in (None, ''):
            value = (getattr(src, 'backend', '') or 'unknown') if src.available() else 'none'
        reply['card_access'] = value
        reply['folder'] = folder
        reply.setdefault('can_delete', bool(getattr(src, 'can_delete', False)))
        if value == 'none':
            reply.setdefault('reason', src.reason())
        return reply

    def _group(self, root: Path, folder: str, camera: str, h) -> dict:
        state = _state(h)
        rt = state.get('recording_targets') or {}
        group = {'folder': folder, 'camera': camera, 'model': self.model(h),
                 'profile': str(get_path(getattr(h, 'cfg', None) or {}, 'profile', '') or ''),
                 'connected': bool(state.get('connected')),
                 'card': self.has_card(h), 'writing': bool(isinstance(rt, Mapping) and rt.get('host') == 'on'),
                 'cache_mb': self.cache_mb(h)}
        group.update(_folder_counts(root / folder))
        return group

    def overview(self) -> dict:
        """The media folder and one group per configured camera, in name order; other folders are not listed."""
        lay = self.layout()
        root = lay['folder']
        groups, seen = [], set()
        for name, h in self.cameras().items():
            folder = lay['folders'].get(name, name)
            if folder.lower() in seen:
                continue
            seen.add(folder.lower())
            groups.append(self._group(root, folder, name, h))
        used_mb = lay['used_mb']
        if used_mb is None:
            try:
                names = [d.name for d in os.scandir(root) if d.is_dir(follow_symlinks=False)]
            except OSError:
                names = []
            counted = {g['folder']: g['bytes'] for g in groups}
            used = sum(counted[n] if n in counted else _folder_counts(root / n)['bytes'] for n in names)
            used_mb = round(used / (1 << 20), 1)
        free_mb = lay['free_mb']
        if free_mb is None:
            probe = root
            while not probe.exists() and probe != probe.parent:
                probe = probe.parent
            try:
                free_mb = round(shutil.disk_usage(probe).free / (1 << 20), 1)
            except OSError:
                free_mb = None
        return {'ok': True, 'folder': str(root), 'value': lay['value'], 'free_mb': free_mb, 'used_mb': used_mb,
                'max_mb': lay['max_mb'], 'groups': groups}


def media_hub(web) -> MediaHub:
    """The MediaHub of a WebServer, made on first use."""
    hub = getattr(web, '_media_hub', None)
    if hub is None:
        with _HUB_LOCK:
            hub = getattr(web, '_media_hub', None)
            if hub is None:
                hub = web._media_hub = MediaHub(web.api.context)
    return hub


def encode_jpeg(frame, quality: int) -> Optional[bytes]:
    """JPEG bytes pass through; an image array is encoded at quality; None and failures yield None."""
    if frame is None:
        return None
    if isinstance(frame, (bytes, bytearray, memoryview)):
        return bytes(frame)
    try:
        import cv2
        ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    except Exception as e:
        log.warning(f'mjpeg  encode failed: {e}')
        return None
    return buf.tobytes() if ok else None


def _close(frames) -> None:
    close = getattr(frames, 'close', None)
    if callable(close):
        close()


class RungControl:
    """The preview rung of one MJPEG client from the duration of each frame write against the frame period.

    The client starts on the lowest rung. RUNG_SLOW_WRITES writes in a row longer than the period step it one rung
    down, RUNG_FAST_WRITES in a row shorter than a third of it one rung up; no step within RUNG_HOLD_S of the start
    or of the last change. Each step down doubles the hold before the next step up, to at most RUNG_UP_HOLD_MAX_S;
    RUNG_STEADY_S on one rung restores RUNG_HOLD_S.
    """

    def __init__(self, rungs, period_s: float, now: float):
        self.rungs = tuple(rungs)
        self.period_s = float(period_s)
        self.index = len(self.rungs) - 1
        self.since = now
        self.slow = 0
        self.fast = 0
        self.up_hold_s = RUNG_HOLD_S
        # The rung and the hold before the last step down, until a move confirms or reverts that step.
        self.undo = None

    @property
    def rung(self) -> str:
        return self.rungs[self.index]

    def wrote(self, duration_s: float, now: float) -> str:
        """The rung after a frame write of duration_s that ended at now."""
        self.slow = self.slow + 1 if duration_s > self.period_s else 0
        self.fast = self.fast + 1 if duration_s < self.period_s / 3 else 0
        held = now - self.since
        if held >= RUNG_STEADY_S:
            self.up_hold_s = RUNG_HOLD_S
        if held >= RUNG_HOLD_S and self.slow >= RUNG_SLOW_WRITES and self.index < len(self.rungs) - 1:
            undo = (self.rung, self.up_hold_s)
            self.move(self.rungs[self.index + 1], now)
            self.up_hold_s, self.undo = min(2 * self.up_hold_s, RUNG_UP_HOLD_MAX_S), undo
        elif held >= self.up_hold_s and self.fast >= RUNG_FAST_WRITES and self.index > 0:
            self.undo = None
            self.move(self.rungs[self.index - 1], now)
        return self.rung

    def move(self, rung: str, now: float) -> None:
        """Puts the client on rung from now; the write counts and the hold restart.

        A move back to the rung of the last step down, its lower rung failing to open, restores the hold before it.
        """
        if self.undo is not None and rung == self.undo[0]:
            self.up_hold_s = self.undo[1]
        self.undo = None
        self.index = self.rungs.index(rung)
        self.since = now
        self.slow = self.fast = 0


class _RungSwitch:
    """Frames of another rung, opened in a thread of their own while the client receives the current rung."""

    def __init__(self, api, name: str, stream: str, rung: str):
        self.rung = rung
        self.result: tuple = (None, None)
        self.done = threading.Event()
        self._lock = threading.Lock()
        self._dropped = False
        threading.Thread(target=self._open, args=(api, name, stream), name=f'rung-{name}/{stream}',
                         daemon=True).start()

    def _open(self, api, name: str, stream: str) -> None:
        try:
            result = api.frames(name, stream, self.rung)
        except Exception:
            result = (None, None)
        with self._lock:
            dropped = self._dropped
            if not dropped:
                self.result = result
        if dropped:
            _close(result[1])
        self.done.set()

    def drop(self) -> None:
        """Closes the frames of the rung, now or once they open."""
        with self._lock:
            self._dropped = True
            frames, self.result = self.result[1], (None, None)
        _close(frames)


class _Server(http.server.ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, *args, **kwargs):
        self.stream_slots = threading.BoundedSemaphore(STREAM_CLIENTS_MAX)
        self.host_names = default_host_names()
        super().__init__(*args, **kwargs)

    def handle_error(self, request, client_address):
        err = sys.exc_info()[1]
        # A reset reaches this point only on the request line read: a kept-alive connection the client dropped.
        if isinstance(err, (ConnectionResetError, BrokenPipeError)):
            log.debug(f'web  {client_address[0]} reset an idle connection')
            return
        log.warning(f'web  request from {client_address[0]} failed: {type(err).__name__} {err}')


class WebServer:
    """ThreadingHTTPServer over a WebApi; one thread per request, SSE and MJPEG clients included."""

    def __init__(self, context, config: WebConfig = WebConfig(), static_dir: Optional[Path] = None):
        self.config = config
        self.api = WebApi(context, config)
        self.static_dir = Path(static_dir) if static_dir is not None else STATIC_DIR
        self.stopping = threading.Event()
        self._httpd = self._make_httpd(config)
        self._httpd.web = self
        self.port = self._httpd.server_address[1]
        self._thread = threading.Thread(target=self._httpd.serve_forever, name='web', daemon=True)
        self._thread.start()

    def _make_httpd(self, config: WebConfig) -> _Server:
        """The HTTP server of the page on config.bind and config.port, not yet serving."""
        return _Server((config.bind, int(config.port)), _Handler)

    def close(self) -> None:
        self.stopping.set()
        self._httpd.shutdown()
        self._httpd.server_close()
        self.api.close()
        self._thread.join(timeout=2.0)
