"""The bridge control plane serves newline-delimited JSON requests {id, op, args} on a Unix domain socket."""

from __future__ import annotations

import builtins
import contextlib
import dataclasses
import functools
import inspect
import itertools
import json
import logging
import math
import os
import re
import socket
import stat
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterator, Mapping, Optional

import yaml

from . import address_change, media, profiles, services
from .ai_channel import AiCommandError
from .camera import CALL_BOUND_S, RefusedError, UnsupportedError
from .media import CameraSource, MediaError, MediaItem
from .push_hub import PushHub, unit_of
from .transport import TransportError

SOCKET_NAME = 'skydroid_bridge.sock'
SOCKET_ENV = 'SKYDROID_CONTROL_SOCKET'
SERVICE_SOCKET = '/run/skydroid_bridge/control.sock'
SOCKET_MODE = 0o600
# sun_path is 108 bytes with the terminating NUL.
SUN_PATH_MAX = 107
PRESET_OPS = ('presets_list', 'preset_save', 'preset_load', 'preset_delete', 'preset_import')
MEDIA_OPS = ('media_access', 'media_list', 'media_fetch', 'media_delete')
FIRMWARE_OPS = ('firmware_status', 'firmware_check', 'firmware_update_server', 'firmware_restore', 'firmware_upload',
                'firmware_progress', 'firmware_flash')
SESSION_OPS = ('hello', 'bye', 'sessions', 'service', 'service_set')
# Host changes through the root helper; adapters are refused.
HOST_OPS = ('network', 'network_set', 'web_listen_set')
# Operations of the adapter sessions: pushed lines, vehicle feeds and pointer keys.
ADAPTER_OPS = ('subscribe', 'vehicle_feed', 'configure')
# Node file and camera files of the config folder; each op writes one file.
CONFIG_OPS = ('config_node', 'config_node_write', 'config_cameras', 'config_camera', 'config_camera_text',
              'config_camera_write', 'config_camera_create', 'config_camera_delete', 'config_camera_rebuild',
              'config_camera_follow', 'config_onboarding', 'presets_save', 'presets_apply')
# Config ops that change the camera list or a camera's model, with the kind fleet_changed pushes.
CONFIG_LIST_KINDS = {'config_camera_create': 'created', 'config_camera_delete': 'deleted',
                     'config_camera_rebuild': 'rebuilt', 'presets_apply': 'rebuilt', 'config_camera_follow': 'renamed'}
OPS = ('status', 'config_load', 'reload', 'restart_camera', 'discover', 'set_found_address',
       'profiles', 'cameras', 'settings', 'action', 'record_select', 'store_settings', 'media_folder',
       'set_media_folder', 'calibration_store', 'router_hold') + PRESET_OPS + MEDIA_OPS + FIRMWARE_OPS + SESSION_OPS + \
    HOST_OPS + ADAPTER_OPS + CONFIG_OPS + ('subscribe_status',)
# Version of the session protocol; an adapter of another version exits and names the restart.
API_VERSION = 1
# Unit of a peer process, from /proc/<pid>/cgroup, and the client it is.
UNIT_CLIENTS = {'skydroid_ros.service': 'ros', 'skydroid_mavlink.service': 'mavlink',
                'skydroid_webui.service': 'web'}
# A card source that did not answer is probed again by a request this long after the failed probe.
CARD_REPROBE_S = 10.0
CARD_BACKENDS = ('ftp',)
# Card discovery waits on an FTP login and root listing; a fetch moves one card file over the camera's network.
MEDIA_ACCESS_TIMEOUT_S = 60.0
MEDIA_LIST_TIMEOUT_S = 60.0
MEDIA_FETCH_TIMEOUT_S = 900.0
# A firmware check queries each camera module and the image index in sequence.
FIRMWARE_CALL_TIMEOUT_S = 60.0
# A MediaIndex calls available() and reason() several times per action; one access reply serves them all.
MEDIA_ACCESS_TTL_S = 2.0
HANDLE_MEMBERS = ('camera', 'vehicle', 'ros', 'mavlink', 'video')
# Members the web layer uses; any other public method is a mutator of the bridge (link, vehicle feed, camera network).
ALLOWED_MEMBERS = {
    'camera': frozenset({
        'state', 'ip', 'list_settings', 'get_setting', 'set_rate', 'set_angle', 'ptz', 'center', 'point_down',
        'stop_motion',
        'capture', 'capture_interval', 'record', 'record_toggle', 'zoom_preset', 'zoom_step', 'zoom_to_step',
        'zoom_continuous', 'zoom_goto', 'zoom_lock', 'zoom_unlock', 'read_setting',
        'set_lens', 'set_palette', 'set_setting', 'set_settings', 'track_point', 'stop_tracking',
        'refresh', 'network_reset', 'reboot', 'set_mount', 'set_install_angle', 'calibrate',
        'set_network', 'capture_targets', 'record_targets', 'record_available',
        'correct_vignetting', 'set_follow_mode', 'ai_enable', 'measure_range', 'set_ranging', 'track_index'}),
    'vehicle': frozenset({'armed', 'heartbeat_age_s'}),
    'video': frozenset({'streams_alive', 'preview_relays', 'frame_rates', 'relay_port'}),
    'ros': frozenset(),
    'mavlink': frozenset(),
}
# Camera members each adapter reaches beyond the web list.
CLIENT_EXTRA_MEMBERS = {
    'ros': frozenset({'move_relative', 'read_zoom', 'zoom_preset', 'track_rect', 'system_info',
                      'capture_stop', 'stream_urls', 'set_settings'}),
    'mavlink': frozenset({'get_setting', 'track_rect', 'stream_urls', 'set_roll', 'capture_stop',
                          'read_zoom', 'set_settings'}),
}
# Refused for every client while the vehicle is armed; the camera refuses them itself as well.
DISARMED_ONLY = frozenset({'network_reset', 'reboot'})
# Camera members served to the web UI only.
WEB_ONLY_MEMBERS = frozenset({'zoom_lock', 'zoom_unlock'})
# Camera calls that move the gimbal: each ends the pointing mode any surface left running, as the latest command.
POINTING_CALLS = frozenset({'set_rate', 'set_angle', 'ptz', 'center', 'point_down', 'stop_motion', 'move_relative',
                            'track_point', 'track_rect', 'track_index', 'stop_tracking'})
POINTING_LOG_S = 5.0
DISARMED_WORDS = {'network_reset': 'network reset', 'reboot': 'reboot'}
# A remote read of these answers from the latest status line, without a call to the bridge.
SNAPSHOT_READS = (('camera', 'state', False), ('camera', 'ip', False), ('vehicle', 'armed', True),
                  ('vehicle', 'heartbeat_age_s', True), ('video', 'streams_alive', True),
                  ('video', 'preview_relays', True), ('video', 'frame_rates', True), ('video', 'relay_port', False))
_SNAPSHOT_CALLS = {(member, attr): call for member, attr, call in SNAPSHOT_READS}
STATUS_HZ = 2.0
STATUS_HZ_MAX = 10.0
MAX_LINE_BYTES = 4 << 20
# The camera's own error arrives before this: its longest call plus 2 s for the core.
CALL_TIMEOUT_S = CALL_BOUND_S + 2.0
CALIBRATION_STREAM_RE = re.compile(r'^[a-z][a-z0-9_]{0,31}$')
CALIBRATION_MAX_BYTES = 64 << 10
RELOAD_TIMEOUT_S = 30.0
# Address check of Add camera plus the reads and the camera restart around it.
ONBOARD_CONFIRM_TIMEOUT_S = 60.0
# Member calls that block past the call timeout: the address change verifies at the new address for up to 30 s.
MEMBER_EXTRA_S = {('camera', 'set_network'): address_change.LONGEST_S}
CAMERAS_TTL_S = 2.0
DIRECT_SNAPSHOT_MAX_AGE_S = 0.25
POOL_MAX = 8
STREAM_RETRY_S = 1.0
ACCEPT_TICK_S = 0.5
MAX_CONNS = 32
IDLE_TIMEOUT_S = 300.0
SEND_TIMEOUT_S = 5.0
CLOSE_JOIN_S = 5.0
PROBE_TIMEOUT_S = 0.2

log = logging.getLogger('skydroid_cam_bridge.control_plane')


def _seen_wire(seen):
    if not isinstance(seen, tuple) or len(seen) != 6:
        return None
    return [v if isinstance(v, (int, float)) and math.isfinite(v) else None for v in seen]


class ControlPlaneError(RuntimeError):
    pass


class ControlPlaneUnavailable(ControlPlaneError, ConnectionError):
    pass


class ControlPlaneTimeout(ControlPlaneError, TimeoutError):
    pass


@dataclass(frozen=True)
class ControlPlaneConfig:
    path: str = ''


def control_plane_config(params: Mapping) -> ControlPlaneConfig:
    """ControlPlaneConfig from the node parameter block, nested ``{control_plane: {...}}`` or flat."""
    raw = params.get('control_plane') if isinstance(params.get('control_plane'), dict) else {
        k[len('control_plane.'):]: v for k, v in params.items()
        if isinstance(k, str) and k.startswith('control_plane.')}
    return ControlPlaneConfig(path=str(raw.get('path') or ''))


def default_socket_path(env: Optional[Mapping] = None, uid: Optional[int] = None) -> str:
    """$SKYDROID_CONTROL_SOCKET, else $XDG_RUNTIME_DIR/skydroid_bridge.sock, else /tmp/skydroid_bridge-<uid>.sock."""
    env = os.environ if env is None else env
    if env.get(SOCKET_ENV):
        return str(env[SOCKET_ENV])
    runtime = env.get('XDG_RUNTIME_DIR')
    if runtime:
        return os.path.join(runtime, SOCKET_NAME)
    return f'/tmp/skydroid_bridge-{os.getuid() if uid is None else uid}.sock'


def socket_candidates(env: Optional[Mapping] = None, uid: Optional[int] = None) -> list:
    env = os.environ if env is None else env
    uid = os.getuid() if uid is None else uid
    if env.get(SOCKET_ENV):
        return [str(env[SOCKET_ENV])]
    out = [default_socket_path(env, uid), SERVICE_SOCKET, default_socket_path({}, uid)]
    return list(dict.fromkeys(out))


def resolve_socket_path(path: Optional[str] = None, env: Optional[Mapping] = None,
                        uid: Optional[int] = None) -> str:
    """The given path, else the first owned candidate that accepts, else the first that exists, else the default."""
    if path:
        return str(path)
    candidates = socket_candidates(env, uid)
    own = os.getuid() if uid is None else uid
    existing = [c for c in candidates if os.path.exists(c)]
    for c in existing:
        if owner_allowed(c, own) and _accepts(c):
            return c
    return existing[0] if existing else candidates[0]


def owner_allowed(path: str, own_uid: Optional[int] = None) -> bool:
    """True when the file at path belongs to this uid or root; false for a missing file."""
    try:
        st_uid = os.stat(path).st_uid
    except OSError:
        return False
    return st_uid in (os.getuid() if own_uid is None else own_uid, 0)


def _accepts(path: str) -> bool:
    probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    probe.settimeout(PROBE_TIMEOUT_S)
    try:
        probe.connect(path)
        return True
    except OSError:
        return False
    finally:
        probe.close()


def wire(value):
    """JSON-ready copy: NaN and infinity as null, tuples and sets as lists, dataclasses as dicts, others as text."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, Mapping):
        return {str(k): wire(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [wire(v) for v in value]
    if isinstance(value, (set, frozenset)):
        return [wire(v) for v in sorted(value, key=str)]
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {f.name: wire(getattr(value, f.name)) for f in dataclasses.fields(value)}
    item = getattr(value, 'item', None)
    if callable(item):
        try:
            return wire(item())
        except Exception:
            pass
    return str(value)


def encode(message: dict) -> bytes:
    return (json.dumps(wire(message), allow_nan=False, separators=(',', ':')) + '\n').encode('utf-8')


def preset_text_block(name: str, text) -> dict:
    """The camera block of a stored preset's text."""
    if not isinstance(text, str):
        raise ValueError(f'preset {name}  reply carries no text. Restart skydroid_bridge.service.')
    try:
        doc = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise ValueError(f'preset {name}  is not YAML: {e}. Delete it, or fix the file.') from None
    block = doc.get('camera') if isinstance(doc, dict) else None
    if not isinstance(block, dict):
        raise ValueError(f'preset {name}  has no camera: block. Delete it, or fix the file.')
    return block


def profile_to_wire(profile) -> Optional[dict]:
    if profile is None:
        return None
    if dataclasses.is_dataclass(profile) and not isinstance(profile, type):
        return wire(profile)
    return {'model': str(getattr(profile, 'model', ''))}


def _tuples(value):
    """value with every list, nested ones included, as a tuple: the form JSON loses."""
    return tuple(_tuples(v) for v in value) if isinstance(value, (list, tuple)) else value


def profile_from_wire(data: Optional[dict]):
    """profiles.Profile rebuilt from profile_to_wire; a plain namespace when the fields do not match."""
    if data is None:
        return None
    try:
        fields = {f.name: str(f.type) for f in dataclasses.fields(profiles.Profile)}
        kw = {k: v for k, v in data.items() if k in fields}
        for name, hint in fields.items():
            if hint.startswith('tuple') and isinstance(kw.get(name), list):
                kw[name] = _tuples(kw[name])
        kw['supports'] = set(kw.get('supports') or ())
        kw['unanswered'] = frozenset(kw.get('unanswered') or ())
        for name in ('ai', 'at'):
            if isinstance(kw.get(name), dict) and isinstance(kw[name].get('functions'), list):
                kw[name] = dict(kw[name], functions=tuple(kw[name]['functions']))
        settings = {}
        for key, s in (kw.get('settings') or {}).items():
            s = dict(s)
            if s.get('range') is not None:
                s['range'] = tuple(s['range'])
            settings[key] = profiles.Setting(**s)
        kw['settings'] = settings
        return profiles.Profile(**kw)
    except Exception:
        return _Namespace(data)


class _Namespace:
    def __init__(self, data: dict):
        self.__dict__.update(data)


def allowed(member, name) -> bool:
    return isinstance(name, str) and name in ALLOWED_MEMBERS.get(member, ())


def peer_allowed(peer_uid: Optional[int], own_uid: int) -> bool:
    """True for this uid and root; a uid of None, with no peer credentials, relies on the socket mode."""
    return peer_uid is None or peer_uid in (own_uid, 0)


def describe_member(obj, member: str = '') -> Optional[dict]:
    """Allowed callables and values of one handle member, None for a member set to None."""
    if obj is None:
        return None
    callables, values = [], []
    for name in dir(obj):
        if not allowed(member, name):
            continue
        static = inspect.getattr_static(obj, name, None)
        if isinstance(static, (staticmethod, classmethod)) or (
                not isinstance(static, property) and callable(static)):
            callables.append(name)
        else:
            values.append(name)
    return {'callables': callables, 'values': values}


def _need(args: dict, key: str):
    if key not in args or args[key] is None:
        raise ValueError(f'{key}  missing. Send {key} with the op.')
    return args[key]


def _call_args(args: dict, what: str) -> tuple:
    """(args, kwargs) of a call request; absent ones are empty."""
    call_args, kwargs = args.get('args') or [], args.get('kwargs') or {}
    if not isinstance(call_args, list) or not isinstance(kwargs, dict):
        raise ValueError(f'{what}  args is not a list or kwargs is not an object. '
                         'Send args as a list and kwargs as {key: value}.')
    return call_args, kwargs


def _error_names(e: BaseException) -> list:
    return [c.__name__ for c in type(e).__mro__ if c not in (object, BaseException)]


def _failure_reply(e: BaseException) -> dict:
    """{ok: false, message, error: exception class names most derived first, status when the exception has one}."""
    reply = {'ok': False, 'message': str(e) or type(e).__name__, 'error': _error_names(e)}
    status = getattr(e, 'status', None)
    if isinstance(status, int) and not isinstance(status, bool):
        reply['status'] = status
    return reply


def _peer_cred(conn: socket.socket) -> tuple:
    """(pid, uid) of the peer process; (None, None) where the socket gives none."""
    try:
        raw = conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize('3i'))
    except (OSError, AttributeError):
        return None, None
    pid, uid, _ = struct.unpack('3i', raw)
    return pid, uid


def _peer_uid(conn: socket.socket) -> Optional[int]:
    return _peer_cred(conn)[1]


def unit_client(pid: Optional[int], proc: str = '/proc') -> Optional[str]:
    """Client of the skydroid unit the process runs in, from its cgroup; None outside every skydroid unit."""
    if not pid:
        return None
    try:
        with open(os.path.join(proc, str(pid), 'cgroup'), encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return None
    for unit, client in UNIT_CLIENTS.items():
        if f'/{unit}' in text:
            return client
    return None


@dataclass
class Session:
    """One adapter process: its client, pid, the core time it said hello and what it runs with."""
    client: str
    pid: int
    since: float
    since_unix: float
    runs_with: dict
    conn: object = None

    def view(self, now: float) -> dict:
        return {'client': self.client, 'pid': self.pid, 'since_unix': self.since_unix,
                'age_s': round(now - self.since, 1), 'runs_with': dict(self.runs_with)}


class _LineReader:
    """Newline-delimited reads from one stream socket with an overall deadline."""

    def __init__(self, sock: socket.socket):
        self.sock = sock
        self.buf = b''

    def readline(self, deadline: Optional[float] = None) -> bytes:
        while b'\n' not in self.buf:
            if len(self.buf) > MAX_LINE_BYTES:
                raise ControlPlaneError(f'control plane  line over {MAX_LINE_BYTES} bytes')
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise socket.timeout('deadline')
                self.sock.settimeout(remaining)
            chunk = self.sock.recv(65536)
            if not chunk:
                rest, self.buf = self.buf, b''
                return rest
            self.buf += chunk
        line, _, self.buf = self.buf.partition(b'\n')
        return line + b'\n'


class ControlPlaneServer:
    """Serves one BridgeContext on a Unix domain socket of mode 0600 to peers of the same uid or root."""

    def __init__(self, context, path: Optional[str] = None, status_hz: float = STATUS_HZ, logger=None):
        self.context = context
        self.path = str(path) if path else default_socket_path()
        self.status_hz = float(status_hz)
        self.log = logger or log
        self.started = time.monotonic()
        self._stop = threading.Event()
        self._sock: Optional[socket.socket] = None
        self._inode = None
        self._conns: set = set()
        self._workers: set = set()
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        # subscribe_status streams status lines on its connection and takes no single reply.
        self._ops: dict = {op: functools.partial(self._op_config, op) if op in CONFIG_OPS
                           else getattr(self, '_op_' + op) for op in OPS if op != 'subscribe_status'}
        self._preset_store = None
        self._preset_lock = threading.Lock()
        self._cards: dict = {}
        self._cards_lock = threading.Lock()
        # Sessions by peer pid; the thread-local stores the requesting connection's peer.
        self._sessions: dict = {}
        self._sessions_lock = threading.Lock()
        self._tls = threading.local()
        self.started_unix = time.time()
        self._card_busy: dict = {}
        self._flash_starts: dict = {}
        self._pointing_logged: dict = {}
        self._switcher = None
        self._host_ops = None
        self._send_locks: dict = {}
        self.hub = PushHub(self, self._send_locked, self.log)

    def start(self) -> 'ControlPlaneServer':
        if len(os.fsencode(self.path)) > SUN_PATH_MAX:
            raise ControlPlaneError(f'control socket {self.path}  over {SUN_PATH_MAX} bytes. '
                                    'Set control_plane.path or SKYDROID_CONTROL_SOCKET to a shorter path.')
        self._claim_path()
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.bind(self.path)
            os.chmod(self.path, SOCKET_MODE)
            sock.listen(16)
        except OSError:
            sock.close()
            raise
        sock.settimeout(ACCEPT_TICK_S)
        self._inode = os.stat(self.path).st_ino
        self._sock = sock
        self._stop.clear()
        self._thread = threading.Thread(target=self._accept_loop, name='control-plane', daemon=True)
        self._thread.start()
        self.log.info(f'control plane  {self.path}')
        return self

    def _claim_path(self) -> None:
        parent = os.path.dirname(self.path) or '.'
        os.makedirs(parent, mode=0o700, exist_ok=True)
        try:
            st = os.lstat(self.path)
        except FileNotFoundError:
            return
        if not stat.S_ISSOCK(st.st_mode):
            raise ControlPlaneError(f'control socket {self.path}  exists and is not a socket. '
                                    'Remove it, or set control_plane.path.')
        if st.st_uid != os.getuid():
            raise ControlPlaneError(f'control socket {self.path}  owned by uid {st.st_uid}, expected {os.getuid()}. '
                                    'Remove it as that user, or set control_plane.path.')
        probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        probe.settimeout(1.0)
        try:
            probe.connect(self.path)
        except (ConnectionRefusedError, FileNotFoundError, socket.timeout):
            os.unlink(self.path)
            return
        finally:
            probe.close()
        raise ControlPlaneError(f'control socket {self.path}  in use by another process. '
                                'Stop it, or set control_plane.path.')

    def close(self) -> None:
        """Stops accepting, refuses new ops, and waits up to CLOSE_JOIN_S for the pending requests."""
        self._stop.set()
        self.hub.close()
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        me = threading.current_thread()
        # The accept thread is joined first so that no connection is added after the snapshot below.
        if self._thread is not None and self._thread is not me:
            self._thread.join(timeout=2.0)
        with self._lock:
            conns, workers = list(self._conns), [t for t in self._workers if t is not me]
        for c in conns:
            try:
                c.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        deadline = time.monotonic() + CLOSE_JOIN_S
        for t in workers:
            t.join(timeout=max(0.0, deadline - time.monotonic()))
        running = sum(t.is_alive() for t in workers)
        if running:
            self.log.warning(f'control plane  {running} requests still running after {CLOSE_JOIN_S:g} s')
        try:
            if self._inode is not None and os.stat(self.path).st_ino == self._inode:
                os.unlink(self.path)
        except OSError:
            pass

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
            uid = _peer_uid(conn)
            if not peer_allowed(uid, os.getuid()):
                self.log.warning(f'control plane  peer uid {uid} refused, expected {os.getuid()}')
                try:
                    conn.sendall(encode({'id': None, 'ok': False, 'error': ['PermissionError'],
                                         'message': f'control socket {self.path}  refused - uid {uid}. '
                                                    'Connect as the user of skydroid_bridge.service.'}))
                except OSError:
                    pass
                conn.close()
                continue
            with self._lock:
                full = len(self._conns) >= MAX_CONNS
                if not full:
                    worker = threading.Thread(target=self._serve, args=(conn, _peer_cred(conn)[0]),
                                              name='control-plane-conn', daemon=True)
                    self._conns.add(conn)
                    self._workers.add(worker)
            if full:
                self.log.warning(f'control plane  connection refused, {MAX_CONNS} open')
                try:
                    self._send(conn, {'id': None, 'ok': False, 'error': ['ConnectionError'],
                                      'message': f'control plane  refused - {MAX_CONNS} connections open. '
                                                 'Close idle clients and retry.'})
                except OSError:
                    pass
                conn.close()
                continue
            worker.start()

    def _serve(self, conn: socket.socket, pid: Optional[int] = None) -> None:
        reader = _LineReader(conn)
        self._tls.pid = pid
        self._tls.conn = conn
        with self._lock:
            self._send_locks[conn] = threading.Lock()
        try:
            while not self._stop.is_set():
                deadline = None if self._held(pid) else time.monotonic() + IDLE_TIMEOUT_S
                try:
                    line = reader.readline(deadline)
                except socket.timeout:
                    if self._held(pid):
                        continue
                    return
                except ControlPlaneError as e:
                    self._send_locked(conn, {'id': None, 'ok': False, 'message': str(e), 'error': ['ValueError']})
                    return
                if not line:
                    return
                if line.strip() and not self._request(conn, line):
                    return
        except OSError:
            return
        finally:
            self.hub.drop(conn)
            with self._lock:
                self._send_locks.pop(conn, None)
            self._session_conn_closed(pid, conn)
            with self._lock:
                self._conns.discard(conn)
                self._workers.discard(threading.current_thread())
            try:
                conn.close()
            except OSError:
                pass

    def _request(self, conn: socket.socket, line: bytes) -> bool:
        """Answers one request line; False when the connection is done."""
        rid = None
        try:
            try:
                req = json.loads(line.decode('utf-8'))
            except (UnicodeDecodeError, ValueError, RecursionError) as e:
                self._send_locked(conn, {'id': None, 'ok': False, 'message': f'request  not JSON: {e}',
                                         'error': ['ValueError']})
                return True
            if not isinstance(req, dict):
                self._send_locked(conn, {'id': None, 'ok': False, 'message': 'request  not a JSON object',
                                         'error': ['ValueError']})
                return True
            rid, op, args = req.get('id'), req.get('op'), req.get('args') or {}
            if op == 'subscribe_status':
                self._stream_status(conn, rid, args)
                return False
            reply = self.handle(op, args)
            if req.get('noreply') and rid is None:
                return op != 'bye'
            self._send_locked(conn, dict(reply, id=rid))
            return op != 'bye'
        except OSError:
            raise
        except Exception as e:
            self.log.warning(f'control plane  request failed: {type(e).__name__}: {e}')
            self._send_locked(conn, {'id': rid if isinstance(rid, (str, int)) else None, 'ok': False,
                              'message': f'request  {type(e).__name__}: {e}', 'error': _error_names(e)})
            return True

    @staticmethod
    def _send(conn: socket.socket, message: dict) -> None:
        # A peer that stops reading would otherwise block this thread in sendall until close.
        conn.settimeout(SEND_TIMEOUT_S)
        conn.sendall(encode(message))

    def _send_locked(self, conn: socket.socket, message: dict) -> None:
        """One line on conn; replies and pushed lines share the connection, so each line goes out whole."""
        with self._lock:
            lock = self._send_locks.get(conn)
        if lock is None:
            raise BrokenPipeError('connection  closed')
        with lock:
            self._send(conn, message)

    def handle(self, op, args) -> dict:
        """Reply body of one request without its id; every op is refused once close has begun."""
        if self._stop.is_set():
            return {'ok': False, 'error': _error_names(ControlPlaneUnavailable()),
                    'message': 'bridge  stopping. Retry after it restarts.'}
        fn = self._ops.get(op) if isinstance(op, str) else None
        if fn is None:
            return {'ok': False, 'error': ['ValueError'],
                    'message': f'op {op!r} unknown. Use one of {", ".join(OPS)}'}
        if not isinstance(args, dict):
            return {'ok': False, 'error': ['ValueError'],
                    'message': f'{op}  args is not a JSON object. Send args as {{key: value}}.'}
        try:
            return {'ok': True, 'result': wire(fn(args))}
        except Exception as e:
            return _failure_reply(e)

    def _stream_status(self, conn: socket.socket, rid, args) -> None:
        hz = args.get('hz', self.status_hz) if isinstance(args, dict) else self.status_hz
        try:
            hz = float(hz)
        except (TypeError, ValueError):
            hz = self.status_hz
        hz = min(max(hz, 0.1), STATUS_HZ_MAX) if math.isfinite(hz) else self.status_hz
        period = 1.0 / hz
        next_t = time.monotonic()
        while not self._stop.is_set():
            self._send_locked(conn, dict(self.handle('status', {}), id=rid))
            next_t += period
            delay = next_t - time.monotonic()
            if delay < 0:
                next_t, delay = time.monotonic(), 0.0
            if self._stop.wait(delay):
                return

    def _handle(self, name, card: bool = False):
        cams = self.context.cameras
        h = cams.get(name) if isinstance(cams, Mapping) and isinstance(name, str) else None
        if h is None:
            message = f'camera {name} not running'
            raise MediaError(404, message) if card else ValueError(message)
        return h

    def node_facts(self) -> dict:
        facts = {'bridge_pid': os.getpid(), 'bridge_uptime_s': round(time.monotonic() - self.started, 1),
                 'control_socket': self.path, 'sessions': self.sessions()}
        extra = getattr(self.context, 'node_facts', None)
        if callable(extra):
            facts.update(extra())
        return facts

    def _peer(self) -> tuple:
        """(pid, connection) of the request this thread serves; (None, None) outside a connection."""
        return getattr(self._tls, 'pid', None), getattr(self._tls, 'conn', None)

    def _held(self, pid) -> bool:
        """True on a session connection or a push subscription: neither closes when idle."""
        return self._session_of(pid) is not None or getattr(self._tls, 'subscribed', False)

    def _session_of(self, pid) -> Optional[Session]:
        if not pid:
            return None
        with self._sessions_lock:
            return self._sessions.get(pid)

    def client(self) -> str:
        """Client of the request this thread serves: its session's, else its unit's, else web."""
        pid, _ = self._peer()
        session = self._session_of(pid)
        if session is not None:
            return session.client
        if pid is None:
            return 'web'
        return unit_client(pid) or 'web'

    def sessions(self) -> list:
        now = time.monotonic()
        with self._sessions_lock:
            return [s.view(now) for s in self._sessions.values()]

    def instance(self) -> dict:
        """The core instance an adapter compares after a reconnect: boot id, pid and start time."""
        try:
            with open('/proc/sys/kernel/random/boot_id', encoding='ascii') as f:
                boot = f.read().strip()
        except OSError:
            boot = ''
        return {'boot_id': boot, 'pid': os.getpid(), 'started_unix': self.started_unix}

    def _op_hello(self, args: dict) -> dict:
        """Registers the peer process as a session of its client; returns the core description."""
        client = args.get('client')
        if client not in ('ros', 'mavlink'):
            raise ValueError(f'hello refused - client {client!r} unknown. Send ros or mavlink.')
        api = args.get('api')
        pid, conn = self._peer()
        unit = unit_client(pid)
        if unit is not None and unit != client:
            raise PermissionError(f'hello refused - runs in the {unit} unit, not {client}. '
                                  'Start it from its own unit.')
        runs_with = args.get('runs_with') if isinstance(args.get('runs_with'), dict) else {}
        key = pid if pid else id(conn)
        now = time.monotonic()
        session = Session(client=client, pid=int(key), since=now, since_unix=time.time(), runs_with=runs_with,
                          conn=conn)
        with self._sessions_lock:
            old = self._sessions.get(key)
            self._sessions[key] = session
        if old is not None:
            self._session_lost(old, clean=False)
        self.log.info(f'session  {client} pid {key} hello, api {api}')
        hook = getattr(self.context, 'session_opened', None)
        if callable(hook):
            hook(session.view(now))
        return dict(self.description(), api=API_VERSION)

    def description(self) -> dict:
        """Core instance, fleet generation and the camera description an adapter builds from."""
        out = {'core': self.instance(), 'fleet_generation': getattr(self.context, 'fleet_generation', 0)}
        out.update(self._op_cameras({}))
        return out

    def _op_bye(self, args: dict) -> None:
        pid, conn = self._peer()
        key = pid if pid else id(conn)
        with self._sessions_lock:
            session = self._sessions.pop(key, None)
        if session is not None:
            self._session_lost(session, clean=True)

    def _op_sessions(self, args: dict) -> list:
        return self.sessions()

    def _session_conn_closed(self, pid, conn) -> None:
        """EOF on the connection that said hello, without a bye: the session is lost."""
        key = pid if pid else id(conn)
        with self._sessions_lock:
            session = self._sessions.get(key)
            if session is None or session.conn is not conn:
                return
            del self._sessions[key]
        self._session_lost(session, clean=False)

    def _session_lost(self, session: Session, clean: bool) -> None:
        self.log.info(f'session  {session.client} pid {session.pid} ' + ('bye' if clean else 'lost'))
        hook = getattr(self.context, 'session_closed', None)
        if callable(hook):
            try:
                hook(session.view(time.monotonic()), clean)
            except Exception as e:
                self.log.warning(f'session  close hook failed: {type(e).__name__}: {e}')

    def _op_service(self, args: dict) -> dict:
        """Adapter unit states with the sessions of each."""
        out = services.report()
        sessions = self.sessions()
        pending = getattr(self.context, '_restart_pending', None)
        for name, unit in (out.get('units') or {}).items():
            if isinstance(unit, dict):
                unit['sessions'] = [s for s in sessions if s['client'] == name]
                if callable(pending) and name in ('ros', 'mavlink'):
                    unit['restart_pending'] = bool(pending(name))
        out['sessions'] = sessions
        return out

    def _op_service_set(self, args: dict) -> str:
        """Switches an adapter unit on, off or restart; the switch rules of services.Switcher apply."""
        client = self.client()
        if client != 'web':
            raise PermissionError('service_set refused - adapters do not switch units. Use the web UI or skydroidctl.')
        if self._switcher is None:
            self._switcher = services.Switcher()
        line = self._switcher.set(_need(args, 'name'), _need(args, 'action'), remote=args.get('remote'),
                                  armed=self._any_armed(), requester=client)
        self.log.info(line)
        return line

    def _host(self, op: str):
        """services.HostOps of this core, for a request of the web UI or skydroidctl."""
        if self.client() != 'web':
            raise PermissionError(f'{op} refused - adapters do not change the host. Use the web UI or skydroidctl.')
        if self._host_ops is None:
            self._host_ops = services.HostOps()
        return self._host_ops

    def _op_network(self, args: dict) -> dict:
        """Camera network profiles as rows {name, label, active, device, address, takes_from}."""
        listing = self._host('network').network()
        port = listing.get('port') or {}
        found = listing.get('profiles') or {}
        rows = []
        for name, label in services.NETWORK_PROFILES.items():
            p = found.get(label) or found.get(name) or {}
            others = [services.NETWORK_PROFILES[o] for o in services.NETWORK_PROFILES if o != name]
            rows.append({'name': name, 'label': label, 'active': p.get('state') == 'active',
                         'device': p.get('port') or port.get('name') or '', 'address': p.get('address') or '',
                         'takes_from': ' and '.join(others)})
        return {'profiles': rows, 'subnet': listing.get('subnet') or ''}

    def _any_armed(self) -> Optional[bool]:
        """True while any camera reads armed, else None."""
        return True if any(_armed(h) is True for h in list(self.context.cameras.values())) else None

    def _op_network_set(self, args: dict) -> str:
        line = self._host('network_set').network_set(
            _need(args, 'action'), args.get('profile'), args.get('interface'), args.get('subnet'),
            args.get('address'), remote=args.get('remote'), armed=self._any_armed())
        self.log.info(line)
        return line

    def _op_web_listen_set(self, args: dict) -> str:
        line = self._host('web_listen_set').web_listen_set(_need(args, 'bind'), _need(args, 'port'),
                                                           remote=args.get('remote'))
        self.log.info(line)
        return line

    def _op_subscribe(self, args: dict) -> list:
        """Pushes the named topics on this connection: {topic, camera, data} lines without an id."""
        conn = getattr(self._tls, 'conn', None)
        if conn is None:
            raise ValueError('subscribe  refused - no connection. Send it on the session connection.')
        self._tls.subscribed = True
        return self.hub.subscribe(conn, args.get('topics'))

    def _op_vehicle_feed(self, args: dict) -> int:
        branch = args.get('branch')
        if branch not in ('tf', 'mavlink'):
            raise ValueError(f'vehicle_feed  branch {branch!r} unknown. Send tf or mavlink.')
        return self.hub.vehicle_feed(str(_need(args, 'camera')), branch, args.get('samples'), self.client())

    def _op_configure(self, args: dict) -> str:
        """Sets one pointer key of a camera at once and writes it into the camera's file."""
        from . import headless
        name = str(_need(args, 'camera'))
        key = str(_need(args, 'key'))
        value = args.get('value')
        row = next((r for r in headless.POINTER_KEYS if r[0] == key), None)
        if row is None:
            raise ValueError(f'{name}.{key}  refused - not a key the branches set. Set it on the configuration page.')
        _, attr, kind = row
        try:
            if kind is bool:
                value = headless.flag(value, False)
            else:
                value = tuple(float(v) for v in value) if kind is tuple else kind(value)
        except (TypeError, ValueError):
            raise ValueError(f'{name}.{key}  {value!r} refused - not a {kind.__name__}. Send another value.') from None
        pointer = getattr(unit_of(self.context, name), 'pointer', None)
        if pointer is not None:
            setattr(pointer, attr, value)
        why = ''
        store_block = getattr(self.context, 'store_block', None)
        if callable(store_block):
            why = store_block(name, {key: list(value) if isinstance(value, tuple) else value}) or ''
        client = self.client()
        if why:
            self.log.warning(f'{name}.{key}  {value} from {client}, not saved to the camera file: {why}')
        else:
            self.log.info(f'{name}.{key}  {value} from {client}')
        return why

    def _op_config(self, op: str, args: dict):
        """One op of CONFIG_OPS, served by the context method of the same name; a list change is pushed."""
        fn = getattr(self.context, op, None)
        if not callable(fn):
            raise RefusedError(f'{op}  not served. Update and restart skydroid_bridge.service.')
        if op in ('config_node_write', 'config_camera_write'):
            values = _need(args, 'values')
            if not isinstance(values, dict):
                raise ValueError(f'{op}  values is not an object. Send {{key: value}}.')
        params = inspect.signature(fn).parameters
        if any(p.kind is p.VAR_KEYWORD for p in params.values()):
            result = fn(**args)
        else:
            result = fn(**{k: v for k, v in args.items() if k in params})
        kind = CONFIG_LIST_KINDS.get(op)
        if op == 'config_onboarding' and args.get('action') == 'confirm' and isinstance(result, dict):
            kind = 'created' if result.get('step') == 'done' else None
            args = dict(args, name=result.get('name'))
        if kind is None and op == 'config_camera_write' and 'name' in (args.get('values') or {}):
            kind = 'renamed'
        if kind is not None:
            entry = result.get('entry') if isinstance(result, dict) else None
            names = [args.get('name') or args.get('camera')]
            if isinstance(entry, dict) and entry.get('name') not in names:
                names.append(entry.get('name'))
            self.hub.fleet_changed([n for n in names if n], kind)
        return result

    def _op_status(self, args: dict) -> dict:
        cams = {}
        for name, h in list(self.context.cameras.items()):
            snap: dict = {}
            for member, attr, call in SNAPSHOT_READS:
                obj = getattr(h, member, None)
                if obj is None:
                    continue
                key = f'{member}.{attr}'
                try:
                    value = getattr(obj, attr)
                    if call:
                        if not callable(value):
                            continue
                        value = value()
                except AttributeError:
                    continue
                except Exception as e:
                    snap.setdefault('errors', {})[key] = str(e) or type(e).__name__
                    continue
                snap[key] = value
            cams[name] = snap
        return {'node': self.node_facts(), 'cameras': cams}

    def _op_cameras(self, args: dict) -> dict:
        out = {}
        for name, h in list(self.context.cameras.items()):
            members = {m: describe_member(getattr(h, m), m) for m in HANDLE_MEMBERS if hasattr(h, m)}
            out[name] = {'cfg': getattr(h, 'cfg', None) or {}, 'profile': profile_to_wire(getattr(h, 'profile', None)),
                         'members': members}
            out[name].update(self._adapter_facts(name, h, members))
        return {'config_path': str(getattr(self.context, 'config_path', '') or ''), 'cameras': out}

    def _adapter_facts(self, name: str, h, members: dict) -> dict:
        """What an adapter builds a camera's branch from: state, stream and relay addresses, pointer facts, AI."""
        unit = unit_of(self.context, name)
        camera = getattr(h, 'camera', None)
        out: dict = {}
        try:
            out['state'] = dict(camera.state) if camera is not None else {}
        except Exception:
            out['state'] = {}
        urls = getattr(camera, 'stream_urls', None)
        out['stream_urls'] = dict(urls) if isinstance(urls, Mapping) else {}
        video = getattr(self.context, 'video', None)
        entries = getattr(getattr(h, 'profile', None), 'streams', None) or {}
        streams = list(entries)
        relay_url = getattr(video, 'relay_url', None)
        relay_sinks = getattr(video, 'relay_sinks', None)
        # A stream the relay does not serve reads ''; the adapter substitutes its own address for the host.
        out['relay'] = {s: (relay_url(name, s, '127.0.0.1') if callable(relay_url) else '') for s in streams}
        out['sinks'] = {s: (relay_sinks(name, s) if callable(relay_sinks) else None) for s in streams}
        out['streams'] = {s: {k: e.get(k) for k in ('fps', 'width', 'height')}
                          for s, e in entries.items() if isinstance(e, Mapping)}
        pointer = getattr(unit, 'pointer', None)
        if pointer is not None:
            port = getattr(pointer, 'port', None)
            period = getattr(pointer, 'loop_period_s', None)
            out['pointer'] = {'loop_hz': 1.0 / period() if callable(period) else None,
                              'closed_loop': bool(getattr(pointer, 'closed_loop', True)),
                              'has_angle_command': bool(getattr(port, 'has_angle_command', True)),
                              'has_attitude_feedback': bool(getattr(port, 'has_attitude_feedback', True)),
                              'mavlink_seen': _seen_wire(getattr(pointer, 'mavlink_seen', None)),
                              'mode_name': getattr(getattr(pointer, 'mode', None), 'value', None),
                              'source': str(getattr(pointer, 'source', '') or '')}
        ai = getattr(unit, 'ai', None)
        if ai is not None:
            members['ai'] = {'connected': True}
        route = (getattr(getattr(self.context, 'router_sync', None), 'routes', None) or {}).get(name)
        if isinstance(route, dict):
            out['route'] = dict(route)
        return out

    def _op_config_load(self, args: dict):
        return self.context.load_config()

    def _op_router_hold(self, args: dict) -> bool:
        """Holds the router sync for a batch of writes {on: true}, or releases it; False where none runs."""
        fn = getattr(self.context, 'router_hold', None)
        if not callable(fn):
            return False
        on = args.get('on')
        if not isinstance(on, bool):
            raise ValueError('router_hold  on is not true or false. Send {on: true|false}.')
        return bool(fn(on))

    def _op_reload(self, args: dict) -> list:
        changed = list(self.context.reload() or [])
        if changed:
            self.hub.fleet_changed(changed)
        return changed

    def _op_restart_camera(self, args: dict) -> list:
        name = str(_need(args, 'camera'))
        fn = getattr(self.context, 'restart_camera', None)
        if not callable(fn):
            from .headless import RESTART_COMMAND
            raise ValueError(f'{name}.restart  not served. Run {RESTART_COMMAND}.')
        changed = list(fn(name) or [])
        self.hub.fleet_changed(changed or [name])
        return changed

    def _op_discover(self, args: dict) -> list:
        subnets = args.get('subnets') or []
        timeout_s = float(args.get('timeout_s', 0.3))
        return [list(hit) for hit in self.context.discover(list(subnets), timeout_s)]

    def _op_set_found_address(self, args: dict) -> None:
        fn = getattr(self.context, 'set_found_address', None)
        if not callable(fn):
            raise RefusedError('set address  not served. Update and restart skydroid_bridge.service.')
        profile = args.get('profile')
        fn(str(_need(args, 'ip')), str(_need(args, 'new_ip')), str(profile) if profile else None)

    def _op_profiles(self, args: dict) -> list:
        found = self.context.profiles() or {}
        return sorted(str(n) for n in (found.keys() if isinstance(found, Mapping) else found))

    def _op_settings(self, args: dict):
        return self._handle(_need(args, 'camera')).camera.list_settings()

    def _presets(self):
        """The context's own preset store, the config folder's, else one over the folder beside its fleet file."""
        if callable(getattr(self.context, 'preset_save', None)):
            return self.context
        store = getattr(self.context, 'store', None)
        if store is not None:
            return store.presets()
        from .web_api import PresetStore, presets_folder
        folder = presets_folder(getattr(self.context, 'config_path', ''))
        with self._preset_lock:
            if self._preset_store is None or self._preset_store.folder != folder:
                self._preset_store = PresetStore(folder)
            return self._preset_store

    def _op_presets_list(self, args: dict) -> list:
        return self._presets().presets_list()

    @staticmethod
    def _preset_args(args: dict) -> tuple:
        name, block = _need(args, 'name'), _need(args, 'block')
        if not isinstance(name, str):
            raise ValueError(f'name {name!r} is not text. Send the preset name as text.')
        if not isinstance(block, dict):
            raise ValueError('block is not a JSON object. Send the camera block as {key: value}.')
        meta = args.get('meta') or {}
        if not isinstance(meta, dict):
            raise ValueError('meta is not a JSON object. Send meta as {key: value}.')
        return name, block, meta

    def _op_preset_save(self, args: dict) -> dict:
        name, block, meta = self._preset_args(args)
        return self._presets().preset_save(name, block, meta, overwrite=args.get('overwrite') is True,
                                           suffix=args.get('suffix') is True)

    def _op_preset_import(self, args: dict) -> dict:
        name, block, meta = self._preset_args(args)
        return self._presets().preset_import(name, block, meta)

    def _op_preset_load(self, args: dict) -> dict:
        name = _need(args, 'name')
        # The block is parsed again on the client: sending it beside the text doubles the reply line.
        reply = {k: v for k, v in self._presets().preset_load(name).items() if k != 'block'}
        size = len(encode({'id': 0, 'ok': True, 'result': reply}))
        if size > MAX_LINE_BYTES:
            raise ValueError(f'preset {name}  {size} bytes, over the {MAX_LINE_BYTES} byte limit. '
                             f'Delete it, or import a smaller file.')
        return reply

    def _op_preset_delete(self, args: dict) -> str:
        return self._presets().preset_delete(_need(args, 'name'))

    def _op_action(self, args: dict):
        name = _need(args, 'camera')
        member = args.get('target') or 'camera'
        attr = _need(args, 'method')
        h = self._handle(name)
        if member in ('pointer', 'ai'):
            call_args, kwargs = _call_args(args, f'{name}.{member}.{attr}')
            if member == 'pointer':
                return self.hub.pointer_call(name, self.client(), attr, call_args, kwargs)
            return self.hub.ai_call(name, attr, call_args, kwargs)
        if member not in HANDLE_MEMBERS:
            raise ValueError(f'target {member!r} unknown. Use one of {", ".join(HANDLE_MEMBERS)}')
        obj = getattr(h, member, None)
        if obj is None:
            raise ValueError(f'{name}.{member}  absent on this bridge. Use another target.')
        what = f'{name}.{member}.{attr}'
        client = self.client()
        if not allowed(member, attr) and not (member == 'camera' and attr in CLIENT_EXTRA_MEMBERS.get(client, ())):
            raise PermissionError(f'{what}  refused - not served on the control socket. '
                                  'Use a member the cameras op lists.')
        if member == 'camera' and attr in DISARMED_ONLY and _armed(h) is True:
            raise RefusedError(f'{name} {DISARMED_WORDS[attr]} refused - vehicle armed. Disarm, then try again.')
        if member == 'camera' and attr in WEB_ONLY_MEMBERS and client != 'web':
            raise PermissionError(f'{what}  refused - served to the web UI only.')
        value = getattr(obj, attr)
        if args.get('read'):
            return value
        if not callable(value):
            raise ValueError(f'{what}  is not callable. Send read: true.')
        call_args, kwargs = _call_args(args, what)
        if member == 'camera' and attr in POINTING_CALLS:
            now, key = time.monotonic(), (name, attr, client)
            if now - self._pointing_logged.get(key, -math.inf) >= POINTING_LOG_S:
                self._pointing_logged[key] = now
                self.log.info(f'{name}.camera.{attr}  from {client}')
            end_hold = getattr(getattr(unit_of(self.context, name), 'pointer', None), 'end_hold', None)
            if callable(end_hold):
                end_hold(client, f'camera {attr}')
        action = getattr(obj, 'operator_action', None) if member == 'camera' else None
        if not callable(action):
            return value(*call_args, **kwargs)
        # A refusal or failure inside the call becomes the camera's last error, with this client as its source.
        with action(client, attr):
            return value(*call_args, **kwargs)

    def _op_store_settings(self, args: dict) -> str:
        """Saves the changed setting values of the camera into its record; '' or the reason nothing was saved."""
        name = _need(args, 'camera')
        values = _need(args, 'values')
        if not isinstance(values, dict):
            raise ValueError('store_settings  values is not an object. Send {key: value}.')
        h = self._handle(name)
        fn = getattr(self.context, 'store_settings', None)
        if callable(fn):
            return fn(name, values) or ''
        camera = getattr(h, 'camera', None)
        store = getattr(camera, 'store_settings', None)
        if not callable(store):
            return f'{name}  keeps no settings record. Restart {name} to apply.'
        store(values)
        return ''

    def _op_media_folder(self, args: dict) -> dict:
        fn = getattr(self.context, 'media_folder', None)
        if not callable(fn):
            raise ValueError('media folder  not served by this bridge. Update the workspace, then restart.')
        return fn()

    def _op_set_media_folder(self, args: dict) -> dict:
        fn = getattr(self.context, 'set_media_folder', None)
        if not callable(fn):
            raise ValueError('media folder  not served by this bridge. Update the workspace, then restart.')
        return fn(args.get('value'))

    def _op_calibration_store(self, args: dict) -> dict:
        """Writes <camera>_<stream>.yaml of a committed calibration into the calibrations folder of the config root."""
        from . import calibration as cal
        from .config_store import CALIBRATIONS_DIR, config_root
        name, stream, text = str(_need(args, 'camera')), str(_need(args, 'stream')), _need(args, 'text')
        self._handle(name)
        if not CALIBRATION_STREAM_RE.match(stream):
            raise ValueError(f'calibration_store  stream {stream!r} invalid. Send the stream name.')
        if not isinstance(text, str) or len(text.encode('utf-8')) > CALIBRATION_MAX_BYTES:
            raise ValueError(f'calibration_store  text is not a string up to {CALIBRATION_MAX_BYTES} bytes. '
                             'Send the calibration file.')
        store = getattr(self.context, 'store', None)
        folder = Path(store.calibrations_dir) if store is not None else config_root() / CALIBRATIONS_DIR
        path = folder / f'{name}_{stream}.yaml'
        cal.write_atomic(path, text)
        self.log.info(f'{name}/{stream}  calibration {path} stored from {self.client()}')
        return {'file': path.name, 'path': str(path)}

    def _op_record_select(self, args: dict) -> dict:
        """recording.card and recording.host of one camera, applied to the running camera and its camera file."""
        from .web_api import BadRequest, record_select_values, select_record_targets
        name = _need(args, 'camera')
        try:
            values = record_select_values(_need(args, 'values'))
        except BadRequest as e:
            raise ValueError(str(e)) from None
        return select_record_targets(self.context, name, self._handle(name), values)

    def _card(self, name) -> tuple:
        """(handle, _CardAccess) of one camera; a new camera object after a reload starts a new entry."""
        h = self._handle(name, card=True)
        cam = getattr(h, 'camera', None)
        with self._cards_lock:
            entry = self._cards.get(name)
            if entry is None or entry.camera is not cam:
                entry = _CardAccess(cam)
                self._cards[name] = entry
                hook = getattr(cam, 'on_event', None)
                if callable(hook):
                    hook(entry.on_event)
        return h, entry

    def _discover_card(self, name: str, h):
        """CameraSource of the camera's card: the context's own discovery, else media.discover_card_source."""
        model = _model_of(h)
        if not _has_card_target(h):
            return _no_card(model)
        if not media.names_card_server(getattr(h, 'profile', None)):
            return media.no_card_server(model)
        own = getattr(self.context, 'card_discover', None)
        fn = own if callable(own) else getattr(media, 'discover_card_source', None)
        if not callable(fn):
            return media.UnavailableCameraSource(model, name)
        cfg = getattr(h, 'cfg', None) or {}
        offered = {'camera': name, 'ip': str(cfg.get('ip') or getattr(getattr(h, 'camera', None), 'ip', '') or ''),
                   'model': model, 'cfg': cfg.get('media') if isinstance(cfg.get('media'), dict) else {},
                   'handle': h}
        try:
            params = inspect.signature(fn).parameters
            if not any(p.kind is p.VAR_KEYWORD for p in params.values()):
                offered = {k: v for k, v in offered.items() if k in params}
        except (TypeError, ValueError):
            offered = {'camera': name}
        try:
            source = fn(**offered)
        except Exception as e:
            self.log.warning(f'media {name}  card discovery failed: {type(e).__name__}: {e}')
            return media.UnavailableCameraSource(model, name)
        return source if source is not None else media.UnavailableCameraSource(model, name)

    def _card_source(self, name, wait: bool = True):
        """(handle, entry, source) with discovery run when the entry is stale; source None while another call probes."""
        h, entry = self._card(name)
        if entry.fresh():
            return h, entry, entry.source
        if not entry.probe_lock.acquire(blocking=wait):
            return h, entry, None
        try:
            if not entry.fresh():
                gen = entry.gen
                source = self._discover_card(name, h)
                entry.settle(source, gen)
                access = _access_of(source)
                self.log.info(f'media {name}  card {access}' + ('' if access != 'none' else f', {_reason_of(source)}'))
            return h, entry, entry.source
        finally:
            entry.probe_lock.release()

    def _op_media_access(self, args: dict) -> dict:
        """Card access cached per link-up; a call while another probes answers card_access unknown, probing true."""
        name = _need(args, 'camera')
        h, entry, source = self._card_source(name, wait=False)
        if source is None:
            return {'camera': name, 'card_access': 'unknown', 'probing': True, 'available': False,
                    'can_delete': False, 'model': _model_of(h),
                    'reason': f'Card service search on {name} running.'}
        return _access_reply(name, h, source)

    @contextlib.contextmanager
    def _card_op(self, name: str):
        """A card list, copy or delete: refused while a firmware flash runs on the camera, and marked busy."""
        with self._cards_lock:
            flashing = self._flash_starts.get(name, 0) > 0 or self._flash_running(name)
            if not flashing:
                self._card_busy[name] = self._card_busy.get(name, 0) + 1
        if flashing:
            raise MediaError(409, f'card refused - firmware flash running on {name}. '
                                  f'Retry after the flash.')
        try:
            yield
        finally:
            with self._cards_lock:
                self._card_busy[name] -= 1

    def _flash_running(self, name: str) -> bool:
        try:
            progress = self._firmware().firmware_progress(name)
        except Exception:
            return False
        job = progress.get('job') if isinstance(progress, dict) else None
        return bool(isinstance(job, dict) and job.get('state') in ('running', 'queued', 'pushing', 'downloading')
                    or isinstance(progress, dict) and progress.get('busy'))

    def _op_media_list(self, args: dict) -> list:
        name = _need(args, 'camera')
        with self._card_op(name):
            _, entry, source = self._card_source(name)
            rows = self._card_rows(entry, _require_card(source, name))
        return [wire(i) for i in rows]

    @staticmethod
    def _card_rows(entry, source) -> list:
        rows = list(source.list() or [])
        entry.items = {i.name: i for i in rows}
        return rows

    def _card_item(self, entry, source, item_name, what: str):
        if not isinstance(item_name, str) or not item_name:
            raise MediaError(400, f'media {what}  refused - no file named. Select a listed file.')
        item = entry.items.get(item_name)
        if item is None:
            item = {i.name: i for i in self._card_rows(entry, source)}.get(item_name)
        if item is None:
            raise MediaError(404, f'media {what}  {item_name} not on the camera card. Rescan.')
        return item

    def _op_media_fetch(self, args: dict) -> str:
        name = _need(args, 'camera')
        dest = args.get('dest')
        if not isinstance(dest, str) or not os.path.isabs(dest):
            raise MediaError(400, f'media fetch  refused - dest {dest!r} is not an absolute path. '
                                  'Send the host path to write.')
        if not os.path.isdir(os.path.dirname(dest)):
            raise MediaError(400, f'media fetch  refused - folder of {dest} absent. Create the folder, then fetch.')
        if os.path.islink(dest) or os.path.isdir(dest):
            raise MediaError(409, f'media fetch  refused - {dest} is a link or a folder. Fetch to a file path.')
        with self._card_op(name):
            _, entry, source = self._card_source(name)
            source = _require_card(source, name)
            item = self._card_item(entry, source, args.get('name'), 'fetch')
            return str(source.fetch(item, Path(dest)) or dest)

    def _op_media_delete(self, args: dict) -> dict:
        name = _need(args, 'camera')
        with self._card_op(name):
            _, entry, source = self._card_source(name)
            source = _require_card(source, name)
            delete = getattr(source, 'delete', None)
            if not callable(delete) or not getattr(source, 'can_delete', False):
                raise MediaError(501, f'card delete  refused - not offered on {name}. '
                                      'Pull the card to delete files.')
            item = self._card_item(entry, source, args.get('name'), 'delete')
            delete(item)
            entry.items.pop(item.name, None)
        return {'deleted': item.name}

    def _firmware(self):
        from .firmware_ports import service_for
        return service_for(self.context)

    def _op_firmware_status(self, args: dict) -> dict:
        return self._firmware().firmware_status(_need(args, 'camera'))

    def _op_firmware_check(self, args: dict) -> dict:
        return self._firmware().firmware_check(_need(args, 'camera'))

    @contextlib.contextmanager
    def _no_card_op(self, name: str):
        """A flash request: refused while a card operation runs, else marked starting until the request returns."""
        from .firmware_ports import FirmwareOpError
        with self._cards_lock:
            busy = self._card_busy.get(name, 0) > 0
            if not busy:
                self._flash_starts[name] = self._flash_starts.get(name, 0) + 1
        if busy:
            raise FirmwareOpError(409, f'flash refused - card list, copy or delete running on {name}. '
                                       f'Flash after it ends.')
        try:
            yield
        finally:
            with self._cards_lock:
                self._flash_starts[name] -= 1

    def _op_firmware_update_server(self, args: dict) -> dict:
        name = _need(args, 'camera')
        with self._no_card_op(name):
            return self._firmware().firmware_update_server(name, args.get('kind'), args.get('confirm'))

    def _op_firmware_restore(self, args: dict) -> dict:
        name = _need(args, 'camera')
        with self._no_card_op(name):
            return self._firmware().firmware_restore(name, args.get('image'), args.get('confirm'))

    def _op_firmware_flash(self, args: dict) -> dict:
        name = _need(args, 'camera')
        with self._no_card_op(name):
            service = self._firmware()
            flash = getattr(service, 'firmware_flash', None)
            if not callable(flash):
                raise ValueError('firmware flash  not served by this bridge. Update the workspace, then restart.')
            return flash(name, args.get('image'), args.get('confirm'))

    def _op_firmware_upload(self, args: dict) -> dict:
        path = args.get('path')
        if not isinstance(path, str) or not os.path.isabs(path) or not os.path.isfile(path):
            from .firmware_ports import FirmwareOpError
            raise FirmwareOpError(400, 'firmware upload  refused - uploaded file gone. Upload it again.')
        return self._firmware().firmware_upload(_need(args, 'camera'), path, str(args.get('filename') or ''))

    def _op_firmware_progress(self, args: dict) -> dict:
        return self._firmware().firmware_progress(_need(args, 'camera'))


class _CardAccess:
    """Card discovery state of one camera object; every link_up event makes the cached result stale."""

    def __init__(self, camera):
        self.camera = camera
        self.gen = 0
        self.probed_gen: Optional[int] = None
        self.source = None
        self.items: dict = {}
        self.probe_lock = threading.Lock()
        self.probed_at = -math.inf

    def on_event(self, event: str, payload) -> None:
        if event == 'link_up':
            self.gen += 1

    def fresh(self) -> bool:
        if self.source is None or self.probed_gen != self.gen:
            return False
        return _access_of(self.source) != 'none' or time.monotonic() - self.probed_at < CARD_REPROBE_S

    def settle(self, source, gen: int) -> None:
        # A link-up during the probe leaves the result stale, so the next call probes the new link.
        self.source, self.probed_gen, self.items = source, gen, {}
        self.probed_at = time.monotonic()


def _model_of(h) -> str:
    profile = getattr(h, 'profile', None)
    name = getattr(profile, 'model', None) or getattr(profile, 'name', None)
    if not name:
        cfg = getattr(h, 'cfg', None) or {}
        name = cfg.get('model') or cfg.get('profile') if isinstance(cfg, Mapping) else None
    return str(name or '')


def _access_of(source) -> str:
    """Backend of a card source that answers, ftp or unknown; none for one that does not."""
    try:
        up = bool(source.available())
    except Exception:
        up = False
    if not up:
        return 'none'
    backend = str(getattr(source, 'backend', '') or '').lower()
    return backend if backend in CARD_BACKENDS else 'unknown'


def _reason_of(source) -> str:
    try:
        return str(source.reason())
    except Exception as e:
        return f'{type(e).__name__}: {e}'


def _has_card_target(h) -> bool:
    """True unless the camera model takes neither photos nor recordings on a card."""
    profile = getattr(h, 'profile', None)
    supports = getattr(profile, 'supports', None)
    if supports is None:
        return True
    return 'CAP' in supports or 'REC' in supports


def _no_card(model: str):
    """UnavailableCameraSource of a model with no camera card access; no connection is made."""
    source = media.UnavailableCameraSource(model)
    text = f'{model or "this model"} offers no camera card access.'
    try:
        source.reason = lambda: text
    except AttributeError:
        pass
    return source


def _access_reply(name: str, h, source) -> dict:
    access = _access_of(source)
    reply = {'camera': name, 'card_access': access, 'probing': False, 'available': access != 'none',
             'can_delete': bool(getattr(source, 'can_delete', False)) and access != 'none', 'model': _model_of(h)}
    if access == 'none':
        try:
            reply['reason'] = str(source.reason())
        except Exception:
            reply['reason'] = str(media.UnavailableCameraSource(_model_of(h), name).reason())
    return reply


def _require_card(source, name: str = ''):
    if source is None or _access_of(source) == 'none':
        reason = (source if source is not None else media.UnavailableCameraSource('', name)).reason()
        raise MediaError(501, reason)
    return source


def _armed(handle) -> Optional[bool]:
    """Armed flag of the camera's MAVLink branch state, else of the handle's vehicle; None while unknown."""
    for obj in (getattr(handle, 'camera', None), getattr(handle, 'vehicle', None)):
        fn = getattr(obj, 'armed', None)
        if not callable(fn):
            continue
        try:
            value = fn()
        except Exception:
            continue
        if value is not None:
            return bool(value)
    return None


def start_control_plane(context, params: Mapping, logger=None) -> Optional[ControlPlaneServer]:
    """Started server, or None when it fails to start; a failure logs one line."""
    cfg = control_plane_config(params)
    lg = logger or log
    server = ControlPlaneServer(context, cfg.path or None, logger=lg)
    try:
        return server.start()
    except (OSError, ControlPlaneError) as e:
        lg.error(f'control plane  {e}')
        return None


_KNOWN_ERRORS: dict = {}


def _error_class(names) -> type:
    if not _KNOWN_ERRORS:
        _KNOWN_ERRORS.update(UnsupportedError=UnsupportedError, RefusedError=RefusedError,
                             TransportError=TransportError, MediaError=MediaError)
        try:
            from .config_store import StoreWriteError
            _KNOWN_ERRORS['StoreWriteError'] = StoreWriteError
        except Exception:
            pass
        try:
            from .firmware import FirmwareError
            from .firmware_ports import FirmwareOpError
            _KNOWN_ERRORS.update(FirmwareOpError=FirmwareOpError, FirmwareError=FirmwareError, Refused=FirmwareError)
        except Exception:
            pass
        _KNOWN_ERRORS.update(ControlPlaneError=ControlPlaneError, ControlPlaneUnavailable=ControlPlaneUnavailable,
                             ControlPlaneTimeout=ControlPlaneTimeout, AiCommandError=AiCommandError)
    names = [n for n in (names or []) if isinstance(n, str)]
    for n in names:
        cls = _KNOWN_ERRORS.get(n)
        if isinstance(cls, type):
            return cls
        builtin = getattr(builtins, n, None)
        if isinstance(builtin, type) and issubclass(builtin, Exception) and builtin is not Exception:
            return builtin
    if not names:
        return ControlPlaneError
    cls = type(names[0], (ControlPlaneError,), {})
    _KNOWN_ERRORS[names[0]] = cls
    return cls


def remote_error(reply: dict) -> Exception:
    """The exception a failed reply stands for, with the remote message and a class of the remote name."""
    cls = _error_class(reply.get('error'))
    message = str(reply.get('message') or 'control plane  remote error')
    status = reply.get('status')
    if isinstance(status, int) and not isinstance(status, bool) and (
            issubclass(cls, MediaError) or cls.__name__ == 'FirmwareOpError'):
        return cls(status, message)
    if cls is AiCommandError:
        return cls(message, status if isinstance(status, int) and not isinstance(status, bool) else None)
    try:
        return cls(message)
    except Exception:
        return ControlPlaneError(message)


_MEDIA_ITEM_FIELDS = frozenset(f.name for f in dataclasses.fields(MediaItem))


class RemoteCameraSource(CameraSource):
    """The card of one camera in the bridge process: access, list, fetch and delete over the control socket."""

    def __init__(self, client: 'ControlPlaneClient', camera: str):
        self._client = client
        self.camera = camera
        self._reply: Optional[dict] = None
        self._reply_at = -math.inf

    def access(self) -> dict:
        now = time.monotonic()
        if self._reply is None or now - self._reply_at > MEDIA_ACCESS_TTL_S:
            self._reply, self._reply_at = self._client.media_access(self.camera), now
        return self._reply

    @property
    def model(self) -> str:
        return str(self.access().get('model') or '')

    @property
    def backend(self) -> str:
        value = self.access().get('card_access')
        return value if value in CARD_BACKENDS else ''

    @property
    def can_delete(self) -> bool:
        return bool(self.access().get('can_delete'))

    def available(self) -> bool:
        return bool(self.access().get('available'))

    def reason(self) -> str:
        return str(self.access().get('reason') or CameraSource.reason(self))

    def list(self) -> list:
        rows = self._client.call('media_list', {'camera': self.camera},
                                 timeout_s=max(self._client.timeout_s, MEDIA_LIST_TIMEOUT_S)) or []
        out = []
        for row in rows:
            kw = {k: v for k, v in row.items() if k in _MEDIA_ITEM_FIELDS}
            if kw.get('resolution') is not None:
                kw['resolution'] = tuple(kw['resolution'])
            out.append(MediaItem(**kw))
        return out

    def fetch(self, item, dest) -> Path:
        self._client.call('media_fetch', {'camera': self.camera, 'name': item.name, 'dest': str(dest)},
                          timeout_s=max(self._client.timeout_s, MEDIA_FETCH_TIMEOUT_S))
        return Path(dest)

    def delete(self, item) -> dict:
        return self._client.call('media_delete', {'camera': self.camera, 'name': item.name})


class RemoteMember:
    """One handle member of a camera in the bridge process; attributes are the ones the cameras op lists."""

    def __init__(self, client: 'ControlPlaneClient', camera: str, member: str, desc: dict):
        self._client = client
        self._camera = camera
        self._member = member
        self._callables = frozenset(desc.get('callables') or ())
        self._values = frozenset(desc.get('values') or ())

    def __getattr__(self, attr: str):
        if attr.startswith('_'):
            raise AttributeError(attr)
        key = f'{self._member}.{attr}'
        snapshot = _SNAPSHOT_CALLS.get((self._member, attr))
        if attr in self._callables:

            def call(*args, **kwargs):
                if snapshot is True and not args and not kwargs:
                    hit, value = self._client.snapshot_read(self._camera, key)
                    if hit:
                        return value
                return self._client.invoke(self._camera, self._member, attr, list(args), kwargs)
            call.__name__ = attr
            return call
        if attr in self._values:
            if snapshot is False:
                hit, value = self._client.snapshot_read(self._camera, key)
                if hit:
                    return value
            return self._client.invoke(self._camera, self._member, attr, read=True)
        raise AttributeError(f'{self._camera}.{self._member} has no member {attr}')

    def __repr__(self) -> str:
        return f'RemoteMember({self._camera}.{self._member})'


class RemoteHandle:
    """A camera handle of the bridge process: ``camera``, ``profile`` and ``cfg``, and the members it has."""

    def __init__(self, client: 'ControlPlaneClient', name: str, desc: dict):
        self.name = name
        self.cfg = desc.get('cfg') or {}
        self.profile = profile_from_wire(desc.get('profile'))
        for member, d in (desc.get('members') or {}).items():
            if member in HANDLE_MEMBERS:
                setattr(self, member, None if d is None else RemoteMember(client, name, member, d))


class ControlPlaneClient:
    """BridgeContext over the control socket; each call has a timeout and opens a new connection when needed."""

    def __init__(self, path: Optional[str] = None, timeout_s: float = CALL_TIMEOUT_S,
                 frames: Optional[Callable[..., Optional[Iterator]]] = None, logger=None,
                 decoded_size: Optional[Callable[[str, str], Optional[tuple]]] = None):
        self.path = resolve_socket_path(path)
        self.timeout_s = float(timeout_s)
        self.log = logger or log
        self._frames = frames
        self._decoded_size = decoded_size
        self._ids = itertools.count(1)
        self._idle: list = []
        self._lock = threading.Lock()
        self._desc: Optional[dict] = None
        self._desc_at = -math.inf
        self._handles: dict = {}
        self._profiles: dict = {}
        self._snapshot: Optional[dict] = None
        self._snapshot_at = -math.inf
        self._snapshot_max_age = DIRECT_SNAPSHOT_MAX_AGE_S
        self._snap_lock = threading.Lock()
        self._link_up: Optional[bool] = None
        self._closed = threading.Event()
        self._stream_thread: Optional[threading.Thread] = None
        self._stream_conns: set = set()
        self._media_sources: dict = {}

    def _connect(self) -> _LineReader:
        try:
            st_uid = os.stat(self.path).st_uid
        except FileNotFoundError:
            raise self._down('bridge  not running. Start skydroid_bridge.service.') from None
        except OSError:
            st_uid = None
        # A socket another user created in a shared directory would receive the camera writes.
        if st_uid is not None and st_uid not in (os.getuid(), 0):
            raise self._down(f'control socket {self.path}  owned by uid {st_uid}, expected {os.getuid()}. '
                             'Remove the file.')
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self.timeout_s)
        try:
            sock.connect(self.path)
        except FileNotFoundError:
            sock.close()
            raise self._down('bridge  not running. Start skydroid_bridge.service.') from None
        except ConnectionRefusedError:
            sock.close()
            raise self._down('bridge  not running. Start skydroid_bridge.service.') from None
        except PermissionError:
            sock.close()
            raise self._down(f'control socket {self.path}  permission denied. '
                             'Run as the user of skydroid_bridge.service.') from None
        except OSError as e:
            sock.close()
            raise self._down(f'control socket {self.path}  {e}') from None
        uid = _peer_uid(sock)
        if not peer_allowed(uid, os.getuid()):
            sock.close()
            raise self._down(f'control socket {self.path}  served by uid {uid}, expected {os.getuid()}. '
                             'Stop the process that holds it.') from None
        return _LineReader(sock)

    def _down(self, message: str) -> ControlPlaneUnavailable:
        if self._link_up is not False and not self._closed.is_set():
            self.log.warning(f'control plane  {message}')
        self._link_up = False
        return ControlPlaneUnavailable(message)

    def _up(self) -> None:
        if self._link_up is False:
            self.log.info(f'control plane  {self.path} connected')
        self._link_up = True

    def _checkout(self):
        with self._lock:
            if self._idle:
                return self._idle.pop(), True
        return self._connect(), False

    def _checkin(self, conn: _LineReader) -> None:
        with self._lock:
            if len(self._idle) < POOL_MAX and not self._closed.is_set():
                self._idle.append(conn)
                return
        conn.sock.close()

    def call(self, op: str, args: Optional[dict] = None, timeout_s: Optional[float] = None):
        """Result of one op; raises the remote exception, ControlPlaneUnavailable or ControlPlaneTimeout."""
        if self._closed.is_set():
            raise ControlPlaneUnavailable('control plane  client closed')
        timeout = self.timeout_s if timeout_s is None else float(timeout_s)
        rid = next(self._ids)
        data = encode({'id': rid, 'op': op, 'args': args or {}})
        conn, reused = self._checkout()
        try:
            conn.sock.settimeout(timeout)
            conn.sock.sendall(data)
        except OSError:
            conn.sock.close()
            if not reused:
                raise self._down(f'control socket {self.path}  closed by the bridge') from None
            # An idle connection the bridge closed fails on send, before the request was delivered.
            conn = self._connect()
            try:
                conn.sock.settimeout(timeout)
                conn.sock.sendall(data)
            except OSError:
                conn.sock.close()
                raise self._down(f'control socket {self.path}  closed by the bridge') from None
        try:
            line = conn.readline(time.monotonic() + timeout)
        except socket.timeout:
            conn.sock.close()
            raise ControlPlaneTimeout(f'bridge  no reply within {timeout:g} s. '
                                      'Check skydroid_bridge.service.') from None
        except (OSError, ControlPlaneError):
            conn.sock.close()
            raise self._down(f'control socket {self.path}  closed during {op}') from None
        if not line:
            conn.sock.close()
            raise self._down(f'control socket {self.path}  closed during {op}')
        try:
            reply = json.loads(line.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError) as e:
            conn.sock.close()
            raise ControlPlaneError(f'control plane  {op} reply not JSON: {e}') from None
        if not isinstance(reply, dict) or reply.get('id') != rid:
            conn.sock.close()
            raise ControlPlaneError(f'control plane  {op} reply id mismatch')
        self._up()
        self._checkin(conn)
        if reply.get('ok'):
            return reply.get('result')
        raise remote_error(reply)

    def invoke(self, camera: str, member: str, attr: str, args: Optional[list] = None,
               kwargs: Optional[dict] = None, read: bool = False):
        body = {'camera': camera, 'target': member, 'method': attr}
        if read:
            body['read'] = True
        else:
            body['args'] = list(args or [])
            body['kwargs'] = dict(kwargs or {})
        timeout = self.timeout_s + MEMBER_EXTRA_S.get((member, attr), 0.0)
        blocking = (kwargs or {}).get('timeout_s')
        if isinstance(blocking, (int, float)) and math.isfinite(blocking):
            timeout = max(timeout, float(blocking) + self.timeout_s)
        return self.call('action', body, timeout_s=timeout)

    def _description(self) -> dict:
        now = time.monotonic()
        if self._desc is None or now - self._desc_at > CAMERAS_TTL_S:
            desc = self.call('cameras')
            handles = {}
            for name, d in (desc.get('cameras') or {}).items():
                old = self._handles.get(name)
                same = self._desc is not None and (self._desc.get('cameras') or {}).get(name) == d
                handles[name] = old if (old is not None and same) else RemoteHandle(self, name, d)
            self._desc, self._desc_at, self._handles = desc, now, handles
        return self._desc

    def invalidate(self) -> None:
        self._desc_at = -math.inf

    def _changing(self, fn, *args, **kwargs):
        """fn(*args, **kwargs); the next camera read fetches the description again, whether fn returned or raised."""
        try:
            return fn(*args, **kwargs)
        finally:
            self.invalidate()

    @property
    def cameras(self) -> dict:
        self._description()
        return dict(self._handles)

    @property
    def config_path(self) -> str:
        return str(self._description().get('config_path') or '')

    def load_config(self) -> dict:
        return self.call('config_load')

    def node_doc(self) -> dict:
        return self.call('config_node')

    def node_write(self, values: dict) -> dict:
        return self.call('config_node_write', {'values': dict(values)})

    def camera_list(self) -> dict:
        return self.call('config_cameras')

    def camera_doc(self, name: str) -> dict:
        return self.call('config_camera', {'name': name})

    def camera_text(self, name: Optional[str] = None, node: bool = False) -> dict:
        return self.call('config_camera_text', {'name': name, 'node': bool(node)})

    def camera_write(self, name: str, values: dict) -> dict:
        return self._changing(self.call, 'config_camera_write', {'name': name, 'values': dict(values)})

    def camera_create(self, name: str, profile: str, ip: str, port=None, values=None, copy_from=None) -> dict:
        args = {'name': name, 'profile': profile, 'ip': ip, 'port': port, 'values': values, 'copy_from': copy_from}
        return self._changing(self.call, 'config_camera_create', args)

    def camera_delete(self, name: str) -> dict:
        return self._changing(self.call, 'config_camera_delete', {'name': name},
                              timeout_s=max(self.timeout_s, RELOAD_TIMEOUT_S))

    def camera_rebuild(self, name: str, profile: Optional[str] = None) -> dict:
        return self._changing(self.call, 'config_camera_rebuild', {'name': name, 'profile': profile})

    def preset_save_from(self, camera: str, name: str, include_address: bool = False, overwrite: bool = False) -> dict:
        return self.call('presets_save', {'camera': camera, 'name': name, 'include_address': bool(include_address),
                                          'overwrite': bool(overwrite)})

    def preset_apply(self, camera: str, preset: str, include_address: bool = False) -> dict:
        return self._changing(self.call, 'presets_apply', {'camera': camera, 'preset': preset,
                                                           'include_address': bool(include_address)})

    def camera_follow(self, name: str, ip: str, port=None) -> dict:
        return self._changing(self.call, 'config_camera_follow', {'name': name, 'ip': ip},
                              timeout_s=max(self.timeout_s, RELOAD_TIMEOUT_S))

    def _onboarding(self, action: str, timeout_s: Optional[float] = None, **args) -> dict:
        return self.call('config_onboarding', dict(args, action=action), timeout_s=timeout_s)

    def onboard_start(self, ip: str, **options) -> dict:
        return self._onboarding('start', max(self.timeout_s, RELOAD_TIMEOUT_S), ip=ip, **options)

    def onboard_proceed(self, id: str) -> dict:
        return self._onboarding('proceed', max(self.timeout_s, RELOAD_TIMEOUT_S), id=id)

    def onboard_confirm(self, id: str, model: str = '') -> dict:
        # The core delays the reply until the camera answers at its new address or the check times out.
        return self._changing(self._onboarding, 'confirm', ONBOARD_CONFIRM_TIMEOUT_S, id=id, model=model)

    def onboard_cancel(self, id: str) -> dict:
        return self._changing(self._onboarding, 'cancel', max(self.timeout_s, RELOAD_TIMEOUT_S), id=id)

    def onboard_state(self) -> dict:
        return self._onboarding('state')

    def reload(self) -> list:
        return list(self._changing(self.call, 'reload', timeout_s=max(self.timeout_s, RELOAD_TIMEOUT_S)) or [])

    def router_hold(self, on: bool) -> bool:
        return bool(self.call('router_hold', {'on': bool(on)}))

    def restart_camera(self, name: str) -> list:
        return list(self._changing(self.call, 'restart_camera', {'camera': name},
                                   timeout_s=max(self.timeout_s, RELOAD_TIMEOUT_S)) or [])

    def discover(self, subnets: list, timeout_s: float) -> list:
        hits = self.call('discover', {'subnets': list(subnets), 'timeout_s': float(timeout_s)},
                         timeout_s=self.timeout_s + float(timeout_s))
        return [tuple(h) for h in hits or []]

    def store_settings(self, camera: str, values: dict) -> str:
        return self.call('store_settings', {'camera': camera, 'values': values})

    def firmware_flash(self, camera: str, image, confirm) -> dict:
        return self.call('firmware_flash', {'camera': camera, 'image': image, 'confirm': confirm},
                         timeout_s=FIRMWARE_CALL_TIMEOUT_S)

    def media_folder(self) -> dict:
        return self.call('media_folder')

    def set_media_folder(self, value) -> dict:
        return self.call('set_media_folder', {'value': value})

    def services(self) -> dict:
        return self.call('service')

    def service_set(self, name: str, action: str, remote=None, **_) -> str:
        # The core reads the armed state itself.
        return self.call('service_set', {'name': name, 'action': action, 'remote': remote})

    def network(self) -> dict:
        return self.call('network')

    def network_set(self, action: str, profile=None, remote=None, **_) -> str:
        return self.call('network_set', {'action': action, 'profile': profile, 'remote': remote})

    def web_listen_set(self, bind, port, remote=None, **_) -> str:
        return self.call('web_listen_set', {'bind': bind, 'port': port, 'remote': remote})

    def set_found_address(self, ip: str, new_ip: str, profile: Optional[str] = None) -> None:
        # The core answers once the camera answers at new_ip or the check times out.
        self.call('set_found_address', {'ip': ip, 'new_ip': new_ip, 'profile': profile},
                  timeout_s=ONBOARD_CONFIRM_TIMEOUT_S)

    def profiles(self) -> dict:
        """Profile name to profiles.Profile; the bridge lists the names and this process loads the files."""
        names = self.call('profiles') or []
        out = {}
        for name in names:
            p = self._profiles.get(name)
            if p is None:
                try:
                    p = profiles.load_profile(name)
                except (OSError, ValueError) as e:
                    self.log.warning(f'profile {name}  {e}')
                    continue
                self._profiles[name] = p
            out[name] = p
        return out

    def frames(self, name: str, stream: str, rung: str = 'full') -> Optional[Iterator]:
        if self._frames is None:
            return None
        return self._frames(name, stream) if rung == 'full' else self._frames(name, stream, rung)

    def decoded_size(self, name: str, stream: str) -> Optional[tuple]:
        """(width, height) of the stream's full size preview frames; None without a running preview."""
        return self._decoded_size(name, stream) if self._decoded_size is not None else None

    def node_facts(self) -> dict:
        snap = self._fresh_snapshot()
        return dict(snap.get('node') or {})

    def status(self) -> dict:
        snap = self.call('status')
        self._store_snapshot(snap, DIRECT_SNAPSHOT_MAX_AGE_S)
        return snap

    def presets_list(self) -> list:
        return list(self.call('presets_list') or [])

    def preset_save(self, name: str, block: dict, meta: Optional[dict] = None, overwrite: bool = False,
                    suffix: bool = False) -> dict:
        return self.call('preset_save', {'name': name, 'block': block, 'meta': dict(meta or {}),
                                         'overwrite': bool(overwrite), 'suffix': bool(suffix)})

    def preset_import(self, name: str, block: dict, meta: Optional[dict] = None) -> dict:
        return self.call('preset_import', {'name': name, 'block': block, 'meta': dict(meta or {})})

    def preset_load(self, name: str) -> dict:
        reply = self.call('preset_load', {'name': name})
        return dict(reply, block=preset_text_block(name, reply.get('text')))

    def preset_delete(self, name: str) -> str:
        return self.call('preset_delete', {'name': name})

    def record_select(self, camera: str, values: dict) -> dict:
        """{card, host} the camera's bare capture and record take after values are applied and written."""
        return self.call('record_select', {'camera': camera, 'values': dict(values)})

    def media_access(self, camera: str) -> dict:
        """card_access of the camera: ftp, none or unknown, with probing, can_delete and the none reason."""
        return dict(self.call('media_access', {'camera': camera},
                              timeout_s=max(self.timeout_s, MEDIA_ACCESS_TIMEOUT_S)) or {})

    def firmware_status(self, camera: str) -> dict:
        return self.call('firmware_status', {'camera': camera}, timeout_s=max(self.timeout_s, FIRMWARE_CALL_TIMEOUT_S))

    def firmware_check(self, camera: str) -> dict:
        return self.call('firmware_check', {'camera': camera}, timeout_s=max(self.timeout_s, FIRMWARE_CALL_TIMEOUT_S))

    def firmware_update_server(self, camera: str, kind, confirm) -> dict:
        return self.call('firmware_update_server', {'camera': camera, 'kind': kind, 'confirm': confirm},
                         timeout_s=max(self.timeout_s, FIRMWARE_CALL_TIMEOUT_S))

    def firmware_restore(self, camera: str, image, confirm) -> dict:
        return self.call('firmware_restore', {'camera': camera, 'image': image, 'confirm': confirm},
                         timeout_s=max(self.timeout_s, FIRMWARE_CALL_TIMEOUT_S))

    def firmware_upload(self, camera: str, path: str, filename: str) -> dict:
        return self.call('firmware_upload', {'camera': camera, 'path': str(path), 'filename': filename},
                         timeout_s=max(self.timeout_s, FIRMWARE_CALL_TIMEOUT_S))

    def firmware_progress(self, camera: str) -> dict:
        return self.call('firmware_progress', {'camera': camera})

    def media_source(self, camera: str):
        """media.CameraSource of the camera's card, served by the bridge over this socket."""
        with self._lock:
            src = self._media_sources.get(camera)
            if src is None:
                src = RemoteCameraSource(self, camera)
                self._media_sources[camera] = src
            return src

    def _store_snapshot(self, snap, max_age: float) -> None:
        if isinstance(snap, dict):
            with self._snap_lock:
                self._snapshot, self._snapshot_at, self._snapshot_max_age = snap, time.monotonic(), max_age

    def _fresh_snapshot(self) -> dict:
        with self._snap_lock:
            snap, at, age = self._snapshot, self._snapshot_at, self._snapshot_max_age
        if snap is not None and time.monotonic() - at <= age:
            return snap
        return self.status()

    def snapshot_read(self, camera: str, key: str) -> tuple:
        """(True, value) from the latest status; (False, None) when the status lacks the key."""
        cams = self._fresh_snapshot().get('cameras') or {}
        entry = cams.get(camera)
        if not isinstance(entry, dict):
            return False, None
        errors = entry.get('errors') or {}
        if key in errors:
            raise ControlPlaneError(errors[key])
        if key in entry:
            return True, entry[key]
        return False, None

    def subscribe_status(self, hz: float = STATUS_HZ) -> Iterator[dict]:
        """Status dicts at hz from one dedicated connection until the generator is closed."""
        conn = self._connect()
        period = 1.0 / max(float(hz), 0.1)
        wait = max(self.timeout_s, 3.0 * period)
        self._stream_conns.add(conn)
        try:
            conn.sock.sendall(encode({'id': 0, 'op': 'subscribe_status', 'args': {'hz': hz}}))
            while not self._closed.is_set():
                try:
                    line = conn.readline(time.monotonic() + wait)
                except socket.timeout:
                    raise ControlPlaneTimeout(f'control plane  subscribe_status no line within {wait:g} s') from None
                except OSError:
                    raise self._down(f'control socket {self.path}  closed during subscribe_status') from None
                if not line:
                    raise self._down(f'control socket {self.path}  closed during subscribe_status')
                reply = json.loads(line.decode('utf-8'))
                if not reply.get('ok'):
                    raise remote_error(reply)
                self._up()
                yield reply.get('result')
        finally:
            self._stream_conns.discard(conn)
            conn.sock.close()

    def subscribe_pushes(self, topics) -> Iterator[dict]:
        """Pushed {topic, camera, data} lines of topics from one dedicated connection until the client closes."""
        if self._closed.is_set():
            return
        conn = self._connect()
        self._stream_conns.add(conn)
        try:
            conn.sock.sendall(encode({'id': 0, 'op': 'subscribe', 'args': {'topics': list(topics)}}))
            # Pushes come at any interval: the connection waits for the next line without a deadline.
            conn.sock.settimeout(None)
            while not self._closed.is_set():
                try:
                    line = conn.readline()
                except OSError:
                    raise self._down(f'control socket {self.path}  closed during subscribe') from None
                if not line:
                    if self._closed.is_set():
                        return
                    raise self._down(f'control socket {self.path}  closed during subscribe')
                msg = json.loads(line.decode('utf-8'))
                if 'id' in msg:
                    if not msg.get('ok'):
                        raise remote_error(msg)
                    self._up()
                    continue
                yield msg
        finally:
            self._stream_conns.discard(conn)
            conn.sock.close()

    def start_status_stream(self, hz: float = STATUS_HZ) -> None:
        """Keeps the status snapshot current from subscribe_status in a thread, reconnecting after a failure."""
        if self._stream_thread is not None:
            return
        max_age = 1.5 / max(float(hz), 0.1)

        def run():
            while not self._closed.is_set():
                try:
                    for snap in self.subscribe_status(hz):
                        self._store_snapshot(snap, max_age)
                        if self._closed.is_set():
                            break
                except Exception:
                    pass
                self._closed.wait(STREAM_RETRY_S)

        self._stream_thread = threading.Thread(target=run, name='control-plane-status', daemon=True)
        self._stream_thread.start()

    def close(self) -> None:
        self._closed.set()
        with self._lock:
            idle, self._idle = self._idle, []
        for c in idle:
            try:
                c.sock.close()
            except OSError:
                pass
        for c in list(self._stream_conns):
            try:
                c.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if self._stream_thread is not None and self._stream_thread is not threading.current_thread():
            self._stream_thread.join(timeout=2.0)
