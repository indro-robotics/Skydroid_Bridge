"""The adapter frame handles the core session, readiness, signals and exit codes of the ROS and MAVLink adapters."""

from __future__ import annotations

import argparse
import importlib
import json
import logging
import os
import signal
import socket
import sys
import threading
import time
from typing import Callable, Optional

from . import services
from .control_plane import MAX_LINE_BYTES, _peer_uid, encode, resolve_socket_path

API_VERSION = 1
RETRY_S = 1.0
HELLO_TIMEOUT_S = 5.0
EX_OK = 0
EX_RETRY = 1
EX_CONFIG = 78
LOG_FORMAT = '[%(levelname)s] [%(name)s]: %(message)s'
# build_adapter(description, session, log) returns surfaces with close() and, to carry over to a new session, resync().
BUILDERS = {
    'ros': ('skydroid_cam_bridge.bridge_node', 'build_adapter'),
    'mavlink': ('skydroid_cam_bridge.mavlink_adapter', 'build_adapter'),
}


class CoreDown(Exception):
    """The control socket of the core is absent, refuses the connection or closed it."""


class Rejected(Exception):
    """The core refused this adapter; the text is the line to print."""


class ApiMismatch(Rejected):
    def __init__(self, core_api):
        super().__init__(f'core api {core_api}, adapter api {API_VERSION}. Restart skydroid_bridge.service.')


class Session:
    """One adapter session on the control socket: hello when opened, bye when closed, EOF as a lost core."""

    # The branch builder receives the session: send() carries its requests, on_line its pushed lines, lost the end.

    def __init__(self, client: str, runs_with: dict, path: Optional[str] = None):
        self.client = client
        self.runs_with = dict(runs_with)
        self.path = path or resolve_socket_path()
        self.description: dict = {}
        self.on_line: Optional[Callable[[dict], None]] = None
        self.lost = threading.Event()
        self._sock: Optional[socket.socket] = None
        self._buf = b''
        self._send_lock = threading.Lock()
        self._reader: Optional[threading.Thread] = None

    def _readline(self) -> bytes:
        while b'\n' not in self._buf:
            if len(self._buf) > MAX_LINE_BYTES:
                raise CoreDown(f'control socket {self.path}  line over {MAX_LINE_BYTES} bytes')
            sock = self._sock
            if sock is None:
                return b''
            chunk = sock.recv(65536)
            if not chunk:
                return b''
            self._buf += chunk
        line, _, self._buf = self._buf.partition(b'\n')
        return line

    def open(self) -> dict:
        """Connects and sends hello; returns the core's description, raises CoreDown or Rejected."""
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(HELLO_TIMEOUT_S)
        try:
            sock.connect(self.path)
        except FileNotFoundError:
            sock.close()
            raise CoreDown(f'control socket {self.path} absent') from None
        except OSError as e:
            sock.close()
            raise CoreDown(f'control socket {self.path} {e.strerror or e}') from None
        uid = _peer_uid(sock)
        if uid is not None and uid not in (os.getuid(), 0):
            sock.close()
            raise Rejected(f'control socket {self.path}  served by uid {uid}, expected {os.getuid()}. '
                           'Stop the process that holds it, then restart skydroid_bridge.service.')
        self._sock = sock
        hello = {'client': self.client, 'api': API_VERSION, 'pid': os.getpid(), 'runs_with': self.runs_with}
        try:
            self.send({'id': 1, 'op': 'hello', 'args': hello})
            line = self._readline()
        except (OSError, socket.timeout) as e:
            self.close(bye=False)
            raise CoreDown(f'control socket {self.path} hello unanswered: {e}') from None
        if not line:
            self.close(bye=False)
            raise CoreDown(f'control socket {self.path} closed during hello')
        try:
            reply = json.loads(line.decode('utf-8'))
        except (UnicodeDecodeError, ValueError):
            self.close(bye=False)
            raise ApiMismatch('unknown') from None
        if not isinstance(reply, dict) or not reply.get('ok'):
            self.close(bye=False)
            message = str((reply or {}).get('message', '')) if isinstance(reply, dict) else ''
            # A core without sessions answers hello as an unknown operation.
            if 'unknown' in message and 'hello' in message:
                raise ApiMismatch(0)
            if message.startswith('hello refused - '):
                raise Rejected(f'{self.client}  {message}')
            raise Rejected(f'{self.client}  hello refused - {message}' if message else
                           f'{self.client}  hello refused. Check the skydroid_bridge.service log.')
        result = reply.get('result') if isinstance(reply.get('result'), dict) else {}
        if result.get('api') != API_VERSION:
            self.close(bye=False)
            raise ApiMismatch(result.get('api', 0))
        self.description = result
        sock.settimeout(None)
        self._reader = threading.Thread(target=self._read, name=f'{self.client}-session', daemon=True)
        self._reader.start()
        return result

    def _read(self) -> None:
        try:
            while True:
                line = self._readline()
                if not line:
                    break
                handler = self.on_line
                if handler is None or not line.strip():
                    continue
                try:
                    handler(json.loads(line.decode('utf-8')))
                except (UnicodeDecodeError, ValueError):
                    continue
        except (OSError, CoreDown):
            pass
        finally:
            self.lost.set()

    def send(self, message: dict) -> None:
        sock = self._sock
        if sock is None:
            raise CoreDown(f'control socket {self.path} closed')
        with self._send_lock:
            sock.sendall(encode(message))

    def close(self, bye: bool = True) -> None:
        sock, self._sock = self._sock, None
        if sock is None:
            return
        if bye:
            try:
                with self._send_lock:
                    sock.sendall(encode({'op': 'bye', 'args': {}}))
            except OSError:
                pass
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        sock.close()
        self.lost.set()


def run(client: str, runs_with: dict, build: Callable, stop: threading.Event, log, path: Optional[str] = None,
        notify: Callable[[str], bool] = services.sd_notify, retry_s: float = RETRY_S) -> int:
    """Holds a session with the core until stop is set and returns the exit code; READY=1 follows the first build."""
    surfaces = None
    session: Optional[Session] = None
    ready = False
    down_since: Optional[float] = None
    try:
        while not stop.is_set():
            session = Session(client, runs_with, path)
            try:
                description = session.open()
            except Rejected as e:
                log.error(str(e))
                services.write_reason(client, str(e))
                return EX_CONFIG
            except CoreDown as e:
                if down_since is None:
                    down_since = time.monotonic()
                    log.warning(f'{client}  core down, {e}; hello again every {retry_s:g} s')
                session = None
                stop.wait(retry_s)
                continue
            if down_since is not None:
                log.info(f'{client}  core back after {time.monotonic() - down_since:.0f} s')
                down_since = None
            resync = getattr(surfaces, 'resync', None)
            if callable(resync):
                resync(description, session)
            else:
                if surfaces is not None:
                    surfaces.close()
                surfaces = build(description, session, log)
            if not ready:
                notify('READY=1')
                ready = True
            while not stop.is_set() and not session.lost.wait(0.5):
                pass
            if not stop.is_set():
                log.warning(f'{client}  core down, session lost; hello again every {retry_s:g} s')
                down_since = time.monotonic()
                session.close(bye=False)
                session = None
                stop.wait(retry_s)
    finally:
        notify('STOPPING=1')
        if surfaces is not None:
            try:
                surfaces.close()
            except Exception as e:
                log.warning(f'{client}  close: {e}')
        if session is not None:
            session.close(bye=True)
    return EX_OK


def builder(client: str) -> Optional[Callable]:
    module, attr = BUILDERS[client]
    try:
        return getattr(importlib.import_module(module), attr)
    except (ImportError, AttributeError):
        return None


def ros_runs_with(env=None) -> dict:
    """The ROS domain and Local only this process runs with."""
    env = os.environ if env is None else env
    try:
        domain = int(env.get('ROS_DOMAIN_ID') or 0)
    except ValueError:
        domain = -1
    return {'domain_id': domain, 'local_only': env.get('ROS_LOCALHOST_ONLY') == '1'}


def switched_off(client: str) -> tuple:
    """The refusal line and exit status unless systemctl answers the unit enabled or not found; ('', 0) then."""
    try:
        show = services.unit_show(services.UNITS[client], ('LoadState', 'UnitFileState'))
    except services.Refused as e:
        return str(e), EX_CONFIG
    load = show.get('LoadState', '')
    if load == 'not-found' or show.get('UnitFileState', '') in services.ENABLED_STATES:
        return '', EX_OK
    if not load:
        # The switch may be on: an exit systemd restarts, so the next start reads it again.
        return (f'{client}  switch unknown - no answer from systemctl, adapter not started. '
                'Check skydroidctl status.'), EX_RETRY
    return f'{client}  off, adapter not started. Run skydroidctl {client} on.', EX_CONFIG


def main(client: str, argv=None) -> int:
    p = argparse.ArgumentParser(prog=f'skydroid_cam_bridge {client}',
                                description=f'{services.label(client)} adapter of the bridge core.')
    p.add_argument('--socket', default=None, help='control socket of the core; default is the running core')
    p.add_argument('--log-level', default='info', choices=('debug', 'info', 'warning', 'error'))
    args = p.parse_args(argv)
    logging.basicConfig(level=args.log_level.upper(), format=LOG_FORMAT)
    log = logging.getLogger(f'skydroid_cam_bridge.{client}')
    off, code = switched_off(client)
    if off:
        log.error(off)
        if code == EX_CONFIG:
            services.write_reason(client, off)
        return code
    build = builder(client)
    if build is None:
        line = f'{client}  adapter missing from this build. Run ./install.sh.'
        log.error(line)
        services.write_reason(client, line)
        return EX_CONFIG
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    runs_with = ros_runs_with() if client == 'ros' else {}
    return run(client, runs_with, build, stop, log, args.socket)


def ros_main(argv=None) -> int:
    return main('ros', argv)


def mavlink_main(argv=None) -> int:
    return main('mavlink', argv)


if __name__ == '__main__':
    roles = {'ros': ros_main, 'mavlink': mavlink_main}
    if len(sys.argv) < 2 or sys.argv[1] not in roles:
        print('usage: skydroid_cam_bridge ros|mavlink [--socket <path>]', file=sys.stderr)
        sys.exit(2)
    sys.exit(roles[sys.argv[1]](sys.argv[2:]))
