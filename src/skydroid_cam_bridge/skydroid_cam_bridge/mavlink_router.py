"""The running mavlink-router, its configuration file and the endpoint blocks the bridge manages in it.

mavlink-router v4 or later: the managed blocks carry its AllowMsgIdOut filter.
"""

from __future__ import annotations

import ipaddress
import os
import pwd
import re
import shutil
import stat
import subprocess
import tempfile
from dataclasses import dataclass, field
from typing import Callable, Iterable, Optional

from .config_store import config_root
from .services import HELPER, SYSTEMCTL, Refused

PROCESS_NAME = 'mavlink-routerd'
CONF_ENV = 'MAVLINK_ROUTERD_CONF_FILE'
DEFAULT_CONF = '/etc/mavlink-router/main.conf'
MARKER = '# managed by skydroid_bridge'
BLOCK_PREFIX = 'skydroid_'
LISTEN_ADDRESS = '127.0.0.1'
PORT_FIRST = 14580
PORT_LAST = 14679
# Listening port of a camera file without mavlink.endpoint.port.
DEFAULT_PORT = PORT_FIRST
# The ports a listening port set on the Node tab or in a camera file may take: below 1024 only root binds.
LISTEN_PORT_RANGE = (1024, 65535)
CAMERA_COMPONENT_IDS = (100, 101, 102, 103, 104, 105)
GIMBAL_COMPONENT_IDS = (154, 171, 172, 173, 174, 175)
# Ids of the messages the bridge reads, HEARTBEAT 0 to PARAM_EXT_SET 323; the managed blocks pass no other id.
HANDLED_MSG_IDS = (0, 30, 32, 33, 75, 76, 242, 281, 284, 320, 321, 323)
SECTION_KINDS = ('general', 'uartendpoint', 'udpendpoint', 'tcpendpoint')
UDP_MODES = ('normal', 'server', 'client', 'eavesdropping')
HELPER_WRITE = 'router-write'
RESTART_TIMEOUT_S = 30.0
# The one system unit the sudo rule lets the bridge restart.
SYSTEM_UNIT = 'mavlink-router.service'
RESTART_NOTICE = 'Restarts the MAVLink router; the ground station link drops for about 2 s'
# The Node tab switch of the node key mavlink.router_manage.
MANAGE_LABEL = 'Manage router file'
HAND_MANAGED = 'router file managed by hand'
# Condition and way out of a MAVLink refusal on a host without mavlink-router.
NOT_INSTALLED = 'MAVLink router not installed'
INSTALL_FIX = 'Install mavlink-router, then run ./install.sh.'
# Folder of the config root holding each router file as it was before the bridge first wrote it.
ORIGINAL_DIR = 'router'
FILE_MAX = 256 << 10
# A read under these can block on a device or return process memory; no router file lives there.
PSEUDO_ROOTS = ('/dev', '/proc', '/sys')
# A router file the operator names lies in the system folder at any depth, or directly in a user folder of the home.
SYSTEM_DIR = '/etc/mavlink-router'
USER_DIRS = ('.config/mavlink-router', '.local/share/mavlink-router')
NOT_ROUTER_FILE = 'not a .conf file in a MAVLink router folder'
# Probed beside PATH, then ~/.local/bin; the ARK-OS folder and ~/.local/bin are off the service PATH.
PROGRAM_DIRS = ('/usr/local/sbin', '/usr/local/bin', '/usr/sbin', '/usr/bin', '/sbin', '/bin', '/usr/lib/ark-os/bin')
# A router started by its unit is absent from /proc between restarts.
UNIT_DIRS = ('/etc/systemd/system', '/lib/systemd/system', '/usr/lib/systemd/system')
_HEADER = re.compile(r'\s*\[\s*([A-Za-z]+)(?:\s+([^\]]*?))?\s*\]\s*$')
_KEY = re.compile(r'\s*([A-Za-z][A-Za-z0-9_]*)\s*=\s*(.*?)\s*$')
_UNIT = re.compile(r'([A-Za-z0-9@:._\\-]+\.service)$')


@dataclass
class RouterProcess:
    """One running mavlink-routerd: its file, where that file came from, and the unit that runs it."""
    pid: int
    conf: str
    source: str            # 'arg', 'env' or 'default'
    unit: Optional[str]    # 'mavlink-router.service', None when no service runs it
    scope: Optional[str]   # 'user', 'system' or None
    uid: int
    env_readable: bool = True


def _read(path: str, mode: str = 'r'):
    try:
        with open(path, mode) as f:
            return f.read()
    except (OSError, ValueError):
        return None


def conf_from_args(args: list) -> Optional[str]:
    """The -c or --conf-file value of a mavlink-routerd command line, None when it gives none."""
    found = None
    i = 0
    while i < len(args):
        a = args[i]
        if a in ('-c', '--conf-file') and i + 1 < len(args):
            found = args[i + 1]
            i += 1
        elif a.startswith('--conf-file='):
            found = a.split('=', 1)[1]
        elif a.startswith('-c') and len(a) > 2 and not a.startswith('--'):
            found = a[2:]
        i += 1
    return found or None


def unit_from_cgroup(text: Optional[str]) -> tuple:
    """(unit, scope) from /proc/<pid>/cgroup: the service at the end of the path, user or system."""
    for line in (text or '').splitlines():
        path = line.split(':', 2)[-1].strip()
        m = _UNIT.search(path.rsplit('/', 1)[-1])
        if not m:
            continue
        return m.group(1), ('user' if '/user@' in path else 'system')
    return None, None


@dataclass
class OtherRouter:
    """A running mavlink-routerd of an account other than the bridge user or root, which the bridge does not use."""
    pid: int
    uid: int
    account: str


def account_name(uid: int) -> str:
    """The login name of uid, else the number."""
    try:
        return pwd.getpwuid(uid).pw_name
    except KeyError:
        return str(uid)


def _routerd(proc_root: str):
    """(pid, folder, argv, uid) of each mavlink-routerd under proc_root, in pid order."""
    try:
        pids = sorted(int(p) for p in os.listdir(proc_root) if p.isdigit())
    except OSError:
        return
    for pid in pids:
        base = os.path.join(proc_root, str(pid))
        raw = _read(os.path.join(base, 'cmdline'), 'rb')
        if not raw:
            continue
        argv = [a.decode('utf-8', 'replace') for a in raw.split(b'\0') if a]
        if not argv or os.path.basename(argv[0]) != PROCESS_NAME:
            continue
        try:
            uid = os.stat(base).st_uid
        except OSError:
            continue
        yield pid, base, argv, uid


def _used(uid: int) -> bool:
    # Any account can name a process mavlink-routerd and give it any file.
    return uid in (os.getuid(), 0)


def other_routers(proc_root: str = '/proc') -> list:
    """Each mavlink-routerd under proc_root that an account other than the bridge user or root runs."""
    return [OtherRouter(pid, uid, account_name(uid)) for pid, _, _, uid in _routerd(proc_root) if not _used(uid)]


def detect(proc_root: str = '/proc') -> Optional[RouterProcess]:
    """The first mavlink-routerd under proc_root that the bridge user or root runs, None when none runs."""
    for pid, base, argv, uid in _routerd(proc_root):
        if not _used(uid):
            continue
        env_raw = _read(os.path.join(base, 'environ'), 'rb')
        env = dict(item.split(b'=', 1) for item in (env_raw or b'').split(b'\0') if b'=' in item)
        conf, source = conf_from_args(argv[1:]), 'arg'
        if conf is None and env.get(CONF_ENV.encode()):
            conf, source = env[CONF_ENV.encode()].decode('utf-8', 'replace'), 'env'
        if conf is None:
            conf, source = DEFAULT_CONF, 'default'
        if not os.path.isabs(conf):
            try:
                cwd = os.readlink(os.path.join(base, 'cwd'))
            except OSError:
                cwd = '/'
            conf = os.path.normpath(os.path.join(cwd, conf))
        unit, scope = unit_from_cgroup(_read(os.path.join(base, 'cgroup')))
        return RouterProcess(pid, conf, source, unit, scope, uid, env_raw is not None)
    return None


_DETECT = detect


@dataclass
class Section:
    """One [Kind name] section: its line span (end exclusive) and its keys, lower-cased."""
    kind: str
    name: str
    start: int
    end: int
    keys: dict = field(default_factory=dict)
    managed: bool = False


def parse(text: str) -> list:
    """The sections of a router file in order; lines before the first header are not a section."""
    lines = text.splitlines()
    out: list = []
    for i, line in enumerate(lines):
        m = _HEADER.match(line)
        if m:
            if out:
                out[-1].end = i
            out.append(Section(m.group(1).lower(), (m.group(2) or '').strip(), i, len(lines)))
            continue
        if not out:
            continue
        s = line.strip()
        if s == MARKER:
            out[-1].managed = out[-1].kind == 'udpendpoint' and out[-1].name.startswith(BLOCK_PREFIX)
            continue
        k = _KEY.match(line)
        if k and not s.startswith(('#', ';')):
            out[-1].keys[k.group(1).lower()] = k.group(2)
    return out


def _port(value) -> Optional[int]:
    try:
        p = int(str(value).strip())
    except (TypeError, ValueError):
        return None
    return p if 1 <= p <= 65535 else None


def check(text: str) -> list:
    """The faults that make mavlink-routerd refuse the file, one line each; empty when it parses."""
    errs: list = []
    names: dict = {}
    managed_ports: dict = {}
    section = None
    for n, line in enumerate(text.splitlines(), 1):
        s = line.strip()
        if not s or s.startswith(('#', ';')):
            continue
        m = _HEADER.match(line)
        if m:
            section = m.group(1).lower()
            name = (m.group(2) or '').strip()
            if section not in SECTION_KINDS:
                errs.append(f'line {n}  section [{m.group(1)}] unknown. Use General, UartEndpoint, UdpEndpoint or '
                            'TcpEndpoint.')
            elif section != 'general' and not name:
                errs.append(f'line {n}  [{m.group(1)}] has no name. Give it one, such as [{m.group(1)} gcs].')
            elif section != 'general':
                if name in names:
                    errs.append(f'line {n}  endpoint {name} already defined on line {names[name]}. Rename one.')
                else:
                    names[name] = n
            continue
        if s.startswith('['):
            errs.append(f'line {n}  section header not closed. End it with ].')
            continue
        if not _KEY.match(line):
            errs.append(f'line {n}  not a key = value line. Write it as Key = Value or start it with #.')
            continue
        if section is None:
            errs.append(f'line {n}  key before the first section. Put it under [General].')
    for sec in parse(text):
        label = f'line {sec.start + 1}  {sec.name or sec.kind}'
        if sec.kind == 'udpendpoint':
            mode = sec.keys.get('mode', 'normal').strip().lower()
            if mode not in UDP_MODES:
                errs.append(f'{label} mode {sec.keys["mode"]} unknown. Use Normal or Server.')
            if 'port' in sec.keys and _port(sec.keys['port']) is None:
                errs.append(f'{label} port {sec.keys["port"]} outside 1 to 65535.')
            if mode in ('normal', 'client') and 'address' not in sec.keys:
                errs.append(f'{label} has no Address. Add an Address line.')
            if 'address' in sec.keys:
                try:
                    ipaddress.ip_address(sec.keys['address'].strip())
                except ValueError:
                    errs.append(f'{label} address {sec.keys["address"]} not an IP address. Set an IP address.')
        elif sec.kind == 'tcpendpoint':
            if 'port' in sec.keys and _port(sec.keys['port']) is None:
                errs.append(f'{label} port {sec.keys["port"]} outside 1 to 65535.')
        elif sec.kind == 'uartendpoint' and 'device' not in sec.keys:
            errs.append(f'{label} has no Device. Add a Device line.')
        if sec.managed:
            p = _port(sec.keys.get('port'))
            if p is not None and p in managed_ports:
                errs.append(f'{label} port {p} already used by {managed_ports[p]}.')
            elif p is not None:
                managed_ports[p] = sec.name
    return errs


def block_name(ip: str, port) -> str:
    """The endpoint name of the camera at ip and control port."""
    return f'{BLOCK_PREFIX}{ip}_{int(port)}'


def render_block(name: str, listen_port: int) -> list:
    # Without the filter the router sends every endpoint the whole FMU stream.
    return [f'[UdpEndpoint {name}]', MARKER, 'Mode = Normal', f'Address = {LISTEN_ADDRESS}',
            f'Port = {int(listen_port)}', 'AllowMsgIdOut = ' + ','.join(str(i) for i in HANDLED_MSG_IDS)]


def managed_blocks(text: str) -> dict:
    """{endpoint name: listening port} of the managed blocks in a router file."""
    return {s.name: _port(s.keys.get('port')) for s in parse(text) if s.managed}


def reserved_ports(text: str) -> set:
    """Ports named outside the managed blocks: endpoint ports and the TCP server port."""
    out: set = set()
    for s in parse(text):
        if s.managed:
            continue
        for key in ('port', 'tcpserverport'):
            p = _port(s.keys.get(key))
            if p is not None:
                out.add(p)
    return out


def foreign_blocks(text: str) -> list:
    """Unmanaged UdpEndpoint blocks with the bridge prefix, which the bridge never edits."""
    return [s.name for s in parse(text)
            if s.kind == 'udpendpoint' and s.name.startswith(BLOCK_PREFIX) and not s.managed]


def _block_end(lines: list, sec: Section) -> int:
    # A trailing comment or blank line belongs to the section after it, not to the managed block.
    end = min(sec.end, len(lines))
    while end > sec.start + 1 and (not lines[end - 1].strip() or
                                   (lines[end - 1].strip().startswith(('#', ';'))
                                    and lines[end - 1].strip() != MARKER)):
        end -= 1
    return end


def apply_managed(text: str, wanted: dict) -> str:
    """The file with exactly the managed blocks in wanted ({name: listening port}); other lines unchanged."""
    lines = text.splitlines()
    present = {s.name: s for s in parse(text) if s.managed}
    for sec in sorted(present.values(), key=lambda s: s.start, reverse=True):
        end = _block_end(lines, sec)
        if sec.name in wanted:
            lines[sec.start:end] = render_block(sec.name, wanted[sec.name])
            continue
        del lines[sec.start:end]
        # One blank line goes with the block, so removing blocks never piles up blank lines.
        if sec.start < len(lines) and not lines[sec.start].strip():
            del lines[sec.start]
        elif sec.start == len(lines) and lines and not lines[-1].strip():
            del lines[-1]
    for name in sorted(n for n in wanted if n not in present):
        if lines and lines[-1].strip():
            lines.append('')
        lines += render_block(name, wanted[name])
    return '\n'.join(lines) + ('\n' if lines else '')


@dataclass
class CameraWant:
    """One camera as the router assignment sees it, with the listening port and ids its camera file records."""
    ip: str
    port: int
    mavlink: bool
    listen_port: Optional[int] = None
    camera_component_id: Optional[int] = None
    gimbal_component_id: Optional[int] = None

    @property
    def name(self) -> str:
        return block_name(self.ip, self.port)


@dataclass
class Assignment:
    listen_port: int
    camera_component_id: int
    gimbal_component_id: Optional[int]


def relay_feed_ports(cameras: int = 0) -> range:
    """The loopback ports the video relay feeds of a fleet of cameras take: one block per camera, at least one block
    per camera component id."""
    from .video_manager import RELAY_FEED_PORT_BASE, RELAY_FEED_PORTS_PER_CAMERA
    # The video manager gives each camera the lowest block no other camera holds: n cameras feed the first n blocks.
    blocks = max(int(cameras or 0), len(CAMERA_COMPONENT_IDS))
    return range(RELAY_FEED_PORT_BASE, RELAY_FEED_PORT_BASE + RELAY_FEED_PORTS_PER_CAMERA * blocks)


def listen_port_refusal(port, feed: Optional[range] = None) -> str:
    """Why port cannot be a listening port, as a phrase after the port; '' for a whole number in LISTEN_PORT_RANGE
    outside the relay feed ports."""
    lo, hi = LISTEN_PORT_RANGE
    if not (isinstance(port, int) and not isinstance(port, bool) and lo <= port <= hi):
        return f'is not {lo} to {hi}'
    feed = relay_feed_ports() if feed is None else feed
    # The relay feeds bind with address reuse: a listening port among them splits the traffic without an error.
    if port in feed:
        return f'is in the video relay ports {feed[0]} to {feed[-1]}'
    return ''


# Each value assign gives a camera: the values it takes from, its line label, the Node tab field that sets it.
_ASSIGNED = (('listen_port', range(PORT_FIRST, PORT_LAST + 1), 'listening port', 'Listening port'),
             ('camera_component_id', CAMERA_COMPONENT_IDS, 'camera component id', 'Camera component id'),
             ('gimbal_component_id', GIMBAL_COMPONENT_IDS, 'gimbal component id', 'Gimbal component id'))


def assign(cameras: Iterable[CameraWant], reserved: Iterable[int] = ()) -> tuple:
    """({block name: Assignment}, [refusal lines]) for the cameras with MAVLink on.

    Each camera keeps the listening port and ids its camera file records where they are allowed and free, else takes
    the first free ones in camera order; a line names each recorded value not kept."""
    cameras = list(cameras)
    on = sorted((c for c in cameras if c.mavlink), key=lambda c: (c.ip, int(c.port)))
    feed = relay_feed_ports(len(cameras)) if on else range(0)
    reserved = set(reserved)
    taken: dict = {key: {} for key, _, _, _ in _ASSIGNED}

    def why_not(key: str, value, allowed) -> str:
        if key == 'listen_port':
            why = listen_port_refusal(value, feed)
            if why:
                return why
            if value in reserved:
                return 'is used by the router file'
        elif not (isinstance(value, int) and not isinstance(value, bool) and value in allowed):
            from .web_api import values_text
            return f'is not {values_text(allowed)}'
        return f'is used by {taken[key][value]}' if value in taken[key] else ''

    # Every recorded value is kept first, so no camera's first free value takes another camera's.
    got: dict = {c.name: {} for c in on}
    notes: dict = {c.name: [] for c in on}
    for c in on:
        for key, allowed, label, field_label in _ASSIGNED:
            want = getattr(c, key)
            if want is None:
                continue
            why = why_not(key, want, allowed)
            if why:
                notes[c.name].append((key, f'{label} {want!r} {why}', field_label))
                continue
            taken[key][want] = c.name
            got[c.name][key] = want
    out: dict = {}
    refusals: list = []
    for c in on:
        mine, missing = got[c.name], []
        for key, allowed, label, _ in _ASSIGNED:
            if key in mine:
                continue
            v = next((x for x in allowed if not why_not(key, x, allowed)), None)
            if v is None:
                missing.append(label + 's')
            else:
                mine[key] = v
                taken[key][v] = c.name
        if missing:
            for key, v in mine.items():
                taken[key].pop(v, None)
            refusals.append(f'mavlink  {c.name} refused - all {" and ".join(missing)} in use. Link one camera only.')
            continue
        for key, text, field_label in notes[c.name]:
            refusals.append(f'mavlink  {c.name} {text}; {mine[key]} assigned. Set another {field_label} on the '
                            'Node tab.')
        out[c.name] = Assignment(mine['listen_port'], mine['camera_component_id'], mine.get('gimbal_component_id'))
    return out, refusals


def run_command(argv: list, timeout_s: float = RESTART_TIMEOUT_S, stdin: Optional[str] = None) -> str:
    """Runs one command; returns its output, raises Refused with its last error line."""
    env = dict(os.environ, LC_ALL='C', LANG='C')
    # A system service has no session: systemctl --user reaches the user manager only through XDG_RUNTIME_DIR.
    if '--user' in argv and not env.get('XDG_RUNTIME_DIR'):
        env['XDG_RUNTIME_DIR'] = f'/run/user/{os.getuid()}'
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout_s, input=stdin, env=env)
    except FileNotFoundError:
        raise Refused(f'router  {argv[0]} missing.') from None
    except subprocess.TimeoutExpired:
        raise Refused(f'router  {argv[0]} no answer within {timeout_s:g} s.') from None
    if p.returncode == 0:
        return p.stdout
    last = [ln.strip() for ln in ((p.stderr or '') + '\n' + (p.stdout or '')).splitlines() if ln.strip()]
    raise Refused(f'router  {" ".join(argv[-2:])} failed: {last[-1] if last else "exit " + str(p.returncode)}')


def file_refusal(path: str) -> Optional[str]:
    """Why path cannot be a router file, as a phrase after 'is'; None for a regular file or a missing one."""
    real = os.path.realpath(path)
    if any(real == root or real.startswith(root + '/') for root in PSEUDO_ROOTS):
        return 'not a regular file'
    try:
        st = os.stat(real)
    except OSError:
        return None
    if not stat.S_ISREG(st.st_mode):
        return 'not a regular file'
    if st.st_size > FILE_MAX:
        return f'over {FILE_MAX} bytes'
    return None


def bridge_home() -> str:
    """The home folder of the user the bridge runs as."""
    try:
        return pwd.getpwuid(os.getuid()).pw_dir
    except KeyError:
        return os.path.expanduser('~')


def router_folders(home: Optional[str] = None) -> list:
    """The folders a router file the operator names may lie in, as the operator types them: the system folder and the
    user folders of home."""
    home = home or bridge_home()
    return [SYSTEM_DIR] + [os.path.join(home, d) for d in USER_DIRS]


def path_refusal(path, home: Optional[str] = None, running: Optional[str] = None) -> Optional[str]:
    """Why path cannot be a router file the operator names, as a phrase after 'is'; None for a .conf file in a router
    folder or for running, the file of the running router, itself. The real path decides, so a link or '..' in a
    router folder that leads out of it is refused."""
    if not isinstance(path, str) or not os.path.isabs(path) or not path.endswith('.conf'):
        return NOT_ROUTER_FILE
    real = os.path.realpath(path)
    if not real.endswith('.conf'):
        return NOT_ROUTER_FILE
    # The running router's folder can be the home or /etc, so only its own file counts, never one beside it.
    if real.startswith(os.path.realpath(SYSTEM_DIR) + '/') or (running and real == os.path.realpath(running)):
        return None
    if os.path.dirname(real) in {os.path.realpath(f) for f in router_folders(home)[1:]}:
        return None
    return NOT_ROUTER_FILE


def folders_text(folders: list) -> str:
    """The folders as one 'a, b or c' phrase."""
    return folders[0] if len(folders) < 2 else ', '.join(folders[:-1]) + ' or ' + folders[-1]


def program_path(home: Optional[str] = None, which: Optional[Callable[[str], Optional[str]]] = None,
                 is_program: Optional[Callable[[str], bool]] = None) -> Optional[str]:
    """The mavlink-routerd program on PATH, in a folder of PROGRAM_DIRS or in .local/bin of home; None where none is."""
    found = (which or shutil.which)(PROCESS_NAME)
    if found:
        return found
    is_program = is_program or (lambda p: os.path.isfile(p) and os.access(p, os.X_OK))
    for folder in PROGRAM_DIRS + (os.path.join(home or bridge_home(), '.local', 'bin'),):
        path = os.path.join(folder, PROCESS_NAME)
        if is_program(path):
            return path
    return None


def unit_installed(dirs: tuple = UNIT_DIRS) -> bool:
    """True where a mavlink-router.service unit file is in a system unit folder."""
    return any(os.path.exists(os.path.join(d, SYSTEM_UNIT)) for d in dirs)


def installed(home: Optional[str] = None, proc_root: str = '/proc') -> bool:
    """True where a mavlink-routerd program or a mavlink-router.service unit file is found, or a mavlink-routerd of any
    account runs."""
    return program_path(home) is not None or unit_installed() or next(_routerd(proc_root), None) is not None


def read_text(path: str) -> str:
    """The text of a regular router file of at most FILE_MAX bytes; Refused for anything else."""
    why = file_refusal(path)
    if why:
        raise Refused(f'router  {path} refused - {why}. Set Router file on the Node tab.')
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    with os.fdopen(fd) as f:
        # The path can change between the check and the open.
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise Refused(f'router  {path} refused - not a regular file. Set Router file on the Node tab.')
        text = f.read(FILE_MAX + 1)
    if len(text.encode('utf-8')) > FILE_MAX:
        raise Refused(f'router  {path} refused - over {FILE_MAX} bytes. Set Router file on the Node tab.')
    return text


def write_atomic(path: str, text: str) -> None:
    """Writes the whole file through a temporary file beside it; the previous file is kept as <path>.bak."""
    folder = os.path.dirname(os.path.abspath(path))
    mode = None
    if os.path.exists(path):
        mode = os.stat(path).st_mode & 0o7777
        shutil.copy2(path, path + '.bak')
    fd, tmp = tempfile.mkstemp(prefix='.main.conf.', dir=folder)
    try:
        with os.fdopen(fd, 'w') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        if mode is not None:
            os.chmod(tmp, mode)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def manage_switch(value) -> bool:
    """The node key mavlink.router_manage as the core and the web UI read it: absent or null is on, a bool is itself,
    any other value is off."""
    # Off is the side that writes and restarts nothing: a value the Node tab cannot show never lets the bridge write.
    return True if value is None else value is True


class MavlinkRouter:
    """The router file and restart of the running mavlink-router."""

    def __init__(self, detect: Callable[[], Optional[RouterProcess]] = detect,
                 read: Callable[[str], str] = None, write: Callable[[str, str], None] = write_atomic,
                 run: Callable[[list], str] = run_command, writable: Callable[[str], bool] = None,
                 stage_dir: Optional[str] = None, path: Optional[str] = None, original_dir: Optional[str] = None,
                 program: Callable[[], Optional[str]] = None, home: Optional[str] = None,
                 others: Callable[[], list] = None, unit: Callable[[], bool] = None):
        self._detect = detect
        self._others = others or (other_routers if detect is _DETECT else (lambda: []))
        self._home = home
        self._program = program or (lambda: program_path(home))
        self._unit = unit or (unit_installed if detect is _DETECT else (lambda: False))
        self._read = read or read_text
        self._write = write
        self._run = run
        # write_atomic creates its temporary file and the .bak in the folder.
        self._writable = writable or (lambda p: os.access(os.path.dirname(p) or '.', os.W_OK)
                                      and (not os.path.exists(p) or os.access(p, os.W_OK)))
        self._stage_dir = stage_dir
        self._original_dir = original_dir
        self.path_override = path
        # False while the router file is managed by hand: the bridge reads, writes and restarts nothing.
        self.manage = True

    def running(self) -> bool:
        return self._detect() is not None

    def path(self, proc: Optional[RouterProcess] = None) -> Optional[str]:
        """The file the node configuration names, else the file of the running router, else None."""
        if self.path_override:
            return self.path_override
        proc = proc if proc is not None else self._detect()
        return proc.conf if proc else None

    def refusal(self, proc: Optional[RouterProcess] = None, path: Optional[str] = None) -> Optional[str]:
        """The refusal line of path, by default the router file the node configuration names; None when it names none
        or one allowed."""
        path = self.path_override if path is None else path
        if not path:
            return None
        why = file_refusal(path)
        if why:
            return f'router  {path} refused - {why}. Set Router file on the Node tab.'
        proc = proc if proc is not None else self._detect()
        running = proc.conf if proc else None
        if path_refusal(path, self._home, running):
            return (f'router  {path} refused - not a .conf file in {folders_text(router_folders(self._home))}. '
                    'Set Router file on the Node tab.')
        return None

    def _held(self, action: str = '') -> None:
        """Refused while the router file is managed by hand."""
        if not self.manage:
            raise Refused(f'router  {action + " " if action else ""}refused - {HAND_MANAGED}. '
                          f'Switch {MANAGE_LABEL} on.')

    def _target(self, none: str, proc: Optional[RouterProcess] = None) -> str:
        """The router file to act on; Refused while the file is managed by hand, with none when there is no file, or
        with the refusal of the named one."""
        # Read once: the router sync thread sets the override while a web request acts on the file.
        named = self.path_override
        self._held()
        if named:
            line = self.refusal(proc, named)
            if line:
                raise Refused(line)
            return named
        proc = proc if proc is not None else self._detect()
        if not proc or not proc.conf:
            raise Refused(none)
        return proc.conf

    def status(self) -> dict:
        proc = self._detect()
        others = self._others()
        path = self.path(proc)
        # With the file managed by hand the bridge reads none of its files: a router of any account carries the link.
        running = proc is not None or (not self.manage and bool(others))
        # self._read raises for a missing file; read() returns '' for it, which would count as a file without a block.
        try:
            blocks = sorted(managed_blocks(self._read(self._target('', proc)))) if proc else None
        except (OSError, ValueError, Refused):
            blocks = None
        return {
            'running': running,
            'installed': running or bool(others) or bool(self._program()) or self._unit(),
            'manage': self.manage,
            'foreign': [{'pid': o.pid, 'account': o.account} for o in others] if self.manage else [],
            'user': account_name(os.getuid()),
            'pid': proc.pid if proc else None,
            'path': path,
            'detected_path': proc.conf if proc else None,
            'source': 'operator' if self.path_override else (proc.source if proc else None),
            'unit': proc.unit if proc else None,
            'scope': proc.scope if proc else None,
            'writable': bool(path) and self._writable(path),
            'restartable': bool(proc and proc.unit),
            'restart_notice': RESTART_NOTICE,
            'blocks': blocks,
        }

    def read(self, path: Optional[str] = None) -> str:
        path = path or self._target('router  no file - MAVLink router not running. Start mavlink-router.')
        try:
            return self._read(path)
        except FileNotFoundError:
            return ''
        except OSError as e:
            raise Refused(f'router  {path} unreadable: {e.strerror or e}.') from None

    def _original_file(self, path: str) -> str:
        folder = self._original_dir or os.path.join(str(config_root()), ORIGINAL_DIR)
        return os.path.join(folder, path.strip('/').replace('/', '_'))

    def original(self, path: Optional[str] = None) -> str:
        """The router file as it was before the bridge first wrote it, managed blocks left out."""
        path = path or self.path()
        try:
            with open(self._original_file(path)) as f:
                return f.read()
        except FileNotFoundError:
            return apply_managed(self.read(path), {})

    def _store(self, path: str, text: str) -> None:
        kept = self._original_file(path)
        if not os.path.exists(kept):
            os.makedirs(os.path.dirname(kept), exist_ok=True)
            write_atomic(kept, self.original(path))
        if self._writable(path):
            self._write(path, text)
            return
        fd, staged = tempfile.mkstemp(prefix='skydroid_router.', suffix='.conf', dir=self._stage_dir)
        try:
            with os.fdopen(fd, 'w') as f:
                f.write(text)
            os.chmod(staged, 0o644)
            self._run(['sudo', '-n', HELPER, HELPER_WRITE, path, staged])
        finally:
            try:
                os.unlink(staged)
            except OSError:
                pass

    def save(self, text: str, path: Optional[str] = None) -> str:
        """Writes the whole file after the parse check, unless it holds that text; returns its path."""
        path = path or self._target('router  save refused - MAVLink router not running. Start mavlink-router.')
        errs = check(text)
        if errs:
            raise Refused(f'router  save refused - {errs[0]}')
        text = text if text.endswith('\n') or not text else text + '\n'
        # A second write of the same text would replace the backup of the previous file.
        try:
            same = text == self.read(path)
        except Refused:
            same = False
        if not same:
            self._store(path, text)
        return path

    def restore(self) -> str:
        """Writes the original file back as stored, no managed block; returns the path written."""
        path = self._target('router  restore refused - MAVLink router not running. Start mavlink-router.')
        text = self.read(path)
        new = self.original(path)
        if new != text:
            self._store(path, new)
        return path

    def sync(self, cameras: Iterable[CameraWant]) -> dict:
        """Rewrites only the managed blocks: one per camera with MAVLink on."""
        proc = self._detect()
        path = self._target('router  refused - MAVLink router not running. Start mavlink-router.', proc)
        # An unreadable environment can hide the MAVLINK_ROUTERD_CONF_FILE the router runs with.
        if not self.path_override and proc.source == 'default' and not proc.env_readable:
            raise Refused(f'router  refused - router file of pid {proc.pid} unknown. '
                          'Set Router file on the Node tab.')
        text = self.read(path)
        errs = check(text)
        if errs:
            raise Refused(f'router  {path} refused - {errs[0]} Fix the router file on the Node tab.')
        wants, foreign = list(cameras), foreign_blocks(text)
        clash = [c for c in wants if c.mavlink and c.name in foreign]
        picks, refusals = assign([c for c in wants if c not in clash], reserved_ports(text))
        refusals += [f'mavlink  {c.name} refused - unmanaged block of that name in {path}. Delete it on the Node tab.'
                     for c in clash]
        new = apply_managed(text, {n: a.listen_port for n, a in picks.items()})
        changed = new != text
        restart_refused = None
        if changed:
            self._store(path, new)
            try:
                self.restart()
            except Refused as e:
                restart_refused = str(e)
                refusals.append(restart_refused)
        return {'path': path, 'assigned': picks, 'refusals': refusals, 'changed': changed,
                'foreign': foreign_blocks(new), 'restart_refused': restart_refused}

    def remove_all(self) -> bool:
        """Removes every managed block and restarts once when any was present."""
        path = self.path()
        if not path:
            return False
        res = self.sync([])
        if res['restart_refused']:
            raise Refused(res['restart_refused'])
        return res['changed']

    def restart(self) -> None:
        self._held('restart')
        proc = self._detect()
        if proc is None:
            raise Refused('router  restart refused - MAVLink router not running. Start mavlink-router.')
        if not proc.unit:
            raise Refused(f'router  restart refused - pid {proc.pid} runs outside a service. Restart it by hand.')
        if proc.scope == 'user':
            self._run([SYSTEMCTL, '--user', 'restart', proc.unit])
        elif proc.unit != SYSTEM_UNIT:
            raise Refused(f'router  restart refused - system unit {proc.unit} is not {SYSTEM_UNIT}. '
                          f'Run sudo systemctl restart {proc.unit}.')
        else:
            self._run(['sudo', '-n', SYSTEMCTL, 'restart', proc.unit])


def main(argv: Optional[list] = None, router: Optional[MavlinkRouter] = None, out=None) -> int:
    """Runs status [<file>], check <file> or remove [<file>] and returns the exit code. Status and remove act on <file>,
    the router file the node configuration names, else on the file of the running router."""
    import sys
    argv = sys.argv[1:] if argv is None else argv
    out = out or sys.stdout
    router = router or MavlinkRouter()
    if argv[:1] in (['status'], ['remove']) and len(argv) == 2:
        router.path_override = argv[1] or None
        argv = argv[:1]
    try:
        if argv[:1] == ['status']:
            for k, v in router.status().items():
                print(f'{k}  {v}', file=out)
            return 0
        if argv[:1] == ['check'] and len(argv) == 2:
            text = _read(argv[1])
            if text is None:
                print(f'router  {argv[1]} unreadable. Check the path.', file=out)
                return 1
            errs = check(text)
            for e in errs:
                print(e, file=out)
            return 1 if errs else 0
        if argv[:1] == ['remove']:
            router.remove_all()
            return 0
    except Refused as e:
        print(str(e), file=out)
        return 1
    print('usage: mavlink_router status [<file>] | check <file> | remove [<file>]', file=out)
    return 2


if __name__ == '__main__':
    raise SystemExit(main())
