"""This module reads bridge unit states, runs adapter switches and root helper calls, and sends readiness notices."""

from __future__ import annotations

import argparse
import importlib
import ipaddress
import math
import os
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Optional

import yaml

UNITS = {
    'core': 'skydroid_bridge.service',
    'ros': 'skydroid_ros.service',
    'mavlink': 'skydroid_mavlink.service',
    'webui': 'skydroid_webui.service',
    'socket': 'skydroid_webui.socket',
}
ADAPTERS = ('ros', 'mavlink')
LOGGED_ROLES = ('core', 'ros', 'mavlink')
LABELS = {'core': 'core', 'ros': 'ROS', 'mavlink': 'MAVLink'}
SWITCH_ACTIONS = {'on': ('enable', '--now'), 'off': ('disable', '--now'), 'restart': ('try-restart',)}
SYSTEMCTL = '/usr/bin/systemctl'
HELPER = '/usr/local/lib/skydroid_bridge/skydroid_network'
ROLE_MODULES = {
    'core': 'skydroid_cam_bridge.core',
    'ros': 'skydroid_cam_bridge.adapter',
    'mavlink': 'skydroid_cam_bridge.adapter',
    'webui': 'skydroid_cam_bridge.webui',
}
NETWORK_PROFILES = {'g30': 'Skydroid-G30', 'direct': 'Skydroid-direct'}
SWITCH_SPACING_S = 5.0
SUDO_TIMEOUT_S = 10.0
SHOW_TIMEOUT_S = 5.0
# A run longer than this ends a failure series, so a crash after a long run restarts without delay.
LONG_RUN_S = 300.0
DELAY_FIRST_S = 3.0
DELAY_MAX_S = 60.0
DOMAIN_MIN, DOMAIN_MAX = 0, 101
SHOW_KEYS = ('LoadState', 'UnitFileState', 'ActiveState', 'SubState', 'Result', 'NRestarts', 'ExecMainCode',
             'ExecMainStatus', 'MainPID', 'ActiveEnterTimestampMonotonic')
ENABLED_STATES = ('enabled', 'enabled-runtime')
BOOT_ID_FILE = '/proc/sys/kernel/random/boot_id'
_INTERFACE = re.compile(r'[A-Za-z0-9][A-Za-z0-9._-]{0,14}')
_SUDO_REFUSAL = re.compile(r'^sudo: |is not allowed to execute|not in the sudoers file', re.M)
_NOT_INSTALLED = re.compile(r'not found|does not exist|not loaded', re.I)
_EX_IMPORT = 3
_EX_ROS_KEY = 4


class Refused(Exception):
    """A refusal or failure whose text is the printed line."""


def env_value(name: str) -> Optional[str]:
    """The value of environment variable name, or None; refused when running as root."""
    value = os.environ.get(name) or None
    if value is not None and os.geteuid() == 0:
        raise Refused(f'{name}  refused as root. Unset it.')
    return value


def systemctl() -> str:
    return env_value('SKYDROID_SYSTEMCTL') or SYSTEMCTL


def label(name: str) -> str:
    return LABELS.get(name, name)


def switch_argv(name: str, action: str, command: str = SYSTEMCTL) -> list:
    """The exact argv the sudoers drop-in grants for one adapter switch."""
    return [command, '--no-block', *SWITCH_ACTIONS[action], UNITS[name]]


def _c_env() -> dict:
    # sudo and systemctl refusals are matched in the C locale.
    return dict(os.environ, LC_ALL='C', LANG='C')


def _last_line(text: str) -> str:
    lines = [ln.strip() for ln in (text or '').splitlines() if ln.strip()]
    return lines[-1] if lines else ''


def is_loopback(remote) -> bool:
    """True for a loopback client address, and for a local requester that gives none."""
    if not remote:
        return True
    try:
        addr = ipaddress.ip_address(str(remote).split('%', 1)[0])
    except ValueError:
        return False
    mapped = getattr(addr, 'ipv4_mapped', None)
    return bool((mapped or addr).is_loopback)


def check_adapter(name) -> str:
    if name not in ADAPTERS:
        raise Refused(f'service  {name} refused - not an adapter. Switch ros or mavlink.')
    return name


def check_action(name: str, action) -> str:
    if action not in SWITCH_ACTIONS:
        raise Refused(f'{name}  {action} refused - not an action. Use on, off or restart.')
    return action


def armed_refusal(name: str, action: str) -> Refused:
    what = f'switch {label(name)} off' if action == 'off' else f'restart {label(name)}'
    return Refused(f'{name}  {action} refused - vehicle armed. Disarm, then {what}.')


def run_switch(name: str, action: str, timeout_s: float = SUDO_TIMEOUT_S) -> None:
    """Runs one adapter switch through sudo -n; raises Refused with the line to print."""
    argv = ['sudo', '-n', *switch_argv(check_adapter(name), check_action(name, action), systemctl())]
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout_s, env=_c_env(),
                           stdin=subprocess.DEVNULL)
    except FileNotFoundError:
        raise Refused(f'{name}  switch refused - sudo missing. Install sudo, then run ./install.sh again.') from None
    except subprocess.TimeoutExpired:
        raise Refused(f'{name}  switch failed - no answer within {timeout_s:g} s. Check skydroidctl status.') from None
    if p.returncode == 0:
        return
    if _SUDO_REFUSAL.search(p.stderr or ''):
        raise Refused(f'{name}  switch refused - no permission for {UNITS[name]}. Run ./install.sh again.')
    if _NOT_INSTALLED.search(p.stderr or ''):
        raise Refused(f'{name}  switch failed - {UNITS[name]} not installed. Run ./install.sh.')
    raise Refused(f'{name}  switch failed - {_last_line(p.stderr) or f"exit {p.returncode}"}')


class _Spaced:
    """Requests of one key at most every SWITCH_SPACING_S."""

    def __init__(self, clock: Callable[[], float], run: Callable):
        self._clock = clock
        self._run = run
        self._last: dict = {}
        self._lock = threading.Lock()

    def _too_soon(self, key: str) -> Optional[tuple]:
        """(seconds since the last request of key, seconds to wait) inside the spacing; None records this request."""
        with self._lock:
            now = self._clock()
            last = self._last.get(key)
            if last is not None and now - last < SWITCH_SPACING_S:
                return int(now - last), max(1, math.ceil(SWITCH_SPACING_S - (now - last)))
            self._last[key] = now
        return None


class Switcher(_Spaced):
    """Adapter switches from the web UI with their refusals in order; one switch per unit every 5 s."""

    def __init__(self, clock: Callable[[], float] = time.monotonic, run: Callable[[str, str], None] = run_switch):
        super().__init__(clock, run)

    def set(self, name, action, remote=None, armed: Optional[bool] = None, requester: str = 'web') -> str:
        """Switches the adapter; returns the log line, raises Refused with the refusal line."""
        check_adapter(name)
        check_action(name, action)
        if action in ('off', 'restart') and armed is True:
            raise armed_refusal(name, action)
        soon = self._too_soon(name)
        if soon:
            raise Refused(f'{name}  switch refused - switched {soon[0]} s ago. Switch again in {soon[1]} s.')
        self._run(name, action)
        return f'{name}  {action}, requested by {requester}' + (f' from {remote}' if remote else '')


def unit_show(unit: str, keys=SHOW_KEYS) -> dict:
    """systemctl show of one unit as a dict; empty when systemctl cannot answer."""
    try:
        p = subprocess.run([systemctl(), 'show', unit, '-p', ','.join(keys)], capture_output=True, text=True,
                           timeout=SHOW_TIMEOUT_S, env=_c_env(), stdin=subprocess.DEVNULL)
    except (OSError, subprocess.SubprocessError):
        return {}
    out = {}
    for line in p.stdout.splitlines():
        key, sep, value = line.partition('=')
        if sep:
            out[key] = value
    return out


def _int(text, default: int = 0) -> int:
    try:
        return int(str(text).strip())
    except (TypeError, ValueError):
        return default


def _refused_off(role: str, show: dict) -> bool:
    # A start refused while the switch is off is no failure; run.sh matches the same reason head.
    return show.get('ExecMainStatus', '') == '78' and read_reason(role).startswith(f'{role}  off, adapter not started.')


def unit_state(role: str, clock: Callable[[], float] = time.monotonic) -> dict:
    """State of one unit: installed, enabled, active state, the derived state word, restarts, exit and age."""
    unit = UNITS[role]
    show = unit_show(unit)
    load = show.get('LoadState', '')
    active = show.get('ActiveState', '') or 'unknown'
    installed = bool(show) and load not in ('', 'not-found')
    enabled = show.get('UnitFileState', '') in ENABLED_STATES
    if not installed:
        state = 'absent'
    elif active == 'failed' and not (role in ADAPTERS and not enabled and _refused_off(role, show)):
        state = 'failed'
    elif active in ('activating', 'reloading'):
        state = 'starting'
    elif active == 'deactivating':
        state = 'stopping'
    elif active == 'active':
        state = 'running'
    else:
        state = 'stopped'
    entered_us = _int(show.get('ActiveEnterTimestampMonotonic'), 0)
    since = round(max(0.0, clock() - entered_us / 1e6), 1) if active == 'active' and entered_us > 0 else None
    return {
        'unit': unit, 'installed': installed, 'enabled': enabled,
        'active': active, 'sub': show.get('SubState', ''), 'state': state,
        'restarts': _int(show.get('NRestarts'), 0), 'exit_status': show.get('ExecMainStatus', ''),
        'exit_code': show.get('ExecMainCode', ''), 'main_pid': _int(show.get('MainPID'), 0), 'since_s': since,
    }


def workspace() -> Path:
    from .headless import workspace_root
    return workspace_root()


def run_logs() -> Path:
    return Path(env_value('SKYDROID_RUN_LOGS') or workspace() / 'run_logs')


def role_dir(role: str) -> Path:
    """run_logs/services/<unit name> of a role, where run.sh writes its logs, exits and reason files."""
    return run_logs() / 'services' / UNITS[role][:-len('.service')]


def boot_id() -> str:
    try:
        with open(env_value('SKYDROID_BOOT_ID_FILE') or BOOT_ID_FILE, encoding='ascii') as f:
            return f.read().strip()
    except OSError:
        return ''


def parse_exit(line: str) -> Optional[dict]:
    """One exits line of run.sh --exited as a dict, None for a line that is not key=value pairs."""
    out = {}
    for part in line.split():
        key, sep, value = part.partition('=')
        if not sep:
            return None
        out[key] = value
    return out or None


def read_exits(role: str) -> list:
    try:
        text = (role_dir(role) / 'exits').read_text(encoding='utf-8', errors='replace')
    except OSError:
        return []
    return [e for e in (parse_exit(ln) for ln in text.splitlines()) if e]


def is_failure(entry: dict) -> bool:
    result = entry.get('result', '')
    if result:
        return result != 'success'
    return entry.get('status', '') not in ('', '0')


def failure_series(entries: list, boot: str) -> list:
    """The trailing failed runs of this boot, oldest first; a success, a long run or another boot ends it."""
    series = []
    for e in reversed(entries):
        if e.get('boot') != boot or not is_failure(e):
            break
        run_s = _int(e.get('run_s'), -1)
        if run_s > LONG_RUN_S:
            break
        series.append(e)
    series.reverse()
    return series


def delay_s(failures: int) -> float:
    """Wait before the next start: none after no failure, then 3 s doubling up to 60 s."""
    if failures <= 0:
        return 0.0
    return min(DELAY_MAX_S, DELAY_FIRST_S * 2 ** (failures - 1))


def exit_words(entry: dict) -> str:
    status = entry.get('status', '') or '?'
    if entry.get('code') in ('killed', 'dumped'):
        return f'signal {status}'
    return f'exit {status}'


def start_plan(role: str, boot: Optional[str] = None) -> dict:
    """The next start of a role: its number in the failure series, the delay and the first log to keep."""
    series = failure_series(read_exits(role), boot_id() if boot is None else boot)
    plan = {'start': len(series) + 1, 'delay_s': delay_s(len(series)), 'after': '', 'keep': ''}
    if series:
        plan['after'] = exit_words(series[-1])
        plan['keep'] = series[0].get('log', '')
    return plan


def start_line(role: str, plan: dict) -> str:
    return f'{role}  start {plan["start"]} after {plan["after"]}, delay {plan["delay_s"]:g} s'


def read_reason(role: str) -> str:
    try:
        return _last_line((role_dir(role) / 'reason').read_text(encoding='utf-8', errors='replace'))
    except OSError:
        return ''


def write_reason(role: str, text: str) -> None:
    """Records the reason a start ended with exit 78."""
    try:
        d = role_dir(role)
        d.mkdir(parents=True, exist_ok=True)
        tmp = d / f'.reason.{os.getpid()}'
        tmp.write_text(text.rstrip('\n') + '\n', encoding='utf-8')
        os.replace(tmp, d / 'reason')
    except OSError:
        pass


def listen_address() -> str:
    """The address the web UI socket listens on, empty when the socket unit is not installed."""
    show = unit_show(UNITS['socket'], ('LoadState', 'Listen'))
    if show.get('LoadState', 'not-found') == 'not-found':
        return ''
    return show.get('Listen', '').split(' ', 1)[0]


def report(clock: Callable[[], float] = time.monotonic) -> dict:
    """Per unit state, the delay of a pending start and the reason of a failed one."""
    units = {}
    boot = boot_id()
    for role in LOGGED_ROLES:
        st = unit_state(role, clock)
        plan = start_plan(role, boot)
        st['delay'] = plan if plan['delay_s'] > 0 and st['state'] in ('starting', 'failed') else None
        st['reason'] = read_reason(role) if st['state'] == 'failed' else ''
        units[role] = st
    socket_state = unit_state('socket', clock)
    socket_state['listen'] = listen_address() if socket_state['installed'] else ''
    units['socket'] = socket_state
    return {'units': units}


def ros_keys(flat: dict) -> tuple:
    """(domain id, local only) from the node keys ros.domain_id and ros.local_only; Refused names a bad value."""
    from .headless import flag
    raw = flat.get('ros.domain_id')
    if raw is None:
        domain = DOMAIN_MIN
    elif isinstance(raw, int) and not isinstance(raw, bool):
        domain = raw
    elif isinstance(raw, str) and raw.strip().isdigit():
        domain = int(raw.strip())
    else:
        raise Refused(f'ros.domain_id  {raw} refused - not a whole number. Set ROS domain in the ROS section.')
    if not DOMAIN_MIN <= domain <= DOMAIN_MAX:
        raise Refused(f'ros.domain_id  {domain} refused - outside {DOMAIN_MIN} to {DOMAIN_MAX}.')
    try:
        local = flag(flat.get('ros.local_only'), False)
    except ValueError:
        raise Refused(f'ros.local_only  {flat.get("ros.local_only")} refused - not true or false. '
                      'Set Local only in the ROS section.') from None
    return domain, local


def node_ros_keys(source) -> tuple:
    """(domain, local only, why unreadable) from node.yaml or a legacy fleet file; the defaults when unreadable."""
    from .headless import flatten, read_fleet_file
    path = Path(str(source))
    try:
        # A legacy file removed after its split reads the node file of the default config folder.
        if not path.is_dir() and not path.is_file():
            from .config_store import config_root
            path = config_root()
        if path.is_dir():
            node = path / 'node.yaml'
            if not node.is_file():
                return DOMAIN_MIN, False, ''
            doc = yaml.safe_load(node.read_text(encoding='utf-8')) or {}
            if not isinstance(doc, dict):
                raise ValueError(f'{node}  not a mapping')
            flat = flatten(doc)
        else:
            flat = read_fleet_file(str(path))
    except Exception as e:
        return DOMAIN_MIN, False, str(e) or type(e).__name__
    domain, local = ros_keys(flat)
    return domain, local, ''


def ros_words(domain: int, local: bool) -> str:
    return f'domain {domain}, local only {"on" if local else "off"}'


def env_lines(domain: int, local: bool) -> list:
    return [f'export ROS_DOMAIN_ID={domain}', f'export ROS_LOCALHOST_ONLY={1 if local else 0}']


def process_ros_env(pid: int) -> Optional[tuple]:
    """(domain, local only) a running process was started with, None when its environment is unreadable."""
    try:
        with open(f'/proc/{int(pid)}/environ', 'rb') as f:
            raw = f.read()
    except (OSError, ValueError):
        return None
    env = dict(item.split(b'=', 1) for item in raw.split(b'\0') if b'=' in item)
    domain = _int(env.get(b'ROS_DOMAIN_ID', b'0').decode('ascii', 'replace'), -1)
    return domain, env.get(b'ROS_LOCALHOST_ONLY', b'') == b'1'


def _profile(profile) -> str:
    if profile not in NETWORK_PROFILES:
        raise Refused(f'network  profile {profile} refused - not a camera profile. Use g30 or direct.')
    return profile


def network_argv(action, profile=None, interface=None, subnet=None, address=None, client=None,
                 force: bool = False) -> list:
    """Arguments of the root helper for one camera network change, each value checked before it is passed."""
    if action in ('up', 'down'):
        argv = [action, _profile(profile)]
        if client:
            try:
                argv += ['--client', str(ipaddress.ip_address(str(client)))]
            except ValueError:
                raise Refused(f'network  client {client} refused - not an IP address.') from None
        return argv + (['--force'] if force else [])
    if action != 'update':
        raise Refused(f'network  {action} refused - not an action. Use up, down or update.')
    argv = ['update']
    if interface is not None:
        if not _INTERFACE.fullmatch(str(interface)):
            raise Refused(f'network  interface {interface} refused - not a network port name. '
                          'Use a port name that ip link lists.')
        argv += ['--interface', str(interface)]
    if subnet is not None:
        try:
            argv += ['--subnet', str(ipaddress.IPv4Network(str(subnet), strict=True))]
        except ValueError:
            raise Refused(f'network  subnet {subnet} refused - not an IPv4 network such as 192.168.144.0/24.') from None
    if address is not None:
        try:
            argv += ['--address', str(ipaddress.IPv4Interface(str(address)))]
        except ValueError:
            raise Refused(f'network  address {address} refused - not an IPv4 address with a prefix such as '
                          '192.168.144.60/24.') from None
    if len(argv) == 1:
        raise Refused('network  update refused - nothing to change. Give an interface, subnet or address.')
    return argv


def web_listen_argv(bind, port) -> list:
    try:
        addr = str(ipaddress.IPv4Address(str(bind)))
    except ValueError:
        raise Refused(f'web.bind  {bind} refused - not an IPv4 address. '
                      'Use 0.0.0.0 or one address of this host.') from None
    p = _int(port, -1)
    if isinstance(port, bool) or not 1 <= p <= 65535:
        raise Refused(f'web.port  {port} refused - outside 1 to 65535.')
    return ['web-listen', addr, str(p)]


def run_helper(argv: list, timeout_s: float = 60.0) -> str:
    """Runs the root helper with sudo -n; returns its output, raises Refused with its refusal line."""
    try:
        p = subprocess.run(['sudo', '-n', HELPER, *argv], capture_output=True, text=True, timeout=timeout_s,
                           env=_c_env(), stdin=subprocess.DEVNULL)
    except FileNotFoundError:
        raise Refused('network  refused - sudo missing. Install sudo, then run ./install.sh again.') from None
    except subprocess.TimeoutExpired:
        raise Refused(f'network  {argv[0]} failed - no answer within {timeout_s:g} s.') from None
    if p.returncode == 0:
        return p.stdout
    if _SUDO_REFUSAL.search(p.stderr or ''):
        raise Refused('network  refused - no permission for skydroid_network. Run ./install.sh again.')
    raise Refused(_last_line(p.stderr) or _last_line(p.stdout) or f'network  {argv[0]} failed, exit {p.returncode}')


def parse_network(text: str) -> dict:
    """The terse listing of the root helper as profiles, the wired port and the camera subnet."""
    out: dict = {'profiles': {}, 'port': None, 'subnet': ''}
    for line in (text or '').splitlines():
        cells = line.split('\t')
        if cells[0] == 'profile' and len(cells) >= 10:
            out['profiles'][cells[1]] = dict(zip(('uuid', 'origin', 'state', 'port', 'method', 'address',
                                                  'autoconnect', 'default_route'), cells[2:10]))
        elif cells[0] == 'port' and len(cells) >= 2:
            out['port'] = dict(zip(('name', 'active_uuid', 'active_name'), cells[1:4]))
        elif cells[0] == 'subnet' and len(cells) >= 2:
            out['subnet'] = cells[1]
    return out


class HostOps(_Spaced):
    """Camera network and web address changes through the root helper, with the refusals of the switches."""

    def __init__(self, clock: Callable[[], float] = time.monotonic, run: Callable[[list], str] = run_helper):
        super().__init__(clock, run)

    def _space(self, kind: str) -> None:
        soon = self._too_soon(kind)
        if soon:
            raise Refused(f'{kind}  change refused - changed {soon[0]} s ago. Change again in {soon[1]} s.')

    def network(self) -> dict:
        return parse_network(self._run(['list', '--terse']))

    def network_set(self, action, profile=None, interface=None, subnet=None, address=None, remote=None,
                    armed: Optional[bool] = None, force: bool = False) -> str:
        argv = network_argv(action, profile, interface, subnet, address,
                            client=None if is_loopback(remote) else remote, force=force)
        if action in ('up', 'down') and armed is True:
            raise Refused(f'network  {NETWORK_PROFILES[profile]} {action} refused - vehicle armed. '
                          f'Disarm, then bring {NETWORK_PROFILES[profile]} {action} again.')
        self._space('network')
        self._run(argv)
        what = f'{NETWORK_PROFILES[profile]} {action}' if action in ('up', 'down') else 'update'
        return f'network  {what}, requested from {remote or "this host"}'

    def web_listen_set(self, bind, port, remote=None) -> str:
        argv = web_listen_argv(bind, port)
        self._space('web')
        self._run(argv)
        return f'web  listening {argv[1]}:{argv[2]}, requested from {remote or "this host"}'


def sd_notify(state: str, env=None) -> bool:
    """Sends one notice to the service manager; False when the process runs outside a notify unit."""
    path = (os.environ if env is None else env).get('NOTIFY_SOCKET', '')
    if not path:
        return False
    addr = '\0' + path[1:] if path.startswith('@') else path
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_CLOEXEC) as s:
            s.connect(addr)
            s.sendall(state.encode('utf-8'))
        return True
    except OSError:
        return False


def start_check(role: str, root: str, out=None, err=None) -> int:
    """The checks run.sh makes before it starts a role; key=value lines on out, printed lines on err."""
    out = out or sys.stdout
    err = err or sys.stderr
    module = ROLE_MODULES[role]
    try:
        importlib.import_module(module)
    except Exception as e:
        print(f'import  {module}: {type(e).__name__}: {e}', file=err)
        return _EX_IMPORT
    if role == 'ros':
        try:
            domain, local, why = node_ros_keys(root)
        except Refused as e:
            print(str(e), file=err)
            print(f'reason={e}', file=out)
            return _EX_ROS_KEY
        print(f'ros  {ros_words(domain, local)}' + (f', node file unreadable: {why}' if why else ''), file=err)
        print(f'domain={domain}', file=out)
        print(f'local={1 if local else 0}', file=out)
    if role in LOGGED_ROLES:
        plan = start_plan(role)
        if plan['delay_s'] > 0:
            print(start_line(role, plan), file=err)
        print(f'delay={plan["delay_s"]:g}', file=out)
        print(f'keep={plan["keep"]}', file=out)
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog='python3 -m skydroid_cam_bridge.services',
                                description='Checks run.sh makes before it starts a service role.')
    sub = p.add_subparsers(dest='command', required=True)
    s = sub.add_parser('start-check', help='entry import, ROS keys and start delay of one role')
    s.add_argument('role', choices=sorted(ROLE_MODULES))
    s.add_argument('root', help='config folder, or a legacy cameras.yaml')
    args = p.parse_args(argv)
    try:
        return start_check(args.role, args.root)
    except Refused as e:
        print(str(e), file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
