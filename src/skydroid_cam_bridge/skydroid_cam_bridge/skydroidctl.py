"""The skydroidctl command reports and switches the bridge services and passes camera commands to tools.cli."""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time
from pathlib import Path
from typing import Optional

import yaml

from . import control_plane as cp
from . import services

OWN = ('status', 'ros', 'mavlink', 'armed', 'logs', 'router-endpoints')
VALUE_OPTIONS = ('--socket', '--timeout')
EXIT_OK, EXIT_REFUSED, EXIT_USAGE = 0, 1, 2
SWITCH_WAIT_S = 30.0
POLL_S = 0.5
SETUP_LOG = re.compile(r'^(\d+)_(install|update|uninstall)_.*\.log$')
CAMERA_COMMANDS = ('watch, config show|validate|reload|set, discover, settings, ptz, rate, angle, zoom, capture, '
                   'record, center, down, stop, reboot, network-reset')


def command_of(argv: list) -> Optional[str]:
    """The first word of argv that is neither a global option nor its value."""
    skip = False
    for word in argv:
        if skip:
            skip = False
        elif word in VALUE_OPTIONS:
            skip = True
        elif not word.startswith('-'):
            return word
    return None


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog='skydroidctl', description='States and switches of the skydroid_bridge services, and camera commands.',
        epilog=f'Camera commands: {CAMERA_COMMANDS}; skydroidctl <command> --help describes each. '
               'Exit codes: 0 done, 1 refused or failed, 2 usage error or control socket unreachable.')
    p.add_argument('--socket', help='control socket path; default is the socket of the running core')
    p.add_argument('--json', action='store_true', help='print status and armed as JSON')
    p.add_argument('--timeout', type=float, default=cp.CALL_TIMEOUT_S, help='seconds per request to the core')
    sub = p.add_subparsers(dest='command', metavar='command')
    sub.add_parser('status', help='state of every service unit, then the table of cameras')
    r = sub.add_parser('ros', help='ROS adapter: state, or on, off, restart, env')
    r.add_argument('action', nargs='?', choices=('on', 'off', 'restart', 'env'))
    m = sub.add_parser('mavlink', help='MAVLink adapter: state, or on, off, restart')
    m.add_argument('action', nargs='?', choices=('on', 'off', 'restart'))
    sub.add_parser('armed', help='armed, disarmed or unknown, as the core reads the autopilot')
    lg = sub.add_parser('logs', help='latest log of a kind')
    lg.add_argument('kind', choices=('setup',))
    e = sub.add_parser('router-endpoints', help='mavlink-router endpoint block per camera with MAVLink on')
    e.add_argument('--config-dir', help='config folder of the bridge; default is the service user\'s')
    return p


def config_dir() -> Path:
    """The config folder of the bridge: node.yaml and cameras/."""
    from .config_store import config_root
    return Path(config_root())


class Core:
    """Reads of the running core over its control socket; every read answers None while the core is down."""

    def __init__(self, path: Optional[str], timeout_s: float):
        self.path = path
        self.timeout_s = timeout_s
        self.why = ''
        self._client: Optional[cp.ControlPlaneClient] = None

    def call(self, op: str):
        try:
            if self._client is None:
                self._client = cp.ControlPlaneClient(self.path, timeout_s=self.timeout_s)
            return self._client.call(op)
        except cp.ControlPlaneError as e:
            self.why = str(e)
            return None
        except Exception as e:
            self.why = f'control plane  {op} refused: {e}'
            return None

    def armed(self) -> Optional[bool]:
        """True when any camera reads the vehicle armed, False when one reads it disarmed and none armed."""
        snap = self.call('status')
        values = [entry.get('vehicle.armed') for entry in ((snap or {}).get('cameras') or {}).values()
                  if isinstance(entry, dict)]
        if any(v is True for v in values):
            return True
        if any(v is False for v in values):
            return False
        return None

    def close(self) -> None:
        if self._client is not None:
            self._client.close()


def state_words(u: dict, plan: Optional[dict] = None) -> str:
    """The state of a unit after its subject: active 41 s, starting, failed, exit 1, stopped."""
    state = u['state']
    if state == 'running':
        words = 'active' + (f' {u["since_s"]:.0f} s' if u.get('since_s') is not None else '')
        if u.get('restarts'):
            words += f', {u["restarts"]} restarts'
        return words
    if state == 'starting' and plan and plan.get('delay_s'):
        return f'starting, start {plan["start"]} after {plan["after"]}, delay {plan["delay_s"]:g} s'
    if state == 'failed':
        status = u.get('exit_status') or '?'
        return f'failed, {"signal" if u.get("exit_code") in ("killed", "dumped") else "exit"} {status}'
    return state


def core_lines(u: dict, snap: Optional[dict]) -> list:
    if not u['installed']:
        return ['core  not installed', 'FIX: ./install.sh']
    if u['state'] == 'running':
        lines = ['core  active' + (f', {u["restarts"]} restarts' if u.get('restarts') else '')]
    else:
        lines = [f'core  {state_words(u, services.start_plan("core") if u["state"] == "starting" else None)}']
    if u['state'] == 'running' and snap is not None:
        cams = [e for e in (snap.get('cameras') or {}).values() if isinstance(e, dict)]
        linked = sum(1 for e in cams if isinstance(e.get('camera.state'), dict) and e['camera.state'].get('connected'))
        lines[0] += f', {linked} of {len(cams)} cameras linked'
        refused = (snap.get('node') or {}).get('fleet_refused')
        if refused:
            lines.append(str(refused))
    elif u['state'] == 'failed':
        lines.append(services.read_reason('core') or 'FIX: sudo systemctl restart skydroid_bridge.service')
    elif u['state'] == 'stopped':
        lines.append('FIX: sudo systemctl start skydroid_bridge.service')
    return lines


def router_missing() -> bool:
    """True where no mavlink-routerd program, mavlink-router.service unit file or mavlink-routerd process is found."""
    from .mavlink_router import installed
    return not installed()


def router_refusal(subject: str, action: str = '') -> str:
    from .mavlink_router import INSTALL_FIX, NOT_INSTALLED
    return f'{subject}  {action + " " if action else ""}refused - {NOT_INSTALLED}. {INSTALL_FIX}'


def adapter_lines(name: str, u: dict, extra: str = '') -> list:
    if not u['installed']:
        # The installer skips the MAVLink adapter on a host without mavlink-router.
        if name == 'mavlink' and router_missing():
            return [f'{name}  not installed, no MAVLink router', 'FIX: install mavlink-router, then ./install.sh']
        return [f'{name}  not installed', 'FIX: ./install.sh']
    on = 'on' if u['enabled'] else 'off'
    plan = services.start_plan(name) if u['state'] == 'starting' else None
    words = '' if u['state'] == 'stopped' and not u['enabled'] else f', {state_words(u, plan)}'
    lines = [f'{name}  {on}{words}{extra}']
    if u['state'] == 'failed':
        reason = services.read_reason(name)
        lines.append(reason or f'FIX: skydroidctl {name} on')
    return lines


def web_lines(u: dict) -> list:
    if not u['installed']:
        return ['web UI  not installed', 'FIX: ./install.sh']
    if u['state'] == 'running':
        address = services.listen_address()
        return [f'web UI  listening {address}' if address else 'web UI  listening']
    return [f'web UI  socket {u["state"]}', 'FIX: sudo systemctl restart skydroid_webui.socket']


def cmd_status(args, core: Core, out, err) -> int:
    report = services.report()
    units = report['units']
    snap = core.call('status') if units['core']['state'] == 'running' else None
    if args.json:
        print(json.dumps({'units': units, 'status': cp.wire(snap)}, separators=(',', ':')), file=out)
        return EXIT_OK
    lines = core_lines(units['core'], snap)
    for name in services.ADAPTERS:
        lines += adapter_lines(name, units[name])
    lines += web_lines(units['socket'])
    print('\n'.join(lines), file=out)
    if snap is not None:
        from .tools.cli import STATUS_COLUMNS, status_rows, table
        print(table(STATUS_COLUMNS, status_rows(snap, core.call('cameras'))), file=out)
    elif units['core']['state'] == 'running' and core.why:
        print(core.why, file=err)
    return EXIT_OK


def file_ros_keys(err) -> Optional[tuple]:
    try:
        domain, local, why = services.node_ros_keys(config_dir())
    except services.Refused as e:
        print(str(e), file=err)
        return None
    if why:
        print(f'node file  unreadable, defaults in use: {why}. Fix node.yaml.', file=err)
    return domain, local


def running_ros_keys(u: dict) -> Optional[tuple]:
    if u['state'] != 'running' or not u['main_pid']:
        return None
    return services.process_ros_env(u['main_pid'])


def ros_lines(u: dict, err) -> Optional[list]:
    """The ROS adapter line with the domain and Local only it runs with, or would start with."""
    keys = file_ros_keys(err)
    if keys is None:
        return None
    running = running_ros_keys(u)
    lines = adapter_lines('ros', u, f', {services.ros_words(*(running or keys))}')
    if running is not None and running != keys:
        lines.append('FIX: skydroidctl ros restart')
    return lines


def wait_started(name: str) -> dict:
    """Unit state once the adapter is active or failed, or after SWITCH_WAIT_S."""
    deadline = time.monotonic() + SWITCH_WAIT_S
    while True:
        u = services.unit_state(name)
        if u['state'] in ('running', 'failed') or time.monotonic() >= deadline:
            return u
        time.sleep(POLL_S)


def cmd_adapter(args, core: Core, out, err) -> int:
    name = args.command
    action = args.action
    if action is None:
        u = services.unit_state(name)
        lines = ros_lines(u, err) if name == 'ros' else adapter_lines(name, u)
        if lines is None:
            return EXIT_REFUSED
        print('\n'.join(lines), file=out)
        return EXIT_OK
    if action == 'env':
        u = services.unit_state(name)
        keys = running_ros_keys(u) or file_ros_keys(err)
        if keys is None:
            return EXIT_REFUSED
        print('\n'.join(services.env_lines(*keys)), file=out)
        return EXIT_OK
    if name == 'mavlink' and action in ('on', 'restart') and router_missing():
        print(router_refusal(name, action), file=err)
        return EXIT_REFUSED
    if action in ('off', 'restart') and core.armed() is True:
        print(str(services.armed_refusal(name, action)), file=err)
        return EXIT_REFUSED
    if action == 'restart' and services.unit_state(name)['state'] not in ('running', 'starting'):
        print(f'{name}  restart refused - {services.label(name)} is off. Run skydroidctl {name} on.', file=err)
        return EXIT_REFUSED
    try:
        services.run_switch(name, action)
    except services.Refused as e:
        print(str(e), file=err)
        return EXIT_REFUSED
    if action == 'off':
        print(f'{name}  off', file=out)
        return EXIT_OK
    u = wait_started(name)
    lines = (ros_lines(u, err) if name == 'ros' else None) or adapter_lines(name, u)
    print('\n'.join(lines), file=out)
    if u['state'] == 'running':
        return EXIT_OK
    if u['state'] != 'failed':
        print(f'{name}  not active after {SWITCH_WAIT_S:g} s. Check skydroidctl status.', file=err)
    return EXIT_REFUSED


def cmd_armed(args, core: Core, out, err) -> int:
    armed = core.armed()
    if args.json:
        print(json.dumps({'armed': armed}), file=out)
    else:
        print({True: 'armed', False: 'disarmed', None: 'unknown'}[armed], file=out)
    return EXIT_OK


def cmd_logs(args, core: Core, out, err) -> int:
    folder = services.run_logs() / 'setup'
    try:
        found = [(int(m.group(1)), p) for p in folder.iterdir() if (m := SETUP_LOG.match(p.name)) and p.is_file()]
    except OSError:
        found = []
    if not found:
        print(f'logs  no setup log in {folder}. Run ./install.sh.', file=err)
        return EXIT_REFUSED
    path = max(found)[1]
    out.write(path.read_text(encoding='utf-8', errors='replace'))
    out.flush()
    return EXIT_OK


def camera_files(root: Path) -> list:
    """(file, document) of every camera file under root/cameras, in file name order."""
    out = []
    for path in sorted((root / 'cameras').glob('*.yaml')):
        doc = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
        if not isinstance(doc, dict):
            raise ValueError(f'{path.name} is not a mapping')
        out.append((path, doc))
    return out


def cmd_router_endpoints(args, core: Core, out, err) -> int:
    from .config_store import switch_on
    from .headless import cfg_get
    from .mavlink_router import DEFAULT_PORT, block_name, render_block
    if router_missing():
        print(router_refusal('router-endpoints'), file=err)
        return EXIT_REFUSED
    root = Path(args.config_dir) if args.config_dir else config_dir()
    try:
        files = camera_files(root)
    except Exception as e:
        print(f'router-endpoints  {root} unreadable: {e}. Fix the camera file.', file=err)
        return EXIT_REFUSED
    if not files:
        print(f'router-endpoints  no camera files in {root / "cameras"}. Add a camera on the web UI.', file=err)
        return EXIT_REFUSED
    seen: dict = {}
    rc = EXIT_OK
    for path, doc in files:
        name = str(doc.get('name') or path.stem)
        if not switch_on(cfg_get(doc, 'mavlink.enabled')):
            print(f'router-endpoints  {name} skipped, MAVLink off for this camera', file=err)
            continue
        try:
            port = int(cfg_get(doc, 'mavlink.endpoint.port') or DEFAULT_PORT)
        except (TypeError, ValueError):
            print(f'router-endpoints  {name} refused - mavlink.endpoint.port '
                  f'{cfg_get(doc, "mavlink.endpoint.port")!r} not a port. Fix {path.name}.', file=err)
            rc = EXIT_REFUSED
            continue
        if port in seen:
            print(f'router-endpoints  {name} refused - listening port {port} already used by {seen[port].name}. '
                  f'Give {path.name} its own listening port.', file=err)
            rc = EXIT_REFUSED
            continue
        seen[port] = path
        print('\n'.join(render_block(block_name(doc.get('ip'), doc.get('port')), port)) + '\n', file=out)
    return rc


COMMANDS = {'status': cmd_status, 'ros': cmd_adapter, 'mavlink': cmd_adapter, 'armed': cmd_armed,
            'logs': cmd_logs, 'router-endpoints': cmd_router_endpoints}


def main(argv=None, out=None, err=None) -> int:
    out = out or sys.stdout
    err = err or sys.stderr
    if os.geteuid() == 0:
        print('skydroidctl  refused - running as root. Run it as the service user, without sudo.', file=err)
        return EXIT_REFUSED
    argv = list(sys.argv[1:] if argv is None else argv)
    command = command_of(argv)
    if command is not None and command not in OWN:
        from .tools import cli
        return cli.main(argv, out)
    p = parser()
    try:
        args = p.parse_args(argv)
    except SystemExit as e:
        return EXIT_USAGE if e.code else EXIT_OK
    if args.command is None:
        p.print_usage(err)
        return EXIT_USAGE
    core = Core(args.socket, args.timeout)
    try:
        return COMMANDS[args.command](args, core, out, err)
    except services.Refused as e:
        print(str(e), file=err)
        return EXIT_REFUSED
    except KeyboardInterrupt:
        return EXIT_REFUSED
    finally:
        core.close()


if __name__ == '__main__':
    sys.exit(main())
