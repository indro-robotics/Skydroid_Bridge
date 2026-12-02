"""This module is the operator command line of the bridge over its control socket."""

from __future__ import annotations

import argparse
import json
import logging
import math
import signal
import sys
import threading
import time
from typing import Optional

import yaml

from .. import config_store as cs
from .. import control_plane as cp
from .. import web_api

EXIT_OK = 0
EXIT_REFUSED = 1
EXIT_UNREACHABLE = 2
WATCH_HZ = 2.0
RATE_SECONDS_DEFAULT = 1.0
RATE_SECONDS_MAX = 60.0
# Below the 0.5 s default web rate lease and the bridge rate_cmd_timeout_s default, above the 40 ms send floor.
RATE_RESEND_S = 0.1
ZOOM_PRESETS = ('original', '0x', '1x', '2x', '3x', '4x')
ZOOM_STEPS = ('in', 'out')
ZOOM_LENSES = ('tele', 'wide')
STATUS_COLUMNS = ('CAMERA', 'LINK', 'MODEL', 'FIRMWARE', 'YAW', 'PITCH', 'ROLL', 'RECORDING', 'SD', 'VIDEO')
NONE_CELL = '-'
CAMERA_OPTIONAL = 'camera name; optional when one camera is configured'
# The FIX line of a written node key, by the start web_api.node_unit names for it; the other starts have none.
NODE_RESTART_FIX = {'ros': 'FIX: skydroidctl ros restart', 'mavlink': 'FIX: skydroidctl mavlink restart',
                    'bridge': 'FIX: sudo systemctl restart skydroid_bridge.service'}
CAMERA_RESTART_FIX = 'FIX: skydroidctl config reload'
# Camera keys no settings field shows; put_camera_key itself takes name and identity.
CAMERA_FILE_KEYS = tuple(k for k in web_api._TEMPLATE_SKIPPED['camera'] if k not in ('name', 'identity'))
# The running camera reads its capture targets only from its Record targets, never from a reload of its file.
CAMERA_TARGET_KEYS = ('recording.card', 'recording.host')
CAMERA_LINK_KEYS = (cs.MAVLINK_LINK_KEY,) + tuple(cs.MAVLINK_ROUTE_KEYS)


class Refused(Exception):
    """A refusal printed as received; exit code 1."""


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _deg(v) -> str:
    return f'{v:.1f}' if _num(v) else NONE_CELL


def _sd(state: dict) -> str:
    if state.get('sd_present') is False:
        return 'absent'
    free, total = state.get('sd_free_mb'), state.get('sd_total_mb')
    if _num(free) and _num(total):
        return f'{free:.0f}/{total:.0f} MB free'
    return NONE_CELL


def _recording(state: dict) -> str:
    """'card on, host off' with the host folder use against its cap; on or off without targets."""
    targets = state.get('recording_targets')
    if not isinstance(targets, dict):
        return {True: 'on', False: 'off'}.get(state.get('recording'), NONE_CELL)
    host = str(targets.get('host', 'absent'))
    if host != 'absent' and _num(targets.get('host_dir_used_mb')):
        used, cap = targets['host_dir_used_mb'], targets.get('host_dir_max_mb')
        host += f' {used:.0f}/{cap:.0f} MB' if _num(cap) and cap > 0 else f' {used:.0f} MB'
    return f'card {targets.get("card", "absent")}, host {host}'


def _video(alive) -> str:
    if not isinstance(alive, dict) or not alive:
        return NONE_CELL
    return ','.join(f'{s} {"up" if v else ("down" if v is False else "?")}' for s, v in alive.items())


def status_rows(snapshot: dict, description: Optional[dict] = None) -> list:
    """One row per camera of a control plane status snapshot, in STATUS_COLUMNS order."""
    described = (description or {}).get('cameras') or {}
    rows = []
    for name, entry in (snapshot.get('cameras') or {}).items():
        entry = entry if isinstance(entry, dict) else {}
        state = entry.get('camera.state')
        state = state if isinstance(state, dict) else {}
        profile = (described.get(name) or {}).get('profile') or {}
        if 'camera.state' in (entry.get('errors') or {}):
            link = 'error'
        else:
            link = 'up' if state.get('connected') else 'down'
        valid = state.get('attitude_valid', True) is not False
        rows.append([
            name, link,
            str(state.get('model') or profile.get('model') or NONE_CELL),
            str(state.get('firmware') or NONE_CELL),
            _deg(state.get('yaw')) if valid else NONE_CELL,
            _deg(state.get('pitch')) if valid else NONE_CELL,
            _deg(state.get('roll')) if valid else NONE_CELL,
            _recording(state),
            _sd(state),
            _video(entry.get('video.streams_alive')),
        ])
    return rows


def table(header, rows) -> str:
    cells = [list(map(str, header))] + [list(map(str, r)) for r in rows]
    widths = [max(len(r[i]) for r in cells) for i in range(len(header))]
    return '\n'.join('  '.join(c.ljust(w) for c, w in zip(r, widths)).rstrip() for r in cells)


def _dump(obj) -> str:
    return json.dumps(cp.wire(obj), separators=(',', ':'))


def yaml_line(value) -> str:
    """value as one line of YAML flow style: true, 0, 192.168.144.50, [192.168.144.109/32]."""
    text = yaml.safe_dump(cp.wire(value), default_flow_style=True, width=math.inf).strip()
    return text[:-len('\n...')] if text.endswith('\n...') else text


class Cli:
    def __init__(self, client: cp.ControlPlaneClient, as_json: bool, out=None):
        self.client = client
        self.as_json = as_json
        self.out = out or sys.stdout
        self.api = web_api.WebApi(client)

    def close(self) -> None:
        self.api.close()
        self.client.close()

    def say(self, text: str) -> None:
        print(text, file=self.out, flush=True)

    def reply(self, body: dict, text: Optional[str] = None) -> int:
        """Prints a WebApi reply body; exit code 0 when ok."""
        ok = body.get('ok')
        if self.as_json:
            self.say(_dump(body))
        else:
            first = text if text is not None else str(body.get('message') or '')
            lines = [first] if first else []
            lines += [f'{err.get("path")}  {err.get("message")}' for err in body.get('errors') or ()]
            if lines:
                print('\n'.join(lines), file=self.out if ok else sys.stderr, flush=True)
        return EXIT_OK if ok else EXIT_REFUSED

    def camera_name(self, name: Optional[str], command: str) -> str:
        if name:
            return name
        names = list(self.client.cameras)
        if len(names) == 1:
            return names[0]
        raise Refused(f'{command}  refused - camera missing with {len(names)} configured. '
                      f'Name one of {", ".join(names) or "none"}.')

    def action(self, name: str, action: str, body: Optional[dict] = None) -> int:
        _, reply = self.api.action(name, action, body or {})
        return self.reply(reply)

    def status(self, args) -> int:
        snap = self.client.call('status')
        self.say(_dump(snap) if self.as_json else table(STATUS_COLUMNS, status_rows(snap, self.client.call('cameras'))))
        return EXIT_OK

    def watch(self, args) -> int:
        description = self.client.call('cameras')
        tty = hasattr(self.out, 'isatty') and self.out.isatty()
        down = False
        while True:
            try:
                for snap in self.client.subscribe_status(WATCH_HZ):
                    down = False
                    if self.as_json:
                        self.say(_dump(snap))
                        continue
                    text = table(STATUS_COLUMNS, status_rows(snap, description))
                    stamp = time.strftime('%H:%M:%S')
                    self.say(('\x1b[H\x1b[2J' if tty else '') + f'status  {stamp}\n{text}')
            except (cp.ControlPlaneUnavailable, cp.ControlPlaneTimeout) as e:
                if not down:
                    print(str(e), file=sys.stderr, flush=True)
                down = True
                time.sleep(1.0)
                try:
                    description = self.client.call('cameras')
                except cp.ControlPlaneError:
                    pass

    def config(self, args) -> int:
        if args.config_op == 'show':
            return self.config_show()
        if args.config_op == 'set':
            return self.config_set(args)
        if args.config_op == 'reload':
            try:
                restarted = list(self.client.reload() or [])
            except cp.ControlPlaneError as e:
                return self.reply({'ok': False, 'message': f'reload  {e}', 'restarted': []})
            msg = 'reload  restarted ' + ', '.join(restarted) if restarted else 'reload  no camera file changed'
            return self.reply({'ok': True, 'message': msg, 'restarted': restarted})
        if args.file is None:
            doc, where = self.client.load_config(), 'of the bridge'
        else:
            doc, where = fleet_view(_read_doc(args.file)), args.file
        errors = self.api.validate(doc)
        n = len(errors)
        return self.reply({'ok': not errors, 'errors': errors,
                           'message': f'config {where}  valid' if not errors else
                           f'config {where}  {n} error{"s" if n != 1 else ""}. Fix the keys listed.'})

    def config_show(self) -> int:
        """node.yaml, then each camera file, as the core holds them."""
        listing = self.client.camera_list() or {}
        names = [str(c.get('name')) for c in listing.get('cameras') or [] if isinstance(c, dict) and c.get('name')]
        if self.as_json:
            node = (self.client.node_doc() or {}).get('node') or {}
            cameras = {n: (self.client.camera_doc(n) or {}).get('doc') or {} for n in names}
            self.say(_dump({'node': node, 'cameras': cameras}))
            return EXIT_OK
        parts = [self.client.camera_text(node=True)] + [self.client.camera_text(n) for n in names]
        self.say('\n'.join(f'# {p.get("file") or ""}\n{str(p.get("text") or "").rstrip()}\n' for p in parts if p)
                 .rstrip())
        return EXIT_OK

    def config_set(self, args) -> int:
        """One key of the node file, or with --camera of that camera's file, written through the web page's path."""
        try:
            value = yaml.safe_load(args.value)
        except yaml.YAMLError as e:
            raise Refused(f'{args.key}  value {args.value!r} not YAML: {str(e).splitlines()[0]}. Quote the value.')
        from ..webui import attach_router
        # The router refusals read this host's router, as in the web UI process.
        attach_router(self.client)
        name = None if args.camera is None else self.camera_of(args.camera)
        if name is not None and not web_api.CAMERA_KEY_RE.match(args.key):
            raise Refused(f'{name}.{args.key}  refused - no such camera field')
        before = self._file_text(name)
        if name is None:
            _, reply = self.api.put_node_key({'path': args.key, 'value': value}, hidden=True)
        elif args.key == cs.MAVLINK_LINK_KEY:
            reply = self._set_link(name, value)
        elif args.key in cs.MAVLINK_ROUTE_KEYS:
            reply = self._set_route(name, args.key, value)
        elif args.key in CAMERA_TARGET_KEYS and self.api._handle(name) is not None:
            reply = self._set_target(name, args.key, value)
        elif web_api._under(args.key, CAMERA_FILE_KEYS):
            reply = self._set_file(name, args.key, value)
        else:
            _, reply = self.api.put_camera_key({'camera': name, 'path': args.key, 'value': value})
        if not reply.get('ok'):
            errors = [e for e in reply.get('errors') or () if isinstance(e, dict)]
            why = web_api.without_subject((errors[0].get('message') if errors else '') or reply.get('message')
                                          or 'refused')
            subject = args.key if name is None else f'{name}.{args.key}'
            return self.reply(reply if self.as_json else {'ok': False}, f'{subject}  {why}')
        if name is not None and args.key == 'name' and isinstance(reply.get('value'), str):
            name = reply['value']
        lines = []
        after = self._file_text(name)
        if before is None or after is None or after != before:
            try:
                saved = reply['value'] if 'value' in reply else web_api.get_path(
                    (self.client.camera_doc(name) or {}).get('doc') or {}, args.key, None)
            except (cp.ControlPlaneError, ValueError, OSError):
                saved = value
            lines = [f'{args.key}  {yaml_line(saved)}']
            if name is not None and args.key in CAMERA_LINK_KEYS:
                # The lines the Node tab lists in its Apply confirmation.
                lines += [str(e['text']) for e in reply.get('effects') or () if isinstance(e, dict) and e.get('text')]
            lines += self._restart_fix(name, args.key, reply)
        return self.reply(reply, '\n'.join(lines))

    def camera_of(self, text: str) -> str:
        """The camera name of a camera name, an <ip> or an <ip>:<port>."""
        entries = [e for e in (self.client.camera_list() or {}).get('cameras') or () if isinstance(e, dict)]
        names = [str(e.get('name')) for e in entries]
        if text in names:
            return text
        ip, colon, port = text.partition(':')
        found = [str(e.get('name')) for e in entries
                 if str(e.get('ip')) == ip and (not colon or str(e.get('port')) == port)]
        if len(found) == 1:
            return found[0]
        if found:
            raise Refused(f'{text}  {len(found)} cameras at this address: {", ".join(found)}. '
                          'Name one, or give <ip>:<port>.')
        raise Refused(f'{text}  not configured. Known: {", ".join(names) or "none"}.')

    def _file_text(self, name: Optional[str]) -> Optional[str]:
        """The text of the node file, or of camera name's file; None when it cannot be read."""
        try:
            got = self.client.camera_text(node=True) if name is None else self.client.camera_text(name)
        except (cp.ControlPlaneError, ValueError, OSError):
            return None
        return str((got or {}).get('text') or '')

    def _set_link(self, name: str, value) -> dict:
        """mavlink.enabled of a camera as the Apply of the Node tab's Camera list writes it: true links that camera
        alone."""
        value = False if value is None else value
        refusal = web_api.node_value_refusal({'type': 'bool'}, value)
        if refusal is not None:
            return {'ok': False, 'message': web_api.refusal_text(refusal)}
        try:
            cameras = self.api._fleet_cameras()
        except Exception as e:
            return self.api._config_error(e)[1]
        if web_api.mavlink_linked(cameras.get(name) or {}) == value:
            return self.api.mavlink_link()[1]
        linked = next((n for n, b in cameras.items() if web_api.mavlink_linked(b)), None)
        return self.api.apply({'link': name if value else None, 'base': {'link': linked}, 'confirm': True})[1]

    def _set_route(self, name: str, key: str, value) -> dict:
        """A listening port or component id of a camera as the Apply of the Node tab's MAVLink section writes it."""
        value = web_api.ROUTE_DEFAULTS[key] if value is None else value
        try:
            cameras = self.api._fleet_cameras()
        except Exception as e:
            return self.api._config_error(e)[1]
        base = self.api._in_force(name, cameras.get(name) or {}, key)
        return self.api.apply({'cameras': {name: {key: value}}, 'base': {'cameras': {name: {key: base}}},
                               'confirm': True})[1]

    def _set_target(self, name: str, key: str, value) -> dict:
        """recording.card or recording.host of a running camera as its Record targets set it: camera, then file."""
        value = cs.get_path(cs.template('camera'), key, None) if value is None else value
        return self.api.action(name, 'targets', {key.split('.', 1)[1]: value})[1]

    def _set_file(self, name: str, key: str, value) -> dict:
        """A camera key no settings field shows, written to the camera file with the checks of a settings field."""
        try:
            cameras = self.api._fleet_cameras()
        except Exception as e:
            return self.api._config_error(e)[1]
        if name not in cameras:
            return {'ok': False, 'message': f'{name}  not configured. Add the camera first.'}
        block = cameras[name]
        previous = cs.get_parts(block, web_api.camera_parts(block, key), None)
        refusal = None if value is None else self.api._camera_refusal(cameras, name, key, value)
        if refusal is not None:
            return {'ok': False, 'message': web_api.refusal_text(refusal)}
        if value is None or not cs._same_tree(value, previous):
            try:
                self.client.camera_write(name, {key: value})
            except Exception as e:
                return self.api._write_failed(e)[1]
        return {'ok': True, 'restart_pending': self.api._restart_pending()}

    def _restart_fix(self, name: Optional[str], key: str, reply: dict) -> list:
        """The FIX line of a written key that applies at a restart; empty for a key that applies at once."""
        if name is not None:
            return [CAMERA_RESTART_FIX] if name in (reply.get('restart_pending') or ()) else []
        unit = reply.get('restart')
        if unit in ('ros', 'mavlink'):
            try:
                running = web_api.adapter_states(self.client.node_facts()).get(unit) is True
            except cp.ControlPlaneError:
                running = False
            # The installer reads the node switches; the other keys of an adapter apply at its restart.
            if key in cs.NODE_SWITCHES or not running:
                return []
        return [NODE_RESTART_FIX[unit]] if unit in NODE_RESTART_FIX else []

    def discover(self, args) -> int:
        body = {}
        if args.subnet:
            body['subnets'] = list(args.subnet)
        if args.probe_timeout is not None:
            body['timeout_s'] = args.probe_timeout
        _, reply = self.api.discover(body)
        if self.as_json or not reply.get('ok'):
            return self.reply(reply)
        rows = [[f['ip'], f['model'], f.get('profile') or NONE_CELL, f.get('configured_as') or NONE_CELL]
                for f in reply.get('found') or ()]
        self.say(table(('IP', 'MODEL', 'PROFILE', 'CONFIGURED_AS'), rows))
        return EXIT_OK

    def settings(self, args) -> int:
        if args.key is not None:
            if args.value is None:
                raise Refused(f'{args.camera}.setting {args.key}  value missing. '
                              f'Run: settings {args.camera} {args.key} <value>')
            return self.action(args.camera, 'setting', {'key': args.key, 'value': args.value})
        _, reply = self.api.settings(args.camera)
        if self.as_json or not reply.get('ok'):
            return self.reply(reply)
        rows = [[r.get('key'), NONE_CELL if r.get('value') is None else r.get('value'), r.get('allowed', ''),
                 r.get('unit') or '', 'read only' if r.get('read_only') else '']
                for r in reply.get('settings') or ()]
        self.say(table(('KEY', 'VALUE', 'ALLOWED', 'UNIT', 'NOTE'), rows))
        return EXIT_OK

    def ptz(self, args) -> int:
        return self.action(args.camera, 'ptz', {'name': args.name})

    def angle(self, args) -> int:
        body = {'yaw_deg': args.yaw, 'pitch_deg': args.pitch}
        if args.speed is not None:
            body['speed_dps'] = args.speed
        return self.action(args.camera, 'angle', body)

    def rate(self, args) -> int:
        seconds = RATE_SECONDS_DEFAULT if args.seconds is None else args.seconds
        if not (_num(seconds) and 0 < seconds <= RATE_SECONDS_MAX):
            raise Refused(f'{args.camera}.rate  seconds {seconds:g} not in (0, {RATE_SECONDS_MAX:g}]. '
                          f'Pass a duration up to {RATE_SECONDS_MAX:g} s.')
        body = {'yaw_dps': args.yaw, 'pitch_dps': args.pitch}
        started = time.monotonic()
        end = started + seconds
        reply: dict = {}
        interrupted = False
        try:
            while True:
                _, reply = self.api.action(args.camera, 'rate', body)
                if not reply.get('ok'):
                    break
                now = time.monotonic()
                if now >= end:
                    break
                time.sleep(min(RATE_RESEND_S, end - now))
        except KeyboardInterrupt:
            interrupted = True
        finally:
            _, stopped = self._stop_after_rate(args.camera)
        elapsed = time.monotonic() - started
        if not reply.get('ok') and not interrupted and reply:
            return self.reply(reply)
        if not stopped.get('ok'):
            return self.reply(stopped)
        result = {'ok': True, 'message': f'{args.camera}.rate  stopped after {elapsed:.1f} s',
                  'elapsed_s': round(elapsed, 3), 'interrupted': interrupted}
        return self.reply(result)

    def _stop_after_rate(self, name: str):
        # A second Ctrl-C or SIGTERM during the stop would leave the gimbal turning at the last rate.
        previous = {}
        if _main_thread():
            for sig in (signal.SIGINT, signal.SIGTERM):
                previous[sig] = signal.signal(sig, signal.SIG_IGN)
        try:
            return self.api.action(name, 'stop', {})
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)

    def zoom(self, args) -> int:
        level = args.level.lower()
        if level in ZOOM_PRESETS:
            return self.action(args.camera, 'zoom', {'preset': 'original' if level == '0x' else level})
        if level in ZOOM_STEPS:
            return self.action(args.camera, 'zoom', {'direction': level})
        if level in ZOOM_LENSES:
            return self.action(args.camera, 'lens', {'lens': level})
        raise Refused(f'{args.camera}.zoom  {args.level!r} unknown. '
                      f'Use one of {", ".join(ZOOM_PRESETS + ZOOM_STEPS + ZOOM_LENSES)}.')

    def record(self, args) -> int:
        return self.action(self.camera_name(args.camera, 'record'), 'record', {'on': args.state == 'on'})

    def simple(self, action: str):
        def run(args) -> int:
            return self.action(self.camera_name(args.camera, args.command), action)
        return run

    def confirmed(self, action: str):
        def run(args) -> int:
            if not args.confirm:
                raise Refused(f'{args.camera}.{action}  refused - --confirm absent. '
                              f'Run: {args.command} {args.camera} --confirm')
            return self.action(args.camera, action, {'confirm': True})
        return run


def _main_thread() -> bool:
    return threading.current_thread() is threading.main_thread()


def _read_doc(path: str) -> dict:
    import yaml
    try:
        with open(path, encoding='utf-8') as f:
            doc = yaml.safe_load(f)
    except OSError as e:
        raise Refused(f'config {path}  unreadable: {e.strerror}. Check the path and its permissions.')
    except yaml.YAMLError as e:
        raise Refused(f'config {path}  not YAML: {e}. Fix the file.')
    if not isinstance(doc, dict):
        raise Refused(f'config {path}  empty or not a mapping. Start from the output of config show.')
    return doc


def fleet_view(doc: dict) -> dict:
    """The validation document of one node file or one camera file."""
    if any(isinstance(v, dict) and 'ros__parameters' in v for v in doc.values()):
        return doc
    if 'profile' in doc or 'ip' in doc:
        name = str(doc.get('name') or 'camera')
        block = {k: v for k, v in doc.items() if k not in ('name', 'origin')}
        params = {'cameras': [name], name: block}
    else:
        params = dict(doc, cameras=[])
    return {'skydroid_cam_bridge': {'ros__parameters': params}}


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='skydroid_cam', description='Operator commands over the bridge control socket.',
                                epilog='Exit codes: 0 done, 1 refused or failed, 2 control socket unreachable.')
    p.add_argument('--socket', help='control socket path; default is the socket of the running bridge')
    p.add_argument('--json', action='store_true', help='print every reply as JSON')
    p.add_argument('--timeout', type=float, default=cp.CALL_TIMEOUT_S, help='seconds per request')
    sub = p.add_subparsers(dest='command', required=True, metavar='command')

    sub.add_parser('status', help='table of cameras')
    sub.add_parser('watch', help='status at 2 Hz until Ctrl-C')
    c = sub.add_parser('config', help='node file and camera files of the bridge')
    csub = c.add_subparsers(dest='config_op', required=True, metavar='show|validate|reload|set')
    csub.add_parser('show', help='print the node file, then each camera file')
    sp = csub.add_parser('validate', help='list config errors')
    sp.add_argument('file', nargs='?', help='node file or camera file; default is the config of the bridge')
    csub.add_parser('reload', help='read the files again, then restart each camera whose file changed')
    sp = csub.add_parser('set', help='write one key of the node file, or with --camera of that camera file')
    sp.add_argument('--camera', help='camera name, <ip> or <ip>:<port>')
    sp.add_argument('key', help='dotted key such as ros.domain_id')
    sp.add_argument('value', help='YAML value such as true, 0 or [192.168.144.0/24]; null writes the default')
    d = sub.add_parser('discover', help='cameras answering on the subnets')
    d.add_argument('--subnet', action='append', help='subnet such as 192.168.144.0/24; repeatable')
    d.add_argument('--probe-timeout', type=float, dest='probe_timeout', default=None, help='probe reply wait, s')

    s = sub.add_parser('settings', help='settings table, or one setting written')
    s.add_argument('camera')
    s.add_argument('key', nargs='?')
    s.add_argument('value', nargs='?')
    s = sub.add_parser('ptz', help='one PTZ action')
    s.add_argument('camera')
    s.add_argument('name')
    s = sub.add_parser('rate', help='rate in deg/s for some seconds, stopped at the end and on Ctrl-C')
    s.add_argument('camera')
    s.add_argument('yaw', type=float, help='yaw rate, deg/s, right positive')
    s.add_argument('pitch', type=float, help='pitch rate, deg/s, up positive')
    s.add_argument('seconds', type=float, nargs='?', help=f'duration, s; default {RATE_SECONDS_DEFAULT:g}')
    s = sub.add_parser('angle', help='angle in deg')
    s.add_argument('camera')
    s.add_argument('yaw', type=float, help='yaw, deg, right positive')
    s.add_argument('pitch', type=float, help='pitch, deg, up positive')
    s.add_argument('--speed', type=float, help='slew speed, deg/s')
    s = sub.add_parser('zoom', help='zoom preset, step or lens')
    s.add_argument('camera')
    s.add_argument('level', help=f'one of {", ".join(ZOOM_PRESETS + ZOOM_STEPS + ZOOM_LENSES)}')
    s = sub.add_parser('capture', help='one photo')
    s.add_argument('camera', nargs='?', help=CAMERA_OPTIONAL)
    s = sub.add_parser('record', help='recording on or off')
    s.add_argument('camera', nargs='?', help=CAMERA_OPTIONAL)
    s.add_argument('state', choices=('on', 'off'))
    for name, text in (('center', 'gimbal to center'), ('down', 'gimbal to point down'), ('stop', 'gimbal stop')):
        s = sub.add_parser(name, help=text)
        s.add_argument('camera', nargs='?', help=CAMERA_OPTIONAL)
    for name, text in (('reboot', 'camera reboot; factory settings may be restored'),
                       ('network-reset', 'camera network settings to defaults')):
        s = sub.add_parser(name, help=f'{text}; refused while armed')
        s.add_argument('camera')
        s.add_argument('--confirm', action='store_true', help='required')
    return p


def main(argv=None, out=None) -> int:
    args = parser().parse_args(argv)
    logging.getLogger('skydroid_cam_bridge').addHandler(logging.NullHandler())
    try:
        client = cp.ControlPlaneClient(args.socket, timeout_s=args.timeout)
    except cp.ControlPlaneError as e:
        print(str(e), file=sys.stderr)
        return EXIT_UNREACHABLE
    cli = Cli(client, args.json, out)
    previous = signal.signal(signal.SIGTERM, _interrupt) if _main_thread() else None
    commands = {
        'status': cli.status, 'watch': cli.watch, 'config': cli.config, 'discover': cli.discover,
        'settings': cli.settings, 'ptz': cli.ptz, 'rate': cli.rate, 'angle': cli.angle, 'zoom': cli.zoom,
        'capture': cli.simple('capture'), 'record': cli.record, 'center': cli.simple('center'),
        'down': cli.simple('point_down'), 'stop': cli.simple('stop'),
        'reboot': cli.confirmed('reboot'), 'network-reset': cli.confirmed('network_reset'),
    }
    try:
        client.call('cameras')
        return commands[args.command](args)
    except KeyboardInterrupt:
        return EXIT_OK
    except Refused as e:
        if args.json:
            cli.say(_dump({'ok': False, 'message': str(e)}))
        else:
            print(str(e), file=sys.stderr)
        return EXIT_REFUSED
    except cp.ControlPlaneUnavailable as e:
        print(str(e), file=sys.stderr)
        return EXIT_UNREACHABLE
    except cp.ControlPlaneError as e:
        print(str(e), file=sys.stderr)
        return EXIT_REFUSED
    finally:
        cli.close()
        if previous is not None:
            signal.signal(signal.SIGTERM, previous)


def _interrupt(signum, frame):
    raise KeyboardInterrupt


if __name__ == '__main__':
    sys.exit(main())
