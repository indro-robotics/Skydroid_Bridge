"""The core service runs the camera links, video ingest, config files and control socket, without ROS or MAVLink."""

from __future__ import annotations

import argparse
import copy
import functools
import logging
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

from . import headless, media, services
from .config_store import NODE_SWITCHES, switch_unclear
from .control_plane import start_control_plane

LOG_FORMAT = '[%(levelname)s] [%(name)s]: %(message)s'
FLEET_REFUSED = 'fleet_refused'
UNITS_TTL_S = 2.0
_ABSENT = object()


class CoreContext(headless.FleetContext):
    """Fleet context of the core service, which reports a refused config and restarts cameras in place."""

    def __init__(self, units: list, config, video=None, refused: str = '', log=None):
        # Set first: the identity records the base class starts can write a camera file at once.
        self.log = log or logging.getLogger(headless.NODE_NAME)
        super().__init__(units, config, video)
        self.refused = refused
        self.units = {u.name: u for u in units}
        self.video = video
        self._restart_lock = threading.Lock()
        self._sessions_run = {}
        self._sessions_lock = threading.Lock()
        self._desk_lock = threading.Lock()
        self._files = self._camera_files()
        # A model reply can switch the profile before the base class registers the event callback.
        for u in units:
            self.profile_changed(u.name)

    def node_facts(self) -> dict:
        facts = {FLEET_REFUSED: self.refused} if self.refused else {}
        try:
            facts['media'] = {k: v for k, v in self.media_folder().items() if k != 'folders'}
        except Exception as e:
            self.log.warning(f'media  {e}')
        units = self._adapter_units()
        if units:
            facts['services'] = units
        return facts

    def _adapter_units(self) -> dict:
        """{ros, mavlink} unit states for the page switches, read at most every 2 s; empty outside a unit."""
        if not (os.environ.get('INVOCATION_ID') or os.environ.get('SKYDROID_SYSTEMCTL')):
            return {}
        now = time.monotonic()
        cached = getattr(self, '_units_cache', None)
        if cached is not None and now - cached[0] < UNITS_TTL_S:
            return cached[1]
        units = {}
        for role in services.ADAPTERS:
            try:
                st = services.unit_state(role)
            except Exception as e:
                self.log.warning(f'service {role}  {e}')
                continue
            reason = services.read_reason(role) if st.get('state') == 'failed' else ''
            units[role] = {'state': st.get('state'), 'on': bool(st.get('enabled')), 'last_line': reason,
                           'restart_pending': self._restart_pending(role)}
        self._units_cache = (now, units)
        return units

    def session_opened(self, view: dict) -> None:
        """Keeps the node keys an adapter session started with, for its Restart <adapter> to apply control."""
        client = view.get('client')
        runs = dict(view.get('runs_with') or {})
        if client == 'mavlink' and 'mavlink' not in runs:
            # The MAVLink adapter reads the node keys from the hello reply, so they are the file's at this moment.
            try:
                runs['mavlink'] = mavlink_node_keys(self.read_flat())
            except Exception:
                return
        with self._sessions_lock:
            self._sessions_run[view.get('pid')] = (client, runs)
        self._units_cache = None

    def session_closed(self, view: dict, clean: bool) -> None:
        with self._sessions_lock:
            self._sessions_run.pop(view.get('pid'), None)
        self._units_cache = None

    def _restart_pending(self, role: str) -> bool:
        """True while a session of the adapter role runs on node keys the node file no longer contains."""
        with self._sessions_lock:
            runs = [r for c, r in self._sessions_run.values() if c == role]
        if not runs:
            return False
        try:
            flat = self._node_flat()
            if role == 'ros':
                domain, local = services.ros_keys(flat)
                now = {'domain_id': domain, 'local_only': local}
                return any({k: r.get(k) for k in now} != now for r in runs)
        except Exception:
            return False
        now = mavlink_node_keys(flat)
        return any(r.get('mavlink') != now for r in runs)

    def _node_flat(self) -> dict:
        """Flat config for the adapter node keys, read again only when the node file that contains them changes."""
        try:
            st = os.stat(self._store().node_path)
        except Exception:
            return self.read_flat()
        key = (st.st_mtime_ns, st.st_ino, st.st_size)
        cached = getattr(self, '_flat_cache', None)
        if cached is None or cached[0] != key:
            cached = self._flat_cache = (key, self.read_flat())
        return cached[1]

    def restart_camera(self, name: str) -> list:
        """Restarts camera name from its camera file and returns the names restarted; other cameras keep their links."""
        flat = self.read_flat()
        with self._restart_lock:
            old = self.units.pop(name, None)
            if old is not None:
                self._stop_camera(old)
            self._note_file(name)
            node = node_switches(flat)
            cfg = headless.fleet_configs(flat, node, self.log).get(name)
            if cfg is None:
                self._started.pop(name, None)
                if old is not None:
                    self.log.info(f'{name}  removed')
                return [name] if old is not None else []
            unit = start_camera(name, cfg, node, self.log)
            if unit is None:
                return []
            self._attach(unit, flat)
            self._started[name] = self._listed(flat).get(name, cfg)
        return [name]

    def reload(self) -> list:
        """Restarts each camera whose file was created, deleted, renamed, moved or edited since it started."""
        now = self._listed()
        changed = sorted(n for n in set(now) | set(self._started) if now.get(n) != self._started.get(n))
        files = self._camera_files()
        line = list_changes(self._files, files)
        if line:
            self.log.info(line)
        self._files = files
        restarted = []
        for name in changed:
            restarted += self.restart_camera(name)
        return restarted

    def _note_file(self, name: str) -> None:
        """Records the file camera name runs from, so the next reload names only what changed after this."""
        if not hasattr(self, '_files'):
            return
        current = self._camera_files()
        if name in current:
            self._files[name] = current[name]
        else:
            self._files.pop(name, None)

    def _written(self, name: str, values: dict) -> None:
        super()._written(name, values)
        # A camera that follows its new address runs from the moved file.
        if 'ip' in values or 'port' in values:
            self._note_file(name)
        # The camera link never reads the route the router sync carries; the running block takes it: no restart pending.
        handle = self.cameras.get(name)
        if handle is not None and isinstance(handle.cfg, dict):
            for _, path in ROUTE_KEYS:
                if path in values:
                    headless.put_path(handle.cfg, path, values[path])

    def config_camera_create(self, name: str, profile: str, ip: str, port=None, values=None,
                             copy_from=None) -> dict:
        out = super().config_camera_create(name, profile, ip, port, values, copy_from)
        self.restart_camera(out['entry']['name'])
        return out

    def config_camera_write(self, name: str, values: dict) -> dict:
        """Writes the camera file; a new name stops the camera under the old name and starts it under the new one.

        The ROS branch keys and the route keys apply without a camera restart: the ROS adapter rebuilds the camera's
        surfaces from a cfg push of kind ros, and the router sync carries the route to the MAVLink adapter."""
        out = super().config_camera_write(name, values)
        if 'name' in out['changed']:
            new = str(values['name'])
            self.restart_camera(name)
            self.restart_camera(new)
            out['restart_pending'] = self.restart_pending(new)
            return out
        from .web_api import applies_live, follows_running
        follows = [path for path in out['changed'] if follows_running(path)]
        if follows:
            self._follow(name, follows)
            out['restart_pending'] = self.restart_pending(name)
            waits = [path for path in out['changed'] if path not in follows and not applies_live(path)]
            if any(headless.ros_branch_key(p) for p in follows) and not waits and callable(self.on_fleet_changed):
                self.on_fleet_changed([name], 'ros')
        return out

    def router_hold(self, on) -> bool:
        """Holds the router sync for one batch of writes, or releases it; False where no router sync runs."""
        sync = getattr(self, 'router_sync', None)
        if sync is None:
            return False
        sync.hold(bool(on))
        return True

    def _follow(self, name: str, paths: list) -> None:
        """The running camera takes paths from its file: the restart comparison then finds no change in them."""
        from .config_store import get_parts, pop_parts_pruned, put_parts
        listed = self._listed().get(name) or {}
        handle = self.cameras.get(name)
        for target in (self._started.get(name), getattr(handle, 'cfg', None)):
            if not isinstance(target, dict):
                continue
            for path in paths:
                parts = tuple(path.split('.'))
                value = get_parts(listed, parts, _ABSENT)
                if value is _ABSENT:
                    pop_parts_pruned(target, parts)
                else:
                    put_parts(target, parts, copy.deepcopy(value))
        vehicle = getattr(self.units.get(name), 'tf_vehicle', None)
        age = headless.cfg_get(listed, 'tf.max_age_s')
        if 'tf.max_age_s' in paths and vehicle is not None and isinstance(age, (int, float)) and math.isfinite(age) \
                and age >= 0:
            vehicle.set_timeouts(attitude_timeout_s=float(age), position_timeout_s=float(age))

    def config_camera_delete(self, name: str) -> dict:
        """Deletes the camera file, then stops the camera."""
        out = super().config_camera_delete(name)
        self.restart_camera(name)
        self._files.pop(name, None)
        return out

    def pause_cameras(self, names: list) -> None:
        """Stops the link of each named camera; resume_cameras starts it again from its file."""
        paused = []
        with self._restart_lock:
            for name in names:
                unit = self.units.pop(name, None)
                if unit is not None:
                    self._stop_camera(unit)
                    self.log.info(f'{name}  paused')
                    paused.append(name)
        if paused and callable(self.on_fleet_changed):
            self.on_fleet_changed(paused)

    def resume_cameras(self, names: list) -> None:
        resumed = [n for name in names for n in self.restart_camera(name)]
        # An adapter link kept from before the pause never names the autopilot gimbal manager to the new pointer.
        if resumed and callable(self.on_fleet_changed):
            self.on_fleet_changed(resumed)

    def cameras_found(self, names: list) -> None:
        """Starts each camera the camera search gave a camera file, and shows it on the page."""
        started = [n for n in names if n not in self.units and self.restart_camera(n)]
        self._files = self._camera_files()
        if started and callable(self.on_fleet_changed):
            self.on_fleet_changed(started)

    def onboarding_open(self) -> bool:
        """True while an Add camera flow runs; the camera search waits for it."""
        cur = getattr(getattr(self, '_desk', None), 'current', None)
        return cur is not None and not cur.finished

    def onboarding_desk(self):
        """Returns the single Add camera flow of this core."""
        with self._desk_lock:
            desk = getattr(self, '_desk', None)
            if desk is None:
                from . import identity as idn
                # A proposed address is never a factory address, the address a new camera answers at.
                factory = tuple(sorted({p.default_ip for p in self.profiles().values()
                                        if getattr(p, 'default_ip', '')}))
                ports = idn.OnboardingPorts(pause=self.pause_cameras, resume=self.resume_cameras, factory=factory)
                desk = self._desk = idn.OnboardingDesk(self._store(), ports)
            return desk

    def config_onboarding(self, action: str, id: str = '', model: str = '', **options) -> dict:
        """One step of Add camera: start (ip and options), proceed, confirm (model), cancel or state."""
        desk = self.onboarding_desk()
        if action == 'start':
            ip = options.pop('ip', '')
            return desk.start(ip, **{k: v for k, v in options.items() if v is not None})
        if action == 'proceed':
            return desk.proceed(id)
        if action == 'confirm':
            out = desk.confirm(id, model)
            name = out.get('name') if isinstance(out, dict) and out.get('step') == 'done' else None
            if name and name not in self.units:
                self.restart_camera(name)
            return out
        if action == 'cancel':
            return desk.cancel(id)
        if action == 'state':
            return desk.state() or {}
        raise ValueError(f'config_onboarding  action {action!r} unknown. '
                         'Send start, proceed, confirm, cancel or state.')

    def _camera_files(self) -> dict:
        """{camera name: file name} of the config folder; empty over a legacy fleet file."""
        if self.store is None:
            return {}
        try:
            return {e.name: e.file for e in self.store.list_cameras()}
        except Exception as e:
            self.log.warning(f'cameras  {headless.config_refusal(e)}')
            return dict(getattr(self, '_files', {}))

    def _stop_camera(self, unit) -> None:
        self.identity.drop(unit.name)
        self.cameras.pop(unit.name, None)
        if self.video is not None and unit.switches.streams:
            try:
                self.video.remove_camera(unit.name)
            except Exception as e:
                self.log.warning(f'{unit.name}.video  {e}')
        headless.shutdown_units([unit], self.log)
        self.place_folders(units=self.units)

    def _attach(self, unit, flat: dict) -> None:
        """Gives a camera started after the others its video, identity record, saved settings and handle."""
        if unit.switches.streams:
            if self.video is None:
                self.video = headless.start_video([unit], self.log)
                self.identity.video = self.video
            else:
                headless.register_streams(unit, self.video, self.log)
        photos = getattr(unit, 'frame_photos', None)
        if photos is not None:
            photos.preview_path = headless.preview_socket(flat)
        on_event = getattr(unit.camera, 'on_event', None)
        if callable(on_event):
            on_event(functools.partial(self._camera_event, unit.name))
        self.identity.add(unit)
        self.units[unit.name] = unit
        self.place_folders(flat, self.units)
        self.cameras[unit.name] = headless.UnitHandle(unit, self.video)
        # The model reply can switch the profile before on_event above registers the callback.
        self.profile_changed(unit.name)

    def shutdown(self) -> None:
        desk = getattr(self, '_desk', None)
        if desk is not None:
            # A cancelled flow restarts no paused camera: every camera stops next.
            desk.ports.resume = lambda names: None
            try:
                desk.close()
            except Exception as e:
                self.log.warning(f'onboarding  {e}')
        with self._restart_lock:
            headless.shutdown_units(list(self.units.values()), self.log, self.video)


ROUTER_DEBOUNCE_S = 1.0
# A router hold that is never released ends after this; an apply takes 30 s at most for an address change.
ROUTER_HOLD_MAX_S = 120.0
ROUTER_CONF_KEY = 'mavlink.router_conf'
ROUTER_MANAGE_KEY = 'mavlink.router_manage'
# Camera keys whose change rewrites the managed router blocks.
ROUTER_TRIGGER_KEYS = ('ip', 'port')
ROUTER_TRIGGER_PREFIX = 'mavlink.'
ROUTE_KEYS = (('listen_port', 'mavlink.endpoint.port'), ('camera_component_id', 'mavlink.camera_component_id'),
              ('gimbal_component_id', 'mavlink.gimbal_component_id'))


def hand_route_refusal(route: dict, cameras: int = 0) -> str:
    """The condition of a route read from a camera file whose port or ids lie outside the sets the bridge assigns
    from, '' when none does; a route without a gimbal id presents no gimbal device. cameras is the fleet size."""
    from . import mavlink_router as mr
    (_, port_key), (_, camera_key), (_, gimbal_key) = ROUTE_KEYS
    port = route.get('listen_port')
    why = mr.listen_port_refusal(port, mr.relay_feed_ports(cameras))
    if why:
        return f'{port_key} {port!r} {why}'
    for key, value, ids in ((camera_key, route.get('camera_component_id'), mr.CAMERA_COMPONENT_IDS),
                            (gimbal_key, route.get('gimbal_component_id'), mr.GIMBAL_COMPONENT_IDS)):
        if value is None and key == gimbal_key:
            continue
        if not (isinstance(value, int) and not isinstance(value, bool) and value in ids):
            from .web_api import values_text
            return f'{key} {value!r} is not {values_text(ids)}'
    return ''


def home_config_root() -> Path:
    return Path.home() / '.config' / 'skydroid_bridge'


class RouterSync:
    """Keeps the managed MAVLink router blocks in step with the camera files; an edit batch restarts the router once."""

    def __init__(self, store, log, router=None, on_routes=None, debounce_s: float = ROUTER_DEBOUNCE_S):
        from .mavlink_router import MavlinkRouter
        self.store = store
        self.log = log
        self.router = router if router is not None else MavlinkRouter()
        self.on_routes = on_routes
        # Called with (camera, values) after each route write, so the write leaves no restart pending.
        self.on_written = None
        self.debounce_s = float(debounce_s)
        self.routes: dict = {}
        self._said: set = set()
        self._event = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._held_until: float | None = None

    def written(self, name: str, values: dict) -> None:
        if any(k in ROUTER_TRIGGER_KEYS or str(k).startswith(ROUTER_TRIGGER_PREFIX) for k in values or {}):
            self.poke()

    def changed(self, name: str, kind: str) -> None:
        self.poke()

    def poke(self) -> None:
        with self._lock:
            if self._stop.is_set():
                return
            self._event.set()
            if self._thread is None:
                self._thread = threading.Thread(target=self._loop, name='router-sync', daemon=True)
                self._thread.start()

    def hold(self, on: bool) -> None:
        """While held, a poke only marks the sync due; the release runs one debounced sync, so a batch of writes
        restarts the router once. A hold not released ends after ROUTER_HOLD_MAX_S."""
        with self._lock:
            self._held_until = time.monotonic() + ROUTER_HOLD_MAX_S if on else None
        if not on:
            self.poke()

    def held(self) -> bool:
        with self._lock:
            if self._held_until is not None and time.monotonic() >= self._held_until:
                self._held_until = None
                self.log.warning(f'router  hold ended after {ROUTER_HOLD_MAX_S:g} s without a release')
            return self._held_until is not None

    def stop(self) -> None:
        with self._lock:
            self._stop.set()
            self._event.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=5.0)

    def _loop(self) -> None:
        while True:
            self._event.wait()
            self._event.clear()
            while not self._stop.wait(self.debounce_s) and (self._event.is_set() or self.held()):
                self._event.clear()
            if self._stop.is_set():
                return
            self.sync_logged()

    def sync_logged(self) -> None:
        try:
            self.sync()
        except Exception as e:
            self.log.error(f'router  sync failed: {type(e).__name__}: {e}')

    def _say(self, line: str) -> None:
        if line not in self._said:
            self._said.add(line)
            self.log.warning(line)

    def _cameras(self) -> list:
        """(entry, camera file, MAVLink on) of each camera file."""
        out = []
        for entry in self.store.list_cameras():
            doc = self.store.load_camera(entry.name)
            out.append((entry, doc, headless.switch_on(headless.cfg_get(doc, 'mavlink.enabled'))))
        return out

    def _take(self, routes: dict) -> None:
        moved = sorted(n for n in set(routes) | set(self.routes) if routes.get(n) != self.routes.get(n))
        self.routes = routes
        if moved and callable(self.on_routes):
            self.on_routes(moved)

    def _hand_routes(self) -> dict:
        """The route of each camera with MAVLink on as its camera file records it; none for a camera whose port or ids
        lie outside the sets the bridge assigns from."""
        routes = {}
        cameras = self._cameras()
        for entry, doc, on in cameras:
            if not on:
                continue
            route = {k: headless.cfg_get(doc, path) for k, path in ROUTE_KEYS}
            why = hand_route_refusal(route, len(cameras))
            if why:
                self._say(f'{entry.name}.mavlink  refused - {why}. Correct it in {entry.file}.')
                continue
            routes[entry.name] = route
        return routes

    def sync(self):
        """One rewrite of the managed blocks; None when no router runs, the file is refused or it is managed by hand.
        Each camera with MAVLink on keeps the port and ids its camera file records where they are free; by hand it
        listens on them as recorded."""
        from . import mavlink_router as mr
        node = self.store.load_node()
        conf = str(headless.cfg_get(node, ROUTER_CONF_KEY, '') or '')
        self.router.path_override = conf or None
        self.router.manage = mr.manage_switch(headless.cfg_get(node, ROUTER_MANAGE_KEY))
        if not self.router.manage:
            self._take(self._hand_routes())
            return None
        if not self.router.running():
            return None
        wants, names, docs = [], {}, {}
        for entry, doc, on in self._cameras():
            docs[entry.name] = doc
            recorded = {k: headless.cfg_get(doc, path) for k, path in ROUTE_KEYS}
            want = mr.CameraWant(entry.ip, int(entry.port), on, **recorded)
            names[want.name] = entry.name
            wants.append(want)
        try:
            result = self.router.sync(wants)
        except services.Refused as e:
            self._say(str(e))
            return None
        for line in result['refusals']:
            self._say(line)
        for block in result['foreign']:
            self._say(f'router  [UdpEndpoint {block}] in {result["path"]} is not managed by the bridge. '
                      'Delete it on the Node tab.')
        routes = {}
        for block, got in result['assigned'].items():
            name = names[block]
            route = {k: getattr(got, k) for k, _ in ROUTE_KEYS}
            routes[name] = route
            differ = {path: route[k] for k, path in ROUTE_KEYS
                      if route[k] is not None and headless.cfg_get(docs[name], path) != route[k]}
            if differ:
                try:
                    self.store.write_camera(name, differ)
                except Exception as e:
                    self.log.warning(f'{name}.mavlink  not saved to the camera file, {headless.config_refusal(e)}')
                else:
                    if callable(self.on_written):
                        self.on_written(name, differ)
        if result['changed']:
            self.log.info(f'router  {result["path"]} managed blocks for {", ".join(sorted(routes)) or "no camera"}')
        self._take(routes)
        return result


def mavlink_node_keys(flat: dict) -> dict:
    """Returns the mavlink. node keys a MAVLink adapter reads once at its start."""
    return {k: v for k, v in flat.items() if k.startswith('mavlink.') and k not in (ROUTER_CONF_KEY, ROUTER_MANAGE_KEY)}


def list_changes(before: dict, after: dict) -> str:
    """One line naming the cameras created, deleted, renamed and moved between two {name: file} maps, or ''."""
    by_file = {f: n for n, f in before.items()}
    renamed = {by_file[f]: n for n, f in after.items() if f in by_file and by_file[f] != n}
    created = sorted(n for n in after if (n not in before or n in renamed) and n not in renamed.values())
    deleted = sorted(n for n in before if n not in after and n not in renamed)
    moved = sorted(n for n in after if n in before and after[n] != before[n]
                   and n not in renamed and n not in renamed.values())
    parts = []
    if created:
        parts.append('created ' + ', '.join(created))
    if deleted:
        parts.append('deleted ' + ', '.join(deleted))
    if renamed:
        parts.append('renamed ' + ', '.join(f'{a} to {b}' for a, b in sorted(renamed.items())))
    if moved:
        parts.append('moved ' + ', '.join(f'{n} to {after[n]}' for n in moved))
    return f'cameras  {"; ".join(parts)}' if parts else ''


def default_fleet() -> Path:
    """The legacy cameras.yaml the first start splits into the config folder."""
    return headless.workspace_root() / 'config' / 'cameras.yaml'


def default_config_dir() -> str:
    return str(headless.config_store_module().config_root())


def node_switches(flat: dict) -> 'headless.NodeSwitches':
    """The core runs every camera without its ROS and MAVLink branches; the adapters serve them and feed it."""
    return headless.NodeSwitches(ros=False, mavlink=False, adapters=True,
                                 discovery=headless.flag(flat.get('discovery.enabled'), True))


def start_camera(name: str, cfg: dict, node, log):
    """Builds and starts one camera; None with one error line when it cannot be built."""
    for key in NODE_SWITCHES:
        value = headless.cfg_get(cfg, key)
        if switch_unclear(value):
            log.warning(f'{name} {key}  {value} is not true or false, read as off. Write true or false.')
    try:
        unit = headless.build_unit(name, cfg, node, logging.getLogger(f'{headless.NODE_NAME}.{name}'), log)
        headless.attach_frame_photos(unit)
        headless.start_unit(unit, log, headless.STATUS_RATE_HZ)
    except Exception as e:
        log.error(f'{name}  {e}')
        return None
    log.info(f'{name}  {unit.profile.model} {unit.ip}')
    return unit


def start_units(flat: dict, log, store=None) -> list:
    """Builds and starts every configured camera without its ROS and MAVLink branches."""
    node = node_switches(flat)
    configs = headless.fleet_configs(flat, node, log, store)
    if not configs:
        log.info('cameras  none configured. Add a camera on the configuration page.')
    units = [start_camera(name, cfg, node, log) for name, cfg in configs.items()]
    return [u for u in units if u is not None]


def settle_media_folder(path: str, flat: dict, log, store=None, legacy: str = '') -> dict:
    """Moves media of the old workspace layout into the media folder once and rewrites recording.folder."""
    anchor = legacy or path
    value = flat.get('recording.folder')
    ws = headless.workspace_root()
    if not isinstance(value, str) or not value.strip():
        return flat
    if media.legacy_move_applies(ws, anchor, value):
        reply = media.move_legacy_media(ws, anchor, media.media_root(media.MEDIA_FOLDER_DEFAULT),
                                        log_line=log.info, value=value)
        if not reply.get('ok'):
            return flat
        new = media.MEDIA_FOLDER_DEFAULT
    else:
        # A relative value in a workspace fleet file meant a workspace path: it becomes absolute, without a move.
        v = value.strip()
        try:
            in_config = Path(anchor).resolve().parent == ws.resolve() / 'config'
        except OSError:
            in_config = False
        if not in_config or v.startswith(('~', '/')):
            return flat
        new = str(ws / v)
    why = headless.write_node_key(path, 'recording.folder', new, store=store)
    if why:
        log.warning(f'recording.folder  {value} not replaced by {new}: {why}')
        return flat
    log.info(f'recording.folder  {value} replaced by {new}')
    return dict(flat, **{'recording.folder': new})


def legacy_media_value(legacy: str):
    """recording.folder of the legacy cameras.yaml, None without one."""
    if not legacy or not os.path.isfile(legacy):
        return None
    try:
        value = headless.read_fleet_file(legacy).get('recording.folder')
    except Exception:
        return None
    return value if isinstance(value, str) else None


def open_config(root: str, legacy: str, log) -> tuple:
    """(store, owner lock, refusal) of the config folder: legacy split into it first; (None, None, why) when held."""
    cs = headless.config_store_module()
    try:
        for created in cs.init_root(root):
            log.info(f'config  {created} created')
    except OSError as e:
        why = f'config  {root} not created: {e.strerror or e}. Check the folder and its owner.'
        log.error(why)
        return None, None, why
    owner = cs.acquire_owner(root)
    if owner is None:
        why = f'refused - another core holds {root}. Stop it first.'
        log.error(why)
        return None, None, why
    refused = ''
    if legacy:
        report = cs.migrate(legacy, root, owner=owner)
        if report.status in ('refused', 'held'):
            refused = report.text
            log.error(report.text)
        elif report.status != 'nothing':
            log.info(report.text)
    store = cs.ConfigStore(root)
    for line in store.check():
        log.warning(line)
    return store, owner, refused


def start_router_sync(store, root, log, router=None, on_routes=None, on_written=None):
    """The router sync of the config folder, wired to its writes; None for a folder other than the service user's."""
    if router is None:
        try:
            if Path(root).expanduser().resolve() != home_config_root().resolve():
                return None
        except OSError:
            return None
    sync = RouterSync(store, log, router, on_routes)
    sync.on_written = on_written
    store.on_written = sync.written
    store.on_changed = sync.changed
    # The adapters start once the core is ready and read their router blocks as they connect.
    sync.sync_logged()
    return sync


def run(path: str, log, stop: threading.Event, legacy: str = '', router=None) -> int:
    """Runs the core on the config folder at path until stop is set; READY=1 is sent once the control socket listens."""
    sync = None
    # The split writes the media folder absolute; the old layout is recognised by its previous value.
    before = legacy_media_value(legacy)
    store, owner, refused = open_config(path, legacy, log)
    if store is None:
        return 1
    try:
        flat = headless.store_flat(store)
    except Exception as e:
        refused = refused or f'config  {path} rejected: {headless.config_refusal(e)}'
        log.error(refused)
        flat = {}
    else:
        if before is not None:
            seen = dict(flat, **{'recording.folder': before})
            settled = settle_media_folder(path, seen, log, store, legacy)
            if settled is not seen:
                flat = dict(flat, **{'recording.folder': settled['recording.folder']})
    try:
        units = start_units(flat, log, store)
        video = headless.start_video(units, log)
        context = CoreContext(units, store, video, refused, log)
        server = start_control_plane(context, flat, log)
        if server is None:
            context.shutdown()
            return 1
        context.on_fleet_changed = server.hub.fleet_changed
        sync = start_router_sync(store, path, log, router,
                                 on_routes=functools.partial(server.hub.fleet_changed, kind='route'),
                                 on_written=context._written)
        if sync is not None:
            context.router_sync = sync
            context.router = sync.router
        search = headless.CameraSearch(context.read_flat, store, context.cameras_found, log,
                                       hold=context.onboarding_open, down=context.down_models)
        search.start()
        services.sd_notify('READY=1')
        try:
            stop.wait()
        finally:
            services.sd_notify('STOPPING=1')
            search.stop()
            # Closed first: no web action reaches a camera that is stopping.
            headless.close_control_plane(server, log)
            context.shutdown()
        return 0
    finally:
        if sync is not None:
            sync.stop()
        owner.release()


def main(argv=None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    p = argparse.ArgumentParser(prog='skydroid_cam_bridge core',
                                description='Core service: camera links, video, config files and control socket.')
    p.add_argument('--config-dir', default=None, help='config folder: node.yaml and cameras/')
    p.add_argument('--legacy', default=None, help='cameras.yaml split into the config folder at start')
    p.add_argument('--log-level', default='info', choices=('debug', 'info', 'warning', 'error'))
    a = p.parse_args(args)
    root = os.path.abspath(a.config_dir or default_config_dir())
    why = headless.config_dir_refusal(root)
    if why:
        print(why, file=sys.stderr)
        return 2
    logging.basicConfig(level=a.log_level.upper(), format=LOG_FORMAT)
    log = logging.getLogger(headless.NODE_NAME)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    legacy = os.path.abspath(a.legacy) if a.legacy else str(default_fleet())
    return run(root, log, stop, legacy)


if __name__ == '__main__':
    sys.exit(main())
