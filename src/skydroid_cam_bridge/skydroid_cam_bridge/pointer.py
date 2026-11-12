"""This module runs the gimbal pointing state machine and its loop thread over a GimbalPort."""

from __future__ import annotations

import enum
import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional, Protocol, runtime_checkable

from . import pointing as pt
from .profiles import ANGLE_TAGS, CONTROL_DEFAULTS, CONTROL_LOOPS, LOOP_HZ_RANGE
from .vehicle_state import ATTITUDE_TIMEOUT_S, MAVLINK, POSITION_TIMEOUT_S, TF

FLAG_RETRACT = 1
FLAG_NEUTRAL = 2
FLAG_YAW_LOCK = 16
FLAG_YAW_IN_VEHICLE_FRAME = 32
FLAG_YAW_IN_EARTH_FRAME = 64

SOURCES = ('ros', 'mavlink')
# Names of the vehicle input a refusal points at, per branch and kind.
INPUTS = {(TF, 'attitude'): 'TF pose', (TF, 'position'): 'TF pose',
          (MAVLINK, 'attitude'): 'autopilot attitude', (MAVLINK, 'position'): 'autopilot position'}
LOOP_HZ_MIN, LOOP_HZ_MAX = LOOP_HZ_RANGE
# Camera handling of rate frames closer than 40 ms apart is unknown.
RATE_FLOOR_S = 0.04
STOP_REPEATS = 3
STOP_SPACING_S = 0.03
# Absorbs float rounding of tick stamps only, so a 25 Hz loop is never halved by the floor.
FLOOR_EPS_S = 1e-6
# Vendor default speed byte 0x10 at 0.5 dps per unit.
SLEW_DPS = 8.0


@runtime_checkable
class GimbalPort(Protocol):
    """Gimbal surface the pointer drives in TOP signs, degrees and body-relative yaw."""

    # Optional stop_repeats: sends per stop(); below STOP_REPEATS the pointer repeats stop() itself.
    limits: dict
    axes: tuple
    rate_unit_dps: float
    has_angle_command: bool
    has_attitude_feedback: bool

    def set_rate(self, yaw_dps: float, pitch_dps: float) -> Any: ...

    def set_angle(self, yaw_deg: Optional[float], pitch_deg: Optional[float], speed: int) -> Any: ...

    def stop(self) -> Any: ...

    def on_attitude(self, cb: Callable[[float, float, float, float], None]) -> None: ...


class Mode(enum.Enum):
    FOLLOW = 'follow'
    RATE = 'rate'
    ANGLE_VEHICLE = 'angle_vehicle'
    ANGLE_EARTH = 'angle_earth'
    HEADING_HOLD = 'heading_hold'
    SOFT_FOLLOW = 'soft_follow'
    TRACK = 'track'
    MAVLINK = 'mavlink'


# GimbalState mode codes; Mode.MAVLINK takes the code of the setpoint it runs (mode_code).
MODE_CODES = {
    Mode.FOLLOW: 0,
    Mode.ANGLE_VEHICLE: 1,
    Mode.ANGLE_EARTH: 2,
    Mode.HEADING_HOLD: 2,
    Mode.SOFT_FOLLOW: 3,
    Mode.TRACK: 4,
    Mode.RATE: 7,
}

IDLE_MODES = (Mode.FOLLOW, Mode.SOFT_FOLLOW)
EARTH_MODES = (Mode.ANGLE_EARTH, Mode.HEADING_HOLD, Mode.SOFT_FOLLOW, Mode.TRACK)


def mode_code(mode: Mode, goal: Optional[dict] = None, passthrough: bool = False) -> int:
    """GimbalState mode code; a MAVLink setpoint reads as rate, earth frame angle or vehicle frame angle."""
    if mode is Mode.MAVLINK:
        if passthrough:
            return MODE_CODES[Mode.RATE]
        return MODE_CODES[Mode.ANGLE_EARTH if (goal or {}).get('frame') == 'earth' else Mode.ANGLE_VEHICLE]
    return MODE_CODES.get(mode, MODE_CODES[Mode.FOLLOW])


@dataclass
class CommandResult:
    success: bool
    message: str = ''
    applied_yaw_deg: float = math.nan
    applied_pitch_deg: float = math.nan
    clamped: bool = False


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _get(obj, *names):
    if obj is None:
        return None
    for name in names:
        if isinstance(obj, dict):
            if name in obj:
                return obj[name]
        elif hasattr(obj, name):
            return getattr(obj, name)
    return None


@dataclass
class _Vehicle:
    roll: float = math.nan
    pitch: float = math.nan
    yaw: float = math.nan
    yaw_rate: float = 0.0
    attitude_age: float = math.inf
    ned: Optional[tuple] = None
    vel: tuple = (0.0, 0.0, 0.0)
    position_age: float = math.inf
    branch: str = ''
    attitude_timeout: float = ATTITUDE_TIMEOUT_S
    position_timeout: float = POSITION_TIMEOUT_S

    def input(self, kind: str) -> str:
        """The vehicle input of kind attitude or position this state reads, for a refusal's way out."""
        return INPUTS.get((self.branch, kind), f'vehicle {kind} feed')


def _age(sub, now: float) -> float:
    stamp = _get(sub, 'stamp')
    return now - float(stamp) if _finite(stamp) else math.inf


def read_vehicle(snap, now: float) -> _Vehicle:
    """Fields of a vehicle_state.VehicleSnapshot (attributes or dict keys) the loop uses; ages against snap.taken."""
    out = _Vehicle()
    if snap is None:
        return out
    taken = _get(snap, 'taken')
    if _finite(taken):
        now = float(taken)
    branch = _get(snap, 'branch')
    out.branch = str(branch) if branch else ''
    for field, key in (('attitude_timeout', 'attitude_timeout_s'), ('position_timeout', 'position_timeout_s')):
        limit = _get(snap, key)
        if _finite(limit) and limit >= 0.0:
            setattr(out, field, float(limit))
    att = _get(snap, 'attitude')
    vals = [_get(att, 'roll', 'roll_deg'), _get(att, 'pitch', 'pitch_deg'), _get(att, 'yaw', 'yaw_deg')]
    if att is not None and all(_finite(v) for v in vals):
        out.roll, out.pitch, out.yaw = (float(v) for v in vals)
        rate = _get(att, 'heading_rate', 'yaw_rate_dps')
        out.yaw_rate = float(rate) if _finite(rate) else 0.0
        out.attitude_age = _age(att, now)
    loc = _get(snap, 'local', 'position')
    ned = (_get(loc, 'north'), _get(loc, 'east'), _get(loc, 'down'))
    if loc is not None and all(_finite(v) for v in ned):
        out.ned = tuple(float(v) for v in ned)
        vel = (_get(loc, 'v_north'), _get(loc, 'v_east'), _get(loc, 'v_down'))
        out.vel = tuple(float(v) if _finite(v) else 0.0 for v in vel)
        out.position_age = _age(loc, now)
    return out


@dataclass
class _Target:
    yaw: Optional[float] = None
    pitch: Optional[float] = None
    ff_yaw: float = 0.0
    ff_pitch: float = 0.0
    bearing: float = math.nan
    distance: float = math.nan
    yaw_sat: bool = False
    pitch_sat: bool = False
    stop_reason: str = ''
    idle_reason: str = ''
    stale_age: float = math.inf
    stale_limit: float = math.inf
    stale_input: str = ''


class _AngleWorker:
    """Sends the latest angle command or stop set off the calling thread; set_angle blocks up to the request timeout."""

    def __init__(self, port: GimbalPort, log: logging.Logger, port_lock: threading.Lock,
                 generation: Callable[[], int], stop: Callable[[int], None]):
        self._port = port
        self._log = log
        self._port_lock = port_lock
        self._generation = generation
        self._stop = stop
        self._cond = threading.Condition()
        self._slot: Optional[tuple] = None
        self._run = True
        self._thread = threading.Thread(target=self._loop, name='pointer-angle', daemon=True)
        self._thread.start()

    def post(self, gen: int, cmd: tuple) -> None:
        with self._cond:
            self._slot = (gen, cmd)
            self._cond.notify()

    def clear(self) -> None:
        with self._cond:
            self._slot = None

    def close(self) -> None:
        with self._cond:
            self._run = False
            self._cond.notify()
        self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        while True:
            with self._cond:
                while self._run and self._slot is None:
                    self._cond.wait()
                if not self._run:
                    return
                (gen, cmd), self._slot = self._slot, None
            if cmd == ('stop',):
                self._stop(gen)
                continue
            with self._port_lock:
                if gen != self._generation():
                    continue
                try:
                    self._port.set_angle(*cmd)
                except Exception as e:
                    self._log.warning(f'gimbal/pointing_state  angle command failed {e}')


def vehicles_by_source(vehicle) -> dict:
    """{source: vehicle state}: a mapping as given without its None entries; one state under its branch's source."""
    if vehicle is None:
        return {}
    if isinstance(vehicle, dict):
        return {str(s): v for s, v in vehicle.items() if v is not None}
    # A TF state serves ROS commands only, a MAVLink state MAVLink commands only.
    branch = getattr(vehicle, 'branch', None)
    if branch is None:
        return {s: vehicle for s in SOURCES}
    return {'ros' if branch == TF else 'mavlink': vehicle}


class Pointer:
    """Pointing modes and the closed loop; the latest command wins; parameters are plain attributes read every tick."""

    def __init__(self, port: GimbalPort, vehicle=None, logger: Optional[logging.Logger] = None,
                 clock: Callable[[], float] = time.monotonic):
        """vehicle is {source: VehicleState}, or one state: a VehicleState serves its branch, any other every source."""
        self.port = port
        self.vehicles: dict = vehicles_by_source(vehicle)
        self.log = logger or logging.getLogger('skydroid_cam_bridge.pointer')
        self.clock = clock

        self.loop = CONTROL_DEFAULTS['loop']
        self.loop_hz = CONTROL_DEFAULTS['loop_hz']
        self.kp_yaw = CONTROL_DEFAULTS['kp_yaw']
        self.kp_pitch = CONTROL_DEFAULTS['kp_pitch']
        self.ki_yaw = CONTROL_DEFAULTS['ki_yaw']
        self.max_rate_dps = CONTROL_DEFAULTS['max_rate_dps']
        self.max_accel_dps2 = CONTROL_DEFAULTS['max_accel_dps2']
        self.deadband_deg = CONTROL_DEFAULTS['deadband_deg']
        self.latency_s = CONTROL_DEFAULTS['latency_s']
        self.resend_s = CONTROL_DEFAULTS['resend_s']
        # True when every angle tag of the profile goes unanswered; the held angle then goes out once.
        self.angle_unanswered = False
        self.slew_dps = SLEW_DPS

        self.rate_zoom_scaled = False
        self.zoom_factor = 1.0
        self.rate_cmd_timeout_s = 0.5

        self.follow_time_constant_s = 0.0
        self.follow_deadband_deg = 0.0
        self.follow_offset_deg = 0.0

        self.track_min_horiz_m = 2.0
        self.lever_arm_flu = (0.0, 0.0, 0.0)
        self.yaw_hysteresis_deg = 10.0

        self.position_hold_s = 5.0
        self.gimbal_timeout_s = 0.5

        self.mavlink_epsilon_deg = 0.1
        self.mavlink_manager: Optional[tuple] = None

        self.join_timeout_s = 2.0
        self.stop_spacing_s = STOP_SPACING_S

        self._lock = threading.RLock()
        # Port calls and the generation check run under one lock so a stop is never followed by a stale command.
        self._port_lock = threading.Lock()
        self._gen = 0
        self._state_cbs: list[Callable[[dict], None]] = []

        self._mode = Mode.FOLLOW
        self._source = ''
        self._goal: dict = {}
        self._kind = 'angle'
        self._passthrough = False
        self._gimbal: Optional[tuple] = None
        self._rate_in = (0.0, 0.0)
        self._rate_in_time = -math.inf
        self._rate_out = [0.0, 0.0]
        self._integral = 0.0
        self._sent_angle: Optional[tuple] = None
        self._sent_time = -math.inf
        self._last_angle: Optional[tuple] = None
        self._stopped = False
        self._stop_reason = ''
        self._last_tick: Optional[float] = None
        self._soft_heading: Optional[float] = None
        self._soft_paused = False
        # Soft follow entered with no command keeps the camera's own yaw in place of follow_offset_deg.
        self._soft_own = False
        self._soft_yaw: Optional[float] = None
        self._prev_yaw: Optional[float] = None
        self._pos_stale_since: Optional[float] = None
        self._frozen: Optional[tuple] = None
        self._mav_last: Optional[tuple] = None
        # (yaw, pitch, yaw rate, pitch rate, roll, flags) the manager sent last, kept for an adapter that starts again.
        self.mavlink_seen: Optional[tuple] = None
        self._published: Optional[dict] = None
        self._log_once: set = set()
        self._rate_sent_at = -math.inf
        self._rate_pending: Optional[tuple] = None
        self._mav_neutral = False

        self._thread: Optional[threading.Thread] = None
        self._run = False
        self._wake = threading.Event()
        self._worker: Optional[_AngleWorker] = None
        port.on_attitude(self._on_gimbal_attitude)

    def on_state(self, cb: Callable[[dict], None]) -> None:
        """cb(PointingState fields as a dict, plus stamp and mode_name) at loop_hz while active, on change in follow."""
        self._state_cbs.append(cb)

    def use_vehicles(self, vehicle) -> None:
        """Replaces the vehicle states read per command source; takes what the constructor's vehicle takes."""
        with self._lock:
            self.vehicles = vehicles_by_source(vehicle)

    def apply_profile(self, profile) -> None:
        """Loop keys of the profile; a missing or bad value keeps the default."""
        block = getattr(profile, 'control', None)
        block = block if isinstance(block, dict) else {}
        for key, default in CONTROL_DEFAULTS.items():
            value = block.get(key, default)
            if key == 'loop':
                value = value if value in CONTROL_LOOPS else default
            elif not (_finite(value) and value >= 0.0):
                value = default
            setattr(self, key, value if key == 'loop' else float(value))
        angle_tags = set(getattr(profile, 'supports', None) or ()) & set(ANGLE_TAGS)
        self.angle_unanswered = bool(angle_tags) and angle_tags <= set(getattr(profile, 'unanswered', None) or ())

    def _on_gimbal_attitude(self, yaw: float, pitch: float, roll: float, t_mono: float) -> None:
        with self._lock:
            self._gimbal = (float(yaw), float(pitch), float(roll), float(t_mono))

    @property
    def mode(self) -> Mode:
        return self._mode

    @property
    def source(self) -> str:
        return self._source

    @property
    def closed_loop(self) -> bool:
        """True when a rate or angle loop may run on this port."""
        return self._loop_kind() is not None

    def loop_period_s(self) -> float:
        """Tick period from gimbal.control.loop_hz bounded to LOOP_HZ_MIN..LOOP_HZ_MAX."""
        hz = float(self.loop_hz) if _finite(self.loop_hz) else LOOP_HZ_MIN
        bounded = pt.clamp(hz, LOOP_HZ_MIN, LOOP_HZ_MAX)
        if bounded != hz:
            self._warn_once(f'loop_hz {hz}', f'gimbal.control.loop_hz  {hz:g} Hz outside '
                                             f'{LOOP_HZ_MIN:g} to {LOOP_HZ_MAX:g}, using {bounded:g} Hz')
        return 1.0 / bounded

    @staticmethod
    def _no_loop(what: str) -> str:
        return f'{what}  needs GAM or GAC on this model. Use gimbal/rate_cmd.'

    def start(self) -> bool:
        """Starts the loop thread; False while a previous loop thread is still alive after shutdown."""
        if self._thread is not None:
            if self._thread.is_alive():
                if self._run:
                    return True
                self.log.warning('gimbal/pointing_state  loop thread alive, start refused. '
                                 'Call shutdown again once the port call returns.')
                return False
            self._thread = None
        self._run = True
        if self._worker is None:
            self._worker = _AngleWorker(self.port, self.log, self._port_lock, lambda: self._gen,
                                        stop=lambda gen: self._send_stop(gen, self._stop_failed))
        self._thread = threading.Thread(target=self._thread_main, name='pointer', daemon=True)
        self._thread.start()
        return True

    def shutdown(self) -> None:
        """Stops the loop thread and, unless in native follow, the gimbal."""
        self._run = False
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=self.join_timeout_s)
            if self._thread.is_alive():
                self.log.warning(f'gimbal/pointing_state  loop thread alive after {self.join_timeout_s:.1f} s. '
                                 'Check the camera link.')
            else:
                self._thread = None
        with self._lock:
            active = self._mode is not Mode.FOLLOW
            if active:
                self._enter(Mode.FOLLOW, self._source, {}, self._loop_kind() or 'angle')
                self._clear_motion()
            gen = self._gen
        if self._worker is not None:
            self._worker.close()
            self._worker = None
        if active:
            self._call_stop(gen)

    def _thread_main(self) -> None:
        deadline = time.monotonic()
        while self._run:
            try:
                self.step()
            except Exception as e:
                self._warn_once('tick', f'gimbal/pointing_state  tick failed {e!r}')
            period = self.loop_period_s()
            deadline += period
            now = time.monotonic()
            if deadline < now:
                deadline = now + period
            due = self._pending_due()
            if due is not None:
                wait = min(deadline - now, due - self.clock())
                if not self._wake.wait(timeout=max(0.0, wait)):
                    self.flush_rate()
                now = time.monotonic()
            if not self._wake.is_set():
                self._wake.wait(timeout=max(0.0, deadline - now))
            if self._wake.is_set():
                self._wake.clear()
                deadline = time.monotonic()

    def _pending_due(self) -> Optional[float]:
        with self._lock:
            return None if self._rate_pending is None else self._rate_sent_at + RATE_FLOOR_S

    def flush_rate(self, now: Optional[float] = None) -> bool:
        """Sends a rate held back by the 40 ms floor once the floor has passed; True when sent."""
        with self._lock:
            now = self.clock() if now is None else now
            pending = self._rate_pending
            if pending is None or now - self._rate_sent_at < RATE_FLOOR_S - FLOOR_EPS_S:
                return False
            self._rate_pending = None
            gen, y, p = pending
            if gen != self._gen:
                return False
            self._rate_sent_at = now
        self._act(('rate', y, p), gen)
        return True

    def command_rate(self, yaw_dps: float, pitch_dps: float, source: str = 'ros') -> CommandResult:
        """Manual rate input, stopped by the rate_cmd_timeout_s watchdog."""
        with self._lock:
            refusal = self._admit(source)
            if refusal:
                return CommandResult(False, refusal)
            rate = (float(yaw_dps) if _finite(yaw_dps) and 'yaw' in self.port.axes else 0.0,
                    float(pitch_dps) if _finite(pitch_dps) else 0.0)
            if not (self._mode is Mode.RATE and self._source == source):
                self._enter(Mode.RATE, source, {}, 'rate')
                self._passthrough = True
            self._rate_in = rate
            self._rate_in_time = self.clock()
        self._wake.set()
        return CommandResult(True)

    def command_angle(self, yaw_deg: Optional[float], pitch_deg: Optional[float], frame: str = 'vehicle',
                      slew_dps: Optional[float] = None, source: str = 'ros') -> CommandResult:
        """Angle target, yaw from the nose in frame vehicle or a heading in frame earth; None or NaN leaves an axis."""
        if frame not in ('vehicle', 'earth'):
            return CommandResult(False, f'gimbal/angle  frame {frame!r} unknown. Send vehicle or earth.')
        goal = {'yaw': float(yaw_deg) if _finite(yaw_deg) else None,
                'pitch': float(pitch_deg) if _finite(pitch_deg) else None, 'slew': slew_dps}
        if goal['yaw'] is None and goal['pitch'] is None:
            return CommandResult(False, 'gimbal/angle  yaw and pitch NaN. Send at least one angle.')
        return self._start(Mode.ANGLE_EARTH if frame == 'earth' else Mode.ANGLE_VEHICLE, source, goal, 'gimbal/angle')

    def hold_heading(self, on: bool, source: str = 'ros') -> CommandResult:
        """Holds the camera's current compass heading and pitch; off returns to follow."""
        if not on:
            return self.release(source)
        with self._lock:
            if self._loop_kind() is None:
                return CommandResult(False, self._no_loop('gimbal/hold_heading'))
            now = self.clock()
            veh = self._vehicle(now, source)
            if self.port.has_attitude_feedback:
                g = self._gimbal
                g_age = now - g[3] if g is not None else math.inf
                if g_age > self.gimbal_timeout_s:
                    return CommandResult(False, f'gimbal/hold_heading  gimbal attitude stale {self._fmt_age(g_age)}, '
                                                f'limit {self.gimbal_timeout_s:.2f} s. Check the camera link.')
                gyaw, pitch = g[0], g[1]
            else:
                last = self._last_angle or (None, None)
                gyaw = last[0] if last[0] is not None else (self._prev_yaw or 0.0)
                pitch = last[1]
            psi = self._predicted_heading(veh) if math.isfinite(veh.attitude_age) else veh.yaw
            heading = pt.wrap360(psi + gyaw) if _finite(veh.yaw) else None
        if heading is None:
            return CommandResult(False, 'gimbal/hold_heading  vehicle attitude unavailable. '
                                        f'Check the {veh.input("attitude")}.')
        return self._start(Mode.HEADING_HOLD, source, {'yaw': heading, 'pitch': pitch, 'slew': None},
                           'gimbal/hold_heading')

    def track_target(self, locate: Callable[[], Optional[tuple]], source: str = 'ros') -> CommandResult:
        """Holds the gimbal on locate(), local NED metres read every tick; None from it holds the gimbal still."""
        return self._start(Mode.TRACK, source, {'locate': locate}, 'gimbal/track')

    def holds(self, locate) -> bool:
        """True while locate is the gimbal/track target in effect."""
        with self._lock:
            return self._mode is Mode.TRACK and self._goal.get('locate') is locate

    def end_track(self, locate) -> bool:
        """Returns to follow when locate is the gimbal/track target in effect; True when it was."""
        with self._lock:
            if self._mode is not Mode.TRACK or self._goal.get('locate') is not locate:
                return False
            self._go_idle(self._source)
            gen = self._gen
        self._call_stop(gen)
        return True

    def release(self, source: Optional[str] = None) -> CommandResult:
        """Returns to follow whichever source has control; the stop set goes out after the return."""
        with self._lock:
            active = self._mode not in IDLE_MODES
            self._go_idle(source or self._source)
            gen = self._gen
        if active:
            self._call_stop(gen)
        return CommandResult(True)

    def end_hold(self, source: str, reason: str = 'camera mode') -> bool:
        """Returns to follow from any mode but follow; the stop set is sent before the return. True when a mode ended.

        In follow it voids a stop set still queued by release or stop, so none is sent after the caller's command.
        """
        with self._lock:
            if self._mode is Mode.FOLLOW:
                self._gen += 1
                return False
            # A soft follow rate frame is a stop frame; soft follow resumes on the next pointer command.
            self._go_idle(source, soft=False)
            self._soft_paused = True
            gen = self._gen
        self._send_stop(gen, self._stop_failed)
        return True

    def stop(self, source: str = 'ros') -> CommandResult:
        """Stops motion and returns to follow; accepted from any source; the stop set goes out after the return."""
        with self._lock:
            self._go_idle(source)
            gen = self._gen
        self._call_stop(gen)
        return CommandResult(True)

    def forget_mavlink_setpoint(self) -> None:
        """Clears the replay filter so the next manager setpoint acts even when it repeats the last one."""
        with self._lock:
            self._mav_last = None

    def note_mavlink_setpoint(self, sp, latch: bool = False) -> None:
        """Keeps the manager's latest setpoint; latch, with none acted on yet, makes its unchanged repeat a replay."""
        vals = tuple(float(v) if _finite(v) else math.nan for v in list(sp)[:5]) + (int(list(sp)[5]),)
        with self._lock:
            self.mavlink_seen = vals
            if latch and self._mav_last is None:
                self._mav_last = vals[:4] + (vals[5],)
                self._mav_neutral = bool(vals[5] & FLAG_NEUTRAL)

    def set_mavlink_manager(self, sysid: int, compid: int) -> None:
        """Manager identity: setpoints act only from it, as gimbal protocol v2 defines."""
        with self._lock:
            self.mavlink_manager = (int(sysid), int(compid))

    def mavlink_setpoint(self, yaw_deg: float, pitch_deg: float, yaw_rate_dps: float, pitch_rate_dps: float,
                         flags: int, sender: tuple) -> bool:
        """GIMBAL_DEVICE_SET_ATTITUDE decoded to degrees; True when the setpoint was acted on."""
        sender = (int(sender[0]), int(sender[1]))
        sp = tuple(float(v) if _finite(v) else math.nan for v in (yaw_deg, pitch_deg, yaw_rate_dps, pitch_rate_dps))
        flags = int(flags)
        with self._lock:
            if self.mavlink_manager is None or sender != self.mavlink_manager:
                return False
            neutral_held = self._mav_neutral
            self._mav_neutral = bool(flags & FLAG_NEUTRAL)
            if flags & FLAG_NEUTRAL and neutral_held:
                return False
            changed = self._mav_last is None or self._mav_last[4] != flags or any(
                self._differs(a, b, wrap=i == 0) for i, (a, b) in enumerate(zip(self._mav_last[:4], sp)))
            if not changed:
                if self._mode is Mode.MAVLINK and self._passthrough:
                    self._rate_in_time = self.clock()
                return False
        # Only an acted-on setpoint is latched: a refused one must act when its unchanged replay is next admitted.
        acted = self._mavlink_act(sp, flags)
        if acted:
            with self._lock:
                self._mav_last = sp + (flags,)
        return acted

    def _mavlink_act(self, sp: tuple, flags: int) -> bool:
        yaw, pitch, yr, pr = sp
        if flags & FLAG_RETRACT:
            return False
        if flags & FLAG_NEUTRAL:
            goal = {'frame': 'vehicle', 'yaw': 0.0, 'pitch': 0.0, 'slew': None}
            return self._start(Mode.MAVLINK, 'mavlink', goal, 'GIMBAL_DEVICE_SET_ATTITUDE').success
        if not math.isfinite(yaw) and not math.isfinite(pitch):
            if not (math.isfinite(yr) or math.isfinite(pr)):
                return False
            with self._lock:
                if self._admit('mavlink'):
                    return False
                self._enter(Mode.MAVLINK, 'mavlink', {}, 'rate')
                self._passthrough = True
                self._rate_in = (yr if math.isfinite(yr) and 'yaw' in self.port.axes else 0.0,
                                 pr if math.isfinite(pr) else 0.0)
                self._rate_in_time = self.clock()
            self._wake.set()
            return True
        earth = bool(flags & FLAG_YAW_IN_EARTH_FRAME) or (
            bool(flags & FLAG_YAW_LOCK) and not flags & FLAG_YAW_IN_VEHICLE_FRAME)
        rates = [abs(r) for r in (yr, pr) if math.isfinite(r) and r != 0.0]
        goal = {'frame': 'earth' if earth else 'vehicle', 'yaw': yaw if math.isfinite(yaw) else None,
                'pitch': pitch if math.isfinite(pitch) else None, 'slew': max(rates) if rates else None}
        return self._start(Mode.MAVLINK, 'mavlink', goal, 'GIMBAL_DEVICE_SET_ATTITUDE').success

    def _differs(self, a: float, b: float, wrap: bool = False) -> bool:
        if math.isnan(a) or math.isnan(b):
            return math.isnan(a) != math.isnan(b)
        return abs(pt.wrap180(a - b) if wrap else a - b) > self.mavlink_epsilon_deg

    @staticmethod
    def _admit(source: str) -> str:
        if source not in SOURCES:
            return f'gimbal  source {source!r} unknown. Send ros or mavlink.'
        return ''

    def _loop_kind(self) -> Optional[str]:
        fb = bool(self.port.has_attitude_feedback)
        ang = bool(self.port.has_angle_command)
        want = self.loop if self.loop in CONTROL_LOOPS else 'auto'
        if want == 'angle' and ang:
            return 'angle'
        if fb:
            return 'rate'
        if ang:
            return 'angle'
        return None

    def _start(self, mode: Mode, source: str, goal: dict, what: str) -> CommandResult:
        with self._lock:
            refusal = self._admit(source)
            if refusal:
                return CommandResult(False, refusal)
            kind = self._loop_kind()
            if kind is None:
                return CommandResult(False, self._no_loop(what))
            earth = mode in EARTH_MODES or (mode is Mode.MAVLINK and goal.get('frame') == 'earth')
            earth_yaw = earth and goal.get('yaw') is not None
            if earth_yaw and 'yaw' not in self.port.axes:
                return CommandResult(False, f'{what}  earth yaw needs the yaw axis, absent on this model. '
                                            'Send vehicle frame pitch only.')
            now = self.clock()
            veh = self._vehicle(now, source)
            if earth_yaw and veh.attitude_age > veh.attitude_timeout:
                return CommandResult(False, f'{what}  vehicle attitude stale {self._fmt_age(veh.attitude_age)}, '
                                            f'limit {veh.attitude_timeout:.2f} s. Check the {veh.input("attitude")}.')
            self._enter(mode, source, goal, kind)
            tgt = self._resolve(mode, self._goal, veh, now, 0.0)
        self._wake.set()
        res = CommandResult(True)
        if tgt.yaw is not None:
            res.applied_yaw_deg = tgt.yaw
        if tgt.pitch is not None:
            res.applied_pitch_deg = tgt.pitch
        res.clamped = tgt.yaw_sat or tgt.pitch_sat
        if res.clamped:
            res.message = 'gimbal  target clamped to the gimbal limits'
        return res

    @staticmethod
    def _fmt_age(age: float) -> str:
        return 'never' if not math.isfinite(age) else f'{age:.2f} s'

    def _enter(self, mode: Mode, source: str, goal: dict, kind: str) -> None:
        self._gen += 1
        self._mode = mode
        self._source = source
        self._goal = dict(goal)
        self._kind = kind
        self._passthrough = False
        self._integral = 0.0
        self._sent_angle = None
        self._sent_time = -math.inf
        self._stopped = False
        self._stop_reason = ''
        self._pos_stale_since = None
        self._frozen = None
        self._soft_paused = False
        self._soft_own = False
        self._soft_yaw = None

    def _go_idle(self, source: str, soft: bool = True) -> None:
        idle = Mode.SOFT_FOLLOW if soft and self.follow_time_constant_s > 0 and self.closed_loop else Mode.FOLLOW
        self._enter(idle, source or '', {}, self._loop_kind() or 'angle')
        self._soft_heading = None
        self._clear_motion()

    def _clear_motion(self) -> None:
        self._rate_in = (0.0, 0.0)
        self._rate_out = [0.0, 0.0]
        self._rate_pending = None
        if self._worker is not None:
            self._worker.clear()

    def _call_stop(self, gen: int) -> None:
        """Stop set of a command call: on the worker when it runs, so the caller returns before the 30 ms spacing."""
        worker = self._worker
        if worker is not None:
            worker.post(gen, ('stop',))
            return
        self._send_stop(gen, self._stop_failed)

    def _stop_failed(self, e: Exception) -> None:
        self.log.warning(f'gimbal/stop  {e}')

    def _send_stop(self, gen: int, on_error: Callable[[Exception], None]) -> None:
        """Sends stop STOP_REPEATS times stop_spacing_s apart, once if the port repeats it; a newer command cancels."""
        given = getattr(self.port, 'stop_repeats', 1)
        repeats = 1 if isinstance(given, int) and not isinstance(given, bool) and given >= STOP_REPEATS \
            else STOP_REPEATS
        for i in range(repeats):
            if i:
                time.sleep(self.stop_spacing_s)
            with self._port_lock:
                if gen != self._gen:
                    return
                try:
                    self.port.stop()
                except Exception as e:
                    on_error(e)
                    return

    def _warn_once(self, key: str, msg: str) -> None:
        if key not in self._log_once:
            self._log_once.add(key)
            self.log.warning(msg)

    def _vehicle_state(self, source: Optional[str] = None):
        """The vehicle state of the command source; in follow the MAVLink one while it exists, else the TF one."""
        if source is None:
            source = '' if self._mode in IDLE_MODES else self._source
        vehicles = self.vehicles
        if source in SOURCES:
            return vehicles.get(source)
        return vehicles.get('mavlink') or vehicles.get('ros')

    def _vehicle(self, now: float, source: Optional[str] = None) -> _Vehicle:
        state = self._vehicle_state(source)
        if state is None:
            return _Vehicle()
        try:
            return read_vehicle(state.snapshot(now), now)
        except Exception as e:
            self._warn_once('snapshot', f'vehicle_state  snapshot failed {e!r}')
            return _Vehicle()

    def _limits(self, axis: str) -> Optional[tuple]:
        lim = self.port.limits.get(f'{axis}_deg') if isinstance(self.port.limits, dict) else None
        if lim is None or len(lim) != 2:
            return None
        return float(lim[0]), float(lim[1])

    def _yaw(self, desired: float) -> tuple:
        lim = pt.clamp_yaw(desired, self._limits('yaw'), self._prev_yaw, self.yaw_hysteresis_deg)
        self._prev_yaw = lim.deg
        return lim.deg, lim.saturated

    def _pitch(self, desired: float) -> tuple:
        lim = pt.clamp_pitch(desired, self._limits('pitch'))
        return lim.deg, lim.saturated

    def _hold(self, t: _Target, bearing: float, veh: _Vehicle) -> None:
        cmd = pt.heading_hold(bearing, veh.yaw, veh.yaw_rate, veh.attitude_age, self.latency_s,
                              self._limits('yaw'), self._prev_yaw, self.yaw_hysteresis_deg)
        self._prev_yaw = cmd.yaw_deg
        t.yaw, t.yaw_sat = cmd.yaw_deg, cmd.saturated
        t.ff_yaw = 0.0 if cmd.saturated else cmd.ff_dps

    def _predicted_heading(self, veh: _Vehicle) -> float:
        return pt.predict_heading(veh.yaw, veh.yaw_rate, veh.attitude_age, self.latency_s)

    def _resolve(self, mode: Mode, goal: dict, veh: _Vehicle, now: float, dt: float) -> _Target:
        t = _Target()
        att_ok = veh.attitude_age <= veh.attitude_timeout and _finite(veh.yaw)
        if mode is Mode.MAVLINK:
            mode = Mode.ANGLE_EARTH if goal.get('frame') == 'earth' else Mode.ANGLE_VEHICLE

        # A commanded vehicle-frame angle and a commanded pitch go out as given; the camera applies its limits.
        if mode is Mode.ANGLE_VEHICLE:
            if goal.get('yaw') is not None:
                t.yaw = pt.wrap180(goal['yaw'])
                self._prev_yaw = t.yaw
            if goal.get('pitch') is not None:
                t.pitch = float(goal['pitch'])
            return t

        if mode in (Mode.ANGLE_EARTH, Mode.HEADING_HOLD):
            if goal.get('pitch') is not None:
                t.pitch = float(goal['pitch'])
            if goal.get('yaw') is None:
                return t
            if not att_ok:
                return self._attitude_stale(t, veh)
            self._hold(t, goal['yaw'], veh)
            t.bearing = pt.wrap360(goal['yaw'])
            return t

        if mode is Mode.SOFT_FOLLOW:
            if not att_ok:
                return self._attitude_stale(t, veh)
            if self._soft_heading is None:
                if self._soft_own:
                    g = self._gimbal
                    if g is None or now - g[3] > self.gimbal_timeout_s:
                        return t
                    self._soft_yaw, self._soft_own = g[0], False
                self._soft_heading = pt.wrap360(veh.yaw)
            self._soft_heading = pt.soft_follow_step(self._soft_heading, veh.yaw, dt, self.follow_time_constant_s,
                                                     self.follow_deadband_deg)
            offset = self.follow_offset_deg if self._soft_yaw is None else self._soft_yaw
            want = pt.soft_follow_yaw(self._soft_heading, self._predicted_heading(veh), offset)
            t.yaw, t.yaw_sat = self._yaw(want)
            t.ff_yaw = 0.0 if t.yaw_sat else -veh.yaw_rate
            return t

        if not att_ok:
            return self._attitude_stale(t, veh)
        target = self._locate(goal)
        if target is None:
            t.stop_reason = 'target'
            return t
        if veh.ned is None or veh.position_age > veh.position_timeout:
            return self._position_stale(t, veh, now)
        la = pt.look_at_ned(target, veh.ned, veh.roll, veh.pitch, self._predicted_heading(veh), self.lever_arm_flu,
                            self.track_min_horiz_m, self._prev_yaw, tuple(-v for v in veh.vel), veh.yaw_rate)
        self._pos_stale_since = None
        t.bearing, t.distance = la.bearing_deg, la.range_m
        t = self._aim(t, la)
        self._frozen = (t.bearing, t.distance, t.pitch, t.pitch_sat)
        return t

    def _locate(self, goal: dict) -> Optional[tuple]:
        locate = goal.get('locate')
        try:
            point = locate() if callable(locate) else None
        except Exception as e:
            self._warn_once('locate', f'gimbal/track  target lookup failed {e!r}')
            return None
        if point is None or len(point) != 3 or not all(_finite(v) for v in point):
            return None
        return tuple(float(v) for v in point)

    def _aim(self, t: _Target, la: pt.LookAt) -> _Target:
        t.yaw, t.yaw_sat = self._yaw(la.yaw_deg)
        if not t.yaw_sat:
            t.ff_yaw = la.ff_yaw_dps
        t.pitch, t.pitch_sat = self._pitch(la.pitch_deg)
        if not t.pitch_sat:
            t.ff_pitch = la.ff_pitch_dps
        return t

    @staticmethod
    def _attitude_stale(t: _Target, veh: _Vehicle) -> _Target:
        t.stop_reason = 'attitude'
        t.stale_age = veh.attitude_age
        t.stale_limit = veh.attitude_timeout
        t.stale_input = veh.input('attitude')
        return t

    def _position_stale(self, t: _Target, veh: _Vehicle, now: float) -> _Target:
        if self._pos_stale_since is None:
            self._pos_stale_since = now
        if self._frozen is None or now - self._pos_stale_since > self.position_hold_s:
            t.idle_reason = 'position'
            t.stale_age = veh.position_age
            t.stale_limit = veh.position_timeout + self.position_hold_s
            t.stale_input = veh.input('position')
            return t
        bearing, distance, pitch, pitch_sat = self._frozen
        self._hold(t, bearing, veh)
        t.pitch, t.pitch_sat = pitch, pitch_sat
        t.bearing, t.distance = bearing, distance
        return t

    def step(self, now: Optional[float] = None) -> dict:
        """One tick; returns the PointingState dict."""
        actions: list = []
        with self._lock:
            now = self.clock() if now is None else now
            period = self.loop_period_s()
            dt = period if self._last_tick is None else pt.clamp(now - self._last_tick, 0.0, 0.5)
            self._last_tick = now
            veh = self._vehicle(now)
            if self._mode is Mode.FOLLOW and self.follow_time_constant_s > 0 and self._loop_kind() is not None \
                    and not self._soft_paused:
                self._enter(Mode.SOFT_FOLLOW, self._source, {}, self._loop_kind() or 'angle')
                self._soft_heading = None
                self._soft_own = True
            elif self._mode is Mode.SOFT_FOLLOW and (self.follow_time_constant_s <= 0 or self._loop_kind() is None):
                self._enter(Mode.FOLLOW, self._source, {}, self._loop_kind() or 'angle')
                actions.append(('stop',))
            g = self._gimbal
            g_age = now - g[3] if g is not None else math.inf
            gimbal_stale = bool(self.port.has_attitude_feedback) and g_age > self.gimbal_timeout_s
            state = self._base_state(now, veh, gimbal_stale)
            if self._mode is Mode.FOLLOW:
                pass
            elif self._passthrough:
                self._tick_rate(now, dt, actions, state)
            else:
                tgt = self._resolve(self._mode, self._goal, veh, now, dt)
                self._tick_point(tgt, None if gimbal_stale else g, g_age, now, dt, actions, state)
            publish = self._should_publish(state)
            gen = self._gen
            actions = self._apply_floor(actions, now, gen)
        for a in actions:
            self._act(a, gen)
        if publish:
            for cb in list(self._state_cbs):
                try:
                    cb(dict(state))
                except Exception as e:
                    self.log.error(f'gimbal/pointing_state  callback {e!r}')
        return state

    def _apply_floor(self, actions: list, now: float, gen: int) -> list:
        out = []
        for a in actions:
            if a[0] != 'rate':
                out.append(a)
            elif now - self._rate_sent_at < RATE_FLOOR_S - FLOOR_EPS_S:
                self._rate_pending = (gen, a[1], a[2])
            else:
                self._rate_pending = None
                self._rate_sent_at = now
                out.append(a)
        return out

    @property
    def mode_code(self) -> int:
        """GimbalState mode code of the mode in force."""
        with self._lock:
            return mode_code(self._mode, self._goal, self._passthrough)

    def _base_state(self, now: float, veh: _Vehicle, gimbal_stale: bool) -> dict:
        pos_stale = False
        if self._mode is Mode.TRACK:
            pos_stale = veh.ned is None or veh.position_age > veh.position_timeout
        return {
            'stamp': now,
            'mode': mode_code(self._mode, self._goal, self._passthrough),
            'mode_name': self._mode.value,
            'source': self._source,
            'loop': self._kind,
            'target_yaw_deg': math.nan,
            'target_pitch_deg': math.nan,
            'error_yaw_deg': math.nan,
            'error_pitch_deg': math.nan,
            'target_bearing_deg': math.nan,
            'target_distance_m': math.nan,
            'yaw_saturated': False,
            'pitch_saturated': False,
            'attitude_stale': veh.attitude_age > veh.attitude_timeout,
            'position_stale': pos_stale,
            'gimbal_stale': gimbal_stale,
        }

    def _should_publish(self, state: dict) -> bool:
        key = {k: v for k, v in state.items() if k != 'stamp'}
        if self._mode is not Mode.FOLLOW or self._published is None or not self._same(key, self._published):
            self._published = key
            return True
        return False

    @staticmethod
    def _same(a: dict, b: dict) -> bool:
        for k, v in a.items():
            w = b.get(k)
            if isinstance(v, float) and isinstance(w, float) and math.isnan(v) and math.isnan(w):
                continue
            if v != w:
                return False
        return True

    def _stop_once(self, reason: str, msg: str, actions: list) -> None:
        if self._stopped and self._stop_reason == reason:
            return
        self._stopped = True
        self._stop_reason = reason
        self._gen += 1
        self._rate_out = [0.0, 0.0]
        self._rate_pending = None
        self._integral = 0.0
        self._sent_angle = None
        if self._worker is not None:
            self._worker.clear()
        actions.append(('stop',))
        if msg:
            actions.append(('log', msg))

    def _shape(self, r: float) -> float:
        """A commanded rate as given, divided by the zoom factor when rate_zoom_scaled is set."""
        zoom = float(self.zoom_factor) if _finite(self.zoom_factor) else 1.0
        return pt.shape_rate(r, 0.0, bool(self.rate_zoom_scaled), zoom)

    def _slew(self, i: int, want: float, accel: float, dt: float) -> float:
        self._rate_out[i] = pt.slew_limit(self._rate_out[i], want, accel, dt)
        return self._rate_out[i]

    def _tick_rate(self, now: float, dt: float, actions: list, state: dict) -> None:
        if now - self._rate_in_time > self.rate_cmd_timeout_s:
            topic = 'gimbal/rate_cmd' if self._mode is Mode.RATE else 'GIMBAL_DEVICE_SET_ATTITUDE'
            idle_for = now - self._rate_in_time
            self._go_idle(self._source)
            actions.append(('stop',))
            actions.append(('log', f'{topic}  no command for {idle_for:.2f} s, '
                                   f'limit {self.rate_cmd_timeout_s:.2f} s. Gimbal stopped.'))
            state.update(mode=mode_code(self._mode), mode_name=self._mode.value)
            return
        unit = float(self.port.rate_unit_dps)
        y = self._shape(self._rate_in[0]) if 'yaw' in self.port.axes else 0.0
        p = self._shape(self._rate_in[1])
        self._rate_out = [y, p]
        actions.append(('rate', pt.quantize_rate(y, unit), pt.quantize_rate(p, unit)))
        state['loop'] = 'rate'

    def _tick_point(self, tgt: _Target, g: Optional[tuple], g_age: float, now: float, dt: float, actions: list,
                    state: dict) -> None:
        state['target_bearing_deg'] = tgt.bearing
        state['target_distance_m'] = tgt.distance
        if tgt.stop_reason == 'target':
            self._stop_once('target', '', actions)
            return
        if tgt.idle_reason:
            self._go_idle(self._source)
            actions.append(('stop',))
            actions.append(('log', f'gimbal/track  vehicle position stale {self._fmt_age(tgt.stale_age)}, limit '
                                   f'{tgt.stale_limit:.2f} s. Gimbal stopped, mode {self._mode.value}. '
                                   f'Check the {tgt.stale_input}.'))
            state.update(mode=mode_code(self._mode), mode_name=self._mode.value)
            return
        if tgt.stop_reason:
            self._stop_once('attitude', f'gimbal/pointing_state  vehicle attitude stale '
                                        f'{self._fmt_age(tgt.stale_age)}, limit {tgt.stale_limit:.2f} s. '
                                        f'Loop paused until the {tgt.stale_input} resumes.',
                            actions)
            return
        if 'yaw' not in self.port.axes:
            tgt.yaw = None
        if tgt.yaw is None and tgt.pitch is None:
            return
        state['target_yaw_deg'] = tgt.yaw if tgt.yaw is not None else math.nan
        state['target_pitch_deg'] = tgt.pitch if tgt.pitch is not None else math.nan
        state['yaw_saturated'] = tgt.yaw_sat
        state['pitch_saturated'] = tgt.pitch_sat
        if g is not None:
            if tgt.yaw is not None:
                state['error_yaw_deg'] = self._yaw_error(tgt.yaw, g[0])
            if tgt.pitch is not None:
                state['error_pitch_deg'] = tgt.pitch - g[1]
        kind = self._loop_kind()
        if kind is None:
            self._stop_once('no_loop', self._no_loop('gimbal/pointing_state'), actions)
            return
        if kind == 'rate' and g is None:
            if not self.port.has_angle_command:
                self._stop_once('gimbal', f'gimbal/pointing_state  gimbal attitude stale {self._fmt_age(g_age)}, '
                                          f'limit {self.gimbal_timeout_s:.2f} s. Loop paused until GAC resumes.',
                                actions)
                return
            kind = 'angle'
        self._stopped = False
        self._stop_reason = ''
        self._kind = kind
        state['loop'] = kind
        if kind == 'rate':
            self._rate_loop(tgt, g, now, dt, actions)
        else:
            self._angle_loop(tgt, now, actions)

    def _rate_loop(self, tgt: _Target, g: tuple, now: float, dt: float, actions: list) -> None:
        unit = float(self.port.rate_unit_dps)
        # The target is predicted latency_s ahead, so the measurement is too, at the rate already sent.
        ahead = max(0.0, now - g[3]) + max(0.0, self.latency_s)
        axes = ((tgt.yaw, g[0] + self._rate_out[0] * ahead, self.kp_yaw, tgt.ff_yaw),
                (tgt.pitch, g[1] + self._rate_out[1] * ahead, self.kp_pitch, tgt.ff_pitch))
        out = []
        for i, (cmd, meas, kp, ff) in enumerate(axes):
            if cmd is None:
                r = 0.0
            else:
                wrap = i == 0 and self._yaw_wraps()
                r = pt.pursuit_rate(cmd, meas, kp, ff, self.deadband_deg, self.max_rate_dps, wrap=wrap)
                err = pt.wrap180(cmd - meas) if wrap else cmd - meas
                if i == 0 and self.ki_yaw > 0:
                    cap = self.max_rate_dps / self.ki_yaw
                    if abs(err) > self.deadband_deg:
                        self._integral = pt.clamp(self._integral + err * dt, -cap, cap)
                    # Inside the deadband the integral still applies: it is what cancels a constant disturbance.
                    r = pt.clamp(r + self.ki_yaw * self._integral, -self.max_rate_dps, self.max_rate_dps)
            out.append(pt.quantize_rate(self._slew(i, r, self.max_accel_dps2, dt), unit))
        actions.append(('rate', out[0], out[1]))

    def _angle_loop(self, tgt: _Target, now: float, actions: list) -> None:
        cmd = (tgt.yaw, tgt.pitch)
        prev = self._sent_angle
        moved = prev is None or any(
            (a is None) != (b is None) or (a is not None and abs(pt.wrap180(a - b)) > self.deadband_deg)
            for a, b in zip(cmd, prev))
        if not moved and (self.angle_unanswered or now - self._sent_time < self.resend_s):
            return
        slew = self._goal.get('slew')
        slew = float(slew) if _finite(slew) and slew > 0 else float(self.slew_dps)
        unit = float(self.port.rate_unit_dps) or 0.5
        self._sent_angle = cmd
        self._sent_time = now
        self._last_angle = cmd
        actions.append(('angle', cmd[0], cmd[1], max(1, int(round(slew / unit)))))

    def _yaw_wraps(self) -> bool:
        lim = self._limits('yaw')
        return lim is None or lim[1] - lim[0] >= 360.0

    def _yaw_error(self, cmd: float, meas: float) -> float:
        # Under a full turn of travel the short way round can cross the stop; the error must run through the travel.
        return pt.wrap180(cmd - meas) if self._yaw_wraps() else cmd - meas

    def _act(self, a: tuple, gen: int) -> None:
        kind = a[0]
        if kind == 'log':
            self.log.warning(a[1])
            return
        if kind == 'angle' and self._worker is not None:
            self._worker.post(gen, a[1:])
            return
        if kind == 'stop':
            self._send_stop(gen, lambda e: self._warn_once('act-stop', f'gimbal/stop  {e}'))
            return
        with self._port_lock:
            if gen != self._gen:
                return
            try:
                if kind == 'rate':
                    self.port.set_rate(a[1], a[2])
                elif kind == 'angle':
                    self.port.set_angle(*a[1:])
            except Exception as e:
                self._warn_once(f'act-{kind}', f'gimbal/pointing_state  {kind} command failed {e}')
