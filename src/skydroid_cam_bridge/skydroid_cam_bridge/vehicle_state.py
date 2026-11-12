"""The vehicle state of one branch is thread-safe, in degrees, local NED metres and monotonic receive stamps."""

import dataclasses
import math
import numbers
import threading
import time
import types
from typing import Callable, Optional, Sequence

MAVLINK = 'mavlink'
TF = 'tf'
BRANCHES = (MAVLINK, TF)

ATTITUDE_TIMEOUT_S = 0.3
POSITION_TIMEOUT_S = 1.0
POSITION_HOLD_S = 5.0

FRESH = 'fresh'
HOLD = 'hold'
LOST = 'lost'

MAV_MODE_FLAG_SAFETY_ARMED = 128
NAN = float('nan')


@dataclasses.dataclass(frozen=True)
class Attitude:
    """Vehicle attitude, roll right and pitch up positive; yaw clockwise from north, or from the TF world y axis."""

    roll: float
    pitch: float
    yaw: float
    roll_rate: float
    pitch_rate: float
    yaw_rate: float
    stamp: float
    source: str

    @property
    def heading(self) -> float:
        return self.yaw % 360.0

    @property
    def heading_rate(self) -> float:
        """Rate of the yaw angle in deg/s from the body rates; NaN when the source has no rates."""
        phi, theta = math.radians(self.roll), math.radians(self.pitch)
        c = math.cos(theta)
        if abs(c) < 1e-6:
            return NAN
        return (self.pitch_rate * math.sin(phi) + self.yaw_rate * math.cos(phi)) / c


@dataclasses.dataclass(frozen=True)
class LocalPosition:
    north: float
    east: float
    down: float
    v_north: float
    v_east: float
    v_down: float
    stamp: float
    source: str


@dataclasses.dataclass(frozen=True)
class GlobalPosition:
    lat: float
    lon: float
    alt_amsl: float
    alt_rel: float
    alt_ellipsoid: float
    stamp: float
    source: str


@dataclasses.dataclass(frozen=True)
class Home:
    lat: float
    lon: float
    alt_amsl: float
    stamp: float


@dataclasses.dataclass(frozen=True)
class VehicleSnapshot:
    taken: float
    attitude: Optional[Attitude]
    local: Optional[LocalPosition]
    global_position: Optional[GlobalPosition]
    home: Optional[Home]
    armed: Optional[bool]
    heartbeat_age_s: float
    attitude_fresh: bool
    position_status: str
    global_status: str
    branch: str
    attitude_timeout_s: float
    position_timeout_s: float
    position_hold_s: float


def _finite(*values) -> bool:
    return all(isinstance(v, numbers.Real) and math.isfinite(v) for v in values)


def _wrap180(deg: float) -> float:
    w = math.fmod(deg + 180.0, 360.0)
    if w <= 0.0:
        w += 360.0
    return w - 180.0


def _normalized(q) -> Optional[tuple]:
    x, y, z, w = (float(q.x), float(q.y), float(q.z), float(q.w))
    if not _finite(x, y, z, w):
        return None
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return None
    return (x / n, y / n, z / n, w / n)


def quat_enu_flu_to_euler_ned(qx, qy, qz, qw) -> tuple:
    """Roll, pitch, yaw in degrees (NED, FRD body) from an ENU-to-FLU quaternion."""
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    # FLU pitch about the left axis is nose down positive; FRD pitch is nose up positive.
    return (math.degrees(roll), -math.degrees(pitch), _wrap180(90.0 - math.degrees(yaw)))


class VehicleState:
    """Latest vehicle attitude, positions, home and armed state, fed by one branch: MAVLink or TF."""

    def __init__(self, branch: str = MAVLINK, attitude_timeout_s: float = ATTITUDE_TIMEOUT_S,
                 position_timeout_s: float = POSITION_TIMEOUT_S, position_hold_s: float = POSITION_HOLD_S,
                 autopilot_system: int = 1, autopilot_component: int = 1,
                 clock: Callable[[], float] = time.monotonic):
        if branch not in BRANCHES:
            raise ValueError(f'vehicle state branch {branch!r} unknown. Use {" or ".join(BRANCHES)}.')
        self.branch = branch
        self._lock = threading.Lock()
        self._clock = clock
        self.autopilot_system = autopilot_system
        self.autopilot_component = autopilot_component
        self._attitude: Optional[Attitude] = None
        self._local: Optional[LocalPosition] = None
        self._global: Optional[GlobalPosition] = None
        self._home: Optional[Home] = None
        self._armed: Optional[bool] = None
        self._heartbeat_stamp: Optional[float] = None
        self._timeouts = {}
        self.set_timeouts(attitude_timeout_s, position_timeout_s, position_hold_s)

    def set_timeouts(self, attitude_timeout_s: Optional[float] = None,
                     position_timeout_s: Optional[float] = None,
                     position_hold_s: Optional[float] = None) -> None:
        changes = {}
        for key, value in (('attitude_timeout_s', attitude_timeout_s),
                           ('position_timeout_s', position_timeout_s),
                           ('position_hold_s', position_hold_s)):
            if value is None:
                continue
            if not _finite(value) or value < 0.0:
                raise ValueError(f'{key} {value!r} refused - not a finite value >= 0. '
                                 'Set a non-negative number of seconds.')
            changes[key] = float(value)
        with self._lock:
            # Replaced, never changed in place: a snapshot reads the dict outside the lock.
            self._timeouts = {**self._timeouts, **changes}

    def feed_mavlink(self, msg, stamp: Optional[float] = None) -> bool:
        """Autopilot ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, HOME_POSITION or HEARTBEAT; True on a change."""
        if self.branch != MAVLINK:
            return False
        try:
            if (msg.get_srcSystem() != self.autopilot_system
                    or msg.get_srcComponent() != self.autopilot_component):
                return False
            mtype = msg.get_type()
        except AttributeError:
            return False
        t = self._clock() if stamp is None else stamp
        if mtype == 'ATTITUDE':
            vals = (msg.roll, msg.pitch, msg.yaw, msg.rollspeed, msg.pitchspeed, msg.yawspeed)
            if not _finite(*vals[:3]):
                return False
            r, p, y, rr, pr, yr = (math.degrees(v) for v in vals)
            self._put('_attitude', Attitude(r, p, _wrap180(y), rr, pr, yr, t, MAVLINK))
            return True
        if mtype == 'LOCAL_POSITION_NED':
            if not _finite(msg.x, msg.y, msg.z):
                return False
            self._put('_local', LocalPosition(float(msg.x), float(msg.y), float(msg.z),
                                              float(msg.vx), float(msg.vy), float(msg.vz), t, MAVLINK))
            return True
        if mtype == 'GLOBAL_POSITION_INT':
            if msg.lat == 0 and msg.lon == 0:
                return False
            self._put('_global', GlobalPosition(msg.lat * 1e-7, msg.lon * 1e-7, msg.alt * 1e-3,
                                                msg.relative_alt * 1e-3, NAN, t, MAVLINK))
            return True
        if mtype == 'HOME_POSITION':
            if msg.latitude == 0 and msg.longitude == 0:
                return False
            self._put('_home', Home(msg.latitude * 1e-7, msg.longitude * 1e-7, msg.altitude * 1e-3, t))
            return True
        if mtype == 'HEARTBEAT':
            with self._lock:
                self._armed = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
                self._heartbeat_stamp = t
            return True
        return False

    def feed_transform(self, msg, stamp: Optional[float] = None, age_s: float = 0.0) -> bool:
        """geometry_msgs/TransformStamped or Transform from the world frame to the body frame, age_s old at stamp."""
        if self.branch != TF:
            return False
        tf = getattr(msg, 'transform', msg)
        q = _normalized(tf.rotation)
        p = tf.translation
        if q is None or not _finite(p.x, p.y, p.z):
            return False
        t = (self._clock() if stamp is None else stamp) - (float(age_s) if _finite(age_s) and age_s > 0 else 0.0)
        n, e, d = p.y, p.x, -p.z
        roll, pitch, yaw = quat_enu_flu_to_euler_ned(*q)
        with self._lock:
            self._attitude = Attitude(roll, pitch, yaw, NAN, NAN, NAN, t, TF)
            self._local = LocalPosition(n, e, d, NAN, NAN, NAN, t, TF)
        return True

    def feed_fields(self, mtype: str, fields: dict, stamp: Optional[float] = None) -> bool:
        """feed_mavlink from a message type and its fields, as a MAVLink adapter's vehicle_feed line carries them."""
        if self.branch != MAVLINK or not isinstance(fields, dict):
            return False
        sysid, compid = self.autopilot_system, self.autopilot_component
        msg = types.SimpleNamespace(**fields)
        msg.get_type = lambda: str(mtype)
        msg.get_srcSystem = lambda: sysid
        msg.get_srcComponent = lambda: compid
        try:
            return self.feed_mavlink(msg, stamp)
        except (TypeError, ValueError, AttributeError):
            return False

    def feed_pose(self, xyz: Sequence[float], q: Sequence[float], age_s: float = 0.0,
                  stamp: Optional[float] = None) -> bool:
        """feed_transform from a world ENU position and a world-to-body FLU quaternion (x, y, z, w)."""
        if self.branch != TF:
            return False
        try:
            x, y, z = (float(v) for v in xyz)
            qx, qy, qz, qw = (float(v) for v in q)
        except (TypeError, ValueError):
            return False
        tf = types.SimpleNamespace(translation=types.SimpleNamespace(x=x, y=y, z=z),
                                   rotation=types.SimpleNamespace(x=qx, y=qy, z=qz, w=qw))
        return self.feed_transform(tf, stamp, age_s)

    def _put(self, slot: str, value) -> None:
        with self._lock:
            setattr(self, slot, value)

    def attitude(self) -> Optional[Attitude]:
        with self._lock:
            return self._attitude

    def local_position(self) -> Optional[LocalPosition]:
        with self._lock:
            return self._local

    def global_position(self) -> Optional[GlobalPosition]:
        with self._lock:
            return self._global

    def home(self) -> Optional[Home]:
        with self._lock:
            return self._home

    def armed(self) -> Optional[bool]:
        """Armed flag of the last autopilot HEARTBEAT; None when no heartbeat was ever seen."""
        with self._lock:
            return self._armed

    def heartbeat_age_s(self, now: Optional[float] = None) -> float:
        return self.snapshot(now).heartbeat_age_s

    def attitude_age_s(self, now: Optional[float] = None) -> float:
        return self._age(self.attitude(), now)

    def position_age_s(self, now: Optional[float] = None) -> float:
        return self._age(self.local_position(), now)

    def attitude_fresh(self, now: Optional[float] = None) -> bool:
        return self.snapshot(now).attitude_fresh

    def global_status(self, now: Optional[float] = None) -> str:
        return self.snapshot(now).global_status

    def snapshot(self, now: Optional[float] = None) -> VehicleSnapshot:
        t = self._clock() if now is None else now
        with self._lock:
            att, loc, glo = self._attitude, self._local, self._global
            home, armed, hb = self._home, self._armed, self._heartbeat_stamp
            limits = self._timeouts
        return VehicleSnapshot(
            taken=t, attitude=att, local=loc, global_position=glo, home=home, armed=armed,
            heartbeat_age_s=math.inf if hb is None else t - hb,
            attitude_fresh=self._age(att, t) <= limits['attitude_timeout_s'],
            position_status=_status(self._age(loc, t), limits),
            global_status=_status(self._age(glo, t), limits),
            branch=self.branch, **limits)

    def _age(self, item, now: Optional[float]) -> float:
        if item is None:
            return math.inf
        return (self._clock() if now is None else now) - item.stamp


def _status(age: float, limits: dict) -> str:
    if age <= limits['position_timeout_s']:
        return FRESH
    if age <= limits['position_timeout_s'] + limits['position_hold_s']:
        return HOLD
    return LOST
