"""Gimbal pointing math covers frames, heading hold, the follow filter, rate shaping and point aim."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import NamedTuple, Sequence

import numpy as np

Vec3 = tuple[float, float, float]

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

PITCH_REF_HORIZON = 'horizon'
PITCH_REF_BODY = 'body'

NADIR_PITCH_DEG = -89.0
RATE_UNITS_MAX = 127

_FLIP = np.diag([1.0, -1.0, -1.0])
_NED_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


class Quat(NamedTuple):
    """Unit quaternion in geometry_msgs order."""

    x: float
    y: float
    z: float
    w: float


@dataclass(frozen=True)
class Limited:
    """Angle after clamping and whether the request lay outside the limits."""

    deg: float
    saturated: bool


@dataclass(frozen=True)
class HeadingCmd:
    """Body yaw for an earth heading, its feed-forward and the saturation flag."""

    yaw_deg: float
    ff_dps: float
    saturated: bool


@dataclass(frozen=True)
class LookAt:
    """Gimbal yaw and pitch toward a point, with geometry and nadir state."""

    yaw_deg: float
    pitch_deg: float
    bearing_deg: float
    horiz_m: float
    range_m: float
    nadir: bool
    ff_yaw_dps: float = 0.0
    ff_pitch_dps: float = 0.0


def wrap180(deg: float) -> float:
    """Angle wrapped to [-180, 180)."""
    return (float(deg) + 180.0) % 360.0 - 180.0


def wrap360(deg: float) -> float:
    """Angle wrapped to [0, 360)."""
    return float(deg) % 360.0


def clamp(v: float, lo: float, hi: float) -> float:
    """Value limited to the closed interval [lo, hi]."""
    return min(max(float(v), float(lo)), float(hi))


# Frames: TOP angles are FRD Z-Y-X Euler angles (yaw right, pitch up, roll right positive).


def flu_to_frd(v: Sequence[float]) -> Vec3:
    """Body vector FLU to FRD."""
    return (float(v[0]), -float(v[1]), -float(v[2]))


def ned_to_enu(v: Sequence[float]) -> Vec3:
    """World vector NED to ENU."""
    return (float(v[1]), float(v[0]), -float(v[2]))


def enu_to_ned(v: Sequence[float]) -> Vec3:
    """World vector ENU to NED."""
    return (float(v[1]), float(v[0]), -float(v[2]))


def rot_x(deg: float) -> np.ndarray:
    """Right-handed rotation matrix about x."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(deg: float) -> np.ndarray:
    """Right-handed rotation matrix about y."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(deg: float) -> np.ndarray:
    """Right-handed rotation matrix about z."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def euler_zyx_to_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Rotation Rz(yaw) Ry(pitch) Rx(roll)."""
    return rot_z(yaw_deg) @ rot_y(pitch_deg) @ rot_x(roll_deg)


def matrix_to_euler_zyx(r: np.ndarray) -> tuple[float, float, float]:
    """Roll, pitch, yaw in degrees of a Z-Y-X rotation matrix."""
    s = clamp(-r[2, 0], -1.0, 1.0)
    pitch = math.degrees(math.asin(s))
    if abs(s) > 1.0 - 1e-12:
        # Gimbal lock: yaw and roll share one axis, so roll is pinned to zero.
        return 0.0, pitch, math.degrees(math.atan2(-r[0, 1], r[1, 1]))
    return (math.degrees(math.atan2(r[2, 1], r[2, 2])), pitch,
            math.degrees(math.atan2(r[1, 0], r[0, 0])))


def matrix_to_quat(r: np.ndarray) -> Quat:
    """Unit quaternion with w >= 0 for a rotation matrix."""
    t = r[0, 0] + r[1, 1] + r[2, 2]
    if t > 0.0:
        s = 2.0 * math.sqrt(1.0 + t)
        w, x, y, z = 0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        w, x, y, z = (r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        w, x, y, z = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        w, x, y, z = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if w < 0.0:
        n = -n
    return Quat(x / n, y / n, z / n, w / n)


def quat_to_matrix(q: Sequence[float]) -> np.ndarray:
    """Rotation matrix of a quaternion given as (x, y, z, w)."""
    x, y, z, w = (float(c) for c in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _swap_frames(r: np.ndarray) -> np.ndarray:
    """NED FRD rotation to ENU FLU, or ENU FLU to NED FRD: both swaps are their own inverse."""
    return _NED_ENU @ r @ _FLIP


def _check_pitch_ref(pitch_ref: str) -> None:
    if pitch_ref not in (PITCH_REF_HORIZON, PITCH_REF_BODY):
        raise ValueError(f'pitch_ref  {pitch_ref!r} not in [{PITCH_REF_HORIZON!r}, {PITCH_REF_BODY!r}]. '
                         'Set one of those.')


def gimbal_to_body_quat(yaw_deg: float, pitch_deg: float, roll_deg: float = 0.0) -> Quat:
    """Camera orientation in the body FLU frame from TOP angles relative to the body."""
    return matrix_to_quat(_FLIP @ euler_zyx_to_matrix(roll_deg, pitch_deg, yaw_deg) @ _FLIP)


def vehicle_to_world_quat(roll_deg: float, pitch_deg: float, heading_deg: float) -> Quat:
    """Body FLU orientation in ENU from a MAVLink attitude (NED, FRD, heading clockwise)."""
    return matrix_to_quat(_swap_frames(euler_zyx_to_matrix(roll_deg, pitch_deg, heading_deg)))


def gimbal_to_world_quat(yaw_deg: float, pitch_deg: float, veh_roll_deg: float, veh_pitch_deg: float,
                         veh_heading_deg: float, pitch_ref: str = PITCH_REF_HORIZON,
                         roll_deg: float = 0.0) -> Quat:
    """Camera orientation in ENU from TOP angles and the vehicle attitude; pitch_ref horizon or body."""
    _check_pitch_ref(pitch_ref)
    if pitch_ref == PITCH_REF_BODY:
        r = (euler_zyx_to_matrix(veh_roll_deg, veh_pitch_deg, veh_heading_deg)
             @ euler_zyx_to_matrix(roll_deg, pitch_deg, yaw_deg))
    else:
        r = euler_zyx_to_matrix(roll_deg, pitch_deg, wrap360(veh_heading_deg + yaw_deg))
    return matrix_to_quat(_swap_frames(r))


def world_quat_to_earth(q: Sequence[float]) -> tuple[float, float, float]:
    """Compass heading, pitch up positive and roll in degrees of an ENU FLU orientation."""
    roll, pitch, yaw = matrix_to_euler_zyx(_swap_frames(quat_to_matrix(q)))
    return wrap360(yaw), pitch, roll


def predict_heading(heading_deg: float, heading_rate_dps: float, age_s: float, latency_s: float) -> float:
    """Heading extrapolated over the attitude age plus the command latency, in [0, 360)."""
    return wrap360(heading_deg + heading_rate_dps * (max(0.0, age_s) + max(0.0, latency_s)))


def heading_hold(target_heading_deg: float, heading_deg: float, heading_rate_dps: float,
                 age_s: float, latency_s: float, yaw_limits: Sequence[float] | None,
                 prev_yaw_deg: float | None = None, band_deg: float = 10.0) -> HeadingCmd:
    """Body yaw that holds an earth heading, clamped to the yaw limits with hysteresis."""
    psi = predict_heading(heading_deg, heading_rate_dps, age_s, latency_s)
    want = wrap180(target_heading_deg - psi)
    lim = clamp_yaw(want, yaw_limits, prev_yaw_deg, band_deg)
    # A clamped command is fixed at the limit; any feed-forward drives the gimbal off it or into the stop.
    ff = 0.0 if lim.saturated else -float(heading_rate_dps)
    return HeadingCmd(lim.deg, ff, lim.saturated)


def clamp_pitch(pitch_deg: float, limits: Sequence[float] | None) -> Limited:
    """Pitch clamped to [lo, hi] with the saturation flag."""
    if limits is None:
        return Limited(float(pitch_deg), False)
    v = clamp(pitch_deg, limits[0], limits[1])
    return Limited(v, v != float(pitch_deg))


def clamp_yaw(yaw_deg: float, limits: Sequence[float] | None, prev_yaw_deg: float | None = None,
              band_deg: float = 10.0) -> Limited:
    """Yaw in [lo, hi] at the turn nearest prev; behind the vehicle the limit nearer prev is chosen within band_deg."""
    if limits is None:
        return Limited(wrap180(yaw_deg), False)
    lo, hi = float(limits[0]), float(limits[1])
    base = wrap180(yaw_deg)
    inside = [base + k * 360.0 for k in (-1, 0, 1) if lo <= base + k * 360.0 <= hi]
    if inside:
        ref = base if prev_yaw_deg is None else float(prev_yaw_deg)
        return Limited(min(inside, key=lambda c: abs(c - ref)), False)
    past_hi = wrap360(base - hi)
    past_lo = wrap360(lo - base)
    side = hi if past_hi < past_lo else lo
    if prev_yaw_deg is not None and abs(past_hi - past_lo) < 2.0 * band_deg:
        side = hi if abs(float(prev_yaw_deg) - hi) <= abs(float(prev_yaw_deg) - lo) else lo
    return Limited(side, True)


def soft_follow_step(filtered_heading_deg: float, heading_deg: float, dt_s: float,
                     tau_s: float, deadband_deg: float = 0.0) -> float:
    """Low-pass filtered heading after one step; tau 0 follows rigidly."""
    err = wrap180(heading_deg - filtered_heading_deg)
    if tau_s <= 0.0:
        return wrap360(heading_deg)
    if abs(err) <= deadband_deg:
        return wrap360(filtered_heading_deg)
    return wrap360(filtered_heading_deg + err * (1.0 - math.exp(-max(0.0, dt_s) / tau_s)))


def soft_follow_yaw(filtered_heading_deg: float, heading_deg: float, offset_deg: float = 0.0) -> float:
    """Body yaw that points along the filtered heading plus the user offset."""
    return wrap180(filtered_heading_deg + offset_deg - heading_deg)


def zoom_factor(step: int, num: float | None, per_step: float | None) -> float:
    """Zoom factor num / (num - per_step * step); NaN without a formula or past its pole."""
    if num is None or per_step is None:
        return math.nan
    den = float(num) - float(per_step) * float(step)
    return float(num) / den if den > 0.0 else math.nan


def shape_rate(rate_dps: float, max_dps: float, zoom_scaled: bool = False, zoom: float = 1.0) -> float:
    """Rate divided by the zoom factor when zoom_scaled, clamped to max_dps; max_dps 0 or less clamps nothing."""
    r = float(rate_dps)
    if not math.isfinite(r) or r == 0.0:
        return 0.0
    out = abs(r)
    if zoom_scaled and math.isfinite(zoom) and zoom > 1.0:
        out /= zoom
    if max_dps > 0:
        out = min(out, float(max_dps))
    return math.copysign(out, r)


def slew_limit(prev_dps: float, target_dps: float, accel_dps2: float, dt_s: float) -> float:
    """Target rate reached from prev with at most accel_dps2 * dt_s change; accel 0 is unlimited."""
    if accel_dps2 <= 0.0:
        return float(target_dps)
    step = accel_dps2 * max(0.0, dt_s)
    return prev_dps + clamp(target_dps - prev_dps, -step, step)


def rate_units(rate_dps: float, unit_dps: float = 0.5, max_units: int = RATE_UNITS_MAX) -> int:
    """Rate in protocol units, rounded half away from zero and clamped to max_units."""
    if not float(unit_dps) > 0.0:
        raise ValueError(f'rate_unit_dps  {unit_dps} not > 0. Set rate_unit_dps 0.5 or 0.1 in the profile.')
    x = float(rate_dps) / float(unit_dps)
    n = int(math.floor(abs(x) + 0.5))
    return int(math.copysign(min(n, int(max_units)), x)) if n else 0


def quantize_rate(rate_dps: float, unit_dps: float = 0.5, max_units: int = RATE_UNITS_MAX) -> float:
    """Rate in deg/s that the protocol unit can carry."""
    return rate_units(rate_dps, unit_dps, max_units) * float(unit_dps)


def pursuit_rate(cmd_deg: float, meas_deg: float, kp: float, ff_dps: float = 0.0,
                 deadband_deg: float = 0.3, max_rate_dps: float = 60.0, wrap: bool = True) -> float:
    """Rate loop r = kp * err + ff, feed-forward only inside the deadband, clamped to max."""
    err = wrap180(cmd_deg - meas_deg) if wrap else float(cmd_deg) - float(meas_deg)
    r = float(ff_dps) if abs(err) <= deadband_deg else kp * err + float(ff_dps)
    return clamp(r, -max_rate_dps, max_rate_dps)


def _aim(d_level_frd: np.ndarray, yaw_ref_deg: float, min_horiz_m: float,
         prev_yaw_deg: float | None) -> tuple[float, float, float, float, float, bool]:
    n, e, dn = (float(c) for c in d_level_frd)
    horiz = math.hypot(n, e)
    rng = math.sqrt(horiz * horiz + dn * dn)
    pitch = math.degrees(math.atan2(-dn, horiz))
    bearing = wrap360(math.degrees(math.atan2(e, n)))
    nadir = horiz < min_horiz_m or pitch < NADIR_PITCH_DEG
    if nadir:
        yaw = 0.0 if prev_yaw_deg is None else float(prev_yaw_deg)
    else:
        yaw = wrap180(bearing - yaw_ref_deg)
    return yaw, pitch, bearing, horiz, rng, nadir


def look_at_ned(target_ned: Sequence[float], vehicle_ned: Sequence[float], veh_roll_deg: float,
                veh_pitch_deg: float, heading_deg: float,
                lever_arm_flu: Sequence[float] = (0.0, 0.0, 0.0), min_horiz_m: float = 2.0,
                prev_yaw_deg: float | None = None, rel_vel_ned: Sequence[float] | None = None,
                heading_rate_dps: float = 0.0, pitch_ref: str = PITCH_REF_HORIZON) -> LookAt:
    """Gimbal angles toward a local NED point in the pitch_ref frame; bearing, horiz and range stay level."""
    _check_pitch_ref(pitch_ref)
    r_nb = euler_zyx_to_matrix(veh_roll_deg, veh_pitch_deg, heading_deg)
    cam = np.array(vehicle_ned, dtype=float) + r_nb @ np.array(flu_to_frd(lever_arm_flu))
    d = np.array(target_ned, dtype=float) - cam
    yaw, pitch, bearing, horiz, rng, nadir = _aim(d, heading_deg, min_horiz_m, prev_yaw_deg)
    if pitch_ref == PITCH_REF_BODY:
        yaw, pitch, _, _, _, nadir = _aim(r_nb.T @ d, 0.0, min_horiz_m, prev_yaw_deg)
    ff_yaw, ff_pitch = 0.0, 0.0
    if rel_vel_ned is not None and horiz > 0.0:
        n, e, dn = (float(c) for c in d)
        vn, ve, vd = (float(c) for c in rel_vel_ned)
        h2 = horiz * horiz
        bearing_dps = math.degrees((n * ve - e * vn) / h2)
        dh = (n * vn + e * ve) / horiz
        ff_pitch = math.degrees((horiz * -vd - (-dn) * dh) / (h2 + dn * dn))
        ff_yaw = 0.0 if nadir else bearing_dps - float(heading_rate_dps)
    return LookAt(yaw, pitch, bearing, horiz, rng, nadir, ff_yaw, ff_pitch)
