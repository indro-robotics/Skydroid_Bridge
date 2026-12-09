"""This module loads and checks the camera profiles of config/profiles.

The profiles cover the C01, C01 Pro, C10, C10 Pro, C11, C12, C12 AI, C13, C14, C14 Pro and C20.
"""

from __future__ import annotations

import math
import os
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from .ai_protocol import INSTALL_ANGLE_DEG
from .top_protocol import PTZ_CODES, SPEED_MAX, STREAM_RATE_MAX_HZ

PACKAGE = 'skydroid_cam_bridge'
SETTING_TYPES = ('enum', 'bool', 'int')
AXES = ('yaw', 'pitch', 'roll')
DEFAULT_AXES = ('yaw', 'pitch')
_REQUIRED = ('model', 'transport', 'default_ip', 'supports', 'limits', 'streams', 'mavlink', 'settings')
TRANSPORT_KINDS = ('udp', 'tcp')
RATE_UNIT_DPS = 0.5
AI_TAG = 'AI'
AI_FUNCTIONS = ('track', 'targets', 'track_index', 'app_state', 'ai_switch', 'zoom_ratio',
                'geotag_capture', 'view_angle', 'install_angle', 'version', 'network', 'landing')
# Settings tag of a value the camera takes as AT text.
AT_TAG = 'AT'
# AT text commands: led AT+LED -e, gimbal_led AT+LED -t, network AT+NET then AT+RSTNET.
AT_FUNCTIONS = ('led', 'gimbal_led', 'network')
LED_AT_FUNCTIONS = ('led', 'gimbal_led')
SIGN_KEYS = ('yaw_rate_sign', 'yaw_angle_sign', 'yaw_feedback_sign')
# two_axis_gam: true sends a two-axis angle as one GAM frame, false as GAY then GAP.
GIMBAL_FLAG_KEYS = ('two_axis_gam',)
CONTROL_KEY = 'control'
ATTITUDE_KEY = 'attitude_stream_hz'
INVERTED_KEY = 'inverted'
ROLL_HELD_KEY = 'roll_held'
GIMBAL_KEYS = SIGN_KEYS + GIMBAL_FLAG_KEYS + (ATTITUDE_KEY, CONTROL_KEY, INVERTED_KEY, ROLL_HELD_KEY)
# gimbal.inverted: wire signs on the inverted mount against the hanging one.
INVERTED_SIGN_KEYS = ('pitch_sign', 'pitch_rate_sign', 'yaw_rate_sign', 'yaw_angle_sign', 'yaw_feedback_sign')
INVERTED_DEFAULTS = {'pitch_sign': 1, 'pitch_rate_sign': 1, 'yaw_rate_sign': 1, 'yaw_angle_sign': 1,
                     'yaw_feedback_sign': 1}
# An absent pitch_rate_sign takes the pitch_sign value.
INVERTED_PITCH_RATE_KEY = 'pitch_rate_sign'
# A file's yaw_sign sets the inverted rate and angle signs together.
INVERTED_YAW_SHORTHAND = 'yaw_sign'
# Keys of the card block: the anonymous FTP card server of the camera.
CARD_KEYS = ('port', 'folder')
# Tags a profile may list in unanswered: the camera acts on them and sends no reply.
UNANSWERED_TAGS = frozenset({'PTZ', 'GSY', 'GSP', 'GSR', 'GSM', 'GAY', 'GAP', 'GAR', 'GAM', 'GDM', 'GAA',
                             'SUM', 'GOT', 'FAE', 'FAI'})
LINK_CHOICES_ANY = 'any'
CONTROL_LOOPS = ('rate', 'angle', 'auto')
# Bounds of the pointing loop tick; pointer.py LOOP_HZ_MIN and LOOP_HZ_MAX hold the same pair.
LOOP_HZ_RANGE = (25.0, 100.0)
CONTROL_DEFAULTS = {
    'loop': 'auto', 'loop_hz': 25.0, 'kp_yaw': 3.0, 'kp_pitch': 3.0, 'ki_yaw': 0.0, 'max_rate_dps': 60.0,
    'max_accel_dps2': 200.0, 'deadband_deg': 0.3, 'latency_s': 0.05, 'resend_s': 1.0,
}
ATTITUDE_STREAM_HZ_DEFAULT = 20
DEFAULT_SPEED_MAX = SPEED_MAX
OPTICS_KEYS = ('focal_length_mm', 'hfov_deg', 'vfov_deg')
# Keys an older profile file carries, each with its way out.
RETIRED_KEYS = {
    'top': 'Delete it; the camera file top.local_port sets the bridge port.',
    'limits.zoom_max': 'Delete it.',
    'mavlink.model': 'Delete it; model names the model.',
    'mavlink.has_thermal': 'Delete it; a thermal entry in streams marks the thermal lens.',
    'mavlink.focal_length_mm': 'Move it to streams.visible.',
    'mavlink.hfov_deg': 'Move it to streams.visible.',
    'mavlink.vfov_deg': 'Move it to streams.visible.',
    'settings.attitude_stream_hz': 'Move it to gimbal.attitude_stream_hz.',
}
ZOOM_KINDS = ('none', 'digital', 'optical', 'hybrid')
# A DZM step range this long spans both lenses of a hybrid zoom.
HYBRID_STEP_MIN = 140
# Hybrid zoom: steps from this one up are the telephoto lens.
ZOOM_SWITCH_STEP = 70
OPTICAL_ZOOM_TAGS = ('ZMC', 'FCC')
MOUNT_MODES = ('standard', 'inverted', 'nose')
# PTZ name each PTZ mount mode writes; nose is written as the AI install angle.
MOUNT_PTZ = {'standard': 'hoist', 'inverted': 'inverted'}
# Model strings whose gimbal ignores PTZ 0C, 0D and 09 and AT+ANGLE -C1 on the inverted mount.
CALIBRATION_IGNORED_INVERTED = frozenset({'C12', 'C12PRO', 'C12AI'})
NOSE_AI_FUNCTION = 'install_angle'
INSTALL_ANGLE_DEFAULT_DEG = 30.0
DEFAULTS_VERSION_DEFAULT = 1
VARIANTS_KEY = 'variants'
# The link, the address and the defaults version hold for every model string: the model is read over the link.
VARIANT_FIXED_KEYS = ('model', 'defaults_version', 'transport', 'camera_transport', 'default_ip', 'link_choices',
                      'model_read', VARIANTS_KEY)
FLAG_KEYS = ('lens_switch', 'joystick_zoom_scale', 'mount_restarts')
# The only stream a camera calibration applies to.
MAIN_STREAM = 'visible'
ANGLE_TAGS = ('GAY', 'GAP', 'GAM')
_YAW_ANGLE_TAGS = ('GAY', 'GAM')
_YAW_RATE_TAGS = ('GSY',)
_PITCH_ANGLE_TAGS = ('GAP', 'GAM')
_PITCH_RATE_TAGS = ('GSP',)
_FEEDBACK_TAGS = ('GAA', 'IET')
_MODEL_RE = re.compile(r'^C(01PRO|01P|01|10PRO|10P|10|11|12AI|12|13|14PRO|14P|14|20)(?![0-9])')
_MODEL_FILES = {
    '01': 'c01', '01P': 'c01pro', '01PRO': 'c01pro', '10': 'c10', '10P': 'c10pro', '10PRO': 'c10pro',
    '11': 'c11', '12': 'c12', '12AI': 'c12ai', '13': 'c13', '14': 'c14', '14P': 'c14pro', '14PRO': 'c14pro',
    '20': 'c20',
}
_TRUE = ('true', '1', 'yes', 'on')
_FALSE = ('false', '0', 'no', 'off')


@dataclass
class Setting:
    name: str
    tag: str
    type: str
    values: list[str] | None
    range: tuple[int, int] | None
    default: Any


@dataclass(frozen=True)
class Capabilities:
    can_angle: bool
    can_correct_vignetting: bool
    motors_off: bool
    can_earth_yaw: bool
    can_track: bool
    can_track_point: bool
    can_track_rect: bool
    has_rangefinder: bool
    has_thermal: bool
    has_zoom: bool
    has_attitude_feedback: bool

    def as_dict(self) -> dict[str, bool]:
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


@dataclass
class Profile:
    model: str
    transport_kind: str
    port: int
    default_ip: str
    supports: set[str]
    limits: dict
    streams: dict
    mavlink: dict
    settings: dict[str, Setting]
    axes: tuple[str, ...] = AXES
    camera_transport_kind: str | None = None
    camera_port: int | None = None
    rate_unit_dps: float = RATE_UNIT_DPS
    zoom_step_max: int = 0
    zoom_factor: dict | None = None
    ai: dict = field(default_factory=dict)
    yaw_rate_sign: int = 1
    yaw_angle_sign: int = 1
    yaw_feedback_sign: int = 1
    two_axis_gam: bool = False
    cap_crlf: bool = False
    ptz_codes: tuple[str, ...] | None = None
    declared_zoom_kind: str | None = None
    eis: bool = False
    mount_modes: tuple[str, ...] = ()
    install_angle_deg: float | None = None
    attitude_stream_hz: int = ATTITUDE_STREAM_HZ_DEFAULT
    control: dict = field(default_factory=lambda: dict(CONTROL_DEFAULTS))
    inverted: dict = field(default_factory=lambda: dict(INVERTED_DEFAULTS))
    roll_held: bool = False
    unanswered: frozenset = frozenset()
    vignetting_correction: bool = False
    link_choices: tuple | str | None = None
    motors_off: bool = False
    card: dict | None = None
    defaults_version: int = DEFAULTS_VERSION_DEFAULT
    models: tuple[str, ...] = ()
    zoom_steps: bool = True
    lens_switch: bool = False
    joystick_zoom_scale: bool = False
    mount_restarts: bool = False
    vom_readback: bool = True
    retired_settings: tuple[str, ...] = ()
    model_read: tuple[str, int] | None = None
    at: dict = field(default_factory=dict)

    @property
    def capabilities(self) -> Capabilities:
        return derive_capabilities(self)

    @property
    def calibration_streams(self) -> tuple[str, ...]:
        """Streams that take a camera calibration: the main stream, none on a model with EIS."""
        return () if self.eis or MAIN_STREAM not in self.streams else (MAIN_STREAM,)

    def calibrates_on(self, mount: str | None) -> bool:
        """False on a mount where the gimbal ignores the calibration steps."""
        return not (mount == 'inverted' and self.model in CALIBRATION_IGNORED_INVERTED)

    @property
    def zoom_kind(self) -> str:
        """The profile zoom_kind key while its tags are supported, else derived from DZM and zoom_step_max."""
        kind = self.declared_zoom_kind
        if kind == 'optical' and set(OPTICAL_ZOOM_TAGS) <= self.supports:
            return kind
        steps = self.zoom_step_max > 0 or (kind == 'digital' and not self.zoom_steps)
        if kind in ('digital', 'hybrid') and 'DZM' in self.supports and steps:
            return kind
        if kind == 'none':
            return kind
        return derive_zoom_kind(self.supports, self.zoom_step_max)

    @property
    def zoom_switch_step(self) -> int | None:
        """First telephoto DZM step of a hybrid zoom, else None."""
        return ZOOM_SWITCH_STEP if self.zoom_kind == 'hybrid' else None

    @property
    def gimbal(self) -> dict:
        """The gimbal block as loaded, defaults filled: wire signs, rate frame, loop and rates."""
        return {k: getattr(self, k) for k in GIMBAL_KEYS}

    def ptz_allowed(self, name: str) -> bool:
        """True when the model answers the PTZ code name: every code unless ptz_codes lists a subset."""
        return 'PTZ' in self.supports and (self.ptz_codes is None or name in self.ptz_codes)

    @property
    def has_follow_lock(self) -> bool:
        """True when the model has a yaw axis and answers PTZ follow and PTZ lock."""
        return 'yaw' in self.axes and self.ptz_allowed('follow') and self.ptz_allowed('lock')

    def optics(self, stream: str = MAIN_STREAM) -> dict:
        """focal_length_mm, hfov_deg and vfov_deg of a stream as floats; 0 where the profile states none."""
        spec = self.streams.get(stream)
        spec = spec if isinstance(spec, dict) else {}
        return {k: float(spec.get(k) or 0.0) for k in OPTICS_KEYS}


def zoom_kind_of(profile) -> str:
    """Zoom kind of a Profile or of any object carrying supports and zoom_step_max."""
    declared = getattr(profile, 'zoom_kind', None)
    if declared in ZOOM_KINDS:
        return declared
    if 'DZM' not in (getattr(profile, 'supports', None) or ()):
        return 'none'
    if getattr(profile, 'lens_codes', None) or (getattr(profile, 'zoom_step_max', 0) or 0) >= HYBRID_STEP_MIN:
        return 'hybrid'
    return 'digital'


def derive_zoom_kind(supports: set[str], zoom_step_max: int) -> str:
    if 'DZM' not in supports or zoom_step_max <= 0:
        return 'none'
    return 'hybrid' if zoom_step_max >= HYBRID_STEP_MIN else 'digital'


def _any(supports: set[str], tags: tuple[str, ...]) -> bool:
    return any(t in supports for t in tags)


def derive_capabilities(p: Profile) -> Capabilities:
    s = p.supports
    feedback = _any(s, _FEEDBACK_TAGS)
    # A rate-only axis is steerable to a target only with attitude feedback closing the loop.
    yaw = 'yaw' in p.axes and (_any(s, _YAW_ANGLE_TAGS) or (_any(s, _YAW_RATE_TAGS) and feedback))
    pitch = 'pitch' in p.axes and (_any(s, _PITCH_ANGLE_TAGS) or (_any(s, _PITCH_RATE_TAGS) and feedback))
    return Capabilities(
        can_angle=_any(s, ANGLE_TAGS),
        can_correct_vignetting=bool(p.vignetting_correction),
        motors_off=bool(p.motors_off),
        can_earth_yaw=yaw,
        can_track=yaw and pitch,
        can_track_point={'GOT', 'SUM'} <= s,
        can_track_rect='track' in p.ai.get('functions', ()),
        has_rangefinder='SLR' in s,
        has_thermal='thermal' in p.streams,
        has_zoom=p.zoom_kind != 'none',
        has_attitude_feedback=feedback,
    )


def _source_dir() -> Path:
    return Path(__file__).resolve().parent.parent / 'config' / 'profiles'


def _share_dir() -> Path | None:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(PACKAGE)) / 'config' / 'profiles'
    except Exception:
        return None


def _resolve(name_or_path: str) -> Path:
    p = Path(os.path.expanduser(name_or_path))
    if p.suffix in ('.yaml', '.yml') or os.sep in name_or_path:
        if not p.is_file():
            raise FileNotFoundError(f'profile  {name_or_path} not found')
        return p
    candidates = [d / f'{name_or_path}.yaml' for d in (_share_dir(), _source_dir()) if d is not None]
    for c in candidates:
        if c.is_file():
            return c
    raise FileNotFoundError(f'profile  {name_or_path} not found in ' + ', '.join(str(c.parent) for c in candidates))


def _setting(name: str, raw: dict, supports: set[str], where: str, ai: dict, at: dict) -> Setting:
    if not isinstance(raw, dict):
        raise ValueError(f'{where}  setting {name} is not a mapping')
    tag, kind = raw.get('tag'), raw.get('type')
    if tag == 'GAA':
        raise ValueError(f'{where}  setting {name} tag GAA is not a setting. Set gimbal.attitude_stream_hz.')
    if tag == AI_TAG:
        if not ai:
            raise ValueError(f'{where}  setting {name} tag {AI_TAG} needs an ai block')
    elif tag == AT_TAG:
        if name != 'led' or not set(LED_AT_FUNCTIONS) & set(at.get('functions', ())):
            raise ValueError(f'{where}  setting {name} tag {AT_TAG} needs led or gimbal_led in at functions')
    elif tag not in supports:
        raise ValueError(f'{where}  setting {name} tag {tag} not in supports')
    if kind not in SETTING_TYPES:
        raise ValueError(f'{where}  setting {name} type {kind} not in {list(SETTING_TYPES)}')
    values = None
    rng = None
    if kind == 'enum':
        values = [str(v) for v in raw.get('values') or []]
        if not values:
            raise ValueError(f'{where}  setting {name} enum has no values')
    if kind == 'int':
        r = raw.get('range')
        if not (isinstance(r, (list, tuple)) and len(r) == 2 and int(r[0]) <= int(r[1])):
            raise ValueError(f'{where}  setting {name} range {r} is not [min, max]')
        rng = (int(r[0]), int(r[1]))
        if raw.get('values') is not None:
            vals = raw['values']
            if (not isinstance(vals, (list, tuple)) or not vals
                    or any(isinstance(v, bool) or not isinstance(v, int) or not rng[0] <= v <= rng[1] for v in vals)):
                raise ValueError(f'{where}  setting {name} values {vals!r} are not whole numbers inside its range')
            values = [int(v) for v in vals]
    s = Setting(name=name, tag=str(tag), type=kind, values=values, range=rng, default=None)
    if 'default' not in raw:
        raise ValueError(f'{where}  setting {name} has no default')
    s.default = validate(s, raw['default'])
    return s


def variant_key(model) -> str:
    """A model string in upper-case letters and digits, any firmware suffix after an underscore dropped."""
    return re.sub(r'[^0-9A-Z]', '', str(model or '').upper().split('_', 1)[0])


def load_profile(name_or_path: str, model: str | None = None) -> Profile:
    """The profile of a file; model, a MOD reply, applies the file's variant of that model string where it has one."""
    path = _resolve(name_or_path)
    with open(path, encoding='utf-8') as f:
        raw = yaml.safe_load(f) or {}
    where = path.name
    if not isinstance(raw, dict):
        raise ValueError(f'{where}  {raw!r} is not a mapping')
    variants = _variants(raw.get(VARIANTS_KEY), raw.get('model'), where)
    base = {k: v for k, v in raw.items() if k != VARIANTS_KEY}
    models = (str(base.get('model')),) + tuple(variants)
    profile = _build(base, where, models)
    built = {name: _build(_merged(base, dict(over, model=name)), f'{where} {VARIANTS_KEY}.{name}', models)
             for name, over in variants.items()}
    key = variant_key(model)
    return next((p for name, p in built.items() if key and variant_key(name) == key), profile)


def resolve_profile(model_string: str) -> Profile:
    """The profile a MOD reply runs on: the file profile_for_model names, with the reply's variant applied."""
    return load_profile(profile_for_model(model_string), model=model_string)


def _variants(raw, model, where: str) -> dict:
    """variants: model string to the profile keys whose values differ for it; each key holds for every other one."""
    if raw is None:
        return {}
    if not isinstance(raw, dict) or any(not isinstance(v, dict) for v in raw.values()):
        raise ValueError(f'{where}  {VARIANTS_KEY} {raw!r} is not a mapping of model strings to mappings')
    seen = {variant_key(model)}
    for name, over in raw.items():
        key = variant_key(name)
        if not key or key in seen:
            raise ValueError(f'{where}  {VARIANTS_KEY} {key or name} repeats a model string. '
                             'Give each model string once.')
        seen.add(key)
        fixed = sorted(k for k in over if k in VARIANT_FIXED_KEYS)
        if fixed:
            raise ValueError(f'{where}  {VARIANTS_KEY}.{name} keys {fixed} not allowed. '
                             'Set them in the profile itself.')
    return {str(name): over for name, over in raw.items()}


def _merged(base: dict, over: dict) -> dict:
    """base with over laid on it: a mapping merges key by key, null removes the key, any other value replaces it."""
    out = dict(base)
    for k, v in over.items():
        if v is None:
            out.pop(k, None)
        elif isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merged(out[k], v)
        else:
            out[k] = v
    return out


def _build(raw: dict, where: str, models: tuple) -> Profile:
    missing = [k for k in _REQUIRED if k not in raw]
    if missing:
        raise ValueError(f'{where}  missing keys {missing}')
    _retired(raw, where)
    transport = raw['transport'] or {}
    kind = str(transport.get('kind', 'udp'))
    if kind not in TRANSPORT_KINDS:
        raise ValueError(f'{where}  transport kind {kind} not in {list(TRANSPORT_KINDS)}')
    camera_kind, camera_port = _camera_transport(raw.get('camera_transport'), where)
    axes = _axes(raw.get('axes', list(DEFAULT_AXES)), where)
    limits = dict(raw['limits'] or {})
    for axis in axes:
        lim = limits.get(f'{axis}_deg')
        if not (isinstance(lim, (list, tuple)) and len(lim) == 2 and float(lim[0]) <= float(lim[1])):
            raise ValueError(f'{where}  limits {axis}_deg {lim} is not [min, max]')
    supports = {str(t) for t in raw['supports']}
    ai = _ai(raw.get('ai'), where)
    at = _at(raw.get('at'), where)
    settings = {str(n): _setting(str(n), v, supports, where, ai, at) for n, v in (raw['settings'] or {}).items()}
    tuning = _tuning_keys(raw, supports, where)
    zoom_kind = _zoom_kind(raw.get('zoom_kind'), supports, tuning, where)
    gimbal = _gimbal(raw.get('gimbal'), supports, axes, _rate_max(limits, tuning['rate_unit_dps']), where)
    ptz_codes = _ptz_codes(raw.get('ptz_codes'), supports, where)
    mount_modes = _mount_modes(raw.get('mount_modes'), supports, ptz_codes, ai, where)
    flags = _flags(raw, supports, tuning, mount_modes, where)
    return Profile(
        model=str(raw['model']),
        transport_kind=kind,
        port=int(transport.get('port', 5000)),
        default_ip=str(raw['default_ip']),
        supports=supports,
        limits=limits,
        streams=_streams(raw['streams'], where),
        mavlink=dict(raw['mavlink'] or {}),
        settings=settings,
        axes=axes,
        camera_transport_kind=camera_kind,
        camera_port=camera_port,
        rate_unit_dps=tuning['rate_unit_dps'],
        zoom_step_max=tuning['zoom_step_max'],
        zoom_factor=tuning['zoom_factor'],
        ai=ai,
        cap_crlf=_cap_crlf(raw.get('cap_crlf', False), supports, where),
        ptz_codes=ptz_codes,
        declared_zoom_kind=zoom_kind,
        eis=_flag(raw.get('eis', False), 'eis', where),
        mount_modes=mount_modes,
        install_angle_deg=_install_angle(raw.get('install_angle_deg'), ai, where),
        unanswered=_unanswered(raw.get('unanswered'), supports, where),
        vignetting_correction=_vignetting(raw.get('vignetting_correction', False), supports, raw['streams'], where),
        link_choices=_link_choices(raw.get('link_choices'), where),
        motors_off=_flag(raw.get('motors_off', False), 'motors_off', where),
        card=_card(raw.get('card'), where),
        defaults_version=_defaults_version(raw.get('defaults_version'), where),
        retired_settings=_retired_settings(raw.get('retired_settings'), settings, where),
        models=models,
        zoom_steps=tuning['zoom_steps'],
        model_read=_link(raw.get('model_read'), 'model_read', where),
        at=at,
        **flags,
        **gimbal,
    )


def _flag(v, key: str, where: str) -> bool:
    if not isinstance(v, bool):
        raise ValueError(f'{where}  {key} {v!r} not true or false')
    return v


def _port_ok(port) -> bool:
    return isinstance(port, int) and not isinstance(port, bool) and 1 <= port <= 65535


def _retired(raw: dict, where: str) -> None:
    for key, way in RETIRED_KEYS.items():
        block, _, leaf = key.partition('.')
        held = raw.get(block) if leaf else None
        if (leaf and isinstance(held, dict) and leaf in held) or (not leaf and block in raw):
            raise ValueError(f'{where}  {key} is not a profile key. {way}')


def _streams(raw, where: str) -> dict:
    """The streams block; the optics keys of an entry are numbers, a field of view below 180 deg."""
    streams = dict(raw or {})
    for name, spec in streams.items():
        if not isinstance(spec, dict):
            continue
        for key in OPTICS_KEYS:
            v = spec.get(key)
            if v is None:
                continue
            hi = math.inf if key == 'focal_length_mm' else 180.0
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 <= v < hi:
                want = '0 or more' if math.isinf(hi) else '0 or more and below 180'
                raise ValueError(f'{where}  streams.{name}.{key} {v!r}, expected {want}')
    return streams


def _mount_modes(raw, supports: set[str], ptz_codes, ai: dict, where: str) -> tuple[str, ...]:
    """Mount modes in file order, the first the default; absent: nose with the AI install angle, else PTZ."""
    def ptz(mode):
        return 'PTZ' in supports and (ptz_codes is None or MOUNT_PTZ[mode] in ptz_codes)
    nose = NOSE_AI_FUNCTION in ai.get('functions', ())
    if raw is None:
        if nose:
            return ('nose',)
        return tuple(MOUNT_PTZ) if all(ptz(m) for m in MOUNT_PTZ) else ()
    if not isinstance(raw, (list, tuple)) or any(not isinstance(m, str) for m in raw):
        raise ValueError(f'{where}  mount_modes {raw!r} is not a list of {list(MOUNT_MODES)}')
    unknown = [m for m in raw if m not in MOUNT_MODES]
    if unknown:
        raise ValueError(f'{where}  mount_modes {unknown} not in {list(MOUNT_MODES)}')
    if len(set(raw)) != len(raw):
        raise ValueError(f'{where}  mount_modes {list(raw)} has duplicates')
    for m in raw:
        if m in MOUNT_PTZ and not ptz(m):
            raise ValueError(f'{where}  mount_modes {m} needs PTZ {MOUNT_PTZ[m]} in supports and ptz_codes')
        if m == 'nose' and not nose:
            raise ValueError(f'{where}  mount_modes nose needs {NOSE_AI_FUNCTION} in ai functions')
    return tuple(raw)


def _install_angle(raw, ai: dict, where: str) -> float | None:
    """AI install angle the camera starts from, on a model whose AI channel writes one; None on any other."""
    if NOSE_AI_FUNCTION not in ai.get('functions', ()):
        if raw is not None:
            raise ValueError(f'{where}  install_angle_deg needs {NOSE_AI_FUNCTION} in ai functions')
        return None
    if raw is None:
        return INSTALL_ANGLE_DEFAULT_DEG
    lo, hi = INSTALL_ANGLE_DEG
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not lo <= raw <= hi:
        raise ValueError(f'{where}  install_angle_deg {raw!r} not in [{lo}, {hi}]')
    return float(raw)


def _defaults_version(raw, where: str) -> int:
    """defaults_version: a whole number from 1, DEFAULTS_VERSION_DEFAULT when absent."""
    if raw is None:
        return DEFAULTS_VERSION_DEFAULT
    if isinstance(raw, bool) or not isinstance(raw, int) or raw < 1:
        raise ValueError(f'{where}  defaults_version {raw!r}, expected a whole number from 1')
    return raw


def _retired_settings(raw, settings: dict, where: str) -> tuple[str, ...]:
    """Setting keys a camera file may hold that the model lacks; none of them in settings."""
    if raw is None:
        return ()
    if not isinstance(raw, (list, tuple)) or any(not isinstance(k, str) for k in raw):
        raise ValueError(f'{where}  retired_settings {raw!r} is not a list of setting keys')
    held = [k for k in raw if k in settings]
    if held:
        raise ValueError(f'{where}  retired_settings {held} also in settings')
    return tuple(raw)


def _zoom_kind(raw, supports: set[str], tuning: dict, where: str) -> str | None:
    if raw is None:
        return None
    if raw not in ZOOM_KINDS:
        raise ValueError(f'{where}  zoom_kind {raw!r} not in {list(ZOOM_KINDS)}')
    if not tuning['zoom_steps'] and raw != 'digital':
        raise ValueError(f'{where}  zoom_steps false needs zoom_kind digital')
    stepless = tuning['zoom_steps'] and tuning['zoom_step_max'] <= 0
    if raw in ('digital', 'hybrid') and ('DZM' not in supports or stepless):
        raise ValueError(f'{where}  zoom_kind {raw} needs DZM in supports and zoom_step_max > 0')
    if raw == 'optical' and not set(OPTICAL_ZOOM_TAGS) <= supports:
        raise ValueError(f'{where}  zoom_kind optical needs {" and ".join(OPTICAL_ZOOM_TAGS)} in supports')
    return raw


def _gimbal(raw, supports: set[str], axes: tuple[str, ...], max_rate_dps: float, where: str) -> dict:
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f'{where}  gimbal {raw!r} is not a mapping')
    # A profile copy that still holds rate_accel_limit_dps2 loads; the key has no effect.
    unknown = sorted(str(k) for k in raw if k not in GIMBAL_KEYS and k != 'rate_accel_limit_dps2')
    if unknown:
        raise ValueError(f'{where}  gimbal keys {unknown} not in {list(GIMBAL_KEYS)}')
    out: dict = {}
    for k in SIGN_KEYS:
        v = raw.get(k, 1)
        if isinstance(v, bool) or v not in (1, -1):
            raise ValueError(f'{where}  gimbal.{k} {v!r} not 1 or -1')
        out[k] = int(v)
    for k in GIMBAL_FLAG_KEYS:
        out[k] = _flag(raw.get(k, False), f'gimbal.{k}', where)
    if out['two_axis_gam'] and 'GAM' not in supports:
        raise ValueError(f'{where}  gimbal.two_axis_gam true needs GAM in supports')
    out[CONTROL_KEY] = _control(raw.get(CONTROL_KEY), max_rate_dps, where)
    out[ATTITUDE_KEY] = _attitude_rate(raw.get(ATTITUDE_KEY), supports, where)
    out[INVERTED_KEY] = _inverted(raw.get(INVERTED_KEY), where)
    held = _flag(raw.get(ROLL_HELD_KEY, False), f'gimbal.{ROLL_HELD_KEY}', where)
    if held and 'roll' not in axes and 'GAA' not in supports:
        raise ValueError(f'{where}  gimbal.{ROLL_HELD_KEY} true needs GAA in supports')
    out[ROLL_HELD_KEY] = held
    return out


def _inverted(raw, where: str) -> dict:
    """gimbal.inverted, defaults filled: signs 1 or -1 of the inverted mount."""
    out = dict(INVERTED_DEFAULTS)
    if raw is None:
        return out
    if not isinstance(raw, dict):
        raise ValueError(f'{where}  gimbal.{INVERTED_KEY} {raw!r} is not a mapping')
    known = list(INVERTED_DEFAULTS) + [INVERTED_YAW_SHORTHAND]
    unknown = sorted(str(k) for k in raw if k not in known)
    if unknown:
        raise ValueError(f'{where}  gimbal.{INVERTED_KEY} keys {unknown} not in {known}')
    both = [k for k in ('yaw_rate_sign', 'yaw_angle_sign') if k in raw]
    if INVERTED_YAW_SHORTHAND in raw and both:
        raise ValueError(f'{where}  gimbal.{INVERTED_KEY} {INVERTED_YAW_SHORTHAND} with {both}. '
                         f'Keep {INVERTED_YAW_SHORTHAND} or the two signs.')
    for k in INVERTED_SIGN_KEYS:
        if k == INVERTED_PITCH_RATE_KEY:
            v = raw.get(k, raw.get('pitch_sign', 1))
        else:
            v = raw.get(k, raw.get(INVERTED_YAW_SHORTHAND, 1) if k in ('yaw_rate_sign', 'yaw_angle_sign') else 1)
        if isinstance(v, bool) or v not in (1, -1):
            raise ValueError(f'{where}  gimbal.{INVERTED_KEY}.{k} {v!r} not 1 or -1')
        out[k] = int(v)
    return out


def _card(raw, where: str) -> dict | None:
    """card: {port, folder} of the camera's card server, or None where the profile names none."""
    if raw is None:
        return None
    if not isinstance(raw, dict) or set(raw) != set(CARD_KEYS):
        raise ValueError(f'{where}  card {raw!r} is not {{port, folder}}')
    port, folder = raw['port'], raw['folder']
    if not _port_ok(port):
        raise ValueError(f'{where}  card port {port!r} not in [1, 65535]')
    if not isinstance(folder, str) or not folder.startswith('/'):
        raise ValueError(f'{where}  card folder {folder!r} is not an absolute path')
    return {'port': port, 'folder': folder}


def _unanswered(raw, supports: set[str], where: str) -> frozenset:
    if raw is None:
        return frozenset()
    if not isinstance(raw, (list, tuple)) or any(not isinstance(t, str) for t in raw):
        raise ValueError(f'{where}  unanswered {raw!r} is not a list of tags')
    unknown = sorted(t for t in raw if t not in UNANSWERED_TAGS)
    if unknown:
        raise ValueError(f'{where}  unanswered {unknown} not in {sorted(UNANSWERED_TAGS)}')
    absent = sorted(t for t in raw if t not in supports)
    if absent:
        raise ValueError(f'{where}  unanswered {absent} not in supports')
    return frozenset(raw)


def _vignetting(v, supports: set[str], streams, where: str) -> bool:
    if _flag(v, 'vignetting_correction', where) and ('EXT' not in supports or 'thermal' not in (streams or {})):
        raise ValueError(f'{where}  vignetting_correction true needs EXT in supports and a thermal stream')
    return v


def _link_choices(raw, where: str) -> tuple | str | None:
    """Control links the Control link field offers: a list of {kind, port}, any, or None for the profile's one link."""
    if raw is None or raw == LINK_CHOICES_ANY:
        return raw
    if not isinstance(raw, (list, tuple)) or len(raw) < 2:
        raise ValueError(f'{where}  link_choices {raw!r} is not {LINK_CHOICES_ANY} or a list of two or more links')
    out = []
    for item in raw:
        if not isinstance(item, dict) or set(item) != {'kind', 'port'}:
            raise ValueError(f'{where}  link_choices {item!r} is not {{kind, port}}')
        kind, port = item['kind'], item['port']
        if kind not in TRANSPORT_KINDS:
            raise ValueError(f'{where}  link_choices kind {kind!r} not in {list(TRANSPORT_KINDS)}')
        if not _port_ok(port):
            raise ValueError(f'{where}  link_choices port {port!r} not in [1, 65535]')
        out.append((str(kind), int(port)))
    return tuple(out)


# Per gimbal.control number: lowest value, highest value, lowest excluded.
_CONTROL_BOUNDS = {
    'loop_hz': (LOOP_HZ_RANGE[0], LOOP_HZ_RANGE[1], False), 'kp_yaw': (0.0, math.inf, False),
    'kp_pitch': (0.0, math.inf, False), 'ki_yaw': (0.0, math.inf, False), 'max_rate_dps': (0.0, math.inf, True),
    'max_accel_dps2': (0.0, math.inf, True), 'deadband_deg': (0.0, 10.0, False), 'latency_s': (0.0, 2.0, False),
    'resend_s': (0.0, math.inf, True),
}


def _rate_max(limits: dict, rate_unit_dps: float) -> float:
    """Fastest rate a TOP rate frame carries: speed_max counts of rate_unit_dps."""
    return float(limits.get('speed_max', DEFAULT_SPEED_MAX)) * rate_unit_dps


def _span(lo: float, hi: float, lo_open: bool) -> str:
    if math.isinf(hi):
        return f'above {lo:g}' if lo_open else f'{lo:g} or more'
    return f'above {lo:g} up to {hi:g}' if lo_open else f'{lo:g} to {hi:g}'


def _bounded(v, key: str, lo: float, hi: float, where: str, lo_open: bool = False) -> float:
    ok = (not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)
          and (v > lo if lo_open else v >= lo) and v <= hi)
    if not ok:
        raise ValueError(f'{where}  gimbal.{key} {v!r}, expected {_span(lo, hi, lo_open)}')
    return float(v)


def _control(raw, max_rate_dps: float, where: str) -> dict:
    """The gimbal.control block, defaults filled; max_rate_dps defaults to 60 or the profile rate ceiling if lower."""
    out = dict(CONTROL_DEFAULTS, max_rate_dps=min(CONTROL_DEFAULTS['max_rate_dps'], max_rate_dps))
    if raw is None:
        return out
    if not isinstance(raw, dict):
        raise ValueError(f'{where}  gimbal.control {raw!r} is not a mapping')
    unknown = sorted(str(k) for k in raw if k not in CONTROL_DEFAULTS)
    if unknown:
        raise ValueError(f'{where}  gimbal.control keys {unknown} not in {list(CONTROL_DEFAULTS)}')
    if 'loop' in raw:
        if raw['loop'] not in CONTROL_LOOPS:
            raise ValueError(f'{where}  gimbal.control.loop {raw["loop"]!r} not in {list(CONTROL_LOOPS)}')
        out['loop'] = raw['loop']
    for key, (lo, hi, lo_open) in _CONTROL_BOUNDS.items():
        if key in raw:
            out[key] = _bounded(raw[key], f'{CONTROL_KEY}.{key}', lo, hi, where, lo_open)
    return out


def _attitude_rate(raw, supports: set[str], where: str) -> int:
    """GAC report rate requested at connect; ATTITUDE_STREAM_HZ_DEFAULT with GAA, else 0."""
    if raw is None:
        return ATTITUDE_STREAM_HZ_DEFAULT if 'GAA' in supports else 0
    if 'GAA' not in supports:
        raise ValueError(f'{where}  gimbal.{ATTITUDE_KEY} needs GAA in supports')
    if isinstance(raw, bool) or not isinstance(raw, int) or not 0 <= raw <= STREAM_RATE_MAX_HZ:
        raise ValueError(f'{where}  gimbal.{ATTITUDE_KEY} {raw!r}, expected a whole number 0 to {STREAM_RATE_MAX_HZ}')
    return raw


def _ptz_codes(raw, supports: set[str], where: str) -> tuple[str, ...] | None:
    if raw is None:
        return None
    if not isinstance(raw, (list, tuple)) or not raw:
        raise ValueError(f'{where}  ptz_codes {raw!r} is not a list of PTZ names')
    names = [str(n) for n in raw]
    unknown = [n for n in names if n not in PTZ_CODES]
    if unknown:
        raise ValueError(f'{where}  ptz_codes {unknown} not in {list(PTZ_CODES)}')
    if 'PTZ' not in supports:
        raise ValueError(f'{where}  ptz_codes needs PTZ in supports')
    return tuple(n for n in PTZ_CODES if n in names)


def _cap_crlf(v, supports: set[str], where: str) -> bool:
    if _flag(v, 'cap_crlf', where) and 'CAP' not in supports:
        raise ValueError(f'{where}  cap_crlf true needs CAP in supports')
    return v


def _rate_unit(v, where: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
        raise ValueError(f'{where}  rate_unit_dps {v!r} not > 0')
    return float(v)


def _step_max(v, where: str) -> int:
    if isinstance(v, bool) or not isinstance(v, int) or v < 0:
        raise ValueError(f'{where}  zoom_step_max {v!r} not an int >= 0')
    return v


def _factor(v, step_max: int, where: str) -> dict | None:
    if v is None:
        return None
    if not isinstance(v, dict) or set(v) != {'num', 'per_step'}:
        raise ValueError(f'{where}  zoom_factor {v!r} is not {{num, per_step}}')
    num, per = v['num'], v['per_step']
    for k, x in (('num', num), ('per_step', per)):
        if isinstance(x, bool) or not isinstance(x, (int, float)) or not x > 0:
            raise ValueError(f'{where}  zoom_factor {k} {x!r} not > 0')
    if step_max <= 0:
        raise ValueError(f'{where}  zoom_factor needs zoom_step_max > 0')
    if not num - per * step_max > 0:
        raise ValueError(f'{where}  zoom_factor {num}/({num}-{per}n) has no value at zoom_step_max {step_max}')
    return {'num': num, 'per_step': per}


def _tuning_keys(raw: dict, supports: set[str], where: str) -> dict:
    out = {
        'rate_unit_dps': _rate_unit(raw.get('rate_unit_dps', RATE_UNIT_DPS), where),
        'zoom_step_max': _step_max(raw.get('zoom_step_max', 0), where),
        'zoom_steps': _flag(raw.get('zoom_steps', True), 'zoom_steps', where),
    }
    if out['zoom_step_max'] > 0 and 'DZM' not in supports:
        raise ValueError(f'{where}  zoom_step_max {out["zoom_step_max"]} needs DZM in supports')
    if not out['zoom_steps'] and (out['zoom_step_max'] > 0 or raw.get('zoom_factor') is not None):
        raise ValueError(f'{where}  zoom_steps false needs zoom_step_max 0 and no zoom_factor')
    if not out['zoom_steps'] and 'DZM' not in supports:
        raise ValueError(f'{where}  zoom_steps false needs DZM in supports')
    out['zoom_factor'] = _factor(raw.get('zoom_factor'), out['zoom_step_max'], where)
    return out


def _flags(raw: dict, supports: set[str], tuning: dict, mount_modes: tuple, where: str) -> dict:
    """The feature switches of FLAG_KEYS, false when absent, and vom_readback, true when absent; each refused without the tags or keys it acts on."""
    out = {k: _flag(raw.get(k, False), k, where) for k in FLAG_KEYS}
    if out['lens_switch'] and ('DZM' not in supports or not tuning['zoom_steps']):
        raise ValueError(f'{where}  lens_switch true needs DZM in supports and zoom_steps true')
    if out['joystick_zoom_scale'] and ('DZM' not in supports or tuning['zoom_step_max'] <= 0):
        raise ValueError(f'{where}  joystick_zoom_scale true needs DZM in supports and zoom_step_max > 0')
    if out['mount_restarts'] and not set(MOUNT_PTZ) & set(mount_modes):
        raise ValueError(f'{where}  mount_restarts true needs standard or inverted in mount_modes')
    out['vom_readback'] = _flag(raw.get('vom_readback', True), 'vom_readback', where)
    if not out['vom_readback'] and 'VOM' not in supports:
        raise ValueError(f'{where}  vom_readback false needs VOM in supports')
    return out


def _link(raw, key: str, where: str) -> tuple[str, int] | None:
    """(kind, port) of a {kind, port} link mapping, or None where the profile names none."""
    if raw is None:
        return None
    if not isinstance(raw, dict) or set(raw) != {'kind', 'port'}:
        raise ValueError(f'{where}  {key} {raw!r} is not {{kind, port}}')
    kind, port = raw['kind'], raw['port']
    if kind not in TRANSPORT_KINDS:
        raise ValueError(f'{where}  {key} kind {kind!r} not in {list(TRANSPORT_KINDS)}')
    if not _port_ok(port):
        raise ValueError(f'{where}  {key} port {port!r} not in [1, 65535]')
    return str(kind), port


def _at(raw, where: str) -> dict:
    """at: the AT text functions of the camera, with the {kind, port} of their link where it is not the control link."""
    if raw is None:
        return {}
    if not isinstance(raw, dict) or 'functions' not in raw or not set(raw) <= {'functions', 'kind', 'port'}:
        raise ValueError(f'{where}  at {raw!r} is not {{functions}} or {{kind, port, functions}}')
    funcs = raw['functions']
    if not isinstance(funcs, (list, tuple)) or not funcs:
        raise ValueError(f'{where}  at functions {funcs!r} is not a list of {list(AT_FUNCTIONS)}')
    unknown = [f for f in funcs if f not in AT_FUNCTIONS]
    if unknown:
        raise ValueError(f'{where}  at functions {unknown} not in {list(AT_FUNCTIONS)}')
    out = {'functions': tuple(str(f) for f in funcs)}
    if 'kind' in raw or 'port' in raw:
        out['kind'], out['port'] = _link({k: raw.get(k) for k in ('kind', 'port')}, 'at', where)
    return out


def _ai(raw, where: str) -> dict:
    if raw is None:
        return {}
    if not isinstance(raw, dict) or set(raw) != {'port', 'functions'}:
        raise ValueError(f'{where}  ai {raw!r} is not {{port, functions}}')
    port = raw['port']
    if not _port_ok(port):
        raise ValueError(f'{where}  ai port {port!r} not in [1, 65535]')
    funcs = raw['functions']
    if not isinstance(funcs, (list, tuple)):
        raise ValueError(f'{where}  ai functions {funcs!r} is not a list')
    unknown = [f for f in funcs if f not in AI_FUNCTIONS]
    if unknown:
        raise ValueError(f'{where}  ai functions {unknown} not in {list(AI_FUNCTIONS)}')
    return {'port': port, 'functions': tuple(str(f) for f in funcs)}


def _axes(raw, where: str) -> tuple[str, ...]:
    if not isinstance(raw, (list, tuple)):
        raise ValueError(f'{where}  axes {raw!r} is not a list')
    names = [str(a) for a in raw]
    if not names:
        raise ValueError(f'{where}  axes empty')
    unknown = [a for a in names if a not in AXES]
    if unknown:
        raise ValueError(f'{where}  axes {unknown} not in {list(AXES)}')
    if len(set(names)) != len(names):
        raise ValueError(f'{where}  axes {names} has duplicates')
    return tuple(a for a in AXES if a in names)


def _camera_transport(raw, where: str) -> tuple[str | None, int | None]:
    if raw is None:
        return None, None
    if not isinstance(raw, dict) or 'kind' not in raw or 'port' not in raw:
        raise ValueError(f'{where}  camera_transport {raw!r} is not {{kind, port}}')
    kind = str(raw['kind'])
    if kind not in TRANSPORT_KINDS:
        raise ValueError(f'{where}  camera_transport kind {kind} not in {list(TRANSPORT_KINDS)}')
    port = raw['port']
    if not _port_ok(port):
        raise ValueError(f'{where}  camera_transport port {port!r} not in [1, 65535]')
    return kind, port


def profile_for_model(model_string: str) -> str:
    """Profile name for a MOD reply; a firmware suffix after an underscore (C13_1.1.0, C10Pro_1.1.0) is dropped."""
    m = _MODEL_RE.match(variant_key(model_string))
    return _MODEL_FILES[m.group(1)] if m else 'generic'


def _shown_number(num: float) -> str:
    return str(int(num)) if float(num).is_integer() else f'{num:g}'


def mount_limits(profile: Profile, mount: str | None) -> dict:
    """Ground-relative yaw_deg and pitch_deg ranges for a mount: the inverted mount mirrors the pitch range."""
    out = {}
    for axis in ('yaw', 'pitch'):
        lim = profile.limits.get(f'{axis}_deg')
        if axis in profile.axes and lim:
            lo, hi = float(lim[0]), float(lim[1])
            out[f'{axis}_deg'] = [0.0 - hi, 0.0 - lo] if axis == 'pitch' and mount == 'inverted' else [lo, hi]
    return out


def validate(setting: Setting, value) -> Any:
    if setting.type == 'bool':
        if isinstance(value, bool):
            return value
        if isinstance(value, int) and value in (0, 1):
            return bool(value)
        if isinstance(value, str) and value.strip().lower() in _TRUE + _FALSE:
            return value.strip().lower() in _TRUE
        raise ValueError(f'{setting.name}  {value!r} refused - not on or off. Send true or false.')
    if setting.type == 'int':
        lo, hi = setting.range
        num = None
        if not isinstance(value, bool):
            try:
                num = float(value)
            except (TypeError, ValueError):
                num = None
        if num is None or not num.is_integer():
            raise ValueError(f'{setting.name}  {value!r} refused - not a whole number from {lo} to {hi}.')
        if not lo <= num <= hi:
            raise ValueError(f'{setting.name}  {_shown_number(num)} refused - outside {lo} to {hi}.')
        if setting.values is not None and int(num) not in [int(v) for v in setting.values]:
            allowed = ', '.join(str(v) for v in setting.values)
            raise ValueError(f'{setting.name}  {int(num)} refused - not one of its values. Send one of {allowed}.')
        return int(num)
    if setting.type == 'enum':
        if isinstance(value, str) and value in setting.values:
            return value
        raise ValueError(f'{setting.name}  {value!r} refused - not one of its values. '
                         f'Send one of {", ".join(setting.values)}.')
    raise ValueError(f'{setting.name}  type {setting.type} not in {list(SETTING_TYPES)}')
