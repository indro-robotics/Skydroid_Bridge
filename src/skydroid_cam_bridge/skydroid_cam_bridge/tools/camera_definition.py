"""This tool builds the MAVLink camera definition XML for QGroundControl from a camera profile."""

from __future__ import annotations

import argparse
import os
import re
import struct
import sys
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from xml.sax.saxutils import escape, quoteattr

from skydroid_cam_bridge.camera import RETIRED_SETTINGS
from skydroid_cam_bridge.profiles import Profile, Setting, load_profile, validate, variant_key, zoom_kind_of

PACKAGE = 'skydroid_cam_bridge'

PARAM_ID_LEN = 16
MODE_PARAM = 'CAM_MODE'
LENS_PARAM = 'CAM_ZOOM_LENS'
MODE_KEY = '@mode'
LENS_KEY = '@lens'
MODE_PHOTO = 0
MODE_VIDEO = 1
MODE_SURVEY = 2
LENSES = ('wide', 'tele')

PARAM_NAMES = {
    'palette': 'CAM_PALETTE',
    'awb': 'CAM_AWB',
    'awb_secondary': 'CAM_AWB_2',
    'record_resolution': 'CAM_REC_RES',
    'record_resolution_secondary': 'CAM_REC_RES_2',
    'video.fps': 'CAM_VID_FPS',
    'video.gop': 'CAM_VID_GOP',
    'video.bitrate_kbps': 'CAM_VID_KBPS',
    'video.flip_h': 'CAM_VID_FLIPH',
    'video.flip_v': 'CAM_VID_FLIPV',
    'stream.resolution': 'CAM_STRM_RES',
    'stream.encoding': 'CAM_STRM_ENC',
    'osd': 'CAM_OSD',
    'led': 'CAM_LED',
    'image.lens': 'CAM_IMG_LENS',
    'image.hdr': 'CAM_IMG_HDR',
    'image.style': 'CAM_IMG_STYLE',
    'image.hue': 'CAM_IMG_HUE',
    'image.brightness': 'CAM_IMG_BRIGHT',
    'image.saturation': 'CAM_IMG_SAT',
    'image.contrast': 'CAM_IMG_CONTR',
    'image.sharpness': 'CAM_IMG_SHARP',
    'thermal.auto_shutter_s': 'CAM_THERM_SHUT',
    'thermal.scene': 'CAM_THERM_SCENE',
    'thermal.detail': 'CAM_THERM_DETAIL',
    'thermal.brightness': 'CAM_THERM_BRIGHT',
    'thermal.contrast': 'CAM_THERM_CONTR',
    'thermal.spatial_nr': 'CAM_THERM_SNR',
    'thermal.temporal_nr': 'CAM_THERM_TNR',
    'thermal.gamma': 'CAM_THERM_GAMMA',
}

# Stream flips the camera sets with each mount change; a model with an inverted mount offers no flip of its own.
MOUNT_FLIPS = ('video.flip_h', 'video.flip_v')
UPDATES = {
    'image.style': ('image.hue', 'image.brightness', 'image.saturation', 'image.contrast', 'image.sharpness'),
}
EXCLUSIONS = {
    (MODE_KEY, MODE_PHOTO): ('record_resolution', 'record_resolution_secondary'),
    (MODE_KEY, MODE_SURVEY): ('record_resolution', 'record_resolution_secondary'),
}

ACRONYMS = ('hdr', 'osd', 'led', 'awb', 'wdr', 'ir', 'nr', 'rtsp')
EXT_TYPES = {'uint8': 1, 'int8': 2, 'uint16': 3, 'int16': 4, 'uint32': 5, 'int32': 6}
_PACK = {'uint8': '<B', 'int8': '<b', 'uint16': '<H', 'int16': '<h', 'uint32': '<I', 'int32': '<i'}
_BOUNDS = {
    'uint8': (0, 255), 'int8': (-128, 127), 'uint16': (0, 65535), 'int16': (-32768, 32767),
    'uint32': (0, 2**32 - 1), 'int32': (-2**31, 2**31 - 1),
}


@dataclass
class Param:
    name: str
    key: str
    type: str
    default: int
    description: str
    options: list[tuple[str, int]] | None = None
    range: tuple[int, int] | None = None
    control: bool = True
    updates: list[str] = field(default_factory=list)
    exclusions: dict[int, list[str]] = field(default_factory=dict)
    setting: Setting | None = None

    @property
    def ext_type(self) -> int:
        return EXT_TYPES[self.type]


def param_name(key: str) -> str:
    """Definition parameter name of a settings key, at most 16 characters."""
    if key in PARAM_NAMES:
        return PARAM_NAMES[key]
    name = 'CAM_' + re.sub(r'[^A-Z0-9]+', '_', key.upper()).strip('_')
    if len(name) <= PARAM_ID_LEN:
        return name
    return f'{name[:PARAM_ID_LEN - 5]}_{zlib.crc32(key.encode()) & 0xFFFF:04X}'


def setting_text(key: str, s: Setting) -> tuple[str, dict | None]:
    """The camera page label of a setting, unit after a comma, and the names of its values, from the page tables."""
    from skydroid_cam_bridge import web_api
    label, _ = web_api.setting_label(key)
    unit = web_api.key_unit(key)
    names = web_api.setting_value_labels(key, s)
    return (f'{label}, {unit}' if unit else label), names


def has_tele_lens(profile: Profile) -> bool:
    """True where the vendor app shows the telephoto and wide lens buttons: profile lens_switch, else a hybrid zoom."""
    if 'DZM' not in (getattr(profile, 'supports', None) or ()) or getattr(profile, 'zoom_steps', True) is False:
        return False
    flag = getattr(profile, 'lens_switch', None)
    if isinstance(flag, bool):
        return flag
    return zoom_kind_of(profile) == 'hybrid'


def _label(value: str) -> str:
    words = re.split(r'[_\s]+', str(value))
    return ' '.join(w.upper() if re.fullmatch(r'\d+k|h26\d', w, re.I) or w.lower() in ACRONYMS
                    else w[:1].upper() + w[1:] for w in words)


def _int_type(lo: int, hi: int) -> str:
    for t in ('uint8', 'int8', 'uint16', 'int16', 'uint32', 'int32'):
        b_lo, b_hi = _BOUNDS[t]
        if b_lo <= lo and hi <= b_hi:
            return t
    raise ValueError(f'range  [{lo}, {hi}] exceeds int32')


def to_wire(param: Param, value) -> int:
    """Integer wire value of a setting value."""
    s = param.setting
    if s is None or s.type == 'int':
        return int(value)
    if s.type == 'bool':
        return 1 if value else 0
    return s.values.index(value)


def from_wire(param: Param, wire: int):
    """Setting value of a wire integer; ValueError when it names no option or leaves the range."""
    s = param.setting
    if param.options is not None and wire not in [v for _, v in param.options]:
        raise ValueError(f'{param.name}  {wire} not in options {[v for _, v in param.options]}')
    if s is None:
        return wire
    if s.type == 'enum':
        return s.values[wire]
    if s.type == 'bool':
        return bool(wire)
    return validate(s, wire)


def encode_value(param: Param, wire: int) -> bytes:
    """PARAM_EXT value field: the integer little-endian in the parameter type, clamped to the type bounds."""
    lo, hi = _BOUNDS[param.type]
    return struct.pack(_PACK[param.type], min(max(int(wire), lo), hi))


def decode_value(param: Param, raw: bytes) -> int:
    size = struct.calcsize(_PACK[param.type])
    data = bytes(raw[:size]).ljust(size, b'\x00')
    return struct.unpack(_PACK[param.type], data)[0]


def _setting_param(key: str, s: Setting) -> Param:
    name = param_name(key)
    desc, names = setting_text(key, s)
    names = names or {}
    if s.type == 'enum':
        opts = [(names.get(v, _label(v)), i) for i, v in enumerate(s.values)]
        p = Param(name, key, 'uint8', s.values.index(s.default), desc, options=opts)
    elif s.type == 'bool':
        p = Param(name, key, 'uint8', 1 if s.default else 0, desc, options=[('Off', 0), ('On', 1)])
    elif names and s.range is not None:
        lo, hi = (int(v) for v in s.range)
        values = [v for v in range(lo, hi + 1) if str(v) in names]
        p = Param(name, key, _int_type(min(values), max(values)), int(s.default), desc,
                  options=[(names[str(v)], v) for v in values])
    elif s.values:
        values = [int(v) for v in s.values]
        p = Param(name, key, _int_type(min(values), max(values)), int(s.default), desc,
                  options=[(str(v), v) for v in values])
    else:
        lo, hi = s.range
        p = Param(name, key, _int_type(lo, hi), int(s.default), desc, range=(lo, hi))
    p.setting = s
    return p


def build_params(profile: Profile) -> list[Param]:
    """Parameter table of the definition, in XML order."""
    params = [Param(MODE_PARAM, MODE_KEY, 'uint32', MODE_VIDEO, 'Camera mode',
                    options=[('Photo', MODE_PHOTO), ('Video', MODE_VIDEO), ('Survey', MODE_SURVEY)],
                    control=False)]
    flips_follow_mount = 'inverted' in (getattr(profile, 'mount_modes', None) or ())
    for key, s in (getattr(profile, 'settings', None) or {}).items():
        if key in RETIRED_SETTINGS or (flips_follow_mount and key in MOUNT_FLIPS):
            continue
        params.append(_setting_param(key, s))
    if has_tele_lens(profile):
        params.append(Param(LENS_PARAM, LENS_KEY, 'uint8', 0, 'Zoom lens',
                            options=[(_label(n), i) for i, n in enumerate(LENSES)]))
    names = {p.name: p for p in params}
    if len(names) != len(params):
        dup = sorted({p.name for p in params if sum(q.name == p.name for q in params) > 1})
        raise ValueError(f'{getattr(profile, "model", "")}  duplicate parameter names {dup}')
    by_key = {p.key: p for p in params}
    for key, targets in UPDATES.items():
        if key in by_key:
            by_key[key].updates = [by_key[t].name for t in targets if t in by_key]
    for (key, wire), targets in EXCLUSIONS.items():
        hidden = [by_key[t].name for t in targets if t in by_key]
        if key in by_key and hidden:
            by_key[key].exclusions[wire] = hidden
    return params


def _xml(profile: Profile, params: list[Param], version: int) -> str:
    model = str(getattr(profile, 'model', ''))
    vendor = str((getattr(profile, 'mavlink', None) or {}).get('vendor', 'Skydroid'))
    out = ['<?xml version="1.0" encoding="UTF-8"?>', '<mavlinkcamera>',
           f'    <definition version="{version}">',
           f'        <model>{escape(model)}</model>',
           f'        <vendor>{escape(vendor)}</vendor>',
           '    </definition>', '    <parameters>']
    for p in params:
        attrs = f'name="{p.name}" type="{p.type}" default="{p.default}"'
        if p.range is not None:
            attrs += f' min="{p.range[0]}" max="{p.range[1]}" step="1"'
        if not p.control:
            attrs += ' control="0"'
        out.append(f'        <parameter {attrs}>')
        out.append(f'            <description>{escape(p.description)}</description>')
        if p.options is not None:
            out.append('            <options>')
            for label, value in p.options:
                excl = p.exclusions.get(value)
                if not excl:
                    out.append(f'                <option name={quoteattr(label)} value="{value}"/>')
                    continue
                out.append(f'                <option name={quoteattr(label)} value="{value}">')
                out.append('                    <exclusions>')
                out.extend(f'                        <exclude>{n}</exclude>' for n in excl)
                out.append('                    </exclusions>')
                out.append('                </option>')
            out.append('            </options>')
        if p.updates:
            out.append('            <updates>')
            out.extend(f'                <update>{n}</update>' for n in p.updates)
            out.append('            </updates>')
        out.append('        </parameter>')
    out += ['    </parameters>', '</mavlinkcamera>', '']
    return '\n'.join(out)


def version_of(body: str) -> int:
    """16-bit content hash, never 0."""
    return (zlib.crc32(body.encode('utf-8')) & 0xFFFF) or 1


def definition(profile: Profile) -> tuple[str, int]:
    """XML text and version; the version is the hash of the XML written with version 0."""
    params = build_params(profile)
    version = version_of(_xml(profile, params, 0))
    return _xml(profile, params, version), version


def variant_stem(name: str, model: str) -> str:
    """File name stem of the definition of a model string a profile file serves besides its own model."""
    return f'{Path(name).stem}_{variant_key(model).lower()}'


def source_config_dir(start: str | None = None) -> Path | None:
    """config of the package source tree: next to this module, or under src/ of the enclosing workspace."""
    here = Path(start or __file__).resolve()
    beside = here.parent.parent.parent / 'config'
    if (beside / 'profiles').is_dir():
        return beside
    for p in here.parents:
        cfg = p / 'src' / PACKAGE / 'config'
        if (p / 'install').is_dir() and (cfg / 'profiles').is_dir():
            return cfg
    return None


def share_config_dir() -> Path | None:
    try:
        from ament_index_python.packages import get_package_share_directory
        cfg = Path(get_package_share_directory(PACKAGE)) / 'config'
    except Exception:
        return None
    return cfg if (cfg / 'profiles').is_dir() else None


def profile_dir() -> Path | None:
    """Profile directory the command reads: the source tree first, so an edit applies before a rebuild."""
    cfg = source_config_dir() or share_config_dir()
    return cfg / 'profiles' if cfg is not None else None


def _profile_path(name: str, pdir: Path | None) -> str:
    if pdir is None or name.endswith(('.yaml', '.yml')) or os.sep in name:
        return name
    path = pdir / f'{name}.yaml'
    return str(path) if path.is_file() else name


def main(argv: list[str] | None = None) -> int:
    src = source_config_dir()
    pdir = profile_dir()
    ap = argparse.ArgumentParser(description='Write one MAVLink camera definition XML per profile and model variant.')
    ap.add_argument('profiles', nargs='*', help='profile names or paths; default every profile')
    ap.add_argument('--out', default=str(src / 'camera_definitions') if src is not None else None,
                    help='output directory; default config/camera_definitions of the source tree')
    args = ap.parse_args(argv)
    names = args.profiles or (sorted(p.stem for p in pdir.glob('*.yaml')) if pdir is not None else [])
    if not names:
        print(f'profiles  none found in {pdir or "the source tree or the package share"}. '
              'Name a profile path.', file=sys.stderr)
        return 1
    if args.out is None:
        print('output  no source tree found. Pass --out <dir>.', file=sys.stderr)
        return 1
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    failed = 0
    for name in names:
        source = _profile_path(name, pdir)
        try:
            profile = load_profile(source)
            files = [(Path(name).stem, profile)] + [(variant_stem(name, v), load_profile(source, model=v))
                                                    for v in profile.models if v != profile.model]
            written = [(stem, *definition(p)) for stem, p in files]
        except (OSError, ValueError) as e:
            print(f'{name}  {e}', file=sys.stderr)
            failed += 1
            continue
        for stem, xml, version in written:
            path = out / f'{stem}.xml'
            path.write_text(xml, encoding='utf-8')
            print(f'{path}  version {version}')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
