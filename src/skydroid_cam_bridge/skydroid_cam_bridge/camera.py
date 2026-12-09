"""This module drives a Skydroid camera over the TOP link: gimbal and camera commands, link state.

It covers every model with a TOP control port (C01, C01 Pro, C10, C10 Pro, C11, C12, C12 AI, C13, C14, C14 Pro, C20);
each profile names the tags its model answers.
"""

import collections
import contextlib
import dataclasses
import datetime
import inspect
import ipaddress
import logging
import math
import re
import socket
import threading
import time
from typing import Any, Callable

from skydroid_cam_bridge import address_change
from skydroid_cam_bridge import media
from skydroid_cam_bridge import profiles as profiles_module
from skydroid_cam_bridge import top_protocol as tp
from skydroid_cam_bridge.ai_channel import CALL_TIMEOUT_S as AI_CALL_TIMEOUT_S
from skydroid_cam_bridge.ai_channel import AiCommandError
from skydroid_cam_bridge.profiles import MAIN_STREAM, Profile, Setting, mount_limits
from skydroid_cam_bridge.profiles import validate
from skydroid_cam_bridge.transport import CONNECTED_WINDOW_S, Transport
from skydroid_cam_bridge.transport import TransportError
from skydroid_cam_bridge.vehicle_state import LOST as GLOBAL_LOST

WIRE_ANGLE_MAX_DEG = tp.ANGLE_LIMIT_CDEG / 100.0
AI_TAG = 'AI'
# Settings tag of a value the camera takes as text on its text link.
AT_TAG = 'AT'
# Light text of each profile at function, on then off.
AT_LIGHTS = {'led': ('AT+LED -e1', 'AT+LED -e0'), 'gimbal_led': ('AT+LED -t1', 'AT+LED -t0')}
COMPOSITE_TAGS = ('VOM', 'EXT', 'IQE', 'VID', 'AWB')
LENS_TAGS = ('VID', 'AWB')
IQE_FIELDS = ('style', 'hue', 'brightness', 'saturation', 'contrast',
              'sharpness')
COMPOSITE_DEFAULTS = {
    'VOM': {'flip_h': False, 'flip_v': False, 'fps': 30, 'gop': 30,
            'bitrate_kbps': 2048, 'enabled': True},
    'IQE': {'lens': 0, 'style': 1, 'hue': 127, 'brightness': 127,
            'saturation': 127, 'contrast': 127, 'sharpness': 127},
    'EXT': {'lid_correction': False, 'osd': True, 'led': False},
    'VID': {'main': '2k', 'secondary': None},
    'AWB': {'main': 'auto', 'secondary': None},
}
SETTING_FIELD_ALIASES = {'output_enabled': 'enabled'}
# VOM X10 0 stops the stream: every VOM write carries 1.
VIDEO_OUTPUT_ON = True
RETIRED_SETTINGS = {
    'video.output_enabled': 'video.output_enabled  not a setting. Leave it out of the request.',
    'thermal.lid_correction': 'thermal.lid_correction  not a setting. Use Correct thermal vignetting.',
    'attitude_stream_hz': 'attitude_stream_hz  not a setting. Leave it out of the request.',
    'video.allow_encoder_change': 'video.allow_encoder_change  not a setting. Leave it out of the request.',
}
AWB_NUDGES = {'plus': 'awb_plus', 'minus': 'awb_minus'}
SECONDARY_NONE = 'none'
AI_SETTING_METHODS = {
    'image.hdr': 'set_hdr',
    'stream.resolution': 'set_stream_resolution',
    'stream.encoding': 'set_stream_encoding',
    'ai.landing': 'set_landing',
}
# AI setting: the read method and the field of its reply that carries the value, None for the whole reply.
AI_SETTING_READS = {
    'image.hdr': ('read_hdr', None),
    'stream.resolution': ('read_stream', 'resolution'),
    'stream.encoding': ('read_stream', 'encoding'),
}
# A link with no stream or status tag is read at this age to stay connected.
KEEPALIVE_S = CONNECTED_WINDOW_S / 2
# The C11 answers MOD minutes late; VER answers first.
KEEPALIVE_TAGS = ('VER', 'MOD')
POLLED_TAGS = ('REC', 'SDC') + KEEPALIVE_TAGS

PTZ_ALIASES = {'top': 'up', 'mid': 'center', 'back_mid': 'center'}
# The TOP link has no follow or lock read: state follow_mode is the mode last sent, or the PTZ echo where one comes.
FOLLOW_MODES = ('follow', 'lock')
FOLLOW_TOGGLE = 'follow_lock_toggle'
# PTZ on these takes up, down and center only when the profile has no ptz_codes; stop goes out as GSP 0 alone.
PTZ_DIRECTION_ONLY_MODELS = frozenset({'c01', 'c01pro'})
PTZ_DIRECTION_CODES = ('up', 'down', 'center')
# A second frame of these repeats a toggle, a step, a calibration or a gimbal setup on the camera.
PTZ_ONCE = frozenset({
    'follow_lock_toggle', 'trim_x_plus', 'trim_x_minus', 'trim_y_plus',
    'trim_y_minus', 'trim_z_plus', 'trim_z_minus', 'trim_clear', 'calibrate',
    'hoist', 'inverted', 'calibrate_horizontal', 'calibrate_vertical',
})
PTZ_MOTION = frozenset({'up', 'down', 'left', 'right', 'center'})
POINT_DOWN_INVERTED = 'point down refused - mount inverted. Use Center gimbal or Point to angle.'
# Names ptz() refuses, each with the call that sends it.
PTZ_ELSEWHERE = {
    'hoist': 'set_mount', 'inverted': 'set_mount', 'calibrate': 'calibrate',
    'calibrate_horizontal': 'calibrate', 'calibrate_vertical': 'calibrate',
}
# The full calibration sends horizontal, then vertical once the gimbal moved for the horizontal step.
CALIBRATE_KINDS = {
    'calibrate': ('calibrate_horizontal', 'calibrate_vertical'), 'gyro': ('calibrate_horizontal', 'calibrate_vertical'),
    'horizontal': ('calibrate_horizontal',), 'vertical': ('calibrate_vertical',),
}
# Frames the core sends once on every surface: a second one repeats the action on the camera.
ONCE_TAGS = frozenset({'GDM', 'CAP', 'RTF', 'RST', 'IPV', 'GTW', 'DNS', 'BNS'})
TRIM_AXES = ('x', 'y', 'z')
TRIM_STEPS_MAX = 127
# gimbal.mount value: PTZ name it writes; the nose install writes the AI install angle instead.
MOUNTS = {'hoisted': 'hoist', 'inverted': 'inverted', 'nose': None}
MOUNT_WORDS = {'hoisted': 'Standard', 'inverted': 'Inverted', 'nose': 'Nose'}
# Profile mount_modes and ROS spell the hanging install standard.
MOUNT_OF_MODE = {'standard': 'hoisted', 'inverted': 'inverted', 'nose': 'nose'}
INSTALL_ANGLE_DEFAULT_DEG = 30.0
ZOOM_PRESET_NAMES = ('original', '0x', '1x', '2x', '3x', '4x')
ZOOM_PRESET_CODES = {n: tp.ZOOM_PRESETS[n] for n in ZOOM_PRESET_NAMES}
ZOOM_STEP_CODES = {d: tp.ZOOM_PRESETS[d] for d in ('in', 'out')}
LENS_CODES = {lens: tp.ZOOM_PRESETS[lens] for lens in ('tele', 'wide')}
# A zoom step below 70 is the wide lens.
TELE_FROM_STEP = 70
TELE_MODELS = ('C14',)
ZOOM_STALL_READS = 3
# Passes toward a zoom target that bring the step no closer before the miss is reported.
ZOOM_GOTO_CORRECTIONS = 2
# The camera drops steps sent faster than it zooms, and a read shows the step before the one in progress.
ZOOM_SETTLE_S = 0.2
ZOOM_REREAD_S = 0.03
ZOOM_TIMEOUT_S = 5.0
# A zoom lock lapses after this unless renewed, so a holder that stops renewing frees the zoom.
ZOOM_LOCK_TTL_S = 15.0
ZOOM_LOCK_TEXT = 'zoom refused - {reason}'
INSTALL_ANGLE_DEG = (20.0, 60.0)
# Reply waits; the stream settings and image quality tags take longer to answer.
REPLY_TIMEOUT_S = 2.5
TAG_TIMEOUT_S = {'VOM': 4.0, 'IQE': 3.0}
REPLY_RETRIES = 2
# Longest call, a frame group write: a read in both header cases, the write and its readback, (2 x 3 + 3 + 1) x 4 s.
CALL_BOUND_S = (3 * (REPLY_RETRIES + 1) + 1) * max(TAG_TIMEOUT_S.values())
# A second stream settings write restarts the encoder again.
WRITE_ONCE_TAGS = frozenset({'VOM'})
RANGE_POLL_S = 0.5
# A link drop inside this window after a mount change on a model that restarts is the restart.
RESTART_EXPECTED_S = 60.0
RESTART_NOTE = 'restarting after the mount change'
GAA_RESEND_S = 1.0
ATTITUDE_STALE_S = 1.0
TIM_RESEND_S = 30.0
BACKGROUND_RETRY_S = 1.0
LINK_RETRY_S = 1.0
# Gimbal frames go out at least 40 ms apart; a lost stop is resent.
RATE_FRAME_FLOOR_S = 0.04
# Float tolerance only; a frame early by more waits for the floor timer.
RATE_FLOOR_SLACK_S = 1e-6
# The C12 holds a rate about 130 ms after its frame, and the second frame of a pair less: two axes need 20 Hz.
RATE_HOLD_PERIOD_S = 0.05
RATE_HOLD_MAX_S = 1.0
STOP_REPEATS = 3
STOP_SPACING_S = 0.03
SLEW_DPS = 8.0
CALIBRATE_HOLD_S = 30.0
# Attitude change in a calibration hold that shows the step ran; the horizontal step pitches the gimbal down.
CALIBRATE_MOTION_DEG = 2.0
TRIM_SPACING_S = 0.04
GIMBAL_FAULTS = frozenset({'not_holding', 'protection', 'repeating_setup', 'no_attitude', 'boot_mode'})
# Gimbal watch thresholds: the settle rule and the fault rules.
SETTLE_RATE_DPS = 2.0
SETTLE_QUIET_S = 3.0
SETUP_TIMEOUT_S = 120.0
GW_LINK_UP_QUIET_S = 10.0
GW_ROLL_DEG = 1.0
GW_ROLL_S = 1.0
GW_ROLL_PITCH_MAX_DEG = 80.0
GW_RANGE_MARGIN_DEG = 5.0
GW_RANGE_MIN_DEG = 95.0
GW_RANGE_S = 0.5
GW_FAST_DPS = 100.0
GW_FAST_QUIET_S = 3.0
GW_FAST_CHECK_S = 2.0
GW_FAST_AWAY_DEG = 10.0
GW_NO_ATTITUDE_S = 3.0
GW_REPEAT_ONSETS = 3
GW_REPEAT_WINDOW_S = 30.0
GW_CLEAR_S = 5.0
GW_CLEAR_AFTER_REPEAT_S = 15.0
PGM_FRESH_S = 3.0
# A failed action with the same text inside this window updates the time only.
ERROR_REPEAT_S = 5.0
LINK_LOSS_REPORT_S = 10.0
# A motion the camera never answers counts as failed when the attitude has not moved toward its target by then.
MOTION_CHECK_EXTRA_S = 2.0
MOTION_CHECK_MIN_DEG = 2.0
MOTION_TOWARD_DEG = 1.0
# A C12 sent to an angle stops up to 2.8 deg past or short of it and drifts back by itself; a larger miss is reported.
MOTION_OFF_TARGET_DEG = 3.0
# Tags whose write the camera answers and whose value it reads back.
READ_BACK_TAGS = frozenset({'VOM', 'IQE', 'EXT', 'IMG', 'VID', 'AWB'}) | tp.THERMAL_TAGS
# The C12 answers a palette read with 00 for up to 0.8 s after a palette write.
READ_BACK_SETTLE_S = {'IMG': 2.0}
READ_BACK_POLL_S = 0.15
# A connect read that never answers stops after this many silent tries in each header case.
BACKGROUND_TRIES_PER_CASE = 2
# Background job name of the install angle read on the AI channel.
AI_ANGLE_JOB = 'install angle'
_GIMBAL_BOOT_RE = re.compile(r'-b(?P<b>\d)')
# Sources whose follow mode is not saved to the camera file.
BRANCH_SOURCES = ('ros', 'mavlink')
# Plain words for the calls a refusal names.
REQUIRE_WORDS = {
    'set_angle': 'angle command', 'stop_motion': 'stop', 'move_relative': 'relative move', 'zoom_preset': 'zoom',
    'read_zoom': 'zoom', 'zoom_step': 'zoom', 'zoom_to_step': 'zoom', 'zoom_goto': 'zoom', 'set_lens': 'lens choice',
    'set_rate': 'rate command', 'set_network': 'address change', 'set_mount': 'mount', 'set_ranging': 'range',
    'track_point': 'point tracking', 'measure_range': 'range', 'attitude_stream': 'attitude stream',
    'network_reset': 'network reset', 'trim_clear': 'trim clear', 'sync_time': 'clock sync', 'point_down': 'point down',
    'center': 'center',
}
EXPOSURE_POLL_HZ = 5.0
ZOOM_CONTINUOUS_HZ = 25.0
ZOOM_CMD_TIMEOUT_S = 0.5
WORKER_TICK_S = 0.02
WORKER_WAIT_MIN_S = 0.001
# The C11 enable chain is two frames, each allowed one resend.
AI_ENABLE_ACK_S = 2 * AI_CALL_TIMEOUT_S
AI_RESULT_KEYS = ('x0', 'y0', 'x1', 'y1', 'confidence')
# A target list or landing result older than this is no current result.
AI_RESULT_FRESH_S = 1.0
TRACK_IDLE = {'state': 'idle', 'mode': '', 'x': math.nan, 'y': math.nan,
              'source': ''}
RECORDING_DEFAULTS = {'card': True, 'host': False, 'folder': '~/skydroid_media',
                      'max_mb': 0, 'segment_s': 0, 'format': 'mp4',
                      'min_free_mb': 500, 'streams': []}
TARGET_ON, TARGET_OFF = 'on', 'off'
TARGET_REFUSED, TARGET_ABSENT = 'refused', 'absent'
RECORD_TARGETS = ('card', 'host')
NO_CARD_REFUSAL = ('card refused - no card. '
                   'Insert a card or record to System storage.')
NO_TARGET_REFUSAL = ('record refused - Camera SD card and System storage '
                     'off. Turn one of them on.')
PHOTO_OK = TARGET_ON
NO_PHOTO_TARGET_REFUSAL = ('capture refused - Camera SD card and System '
                           'storage off. Turn one of them on.')
PHOTO_NO_CARD_REFUSAL = ('card refused - no card. '
                         'Insert a card or take the photo to System storage.')
HOST_PHOTO_REFUSED = 'System storage photo refused - '
HOST_RECORD_REFUSED = 'System storage recording refused - '
MAINTENANCE_WORDS = {'reboot': 'reboot', 'network_reset': 'network reset', 'set_network': 'address change'}
PITCH_RATE_ONLY = 'angle setpoint refused - pitch rate only on {model}. Send a pitch rate, or up, center or down.'
AI_WORDS = {'set_install_angle': 'install angle', 'ai_enable': 'AI enable',
            'zoom_to_step': 'zoom', 'zoom_goto': 'zoom', 'track_rect': 'tracking', 'track_index': 'tracking by index',
            'stop_tracking': 'stop tracking', 'capture': 'geotagged photo', 'image.hdr': 'Visible sensor mode',
            'stream.resolution': 'Visible stream resolution', 'stream.encoding': 'Visible stream encoding'}


def targets_text(targets, names=None) -> str:
    """'card on, host off' from state recording_targets, each target as names spells it; '' without targets."""
    if not isinstance(targets, dict):
        return ''
    names = names or {}
    text = ', '.join(f'{names.get(t, t)} {targets.get(t, TARGET_ABSENT)}' for t in RECORD_TARGETS)
    refusal = str(targets.get('refusal') or '')
    return f'{text}. {refusal}' if refusal else text


def photo_text(result, names=None) -> str:
    """'card on, host on <file>' of the targets a capture() result took, each as names spells it; '' without one."""
    if not isinstance(result, dict):
        return ''
    names = names or {}
    parts = []
    for t in RECORD_TARGETS:
        value = result.get(t, TARGET_ABSENT)
        if value in (TARGET_ABSENT, TARGET_OFF):
            continue
        file = str(result.get('host_file') or '') if t == 'host' and value == PHOTO_OK else ''
        parts.append(f'{names.get(t, t)} {value}' + (f' {file}' if file else ''))
    text = ', '.join(parts)
    refusal = str(result.get('refusal') or '')
    return f'{text}. {refusal}' if refusal and text else (refusal or text)


class UnsupportedError(Exception):
    """Command the camera model lacks."""


class RefusedError(UnsupportedError):
    """Command refused by a node setting or the camera state."""


def _name_for_code(table: dict, data: str) -> str | None:
    try:
        value = int(data, 16)
    except ValueError:
        return None
    for name, code in table.items():
        try:
            if int(code, 16) == value:
                return name
        except ValueError:
            continue
    return None


def _name_for_char(table: dict, ch: str) -> str | None:
    for name, code in table.items():
        if code[-1:].upper() == ch.upper():
            return name
    return None


def _field_of(setting: Setting) -> str:
    field = setting.name.rsplit('.', 1)[-1]
    if setting.tag in LENS_TAGS:
        return 'secondary' if field.endswith('_secondary') else 'main'
    return SETTING_FIELD_ALIASES.get(field, field)


def _flag(v) -> bool:
    if isinstance(v, str):
        return v.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(v)


def _finite(v) -> bool:
    return (isinstance(v, (int, float)) and not isinstance(v, bool)
            and math.isfinite(v))


def _dotted(values, prefix: str = '') -> dict:
    """{'video.fps': 25} from {'video': {'fps': 25}} or from itself; anything but a mapping is empty."""
    if not isinstance(values, dict):
        return {}
    out: dict = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            out.update(_dotted(value, f'{name}.'))
        else:
            out[name] = value
    return out


def mount_choices(profile) -> tuple:
    """gimbal.mount values the model offers, the first its default."""
    modes = getattr(profile, 'mount_modes', None) or ()
    return tuple(MOUNT_OF_MODE[m] for m in modes if m in MOUNT_OF_MODE)


def _answer(frame) -> str:
    """'PTZ 09' of a reply frame: the tag and data the camera answered."""
    return f'{frame.tag} {frame.data}'.rstrip()


_ANSWER_COUNT = re.compile(r' x(?P<count>\d+)$')


def answer_text(answer: str) -> str:
    """'camera confirmed', or 'camera confirmed 3 steps' of a repeated answer; the reply frame is not named."""
    m = _ANSWER_COUNT.search(answer)
    return f'camera confirmed {m.group("count")} steps' if m else 'camera confirmed'


def _unit(name: str) -> str:
    for suffix, unit in (('_kbps', 'kbit/s'), ('_hz', 'Hz'), ('_s', 's'),
                         ('_deg', 'deg')):
        if name.endswith(suffix):
            return unit
    return ''


class GimbalWatch:
    """Gimbal state from the attitude samples: holding, the faults, calibrating and settling.

    The caller holds its own lock around every call; each call returns the (event, detail) pairs to act on.
    """

    def __init__(self, roll_held: bool = False, pitch_limit_abs: float = 90.0, feedback: bool = True):
        self.roll_held = bool(roll_held)
        self.pitch_limit_abs = float(pitch_limit_abs)
        self.feedback = bool(feedback)
        self.mode = 'normal'
        self.mode_since = -math.inf
        self.calib_until = -math.inf
        self.calib_from: tuple | None = None
        self.calib_moved = 0.0
        self.calib_tag = None
        self.setup_reason = ''
        self.fault = ''
        self.fault_since = -math.inf
        self.quiet_since: float | None = None
        self.onsets: collections.deque = collections.deque()
        self.suppress_until = -math.inf
        self.last_sample: float | None = None
        self.last_pitch: float | None = None
        self.pitch_rate = 0.0
        self.roll_bad_since: float | None = None
        self.range_bad_since: float | None = None
        self.fast: tuple | None = None
        self.last_motion = -math.inf
        self.settle_since: float | None = None
        self.reported = ''
        self.reported_at = -math.inf
        self.boot_mode = False

    def range_threshold(self) -> float:
        return max(GW_RANGE_MIN_DEG, self.pitch_limit_abs + GW_RANGE_MARGIN_DEG)

    def state(self, now: float) -> str:
        if not self.feedback:
            return 'boot_mode' if self.boot_mode else ''
        if self.boot_mode:
            return 'boot_mode'
        if self.reported and now - self.reported_at < PGM_FRESH_S:
            return 'holding' if self.reported == 'normal' else self.reported
        if self.mode in ('calibrating', 'settling'):
            return self.mode
        return self.fault or 'holding'

    def left_s(self, now: float) -> float | None:
        if self.mode == 'calibrating':
            return max(0.0, self.calib_until - now)
        return None

    def link_up(self, now: float) -> None:
        self.suppress_until = now + GW_LINK_UP_QUIET_S
        self.calib_from = None
        self.last_sample = None
        self.last_pitch = None
        self.fast = None
        self.roll_bad_since = self.range_bad_since = None

    def motion(self, now: float) -> None:
        self.last_motion = now

    def start_setup(self, now: float, reason: str) -> list:
        self.mode, self.mode_since, self.setup_reason = 'settling', now, reason
        self.settle_since = None
        self.fault = ''
        self.onsets.clear()
        return [('state', self.mode)]

    def start_calibration(self, now: float, hold_s: float, tag=None) -> list:
        """tag comes back with a calibration_idle event."""
        self.mode, self.mode_since, self.setup_reason = 'calibrating', now, 'calibration'
        self.calib_until = now + float(hold_s)
        self.calib_from = None
        self.calib_moved = 0.0
        self.calib_tag = tag
        self.settle_since = None
        return [('state', self.mode)]

    def end_setup(self) -> list:
        """Ends a calibration or setup without a settle, on a model without attitude feedback."""
        if self.mode == 'normal':
            return []
        self.mode = 'normal'
        return [('settled', self.setup_reason)]

    def report(self, now: float, status: str) -> list:
        """A state the camera reported itself; it takes precedence over the watch while fresh."""
        before = self.reported if now - self.reported_at < PGM_FRESH_S else ''
        self.reported, self.reported_at = status, now
        if status == before:
            return []
        out = [('state', status)]
        if status in GIMBAL_FAULTS:
            out.append(('fault', (status, 'reported by the camera')))
        return out

    def set_boot_mode(self, on: bool) -> list:
        if bool(on) == self.boot_mode:
            return []
        self.boot_mode = bool(on)
        return [('fault', ('boot_mode', 'gimbal version reply boot flag 1'))] if on else [('state', 'holding')]

    def sample(self, now: float, yaw: float, pitch: float, roll: float) -> list:
        out: list = []
        prev = self.last_pitch
        if self.last_sample is not None and prev is not None and now > self.last_sample:
            self.pitch_rate = (pitch - prev) / (now - self.last_sample)
        else:
            self.pitch_rate = 0.0
        self.last_sample, self.last_pitch = now, pitch
        if self.mode == 'calibrating':
            if self.calib_from is None:
                self.calib_from = (yaw, pitch, now)
            else:
                turn = abs(yaw - self.calib_from[0]) % 360.0
                self.calib_moved = max(self.calib_moved, min(turn, 360.0 - turn), abs(pitch - self.calib_from[1]))
            if now < self.calib_until:
                return out
            # Samples over half the hold or more; after a link gap the motion is unknown and the settle decides.
            watched = now - self.calib_from[2] >= (self.calib_until - self.mode_since) / 2.0
            if watched and self.calib_moved < CALIBRATE_MOTION_DEG:
                self.mode = 'normal'
                return [('calibration_idle', self.calib_tag), ('state', 'holding')]
            self.mode, self.mode_since, self.settle_since = 'settling', now, None
            out.append(('state', 'settling'))
        active = self._conditions(now, pitch, roll, pitch if prev is None else prev)
        if self.mode == 'settling':
            calm = not active and abs(self.pitch_rate) < SETTLE_RATE_DPS
            if not calm:
                self.settle_since = None
            elif self.settle_since is None:
                self.settle_since = now
            if self.settle_since is not None and now - self.settle_since >= SETTLE_QUIET_S:
                self.mode = 'normal'
                self.fault, self.quiet_since = '', now
                self.onsets.clear()
                out.append(('settled', self.setup_reason))
                out.append(('state', 'holding'))
            elif now - self.mode_since >= SETUP_TIMEOUT_S:
                self.mode = 'normal'
                out += self._onset(now, 'repeating_setup',
                                   f'not settled {SETUP_TIMEOUT_S:.0f} s after the {self.setup_reason}', force=True)
            return out
        if now < self.suppress_until:
            return out
        for kind, detail in active:
            out += self._onset(now, kind, detail)
        if active:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = now
        out += self._clear(now)
        return out

    def _conditions(self, now: float, pitch: float, roll: float, prev_pitch: float) -> list:
        active = []
        if self.roll_held and abs(roll) >= GW_ROLL_DEG and abs(pitch) <= GW_ROLL_PITCH_MAX_DEG:
            if self.roll_bad_since is None:
                self.roll_bad_since = now
            if now - self.roll_bad_since >= GW_ROLL_S:
                active.append(('not_holding', f'roll {roll:.1f} deg for {now - self.roll_bad_since:.1f} s, '
                                              f'limit {GW_ROLL_DEG:g} deg'))
        else:
            self.roll_bad_since = None
        if abs(pitch) >= self.range_threshold():
            if self.range_bad_since is None:
                self.range_bad_since = now
            if now - self.range_bad_since >= GW_RANGE_S:
                active.append(('protection', f'pitch {pitch:.1f} deg for {now - self.range_bad_since:.1f} s, '
                                             f'limit {self.range_threshold():g} deg'))
        else:
            self.range_bad_since = None
        if (self.fast is None and abs(self.pitch_rate) >= GW_FAST_DPS
                and now - self.last_motion >= GW_FAST_QUIET_S):
            self.fast = (now, prev_pitch)
        if self.fast is not None and now - self.fast[0] >= GW_FAST_CHECK_S:
            start_pitch = self.fast[1]
            self.fast = None
            if abs(pitch - start_pitch) >= GW_FAST_AWAY_DEG and now - self.last_motion >= GW_FAST_QUIET_S:
                active.append(('not_holding', f'pitch moved {pitch - start_pitch:.1f} deg with no command, '
                                              f'limit {GW_FAST_AWAY_DEG:g} deg'))
        return active

    def _onset(self, now: float, kind: str, detail: str, force: bool = False) -> list:
        if self.fault == kind or (self.fault == 'repeating_setup' and not force):
            return []
        self.onsets.append(now)
        while self.onsets and now - self.onsets[0] > GW_REPEAT_WINDOW_S:
            self.onsets.popleft()
        if kind != 'no_attitude' and len(self.onsets) >= GW_REPEAT_ONSETS:
            kind, detail = 'repeating_setup', f'{len(self.onsets)} faults in {GW_REPEAT_WINDOW_S:.0f} s'
        self.fault, self.fault_since = kind, now
        self.quiet_since = None
        return [('fault', (kind, detail)), ('state', kind)]

    def _clear(self, now: float) -> list:
        if not self.fault or self.quiet_since is None:
            return []
        need = GW_CLEAR_AFTER_REPEAT_S if self.fault == 'repeating_setup' else GW_CLEAR_S
        if now - self.quiet_since < need:
            return []
        took = now - self.fault_since
        self.fault = ''
        return [('cleared', took), ('state', 'holding')]

    def tick(self, now: float, answering: bool) -> list:
        """The no-attitude fault and the calibration hold of a model without attitude feedback."""
        out: list = []
        if self.mode == 'calibrating' and now >= self.calib_until and not self.feedback:
            out += self.end_setup()
        if not self.feedback or self.mode != 'normal' or now < self.suppress_until:
            return out
        last = self.last_sample
        if last is not None and now - last >= GW_NO_ATTITUDE_S and answering:
            out += self._onset(now, 'no_attitude', f'no attitude for {now - last:.1f} s, limit {GW_NO_ATTITUDE_S:g} s')
        if self.fault and self.fault != 'no_attitude' and last is not None and now - last >= GW_NO_ATTITUDE_S:
            self.quiet_since = None
        return out


class CameraGimbalPort:
    """pointer.GimbalPort over a SkydroidCamera; angle frames go out once."""

    # stop() already sends the stop set STOP_REPEATS times.
    stop_repeats = STOP_REPEATS

    def __init__(self, camera: 'SkydroidCamera'):
        self._camera = camera

    @property
    def limits(self) -> dict:
        """Ground-relative limits of the mount in use, with the profile's speed limits."""
        return self._camera.limits

    @property
    def axes(self) -> tuple:
        return tuple(self._camera.profile.axes)

    @property
    def rate_unit_dps(self) -> float:
        return float(self._camera.rate_unit_dps)

    @property
    def has_angle_command(self) -> bool:
        return self._camera._supported('GAM', 'GAY', 'GAP')

    @property
    def has_attitude_feedback(self) -> bool:
        return self._camera._has_attitude_feedback()

    def set_rate(self, yaw_dps: float, pitch_dps: float) -> bool:
        if not self._camera.has_axis('yaw'):
            yaw_dps = 0.0
        return self._camera.set_rate(yaw_dps, pitch_dps)

    def set_angle(self, yaw_deg, pitch_deg, speed: int):
        if not self._camera.has_axis('yaw'):
            yaw_deg = None
        return self._camera._angle(yaw_deg, pitch_deg, int(speed), retries=0)

    def stop(self) -> bool:
        return self._camera.stop_motion()

    def on_attitude(self, cb) -> None:
        self._camera.on_attitude(cb)


def variant_profile(profile, model: str):
    """The profile a model reply runs on: the variant of the profile's file the reply names, else profile itself.

    A profile whose model string is not one of its file's runs as it is.
    """
    key = profiles_module.variant_key
    models = tuple(getattr(profile, 'models', None) or ())
    if len(models) < 2:
        return profile
    keys = {key(m) for m in models}
    want = key(model)
    if not want or want == key(profile.model) or want not in keys or key(profile.model) not in keys:
        return profile
    return profiles_module.load_profile(profiles_module.profile_for_model(models[0]), model=model)


def _call_accepting(fn: Callable, *args, **kwargs):
    """fn(*args, **kwargs) without the keyword arguments fn does not declare."""
    try:
        params = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return fn(*args, **kwargs)
    if any(p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values()):
        return fn(*args, **kwargs)
    return fn(*args, **{k: v for k, v in kwargs.items() if k in params})


class SkydroidCamera:
    """One camera; angles in degrees with TOP signs (yaw right, pitch up positive), rates in deg/s."""

    def __init__(self, name: str, profile: Profile, ip: str,
                 port: int | None = None, transport_kind: str | None = None,
                 camera_port: int | None = None,
                 camera_transport_kind: str | None = None, logger=None,
                 header_fallback: bool = True, local_port: int | None = None):
        self.name = name
        self.profile = profile
        # The profile as configured; a model reply may run the camera on a variant of its file.
        self.base_profile = profile
        self._model_applied = ''
        self.ip = ip
        self.port = port if port is not None else profile.port
        self.local_port = int(local_port or 0)
        self.transport_kind = transport_kind or profile.transport_kind
        if camera_port is None:
            camera_port = profile.camera_port
        if camera_transport_kind is None:
            camera_transport_kind = profile.camera_transport_kind
        self.split = (camera_port is not None
                      or camera_transport_kind is not None)
        self.camera_port = (int(camera_port) if camera_port is not None
                            else self.port)
        self.camera_transport_kind = (camera_transport_kind
                                      or self.transport_kind)
        self.logger = logger or logging.getLogger(
            f'skydroid_cam_bridge.{name}')
        self.timeout = REPLY_TIMEOUT_S
        self.tag_timeouts = dict(TAG_TIMEOUT_S)
        self.retries = REPLY_RETRIES
        self.slew_dps = SLEW_DPS
        self.header_fallback = bool(header_fallback)
        self.rate_unit_dps = float(getattr(profile, 'rate_unit_dps', 0.5))
        self.zoom_step_max = int(getattr(profile, 'zoom_step_max', 0) or 0)
        self.zoom_factor = getattr(profile, 'zoom_factor', None)
        self.mount = (mount_choices(profile) or ('hoisted',))[0]
        self.geotag_on_camera = False
        # The MAVLink branch vehicle state: the photo geotag position and the armed flag.
        self.vehicle = None
        # The nose install angle last set; state install_angle_deg holds the value the camera reports.
        self.install_angle_deg: float | None = None
        self.calibrate_hold_s = CALIBRATE_HOLD_S
        self._ranging = False
        self.zoom_continuous_hz = ZOOM_CONTINUOUS_HZ
        self.zoom_cmd_timeout_s = ZOOM_CMD_TIMEOUT_S
        self._transport: Transport | None = None
        self._camera_transport: Transport | None = None
        # State lock only: never held while waiting on the camera.
        self._lock = threading.RLock()
        self._wire_locks: dict[int, threading.Lock] = {}
        self._attitude_cbs: list[Callable] = []
        self._event_cbs: list[Callable] = []
        self._fields: dict[str, dict] = {}
        # Stream values written on a model without a VOM readback; each VOM read shows them over the stale ones.
        self._vom_written: dict[str, Any] = {}
        self._ai_settings: dict[str, Any] = {}
        # Setting values set on any surface, as the camera file keeps them; a connect never writes them.
        self._saved: dict[str, Any] = {}
        self._header_case: dict[str, bool] = {}
        self._at_settings: dict[str, Any] = {}
        self._sdc_data = tp.SD_CAPACITY_REQUEST
        self.recording = dict(RECORDING_DEFAULTS)
        self._host_recorder = None
        self._sd_known = False
        self._card_refusal = ''
        self._targets: dict = {
            'card': TARGET_OFF, 'host': TARGET_OFF, 'host_file': '',
            'refusal': '', 'host_dir_used_mb': 0.0,
            'host_dir_max_mb': float(RECORDING_DEFAULTS['max_mb'])}
        # Result of the last photo per target: on, refused, or off for a target it did not take.
        self._photo: dict = {'card': TARGET_OFF, 'host': TARGET_OFF,
                             'host_file': '', 'host_files': [], 'refusal': ''}
        self._state: dict = {
            'connected': False, 'model': '', 'firmware': '', 'hardware': '',
            'gimbal_version': '', 'uid': '', 'ip': '', 'gateway': '',
            'yaw': math.nan, 'pitch': math.nan, 'roll': math.nan,
            'attitude_valid': False, 'exposure_us': -1,
            'recording': False, 'recording_since_mono': None,
            'sd_present': False, 'sd_total_mb': 0, 'sd_free_mb': 0,
            'zoom_step': -1, 'zoom_factor': math.nan, 'lens': '',
            'range_m': math.nan, 'image_count': 0,
            'interval_active': False, 'interval_s': 0.0,
            'tracking': dict(TRACK_IDLE), 'follow_mode': '',
            'follow_mode_source': '', 'follow_mode_reported': False,
            'mount': self.mount, 'calibrating': False,
            'install_angle_deg': math.nan, 'last_error': '',
            'last_error_kind': '', 'last_error_unix': math.nan, 'last_error_source': '',
            'gimbal_state_reported': False,
            'time_synced_unix': math.nan,
            'identity': {}, 'pin_offer': '', 'collision': None, 'follow_offer': None,
            'ranging': False,
        }
        if self._follow_offered():
            # The camera boots in Follow; the mode shows as the default until a surface sets one.
            self._state.update(follow_mode='follow', follow_mode_source='default')
        self._watch = GimbalWatch(bool(getattr(profile, 'roll_held', False)), self._pitch_limit_abs(),
                                  self._has_attitude_feedback())
        self._watch_state = self._watch.state(time.monotonic())
        self._watch_since = time.monotonic()
        self._unread: set[str] = set()
        self._bg_fails: dict[str, int] = {}
        self._target_since: dict[str, float] = {}
        self._lost_at: float | None = None
        self._loss_reported = False
        self._journaled: set[str] = set()
        self._unsolicited: set[str] = set()
        self._motion_checks: list[dict] = []
        self._calib_seq = 0
        self._calib_steps: list[str] = []
        self._calib_kind = 'calibrate'
        self._last_action_error: tuple = ('', -math.inf)
        self._attitude_time: float | None = None
        self._gac_logged = False
        self._ever_up = False
        self._link_start = -math.inf
        self._tim_sent = -math.inf
        # True once that frame went out on the current link-up.
        self._gaa_this_link = False
        self._tim_this_link = False
        self._tim_wall: float | None = None
        self._no_clock_logged = False
        self._rate_lock = threading.Lock()
        self._rate_sent = -math.inf
        self._rate_pending: tuple | None = None
        self._rate_timer: threading.Timer | None = None
        self._rate_ok = True
        self._motion_seq = 0
        # (motion seq, yaw units, pitch units, end time) of the rate a set_rate hold resends.
        self._hold: tuple | None = None
        self._hold_thread: threading.Thread | None = None
        self._zoom_read_due = False
        self._bg_jobs: dict[str, Callable[[], Any]] = {}
        self._bg_next: dict[str, float] = {}
        self._bg_logged: set[str] = set()
        self._bg_thread: threading.Thread | None = None
        self._tls = threading.local()
        self._link_down = True
        self._reported_up: bool | None = None
        self._initialized = False
        self._applied: dict[str, Any] = {}
        self._await_gac = False
        self._gaa_sent = -math.inf
        self._tim_due = False
        self._streams_alive: dict[str, bool] = {}
        self._interval: dict | None = None
        self._zoom_dir = 0
        self._zoom_cmd_time = -math.inf
        self._zoom_next = 0.0
        self._zoom_goal: int | None = None
        self._zoom_est: int | None = None
        self._zoom_check: int | None = None
        self._zoom_fixes = 0
        self._zoom_settle_at: float | None = None
        self._zoom_seen: int | None = None
        self._zoom_dist = 0
        self._zoom_source = ''
        self._zoom_sent_at = -math.inf
        # Counts zoom commands from every surface; a blocking zoom_to_step ends when it moves on.
        self._zoom_seq = 0
        self._zoom_lock_reason = ''
        self._zoom_lock_until = 0.0
        self._exposure_next = 0.0
        self._range_next = 0.0
        self._restart_until = -math.inf
        # Lens of the last set_lens, '' before one.
        self._lens_chosen = ''
        self._ai = None
        self._ai_up = False
        # Newest AI target list and landing result, each with its arrival time.
        self._ai_targets: tuple = (-math.inf, [])
        self._ai_landing: tuple = (-math.inf, None)
        self._calibrate_timer: threading.Timer | None = None
        self._worker: threading.Thread | None = None
        self._stop_evt = threading.Event()
        self._port = CameraGimbalPort(self)
        self._readdress_lock = threading.Lock()

    def start(self) -> None:
        self._open_transports()
        self._stop_evt.clear()
        self._initialize()
        self._worker = threading.Thread(target=self._work,
                                        name=f'camera-{self.name}',
                                        daemon=True)
        self._worker.start()
        self._bg_thread = threading.Thread(target=self._background,
                                           name=f'camera-{self.name}-reads',
                                           daemon=True)
        self._bg_thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        for attr in ('_worker', '_bg_thread', '_hold_thread'):
            thread = getattr(self, attr)
            setattr(self, attr, None)
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=3.0)
        for attr in ('_calibrate_timer', '_rate_timer'):
            timer = getattr(self, attr)
            setattr(self, attr, None)
            if timer is not None:
                timer.cancel()
        if self._transport is None:
            return
        for t in self._transports():
            t.stop()
        self._transport = None
        self._camera_transport = None
        with self._lock:
            self._link_down = True
            self._initialized = False
            self._state['attitude_valid'] = False
            self._interval = None
            self._state['interval_active'] = False
            self._zoom_dir = 0
            self._zoom_goal = None
            self._zoom_est = None
            self._zoom_check = self._zoom_settle_at = None

    def _open_transports(self) -> None:
        transport = Transport(self.ip, self.port, self.transport_kind, timeout=self.timeout, retries=self.retries,
                              local_port=self.local_port)
        camera_transport = transport
        if self.split:
            camera_transport = Transport(self.ip, self.camera_port, self.camera_transport_kind, timeout=self.timeout,
                                         retries=self.retries)
        self._transport, self._camera_transport = transport, camera_transport
        for t in self._transports():
            t.on_unsolicited(self._on_frame)
            t.start()

    def readdress(self, ip: str) -> bool:
        """Moves the link to ip: the transports reopen there and the link-up frames go out; False on the current ip."""
        address = str(ipaddress.IPv4Address(str(ip).strip()))
        with self._readdress_lock:
            with self._lock:
                previous = self.ip
                if address == previous:
                    return False
                self.ip = address
                self._state['ip'] = address
            if self._transport is None:
                return True
            for t in self._transports():
                t.stop()
            # The old sockets close first: a fixed top.local_port binds again on the new transport.
            self._open_transports()
            self._link_note(f'moved to {address}', f'link  moved to {address}, was {previous}')
            self._initialize(new_link=True)
        return True

    def set_identity(self, record: dict, pin_offer: str = '') -> None:
        """The identity record the bridge keeps for this camera, shown in the state as identity and pin_offer."""
        record = dict(record or {})
        with self._lock:
            self._state['identity'] = record
            self._state['pin_offer'] = str(pin_offer or '')

    def set_collision(self, collision: dict | None) -> None:
        """Another unit answering at this camera's address, {ip, model, uid, ...}, or None; shown as collision."""
        with self._lock:
            self._state['collision'] = dict(collision) if collision else None

    def set_follow_offer(self, offer: dict | None) -> None:
        """This camera found at another address, {ip, port, ...}, or None; shown as follow_offer."""
        with self._lock:
            self._state['follow_offer'] = dict(offer) if offer else None

    def _transports(self) -> list[Transport]:
        out = []
        for t in (self._transport, self._camera_transport):
            if t is not None and all(t is not o for o in out):
                out.append(t)
        return out

    def _transport_for(self, frame: tp.Frame) -> Transport | None:
        if frame.dst == tp.GIMBAL:
            return self._transport
        return self._camera_transport

    def _monitored(self) -> list[Transport]:
        """Transports with periodic traffic; without any, both are judged."""
        if self._camera_transport is self._transport:
            return self._transports()
        out = []
        if self._up_on_gac() and self._transport is not None:
            out.append(self._transport)
        if (self._supported(*POLLED_TAGS)
                and self._camera_transport is not None):
            out.append(self._camera_transport)
        return out or self._transports()

    def _initialize(self, new_link: bool = False) -> None:
        """Sends GAA and TIM without waiting on a reply and queues the reads."""
        now = time.monotonic()
        with self._lock:
            self._link_start = now
            self._gac_logged = False
            # A link the receive thread brought up keeps the frames its link-up claimed.
            if self._link_down or new_link:
                self._gaa_this_link = self._tim_this_link = False
            # A camera lost after its link-up gets GAA and TIM when it returns: frames sent while it is away are lost.
            gaa, tim = self._claim_link_frames(now) if new_link or self._reported_up is not False else (False, False)
            self._initialized = True
        if gaa:
            self._send_attitude_rate(now)
        if tim:
            self._send_time(now)
        elif not self._supported('TIM') and not self._no_clock_logged:
            self._no_clock_logged = True
            self.logger.info(f'TIM  absent on {self.profile.model}')
        self._queue_background()

    def _claim_link_frames(self, now: float) -> tuple[bool, bool]:
        """GAA and TIM this link still lacks, claimed under the caller's lock with their send times stamped."""
        gaa = self._supported('GAA') and not self._gaa_this_link
        tim = self._supported('TIM') and not self._tim_this_link
        # The worker reads the send times without the lock once _initialized is True: a stale one resends.
        if gaa:
            self._gaa_this_link, self._gaa_sent = True, now
        if tim:
            self._tim_this_link, self._tim_sent = True, now
        return gaa, tim

    def _send_attitude_rate(self, now: float) -> None:
        rate = int(self._attitude_rate())
        if self._send(tp.attitude_stream(rate)):
            with self._lock:
                self._gaa_sent = now
                self._gaa_this_link = True

    def _send_time(self, now: float) -> None:
        wall = time.time()
        # The receive thread can handle the echo before _send returns, so the wall time is in place first.
        with self._lock:
            prior, self._tim_wall = self._tim_wall, wall
        if self._send(tp.time_set(datetime.datetime.fromtimestamp(wall))):
            self._tim_sent = now
            with self._lock:
                self._tim_this_link = True
            return
        with self._lock:
            if self._tim_wall == wall:
                self._tim_wall = prior

    def _tim_accepted(self) -> None:
        with self._lock:
            if self._tim_wall is not None:
                self._state['time_synced_unix'] = self._tim_wall
                self._tim_wall = None

    def _up_on_gac(self) -> bool:
        """True when the link counts as up on the first GAC, not on the first reply."""
        return self._supported('GAA') and self._attitude_rate() > 0

    def _queue_background(self) -> None:
        jobs: dict[str, Callable[[], Any]] = {}
        if self._supported('VER'):
            jobs['VER'] = self._read_version
        if self._supported('MOD'):
            jobs['MOD'] = self._read_model
        if self._supported('HWV'):
            jobs['HWV'] = self._read_hardware
        if self.gimbal_version_readable():
            jobs['gimbal version'] = self.read_gimbal_version
        for s in self.profile.settings.values():
            if s.tag not in jobs and s.tag != AI_TAG and self._supported(s.tag):
                jobs[s.tag] = lambda t=s.tag: self._link_read(t)
        if self._supported('DZM') and self._zoom_steps():
            jobs['DZM'] = self._read_zoom
        if self._supported('REC'):
            jobs['REC'] = self._read_record_status
        if self._supported('SDC'):
            jobs['SDC'] = self._read_sd
        if self._supported('UID'):
            jobs['UID'] = self._read_uid
        with self._lock:
            gateway = self._state['gateway']
        if self._supported('GTW') and not gateway:
            jobs['GTW'] = lambda: self._read_address('GTW')
        self._queue_jobs(jobs)

    def _queue_jobs(self, jobs: dict) -> None:
        with self._lock:
            for name, fn in jobs.items():
                self._bg_jobs[name] = fn
                self._bg_next[name] = 0.0
                # A read queued again gets its full tries in each header case.
                self._bg_fails.pop(name, None)

    def _background(self) -> None:
        self._tls.background = True
        while not self._stop_evt.wait(WORKER_TICK_S):
            now = time.monotonic()
            with self._lock:
                due = sorted((self._bg_next.get(n, 0.0), i, n, fn)
                             for i, (n, fn) in enumerate(self._bg_jobs.items())
                             if self._bg_next.get(n, 0.0) <= now)
            for _, _, name, fn in due:
                if self._stop_evt.is_set():
                    return
                self._background_once(name, fn)

    def _background_once(self, name: str, fn: Callable[[], Any]) -> None:
        """Runs one read; a read that timed out is due again BACKGROUND_RETRY_S after it started.

        A settings, unit id or gateway read stops after two silent tries in each header case and is marked unread;
        the install angle read stops after two silent tries.
        """
        started = time.monotonic()
        try:
            value = fn()
        except TransportError as e:
            if not getattr(e, 'rejected', False):
                if not self._give_up(name, fn):
                    with self._lock:
                        if self._bg_jobs.get(name) is fn:
                            self._bg_next[name] = started + BACKGROUND_RETRY_S
                return
            self._record_rejected(name, e)
            value = 'ERE'
        except (tp.ProtocolError, UnsupportedError, ValueError) as e:
            self._record_rejected(name, e)
            value = 'rejected'
        except Exception as e:
            self.logger.error(f'{name}  {e!r}')
            value = 'failed'
        self._background_done(name, value, fn)

    def _record_rejected(self, what: str, e: Exception) -> None:
        text = str(e)
        self._record_error(text if text.startswith(what) else f'{what}  {text}', link_lost=False)

    def _give_up(self, name: str, fn) -> bool:
        """Counts a silent connect read of a settings tag, UID, GTW or the install angle; True once it is marked unread."""
        settings_tags = {s.tag for s in self.profile.settings.values()} - {AI_TAG}
        if name not in settings_tags and name not in ('UID', 'GTW', AI_ANGLE_JOB):
            return False
        # The AI channel has no header case.
        flips = self.header_fallback and name != AI_ANGLE_JOB
        cases = 2 if flips else 1
        with self._lock:
            if self._bg_jobs.get(name) is not fn:
                return True
            fails = self._bg_fails.get(name, 0) + 1
            self._bg_fails[name] = fails
            if flips:
                # The next try goes out in the other header case.
                built = name in tp.VARIABLE_TAGS and tp.command(name, 'r', '00', tp.SYSTEM).variable
                self._header_case[name] = not self._header_case.get(name, built)
            if fails < BACKGROUND_TRIES_PER_CASE * cases:
                return False
            del self._bg_jobs[name]
            self._bg_next.pop(name, None)
            self._header_case.pop(name, None)
            first = name not in self._unread
            self._unread.add(name)
        if first:
            words = 'in either header case' if flips else f'in {fails} tries'
            self.logger.warning(f'{name}  no answer {words}')
        return True

    def settings_unread(self) -> list[str]:
        """Setting keys whose connect read gave up; a link-up or a refresh with the link up reads them again."""
        with self._lock:
            unread = set(self._unread)
        return [n for n, s in self.profile.settings.items() if s.tag in unread]

    def settings_differ(self) -> list[str]:
        """Saved setting keys the camera reports another value of; a key not read yet is not listed."""
        with self._lock:
            saved = dict(self._saved)
            reported = {n: self._cached(n) for n in saved}
        return [n for n in self.profile.settings
                if n in saved and n not in RETIRED_SETTINGS and reported[n] is not None and reported[n] != saved[n]]

    def _background_done(self, name: str, value: Any, fn=None) -> None:
        with self._lock:
            if name in self._bg_jobs and (fn is None
                                          or self._bg_jobs[name] is fn):
                del self._bg_jobs[name]
                self._bg_next.pop(name, None)
            first = name not in self._bg_logged
            self._bg_logged.add(name)
            elapsed = time.monotonic() - self._link_start
        if first:
            shown = value if isinstance(value, str) and value else 'answered'
            self.logger.info(f'{name}  {shown}, first answer {elapsed:.1f} s '
                             f'after link start')

    def background_pending(self) -> list[str]:
        """Names of the background reads not answered yet."""
        with self._lock:
            return list(self._bg_jobs)

    def _tolerate(self, what: str, fn: Callable[[], Any],
                  probe: bool = False) -> None:
        """Runs one step; a rejection is recorded, any other link failure raises."""
        try:
            fn()
        except (tp.ProtocolError, UnsupportedError, ValueError) as e:
            self._record_rejected(what, e)
        except TransportError as e:
            if probe:
                self.logger.debug(f'{what}  {e}')
                return
            if not getattr(e, 'rejected', False):
                raise

    @staticmethod
    def _stat(key: str, transport) -> int | None:
        try:
            return int(transport.stats.get(key, 0))
        except Exception:
            return None

    def _attitude_rate(self) -> float:
        """GAC report rate: the last attitude_stream() rate, else the profile gimbal.attitude_stream_hz."""
        return self._applied.get('attitude_stream_hz', getattr(self.profile, 'attitude_stream_hz', 20))

    def _read_identity(self) -> None:
        if self._supported('VER'):
            self._tolerate('VER', self._read_version)
        if self._supported('MOD'):
            self._tolerate('MOD', self._read_model)

    def _read_version(self, retries: int | None = None) -> str:
        version = tp.parse_version(self._request(tp.version_get(), retries))
        with self._lock:
            self._state['firmware'] = version.decoded
        return version.decoded

    def _read_model(self, retries: int | None = None) -> str:
        model = tp.parse_model(self._request(tp.model_get(), retries))
        with self._lock:
            self._state['model'] = model
        self._apply_model(model)
        return model

    def _apply_model(self, model: str) -> None:
        """Runs the camera on the variant of its profile file that a new model reply names."""
        with self._lock:
            if not model or model == self._model_applied:
                return
            self._model_applied = model
        try:
            profile = variant_profile(self.base_profile, model)
        except (OSError, ValueError) as e:
            self._journal(f'profile  {model} variant not loaded: {e}')
            return
        if profile is None or profile is self.profile:
            return
        self._use_profile(profile)
        self.logger.info(f'profile  {profile.model}')
        self._emit('profile', {'model': model})

    def _use_profile(self, profile) -> None:
        """Takes profile as the profile in use and reads the setting tags it adds."""
        with self._lock:
            old = self.profile
            self.profile = profile
            self.rate_unit_dps = float(getattr(profile, 'rate_unit_dps', 0.5))
            self.zoom_step_max = int(getattr(profile, 'zoom_step_max', 0) or 0)
            self.zoom_factor = getattr(profile, 'zoom_factor', None)
            self._watch.roll_held = bool(getattr(profile, 'roll_held', False))
            self._watch.pitch_limit_abs = self._pitch_limit_abs()
        known = {s.tag for s in old.settings.values()}
        self._queue_jobs({t: (lambda t=t: self._link_read(t))
                          for t in {s.tag for s in profile.settings.values()} - known
                          if t not in (AI_TAG, AT_TAG) and self._supported(t)})

    def _read_hardware(self, probe: bool = False, retries: int | None = None) -> str:
        frame = tp.hardware_version_get()
        hardware = self._request(frame, retries, probe=probe).data
        with self._lock:
            self._state['hardware'] = hardware
        return hardware

    def _supported(self, *tags: str) -> bool:
        return any(t in self.profile.supports for t in tags)

    def _require(self, what: str, *tags: str) -> None:
        if not self._supported(*tags):
            raise UnsupportedError(f'{REQUIRE_WORDS.get(what, what)} absent on {self.profile.model}')

    def _model_key(self) -> str:
        return re.sub(r'[^0-9A-Z]', '', str(self.profile.model).upper())

    def _ai_functions(self) -> tuple:
        ai = getattr(self.profile, 'ai', None) or {}
        return tuple(ai.get('functions', ()))

    def _ai_offers(self, function: str) -> bool:
        return self._ai is not None and function in self._ai_functions()

    def _wire_lock(self, transport) -> threading.Lock:
        with self._lock:
            lock = self._wire_locks.get(id(transport))
            if lock is None:
                lock = self._wire_locks[id(transport)] = threading.Lock()
            return lock

    def _call(self, transport, frame: tp.Frame, retries: int | None):
        timeout = float(self.tag_timeouts.get(frame.tag, self.timeout))
        with self._wire_lock(transport):
            return _call_accepting(transport.request, frame, retries=retries, timeout=timeout)

    def _cased(self, frame: tp.Frame) -> tp.Frame:
        with self._lock:
            variable = self._header_case.get(frame.tag)
        if variable is None or variable == frame.variable:
            return frame
        return dataclasses.replace(frame, variable=variable)

    def _exchange(self, frame: tp.Frame, retries: int | None) -> tp.Frame:
        transport = self._transport_for(frame)
        if transport is None:
            raise TransportError(f'{frame.tag}  not started')
        t0 = self._stat('timeouts', transport)
        e0 = self._stat('errors', transport)
        try:
            reply = self._call(transport, frame, retries)
        except TransportError as e:
            t1 = self._stat('timeouts', transport)
            e1 = self._stat('errors', transport)
            e.timed_out = t0 is None or t1 is None or t1 > t0
            e.rejected = (not e.timed_out and e0 is not None
                          and e1 is not None and e1 > e0)
            raise
        if not self._up_on_gac():
            self._mark_up()
        return reply

    def _may_flip(self, frame: tp.Frame, e: TransportError,
                  retries: int | None, probe: bool) -> bool:
        if not self.header_fallback:
            return False
        if frame.dst == tp.GIMBAL and frame.tag != 'IET':
            return False
        if getattr(e, 'rejected', False):
            return True
        # A timed out frame sent once may still have acted on the camera.
        return (getattr(e, 'timed_out', False) and retries != 0
                and not probe and not self._link_down)

    def _request(self, frame: tp.Frame, retries: int | None = None,
                 probe: bool = False) -> tp.Frame:
        if getattr(self._tls, 'background', False):
            # A background read must not occupy the link for a full retry set.
            retries = 0 if retries is None else retries
            probe = True
        frame = self._cased(frame)
        try:
            try:
                return self._exchange(frame, retries)
            except TransportError as e:
                if not self._may_flip(frame, e, retries, probe):
                    raise
            alt = dataclasses.replace(frame, variable=not frame.variable)
            reply = self._exchange(alt, retries)
            with self._lock:
                self._header_case[frame.tag] = alt.variable
            return reply
        except TransportError as e:
            if getattr(e, 'rejected', False) and not self._up_on_gac():
                self._mark_up()
            if probe:
                self.logger.debug(str(e))
            else:
                # A missing reply never marks the link down: the attitude stream and the keepalive judge the link.
                self._record_error(str(e), link_lost=False)
            raise

    def _command(self, frame: tp.Frame, once: bool = False, retries: int | None = None) -> tp.Frame | None:
        """One command: sent without waiting where the camera never answers its tag, else requested.

        once: a second frame repeats the action, so the request goes out without a resend.
        """
        if frame.tag in getattr(self.profile, 'unanswered', ()):
            if self._transport_for(frame) is None:
                raise TransportError(f'{frame.tag}  not started')
            if not self._send(frame):
                raise TransportError(f'{frame.tag}  not sent to {self._endpoints()}')
            return None
        return self._request(frame, 0 if once or frame.tag in ONCE_TAGS else retries)

    @staticmethod
    def _receiving(transport) -> bool:
        try:
            return transport is not None and bool(transport.connected)
        except Exception:
            return False

    def _send(self, frame: tp.Frame) -> bool:
        transport = self._transport_for(frame)
        if transport is None:
            return False
        try:
            transport.send(self._cased(frame))
        except (TransportError, OSError) as e:
            self._record_error(f'{frame.tag}  {e}', link_lost=True)
            return False
        return True

    @contextlib.contextmanager
    def operator_action(self, source: str, what: str):
        """Marks the calls inside as one requested action: a failure or refusal there becomes the last error."""
        prev = getattr(self._tls, 'action', None)
        self._tls.action = (str(source or 'web'), str(what or ''))
        try:
            yield
        except (UnsupportedError, ValueError, PermissionError, TransportError, tp.ProtocolError) as e:
            self._action_failed(str(e))
            raise
        finally:
            self._tls.action = prev

    def _action_failed(self, msg: str) -> None:
        action = getattr(self._tls, 'action', None)
        if action is None:
            return
        now = time.monotonic()
        with self._lock:
            text, at = self._last_action_error
            if text == msg and now - at < ERROR_REPEAT_S and self._state['last_error'] == msg:
                self._state['last_error_unix'] = time.time()
                return
            self._last_action_error = (msg, now)
            self._set_error(msg, 'action', action[0])

    def _set_error(self, msg: str, kind: str, source: str) -> None:
        """Caller holds self._lock."""
        self._state.update(last_error=msg, last_error_kind=kind, last_error_unix=time.time(), last_error_source=source)

    def _fault(self, msg: str) -> None:
        """A camera fault: the last error, whatever surface is acting."""
        with self._lock:
            self._set_error(msg, 'fault', 'camera')

    def _journal(self, msg: str) -> None:
        """A failure outside a requested action: once per subject per link at WARN, then debug."""
        subject = msg.split('  ', 1)[0]
        with self._lock:
            first = subject not in self._journaled
            self._journaled.add(subject)
        if first:
            self.logger.warning(msg)
        else:
            self.logger.debug(msg)

    def _record_error(self, msg: str, link_lost: bool,
                      line: str | None = None, note: str = '') -> None:
        """A failure: the last error inside a requested action, else the journal; link_lost marks the link down."""
        went_down = False
        if link_lost and not note and time.monotonic() < self._restart_until:
            msg = note = RESTART_NOTE
            line = f'link  down, camera {RESTART_NOTE}'
        with self._lock:
            if link_lost:
                self._link_down = True
                self._initialized = False
                self._gac_logged = False
                self._state['attitude_valid'] = False
                self._gaa_this_link = False
                self._tim_this_link = False
                if not note and self._lost_at is None:
                    self._lost_at = time.monotonic()
                    self._loss_reported = False
                if self._reported_up is not False:
                    self._reported_up = False
                    went_down = True
        if getattr(self._tls, 'action', None) is not None and not note:
            self._action_failed(msg)
        if not link_lost:
            self._journal(msg)
        elif went_down:
            self.logger.warning(line or f'link  down, {msg}')
            self._emit('link_down', {'error': msg})

    def _link_note(self, note: str, line: str) -> None:
        """The link goes down for a move the bridge made: a journal line, no error and no link-loss fault."""
        self._record_error(note, link_lost=True, line=line, note=note)

    def _report_loss(self, now: float, returned: bool) -> None:
        """One camera fault per link loss, at the link-up or LINK_LOSS_REPORT_S after the loss."""
        with self._lock:
            lost = self._lost_at
            if lost is None or self._loss_reported:
                if returned:
                    self._lost_at = None
                return
            if not returned and now - lost < LINK_LOSS_REPORT_S:
                return
            self._loss_reported = True
            if returned:
                self._lost_at = None
        line = f'link  lost for {now - lost:.1f} s'
        self.logger.warning(line)
        self._fault(line)

    def _mark_up(self) -> None:
        came_up = False
        with self._lock:
            self._link_down = False
            if self._reported_up is not True:
                self._reported_up = True
                came_up = True
        if came_up:
            self.logger.info(f'link  up {self._endpoints()}')
            now = time.monotonic()
            self._report_loss(now, returned=True)
            with self._lock:
                self._restart_until = -math.inf
                self._journaled.clear()
                self._unsolicited.clear()
                self._watch.link_up(now)
            self._on_link_up()
            self._emit('link_up', {'endpoints': self._endpoints()})

    def _on_link_up(self) -> None:
        now = time.monotonic()
        with self._lock:
            again = self._ever_up
            self._ever_up = True
            gaa, tim = self._claim_link_frames(now)
            self._initialized = True
            unread = set(self._unread)
            if not again:
                # Tries sent while the camera was away do not count, the one still in flight included.
                self._bg_fails.clear()
        # A link that returns on the GAC stream skips _initialize; the camera still gets GAA and TIM.
        if gaa:
            self._send_attitude_rate(now)
        if tim:
            self._send_time(now)
        if again:
            self._queue_background()
        elif unread:
            # Connect reads that gave up while the camera was away; a returning link queues every read.
            readers = {'UID': self._read_uid, 'GTW': lambda: self._read_address('GTW')}
            self._queue_jobs({t: readers.get(t) or (lambda t=t: self._link_read(t))
                              for t in unread if self._supported(t)})
        self._queue_angle_read()

    def _queue_angle_read(self) -> None:
        """Queues one install angle read while the state holds no angle; nothing is written."""
        with self._lock:
            known = _finite(self._state['install_angle_deg'])
            self._unread.discard(AI_ANGLE_JOB)
        if not known and self._ai_offers('install_angle'):
            self._queue_jobs({AI_ANGLE_JOB: self._read_angle_job})

    def _endpoints(self) -> str:
        if not self.split:
            return f'{self.ip}:{self.port}'
        return (f'{self.ip}:{self.port} gimbal, '
                f'{self.ip}:{self.camera_port} camera')

    def _is_connected(self) -> bool:
        if self._transport is None or self._link_down:
            return False
        transports = self._monitored()
        try:
            return bool(transports) and all(bool(t.connected)
                                            for t in transports)
        except Exception:
            return False

    def _keepalive(self) -> None:
        if self._camera_transport not in self._monitored():
            return
        last = self._camera_transport.stats.get('last_rx_monotonic')
        if last is not None and time.monotonic() - last < KEEPALIVE_S:
            return
        tag = next((t for t in KEEPALIVE_TAGS if self._supported(t)), None)
        if tag is None:
            # A model with no model or version read answers the time set: its reply keeps the link judged.
            if self._supported('TIM') and 'TIM' not in getattr(self.profile, 'unanswered', ()):
                self._send_time(time.monotonic())
            return
        # Sent once; a lost reply marks the link down only when the transport received nothing for the window.
        with self._as_background():
            try:
                (self._read_model if tag == 'MOD' else self._read_version)(retries=0)
            except TransportError as e:
                if not getattr(e, 'timed_out', False):
                    raise
                heard = self._camera_transport.stats.get('last_rx_monotonic')
                if heard is None or time.monotonic() - heard >= CONNECTED_WINDOW_S:
                    self._record_error(f'{tag}  no reply for {CONNECTED_WINDOW_S:.1f} s', link_lost=True)
                raise

    @contextlib.contextmanager
    def _as_background(self):
        prior = getattr(self._tls, 'background', False)
        self._tls.background = True
        try:
            yield
        finally:
            self._tls.background = prior

    def on_attitude(self, cb: Callable[[float, float, float, float], None]
                    ) -> None:
        self._attitude_cbs.append(cb)

    def on_event(self, cb: Callable[[str, Any], None]) -> None:
        self._event_cbs.append(cb)

    def _emit(self, name: str, payload: Any) -> None:
        for cb in list(self._event_cbs):
            try:
                cb(name, payload)
            except Exception as e:
                self.logger.error(f'event callback {name}  {e!r}')

    def _on_frame(self, f: tp.Frame) -> None:
        if f.tag == 'GAC' and self._supported('GAA'):
            try:
                yaw, pitch, roll = tp.parse_attitude(f)
            except (tp.ProtocolError, ValueError):
                return
            with self._lock:
                first, self._gac_logged = not self._gac_logged, True
            if first:
                self.logger.info(
                    f'GAC first  {f.encode().decode("ascii")}')
            # GAC pitch is horizon relative on both mounts; yaw turns with the mount's feedback sign.
            self._set_attitude(self._yaw_wire(yaw, 'yaw_feedback_sign'), pitch, roll, time.monotonic())
            self._mark_up()
            return
        handled = False
        if f.tag == 'TIM' and f.rw == 'w':
            self._tim_accepted()
            handled = True
        if f.tag == 'PGM':
            self._take_gimbal_mode(f)
            handled = True
        elif f.tag == 'PTZ' and f.src == tp.GIMBAL:
            if 'PTZ' not in getattr(self.profile, 'unanswered', ()):
                self._note_follow(next((n for n, c in tp.PTZ_CODES.items() if tp.u8(c) == f.data.upper()), ''),
                                  reported=True)
        if f.rw == 'r' and f.src != tp.HOST and f.tag in KEEPALIVE_TAGS:
            self._late_identity(f)
            handled = True
        if not handled:
            self._log_unsolicited(f)
        if not self._up_on_gac():
            self._mark_up()

    def _log_unsolicited(self, f: tp.Frame) -> None:
        with self._lock:
            first = f.tag not in self._unsolicited
            self._unsolicited.add(f.tag)
        if first:
            try:
                raw = f.encode().decode('ascii')
            except Exception:
                raw = f'{f.tag} {f.data}'
            self.logger.info(f'unsolicited  {raw}')

    def _take_gimbal_mode(self, f: tp.Frame) -> None:
        try:
            status = tp.parse_gimbal_mode(f)['status']
        except tp.ProtocolError:
            self._log_unsolicited(f)
            return
        if not status:
            return
        with self._lock:
            events = self._watch.report(time.monotonic(), status)
        self._gimbal_events(events, reported=True)

    def _set_attitude(self, yaw: float, pitch: float, roll: float,
                      now: float) -> None:
        with self._lock:
            self._state['yaw'] = yaw
            self._state['pitch'] = pitch
            self._state['roll'] = roll
            self._state['attitude_valid'] = True
            self._attitude_time = now
            self._await_gac = False
            events = self._watch.sample(now, yaw, pitch, roll) if self._supported('GAA') else []
        if events:
            self._gimbal_events(events)
        for cb in list(self._attitude_cbs):
            try:
                cb(yaw, pitch, roll, now)
            except Exception as e:
                self.logger.error(f'attitude callback  {e!r}')

    def _late_identity(self, f: tp.Frame) -> None:
        """MOD or VER answered after its request timed out still counts."""
        try:
            if f.tag == 'MOD':
                value = tp.parse_model(f)
                key = 'model'
            else:
                value = tp.parse_version(f).decoded
                key = 'firmware'
        except tp.ProtocolError:
            return
        with self._lock:
            self._state[key] = value
        self._background_done(f.tag, value)
        if key == 'model':
            self._apply_model(value)

    def _has_attitude_feedback(self) -> bool:
        return self._supported('GAA', 'IET')

    def _exposure_polled(self) -> bool:
        return self._supported('IET') and not self._supported('GAA')

    def _work(self) -> None:
        wait = WORKER_TICK_S
        while not self._stop_evt.wait(wait):
            try:
                self._work_once(time.monotonic())
            except (TransportError, tp.ProtocolError, UnsupportedError,
                    ValueError):
                pass
            except Exception as e:
                self.logger.error(f'camera worker  {e!r}')
            wait = self._work_wait(time.monotonic())

    def _work_wait(self, now: float) -> float:
        """The worker tick, shortened to the next DZM step while a continuous zoom runs."""
        with self._lock:
            if ((not self._zoom_dir and self._zoom_goal is None)
                    or not self._initialized or self._transport is None):
                return WORKER_TICK_S
            due = self._zoom_next - now
        return min(WORKER_TICK_S, max(WORKER_WAIT_MIN_S, due))

    def _work_once(self, now: float) -> None:
        self._ai_link_check()
        self._flush_rate(now)
        if self._transport is None:
            return
        self._attitude_keep(now)
        self._link_watch(now)
        self._report_loss(now, returned=False)
        self._gimbal_tick(now)
        self._motion_check(now)
        if not self._initialized:
            return
        if self._supported('TIM') and not self._link_down and (
                self._tim_due or now - self._tim_sent >= TIM_RESEND_S):
            self._tim_due = False
            self._send_time(now)
        if self._exposure_polled() and now >= self._exposure_next:
            self._exposure_next = now + 1.0 / EXPOSURE_POLL_HZ
            self._poll('IET', self.exposure)
        if self._ranging and self._supported('SLR') and now >= self._range_next:
            self._range_next = now + RANGE_POLL_S
            self._poll('SLR', self.measure_range)
        self._interval_tick(now)
        self._zoom_tick(now)

    def _poll(self, what: str, fn: Callable[[], Any]) -> None:
        """One periodic read, sent once: a lost reply waits for the next period."""
        with self._as_background():
            self._tolerate(what, fn, probe=True)

    def _attitude_keep(self, now: float) -> None:
        """GAA again every second while the attitude is stale, for the life of the link."""
        if not self._up_on_gac() or now - self._gaa_sent < GAA_RESEND_S:
            return
        with self._lock:
            last = self._attitude_time
            due = self._await_gac or last is None or (
                now - last > ATTITUDE_STALE_S)
        if due:
            self._send_attitude_rate(now)

    def _link_watch(self, now: float) -> None:
        if not self._up_on_gac() or self._link_down:
            return
        with self._lock:
            last = self._attitude_time
        if last is not None and now - last <= CONNECTED_WINDOW_S:
            return
        if any(self._receiving(t) for t in self._monitored()):
            return
        self._record_error(f'GAC  none for {CONNECTED_WINDOW_S:.1f} s',
                           link_lost=True)

    def has_axis(self, name: str) -> bool:
        return name in self.profile.axes

    def _sign(self, key: str) -> int:
        return -1 if getattr(self.profile, key, 1) == -1 else 1

    def _inverted_sign(self, key: str) -> int:
        """The inverted mount's extra sign for key, 1 on any other mount."""
        if self.mount != 'inverted':
            return 1
        return -1 if (getattr(self.profile, 'inverted', None) or {}).get(key, 1) == -1 else 1

    @property
    def limits(self) -> dict:
        """Profile limits with ground-relative yaw and pitch ranges of the mount in use."""
        out = dict(getattr(self.profile, 'limits', None) or {})
        try:
            out.update(mount_limits(self.profile, self.mount))
        except (AttributeError, TypeError, ValueError, IndexError):
            pass
        return out

    def _pitch_limit_abs(self) -> float:
        lim = self.limits.get('pitch_deg') or [-90.0, 90.0]
        return max(abs(float(lim[0])), abs(float(lim[1])))

    def _wire_angle(self, axis: str, deg: float) -> float:
        """The angle bounded to the range the TOP angle field encodes."""
        if axis not in self.profile.axes:
            raise UnsupportedError(f'{axis} axis absent on {self.profile.model}')
        if math.isnan(deg):
            return deg
        return float(min(max(deg, -WIRE_ANGLE_MAX_DEG), WIRE_ANGLE_MAX_DEG))

    def _follow_offered(self) -> bool:
        has = getattr(self.profile, 'has_follow_lock', None)
        return bool(has) if not callable(has) else bool(has())

    def two_axis_gam(self) -> bool:
        return (self._supported('GAM')
                and bool(getattr(self.profile, 'two_axis_gam', False)))

    def gimbal_port(self) -> CameraGimbalPort:
        return self._port

    def _rate_units(self, dps: float) -> int:
        unit = float(self.rate_unit_dps) or 0.5
        dps = float(dps) if _finite(dps) else 0.0
        return max(-tp.SPEED_MAX, min(tp.SPEED_MAX, int(round(dps / unit))))

    def set_rate(self, yaw_dps: float, pitch_dps: float, hold_s: float | None = None) -> bool:
        """With hold_s, the rate goes out again at 20 Hz until hold_s passes without a newer set_rate, then stops."""
        return self._rate('set_rate', yaw_dps, pitch_dps, hold_s)

    def _ptz_codes(self) -> tuple | None:
        codes = getattr(self.profile, 'ptz_codes', None)
        if codes is None and self.profile.model.lower() in PTZ_DIRECTION_ONLY_MODELS:
            return PTZ_DIRECTION_CODES
        return None if codes is None else tuple(codes)

    def _ptz_stops(self) -> bool:
        if not self._supported('PTZ'):
            return False
        codes = self._ptz_codes()
        return codes is None or 'stop' in codes

    def stop_motion(self) -> bool:
        """The zero rate frames and PTZ 00, three times 30 ms apart."""
        self._require('stop_motion', 'GSP', 'GSY')
        self._supersede_checks()
        return self._stop_set()

    def _stop_set(self, after: int | None = None) -> bool:
        """The stop frames; with after, sent only while motion seq after is the latest."""
        with self._rate_lock:
            if after is not None and self._motion_seq != after:
                return True
            self._rate_pending = None
            self._motion_seq += 1
            seq = self._motion_seq
        ok = True
        for i in range(STOP_REPEATS):
            if i and self._stop_evt.wait(STOP_SPACING_S):
                break
            with self._rate_lock:
                if self._motion_seq != seq:
                    break
                sent = self._send_rate(0, 0)
                if self._ptz_stops():
                    sent = self._send(tp.ptz(tp.PTZ_CODES['stop'])) and sent
                self._rate_sent = time.monotonic()
            ok = ok and sent
        return ok

    def _rate(self, what: str, yaw_dps: float, pitch_dps: float, hold_s: float | None = None) -> bool:
        self._require(what, 'GSP', 'GSY')
        yaw, pitch = self._rate_units(yaw_dps), self._rate_units(pitch_dps)
        if _finite(yaw_dps) and float(yaw_dps) != 0.0:
            if not self.has_axis('yaw'):
                raise UnsupportedError(f'yaw axis absent on {self.profile.model}. Send pitch only.')
            if not self._supported('GSY'):
                raise UnsupportedError(
                    f'{what} yaw absent on {self.profile.model}')
        if _finite(pitch_dps) and float(pitch_dps) != 0.0 and not self._supported('GSP'):
            raise UnsupportedError(f'{what} pitch absent on {self.profile.model}')
        if self._transport is None:
            return False
        if yaw or pitch:
            self._supersede_checks()
        hold = min(float(hold_s), RATE_HOLD_MAX_S) if (yaw or pitch) and _finite(hold_s) and hold_s > 0 else 0.0
        with self._rate_lock:
            self._motion_seq += 1
            now = time.monotonic()
            self._hold = (self._motion_seq, yaw, pitch, now + hold) if hold else None
            # A hold thread ended by an exception keeps its slot: a thread no longer alive is replaced.
            if hold and (self._hold_thread is None or not self._hold_thread.is_alive()):
                thread = threading.Thread(target=self._hold_rate, name=f'camera-{self.name}-hold', daemon=True)
                thread.start()
                self._hold_thread = thread
            due = self._rate_sent + RATE_FRAME_FLOOR_S
            if due - now > RATE_FLOOR_SLACK_S:
                self._rate_pending = (yaw, pitch)
                self._arm_rate_flush(due - now)
                return self._rate_ok
            self._rate_pending = None
            self._rate_sent = max(due, now)
            return self._send_rate(yaw, pitch)

    def _hold_rate(self) -> None:
        """Sends the held rate again every RATE_HOLD_PERIOD_S, and the stop set when the hold ends unrenewed."""
        me = threading.current_thread()
        lapsed = None
        while True:
            if lapsed is not None:
                self._stop_set(lapsed)
            with self._rate_lock:
                hold = self._hold
                if (hold is None or hold[0] != self._motion_seq or self._hold_thread is not me
                        or self._stop_evt.is_set()):
                    if self._hold_thread is me:
                        self._hold_thread = None
                    return
                seq, yaw, pitch, end = hold
                now = time.monotonic()
                lapsed = seq if now >= end else None
                if lapsed is not None:
                    self._hold = None
                    continue
                due = self._rate_sent + RATE_HOLD_PERIOD_S
                if due - now <= RATE_FLOOR_SLACK_S:
                    self._rate_pending = None
                    self._rate_sent = now
                    self._send_rate(yaw, pitch)
                    due = now + RATE_HOLD_PERIOD_S
                wait = min(due, end) - now
            self._stop_evt.wait(wait)

    def _end_hold(self) -> None:
        with self._rate_lock:
            self._hold = None
            # A moving rate waiting on the floor would go out after the PTZ code that ends the hold and restart motion.
            if self._rate_pending and any(self._rate_pending):
                self._rate_pending = None

    def _supersede_rate(self) -> None:
        """An angle or PTZ motion ends the rate frame still waiting on the floor and the stop repeats."""
        with self._lock:
            self._watch.motion(time.monotonic())
        with self._rate_lock:
            self._rate_pending = None
            self._motion_seq += 1

    def _arm_rate_flush(self, wait: float) -> None:
        """Sends the newest pending rate when the floor ends, not on the next worker tick."""
        if self._rate_timer is not None and self._rate_timer.is_alive():
            return
        timer = threading.Timer(
            wait, lambda: self._flush_rate(time.monotonic()))
        timer.daemon = True
        self._rate_timer = timer
        timer.start()

    def _flush_rate(self, now: float) -> None:
        with self._rate_lock:
            now = max(now, time.monotonic())
            due = self._rate_sent + RATE_FRAME_FLOOR_S
            pending = self._rate_pending
            if pending is None or due - now > RATE_FLOOR_SLACK_S:
                return
            self._rate_pending = None
            self._rate_sent = max(due, now)
            self._send_rate(*pending)

    def _send_rate(self, yaw: int, pitch: int) -> bool:
        """GSY and GSP in wire units from ground rates: yaw signed by yaw_rate_sign, both converted for the mount."""
        if yaw or pitch:
            with self._lock:
                self._watch.motion(time.monotonic())
        yaw = self._yaw_wire(yaw, 'yaw_rate_sign')
        pitch *= self._inverted_sign('pitch_rate_sign')
        ok = True
        if self.has_axis('yaw') and self._supported('GSY'):
            ok = self._send(tp.speed_yaw(yaw))
        if self._supported('GSP'):
            ok = self._send(tp.speed_pitch(pitch)) and ok
        self._rate_ok = ok
        return ok

    def _speed_units(self, speed_dps: float | None) -> int:
        dps = self.slew_dps if speed_dps is None else float(speed_dps)
        unit = float(self.rate_unit_dps) or 0.5
        return max(0, int(round(dps / unit)))

    def set_angle(self, yaw_deg: float | None, pitch_deg: float | None,
                  speed_dps: float | None = None) -> tuple:
        """Applied ground (yaw, pitch) within the wire range; None for an axis left."""
        speed = self._speed_units(speed_dps)
        out = self._angle(yaw_deg, pitch_deg, speed)
        self._expect_motion('angle', out[0], out[1], speed)
        return out

    def _yaw_wire(self, yaw: float, key: str = 'yaw_angle_sign') -> float:
        return yaw * self._sign(key) * self._inverted_sign(key)

    def _pitch_wire(self, pitch: float) -> float:
        return pitch * self._inverted_sign('pitch_sign')

    def _pitch_rate_only(self) -> bool:
        """True for a pitch-only gimbal with a pitch rate frame and no angle frame."""
        return (not self.has_axis('yaw') and self._supported('GSP')
                and not self._supported('GAM', 'GAY', 'GAP', 'GDM'))

    def _refuse_setpoint(self) -> None:
        if self._pitch_rate_only():
            raise UnsupportedError(PITCH_RATE_ONLY.format(model=self.profile.model))

    def _angle(self, yaw_deg, pitch_deg, speed: int,
               retries: int | None = None) -> tuple:
        """Ground angles, bounded to the wire range and converted to wire angles."""
        self._refuse_setpoint()
        self._require('set_angle', 'GAM', 'GAY', 'GAP')
        if yaw_deg is not None and not _finite(yaw_deg):
            yaw_deg = None
        if pitch_deg is not None and not _finite(pitch_deg):
            pitch_deg = None
        yaw = None if yaw_deg is None else self._wire_angle('yaw', float(yaw_deg))
        pitch = None if pitch_deg is None else self._wire_angle('pitch', float(pitch_deg))
        if yaw is None and pitch is None:
            return None, None
        self._supersede_rate()
        both = yaw is not None and pitch is not None
        split_ok = ((yaw is None or self._supported('GAY'))
                    and (pitch is None or self._supported('GAP')))
        if self._supported('GAM') and (not split_ok
                                       or (both and self.two_axis_gam())):
            if not both:
                return self._angle_held(yaw, pitch, speed, retries)
            s = max(0, min(tp.GAM_SPEED_MAX, speed))
            self._command(tp.angle_yaw_pitch(self._yaw_wire(yaw), s, self._pitch_wire(pitch), s), retries=retries)
            return yaw, pitch
        if not split_ok:
            return self._angle_held(yaw, pitch, speed, retries)
        s = max(0, min(tp.ANGLE_SPEED_MAX, speed))
        if yaw is not None:
            self._command(tp.angle_yaw(self._yaw_wire(yaw), s), retries=retries)
        if pitch is not None:
            self._command(tp.angle_pitch(self._pitch_wire(pitch), s), retries=retries)
        return yaw, pitch

    def move_relative(self, dyaw_deg: float, dpitch_deg: float,
                      speed_dps: float | None = None) -> tuple:
        """GDM turn by (dyaw, dpitch) deg; returns the deltas sent, bounded to the wire range."""
        self._refuse_setpoint()
        self._require('move_relative', 'GDM')
        if not (_finite(dyaw_deg) and _finite(dpitch_deg)):
            raise ValueError(f'move_relative  dyaw {dyaw_deg}, dpitch '
                             f'{dpitch_deg} deg, expected finite numbers')
        dyaw, dpitch = float(dyaw_deg), float(dpitch_deg)
        if not self.has_axis('yaw') and dyaw != 0.0:
            raise UnsupportedError(
                f'yaw axis absent on {self.profile.model}. Send dyaw 0.')
        if not self.has_axis('pitch') and dpitch != 0.0:
            raise UnsupportedError(
                f'pitch axis absent on {self.profile.model}. Send dpitch 0.')
        self._supersede_rate()
        self._supersede_checks()
        if dyaw:
            dyaw = self._wire_angle('yaw', dyaw)
        if dpitch:
            dpitch = self._wire_angle('pitch', dpitch)
        s = max(0, min(tp.GDM_SPEED_MAX, self._speed_units(speed_dps)))
        # A relative yaw turns the same way as GAY, so the GAY wire sign applies.
        self._command(tp.relative_yaw_pitch(self._yaw_wire(dyaw), self._pitch_wire(dpitch), s), once=True)
        return dyaw, dpitch

    def _angle_held(self, yaw, pitch, speed: int, retries) -> tuple:
        """One axis through GAM, the other held at its measured angle."""
        with self._lock:
            valid = self._state['attitude_valid']
            held = (self._state['yaw'], self._state['pitch'])
        if not valid or not self._supported('GAM'):
            axis = 'yaw' if yaw is not None else 'pitch'
            raise UnsupportedError(
                f'set_angle {axis} alone absent on {self.profile.model}. '
                f'Send yaw and pitch.')
        return self._angle(held[0] if yaw is None else yaw,
                           held[1] if pitch is None else pitch, speed,
                           retries)

    def set_roll(self, roll_deg: float, speed_dps: float | None = None
                 ) -> float:
        self._require('roll control', 'GAR')
        roll = self._wire_angle('roll', float(roll_deg))
        s = max(0, min(tp.ANGLE_SPEED_MAX, self._speed_units(speed_dps)))
        self._command(tp.angle_roll(roll, s))
        return roll

    def ptz(self, name: str, source: str | None = None) -> str:
        """Sends one PTZ code; returns the camera's answer, '' for a frame the camera never answers.

        The toggle goes out as follow or lock, the opposite of the mode in force.
        """
        self._require('ptz', 'PTZ')
        code_name = PTZ_ALIASES.get(name, name)
        if code_name not in tp.PTZ_CODES:
            allowed = list(tp.PTZ_CODES) + list(PTZ_ALIASES)
            raise ValueError(f'ptz  {name!r}, allowed {", ".join(allowed)}')
        if code_name in PTZ_ELSEWHERE:
            word = 'mount' if PTZ_ELSEWHERE[code_name] == 'set_mount' else 'calibration'
            way = 'Set the mount' if word == 'mount' else 'Use the gimbal calibration'
            raise RefusedError(f'ptz {code_name} refused - a {word} code. {way}.')
        if code_name == FOLLOW_TOGGLE:
            with self._lock:
                mode = self._state['follow_mode'] or FOLLOW_MODES[0]
            return self.set_follow_mode(FOLLOW_MODES[1 - FOLLOW_MODES.index(mode)], source or 'web')
        if code_name in FOLLOW_MODES:
            return self.set_follow_mode(code_name, source or 'web')
        return self._ptz(code_name, source)

    def _ptz(self, code_name: str, source: str | None = None) -> str:
        self._require('ptz', 'PTZ')
        codes = self._ptz_codes()
        if codes is not None and code_name not in codes:
            raise UnsupportedError(
                f'ptz {code_name} absent on {self.profile.model}. '
                f'Send {", ".join(codes)}.')
        if code_name in PTZ_MOTION:
            self._supersede_rate()
            if code_name != 'center':
                self._supersede_checks()
        else:
            self._end_hold()
        reply = self._command(tp.ptz(tp.PTZ_CODES[code_name]), once=code_name in PTZ_ONCE)
        if reply is None:
            self._note_follow(code_name, reported=False, source=source)
            return ''
        self._note_follow(code_name, reported=True, source=source)
        return _answer(reply)

    def _note_follow(self, code_name: str, reported: bool = True, source: str | None = None) -> None:
        """follow_mode after a PTZ follow, lock or toggle: confirmed by its echo, or set on send without one."""
        with self._lock:
            mode = self._state['follow_mode']
            new = None
            if code_name in FOLLOW_MODES:
                new = code_name
            elif code_name == FOLLOW_TOGGLE and mode in FOLLOW_MODES:
                new = FOLLOW_MODES[1 - FOLLOW_MODES.index(mode)]
            if new is None:
                return
            self._state['follow_mode'] = new
            self._state['follow_mode_reported'] = bool(reported)
            if source is not None:
                self._state['follow_mode_source'] = source

    def center(self) -> None:
        self._require('center', 'PTZ')
        self._ptz('center')
        self._expect_motion('center', 0.0 if self.has_axis('yaw') else None, 0.0, self._speed_units(None))

    def _ptz_offers(self, name: str) -> bool:
        codes = self._ptz_codes()
        return self._supported('PTZ') and (codes is None or name in codes)

    def point_down(self) -> None:
        """The camera's down command; the lowest ground pitch by angle on a model without one; none inverted."""
        if self.mount == 'inverted':
            raise RefusedError(POINT_DOWN_INVERTED)
        if self._ptz_offers('down'):
            self._ptz('down')
            return
        if not self._supported('GAP', 'GAM'):
            raise UnsupportedError(f'point down absent on {self.profile.model}')
        speed = self._speed_units(None)
        out = self._angle(None, float(self.limits['pitch_deg'][0]), speed)
        self._expect_motion('point down', None, out[1], speed)

    def set_follow_mode(self, mode: str, source: str = 'web') -> str:
        """PTZ follow or lock, once, from any surface; the latest mode sent is in force.

        A mode from the web UI or the CLI is saved to the camera file; one from ROS or MAVLink is not.
        Returns the camera's answer, '' where none comes.
        """
        if mode not in FOLLOW_MODES:
            raise ValueError(f'follow mode refused - {mode!r} is not a mode. Send follow or lock.')
        self._require('follow mode', 'PTZ')
        if not self.has_axis('yaw'):
            raise UnsupportedError(
                f'follow mode absent on {self.profile.model}')
        # Listeners end a bridge pointing hold here: its rate loop would drive the yaw against the camera's mode.
        self._emit('follow_mode', {'mode': mode, 'source': source})
        answer = self._ptz(mode, source=source)
        with self._lock:
            self._state['follow_mode_source'] = source
        if source not in BRANCH_SOURCES:
            self._save_block({'gimbal.follow_mode': mode})
        return answer

    def _save_block(self, values: dict) -> None:
        """Emits block_saved {dotted key: value} for the camera file."""
        self._emit('block_saved', dict(values))

    def _armed_gate(self, what: str) -> None:
        """Refuses a maintenance write while armed, or while the MAVLink branch runs and reports no armed state."""
        word = MAINTENANCE_WORDS.get(what, what)
        armed = self.armed()
        if armed is True:
            raise RefusedError(f'{word} refused - vehicle armed. Disarm, then try again.')
        if armed is None and self.vehicle is not None:
            raise RefusedError(f'{word} refused - vehicle armed state unknown. '
                               f'Check the MAVLink link, then try again.')

    def _gimbal_events(self, events: list, reported: bool = False) -> None:
        """Acts on the watch's events: the status, the fault line and last error, the settle of a setup."""
        now = time.monotonic()
        changed = False
        settled = ''
        for name, detail in events:
            if name == 'fault':
                kind, text = detail
                line = f'gimbal  {kind.replace("_", " ")}: {text}'
                self.logger.warning(line)
                self._fault(line)
                if kind == 'repeating_setup':
                    with self._lock:
                        stuck = bool(self._calib_steps) or self._state['calibrating']
                    if stuck:
                        self._calibrate_done()
            elif name == 'calibration_idle':
                self._calibration_idle(detail)
            elif name == 'cleared':
                self.logger.info(f'gimbal  holding after {float(detail):.1f} s')
            elif name == 'settled':
                settled = detail
            changed = True
        if not changed:
            return
        with self._lock:
            state = self._watch.state(now)
            if state != self._watch_state:
                self._watch_state, self._watch_since = state, now
            else:
                state = None
            if reported:
                self._state['gimbal_state_reported'] = True
        if state is not None:
            self._emit('gimbal', {'gimbal_state': state})
        if settled:
            self._after_settle(settled)

    def _gimbal_tick(self, now: float) -> None:
        with self._lock:
            answering = any(self._receiving(t) for t in self._transports())
            events = self._watch.tick(now, answering)
        if events:
            self._gimbal_events(events)

    def _after_settle(self, reason: str) -> None:
        self.logger.info(f'gimbal  settled after the {reason}')
        with self._lock:
            seq = self._calib_seq
            calibrating = self._state['calibrating']
        if reason == 'calibration' and calibrating:
            # The settle is seen on the transport reader; a step that waits on a reply cannot run there.
            threading.Thread(target=self._next_calibration_step, args=(seq,), name=f'{self.name}-calibration',
                             daemon=True).start()

    def _expect_motion(self, what: str, yaw, pitch, speed_units: int) -> None:
        """Registers a check that a motion the camera never answers moved the gimbal toward its target and, for an
        angle, ended on it."""
        self._supersede_checks((yaw, pitch), what)
        if not self._supported('GAA') or getattr(self._tls, 'action', None) is None:
            return
        frame_tag = 'PTZ' if what == 'center' else 'GAP'
        if frame_tag not in getattr(self.profile, 'unanswered', ()):
            return
        with self._lock:
            valid = self._state['attitude_valid']
            here = (self._state['yaw'], self._state['pitch'])
        if not valid:
            return
        dist = self._distance(here, (yaw, pitch))
        if dist < MOTION_CHECK_MIN_DEG:
            return
        dps = max(0.5, speed_units * (float(self.rate_unit_dps) or 0.5)) if speed_units else self.slew_dps
        wait = dist / max(dps, 0.5) + MOTION_CHECK_EXTRA_S
        with self._lock:
            if any(self._distance(k['target'], (yaw, pitch)) < MOTION_CHECK_MIN_DEG for k in self._motion_checks):
                return
            self._motion_checks.append({'due': time.monotonic() + wait, 'what': what, 'target': (yaw, pitch),
                                        'start': here, 'source': self._tls.action[0], 'wait': wait})

    def _supersede_checks(self, target: tuple | None = None, what: str = '') -> None:
        """Ends the motion checks a newer motion replaced: all of them, or those whose target lies
        MOTION_CHECK_MIN_DEG or more from the new target; a repeat of the same target keeps its check, which then
        applies to the newer command and target."""
        with self._lock:
            self._motion_checks = [c for c in self._motion_checks if target is not None
                                   and self._distance(c['target'], target) < MOTION_CHECK_MIN_DEG]
            for c in self._motion_checks:
                c['target'] = tuple(o if n is None else n for o, n in zip(c['target'], target))
                c['what'] = what or c['what']

    @staticmethod
    def _distance(here: tuple, target: tuple) -> float:
        d = 0.0
        for h, t in zip(here, target):
            if t is not None and _finite(h):
                d = max(d, abs(float(h) - float(t)))
        return d

    def _motion_check(self, now: float) -> None:
        with self._lock:
            due = [c for c in self._motion_checks if c['due'] <= now]
            if not due:
                return
            self._motion_checks = [c for c in self._motion_checks if c['due'] > now]
            valid = self._state['attitude_valid']
            here = (self._state['yaw'], self._state['pitch'])
        if not valid:
            return
        limits = self.limits
        ranges = (limits.get('yaw_deg'), limits.get('pitch_deg'))
        for c in due:
            msg = self._motion_miss(c, here, ranges)
            if msg:
                self.logger.warning(msg)
                with self._lock:
                    self._set_error(msg, 'action', c['source'])

    @staticmethod
    def _motion_miss(check: dict, here: tuple, ranges: tuple = (None, None)) -> str:
        """The error line of a due check, '' when every axis ended within MOTION_CHECK_MIN_DEG of its target.

        An axis outside it that had MOTION_CHECK_MIN_DEG or more to go and travelled under MOTION_TOWARD_DEG toward
        the target did not move; any other miss past MOTION_OFF_TARGET_DEG is reported for an angle command with a
        target within the axis's (lo, hi) range only.
        """
        worst = None
        for axis, h, s, t, lim in zip(('yaw', 'pitch'), here, check['start'], check['target'], ranges):
            if t is None or not _finite(h) or abs(h - t) <= MOTION_CHECK_MIN_DEG:
                continue
            # Travel past the target counts as motion: the camera's own angle loop overshoots.
            if _finite(s) and abs(t - s) >= MOTION_CHECK_MIN_DEG and (h - s) * math.copysign(1.0, t - s) \
                    < MOTION_TOWARD_DEG:
                return (f'{check["what"]} not reached - the gimbal did not move toward the target in '
                        f'{check["wait"]:.0f} s. Check the gimbal, then send it again.')
            # A target past the range ends at the gimbal's stop, which no resend moves.
            if lim and not float(lim[0]) <= t <= float(lim[1]):
                continue
            if abs(h - t) > MOTION_OFF_TARGET_DEG and (worst is None or abs(h - t) > abs(worst[1] - worst[2])):
                worst = (axis, h, t)
        if worst is None or check['what'] != 'angle':
            return ''
        axis, h, t = worst
        return f'angle off target - {axis} {h:.1f} deg, expected {t:.1f} +-{MOTION_OFF_TARGET_DEG:g}. Send it again.'

    def calibrate(self, kind: str = 'calibrate') -> str:
        """Gimbal calibration, each frame once without waiting: the full one sends 0C, settles, then 0D.

        Each step holds calibrate_hold_s, then waits for the attitude to settle; a hold without gimbal motion ends
        the calibration with an error. Returns '' where the camera gives no answer, else the camera's answer to the
        first step.
        """
        if kind not in CALIBRATE_KINDS:
            raise ValueError(f'calibrate  {kind!r}, allowed '
                             f'{", ".join(CALIBRATE_KINDS)}')
        self._require('calibrate', 'PTZ')
        steps = CALIBRATE_KINDS[kind]
        codes = self._ptz_codes()
        missing = [s for s in steps if codes is not None and s not in codes]
        if missing:
            raise UnsupportedError(f'gimbal calibration absent on {self.profile.model}')
        runs = getattr(self.profile, 'calibrates_on', None)
        if callable(runs) and not runs(self.mount):
            raise UnsupportedError('gimbal calibration refused - mount inverted.')
        with self._lock:
            self._calib_seq += 1
            seq = self._calib_seq
            self._calib_steps = list(steps)
            self._calib_kind = kind
            self._calib_source = getattr(self._tls, 'action', None)
            self._state['calibrating'] = True
        self._emit('calibrating', {'kind': kind, 'active': True, 'window_s': float(self.calibrate_hold_s) * len(steps)})
        try:
            return self._calibration_step(seq)
        except Exception:
            with self._lock:
                self._calib_steps = []
                self._state['calibrating'] = False
                events = self._watch.end_setup()
            self._emit('calibrating', {'kind': kind, 'active': False, 'window_s': 0.0})
            self._gimbal_events(events)
            raise

    def _calibration_step(self, seq: int) -> str:
        with self._lock:
            if seq != self._calib_seq or not self._calib_steps:
                return ''
            step = self._calib_steps.pop(0)
            self._calib_step = step
            events = self._watch.start_calibration(time.monotonic(), float(self.calibrate_hold_s), seq)
        self._gimbal_events(events)
        self._end_hold()
        reply = self._command(tp.ptz(tp.PTZ_CODES[step]), once=True)
        self.logger.info(f'gimbal  {step.replace("_", " ")} sent, holding {float(self.calibrate_hold_s):.0f} s')
        if self._exposure_polled():
            # IET feedback gives the watch no samples: the hold alone ends the step.
            timer = threading.Timer(float(self.calibrate_hold_s), self._calibration_hold_done, args=(seq,))
            timer.daemon = True
            self._calibrate_timer = timer
            timer.start()
        return '' if reply is None else _answer(reply)

    def _calibration_hold_done(self, seq: int) -> None:
        with self._lock:
            if seq != self._calib_seq:
                return
            self._watch.end_setup()
            more = bool(self._calib_steps)
        if more:
            self._next_calibration_step(seq)
        else:
            self._calibrate_done()

    def _next_calibration_step(self, seq: int) -> None:
        with self._lock:
            more = seq == self._calib_seq and bool(self._calib_steps)
        if not more:
            self._calibrate_done()
            return
        try:
            self._calibration_step(seq)
        except Exception as e:
            self._journal(f'calibration  {e}')
            with self._lock:
                self._calib_steps = []
                events = self._watch.end_setup()
            self._calibrate_done()
            self._gimbal_events(events)

    def _calibration_idle(self, seq) -> None:
        """A calibration step the gimbal never moved for: the camera did not run it; the next step stays unsent."""
        with self._lock:
            if seq != self._calib_seq:
                return
        step = getattr(self, '_calib_step', 'calibrate_horizontal').replace('calibrate_', '')
        msg = (f'gimbal calibration not run - no gimbal motion in {float(self.calibrate_hold_s):.0f} s after the '
               f'{step} calibration. Check the gimbal mount and level, then try again.')
        self.logger.warning(msg)
        source = getattr(self, '_calib_source', None)
        with self._lock:
            if seq != self._calib_seq:
                return
            self._calib_steps = []
            self._set_error(msg, 'action', source[0] if source else 'camera')
        self._calibrate_done()

    def _calibrate_done(self) -> None:
        with self._lock:
            self._calib_steps = []
            was, kind = self._state['calibrating'], self._calib_kind
            self._state['calibrating'] = False
        if was:
            self.logger.info('gimbal  calibration ended')
            self._emit('calibrating', {'kind': kind, 'active': False,
                                       'window_s': 0.0})

    def trim(self, axis: str, steps: int) -> str:
        """Sends |steps| trim frames, each once; returns the camera's last answer, with the count past one step."""
        axis = str(axis).lower()
        if axis not in TRIM_AXES:
            raise ValueError(f'trim axis  {axis!r}, allowed '
                             f'{", ".join(TRIM_AXES)}')
        steps = int(steps)
        if steps == 0 or abs(steps) > TRIM_STEPS_MAX:
            raise ValueError(f'trim refused - {steps} steps. Send a step count from '
                             f'-{TRIM_STEPS_MAX} to {TRIM_STEPS_MAX} other than 0.')
        self._require('trim', 'PTZ')
        name = f'trim_{axis}_{"plus" if steps > 0 else "minus"}'
        answer = ''
        for i in range(abs(steps)):
            if i and self._stop_evt.wait(TRIM_SPACING_S):
                break
            try:
                answer = self._ptz(name)
            except TransportError as e:
                raise TransportError(
                    f'trim  {i} of {abs(steps)} steps sent, {e}') from e
        if not answer:
            return ''
        return answer if abs(steps) == 1 else f'{answer} x{abs(steps)}'

    def trim_clear(self) -> str:
        """PTZ 14, once; returns the camera's answer, '' where none comes."""
        self._require('trim_clear', 'PTZ')
        return self._ptz('trim_clear')

    def set_mount(self, mode: str,
                  install_angle_deg: float | None = None) -> float | None:
        """PTZ hoist or inverted; nose writes the AI install angle and returns its readback."""
        mode = MOUNT_OF_MODE.get(mode, mode)
        if mode not in MOUNTS:
            raise ValueError(f'mount refused - {mode!r} is not a mount. Choose Standard, Inverted or Nose.')
        offered = mount_choices(self.profile)
        if mode not in offered:
            way = f'. Choose {" or ".join(MOUNT_WORDS[m] for m in offered)}.' if offered else ''
            raise UnsupportedError(
                f'{MOUNT_WORDS[mode]} mount absent on {self.profile.model}{way}')
        angle = None
        if mode == 'nose':
            angle = self._write_nose(install_angle_deg)
        else:
            if install_angle_deg is not None:
                raise ValueError(f'mount refused - an install angle applies to the Nose mount '
                                 f'only. Leave it out for {MOUNT_WORDS[mode]}.')
            self._require('set_mount', 'PTZ')
            codes = self._ptz_codes()
            if codes is not None and MOUNTS[mode] not in codes:
                raise UnsupportedError(f'ptz {MOUNTS[mode]} absent on {self.profile.model}. '
                                       f'Send {", ".join(codes)}.')
            self._end_hold()
            # One frame, before the flips: a slow flip reply never delays it, and a second one restarts the setup.
            self._command(tp.ptz(tp.PTZ_CODES[MOUNTS[mode]]), once=True)
            with self._lock:
                # The mount setup replaces a calibration hold: the setup's settle never ends the calibration.
                self._calib_seq += 1
                events = (self._watch.start_setup(time.monotonic(), 'mount change')
                          if self._supported('GAA') else [])
            self._calibrate_done()
            self._gimbal_events(events)
        self.mount = mode
        with self._lock:
            self._state['mount'] = mode
            self._watch.pitch_limit_abs = self._pitch_limit_abs()
        self._save_block({'gimbal.mount': mode})
        if mode != 'nose':
            restarts = self.mount_restarts_camera()
            self._emit('gimbal_setup', {'mount': mode, 'restarts': restarts})
            self._write_flips(mode == 'inverted', restarts)
        return angle

    def mount_restarts_camera(self) -> bool:
        """True on a model that restarts on a mount change."""
        return bool(getattr(self.profile, 'mount_restarts', False))

    def _write_flips(self, on: bool, restarts: bool = False) -> None:
        """Both stream flips with the mount change, on the stream settings read now.

        On a model that restarts on it, the write goes out without a wait and the link drop after it is the restart.
        """
        flips = [s for s in self.profile.settings.values() if s.tag == 'VOM' and _field_of(s) in ('flip_h', 'flip_v')]
        if not flips or not self._supported('VOM'):
            return
        self._read_tag('VOM', retries=0)
        if restarts:
            with self._lock:
                self._restart_until = time.monotonic() + RESTART_EXPECTED_S
        self._write_group('VOM', [(s, bool(on)) for s in flips], wait=not restarts)
        self._save({s.name: bool(on) for s in flips})
        self._emit('settings', {s.name: bool(on) for s in flips})

    def _write_nose(self, deg: float | None) -> float:
        if deg is None:
            deg = self.install_angle_deg
        if deg is None:
            deg = (getattr(self.profile, 'install_angle_deg', None)
                   or INSTALL_ANGLE_DEFAULT_DEG)
        lo, hi = INSTALL_ANGLE_DEG
        if _finite(deg) and lo <= deg <= hi and self._ai is not None:
            try:
                up = bool(self._ai.connected())
            except Exception:
                up = False
            if not up:
                raise TransportError('Nose mount refused - AI channel down. '
                                     'Check the camera link, then try again.')
        self.set_install_angle(deg)
        with self._lock:
            return self._state['install_angle_deg']

    def attitude_stream(self, rate_hz: int) -> None:
        """GAA at rate_hz now and at every later connect, in place of the profile gimbal.attitude_stream_hz."""
        self._require('attitude_stream', 'GAA')
        rate = int(rate_hz)
        if not 0 <= rate <= tp.STREAM_RATE_MAX_HZ:
            raise ValueError(f'attitude stream  {rate} Hz, expected 0 to '
                             f'{tp.STREAM_RATE_MAX_HZ} Hz')
        self._command(tp.attitude_stream(rate))
        with self._lock:
            self._applied['attitude_stream_hz'] = rate
            self._gaa_sent = time.monotonic()
            self._await_gac = rate > 0

    def read_gimbal_version(self) -> str:
        """Raw reply text of the gimbal version query."""
        raw = self._gimbal_raw(tp.GIMBAL_VERSION_REQUEST)
        text = tp.parse_gimbal_version(raw)
        with self._lock:
            self._state['gimbal_version'] = text
            boot = _GIMBAL_BOOT_RE.search(text)
            events = self._watch.set_boot_mode(bool(boot and boot.group('b') == '1'))
        if events:
            self._gimbal_events(events, reported=True)
        return text

    def _gimbal_raw(self, payload: bytes) -> bytes:
        if self._transport is None:
            raise TransportError('gimbal version  not started')
        return self._transport.request_raw(payload, self.timeout)

    def _geotag_position(self):
        if not (self.geotag_on_camera and self._ai_up and self._ai_offers('geotag_capture')
                and self.vehicle is not None):
            return None
        try:
            status = getattr(self.vehicle, 'global_status', None)
            if callable(status) and status() == GLOBAL_LOST:
                return None
            pos = self.vehicle.global_position()
        except Exception:
            return None
        if pos is None or not (_finite(pos.lat) and _finite(pos.lon)):
            return None
        return pos.lat, pos.lon

    def _card_photo_available(self) -> bool:
        return self._supported('CAP')

    def _host_photo_available(self) -> bool:
        rec = self._host_recorder
        available = getattr(rec, 'photo_available', None)
        if not callable(getattr(rec, 'photo', None)):
            return False
        try:
            return bool(available()) if callable(available) else True
        except Exception:
            return False

    def select_targets(self) -> tuple:
        """Targets the model has a capture box for: card with CAP or REC, host with a profile stream."""
        return tuple(t for t, has in (('card', self._supported('CAP', 'REC')),
                                      ('host', bool(getattr(self.profile, 'streams', None)))) if has)

    def capture_targets(self) -> tuple:
        """Targets a capture() without targets takes: recording.card and recording.host where each can take a photo."""
        return tuple(t for t, on in (
            ('card', self.recording.get('card') and self._card_photo_available()),
            ('host', self.recording.get('host') and self._host_photo_available())) if on)

    def capture_streams(self, streams=None) -> list:
        """The streams a host capture saves: the named ones, else recording.streams, else the main stream."""
        offered = list(getattr(self.profile, 'streams', None) or {})
        if streams is not None:
            chosen = [str(x) for x in streams]
            unknown = [x for x in chosen if x not in offered]
            if unknown or not chosen:
                raise ValueError(f'capture streams {chosen}, expected {" or ".join(offered) or "none"}')
            return [x for x in offered if x in chosen]
        stored = [str(x) for x in (self.recording.get('streams') or [])]
        chosen = [x for x in offered if x in stored]
        if chosen:
            return chosen
        if MAIN_STREAM in offered:
            return [MAIN_STREAM]
        return offered[:1]

    def capture(self, targets=None, streams=None) -> dict:
        """One photo on the named targets, else on capture_targets(); returns {index, card, host, host_file,
        host_files, refusal}.

        card and host read on or refused; off for a target the photo did not take, absent where the model lacks it.
        The host saves every stream of capture_streams(streams), all under one stamp.
        """
        chosen_streams = self.capture_streams(streams)
        stamp = media.capture_stamp()
        if targets is not None:
            card, host = self._chosen_targets(
                targets, 'capture', 'CAP', self._host_photo_available,
                f'capture refused - no decoded stream of {self.name}. Check the bridge log.')
        else:
            card, host = (t in self.capture_targets() for t in RECORD_TARGETS)
            if not card and not host:
                if self.recording.get('host'):
                    raise RefusedError(
                        f'capture refused - no decoded stream of {self.name}. '
                        f'Check the bridge log.')
                self._require('capture', 'CAP')
                raise RefusedError(NO_PHOTO_TARGET_REFUSAL)
        results: dict = {}
        worker = None
        if host and card:
            # Both targets take the same moment: the host frame is fetched while CAP goes out.
            worker = threading.Thread(target=lambda: results.update(host=self._photo_host(chosen_streams, stamp)),
                                      name=f'{self.name}_photo', daemon=True)
            worker.start()
        if card:
            results['card'] = self._photo_card()
        if worker is not None:
            worker.join()
        elif host:
            results['host'] = self._photo_host(chosen_streams, stamp)
        present = {'card': self._card_photo_available(), 'host': self._host_photo_available()}
        out = {t: results[t][0] if t in results else (TARGET_OFF if present[t] else TARGET_ABSENT)
               for t in RECORD_TARGETS}
        out['host_file'] = results['host'][3] if 'host' in results else ''
        out['host_files'] = list(results['host'][5]) if 'host' in results else []
        out['refusal'] = '; '.join(results[t][1] for t in RECORD_TARGETS if t in results and results[t][1])
        ok = any(r[0] == PHOTO_OK for r in results.values())
        with self._lock:
            if ok:
                self._state['image_count'] += 1
            out['index'] = self._state['image_count'] if ok else 0
            self._photo = {t: out[t] if t in results else TARGET_OFF for t in RECORD_TARGETS}
            self._photo.update(host_file=out['host_file'], host_files=out['host_files'], refusal=out['refusal'])
        self._emit('capture', {'index': out['index'], 'success': ok, 't_mono': time.monotonic(),
                               'geotag': bool(results.get('card', (0, 0, 0, 0, False))[4]),
                               'host_file': out['host_file'], 'host_files': out['host_files'],
                               'targets': dict(out)})
        if not ok:
            failed = list(results.values())
            if len(failed) == 1 and failed[0][2] is not None:
                raise failed[0][2]
            raise RefusedError(out['refusal'])
        return out

    def _photo_card(self) -> tuple:
        """(on or refused, refusal, exception to raise for a card-only photo, host file, geotag, host files)."""
        with self._lock:
            no_card = self._sd_known and not self._state['sd_present']
        if no_card:
            return TARGET_REFUSED, PHOTO_NO_CARD_REFUSAL, None, '', False, ()
        pos = self._geotag_position()
        try:
            if pos is None:
                # A resent CAP takes another photo; the echo confirms.
                self._request(tp.capture(
                    crlf=bool(getattr(self.profile, 'cap_crlf', False))),
                    retries=0)
            else:
                self._ai_call('capture', 'capture_geotag', *pos)
        except Exception as e:
            return TARGET_REFUSED, f'card refused - {e}. Check the camera link.', e, '', False, ()
        return PHOTO_OK, '', None, '', pos is not None, ()

    def _photo_host(self, streams: list, stamp: str) -> tuple:
        """(on or refused, refusal, None, first host file, False, host files) of one frame per stream."""
        try:
            reply = dict(_call_accepting(self._host_recorder.photo, streams=list(streams), stamp=stamp) or {})
        except Exception as e:
            return TARGET_REFUSED, f'{HOST_PHOTO_REFUSED}{e}. Check the bridge log.', None, '', False, ()
        files = tuple(str(f) for f in (reply.get('files') or ()) if f)
        first = str(reply.get('file') or (files[0] if files else ''))
        if not reply.get('ok'):
            message = str(reply.get('message') or f'{HOST_PHOTO_REFUSED}no reason given. '
                          'Check the bridge log.')
            return TARGET_REFUSED, message, None, '', False, ()
        return PHOTO_OK, '', None, first, False, files or ((first,) if first else ())

    def _photo_view(self) -> dict:
        """Caller holds self._lock."""
        out = dict(self._photo)
        if not self._card_photo_available():
            out['card'] = TARGET_ABSENT
        if not self._host_photo_available():
            out['host'] = TARGET_ABSENT
        return out

    def capture_interval(self, count: int, interval_s: float, targets=None, streams=None) -> dict:
        """First photo now, then one every interval_s on the same targets; count 0 runs on; returns the first."""
        count, interval_s = int(count), float(interval_s)
        if count < 0:
            raise ValueError(f'capture count  {count}, expected >= 0')
        if not interval_s > 0:
            raise ValueError(f'capture interval_s  {interval_s}, '
                             f'expected > 0')
        streams = self.capture_streams(streams)
        first = self.capture(targets, streams)
        left = None if count == 0 else count - 1
        with self._lock:
            if left == 0:
                self._interval = None
            else:
                self._interval = {'left': left, 'interval': interval_s,
                                  'next': time.monotonic() + interval_s,
                                  'targets': None if targets is None else list(targets),
                                  'streams': list(streams)}
            self._state['interval_active'] = self._interval is not None
            self._state['interval_s'] = interval_s
        self._interval_announce(True)
        return first

    def capture_stop(self) -> bool:
        with self._lock:
            active = self._interval is not None
            self._interval = None
            self._state['interval_active'] = False
        self._interval_announce(False)
        return active

    def _interval_announce(self, active: bool) -> None:
        """interval names the surface, so an interval capture another surface runs stops."""
        action = getattr(self._tls, 'action', None)
        self._emit('interval', {'active': bool(active), 'source': action[0] if action else ''})

    def _interval_tick(self, now: float) -> None:
        with self._lock:
            iv = self._interval
            if iv is None or now < iv['next']:
                return
            iv['next'] += iv['interval']
            if iv['next'] < now:
                iv['next'] = now + iv['interval']
        try:
            self.capture(iv.get('targets'), iv.get('streams'))
        except (TransportError, UnsupportedError, ValueError) as e:
            self.logger.warning(f'capture interval  {e}')
        with self._lock:
            if self._interval is iv and iv['left'] is not None:
                iv['left'] -= 1
                if iv['left'] <= 0:
                    self._interval = None
                    self._state['interval_active'] = False

    def set_recording_config(self, cfg: dict | None) -> None:
        """The merged recording block: card and host select the targets of record()."""
        merged = dict(RECORDING_DEFAULTS)
        merged.update({k: v for k, v in (cfg or {}).items() if v is not None})
        merged['card'] = _flag(merged['card'])
        merged['host'] = _flag(merged['host'])
        with self._lock:
            self.recording = merged
            self._targets['host_dir_max_mb'] = float(merged.get('max_mb') or 0)

    def set_host_recorder(self, recorder) -> None:
        """Host recorder that the record commands drive for the host target."""
        self._host_recorder = recorder

    def _card_target(self) -> bool:
        return bool(self.recording.get('card')) and self._supported('REC')

    def _host_available(self) -> bool:
        rec = self._host_recorder
        if rec is None:
            return False
        available = getattr(rec, 'available', None)
        try:
            return bool(available()) if callable(available) else True
        except Exception:
            return False

    def _host_target(self) -> bool:
        return bool(self.recording.get('host')) and self._host_available()

    def record_available(self) -> bool:
        """True when record() has at least one target to start."""
        return self._card_target() or self._host_target()

    def record_targets(self) -> tuple:
        """Targets a record() without targets starts: recording.card and recording.host where each can record."""
        return tuple(t for t, on in (('card', self._card_target()), ('host', self._host_target())) if on)

    def record(self, on: bool, targets=None, streams=None) -> dict:
        """Starts or stops the named targets, else every enabled target; returns state recording_targets.

        A start records every stream of capture_streams(streams) on the host; a stop ends every host stream.
        """
        on = bool(on)
        chosen_streams = self.capture_streams(streams) if on else None
        if targets is not None:
            card, host = self._chosen_targets(
                targets, 'record', 'REC', self._host_available,
                f'record refused - no video stream of {self.name}. Check the bridge log.')
        else:
            card, host = self._card_target(), self._host_target()
        if not card and not host:
            if self.recording.get('host'):
                raise RefusedError(
                    f'record refused - no video stream of {self.name}. '
                    f'Check the bridge log.')
            self._require('record', 'REC')
            raise RefusedError(NO_TARGET_REFUSAL)
        # Each target runs whatever the other answered: a refusal stops nothing.
        results = {}
        if card:
            results['card'] = self._record_card(on)
        if host:
            results['host'] = self._record_host(on, chosen_streams)
        self._apply_targets(results)
        failed = [r for r in results.values() if r[1]]
        if len(failed) == len(results):
            if len(failed) == 1 and isinstance(failed[0][2], TransportError):
                raise failed[0][2]
            raise RefusedError('; '.join(r[1] for r in failed))
        return self.state['recording_targets']

    def _chosen_targets(self, targets, what: str, tag: str, host_ok: Callable[[], bool], host_refusal: str) -> tuple:
        """(card, host) of an explicit target list; the recording.card and recording.host defaults do not apply."""
        chosen = [str(t) for t in targets]
        unknown = [t for t in chosen if t not in RECORD_TARGETS]
        if unknown or not chosen:
            raise ValueError(f'{what} targets {chosen}, expected card, host or both')
        if 'card' in chosen:
            self._require(what, tag)
        if 'host' in chosen and not host_ok():
            raise RefusedError(host_refusal)
        return 'card' in chosen, 'host' in chosen

    def _record_card(self, on: bool) -> tuple:
        """(value or None to keep the last one, refusal, exception)."""
        with self._lock:
            no_card = (on and self._sd_known
                       and not self._state['sd_present'])
        if no_card:
            return TARGET_REFUSED, NO_CARD_REFUSAL, None
        try:
            self._request(tp.record('start' if on else 'stop'))
        except TransportError as e:
            return ((TARGET_REFUSED if on else None),
                    f'card refused - {e}. Check the camera link.', e)
        return (TARGET_ON if on else TARGET_OFF), '', None

    def _record_host(self, on: bool, streams: list | None = None) -> tuple:
        try:
            if on:
                reply = dict(_call_accepting(self._host_recorder.record, on, streams=list(streams or []) or None,
                                             stamp=media.capture_stamp()) or {})
            else:
                reply = dict(self._host_recorder.record(on) or {})
        except Exception as e:
            return ((TARGET_REFUSED if on else None),
                    f'{HOST_RECORD_REFUSED}{e}. Check the bridge log.', e)
        with self._lock:
            if reply.get('file') is not None:
                self._targets['host_file'] = str(reply['file'])
            self._take_usage(reply.get('used_mb'), reply.get('max_mb'))
        if not reply.get('ok'):
            message = str(reply.get('message') or f'{HOST_RECORD_REFUSED}no reason given. '
                          'Check the bridge log.')
            return (TARGET_REFUSED if on else None), message, None
        return (TARGET_ON if on else TARGET_OFF), '', None

    def _take_usage(self, used, cap) -> None:
        """Caller holds self._lock."""
        if _finite(used):
            self._targets['host_dir_used_mb'] = float(used)
        if _finite(cap):
            self._targets['host_dir_max_mb'] = float(cap)

    def _stamp_target(self, target: str, value) -> None:
        """Caller holds self._lock: the bridge clock start of a target that turns on."""
        if value == TARGET_ON:
            self._target_since.setdefault(target, time.monotonic())
        elif value is not None:
            self._target_since.pop(target, None)

    def _apply_targets(self, results: dict) -> None:
        with self._lock:
            for target, (value, _refusal, _e) in results.items():
                if value is not None:
                    self._targets[target] = value
                    self._stamp_target(target, value)
            self._targets['refusal'] = '; '.join(
                r[1] for r in results.values() if r[1])
            self._card_refusal = results.get('card', (None, '', None))[1]
            any_on = self._any_target_on()
        self._set_recording(any_on)

    def _any_target_on(self) -> bool:
        """Caller holds self._lock."""
        return any(self._targets[t] == TARGET_ON for t in RECORD_TARGETS)

    def _targets_view(self) -> dict:
        """Caller holds self._lock."""
        # Absent is a target that cannot record.
        out = dict(self._targets)
        if not self._supported('REC'):
            out['card'] = TARGET_ABSENT
        if out['host'] != TARGET_ON and not self._host_available():
            out['host'] = TARGET_ABSENT
        now = time.monotonic()
        for t in RECORD_TARGETS:
            since = self._target_since.get(t)
            out[f'{t}_s'] = round(now - since, 1) if out[t] == TARGET_ON and since is not None else 0.0
        return out

    def record_toggle(self) -> bool:
        """record() with the opposite of state recording; the card state is read first."""
        if self._card_target():
            try:
                self._read_record_status()
            except (TransportError, tp.ProtocolError):
                pass
        with self._lock:
            on = not self._state['recording']
        self.record(on)
        return self.state['recording']

    def _set_recording(self, recording: bool) -> None:
        with self._lock:
            changed = self._state['recording'] != recording
            self._state['recording'] = recording
            if recording and self._state['recording_since_mono'] is None:
                self._state['recording_since_mono'] = time.monotonic()
            elif not recording:
                self._state['recording_since_mono'] = None
            targets = self._targets_view()
        if changed:
            self._emit('record', {'recording': recording,
                                  'targets': targets})

    def _read_record_status(self) -> None:
        card_on = tp.parse_record_status(self._request(tp.record_status()))
        with self._lock:
            no_card = self._sd_known and not self._state['sd_present']
            if card_on:
                self._targets['card'] = TARGET_ON
                self._stamp_target('card', TARGET_ON)
                self._drop_card_refusal()
            elif self._targets['card'] != TARGET_REFUSED:
                self._targets['card'] = TARGET_OFF
                self._stamp_target('card', TARGET_OFF)
            elif no_card:
                # The REC reply proves the link: only a missing card still refuses.
                if self._card_refusal != NO_CARD_REFUSAL:
                    self._drop_card_refusal()
                    self._card_refusal = NO_CARD_REFUSAL
                    self._targets['refusal'] = '; '.join(
                        r for r in (NO_CARD_REFUSAL,
                                    self._targets['refusal']) if r)
            else:
                self._targets['card'] = TARGET_OFF
                self._stamp_target('card', TARGET_OFF)
                self._drop_card_refusal()
            any_on = self._any_target_on()
        self._set_recording(any_on)

    def _drop_card_refusal(self) -> None:
        """Caller holds self._lock."""
        card, refusal = self._card_refusal, self._targets['refusal']
        if card and refusal.startswith(card):
            self._targets['refusal'] = refusal[len(card):].removeprefix('; ')
        self._card_refusal = ''

    def _refresh_host_usage(self) -> None:
        self._take_host_stop()
        usage = getattr(self._host_recorder, 'usage', None)
        if not callable(usage):
            return
        try:
            used, cap, newest = usage()
        except Exception:
            return
        with self._lock:
            self._take_usage(used, cap)
            if newest and self._targets['host'] == TARGET_ON:
                self._targets['host_file'] = str(newest)

    def _take_host_stop(self) -> None:
        """Marks the host target refused with the reason when the video node ended its recording."""
        stopped = getattr(self._host_recorder, 'stopped', None)
        if not callable(stopped):
            return
        try:
            reason = str(stopped() or '')
        except Exception:
            return
        if not reason:
            return
        with self._lock:
            if self._targets['host'] != TARGET_ON:
                return
            self._targets['host'] = TARGET_REFUSED
            self._stamp_target('host', TARGET_REFUSED)
            self._targets['refusal'] = '; '.join(
                r for r in (self._card_refusal, reason) if r)
            any_on = self._any_target_on()
        self.logger.warning(f'record  host refused - {reason}')
        self._set_recording(any_on)
        if any_on:
            # The card keeps recording, so _set_recording detects no change.
            with self._lock:
                targets = self._targets_view()
            self._emit('record', {'recording': True, 'targets': targets})

    def _has_lens_select(self) -> bool:
        """True where tele and wide lens selection applies: profile lens_switch, else a hybrid zoom."""
        if not self._supported('DZM') or not self._zoom_steps():
            return False
        switch = getattr(self.profile, 'lens_switch', None)
        if switch is not None:
            return bool(switch)
        kind = getattr(self.profile, 'zoom_kind', None)
        if kind is not None:
            return kind == 'hybrid'
        return self._model_key().startswith(TELE_MODELS)

    def _zoom_steps(self) -> bool:
        """False on a zoom the camera moves in and out only, with no step to read, reach or preset."""
        return bool(getattr(self.profile, 'zoom_steps', True))

    def _require_steps(self, what: str) -> None:
        self._require(what, 'DZM')
        if not self._zoom_steps():
            raise UnsupportedError(f'zoom step absent on {self.profile.model}. Use zoom in or out.')

    def _set_zoom(self, step: int) -> tuple:
        lens = ''
        if self._has_lens_select():
            if self.zoom_step_max and self.zoom_step_max < TELE_FROM_STEP:
                # No step of this model reaches the telephoto step, so the step read does not name the lens.
                lens = self._lens_chosen
            else:
                lens = 'tele' if step >= TELE_FROM_STEP else 'wide'
        factor = math.nan
        zf = self.zoom_factor
        if zf and lens != 'tele':
            denominator = float(zf['num']) - float(zf['per_step']) * step
            if denominator > 0:
                factor = float(zf['num']) / denominator
        with self._lock:
            changed = (self._state['zoom_step'], self._state['lens']) != (
                step, lens)
            self._state['zoom_step'] = step
            self._state['zoom_factor'] = factor
            self._state['lens'] = lens
        if changed:
            self._emit('zoom', {'step': step, 'step_max': self.zoom_step_max,
                                'factor': factor, 'lens': lens})
        return step, factor, lens

    def _read_zoom(self) -> tuple:
        data = self._request(tp.zoom_get()).data
        return self._set_zoom(tp.to_int(data))

    def read_zoom(self) -> tuple:
        """(step, factor, lens); factor NaN without a published formula."""
        self._require_steps('read_zoom')
        return self._read_zoom()

    def _dzm(self, code: str, retries: int | None = None) -> None:
        self._command(tp.zoom_set(code), retries=retries)

    def _zoom_command(self) -> int:
        """A zoom command that ends the step target, the continuous zoom and the zoom_to_step in progress."""
        with self._lock:
            self._zoom_seq += 1
            seq = self._zoom_seq
            self._zoom_goal = None
            self._zoom_check = None
            self._zoom_dir = 0
        self._zoom_announce()
        return seq

    def _zoom_announce(self) -> None:
        """zoom_command names the surface, so a repeating zoom of another surface stops."""
        action = getattr(self._tls, 'action', None)
        self._emit('zoom_command', {'source': action[0] if action else ''})

    def zoom_locked(self) -> str:
        """The reason every zoom command is refused, '' while the zoom is free."""
        with self._lock:
            if self._zoom_lock_reason and time.monotonic() < self._zoom_lock_until:
                return self._zoom_lock_reason
            return ''

    def _zoom_gate(self) -> None:
        reason = self.zoom_locked()
        if reason:
            raise RefusedError(ZOOM_LOCK_TEXT.format(reason=reason))

    def zoom_lock(self, reason: str, ttl_s: float = ZOOM_LOCK_TTL_S, step: int | None = None,
                  timeout_s: float = ZOOM_TIMEOUT_S) -> int | None:
        """Refuses every zoom command for ttl_s, naming reason; a call while held renews it. With step, the zoom is
        driven to that step first and the step reached is returned; a zoom in progress ends."""
        with self._lock:
            self._zoom_lock_reason = str(reason or 'locked')
            self._zoom_lock_until = time.monotonic() + max(0.0, float(ttl_s))
        if step is None:
            return None
        if not (self._supported('DZM') and self._zoom_steps()):
            return None
        return self._drive_zoom(int(step), timeout_s)

    def zoom_unlock(self) -> None:
        with self._lock:
            self._zoom_lock_reason = ''
            self._zoom_lock_until = 0.0

    def zoom_preset(self, name: str) -> int:
        self._require_steps('zoom_preset')
        if name not in ZOOM_PRESET_CODES:
            raise ValueError(f'zoom  {name!r}, allowed '
                             f'{", ".join(ZOOM_PRESET_NAMES)}')
        self._zoom_gate()
        self._zoom_command()
        self._dzm(ZOOM_PRESET_CODES[name])
        return self._read_zoom()[0]

    def zoom_step(self, direction) -> int:
        """One DZM 0A or 0B sent once, confirmed by a DZM read; -1 on a zoom without steps."""
        self._require('zoom_step', 'DZM')
        code = self._zoom_code(direction)
        self._zoom_gate()
        self._zoom_command()
        with self._lock:
            before = self._state['zoom_step']
        self._dzm(code, retries=0)
        if not self._zoom_steps():
            return -1
        return self._read_zoom_landed(before)

    def _read_zoom_landed(self, before: int) -> int:
        """The step read after one DZM step; a read still at the step before repeats for up to ZOOM_SETTLE_S."""
        end = time.monotonic() + ZOOM_SETTLE_S
        step = self._read_zoom()[0]
        while step == before and time.monotonic() < end:
            time.sleep(ZOOM_REREAD_S)
            step = self._read_zoom()[0]
        return step

    @staticmethod
    def _zoom_code(direction) -> str:
        if direction in ZOOM_STEP_CODES:
            return ZOOM_STEP_CODES[direction]
        if _finite(direction) and direction != 0:
            return ZOOM_STEP_CODES['in' if direction > 0 else 'out']
        raise ValueError(f'zoom direction  {direction!r}, allowed in, out, '
                         f'+1, -1')

    def zoom_to_step(self, step: int, timeout_s: float = ZOOM_TIMEOUT_S
                     ) -> int:
        """Drives the DZM step to a target; returns the step reached."""
        return self._drive_zoom(self._zoom_target('zoom_to_step', step), timeout_s)

    def _zoom_target(self, what: str, step: int) -> int:
        self._require_steps(what)
        target = int(step)
        if target < 0 or (self.zoom_step_max and target > self.zoom_step_max):
            raise ValueError(f'zoom step  {target}, expected 0 to '
                             f'{self.zoom_step_max}')
        self._zoom_gate()
        return target

    def _drive_zoom(self, target: int, timeout_s: float) -> int:
        deadline = time.monotonic() + float(timeout_s)
        seq = self._zoom_command()
        if self._ai_offers('zoom_ratio'):
            self._ai_call('zoom_to_step', 'set_zoom_step', target)
            current = self._read_zoom()[0]
            while current != target and time.monotonic() < deadline and self._zoom_seq == seq:
                time.sleep(0.1)
                current = self._read_zoom()[0]
            return current
        current = self._read_zoom()[0]
        stalled = 0
        last_dir = 0
        flips = 0
        while current != target and time.monotonic() < deadline and self._zoom_seq == seq:
            direction = 1 if target > current else -1
            if last_dir and direction != last_dir:
                flips += 1
                if flips >= 2:
                    break
            last_dir = direction
            self._dzm(ZOOM_STEP_CODES['in' if direction > 0 else 'out'],
                      retries=0)
            new = self._read_zoom_landed(current)
            stalled = stalled + 1 if new == current else 0
            current = new
            if stalled >= ZOOM_STALL_READS:
                break
        return current

    def set_lens(self, lens: str) -> int:
        if lens not in LENS_CODES:
            raise ValueError(f'lens  {lens!r}, allowed '
                             f'{", ".join(LENS_CODES)}')
        if not self._has_lens_select():
            raise UnsupportedError(f'lens choice absent on {self.profile.model}')
        self._zoom_gate()
        self._zoom_command()
        self._dzm(LENS_CODES[lens], retries=0)
        self._lens_chosen = lens
        return self._read_zoom()[0]

    def zoom_continuous(self, direction: float) -> None:
        """Sends DZM 0A or 0B at zoom_continuous_hz until 0 or the watchdog, then reads the step."""
        self._require('zoom_continuous', 'DZM')
        d = 0 if not _finite(direction) or direction == 0 else (
            1 if direction > 0 else -1)
        if d:
            self._zoom_gate()
        now = time.monotonic()
        with self._lock:
            changed = d != self._zoom_dir
            if changed:
                self._zoom_next = now
            if d:
                self._zoom_goal = None
                self._zoom_check = None
                self._zoom_seq += 1
            self._zoom_dir = d
            self._zoom_cmd_time = now
        if changed:
            self._zoom_announce()

    def zoom_goto(self, step: int) -> int:
        """Sets the zoom target and returns it; the worker steps toward the newest target, then reads and corrects."""
        target = self._zoom_target('zoom_goto', step)
        if self._ai_offers('zoom_ratio'):
            self._ai_call('zoom_goto', 'set_zoom_step', target)
            with self._lock:
                self._zoom_seq += 1
                self._zoom_dir = 0
                self._zoom_goal = None
                self._zoom_read_due = True
            self._zoom_announce()
            return target
        with self._lock:
            known = self._zoom_est if (self._zoom_goal is not None or self._zoom_check is not None) else None
            current = self._state.get('zoom_step') if known is None else known
        if current is None or current < 0:
            current = self._read_zoom()[0]
        action = getattr(self._tls, 'action', None)
        with self._lock:
            if self._zoom_goal is None and self._zoom_check is None:
                self._zoom_est = int(current)
            self._zoom_goal = target
            self._zoom_check = None
            self._zoom_fixes = 0
            self._zoom_dist = abs(target - int(current))
            self._zoom_source = action[0] if action else ''
            self._zoom_seq += 1
            # A target ends a continuous zoom; the send floor keeps its place.
            self._zoom_dir = 0
        self._zoom_announce()
        return target

    def _settle_zoom(self) -> int:
        """Reads the step after a target is reached until two reads agree, then sends the camera back toward a missed
        target, or reports the miss once corrections stop bringing it closer."""
        step = self._read_zoom()[0]
        with self._lock:
            check = self._zoom_check
            if check is None or self._zoom_goal is not None or self._zoom_dir:
                return step
            if step != self._zoom_seen:
                self._zoom_seen = step
                self._zoom_settle_at = time.monotonic() + ZOOM_SETTLE_S
                return step
            self._zoom_check = None
            self._zoom_est = step
            dist = abs(step - check)
            if dist == 0:
                return step
            if dist >= self._zoom_dist:
                self._zoom_fixes += 1
            self._zoom_dist = dist
            if self._zoom_fixes < ZOOM_GOTO_CORRECTIONS:
                self._zoom_goal = check
                return step
            msg = f'zoom not reached - step {step}, target {check}. Send the step again.'
            if self._zoom_source:
                self._set_error(msg, 'action', self._zoom_source)
        self.logger.warning(msg)
        return step

    def _zoom_tick(self, now: float) -> None:
        with self._lock:
            d = self._zoom_dir
            if d and now - self._zoom_cmd_time > self.zoom_cmd_timeout_s:
                d = self._zoom_dir = 0
            if d == 0 and self._zoom_goal is not None:
                goal, est = self._zoom_goal, self._zoom_est
                if est is None or est == goal:
                    self._zoom_goal = None
                    self._zoom_check = goal
                    self._zoom_read_due = False
                    self._zoom_seen = None
                    self._zoom_settle_at = now + ZOOM_SETTLE_S
                    return
                if now < self._zoom_next:
                    return
                d = 1 if goal > est else -1
                self._zoom_est = est + d
            elif d == 0:
                if self._zoom_check is not None:
                    if self._zoom_settle_at is not None and now >= self._zoom_settle_at:
                        self._zoom_settle_at = None
                        self._queue_jobs({'DZM': self._settle_zoom})
                    return
                if now - self._zoom_sent_at < ZOOM_SETTLE_S:
                    return
                read, self._zoom_read_due = self._zoom_read_due, False
                if read and self._zoom_steps():
                    self._queue_jobs({'DZM': self._read_zoom})
                return
            elif now < self._zoom_next:
                return
            hz = self.zoom_continuous_hz if self.zoom_continuous_hz > 0 else (
                ZOOM_CONTINUOUS_HZ)
            period = 1.0 / hz
            self._zoom_next += period
            # A step late by a whole period resyncs instead of bursting to catch up.
            if self._zoom_next <= now:
                self._zoom_next = now + period
            self._zoom_read_due = True
            self._zoom_sent_at = now
        self._send(tp.zoom_set(ZOOM_STEP_CODES['in' if d > 0 else 'out']))

    def set_palette(self, name: str) -> str:
        return self.set_setting('palette', name)

    def _setting(self, name: str) -> Setting:
        if name in RETIRED_SETTINGS:
            raise UnsupportedError(RETIRED_SETTINGS[name])
        setting = self.profile.settings.get(name)
        if setting is None or not self._offered(setting):
            raise UnsupportedError(f'{name} absent on {self.profile.model}')
        return setting

    def _offered(self, setting: Setting) -> bool:
        if setting.tag == AI_TAG:
            return True
        if setting.tag == AT_TAG:
            return self._at_light() is not None
        return self._supported(setting.tag)

    def _at_light(self) -> str | None:
        """The profile at function that switches the light, None without one."""
        funcs = tuple((getattr(self.profile, 'at', None) or {}).get('functions', ()))
        return next((f for f in AT_LIGHTS if f in funcs), None)

    def send_at(self, text: str) -> None:
        """One AT text command with CR LF, on the profile at link where it names one, else the control link.

        No reply is read.
        """
        payload = tp.at_command(text)
        at = getattr(self.profile, 'at', None) or {}
        port = at.get('port')
        if port is None:
            transport = self._transport
            if transport is None:
                raise TransportError(f'{text}  not started')
            transport.send_raw(payload)
            return
        kind = str(at.get('kind') or 'tcp')
        try:
            if kind == 'udp':
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                    sock.sendto(payload, (self.ip, int(port)))
            else:
                with socket.create_connection((self.ip, int(port)), timeout=self.timeout) as sock:
                    sock.sendall(payload)
        except OSError as e:
            raise TransportError(f'{text}  {kind} {self.ip}:{port} {e}') from e

    def _needs_ai(self, what: str) -> UnsupportedError:
        """Absent on a model without an AI block; refused where the AI channel of the model is not open."""
        word = AI_WORDS.get(what, what)
        if not getattr(self.profile, 'ai', None):
            return UnsupportedError(f'{word} absent on {self.profile.model}')
        return RefusedError(f'{word} refused - AI channel not open on {self.name}. Check the bridge log.')

    def _ai_call(self, what: str, method: str, *args):
        if self._ai is None:
            raise self._needs_ai(what)
        fn = getattr(self._ai, method, None)
        if not callable(fn):
            raise UnsupportedError(f'{AI_WORDS.get(what, what)} absent on the AI channel')
        return fn(*args)

    def _cached(self, name: str) -> Any:
        setting = self.profile.settings.get(name)
        if setting is None:
            return None
        if setting.tag == AI_TAG:
            return self._ai_settings.get(name)
        if setting.tag == AT_TAG:
            return self._at_settings.get(name)
        key = _field_of(setting) if setting.tag in COMPOSITE_TAGS else 'value'
        return self._fields.get(setting.tag, {}).get(key)

    def _composite_fields(self, tag: str) -> dict:
        fields = dict(COMPOSITE_DEFAULTS[tag])
        for s in self.profile.settings.values():
            if s.tag == tag:
                fields[_field_of(s)] = s.default
        if tag not in self._fields:
            self._read_tag(tag)
        fields.update({k: v for k, v in self._fields.get(tag, {}).items()
                       if v is not None or k == 'secondary'})
        return fields

    @staticmethod
    def _secondary_code(value) -> str | None:
        if value is None:
            return None
        return tp.NO_LENS if value == SECONDARY_NONE else value

    def _write_frame(self, tag: str, fields: dict) -> tp.Frame:
        if tag == 'VOM':
            return tp.video_output_set(
                bool(fields['flip_h']), bool(fields['flip_v']),
                int(fields['fps']), int(fields['gop']),
                int(fields['bitrate_kbps']), VIDEO_OUTPUT_ON)
        if tag == 'IQE':
            return tp.image_quality_set(
                *(int(fields[k]) for k in ('lens',) + IQE_FIELDS))
        if tag == 'EXT':
            # EXT X1 1 starts the thermal vignetting calibration.
            return tp.ext_set(False, bool(fields['osd']), bool(fields['led']))
        if tag == 'VID':
            return tp.record_resolution_set(
                fields['main'], self._secondary_code(fields['secondary']))
        if tag == 'AWB':
            return tp.awb_set(fields['main'],
                              self._secondary_code(fields['secondary']))
        value = fields['value']
        if tag == 'IMG':
            return tp.palette_set(tp.PALETTES[value])
        if tag in tp.THERMAL_TAGS:
            setting = next(s for s in self.profile.settings.values()
                           if s.tag == tag)
            raw = (int(tp.THERMAL_SCENES[value], 16)
                   if setting.type == 'enum' else int(value))
            return tp.thermal_set(tag, raw)
        raise UnsupportedError(f'{tag} absent on {self.profile.model}')

    def _write_group(self, tag: str, items: list, wait: bool = True) -> None:
        """One frame for every (setting, value) pair of one tag; wait False sends it without a reply wait."""
        if tag == AI_TAG:
            for setting, value in items:
                self._ai_call(setting.name, AI_SETTING_METHODS.get(
                    setting.name, 'set_setting'), value)
                with self._lock:
                    self._ai_settings[setting.name] = value
                    self._applied[setting.name] = value
            return
        if tag == AT_TAG:
            light = AT_LIGHTS[self._at_light()]
            for setting, value in items:
                self.send_at(light[0] if value else light[1])
                with self._lock:
                    self._at_settings[setting.name] = value
                    self._applied[setting.name] = value
            return
        if tag in COMPOSITE_TAGS:
            fields = self._composite_fields(tag)
            for setting, value in items:
                fields[_field_of(setting)] = value
        else:
            fields = {'value': items[-1][1]}
        frame = self._write_frame(tag, fields)
        if not wait:
            if not self._send(frame):
                raise TransportError(f'{tag}  not sent to {self._endpoints()}')
        else:
            self._request(frame, 0 if tag in WRITE_ONCE_TAGS else None)
        with self._lock:
            self._fields[tag] = fields
            for setting, value in items:
                self._applied[setting.name] = value
            if tag == 'VOM' and not self.profile.vom_readback:
                self._vom_written.update({_field_of(s): v for s, v in items
                                          if _field_of(s) not in ('flip_h', 'flip_v')})

    def _awb_nudge(self, value: str) -> str:
        fields = self._composite_fields('AWB')
        # A resent step steps the white balance again.
        self._request(tp.awb_set(AWB_NUDGES[value],
                                 self._secondary_code(fields['secondary'])), retries=0)
        return value

    def set_setting(self, name: str, value) -> Any:
        """Writes one setting and saves it once the camera answers the write; a read after it refreshes the shown value.

        Returns the value written; a write without an answer raises TransportError and is not saved.
        """
        setting = self._setting(name)
        if (setting.tag == 'AWB' and _field_of(setting) == 'main'
                and value in AWB_NUDGES):
            return self._awb_nudge(value)
        applied = validate(setting, value)
        self._write_group(setting.tag, [(setting, applied)])
        self._save({name: applied})
        self._emit('settings', {name: applied})
        self._readback(setting.tag, {name: applied})
        return applied

    def _readback(self, tag: str, written: dict) -> None:
        """Reads a written tag for the shown value; emits settings with each value the read gives otherwise."""
        if tag in (AI_TAG, AT_TAG) or tag not in READ_BACK_TAGS:
            return
        if tag == 'VOM' and not self.profile.vom_readback:
            # Its VOM read keeps the old bitrate.
            return
        settling = tag in READ_BACK_SETTLE_S
        deadline = time.monotonic() + READ_BACK_SETTLE_S.get(tag, 0.0)
        lost = 0
        while True:
            try:
                # One try at the tag's reply wait: the write before it already took its own.
                self._read_tag(tag, retries=0)
            except (TransportError, tp.ProtocolError) as e:
                lost += 1
                # The C12 drops a single palette read at times, also past the settle window.
                if time.monotonic() >= deadline and (not settling or lost > 1):
                    self._journal(f'{tag}  readback {e}')
                    return
            else:
                lost = 0
                read = {n: self._cached(n) for n in written}
                if read == written or time.monotonic() >= deadline:
                    moved = {n: v for n, v in read.items() if v is not None and v != written[n]}
                    if moved:
                        self._emit('settings', moved)
                    return
            time.sleep(READ_BACK_POLL_S)

    def set_settings(self, mapping: dict) -> dict:
        """One frame per tag; per key (True, applied) or (False, message); every value the camera answers is saved."""
        results: dict = {}
        groups: dict[str, list] = {}
        for name, value in mapping.items():
            try:
                setting = self._setting(name)
                applied = validate(setting, value)
            except (UnsupportedError, ValueError) as e:
                results[name] = (False, str(e))
                continue
            groups.setdefault(setting.tag, []).append((setting, applied))
        changed, written = {}, {}
        for tag, items in groups.items():
            try:
                self._write_group(tag, items)
            except (UnsupportedError, ValueError, tp.ProtocolError,
                    TransportError) as e:
                for setting, _ in items:
                    results[setting.name] = (False, str(e))
                continue
            written[tag] = {setting.name: value for setting, value in items}
            for setting, value in items:
                results[setting.name] = (True, value)
                changed[setting.name] = value
        if changed:
            self._save(changed)
            self._emit('settings', changed)
        for tag, values in written.items():
            self._readback(tag, values)
        return results

    def store_settings(self, values: dict) -> None:
        """Saves values already set on the camera from a surface; set_setting saves the values it writes itself."""
        kept = {name: validate(self._setting(name), value) for name, value in dict(values).items()}
        if kept:
            self._save(kept)

    def _save(self, values: dict) -> None:
        """Stores set values and emits settings_saved with them, for the camera file."""
        with self._lock:
            self._saved.update(values)
        self._emit('settings_saved', dict(values))

    def set_saved_settings(self, values) -> dict:
        """Loads the saved values of the camera block settings; returns {key: refusal} of the ones left out."""
        kept, dropped = {}, {}
        for name, value in _dotted(values).items():
            if name in RETIRED_SETTINGS or name in getattr(self.profile, 'retired_settings', ()):
                continue
            try:
                kept[name] = validate(self._setting(name), value)
            except (UnsupportedError, ValueError) as e:
                dropped[name] = str(e)
        with self._lock:
            self._saved = kept
        return dropped

    def _link_read(self, tag: str) -> None:
        """Connect read of one tag; nothing is written, and settings_differ lists a saved value it reports otherwise."""
        self._read_tag(tag)
        with self._lock:
            self._bg_fails.pop(tag, None)

    def _read_ai_settings(self) -> None:
        """AI link-up read of each AI setting the camera reports; nothing is written."""
        names = [n for n, s in self.profile.settings.items() if s.tag == AI_TAG and n in AI_SETTING_READS]
        replies: dict = {}
        read = {}
        for name in names:
            method, field = AI_SETTING_READS[name]
            if method not in replies:
                replies[method] = self._ai_call(name, method)
            reply = replies[method]
            read[name] = reply if field is None else (reply.get(field) if isinstance(reply, dict) else None)
        with self._lock:
            self._ai_settings.update(read)

    def _is_unread(self, tag: str) -> bool:
        with self._lock:
            return tag in self._unread

    def read_setting(self, name: str) -> Any:
        """The camera's value of a setting read now, not the cache; the cache for an AI setting or an unread tag."""
        setting = self._setting(name)
        if setting.tag not in (AI_TAG, AT_TAG) and not self._is_unread(setting.tag):
            self._read_tag(setting.tag)
        return self._cached(name)

    def get_setting(self, name: str) -> Any:
        """The cached value, read once while unknown; None for a tag the camera never answered."""
        setting = self._setting(name)
        value = self._cached(name)
        if value is None and setting.tag not in (AI_TAG, AT_TAG) and not self._is_unread(setting.tag):
            self._read_tag(setting.tag)
            value = self._cached(name)
        return value

    def list_settings(self) -> list[dict]:
        out = []
        for name, s in self.profile.settings.items():
            if name in RETIRED_SETTINGS or not self._offered(s):
                continue
            if s.type == 'enum':
                allowed = '|'.join(s.values)
            elif s.type == 'int':
                allowed = f'{s.range[0]}..{s.range[1]}'
            else:
                allowed = 'true|false'
            out.append({
                'key': name, 'value': self._cached(name), 'allowed': allowed,
                'unit': _unit(name),
            })
        return out

    def _decode_lens(self, tag: str, table: dict, data: str) -> dict:
        main = _name_for_char(table, data[-1:])
        secondary = None
        has_secondary = any(s.tag == tag and _field_of(s) == 'secondary'
                            for s in self.profile.settings.values())
        if has_secondary and len(data) >= 2:
            ch = data[0]
            secondary = (SECONDARY_NONE if ch.upper() == tp.NO_LENS
                         else _name_for_char(table, ch))
        return {'main': main, 'secondary': secondary}

    def _read_tag(self, tag: str, retries: int | None = None) -> None:
        if tag == 'VOM':
            fields = tp.parse_video_output(
                self._request(tp.video_output_get(), retries))
            with self._lock:
                fields.update(self._vom_written)
        elif tag == 'IQE':
            fields = tp.parse_image_quality(
                self._request(tp.image_quality_get(), retries))
        elif tag == 'EXT':
            d = tp.parse_ext(self._request(tp.ext_get(), retries))
            fields = {'lid_correction': d['lid_calibrate'],
                      'osd': d['osd'], 'led': d['led']}
        elif tag == 'IMG':
            fields = {'value': _name_for_code(
                tp.PALETTES, self._request(tp.palette_get(), retries).data)}
        elif tag == 'AWB':
            fields = self._decode_lens(
                'AWB', tp.AWB_MODES, self._request(tp.awb_get(), retries).data)
        elif tag == 'VID':
            fields = self._decode_lens(
                'VID', tp.RECORD_RESOLUTIONS,
                self._request(tp.record_resolution_get(), retries).data)
        elif tag in tp.THERMAL_TAGS:
            data = self._request(tp.thermal_get(tag), retries).data
            setting = next((s for s in self.profile.settings.values()
                            if s.tag == tag), None)
            if setting is not None and setting.type == 'enum':
                fields = {'value': _name_for_code(tp.THERMAL_SCENES, data)}
            else:
                fields = {'value': tp.to_int(data)}
        else:
            return
        with self._lock:
            self._fields[tag] = fields
            self._unread.discard(tag)

    def _read_all(self) -> list[str]:
        """Reads every tag of the profile, even after one fails; returns the words of the ones not read."""
        tags = []
        for s in self.profile.settings.values():
            # While the link is down an unread tag is left to the link-up read: its timeouts overrun the action bound.
            if (s.tag not in tags and s.tag != AI_TAG and self._supported(s.tag)
                    and not (self._link_down and self._is_unread(s.tag))):
                tags.append(s.tag)
        jobs = [(t, lambda t=t: self._read_tag(t)) for t in tags]
        if self._supported('DZM') and self._zoom_steps():
            jobs.append(('zoom', self._read_zoom))
        if self._supported('REC'):
            jobs.append(('recording', self._read_record_status))
        if self._supported('SDC'):
            jobs.append(('card', self._read_sd))
        missed = []
        for word, fn in jobs:
            try:
                self._tolerate(word, fn)
            except TransportError:
                missed.append(word)
        return missed

    def refresh(self) -> list[str]:
        """Reads the identity and every setting again; returns the words of the reads with no answer."""
        missed = []
        for tag, fn in (('VER', self._read_version), ('MOD', self._read_model)):
            if self._supported(tag):
                try:
                    self._tolerate(tag, fn)
                except TransportError:
                    missed.append(tag)
        missed += self._read_all()
        self._emit('settings', {n: self._cached(n)
                                for n in self.profile.settings})
        if missed:
            self._action_failed(f'reload from camera: {", ".join(missed)} not read')
        return missed

    def sync_time(self) -> None:
        self._require('sync_time', 'TIM')
        wall = time.time()
        # Sent once: a resend carries the time of the first try and sets the clock behind.
        self._request(tp.time_set(datetime.datetime.fromtimestamp(wall)), retries=0)
        self._tim_sent = time.monotonic()
        with self._lock:
            self._state['time_synced_unix'] = wall
            self._tim_wall = None

    def _read_sd(self) -> None:
        data = self._sdc_data
        try:
            reply = self._request(tp.sd_capacity(data))
        except TransportError as e:
            other = '01' if data == '00' else '00'
            if not getattr(e, 'rejected', False):
                raise
            reply = self._request(tp.sd_capacity(other))
            self._sdc_data = other
        free, total = tp.parse_sd_capacity(reply)
        with self._lock:
            self._state['sd_free_mb'] = free
            self._state['sd_total_mb'] = total
            self._state['sd_present'] = (free, total) != (0, 0)
            self._sd_known = True

    @property
    def range_poll_hz(self) -> float:
        """The range read rate: 1 / RANGE_POLL_S while ranging is on, else 0; a rate above 0 turns ranging on."""
        return 1.0 / RANGE_POLL_S if self._ranging else 0.0

    @range_poll_hz.setter
    def range_poll_hz(self, hz: float) -> None:
        self._set_ranging(_finite(hz) and float(hz) > 0 and self._supported('SLR'))

    def set_ranging(self, on: bool) -> bool:
        """Reads the laser range every 500 ms while on; returns the switch.

        The switch goes to the camera file as rangefinder.enabled.
        """
        self._require('set_ranging', 'SLR')
        on = self._set_ranging(bool(on))
        self._save_block({'rangefinder.enabled': on})
        return on

    def _set_ranging(self, on: bool) -> bool:
        with self._lock:
            changed = self._ranging != on
            self._ranging = on
            self._state['ranging'] = on
            if on:
                self._range_next = 0.0
        if changed:
            self._emit('ranging', {'on': on})
        return on

    def measure_range(self) -> float | None:
        """Laser range in metres; None outside the valid range."""
        self._require('measure_range', 'SLR')
        data = self._request(tp.laser_range_get()).data
        if len(data) != 4:
            raise tp.ProtocolError(f'SLR data length  {len(data)}, '
                                   f'expected 4')
        dm = tp.to_int(data)
        lo, hi = tp.LASER_RANGE_DM
        metres = dm / 10.0 if lo <= dm <= hi else None
        with self._lock:
            self._state['range_m'] = math.inf if metres is None else metres
        self._emit('range', {'range_m': metres, 'raw_dm': dm})
        return metres

    def exposure(self) -> tuple:
        """(exposure_us, view angle deg) from IET; the angle is the pitch."""
        self._require('exposure', 'IET')
        d = self._request(tp.exposure_get()).data
        if len(d) != 6:
            raise tp.ProtocolError(f'IET data length  {len(d)}, expected 6')
        us, angle = tp.to_int(d[0:4]), float(tp.to_s8(d[4:6]))
        with self._lock:
            self._state['exposure_us'] = us
        if not self._supported('GAA'):
            self._set_attitude(0.0, angle, 0.0, time.monotonic())
        return us, angle

    def system_info(self) -> dict:
        ai = self._ai is not None
        funcs = self._ai_functions()
        self._read_identity()
        if self._supported('HWV'):
            self._tolerate('HWV', self._read_hardware)
        elif ai and 'version' in funcs:
            self._tolerate('hardware', self._read_ai_hardware)
        if self.gimbal_version_readable():
            self._tolerate('gimbal version', self.read_gimbal_version,
                           probe=True)
        if self._supported('UID'):
            self._tolerate('UID', self._read_uid)
        if self._supported('IPV'):
            self._tolerate('IPV', lambda: self._read_address('IPV'))
        if self._supported('GTW'):
            self._tolerate('GTW', lambda: self._read_address('GTW'))
        s = self.state
        return {k: s[k] for k in ('model', 'firmware', 'hardware',
                                  'gimbal_version', 'uid', 'ip', 'gateway')}

    def read_firmware_version(self) -> str:
        """VER as the camera reports it: V text as is, hex byte pairs as a.b.c."""
        self._require('firmware version', 'VER')
        return self._read_version()

    def read_model_name(self) -> str:
        """MOD as the camera reports it."""
        self._require('model', 'MOD')
        return self._read_model()

    def read_hardware_version(self) -> str | None:
        """HWV as the camera reports it; None at once on a profile without HWV, except a C10Pro_1.1.0 reply."""
        if self._supported('HWV'):
            return self._read_hardware()
        with self._lock:
            model = str(self._state.get('model') or '')
        if model.upper() != 'C10PRO_1.1.0':
            return None
        return self._read_hardware(probe=True, retries=0)

    def read_hal_version(self) -> str:
        """Hardware version a.b.c of the AI module."""
        return str(self._ai_call('hal version', 'read_version')['hardware'])

    def read_sd_capacity(self) -> tuple:
        """(total_mb, free_mb) of the card; (0, 0) without a card."""
        self._require('SD capacity', 'SDC')
        self._read_sd()
        with self._lock:
            return self._state['sd_total_mb'], self._state['sd_free_mb']

    def gimbal_version_readable(self) -> bool:
        # The gimbal version query applies to three-axis gimbals only.
        return self.has_axis('yaw') and self._supported('GSY', 'GAM')

    def armed(self) -> bool | None:
        """Armed flag of the MAVLink vehicle state; None without one or before its first heartbeat."""
        vehicle = self.vehicle
        if vehicle is None:
            return None
        try:
            value = vehicle.armed()
        except Exception:
            return None
        return None if value is None else bool(value)

    def is_recording(self) -> bool:
        """True while any record target (card or host) is on."""
        with self._lock:
            return bool(self._state['recording']) or self._any_target_on()

    def _read_ai_hardware(self) -> None:
        hardware = self._ai_call('hardware', 'read_hardware')
        with self._lock:
            self._state['hardware'] = str(hardware)

    def _read_uid(self) -> None:
        data = self._request(tp.uid_get()).data
        with self._lock:
            self._state['uid'] = data
            self._unread.discard('UID')

    def _read_address(self, tag: str) -> None:
        frame = tp.ip_get() if tag == 'IPV' else tp.gateway_get()
        data = self._request(frame).data
        with self._lock:
            self._state['ip' if tag == 'IPV' else 'gateway'] = data
            if tag == 'GTW':
                self._unread.discard('GTW')

    def set_network(self, ip: str, gateway: str = '', dns: str | None = None,
                    bns: str | None = None) -> None:
        """Moves the camera to ip through the address change routine, then emits network and moves the link to ip.

        gateway '' keeps the camera's own gateway where it lies in the subnet of ip. The link and the camera file
        stay on the old address unless the camera answers a model read at ip; TransportError then.
        """
        ip = str(ipaddress.IPv4Address(str(ip).strip()))
        gateway = str(ipaddress.IPv4Address(str(gateway).strip())) if gateway else ''
        previous = self.ip
        if ip == previous:
            raise ValueError(f'address refused - {ip} is the camera address already.')
        route = address_change.route_for(self.profile, port=self.port, kind=self.transport_kind)
        if route is None or not route.read:
            raise UnsupportedError(f'address change absent on {self.profile.model}')
        if gateway and not route.gateway:
            raise UnsupportedError(f'gateway refused - absent on {self.profile.model}. Send the address alone.')
        frames = []
        if dns:
            self._require('set_network dns', 'DNS')
            frames.append(tp.dns_set(dns))
        if bns:
            self._require('set_network bns', 'BNS')
            frames.append(tp.backup_dns_set(bns))
        # The routine moves the address last, so these writes reach the camera at its old address.
        for frame in frames:
            self._request(frame, retries=0)
        with self._lock:
            model = str(self._state.get('model') or '')
        try:
            done = address_change.change_address(previous, ip, self.profile, gateway=gateway, model=model or None,
                                                 port=self.port, kind=self.transport_kind)
        except address_change.AddressChangeError as e:
            raise TransportError(str(e)) from None
        with self._lock:
            self._state['ip'] = done.new_ip
            if done.gateway:
                self._state['gateway'] = done.gateway
        self._emit('network', {'ip': done.new_ip, 'gateway': done.gateway, 'previous': previous})
        if done.new_ip != self.ip:
            self.readdress(done.new_ip)

    def network_reset(self) -> str:
        """RST 00: the camera address returns to its factory default; returns the camera's answer."""
        return self._maintenance('network_reset', 'RST', tp.network_reset)

    def reboot(self) -> str:
        """RTF 01; it may also restore the factory settings. Returns the camera's answer."""
        return self._maintenance('reboot', 'RTF', tp.reboot)

    def _maintenance(self, what: str, tag: str, frame: Callable[[], tp.Frame]) -> str:
        self._require(what, tag)
        word = MAINTENANCE_WORDS.get(what, what)
        self._armed_gate(what)
        if self.is_recording():
            raise RefusedError(f'{word} refused - camera recording. Stop recording, then try again.')
        reply = self._request(frame(), retries=0)
        # The link goes down now and re-initializes with reads only wherever the camera answers again.
        self._link_note(f'reconnecting after {word}', f'link  down after {what}')
        return _answer(reply)

    def correct_vignetting(self) -> str:
        """EXT with X1 set once: the thermal lens corrects its vignetting; OSD and LED keep their values."""
        self._require('thermal vignetting correction', 'EXT')
        if 'thermal' not in (self.profile.streams or {}) or not getattr(self.profile, 'vignetting_correction', False):
            raise UnsupportedError(f'thermal vignetting correction absent on {self.profile.model}')
        # Read now: the frame carries OSD and LED as the camera has them, not as last cached.
        self._read_tag('EXT')
        fields = self._composite_fields('EXT')
        # A resent frame starts a second correction; the echo confirms.
        reply = self._request(tp.ext_set(True, bool(fields['osd']), bool(fields['led'])), retries=0)
        return _answer(reply)

    def _set_tracking(self, **fields) -> None:
        with self._lock:
            self._state['tracking'] = {**TRACK_IDLE, **fields}
            snap = dict(self._state['tracking'])
        self._emit('track', snap)

    def track_point(self, x_norm: float, y_norm: float) -> None:
        self._require('track_point', 'GOT')
        self._require('track_point', 'SUM')
        x = max(0, min(tp.TRACK_FRAME_W - 1, int(float(x_norm) * tp.TRACK_FRAME_W)))
        y = max(0, min(tp.TRACK_FRAME_H - 1, int(float(y_norm) * tp.TRACK_FRAME_H)))
        self._command(tp.track_point(x, y))
        self._command(tp.track_confirm(True))
        self._set_tracking(state='commanded', mode='point', x=float(x_norm),
                           y=float(y_norm), source='top')

    def track_rect(self, x0: float, y0: float, x1: float, y1: float,
                   stream='visible') -> bool:
        """Rectangle track; True when approximated by a point at its centre."""
        for n, v in (('x0', x0), ('y0', y0), ('x1', x1), ('y1', y1)):
            if not (_finite(v) and 0.0 <= v <= 1.0):
                raise ValueError(f'tracking box {n}  {v}, expected 0 to 1')
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        if self._ai_offers('track'):
            self._ai_call('track_rect', 'track_rectangle', stream, x0, y0,
                          x1, y1)
            self._set_tracking(state='commanded', mode='rectangle', x=cx,
                               y=cy, source='ai')
            return False
        self.track_point(cx, cy)
        self._set_tracking(state='commanded', mode='rectangle', x=cx, y=cy,
                           source='top')
        return True

    def track_index(self, index: int) -> None:
        if not self._ai_offers('track_index'):
            raise UnsupportedError(f'tracking by index absent on '
                                   f'{self.profile.model}')
        self._ai_call('track_index', 'track_index', int(index))
        self._set_tracking(state='commanded', mode='index', source='ai')

    def stop_tracking(self) -> None:
        ai = self._ai_offers('track')
        if not ai and not self._supported('SUM'):
            raise UnsupportedError(
                f'stop tracking absent on {self.profile.model}')
        if self._supported('SUM'):
            self._command(tp.track_confirm(False))
        if ai:
            self._ai_call('stop_tracking', 'cancel')
        self._set_tracking()

    def ai_enable(self, on: bool) -> str:
        """Sends AI on or off; returns the effect for the caller's reply line."""
        if self._ai is None:
            raise self._needs_ai('ai_enable')
        index = self._ai_call('ai_enable', 'enable_ai', bool(on))
        # A cancel sent before this ACK supersedes the chain, C11 AI 9/4 included.
        status = self._ai_call('ai_enable', 'wait_ack', index,
                               AI_ENABLE_ACK_S)
        if status is None:
            raise TransportError(
                f'AI enable  no answer in {AI_ENABLE_ACK_S:.1f} s. '
                f'Check the AI link and the camera AI port.')
        if status != 0:
            raise RefusedError(f'AI enable refused - camera status {status}. '
                               f'Check the AI link, then try again.')
        if on:
            return 'no effect'
        self._ai_call('ai_enable', 'cancel')
        self._set_tracking()
        return 'cancel sent'

    def attach_ai(self, channel) -> None:
        """Routes AI functions through channel; None detaches."""
        with self._lock:
            self._ai = channel
            self._ai_up = False
        if channel is None:
            return
        for attr, take in (('on_track_result', self._on_ai_track), ('on_view_angle', self._on_ai_view_angle),
                           ('on_targets', self._on_ai_targets), ('on_landing', self._on_ai_landing)):
            setattr(channel, attr, self._chained(take, getattr(channel, attr, None)))

    @staticmethod
    def _chained(take: Callable[[Any], None], prev: Callable[[Any], None] | None) -> Callable[[Any], None]:
        def cb(value):
            take(value)
            if prev is not None:
                prev(value)
        return cb

    def _on_ai_targets(self, targets) -> None:
        with self._lock:
            self._ai_targets = (time.monotonic(), [dict(x) for x in targets or ()])

    def _on_ai_landing(self, landing) -> None:
        with self._lock:
            self._ai_landing = (time.monotonic(), dict(landing))

    def _ai_switch(self) -> bool | None:
        """The AI switch the camera reports on its AI channel; None while it reports none."""
        stats = getattr(self._ai, 'stats', None)
        if not callable(stats):
            return None
        try:
            status = stats().get('ai_status')
        except Exception:
            return None
        return None if status is None else bool(status)

    def _on_ai_track(self, r: dict) -> None:
        with self._lock:
            mode = self._state['tracking'].get('mode') or 'rectangle'
        box = {k: float(r[k]) for k in AI_RESULT_KEYS if k in r}
        self._set_tracking(state=r.get('state', 'tracking'), mode=mode,
                           x=float(r.get('x', math.nan)),
                           y=float(r.get('y', math.nan)), source='ai', **box)

    def _on_ai_view_angle(self, angle: float) -> None:
        if not self._supported('GAA') and _finite(angle):
            self._set_attitude(0.0, float(angle), 0.0, time.monotonic())

    def _ai_link_check(self) -> None:
        ch = self._ai
        if ch is None:
            return
        try:
            up = bool(ch.connected())
        except Exception:
            up = False
        if up and not self._ai_up:
            self._on_ai_link_up()
            # Up once the link-up reads are done, and only for the channel still attached.
            with self._lock:
                if self._ai is ch:
                    self._ai_up = True
        elif not up:
            self._ai_up = False

    def _on_ai_link_up(self) -> None:
        funcs = self._ai_functions()
        with self._lock:
            # The connect read in the queue answers for this link-up.
            due = not _finite(self._state['install_angle_deg']) and AI_ANGLE_JOB not in self._bg_jobs
        if 'install_angle' in funcs and due:
            self._try_ai('install angle', self._read_install_angle)
        if 'view_angle' in funcs:
            self._try_ai('view angle', lambda: self._ai_call(
                'view angle', 'enable_view_angle', True))
        self._try_ai('settings', self._read_ai_settings)

    def _try_ai(self, what: str, fn: Callable[[], Any]) -> None:
        try:
            fn()
        except Exception as e:
            self._journal(f'ai {what}  {e}')

    def _read_install_angle(self) -> float | None:
        angle = self._ai_call('install angle', 'read_install_angle')
        if not _finite(angle):
            return None
        with self._lock:
            self._state['install_angle_deg'] = float(angle)
        return float(angle)

    def _read_angle_job(self) -> None:
        """Background install angle read: no answer counts as a silent try, a refusal ends the job."""
        try:
            self._read_install_angle()
        except AiCommandError as e:
            if e.status is None:
                raise TransportError(str(e)) from e
            raise RefusedError(f'install angle  read refused by the camera, status {e.status}. '
                               'Set Install angle to write it.') from e

    def set_install_angle(self, deg: float) -> float:
        """Writes the AI install angle now and returns the angle the camera reads back."""
        lo, hi = INSTALL_ANGLE_DEG
        if not (_finite(deg) and lo <= deg <= hi):
            raise ValueError(f'install angle refused - {deg} deg. '
                             f'Send {lo:g} to {hi:g} deg.')
        if 'install_angle' not in self._ai_functions():
            raise UnsupportedError(
                f'install angle absent on {self.profile.model}')
        if self._ai is None:
            raise self._needs_ai('set_install_angle')
        # The AI channel sends whole degrees.
        deg = float(round(deg))
        self._ai_call('install angle', 'set_install_angle', deg)
        angle = self._read_install_angle()
        if angle is not None and angle != deg:
            raise RefusedError(f'install angle refused - camera reports {angle:g} deg. Send it again.')
        self.install_angle_deg = deg
        self._save_block({'ai.install_angle_deg': deg})
        with self._lock:
            return self._state['install_angle_deg']

    def notify_stream_alive(self, stream: str, alive: bool) -> None:
        """A stream turning alive: TIM again, GAA again until the first GAC."""
        with self._lock:
            was = self._streams_alive.get(stream, False)
            self._streams_alive[stream] = bool(alive)
            if alive and not was:
                self._tim_due = self._supported('TIM')
                if self._up_on_gac():
                    self._await_gac = True
                    self._gaa_sent = -math.inf

    def _poll_camera_side(self) -> None:
        """REC and SDC read once as probes; a late camera-side reply never fails the link."""
        with self._as_background():
            for tag, read in (('REC', self._read_record_status),
                              ('SDC', self._read_sd)):
                if self._supported(tag):
                    try:
                        read()
                    except (TransportError, tp.ProtocolError):
                        pass

    def poll_status(self) -> dict:
        if self._transport is not None:
            try:
                if not self._initialized:
                    if not self._link_down or (time.monotonic()
                                               - self._link_start
                                               >= LINK_RETRY_S):
                        self._initialize()
                elif not self._link_down:
                    self._poll_camera_side()
                    self._keepalive()
            except (TransportError, tp.ProtocolError):
                pass
        self._refresh_host_usage()
        return self.state

    @property
    def state(self) -> dict:
        # Read before the camera lock: the AI channel answers under its own lock.
        ai_enabled = self._ai_switch()
        with self._lock:
            s = dict(self._state)
            s['tracking'] = dict(self._state['tracking'])
            s['ai_enabled'] = ai_enabled
            s['settings'] = {n: self._cached(n) for n in self.profile.settings if n not in RETIRED_SETTINGS}
            s['attitude_age_s'] = (
                math.inf if self._attitude_time is None
                else time.monotonic() - self._attitude_time)
            s['zoom_step_max'] = self.zoom_step_max
            s['mount'] = self.mount
            now = time.monotonic()
            if self._zoom_lock_reason and now < self._zoom_lock_until:
                s['zoom_locked'] = self._zoom_lock_reason
            s['gimbal_state'] = self._watch.state(now)
            s['gimbal_state_since_s'] = round(now - self._watch_since, 1)
            s['gimbal_state_left_s'] = self._calibration_left_s(now)
            s['gimbal_state_reported'] = bool(self._watch.reported and now - self._watch.reported_at < PGM_FRESH_S
                                              or self._watch.boot_mode)
            s['limits'] = {k: list(v) for k, v in self.limits.items() if k in ('yaw_deg', 'pitch_deg')}
            (targets_at, targets), (landing_at, landing) = self._ai_targets, self._ai_landing
            s['ai_targets'] = [dict(t) for t in targets] if now - targets_at < AI_RESULT_FRESH_S else []
            s['landing'] = dict(landing) if landing is not None and now - landing_at < AI_RESULT_FRESH_S else None
            s['mount_restarts'] = self.mount_restarts_camera()
            s['settings_unread'] = self.settings_unread()
            s['settings_differ'] = self.settings_differ()
            s['recording_targets'] = self._targets_view()
            s['photo_targets'] = self._photo_view()
            s['recording_select'] = {t: bool(self.recording.get(t)) for t in self.select_targets()}
            s['sd_known'] = self._sd_known
        if not s['attitude_valid']:
            s['yaw'] = s['pitch'] = s['roll'] = math.nan
        s['connected'] = self._is_connected()
        return s

    def _calibration_left_s(self, now: float) -> float | None:
        """Caller holds self._lock: hold seconds left of the step running and the steps after it."""
        left = self._watch.left_s(now)
        if left is None:
            return None
        return round(left + float(self.calibrate_hold_s) * len(self._calib_steps), 1)

    @property
    def stream_urls(self) -> dict[str, str]:
        return {name: str(spec['url']).format(ip=self.ip)
                for name, spec in self.profile.streams.items()}
