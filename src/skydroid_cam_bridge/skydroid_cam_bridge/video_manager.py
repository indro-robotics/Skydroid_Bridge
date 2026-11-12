"""This module supervises a video process per camera stream and the RTSP relay, with ROS surfaces for ROS cameras."""

from __future__ import annotations

import contextlib
import functools
import importlib.util
import itertools
import json
import logging
import math
import os
import queue
import re
import signal
import socket
import subprocess
import tempfile
import threading
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

from .camera import RECORDING_DEFAULTS
from .media import MEDIA_FOLDER_DEFAULT, PICTURES, VIDEOS, free_path, media_root
from .profiles import MAIN_STREAM, zoom_kind_of

VIDEO_PACKAGE = 'skydroid_cam_video'
VIDEO_EXECUTABLE = 'video_node'
RELAY_EXECUTABLE = 'rtsp_relay'
NO_ROS = '--no-ros'
NO_PIPELINE = 'refused - {} has no video pipeline. Check the stream name and the bridge log.'
MAX_LOG_FILES = 20
WATCHDOG_PERIOD_S = 0.5
# Fast rungs reopen a crashed stream as soon as the camera frees it; the tail slows retries on a stream still failing.
RECOVERY_BACKOFF_S = (1.5, 1.5, 1.5, 1.5, 1.5, 3.0, 8.0, 30.0)
# A process that opens and never delivers a frame still occupies the RTSP session: the open failed.
LATCH_TIMEOUT_S = 15.0
RECOVERY_RESET_S = 60.0
STALL_RECOVERY_GRACE_S = 5.0
ALIVE_THRESHOLD_S = 5.0
# SIGINT lets the node send EOS and the RTSP TEARDOWN; SIGKILL leaves the camera session open.
STOP_GRACE_S = 5.0
RECORD_CALL_TIMEOUT_S = 5.0
# Under the web action bound of 6 s; the video node allows 2 s for the JPEG encode.
PHOTO_CALL_TIMEOUT_S = 4.0
# A status poll runs on the watchdog tick; a stream that answers within it is counted on that tick.
STATUS_TIMEOUT_S = 0.3
CONTROL_REPLY_MAX_BYTES = 65536
BYTES_PER_MB = 1024 * 1024
# Status polls at the status rate read the folder size; a walk per poll costs a full directory scan.
USAGE_TTL_S = 2.0
# The video node logs why it ended a recording on this line, then sets record_host false.
RECORD_STOP_MARKS = ('Record host  stopped', 'record_host refused')
RECORD_LOG_TAIL_BYTES = 65536
HOST_RECORDING = 'System storage recording'
HOST_PHOTO = 'System storage photo'
RECORD_REFUSED = f'{HOST_RECORDING} refused - '
RECORD_STOPPED = f'{HOST_RECORDING} stopped - '
PHOTO_REFUSED = f'{HOST_PHOTO} refused - '
# The video node states its record and snapshot conditions after one of these heads.
NODE_HEADS = ('Record host  stopped, ', 'record_host refused - ', 'snapshot refused - ', 'snapshot  ')
NODE_USED_RE = re.compile(r'(?P<dir>.+?) used (?P<used>\d+) MB, \D*?(?P<cap>\d+)\b')
NODE_FREE_RE = re.compile(r'(?P<dir>.+?) free (?P<free>\d+) MB, \D*?(?P<min>\d+)\b')
NODE_UNWRITABLE_RE = re.compile(r'(?P<dir>.+?) not writable\b')
NODE_FREE_UNREADABLE_RE = re.compile(r'(?P<dir>.+?) free space unreadable\b')
NODE_SIZE_UNREADABLE_RE = re.compile(r'(?P<dir>.+?) size unreadable\b')

VIDEO_DEFAULTS = {
    'streams': [],
    'reliable': False,
    'rtsp_transport': 'tcp',
    'latency_ms': 0,
    'output_encoding': 'bgr8',
}
STREAM_DEFAULTS = {'raw': True, 'compressed': True, 'packets': False, 'sinks': [], 'forward': True, 'max_fps': 0.0,
                   'calibration': ''}
RELAY_PORT = 8554
RELAY_PORT_ENV = 'SKYDROID_RELAY_PORT'


def relay_port() -> int:
    """The relay server port: SKYDROID_RELAY_PORT when it is a port from 1 to 65535, else 8554."""
    text = os.environ.get(RELAY_PORT_ENV, '').strip()
    return int(text) if text.isdigit() and 0 < int(text) < 65536 else RELAY_PORT


# __init__ takes a relay_port argument, which hides the function of that name inside it.
_default_relay_port = relay_port
RELAY_FEED_HOST = '127.0.0.1'
# Two bridges on one host must not share feed ports.
RELAY_FEED_PORT_BASE = int(os.environ.get('SKYDROID_RELAY_FEED_BASE', 25600))
RELAY_FEED_PORTS_PER_CAMERA = 10
RELAY_MOUNTS_FILE = 'relay_mounts.txt'
RELAY_LOG_NAME = 'rtsp_relay'
RTSP_TRANSPORTS = ('tcp', 'udp', 'auto')
OUTPUT_ENCODINGS = ('bgr8', 'rgb8', 'mono8', 'bgra8')
STREAM_ENCODINGS = ('h264', 'h265')
# A ROS parameter value is YAML: a text starting with one of these is quoted, or the node refuses its arguments.
YAML_INDICATORS = '@`!&*|>%\'"#[{?'

# zoom_step of a calibrated stream before the camera reports its step: the calibration stays off.
ZOOM_STEP_UNKNOWN = -1
# Folder under log_root of the calibration copies turned to the current image orientation.
ORIENTED_DIR = 'camera_info'

_managers = itertools.count()

# A manager without a node imports no rclpy, so the headless bridge runs its video ROS-free.
ROS = importlib.util.find_spec('rclpy') is not None


@functools.lru_cache(maxsize=None)
def ros_names():
    """The rclpy, message and service names of the ROS side, imported on first use."""
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger
    alive_qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                           history=QoSHistoryPolicy.KEEP_LAST, depth=1)
    return SimpleNamespace(Parameter=Parameter, ParameterType=ParameterType, ParameterValue=ParameterValue,
                           SetParameters=SetParameters, MutuallyExclusiveCallbackGroup=MutuallyExclusiveCallbackGroup,
                           ReentrantCallbackGroup=ReentrantCallbackGroup, Bool=Bool, Trigger=Trigger,
                           ALIVE_QOS=alive_qos)


def _bool(raw):
    if isinstance(raw, str):
        return raw.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(raw)


def _running(proc):
    return proc is not None and proc.poll() is None


def _cmdline_fields(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            raw = f.read()
    except OSError:
        return []
    return [p.decode('utf-8', 'replace') for p in raw.split(b'\x00') if p]


def _group_members(pgid):
    members = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/stat') as f:
                if int(f.read().rsplit(')', 1)[1].split()[2]) == pgid:
                    members.append(int(pid))
        except (OSError, ValueError, IndexError):
            continue
    return members


def find_workspace_root():
    """The workspace of the running package."""
    from .headless import workspace_root
    return workspace_root()


def video_log_root(workspace_root, folder='video'):
    """run_logs/<folder> of this instance: under SKYDROID_RUN_LOGS when set, else under the workspace."""
    from .services import env_value
    run_logs = env_value('SKYDROID_RUN_LOGS')
    return (Path(run_logs) if run_logs else Path(workspace_root) / 'run_logs') / folder


def _ppid(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            return int(f.read().rsplit(')', 1)[1].split()[1])
    except (OSError, ValueError, IndexError):
        return None


def _comm(pid):
    try:
        with open(f'/proc/{pid}/comm') as f:
            return f.read().strip()
    except OSError:
        return ''


ORPHAN_REAPERS = ('systemd', 'init')


def is_orphan(pid):
    """True when the first ancestor outside the process group of pid is init or a reaper, not a running bridge."""
    try:
        pgid = os.getpgid(int(pid))
    except (ProcessLookupError, PermissionError):
        return False
    p = int(pid)
    while True:
        parent = _ppid(p)
        if parent is None:
            return False
        if parent <= 1:
            return True
        try:
            parent_pgid = os.getpgid(parent)
        except (ProcessLookupError, PermissionError):
            return True
        if parent_pgid != pgid:
            return _comm(parent) in ORPHAN_REAPERS
        p = parent


def calibrations_dir():
    """config/calibrations of the installed package, or of the source tree when the package is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('skydroid_cam_bridge')) / 'config' / 'calibrations'
    except Exception:
        return Path(__file__).resolve().parent.parent / 'config' / 'calibrations'


def camera_topic(name, stream):
    """The camera_topic of a stream of a camera whose file renames no ROS name."""
    return f'skydroid/{name}/{stream}'


def zoom_topic(name):
    """The camera/zoom topic of a camera whose file renames no ROS name."""
    return f'/skydroid/{name}/camera/zoom'


def state_zoom_step(state):
    """The zoom_step of the camera state a getter returns, None when the getter fails or the step is no number."""
    try:
        return int((state() or {}).get('zoom_step'))
    except Exception:
        return None


def state_zoom_factor(state, formula=None):
    """The zoom factor of the camera state a getter returns as the camera/zoom topic carries it: the state's
    zoom_factor, else the formula (num, per_step) at the state's zoom_step; NaN while unknown, None when the getter
    fails."""
    try:
        s = state() or {}
        factor = float(s.get('zoom_factor', math.nan))
    except Exception:
        return None
    if not math.isfinite(factor) and formula:
        # The state holds NaN on the telephoto lens, where the camera/zoom topic still applies the formula.
        try:
            step = int(s.get('zoom_step'))
        except Exception:
            step = -1
        if step >= 0:
            from .pointing import zoom_factor
            factor = zoom_factor(step, *formula)
    # The video node refuses a factor not above 0.
    return factor if math.isfinite(factor) and factor > 0.0 else math.nan


def same_factor(a, b):
    """True when two zoom factors are equal or both unknown."""
    if a is None or b is None:
        return a is b
    return a == b or (math.isnan(a) and math.isnan(b))


# The topics the video node publishes under camera_topic; ros.names renames each one by one.
VIDEO_NODE_TOPICS = ('image_raw', 'image_raw/compressed', 'camera_info', 'packets')


def image_remaps(st):
    """<default>:=<name> of each image topic of stream st that its camera's ros.names moves off camera_topic."""
    names = getattr(st, 'names', None)
    if names is None:
        return []
    out = []
    for rel in VIDEO_NODE_TOPICS:
        if not names.on(f'{st.stream}/{rel}'):
            continue
        default = f'/{st.camera_topic}/{rel}'
        full = names.resolve(f'{st.stream}/{rel}')
        if full != default:
            out.append(f'{default}:={full}')
    return out


def profile_stream_entries(profile, streams):
    """{stream: per-stream keys} for every stream the profile lists, then any other stream the block names."""
    configured = stream_entries(streams)
    out = {str(s): dict(configured.get(str(s)) or {}) for s in (getattr(profile, 'streams', None) or {})}
    out.update({k: v for k, v in configured.items() if k not in out})
    return out


def stream_entries(streams):
    """{stream: per-stream keys} from video.streams given as a list of names or a mapping."""
    if not streams:
        return {}
    if isinstance(streams, str):
        return {streams: {}}
    if isinstance(streams, dict):
        return {str(k): dict(v) if isinstance(v, dict) else {} for k, v in streams.items()}
    return {str(k): {} for k in streams if str(k)}


def stream_options(entry, video=None):
    """The per-stream keys with their defaults; a block without raw or compressed reads ros, compress and relay_only."""
    # A null key reads as its default, as a null camera key writes the model default.
    entry = {k: v for k, v in dict(entry or {}).items() if v is not None}
    out = dict(STREAM_DEFAULTS)
    out.update(entry)
    compress = (video or {}).get('compress')
    if 'ros' in entry:
        ros = _bool(entry['ros'])
        if 'raw' not in entry:
            out['raw'] = ros
        if 'compressed' not in entry:
            out['compressed'] = ros and (compress is None or _bool(compress))
    elif compress is not None and not _bool(compress) and 'compressed' not in entry:
        out['compressed'] = False
    if _bool(entry.get('relay_only', False)):
        for key in ('raw', 'compressed'):
            if key not in entry:
                out[key] = False
    for key in ('ros', 'relay_only'):
        out.pop(key, None)
    return out


def _sinks(name, stream, raw):
    out = []
    for entry in raw or []:
        text = str(entry).strip()
        host, _, port = text[len('udp://'):].rpartition(':') if text.startswith('udp://') else ('', '', '')
        if not host or not port.isdigit() or not 0 < int(port) < 65536:
            raise ValueError(f'{name}.video.streams.{stream}.sinks  {text!r} not udp://<host>:<port>')
        if text in out:
            # Two payloaders to one port interleave two RTP streams, which no receiver decodes.
            raise ValueError(f'{name}.video.streams.{stream}.sinks  {text!r} repeated. List each sink once.')
        out.append(text)
    return out


def relay_feed_port(slot, index):
    """Loopback port stream index of the camera in slot sends its RTP to, None past the ports one camera has."""
    if not 0 <= index < RELAY_FEED_PORTS_PER_CAMERA:
        return None
    return RELAY_FEED_PORT_BASE + RELAY_FEED_PORTS_PER_CAMERA * slot + index


def relay_path(name, stream):
    """Path of a stream on the relay server."""
    return f'/{name}/{stream}'


def capture_stamp(stamp=None):
    """(YYYYmmdd_HHMMSS, mmm) of a capture: stamp is epoch seconds, a datetime, a text of that form, or None for now."""
    if isinstance(stamp, str):
        m = re.match(r'(\d{8}_\d{6})(?:_(\d{3}))?', stamp)
        if m:
            return m.group(1), m.group(2) or '000'
        stamp = None
    if stamp is None:
        stamp = datetime.now()
    elif not isinstance(stamp, datetime):
        stamp = datetime.fromtimestamp(float(stamp))
    return stamp.strftime('%Y%m%d_%H%M%S'), f'{stamp.microsecond // 1000:03d}'


def picture_path(root, folder, stamp, stream):
    """<root>/<folder>/pictures/<folder>_<YYYYmmdd>_<HHMMSS>_<mmm>_<stream>.jpg of one capture of one stream."""
    second, ms = capture_stamp(stamp)
    return Path(root) / folder / PICTURES / f'{folder}_{second}_{ms}_{stream}.jpg'


def video_stem(root, folder, stamp, stream):
    """<root>/<folder>/videos/<folder>_<YYYYmmdd>_<HHMMSS>_<stream>: one series, segments add _<nnn>.<ext>."""
    second, _ = capture_stamp(stamp)
    return Path(root) / folder / VIDEOS / f'{folder}_{second}_{stream}'


def _param_text(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        return repr(value)
    if isinstance(value, list):
        return '[' + ','.join(str(v) for v in value) + ']'
    text = str(value)
    return f"'{text}'" if text[:1] and text[0] in YAML_INDICATORS else text


def _executable(name):
    """Path of an installed skydroid_cam_video executable, or None when the package is not built."""
    try:
        from ament_index_python.packages import get_package_prefix
        exe = Path(get_package_prefix(VIDEO_PACKAGE)) / 'lib' / VIDEO_PACKAGE / name
    except Exception:
        return None
    return str(exe) if os.access(exe, os.X_OK) else None


def resolve_video_executable():
    """Path of the installed video_node, or None when skydroid_cam_video is not built."""
    return _executable(VIDEO_EXECUTABLE)


def resolve_relay_executable():
    """Path of the installed rtsp_relay, or None when skydroid_cam_video is not built."""
    return _executable(RELAY_EXECUTABLE)


def _dir_usage(folder):
    """(bytes under folder, newest file path or '') with every unreadable entry left out."""
    total, newest, newest_t = 0, '', -1.0
    stack = [str(folder)]
    while stack:
        try:
            entries = list(os.scandir(stack.pop()))
        except OSError:
            continue
        for e in entries:
            try:
                if e.is_dir(follow_symlinks=False):
                    stack.append(e.path)
                elif e.is_file(follow_symlinks=False):
                    st = e.stat(follow_symlinks=False)
                    total += st.st_size
                    if st.st_mtime > newest_t:
                        newest, newest_t = e.path, st.st_mtime
            except OSError:
                continue
    return total, newest


def _last_stop_line(path, offset=0):
    """The message of the last record stop or refusal line past offset in a video node log, '' without one."""
    try:
        with open(path, 'rb') as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(offset, f.tell() - RECORD_LOG_TAIL_BYTES))
            lines = f.read().decode('utf-8', 'replace').splitlines()
    except (OSError, TypeError):
        return ''
    for line in reversed(lines):
        for mark in RECORD_STOP_MARKS:
            at = line.find(mark)
            if at >= 0:
                return line[at:].strip()
    return ''


def _newest_of(stems):
    """The newest segment file of the series stems, '' without one."""
    newest, newest_t = '', -1.0
    for stem in stems:
        stem = Path(stem)
        try:
            entries = list(os.scandir(stem.parent))
        except OSError:
            continue
        for e in entries:
            if not e.name.startswith(stem.name + '_'):
                continue
            try:
                t = e.stat(follow_symlinks=False).st_mtime
            except OSError:
                continue
            if t > newest_t:
                newest, newest_t = e.path, t
    return newest


def _file_size(path):
    try:
        return os.path.getsize(path)
    except (OSError, TypeError):
        return 0


def storage_text(line, head, key, log_path):
    """A video node record or snapshot refusal or stop line restated after head in the web UI's terms.

    Any other condition keeps the node's first sentence, then points at the stream log.
    """
    text = str(line or '').strip()
    for node_head in NODE_HEADS:
        if text.startswith(node_head):
            text = text[len(node_head):]
            break
    m = NODE_USED_RE.match(text)
    if m:
        return (f'{head}{m["dir"]} used {m["used"]} MB, size cap {m["cap"]} MB. '
                'Delete files on the Media page.')
    m = NODE_FREE_RE.match(text)
    if m:
        return (f'{head}{m["dir"]} free {m["free"]} MB, minimum {m["min"]} MB. '
                'Free disk space.')
    m = NODE_UNWRITABLE_RE.match(text)
    if m:
        return f'{head}{m["dir"]} not writable. Set Media folder on the Node tab to a writable folder.'
    m = NODE_FREE_UNREADABLE_RE.match(text)
    if m:
        return f'{head}{m["dir"]} free space unreadable. Set Media folder on the Node tab to a local folder.'
    m = NODE_SIZE_UNREADABLE_RE.match(text)
    if m:
        return f'{head}{m["dir"]} size unreadable. Set Folder size cap on the Node tab to 0.'
    condition = re.split(r'\.\s', text, maxsplit=1)[0].rstrip('.') or 'gave no reason'
    return f'{head}{key} {condition}. Read {log_path}.'


def control_request(name, line, timeout_s):
    """The reply of one request line to the control socket name of a video process; None when nothing answers."""
    path = '\0' + name[1:] if name.startswith('@') else name
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(float(timeout_s))
    data = b''
    try:
        sock.connect(path)
        sock.sendall(line.encode() + b'\n')
        while not data.endswith(b'\n') and len(data) < CONTROL_REPLY_MAX_BYTES:
            chunk = sock.recv(4096)
            if not chunk:
                break
            data += chunk
    except OSError:
        return None
    finally:
        sock.close()
    try:
        reply = json.loads(data.decode('utf-8', 'replace'))
    except ValueError:
        return None
    return reply if isinstance(reply, dict) else None


class _PythonLog:
    """The rclpy logger calls of the manager on a Python logger, for a manager without a ROS node."""

    def __init__(self, logger):
        self._logger = logger
        self._said = {}

    def _emit(self, level, msg, throttle_duration_sec=0.0, **_kw):
        if throttle_duration_sec:
            now = time.monotonic()
            if now - self._said.get((level, msg), -math.inf) < throttle_duration_sec:
                return
            self._said[(level, msg)] = now
        self._logger.log(level, msg)

    info = functools.partialmethod(_emit, logging.INFO)
    warning = functools.partialmethod(_emit, logging.WARNING)
    error = functools.partialmethod(_emit, logging.ERROR)


class HostRecorder:
    """The host target of one camera for SkydroidCamera.set_host_recorder."""

    def __init__(self, manager, name):
        self._manager = manager
        self.name = name

    def available(self):
        return self._manager.records and bool(self._manager.stream_keys(self.name))

    def record(self, on, streams=None, stamp=None):
        return self._manager.record_host(self.name, on, streams=streams, stamp=stamp)

    def photo_available(self, stream=None):
        return self._manager.photo_stream(self.name, stream) is not None

    def photo(self, streams=None, stamp=None):
        return self._manager.photo_host(self.name, streams=streams, stamp=stamp)

    def usage(self):
        return self._manager.host_usage(self.name)

    def stopped(self):
        return self._manager.host_stopped(self.name)


class _Stream:
    def __init__(self, name, stream, params, on_alive, ros=True, control=''):
        self.name = name
        self.stream = stream
        self.key = f'{name}/{stream}'
        self.params = params
        self.threshold = ALIVE_THRESHOLD_S
        self.on_alive = on_alive
        self.ros = ros
        self.control = control
        self.op_lock = threading.Lock()
        self.proc = None
        self.pgid = None
        self.log_file = None
        self.log_path = None
        self.stopping = False
        self.alive = False
        self.last_frame = None
        self.open_since = None
        self.alive_since = None
        self.stalled_since = None
        self.recovery_n = 0
        self.recovery_due = None
        self.pub = None
        self.services = ()
        self.record_log_offset = 0
        # A status with record_host false and a record_seq at or past this ends the recording the manager started.
        self.record_seq = 0
        # Folder and file head of the series this stream records, None while it records none.
        self.record_stem = None
        self.units_seen = 0
        self.info = {}
        # A calibrated stream of a zooming model follows the camera zoom step through its zoom_step parameter.
        self.zoom_feed = False
        self.zoom_step = ZOOM_STEP_UNKNOWN
        self.zoom_sent = None
        self.zoom_pending = False
        # The main stream of a zooming model with camera/zoom switched off takes the zoom factor from the camera state.
        self.factor_feed = False
        self.zoom_formula = None
        self.zoom_factor = math.nan
        self.factor_sent = None
        self.factor_pending = False
        self.param_client = None
        self.url_template = ''
        self.camera_topic = camera_topic(name, stream)
        # The camera's ros_naming.Names while the stream publishes on ROS, else None.
        self.names = None
        self.feed_port = None
        # Callable returning the camera's settings readback; the visible stream decodes its stream.encoding.
        self.settings = None
        # Callable returning the camera state the image orientation is read from: settings and mount.
        self.state = None
        # The calibration file as stored, and (file, mtime, size, orientation) of the copy the node runs with.
        self.calibration_source = None
        self.calibration_applied = None


class _Relay:
    """The relay server process and its recovery state."""

    def __init__(self):
        self.op_lock = threading.Lock()
        self.proc = None
        self.pgid = None
        self.log_file = None
        self.log_path = None
        self.started_at = None
        self.recovery_n = 0
        self.recovery_due = None
        self.missing_logged = False


def _read_seq(path):
    try:
        n = int(path.read_text().strip())
    except (OSError, ValueError):
        return 0
    return max(n, 0)


def _log_seq(path, prefix):
    """Start counter of a stream log named <prefix><seq>.<stamp>.log; any other name sorts as the oldest."""
    head = path.name[len(prefix):].split('.', 1)[0]
    return int(head) if head.isdigit() else -1


class VideoManager:
    """One video process per camera stream and one relay server, supervised and logged; ROS entities for ROS cameras.

    node None runs every stream without ROS: no topic, service or parameter, the watchdog on a thread of its own.
    relay_executable False runs no relay server.
    log_root contains the stream logs and the relay mounts file; default run_logs/video of this instance, and
    run_logs/video_ros with relay_source, so the adapter never shares the core's log folders and counters.
    relay_source '<host>:<port>' is the ROS adapter role: each ROS image output reads its stream from that relay
    server, and the manager runs no relay, forwarding or recording of its own, and sweeps no relay.
    """

    def __init__(self, node, workspace_root, *, executable=None, relay_executable=None,
                 relay_port=None, relay_address='0.0.0.0', relay_source=None,
                 backoff_s=RECOVERY_BACKOFF_S, stop_grace_s=STOP_GRACE_S, latch_timeout_s=LATCH_TIMEOUT_S,
                 stall_grace_s=STALL_RECOVERY_GRACE_S, recovery_reset_s=RECOVERY_RESET_S,
                 watchdog_period_s=WATCHDOG_PERIOD_S, timer=True, log_root=None):
        if node is not None and not ROS:
            raise RuntimeError('rclpy absent. Source ROS, or run the video manager without a node.')
        self.relay_source = str(relay_source) if relay_source else ''
        if self.relay_source:
            relay_executable = False
        self._node = node
        self._log = (node.get_logger() if node is not None
                     else _PythonLog(logging.getLogger('skydroid_cam_bridge.video')))
        self.workspace_root = Path(workspace_root)
        self.log_root = (Path(log_root) if log_root else
                         video_log_root(self.workspace_root, 'video_ros' if self.relay_source else 'video'))
        self._executable = list(executable) if executable else None
        self._relay_executable = list(relay_executable) if relay_executable else relay_executable
        self.relay_port = int(relay_port) if relay_port is not None else _default_relay_port()
        self.relay_address = str(relay_address)
        self.relay_mounts_path = self.log_root / RELAY_MOUNTS_FILE
        self.backoff_s = tuple(float(b) for b in backoff_s)
        self.stop_grace_s = float(stop_grace_s)
        self.latch_timeout_s = float(latch_timeout_s)
        self.stall_grace_s = float(stall_grace_s)
        self.recovery_reset_s = float(recovery_reset_s)
        self.watchdog_period_s = float(watchdog_period_s)
        self._lock = threading.RLock()
        # Two cameras added at once would each write the mounts they saw; the last write must contain both.
        self._mounts_lock = threading.Lock()
        self._streams = {}
        self._recording = {}
        self._host_on = {}
        self._host_streams = {}
        self._host_stopped = {}
        self._usage_cache = {}
        # Relay feed block of each camera name added since the start, and of each camera added now.
        self._slots = {}
        self._held_slots = {}
        self._zoom_subs = {}
        self._zoom_topics = {}
        self._relay = _Relay()
        self._started = False
        self._closed = False
        self._token = f'{os.getuid()}.{os.getpid()}.{next(_managers)}'
        self._control_ids = itertools.count()
        self._notify_q = queue.Queue()
        self._notifier = threading.Thread(target=self._notify_loop, name='video_alive_notify', daemon=True)
        self._notifier.start()
        self._timer = None
        self._watchdog_thread = None
        self._watchdog_stop = threading.Event()
        if node is not None:
            r = ros_names()
            self._record_group = r.ReentrantCallbackGroup()
            self._srv_all = node.create_service(r.Trigger, '~/video/status_all', self._on_status_all,
                                                callback_group=r.MutuallyExclusiveCallbackGroup())
            if timer:
                self._timer = node.create_timer(self.watchdog_period_s, self.watchdog_tick,
                                                callback_group=r.MutuallyExclusiveCallbackGroup())
        elif timer:
            self._watchdog_thread = threading.Thread(target=self._watchdog_loop, name='video_watchdog', daemon=True)
            self._watchdog_thread.start()

    @property
    def records(self):
        """True when this manager pulls the camera streams, so it records and forwards them."""
        return not self.relay_source

    def add_camera(self, name, profile, ip, video=None, settings=None, on_alive=None, recording=None, ros=True,
                   state=None, names=None):
        """Registers every profile stream and returns the keys; settings is the camera readback or its getter.

        state returns the camera state (settings and mount) a calibrated stream reads its image orientation from;
        without it the orientation reads from settings alone. ros False, or a manager without a node, runs the
        camera's streams without any ROS entity. names is the camera's ros_naming.Names: the ROS names and the
        optical frames of its streams follow it.
        """
        self._recording[name] = recording
        if isinstance(profile, str):
            from . import profiles
            profile = profiles.load_profile(profile)
        ros = bool(ros) and self._node is not None
        if self.relay_source and not ros:
            return []
        names = names if ros else None
        self._zoom_topics[name] = zoom_topic(name) if names is None else (
            names.resolve('camera/zoom') if names.on('camera/zoom') else '')
        vcfg = dict(VIDEO_DEFAULTS)
        vcfg.update(video or {})
        live = settings if callable(settings) else None
        settings = {} if live is not None else dict(settings or {})
        if not callable(state):
            state = (lambda: {'settings': live() or {}}) if live is not None else (lambda s=settings: {'settings': s})
        ip = str(ip or getattr(profile, 'default_ip', ''))
        added = []
        ports: dict = {}
        with self._lock:
            slot = self._take_slot(name)
        for index, (stream, entry) in enumerate(profile_stream_entries(profile, vcfg.get('streams')).items()):
            feed = None if self.relay_source else relay_feed_port(slot, index)
            control = f'@skydroid_video.{self._token}.{next(self._control_ids)}'
            try:
                params = self._stream_params(name, stream, profile, ip, vcfg, settings, entry, feed, ros, control,
                                             names)
                if params is None:
                    continue
                if not self.relay_source:
                    params += self._record_params(name, stream)
            except ValueError as e:
                self._log.error(str(e))
                continue
            p = dict(params)
            for sink in p.get('sinks') or []:
                port = sink.rpartition(':')[2]
                if ports.setdefault(port, stream) != stream:
                    self._log.error(f'{name}.video.streams.{stream}.sinks  port {port} also used by '
                                    f'{ports[port]}. Give each stream its own sink port.')
            st = _Stream(name, stream, params, on_alive, ros, control)
            st.camera_topic = str(p['camera_topic'])
            st.names = names
            st.feed_port = feed
            st.settings = live
            st.state = state
            info_path = str(p.get('camera_info_path') or '')
            if ros and info_path:
                st.calibration_source = Path(info_path[len('file://'):] if info_path.startswith('file://')
                                             else info_path)
            if not self.relay_source:
                st.url_template = str(((getattr(profile, 'streams', None) or {}).get(stream) or {}).get('url', ''))
            st.zoom_feed = ros and bool(info_path) and zoom_kind_of(profile) != 'none'
            if st.zoom_feed and self._zoom_topics.get(name) == '':
                step = state_zoom_step(state)
                st.zoom_step = step if step is not None and step >= 0 else ZOOM_STEP_UNKNOWN
            st.factor_feed = (ros and stream == MAIN_STREAM and self._zoom_topics.get(name) == ''
                              and 'DZM' in (getattr(profile, 'supports', None) or ())
                              and p.get('publish_camera_info', True))
            zf = getattr(profile, 'zoom_factor', None)
            st.zoom_formula = (zf.get('num'), zf.get('per_step')) if isinstance(zf, dict) else None
            if st.factor_feed:
                factor = state_zoom_factor(state, st.zoom_formula)
                st.zoom_factor = math.nan if factor is None else factor
            self._create_entities(st)
            with self._lock:
                self._streams[st.key] = st
            added.append(st.key)
            if st.zoom_feed and name not in self._zoom_subs and self._zoom_topics.get(name):
                self._zoom_subscribe(name)
        if added and self._relay_executable is not False:
            self._write_mounts()
            if self._started:
                self._start_relay()
        if added and self._started:
            # Every profile stream runs; a camera added after the node start runs its streams at once.
            self._start_streams(added)
        return added

    def _take_slot(self, name):
        """The relay feed block of camera name: the one it took before unless another camera holds it, else the
        lowest one no camera holds, so a renamed or replaced camera never moves the feeds past the fleet size."""
        held = {s for n, s in self._held_slots.items() if n != name}
        slot = self._slots.get(name)
        if slot is None or slot in held:
            slot = next(i for i in itertools.count() if i not in held)
        self._slots[name] = self._held_slots[name] = slot
        return slot

    def remove_camera(self, name):
        """Stops and drops every stream of camera name with its ROS entities and relay mounts; returns the keys.

        Added again, the camera serves its mounts on the same relay feed ports unless another camera took them.
        """
        with self._lock:
            removed = [self._streams.pop(k) for k in self.stream_keys(name)]
            for table in (self._host_on, self._host_streams, self._host_stopped):
                table.pop(name, None)
            zoom = self._zoom_subs.pop(name, None)
            self._zoom_topics.pop(name, None)
        # Unregistered first: a start already waiting on a stream's op_lock then refuses.
        for st in removed:
            self._stop(st)
        # Freed only once its streams stopped: the next camera to take the block feeds the relay alone.
        with self._lock:
            self._held_slots.pop(name, None)
        if self._node is not None:
            for st in removed:
                if st.pub is not None:
                    self._node.destroy_publisher(st.pub)
                for srv in st.services:
                    self._node.destroy_service(srv)
                if st.param_client is not None:
                    self._node.destroy_client(st.param_client)
            if zoom is not None:
                self._node.destroy_subscription(zoom)
        if removed and self._relay_executable is not False:
            self._write_mounts()
        return [st.key for st in removed]

    def _stream_params(self, name, stream, profile, ip, vcfg, settings, sink_cfg, feed, ros, control, names):
        entry = (getattr(profile, 'streams', None) or {}).get(stream)
        if not isinstance(entry, dict) or not entry.get('url'):
            raise ValueError(f'{name}.video.streams  {stream} not in profile {getattr(profile, "model", "?")}')
        encoding = str(entry.get('encoding', 'h264')).lower()
        if stream == MAIN_STREAM and settings.get('stream.encoding'):
            encoding = str(settings['stream.encoding']).lower()
        if encoding not in STREAM_ENCODINGS:
            raise ValueError(f'{name}.{stream}.encoding  {encoding} not h264 or h265')
        transport = str(vcfg['rtsp_transport']).lower()
        if transport not in RTSP_TRANSPORTS:
            raise ValueError(f'{name}.video.rtsp_transport  {transport} not tcp, udp or auto')
        output = str(vcfg['output_encoding']).lower()
        if output not in OUTPUT_ENCODINGS:
            raise ValueError(f'{name}.video.output_encoding  {output} not bgr8, rgb8, mono8 or bgra8')
        try:
            latency = int(vcfg['latency_ms'])
        except (TypeError, ValueError) as e:
            raise ValueError(f'{name}.video.latency_ms  {e}') from None
        sc = stream_options(sink_cfg, vcfg)
        try:
            max_fps = float(sc['max_fps'] or 0.0)
        except (TypeError, ValueError):
            max_fps = -1.0
        if not (max_fps >= 0.0 and math.isfinite(max_fps)):
            raise ValueError(f'{name}.video.streams.{stream}.max_fps  {sc["max_fps"]!r} not a number of 0 or more')
        # Validated even while forwarding is off, so a switch back on never meets a bad target.
        sinks = _sinks(name, stream, sc.get('sinks'))
        if not _bool(sc.get('forward', True)):
            sinks = []
        feed_sink = f'udp://{RELAY_FEED_HOST}:{feed}' if feed else ''
        # The relay feed is an output of its own: a stream with every other output off still runs for the relay.
        if feed_sink and feed_sink not in sinks:
            sinks.append(feed_sink)
        url = str(entry['url']).replace('{ip}', ip)
        if self.relay_source:
            if not (_bool(sc['raw']) or _bool(sc['compressed']) or _bool(sc['packets'])):
                return None
            # The relay re-serves the camera stream on the host: TCP on loopback loses nothing and needs no reorder.
            url, transport, latency, sinks = f'rtsp://{self.relay_source}{relay_path(name, stream)}', 'tcp', 0, []
        params = [
            ('url', url),
            ('stream_encoding', encoding),
            ('rtsp_transport', transport),
            ('latency_ms', latency),
            # The video node prepends / to camera_topic.
            ('camera_topic', names.stream_base(stream).lstrip('/') if names is not None
             else camera_topic(name, stream)),
        ]
        if sinks:
            params.append(('sinks', sinks))
        if control:
            params.append(('control_socket', control))
        if not ros:
            return params
        params += [
            ('output_encoding', output),
            ('frame_id', names.optical_frame(stream) if names is not None else f'{name}_{stream}_optical'),
            ('reliable', _bool(vcfg['reliable'])),
            ('publish_raw', _bool(sc['raw'])),
            ('publish_compressed', _bool(sc['compressed'])),
            ('max_fps', max_fps),
            ('packets', _bool(sc['packets'])),
        ]
        if names is not None and not names.on(f'{stream}/camera_info'):
            # Calibration, fields of view and zoom only shape camera_info.
            params.append(('publish_camera_info', False))
            return params
        calibration = str(sc.get('calibration') or '')
        if calibration and stream not in profile.calibration_streams:
            self._log.warning(f'{name}.video.streams.{stream}.calibration  {calibration} ignored: calibration '
                              f'absent on stream {stream} of {getattr(profile, "model", "")}')
            calibration = ''
        if calibration:
            path = self.calibration_path(calibration)
            if path is not None:
                params.append(('camera_info_path', f'file://{path}'))
            else:
                self._log.warning(f'{name}.video.streams.{stream}.calibration  {calibration} not found in '
                                  f'{self.calibration_dirs()[0]}, field of view used')
        hfov, vfov = entry.get('hfov_deg'), entry.get('vfov_deg')
        if hfov and vfov and float(hfov) > 0.0 and float(vfov) > 0.0:
            params += [('hfov_deg', float(hfov)), ('vfov_deg', float(vfov))]
        if stream == MAIN_STREAM and 'DZM' in (getattr(profile, 'supports', None) or ()) and (
                names is None or names.on('camera/zoom')):
            params.append(('zoom_topic', names.resolve('camera/zoom') if names is not None else zoom_topic(name)))
        return params

    def calibration_dirs(self):
        """Folders a calibration file name is looked up in: the settings folder, the workspace config, the package."""
        from .config_store import CALIBRATIONS_DIR, config_root
        return [config_root() / CALIBRATIONS_DIR, self.workspace_root / 'config' / 'calibrations',
                Path(calibrations_dir())]

    def calibration_path(self, name):
        """The calibration file a video.streams.<stream>.calibration value names, None when absent."""
        p = Path(str(name))
        if p.is_absolute():
            return p if p.is_file() else None
        return next((d / p for d in self.calibration_dirs() if (d / p).is_file()), None)

    def _rec(self, name):
        """The recording block of camera name as it reads now: the media folder, the camera folder and the limits."""
        raw = self._recording.get(name)
        if callable(raw):
            try:
                raw = raw()
            except Exception as e:
                self._log.warning(f'{name}.recording  {e}', throttle_duration_sec=30.0)
                raw = None
        cfg = dict(RECORDING_DEFAULTS)
        cfg['folder'] = MEDIA_FOLDER_DEFAULT
        cfg.update({k: v for k, v in (raw or {}).items() if v is not None})
        for key, convert in (('max_mb', float), ('segment_s', int), ('min_free_mb', int)):
            try:
                cfg[key] = convert(cfg[key])
            except (TypeError, ValueError):
                self._log.error(f'{name}.recording.{key}  {cfg[key]!r} not a number, '
                                f'{RECORDING_DEFAULTS[key]} used', throttle_duration_sec=30.0)
                cfg[key] = RECORDING_DEFAULTS[key]
        cfg['host'] = _bool(cfg.get('host', False))
        cfg['format'] = str(cfg['format']).lower()
        cfg['folder_path'] = media_root(cfg['folder'], self.workspace_root)
        cfg['camera_folder'] = str(cfg.get('camera_folder') or name)
        return cfg

    def _record_params(self, name, stream):
        rec = self._rec(name)
        camera = rec['folder_path'] / rec['camera_folder']
        return [
            ('record_dir', str(camera / VIDEOS)),
            ('record_segment_s', rec['segment_s']),
            ('record_format', rec['format']),
            ('record_min_free_mb', rec['min_free_mb']),
            ('record_dir_max_mb', int(rec['max_mb'])),
            ('record_cap_dir', str(rec['folder_path'])),
            ('snapshot_dir', str((camera / PICTURES).absolute())),
        ]

    def stream_keys(self, name):
        """Registered stream keys of one camera."""
        with self._lock:
            return [k for k, st in self._streams.items() if st.name == name]

    def host_recorder(self, name):
        return HostRecorder(self, name)

    def host_usage(self, name, fresh=False):
        """(MB used under the media folder, size cap MB, newest file of the series name records, else of its videos)."""
        rec = self._rec(name)
        folder = rec['folder_path']
        videos = folder / rec['camera_folder'] / VIDEOS
        with self._lock:
            stems = [st.record_stem for st in self._streams.values() if st.name == name and st.record_stem]
        # The folder is shared, the newest file is the camera's own.
        used = self._cached(folder, fresh, lambda: _dir_usage(folder)[0] / BYTES_PER_MB)
        newest = self._cached((folder, name), fresh, lambda: _newest_of(stems) or _dir_usage(videos)[1])
        return used, rec['max_mb'], newest

    def _cached(self, key, fresh, read):
        """read() once per USAGE_TTL_S per key, every call when fresh."""
        now = time.monotonic()
        with self._lock:
            hit = self._usage_cache.get(key)
        if hit is None or fresh or now - hit[0] >= USAGE_TTL_S:
            hit = (now, read())
            with self._lock:
                self._usage_cache[key] = hit
        return hit[1]

    def _camera_streams(self, name, streams):
        """(registered streams of name in the order asked, names asked that are not registered); None asks all."""
        with self._lock:
            mine = {st.stream: st for st in self._streams.values() if st.name == name}
        if streams is None:
            return list(mine.values()), []
        asked = list(dict.fromkeys(str(s) for s in streams))
        return [mine[s] for s in asked if s in mine], [s for s in asked if s not in mine]

    def record_host(self, name, on, timeout_s=RECORD_CALL_TIMEOUT_S, streams=None, stamp=None):
        """Starts one series per asked stream, every stream when streams is None, or stops every series of name.

        {ok, message, file, files, used_mb, max_mb, refused}: ok when one stream accepted; refused maps a stream to its
        refusal; files are the first segments of the started series, main stream first.
        """
        on = bool(on)
        rec = self._rec(name)
        used, cap, _ = self.host_usage(name, fresh=True)
        out = {'ok': False, 'message': '', 'file': None, 'files': [], 'used_mb': used, 'max_mb': cap, 'refused': {}}
        if not self.records:
            out['message'] = f'{RECORD_REFUSED}{name} records on the bridge core. Record through the camera.'
            return out
        with self._lock:
            registered = [st for st in self._streams.values() if st.name == name]
        if not registered:
            out['message'] = f'{RECORD_REFUSED}{name} has no video pipeline. Check the bridge log.'
            return out
        if not on:
            # Cleared first: a stream restarting meanwhile comes up without record_host.
            with self._lock:
                self._host_on[name] = False
                self._host_streams[name] = set()
                self._host_stopped.pop(name, None)
                targets = [st for st in registered if _running(st.proc)]
                for st in registered:
                    st.record_stem = None
        else:
            asked, unknown = self._camera_streams(name, streams)
            if streams is None:
                # No stream named: a stream not running is skipped, not refused.
                asked = [st for st in asked if _running(st.proc)]
            for stream in unknown:
                out['refused'][stream] = f'{RECORD_REFUSED}{name} has no stream {stream}. Choose a stream it has.'
            if cap > 0 and used >= cap:
                out['message'] = (f'{RECORD_REFUSED}{rec["folder_path"]} used {used:.0f} MB, size cap {cap:.0f} MB. '
                                  f'Delete files on the Media page.')
                return out
            targets = []
            for st in asked:
                if _running(st.proc):
                    targets.append(st)
                else:
                    out['refused'][st.stream] = f'{RECORD_REFUSED}{st.key} not running. Wait for the stream to open.'
            if not targets:
                out['message'] = '; '.join(out['refused'].values()) or (
                    f'{RECORD_REFUSED}no video stream of {name} running. Wait for the stream to open.')
                return out
        stems = {st.key: video_stem(rec['folder_path'], rec['camera_folder'], stamp, st.stream) for st in targets} \
            if on else {}
        accepted = []
        for st in targets:
            ok, msg = self._call_record_host(st, on, timeout_s, self._record_line(rec, stems.get(st.key)))
            if ok:
                accepted.append(st)
                continue
            if not msg.startswith(RECORD_REFUSED):
                msg = storage_text(msg, RECORD_REFUSED, st.key, st.log_path)
            out['refused'][st.stream] = msg
            self._log.warning(f'{st.key}  {msg}')
        if on and accepted:
            with self._lock:
                self._host_on[name] = True
                self._host_streams[name] = {st.key for st in accepted}
                for st in accepted:
                    st.record_log_offset = _file_size(st.log_path)
                    st.record_stem = stems[st.key]
                self._host_stopped.pop(name, None)
        out['ok'] = bool(accepted) or (not on and not targets)
        out['message'] = '' if out['ok'] else '; '.join(dict.fromkeys(out['refused'].values()))
        main_first = sorted(accepted, key=lambda st: st.stream != MAIN_STREAM)
        out['files'] = [f'{stems[st.key]}_000.{rec["format"]}' for st in main_first] if on else []
        out['file'] = out['files'][0] if out['files'] else ''
        return out

    @staticmethod
    def _record_line(rec, stem):
        """The record start request naming one series and the media folder limits; None for a stop."""
        if stem is None:
            return None
        return '\t'.join(['record_host', 'true', f'stem={stem}', f'cap_dir={rec["folder_path"]}',
                          f'segment_s={rec["segment_s"]}', f'format={rec["format"]}',
                          f'min_free_mb={rec["min_free_mb"]}', f'max_mb={int(rec["max_mb"])}'])

    def host_stopped(self, name):
        """Why the host recording of name ended without a record_host stop, once; '' while it runs or never ended."""
        with self._lock:
            key, reason = self._host_stopped.pop(name, (None, ''))
            st = self._streams.get(key) if key else None
        if st is None:
            return ''
        if reason:
            return reason
        line = _last_stop_line(st.log_path, st.record_log_offset)
        if line:
            return storage_text(line, RECORD_STOPPED, st.key, st.log_path)
        return f'{RECORD_STOPPED}{st.key} ended the recording. Read {st.log_path}.'

    def _host_stream_ended(self, key, reason=''):
        """Drops key from the recording streams; the stop line of the stream log replaces a missing reason."""
        with self._lock:
            st = self._streams.get(key)
            if st is None or key not in self._host_streams.get(st.name, ()):
                return
            self._host_streams[st.name].discard(key)
            if self._host_streams[st.name]:
                return
            self._host_on[st.name] = False
            self._host_stopped[st.name] = (key, reason)
        self._log.warning(f'{key}  System storage recording ended by the video node, log {st.log_path}')

    def _ask(self, st, line, timeout_s):
        """The reply of one control request to the stream's process, None when it does not answer."""
        if not st.control:
            return None
        return control_request(st.control, line, timeout_s)

    def _call_record_host(self, st, on, timeout_s, line=None):
        """(accepted, reply message) of one record request; a stream that does not answer refuses."""
        reply = self._ask(st, line or f'record_host {"true" if on else "false"}', timeout_s)
        if reply is None:
            return False, f'{RECORD_REFUSED}{st.key} not answering. Wait for the stream to open.'
        seq = reply.get('record_seq')
        if on and reply.get('ok') and isinstance(seq, int):
            with self._lock:
                st.record_seq = seq
        return bool(reply.get('ok')), str(reply.get('message') or '')

    def photo_stream(self, name, stream=None):
        """The stream a host photo of stream (the main stream when None, else the first) is taken from while its
        process decodes; None otherwise."""
        with self._lock:
            streams = [st for st in self._streams.values() if st.name == name]
        if stream is None:
            st = next((s for s in streams if s.stream == MAIN_STREAM), streams[0] if streams else None)
        else:
            st = next((s for s in streams if s.stream == stream), None)
        if st is None or not self.records:
            return None
        p = dict(st.params)
        return st if st.ros and (p.get('publish_raw') or p.get('publish_compressed')) else None

    def photo_host(self, name, timeout_s=PHOTO_CALL_TIMEOUT_S, streams=None, stamp=None):
        """One full-size frame per asked stream (the main stream when None) into the camera's pictures folder.

        {ok, file, files, message, refused}: ok when every asked stream saved; refused maps a stream to its refusal.
        """
        out = {'ok': False, 'file': '', 'files': [], 'message': '', 'refused': {}}
        rec = self._rec(name)
        if streams is None:
            st = self.photo_stream(name)
            if st is None:
                out['message'] = f'{PHOTO_REFUSED}{name} has no decoded stream. Check the bridge log.'
                return out
            asked = [st.stream]
        else:
            asked = list(dict.fromkeys(str(s) for s in streams))
        second, ms = capture_stamp(stamp)
        results = {}

        def one(stream):
            results[stream] = self._photo_one(name, stream, rec, f'{second}_{ms}', timeout_s)
        threads = [threading.Thread(target=one, args=(s,), daemon=True) for s in asked]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout_s + 1.0)
        for stream in sorted(asked, key=lambda s: s != MAIN_STREAM):
            ok, text = results.get(stream, (False, f'{PHOTO_REFUSED}{name}/{stream} not answering. Wait for the '
                                                   'stream to open.'))
            if ok:
                out['files'].append(text)
            else:
                out['refused'][stream] = text
        out['ok'] = bool(asked) and not out['refused']
        out['file'] = out['files'][0] if out['files'] else ''
        out['message'] = '; '.join(dict.fromkeys(out['refused'].values()))
        return out

    def _photo_one(self, name, stream, rec, stamp, timeout_s):
        """(written, file path or refusal) of one stream's photo."""
        st = self.photo_stream(name, stream)
        if st is None:
            return False, f'{PHOTO_REFUSED}{name}/{stream} decodes no frame. Show the stream in the preview.'
        if not _running(st.proc):
            return False, f'{PHOTO_REFUSED}{st.key} not running. Wait for the stream to open.'
        path = free_path(picture_path(rec['folder_path'], rec['camera_folder'], stamp, stream))
        line = '\t'.join(['snapshot', f'path={path}', f'cap_dir={rec["folder_path"]}',
                          f'min_free_mb={rec["min_free_mb"]}', f'max_mb={int(rec["max_mb"])}'])
        ok, message = self._call_snapshot(st, timeout_s, line)
        if not ok and not message.startswith(PHOTO_REFUSED):
            message = storage_text(message, PHOTO_REFUSED, st.key, st.log_path)
        if not ok:
            self._log.warning(f'{st.key}  {message}')
        return ok, message

    def _call_snapshot(self, st, timeout_s, line='snapshot'):
        """(written, file path or refusal) of one snapshot request."""
        reply = self._ask(st, line, timeout_s)
        if reply is None:
            return False, f'{PHOTO_REFUSED}{st.key} not answering. Wait for the stream to open.'
        return bool(reply.get('ok')), str(reply.get('message') or '')

    def _create_entities(self, st):
        if self._node is None or not st.ros:
            return
        r = ros_names()
        names = st.names
        base = '/' + st.camera_topic

        def on(tail):
            return names is None or names.on(f'{st.stream}/{tail}')

        def full(tail):
            return names.resolve(f'{st.stream}/{tail}') if names is not None else f'{base}/{tail}'
        if on('alive'):
            st.pub = self._node.create_publisher(r.Bool, full('alive'), r.ALIVE_QOS)
            st.pub.publish(r.Bool(data=False))
        if on('video/status'):
            st.services = (
                self._node.create_service(r.Trigger, full('video/status'),
                                          lambda req, res, k=st.key: self._on_status(req, res, k),
                                          callback_group=r.MutuallyExclusiveCallbackGroup()),
            )

    def readdress(self, name, ip):
        """Points every stream of camera name at ip and restarts the running ones; returns the moved keys."""
        moved = []
        for key in self.stream_keys(name):
            st = self._streams.get(key)
            if st is None or not st.url_template:
                continue
            url = st.url_template.replace('{ip}', str(ip))
            with st.op_lock:
                with self._lock:
                    old = dict(st.params).get('url')
                    if url == old:
                        continue
                    st.params = [(k, url if k == 'url' else v) for k, v in st.params]
                    running = _running(st.proc)
            moved.append(key)
            self._log.info(f'{key}  url {url}, was {old}')
            if running:
                self.stop_stream(key)
                self.start_stream(key)
        return moved

    def keys(self):
        with self._lock:
            return list(self._streams)

    def relay_sinks(self, name, stream):
        """Forward video to targets of a registered stream, [] without one or while forwarding is off, None when the
        stream has no pipeline here."""
        with self._lock:
            st = self._streams.get(f'{name}/{stream}')
        if st is None or not self.records:
            return None
        feed = f'udp://{RELAY_FEED_HOST}:{st.feed_port}' if st.feed_port else ''
        return [s for s in dict(st.params).get('sinks') or [] if s != feed]

    def relay_running(self):
        """True while the relay server process runs."""
        with self._lock:
            proc = self._relay.proc
        return _running(proc)

    def relay_url(self, name, stream, host):
        """rtsp://<host>:<port>/<camera>/<stream> while the relay serves the stream, else ''."""
        with self._lock:
            st = self._streams.get(f'{name}/{stream}')
            served = st is not None and st.feed_port is not None
        if not served or not self.relay_running():
            return ''
        return f'rtsp://{host}:{self.relay_port}{relay_path(name, stream)}'

    def preview_relays(self, name):
        """{stream: {url, encoding}} of camera name on the loopback relay, a relay restarting included.

        {} only without a relay server, so the preview opens the camera only where no relay can serve the stream.
        """
        if not self._relay_enabled():
            return {}
        with self._lock:
            return {st.stream: {'url': f'rtsp://{RELAY_FEED_HOST}:{self.relay_port}{relay_path(st.name, st.stream)}',
                                'encoding': str(dict(st.params).get('stream_encoding', ''))}
                    for st in self._streams.values() if st.name == name and st.feed_port is not None}

    def stream_info(self, name):
        """{stream: {fps, rate, width, height, codec, decoder}} each running stream of name reports, values it read."""
        with self._lock:
            return {st.stream: dict(st.info) for st in self._streams.values() if st.name == name and st.info}

    def frame_rates(self, name):
        """{stream: fps} of camera name: the rate the stream states, else the units per second measured over 5 s.

        A stream with neither yet is absent.
        """
        out = {}
        for stream, info in self.stream_info(name).items():
            for key in ('fps', 'rate'):
                value = info.get(key)
                if isinstance(value, (int, float)) and math.isfinite(value) and value > 0:
                    out[stream] = float(value)
                    break
        return out

    def _write_mounts(self):
        """Writes every stream's relay mount to the file the relay server reads each second."""
        path = self.relay_mounts_path
        with self._mounts_lock:
            with self._lock:
                text = ''.join(f'{relay_path(st.name, st.stream)} {st.feed_port} '
                               f'{dict(st.params).get("stream_encoding")}\n'
                               for st in self._streams.values() if st.feed_port is not None)
            tmp = None
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                with contextlib.suppress(OSError):
                    if path.read_text() == text:
                        return
                with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False, prefix=path.name + '.',
                                                 suffix='.tmp') as f:
                    tmp = f.name
                    f.write(text)
                os.replace(tmp, path)
                tmp = None
            except OSError as e:
                self._log.error(f'relay mounts  {path} not written: {e}')
            finally:
                if tmp is not None:
                    with contextlib.suppress(OSError):
                        os.unlink(tmp)

    def _readback_encoding(self, st):
        """stream.encoding of the camera readback for the main stream, '' when it reads none."""
        if st.settings is None or st.stream != MAIN_STREAM:
            return ''
        try:
            value = str((st.settings() or {}).get('stream.encoding') or '').lower()
        except Exception:
            return ''
        return value if value in STREAM_ENCODINGS else ''

    def _follow_encoding(self, st):
        """Takes stream.encoding of the camera readback into the main stream; True when it changed."""
        value = self._readback_encoding(st)
        if not value:
            return False
        with self._lock:
            old = dict(st.params).get('stream_encoding')
            if value == old:
                return False
            st.params = [(k, value if k == 'stream_encoding' else v) for k, v in st.params]
        self._log.info(f'{st.key}  stream_encoding {value}, was {old}')
        if self._relay_executable is not False:
            self._write_mounts()
        return True

    def _encoding_changes(self):
        """Running main streams whose camera now encodes in another codec than the one they decode."""
        with self._lock:
            running = [st for st in self._streams.values()
                       if st.settings is not None and st.stream == MAIN_STREAM and _running(st.proc)
                       and not st.stopping]
        return [st for st in running
                if self._readback_encoding(st) not in ('', dict(st.params).get('stream_encoding'))]

    def _calibration_key(self, st):
        """(file, mtime, size, image orientation) of a calibrated stream now; None when one of them does not read."""
        from . import calibration as cal
        if st.calibration_source is None or st.state is None:
            return None
        try:
            orientation = cal.current_orientation(st.state() or {})
            stat = st.calibration_source.stat()
        except Exception:
            return None
        return (str(st.calibration_source), stat.st_mtime_ns, stat.st_size, orientation)

    def _follow_calibration(self, st):
        """Points camera_info_path at the calibration turned to the current image orientation."""
        from . import calibration as cal
        key = self._calibration_key(st)
        if key is None:
            return
        import yaml
        path, orientation = st.calibration_source, key[3]
        url = f'file://{path}'
        try:
            text = path.read_text()
            oriented = cal.oriented_text(text, orientation, yaml.safe_load)
            if oriented != text:
                copy = self.log_root / ORIENTED_DIR / f'{st.name}_{st.stream}.yaml'
                cal.write_atomic(copy, oriented)
                url = f'file://{copy}'
        except Exception as e:
            self._log.warning(f'{st.key}  camera_info_path {path} published as stored, not turned to quarter '
                              f'turns {orientation.quarter_turns} mirror {str(orientation.mirror).lower()}: {e}')
        with self._lock:
            st.calibration_applied = key
            st.params = [(k, url if k == 'camera_info_path' else v) for k, v in st.params]

    def _calibration_changes(self):
        """Running calibrated streams whose image orientation or calibration file changed since their start."""
        with self._lock:
            running = [st for st in self._streams.values()
                       if st.calibration_source is not None and _running(st.proc) and not st.stopping]
        changed = []
        for st in running:
            key = self._calibration_key(st)
            if key is None or key == st.calibration_applied:
                continue
            old = st.calibration_applied
            o = key[3]
            if old is None or old[3] != o:
                what = f'image orientation quarter turns {o.quarter_turns}, mirror {str(o.mirror).lower()}'
            else:
                what = f'camera_info_path {key[0]} changed'
            changed.append((st, what))
        return changed

    def argv(self, key):
        return self._argv(self._streams[key])

    def _argv(self, st):
        exe = self._executable or [resolve_video_executable() or VIDEO_EXECUTABLE]
        if st.ros:
            out = list(exe) + ['--ros-args', '-r', f'__node:={st.name}_{st.stream}_video']
            out += [arg for pair in image_remaps(st) for arg in ('-r', pair)]
        else:
            out = list(exe) + [NO_ROS]
        params = st.params
        if self.records:
            # Read at each start, so a media folder change reaches the video node at its next start.
            record = self._record_params(st.name, st.stream)
            names = {k for k, _ in record}
            params = [(k, v) for k, v in st.params if k not in names] + record
        for pname, value in params:
            out += ['-p', f'{pname}:={_param_text(value)}']
        if self._host_on.get(st.name) and st.key in self._host_streams.get(st.name, ()):
            # A recovery restart resumes the host recording in a new series stamped at the resume.
            rec = self._rec(st.name)
            st.record_stem = video_stem(rec['folder_path'], rec['camera_folder'], None, st.stream)
            out += ['-p', 'record_host:=true', '-p', f'record_stem:={_param_text(str(st.record_stem))}']
        if st.zoom_feed:
            with self._lock:
                st.zoom_sent = st.zoom_step
                # A call to a node that exited never completes; the new node takes the step from argv.
                st.zoom_pending = False
            out += ['-p', f'zoom_step:={st.zoom_step}']
        if st.factor_feed:
            with self._lock:
                st.factor_sent = factor = st.zoom_factor
                st.factor_pending = False
            # The command line carries no NaN: an unknown factor starts the node with zoom_factor unset.
            if math.isfinite(factor):
                out += ['-p', f'zoom_factor:={_param_text(float(factor))}']
        return out

    def relay_argv(self):
        exe = self._relay_executable or [resolve_relay_executable() or RELAY_EXECUTABLE]
        return list(exe) + ['--mounts', str(self.relay_mounts_path), '--port', str(self.relay_port),
                            '--address', self.relay_address]

    def _zoom_subscribe(self, name):
        try:
            from skydroid_msgs.msg import ZoomState
        except ImportError:
            self._log.warning(f'{name}.video  zoom feed off: skydroid_msgs absent, calibration stays off. '
                              'Build skydroid_msgs.')
            return
        self._zoom_subs[name] = self._node.create_subscription(
            ZoomState, self._zoom_topics.get(name) or zoom_topic(name),
            lambda msg, n=name: self.set_zoom_step(n, msg.step), ros_names().ALIVE_QOS,
            callback_group=self._record_group)

    def set_zoom_step(self, name, step):
        """Zoom step of camera name for its calibrated streams; the calibration applies at step 0 only."""
        step = int(step) if step is not None and int(step) >= 0 else ZOOM_STEP_UNKNOWN
        with self._lock:
            changed = [st for st in self._streams.values()
                       if st.name == name and st.zoom_feed and st.zoom_step != step]
            for st in changed:
                st.zoom_step = step
        for st in changed:
            self._push_zoom_step(st)

    def _param_client(self, st):
        """Caller holds self._lock."""
        if st.param_client is None:
            st.param_client = self._node.create_client(
                ros_names().SetParameters, f'/{st.name}_{st.stream}_video/set_parameters',
                callback_group=self._record_group)
        return st.param_client

    def _push_zoom_step(self, st):
        with self._lock:
            proc = st.proc
            if not st.zoom_feed or not _running(proc) or st.zoom_pending or st.zoom_sent == st.zoom_step:
                return
            step = st.zoom_step
            client = self._param_client(st)
        # A node still starting has no parameter service yet; the watchdog sends the step once it has.
        if not client.service_is_ready():
            return
        r = ros_names()
        value = r.ParameterValue(type=r.ParameterType.PARAMETER_INTEGER, integer_value=step)
        request = r.SetParameters.Request(parameters=[r.Parameter(name='zoom_step', value=value)])
        with self._lock:
            st.zoom_pending = True
        future = client.call_async(request)
        future.add_done_callback(lambda f, st=st, step=step, proc=proc: self._zoom_step_done(st, step, f, proc))

    def _zoom_step_done(self, st, step, future, proc):
        with self._lock:
            # The reply of a node since restarted describes no running node.
            if st.proc is not proc:
                return
        try:
            result = future.result().results[0]
            ok, reason = bool(result.successful), str(result.reason)
        except Exception as e:
            with self._lock:
                st.zoom_pending = False
            self._log.warning(f'{st.key}.zoom_step  {step} not set: {e}', throttle_duration_sec=30.0)
            return
        with self._lock:
            st.zoom_pending = False
            # A refusal is not retried: the same step would be refused again.
            st.zoom_sent = step
        if not ok:
            self._log.warning(f'{st.key}.zoom_step  {step} refused: {reason}')

    def set_zoom_factor(self, name, factor):
        """Zoom factor of camera name for its streams fed from the camera state; NaN marks it unknown."""
        factor = float(factor) if factor is not None else math.nan
        with self._lock:
            changed = [st for st in self._streams.values()
                       if st.name == name and st.factor_feed and not same_factor(st.zoom_factor, factor)]
            for st in changed:
                st.zoom_factor = factor
        for st in changed:
            self._push_zoom_factor(st)

    def _push_zoom_factor(self, st):
        with self._lock:
            proc = st.proc
            if (not st.factor_feed or not _running(proc) or st.factor_pending
                    or same_factor(st.factor_sent, st.zoom_factor)):
                return
            factor = st.zoom_factor
            client = self._param_client(st)
        if not client.service_is_ready():
            return
        r = ros_names()
        value = r.ParameterValue(type=r.ParameterType.PARAMETER_DOUBLE, double_value=factor)
        request = r.SetParameters.Request(parameters=[r.Parameter(name='zoom_factor', value=value)])
        with self._lock:
            st.factor_pending = True
        future = client.call_async(request)
        future.add_done_callback(lambda f, st=st, factor=factor, proc=proc: self._zoom_factor_done(st, factor, f, proc))

    def _zoom_factor_done(self, st, factor, future, proc):
        with self._lock:
            if st.proc is not proc:
                return
        try:
            result = future.result().results[0]
            ok, reason = bool(result.successful), str(result.reason)
        except Exception as e:
            with self._lock:
                st.factor_pending = False
            self._log.warning(f'{st.key}.zoom_factor  {factor} not set: {e}', throttle_duration_sec=30.0)
            return
        with self._lock:
            st.factor_pending = False
            st.factor_sent = factor
        if not ok:
            self._log.warning(f'{st.key}.zoom_factor  {factor} refused: {reason}')

    def _zoom_poll(self):
        """Zoom step and zoom factor of each camera whose camera/zoom topic is switched off, read from its camera
        state."""
        with self._lock:
            due = {st.name: (st.state, st.zoom_formula) for st in self._streams.values()
                   if (st.zoom_feed or st.factor_feed) and st.state is not None
                   and self._zoom_topics.get(st.name) == ''}
        for name, (state, formula) in due.items():
            step = state_zoom_step(state)
            if step is not None:
                self.set_zoom_step(name, step)
            factor = state_zoom_factor(state, formula)
            if factor is not None:
                self.set_zoom_factor(name, factor)

    def _zoom_retry(self):
        with self._lock:
            due = [st for st in self._streams.values()
                   if st.zoom_feed and st.zoom_sent != st.zoom_step and not st.zoom_pending]
            factors = [st for st in self._streams.values()
                       if st.factor_feed and not same_factor(st.factor_sent, st.zoom_factor) and not st.factor_pending]
        for st in due:
            self._push_zoom_step(st)
        for st in factors:
            self._push_zoom_factor(st)

    def is_alive(self, key):
        with self._lock:
            return self._streams[key].alive

    def _set_alive(self, st, alive):
        """Caller holds self._lock."""
        if st.alive == alive:
            return
        st.alive = alive
        if st.pub is not None:
            try:
                st.pub.publish(ros_names().Bool(data=alive))
            except Exception:
                pass
        if st.on_alive is not None:
            self._notify_q.put((st, alive))

    def _notify_loop(self):
        while True:
            item = self._notify_q.get()
            if item is None:
                return
            st, alive = item
            try:
                st.on_alive(st.stream, alive)
            except Exception as e:
                self._log.warning(f'{st.key}.on_alive  {e}')

    def _on_frame(self, key):
        now = time.monotonic()
        with self._lock:
            st = self._streams.get(key)
            if st is None or st.proc is None or st.stopping:
                return
            st.last_frame = now
            st.open_since = None
            st.stalled_since = None
            if st.alive_since is None:
                st.alive_since = now
            if not st.alive:
                self._set_alive(st, True)
                self._log.info(f'{key}  alive')

    def poll_status(self):
        """Reads the status of every running stream: new units count as frames; a recording it ended is reported."""
        with self._lock:
            running = [(st.key, st.proc.pid) for st in self._streams.values()
                       if st.control and _running(st.proc) and not st.stopping]
        for key, pid in running:
            st = self._streams.get(key)
            reply = self._ask(st, 'status', STATUS_TIMEOUT_S) if st is not None else None
            if reply is not None and reply.get('ok'):
                self._on_stream_status(key, pid, reply)

    def _on_stream_status(self, key, pid, status):
        """Applies one status reply of the process pid of stream key."""
        units = status.get('units')
        with self._lock:
            st = self._streams.get(key)
            if st is None or st.proc is None or st.proc.pid != pid:
                return
            moved = isinstance(units, int) and units > st.units_seen
            if isinstance(units, int):
                st.units_seen = units
            st.info = {k: status[k] for k in ('fps', 'rate', 'width', 'height', 'codec', 'decoder')
                       if status.get(k) not in (None, 0, 0.0, '')}
            recording = key in self._host_streams.get(st.name, ())
            seq = status.get('record_seq')
            ended = (recording and status.get('record_host') is False and isinstance(seq, int)
                     and seq >= st.record_seq)
        if moved:
            self._on_frame(key)
        if ended:
            line = str(status.get('record_stop') or '')
            reason = storage_text(line, RECORD_STOPPED, key, st.log_path) if line else ''
            self._host_stream_ended(key, reason)

    def _open_log(self, label):
        log_dir = self.log_root / label
        log_dir.mkdir(parents=True, exist_ok=True)
        prefix = f'{label}_'
        existing = sorted(log_dir.glob(prefix + '*.log'), key=lambda p: (_log_seq(p, prefix), p.name))
        # Starts are ordered by a counter, not by the clock: a boot at the unix epoch stamps them out of order.
        seq = max([_read_seq(log_dir / '.seq')] + [_log_seq(p, prefix) for p in existing]) + 1
        while len(existing) >= MAX_LOG_FILES:
            existing.pop(0).unlink(missing_ok=True)
        (log_dir / '.seq').write_text(f'{seq}\n')
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        path = log_dir / f'{prefix}{seq}.{stamp}.log'
        return open(path, 'w'), path

    def _open_argv_log(self, label, argv, head):
        """(log file containing argv, its path), else (None, None) after one error line."""
        log_file = None
        try:
            log_file, log_path = self._open_log(label)
            log_file.write(' '.join(argv) + '\n')
            log_file.flush()
            return log_file, log_path
        except OSError as e:
            if log_file is not None:
                with contextlib.suppress(OSError):
                    log_file.close()
            self._log.error(f'{head}  log not opened: {e}, output discarded')
            return None, None

    def _spawn(self, argv, log_file):
        # Own session: a stop signals the group, a terminal Ctrl-C reaches no stream; a bridge exit is stdin EOF to it.
        return subprocess.Popen(argv, stdin=subprocess.PIPE,
                                stdout=subprocess.DEVNULL if log_file is None else log_file,
                                stderr=subprocess.STDOUT, start_new_session=True)

    def _signal_group(self, pgid, sig):
        try:
            os.killpg(pgid, sig)
            return True
        except (ProcessLookupError, PermissionError):
            return False

    def _kill_group(self, pgid):
        if pgid is not None and _group_members(pgid):
            self._signal_group(pgid, signal.SIGKILL)

    @staticmethod
    def _close_log(st):
        if st.log_file is not None:
            try:
                st.log_file.close()
            except Exception:
                pass
            st.log_file = None

    def start_stream(self, key):
        st = self._streams.get(key)
        if st is None:
            return False, NO_PIPELINE.format(key)
        with st.op_lock:
            if self._closed:
                return False, 'refused - video manager shut down'
            with self._lock:
                if self._streams.get(key) is not st:
                    return False, NO_PIPELINE.format(key)
                if _running(st.proc):
                    return True, f'already running, pid {st.proc.pid}'
            self._follow_encoding(st)
            self._follow_calibration(st)
            argv = self._argv(st)
            if self._executable is None and resolve_video_executable() is None:
                self._log.error(f'{key}  {VIDEO_EXECUTABLE} not found')
                return False, f'refused - {VIDEO_EXECUTABLE} not found. Build {VIDEO_PACKAGE}.'
            log_file, log_path = self._open_argv_log(f'{st.name}_{st.stream}', argv, key)
            try:
                proc = self._spawn(argv, log_file)
            except Exception as e:
                if log_file is not None:
                    log_file.close()
                self._log.error(f'{key}  start failed: {e}')
                return False, f'start failed: {e}'
            with self._lock:
                st.proc = proc
                st.pgid = proc.pid
                st.log_file, st.log_path = log_file, log_path
                st.record_log_offset = 0
                st.record_seq = 0
                st.units_seen = 0
                st.info = {}
                st.stopping = False
                st.last_frame = None
                st.open_since = time.monotonic()
                st.alive_since = None
                st.stalled_since = None
                st.recovery_due = None
                self._set_alive(st, False)
            self._log.info(f'{key}  started, pid {proc.pid}, log {log_path}')
            return True, f'started, pid {proc.pid}'

    def stop_stream(self, key):
        st = self._streams.get(key)
        if st is None:
            return False, NO_PIPELINE.format(key)
        return self._stop(st)

    def _stop(self, st):
        key = st.key
        with st.op_lock:
            with self._lock:
                st.recovery_due = None
                st.stalled_since = None
                st.alive_since = None
                st.open_since = None
                proc, pgid = st.proc, st.pgid
                if proc is None:
                    self._set_alive(st, False)
                    return True, 'already stopped'
                st.stopping = True
                st.last_frame = None
                self._set_alive(st, False)
            killed = self._terminate(proc, pgid)
            with self._lock:
                st.proc = None
                st.pgid = None
                st.stopping = False
                self._close_log(st)
            if killed:
                self._log.warning(f'{key}  killed after {self.stop_grace_s:.1f} s SIGINT grace')
                return True, f'killed after {self.stop_grace_s:.1f} s grace'
            self._log.info(f'{key}  stopped')
            return True, 'stopped'

    def _terminate(self, proc, pgid):
        """SIGINT to the group, SIGKILL after the grace; True when SIGKILL was needed."""
        killed = False
        if proc.poll() is None:
            self._signal_group(pgid, signal.SIGINT)
            try:
                proc.wait(timeout=self.stop_grace_s)
            except subprocess.TimeoutExpired:
                killed = True
                self._signal_group(pgid, signal.SIGKILL)
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    self._log.error(f'pid {proc.pid}  alive after SIGKILL')
        # The leader exiting does not prove the group empty; a live pgid cannot be reused by another group.
        self._kill_group(pgid)
        if proc.stdin is not None:
            proc.stdin.close()
        return killed

    def _relay_enabled(self):
        if self._relay_executable is False:
            return False
        if self._relay_executable is None and resolve_relay_executable() is None:
            if not self._relay.missing_logged:
                self._relay.missing_logged = True
                self._log.error(f'relay  {RELAY_EXECUTABLE} not found, the preview opens the camera streams. '
                                f'Build {VIDEO_PACKAGE}.')
            return False
        return True

    def _start_relay(self):
        """Starts the relay server once a stream is registered; True while it runs."""
        relay = self._relay
        with relay.op_lock:
            if self._closed or not self._relay_enabled():
                return False
            with self._lock:
                if _running(relay.proc):
                    return True
                if not any(st.feed_port is not None for st in self._streams.values()):
                    return False
            self._write_mounts()
            argv = self.relay_argv()
            log_file, log_path = self._open_argv_log(RELAY_LOG_NAME, argv, 'relay')
            try:
                proc = self._spawn(argv, log_file)
            except Exception as e:
                if log_file is not None:
                    log_file.close()
                self._log.error(f'relay  start failed: {e}')
                return False
            with self._lock:
                relay.proc, relay.pgid = proc, proc.pid
                relay.log_file, relay.log_path = log_file, log_path
                relay.started_at = time.monotonic()
                relay.recovery_due = None
            self._log.info(f'relay  rtsp://{self.relay_address}:{self.relay_port}, pid {proc.pid}, log {log_path}')
            return True

    def _stop_relay(self):
        relay = self._relay
        with relay.op_lock:
            with self._lock:
                proc, pgid = relay.proc, relay.pgid
                relay.recovery_due = None
            if proc is None:
                return
            self._terminate(proc, pgid)
            with self._lock:
                relay.proc = relay.pgid = None
                self._close_log(relay)

    def _relay_tick(self, now):
        relay = self._relay
        start = False
        with self._lock:
            proc = relay.proc
            if proc is not None and proc.poll() is not None:
                code = proc.poll()
                pgid = relay.pgid
                relay.proc = relay.pgid = None
                self._close_log(relay)
                self._kill_group(pgid)
                lived = now - relay.started_at if relay.started_at is not None else 0.0
                if lived >= self.recovery_reset_s:
                    relay.recovery_n = 0
                delay = self._backoff(relay)
                relay.recovery_due = now + delay
                self._log.warning(f'relay  exited, code {code}, restart in {delay:.1f} s, log {relay.log_path}')
            elif proc is None and relay.recovery_due is not None and now >= relay.recovery_due:
                relay.recovery_due = None
                start = True
        if start and not self._start_relay():
            with self._lock:
                relay.recovery_due = time.monotonic() + self._backoff(relay)

    def _backoff(self, holder):
        """The ladder rung of the next recovery of a stream or the relay; climbs one rung."""
        delay = self.backoff_s[min(holder.recovery_n, len(self.backoff_s) - 1)]
        holder.recovery_n += 1
        return delay

    def _schedule_recovery(self, st, why, now):
        """Caller holds self._lock."""
        if self._closed:
            return
        delay = self._backoff(st)
        st.recovery_due = now + delay
        self._log.warning(f'{st.key}  recovery {st.recovery_n} in {delay:.1f} s, {why}')

    def _watchdog_loop(self):
        while not self._watchdog_stop.wait(self.watchdog_period_s):
            try:
                self.watchdog_tick()
            except Exception as e:
                self._log.error(f'video watchdog  {e}')

    def watchdog_tick(self, now=None):
        self.poll_status()
        now = time.monotonic() if now is None else now
        restarts = []
        with self._lock:
            streams = list(self._streams.values())
            for st in streams:
                proc = st.proc
                if proc is None or st.stopping:
                    continue
                code = proc.poll()
                if code is not None:
                    pgid = st.pgid
                    st.proc = None
                    st.pgid = None
                    st.last_frame = None
                    st.open_since = None
                    st.alive_since = None
                    st.stalled_since = None
                    self._close_log(st)
                    self._set_alive(st, False)
                    self._log.warning(f'{st.key}  exited, code {code}')
                    self._kill_group(pgid)
                    self._schedule_recovery(st, f'exit code {code}', now)
                    continue
                if st.last_frame is None:
                    if st.open_since is not None and now - st.open_since >= self.latch_timeout_s:
                        self._log.warning(f'{st.key}  no frame within {self.latch_timeout_s:.0f} s')
                        restarts.append((st, 'no frame'))
                    continue
                elapsed = now - st.last_frame
                if elapsed <= st.threshold:
                    st.stalled_since = None
                    if st.alive_since is None:
                        st.alive_since = now
                    if st.recovery_n and now - st.alive_since >= self.recovery_reset_s:
                        st.recovery_n = 0
                    continue
                st.alive_since = None
                if st.stalled_since is None:
                    st.stalled_since = now
                if st.alive:
                    self._set_alive(st, False)
                    self._log.warning(f'{st.key}  stalled, {elapsed:.1f} s since last frame, '
                                      f'threshold {st.threshold:.1f} s')
                held = now - st.stalled_since
                if held >= self.stall_grace_s:
                    restarts.append((st, 'stalled'))
        for st, why in restarts:
            self.stop_stream(st.key)
            with self._lock:
                self._schedule_recovery(st, why, now)
        encoding = self._encoding_changes()
        changes = [(st, f'camera encodes {self._readback_encoding(st)}') for st in encoding]
        changes += [(st, what) for st, what in self._calibration_changes() if st not in encoding]
        for st, what in changes:
            # One restart per change: the start takes the new codec, or the turned calibration, into the node.
            self._log.info(f'{st.key}  {what}')
            self.stop_stream(st.key)
            ok, msg = self.start_stream(st.key)
            if not ok:
                with self._lock:
                    self._schedule_recovery(st, msg, now)
        due = []
        with self._lock:
            for st in streams:
                if st.recovery_due is not None and now >= st.recovery_due and st.proc is None:
                    st.recovery_due = None
                    due.append(st)
        for st in due:
            ok, msg = self.start_stream(st.key)
            if not ok:
                with self._lock:
                    self._schedule_recovery(st, msg, time.monotonic())
        self._relay_tick(now)
        if self._node is not None:
            self._zoom_poll()
            self._zoom_retry()

    def sweep_strays(self):
        """Stops orphaned video and relay processes of this manager's streams that a previous bridge left running."""
        with self._lock:
            owned = {st.proc.pid for st in self._streams.values() if st.proc is not None}
            if self._relay.proc is not None:
                owned.add(self._relay.proc.pid)
            tokens = {f'camera_topic:={st.camera_topic}' for st in self._streams.values()}
        relay_token = str(self.relay_mounts_path)
        exe = self._executable or [resolve_video_executable() or VIDEO_EXECUTABLE]
        exe_names = {os.path.basename(e) for e in exe}
        relay_exe = self._relay_executable or [resolve_relay_executable() or RELAY_EXECUTABLE]
        relay_names = {os.path.basename(e) for e in relay_exe}
        own_pgid = os.getpgid(0)
        groups = set()
        for pid in os.listdir('/proc'):
            if not pid.isdigit() or int(pid) == os.getpid() or int(pid) in owned:
                continue
            fields = _cmdline_fields(pid)
            names = {os.path.basename(f) for f in fields}
            video = (('--ros-args' in fields or NO_ROS in fields) and tokens.intersection(fields)
                     and exe_names.intersection(names))
            relay = not self.relay_source and relay_token in fields and relay_names.intersection(names)
            if not video and not relay:
                continue
            if not is_orphan(pid):
                continue
            try:
                pgid = os.getpgid(int(pid))
            except (ProcessLookupError, PermissionError):
                continue
            if pgid != own_pgid and pgid not in owned:
                groups.add(pgid)
        for pgid in groups:
            self._signal_group(pgid, signal.SIGINT)
            deadline = time.monotonic() + self.stop_grace_s
            while time.monotonic() < deadline and _group_members(pgid):
                time.sleep(0.05)
            killed = bool(_group_members(pgid))
            if killed:
                self._signal_group(pgid, signal.SIGKILL)
            self._log.warning(f'video stray  pgid {pgid} {"killed" if killed else "stopped"}')
        return len(groups)

    def start(self):
        """Node start: the relay server, then every stream."""
        self.sweep_strays()
        self._started = True
        self._start_relay()
        self._start_streams(self.keys())

    def _start_streams(self, keys):
        for key in keys:
            st = self._streams.get(key)
            if st is None:
                continue
            ok, msg = self.start_stream(key)
            if not ok:
                with self._lock:
                    self._schedule_recovery(st, msg, time.monotonic())

    def status(self, key):
        with self._lock:
            st = self._streams[key]
            if _running(st.proc):
                return True, f'running, pid {st.proc.pid}'
            return False, 'stopped'

    def status_all(self):
        lines = [f'{key}  {self.status(key)[1]}' for key in self.keys()]
        return '\n'.join(lines) if lines else 'no video streams'

    def shutdown(self):
        """Stops every stream process and the relay."""
        self._closed = True
        self._watchdog_stop.set()
        if self._timer is not None:
            try:
                self._timer.cancel()
            except Exception:
                pass
        if self._watchdog_thread is not None and self._watchdog_thread is not threading.current_thread():
            self._watchdog_thread.join(timeout=self.watchdog_period_s + 2.0)
        for key in self.keys():
            try:
                self.stop_stream(key)
            except Exception as e:
                self._log.warning(f'{key}  stop failed: {e}')
        try:
            self._stop_relay()
        except Exception as e:
            self._log.warning(f'relay  stop failed: {e}')
        self._notify_q.put(None)
        self._notifier.join(timeout=2.0)

    def _on_status(self, _req, res, key):
        res.success, res.message = self.status(key)
        return res

    def _on_status_all(self, _req, res):
        res.success = True
        res.message = self.status_all()
        return res
