"""This module publishes the TF frames of one camera and looks up the gimbal/track point and the vehicle state."""

import math
import re
import threading
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener

from . import pointing as pt
from .ros_naming import NOSE, STANDARD, child_frame_of, mount_mode, parent_frame_of, profile_mount_modes

# camera_link (x forward, z up) to the REP 103 optical frame (z forward, x right, y down).
OPTICAL_QUAT = pt.Quat(-0.5, 0.5, -0.5, 0.5)
IDENTITY = pt.Quat(0.0, 0.0, 0.0, 1.0)
# GAC pitch is horizon relative and GAC yaw body relative for every mount.
PITCH_REF = pt.PITCH_REF_HORIZON
BUFFER_S = 10.0


def calibrations_dir():
    """Folder of the calibration files: calibrations/ of the config root."""
    from .config_store import CALIBRATIONS_DIR, config_root
    return Path(config_root()) / CALIBRATIONS_DIR


def calibration_path(name, stream, folder=None):
    """<camera>_<stream>.yaml in the calibrations folder."""
    return Path(folder if folder is not None else calibrations_dir()) / f'{name}_{stream}.yaml'


# tf.frames switches: the camera frame in the mount frame, each stream's optical frame and the rangefinder frame.
FRAME_SWITCHES = ('child', 'optical', 'rangefinder')


def _finite(*values):
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)


def flu_deg(deg):
    """Camera yaw, pitch or rate (right, up positive) as REP 103 (left, down positive), and back; NaN when not finite."""
    # 0.0 - x keeps a zero positive; -x would print -0.0 on the topics.
    return 0.0 - float(deg) if _finite(deg) else math.nan


def enu_yaw_deg(deg):
    """Heading clockwise from y as yaw counterclockwise from x in (-180, 180], and back; NaN when not finite."""
    if not _finite(deg):
        return math.nan
    yaw = (90.0 - float(deg)) % 360.0
    return yaw - 360.0 if yaw > 180.0 else yaw


def tf_mount(profile, requested):
    """Mount mode the TF tree uses: the requested one when the profile offers it, else the profile's first."""
    modes = profile_mount_modes(profile)
    mode = mount_mode(requested)
    if mode in modes:
        return mode
    if modes:
        return modes[0]
    # C01P: a fixed install angle with no mount control is still a nose geometry.
    return NOSE if _finite(getattr(profile, 'install_angle_deg', None)) else STANDARD


def camera_orientations(yaw_deg, pitch_deg, roll_deg=0.0, vehicle=None):
    """Camera orientation in body FLU and world ENU; world None without vehicle (roll, pitch, heading)."""
    roll_deg = roll_deg if _finite(roll_deg) else 0.0
    if vehicle is None or not _finite(*vehicle):
        return pt.gimbal_to_body_quat(yaw_deg, pitch_deg, roll_deg), None
    v_roll, v_pitch, heading = vehicle
    q_world = pt.gimbal_to_world_quat(yaw_deg, pitch_deg, v_roll, v_pitch, heading, PITCH_REF, roll_deg)
    q_vehicle = pt.vehicle_to_world_quat(v_roll, v_pitch, heading)
    r_body = pt.quat_to_matrix(q_vehicle).T @ pt.quat_to_matrix(q_world)
    return pt.matrix_to_quat(r_body), q_world


class RosTf:
    """TF output and lookups for one camera; a frame switch that is off sends nothing of that frame."""

    def __init__(self, node, name, profile, base_frame='base_link', parent_frame='', child_frame='',
                 world_frame='map', max_age_s=0.3, frames=None, mount='hoisted', listen=True,
                 optical_frames=None, rangefinder_frame=''):
        self.node = node
        self.name = name
        self.profile = profile
        self.base_frame = str(base_frame or '')
        self.parent = str(parent_frame or '')
        self.child = str(child_frame or '')
        self.optical_names = {str(k): str(v) for k, v in (optical_frames or {}).items() if v}
        self.rangefinder_name = str(rangefinder_frame or '')
        self.world_frame = str(world_frame)
        self.max_age_s = float(max_age_s)
        self.frames = {f: True for f in FRAME_SWITCHES}
        for key, on in (frames or {}).items():
            if key in self.frames and isinstance(on, bool):
                self.frames[key] = on
        self.mount = mount
        self.optical_turns = {}
        self._static = StaticTransformBroadcaster(node)
        self._dynamic = TransformBroadcaster(node)
        self.buffer = None
        self._listener = None
        self._listen_node = None
        self._listen_exec = None
        self._listen_thread = None
        if listen:
            self.buffer = Buffer(cache_time=Duration(seconds=BUFFER_S))
            self._start_listener()
        self.send_static()

    def _start_listener(self):
        # /tf on the node executor lags behind long service handlers and the pose expires; it runs on its own thread.
        stem = re.sub(r'[^A-Za-z0-9_]', '_', str(self.name)) or 'camera'
        self._listen_node = rclpy.create_node(f'skydroid_{stem}_tf_listener', context=self.node.context,
                                              start_parameter_services=False, enable_rosout=False)
        self._listener = TransformListener(self.buffer, self._listen_node)
        self._listen_exec = SingleThreadedExecutor(context=self.node.context)
        self._listen_exec.add_node(self._listen_node)
        self._listen_thread = threading.Thread(target=self._spin_listener, name=f'{stem}-tf', daemon=True)
        self._listen_thread.start()

    def _spin_listener(self):
        try:
            self._listen_exec.spin()
        except Exception:
            pass

    @property
    def timer_node(self):
        """TF listener node, spun on its own thread; None without TF listening."""
        return self._listen_node

    @property
    def mount_mode(self):
        """Mount mode the gimbal reports in: tf_mount of the profile and the requested mount."""
        return tf_mount(self.profile, self.mount)

    @property
    def parent_frame(self):
        return parent_frame_of(self.parent)

    @property
    def child_frame(self):
        return child_frame_of(self.name, self.child)

    def optical_frame(self, stream):
        return self.optical_names.get(stream) or f'{self.name}_{stream}_optical'

    @property
    def rangefinder_frame(self):
        return self.rangefinder_name or f'{self.name}_rangefinder'

    def gimbal_frames(self):
        """Frames of this camera that turn with the gimbal."""
        frames = [self.child_frame] + [self.optical_frame(s) for s in sorted(self.profile.streams)]
        if 'SLR' in self.profile.supports:
            frames.append(self.rangefinder_frame)
        return frames

    def set_optical_turn(self, stream, q):
        """Turns a stream's optical frame by q (x, y, z, w) about its z axis; resends the static tree on a change."""
        q = tuple(float(v) for v in q)
        if self.optical_turns.get(stream, tuple(IDENTITY)) == q:
            return False
        self.optical_turns[stream] = q
        self.send_static()
        return True

    def optical_quat(self, stream):
        """Rotation camera frame to the stream's optical frame."""
        turn = self.optical_turns.get(stream)
        if turn is None:
            return OPTICAL_QUAT
        return pt.matrix_to_quat(pt.quat_to_matrix(OPTICAL_QUAT) @ pt.quat_to_matrix(turn))

    def _tf(self, parent, child, xyz, q, stamp=None):
        t = TransformStamped()
        t.header.stamp = stamp or self.node.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in xyz)
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = (float(v) for v in q)
        return t

    def static_transforms(self):
        """The optical frames and the rangefinder frame in the camera frame, each while its switch is on."""
        out = []
        if self.frames['optical']:
            out += [self._tf(self.child_frame, self.optical_frame(stream), (0.0, 0.0, 0.0), self.optical_quat(stream))
                    for stream in sorted(self.profile.streams)]
        if self.frames['rangefinder'] and 'SLR' in self.profile.supports:
            out.append(self._tf(self.child_frame, self.rangefinder_frame, (0.0, 0.0, 0.0), IDENTITY))
        return out

    def send_static(self):
        out = self.static_transforms()
        if out:
            self._static.sendTransform(out)

    def publish_gimbal(self, q_body, stamp=None):
        """Sends the camera frame in the mount frame for a body FLU camera orientation; None while its switch is off."""
        if not self.frames['child']:
            return None
        t = self._tf(self.parent_frame, self.child_frame, (0.0, 0.0, 0.0), q_body, stamp)
        self._dynamic.sendTransform(t)
        return t

    def _lookup_aged(self, target, source):
        """(transform, age in s) of the latest target <- source; a static transform has age 0."""
        if self.buffer is None or not target or not source:
            return None
        try:
            t = self.buffer.lookup_transform(target, source, Time())
        except Exception:
            return None
        stamp = Time.from_msg(t.header.stamp)
        age = 0.0
        if stamp.nanoseconds > 0:
            age = max(0.0, (self.node.get_clock().now() - stamp).nanoseconds * 1e-9)
            if age > self.max_age_s:
                return None
        return t, age

    def locate(self, frame, xyz, stamp=None):
        """Point in frame expressed in tf.world_frame at stamp, else at the latest transform; None without one."""
        if frame == self.world_frame:
            return tuple(float(v) for v in xyz)
        if self.buffer is None:
            return None
        t = None
        if stamp is not None and stamp.nanoseconds > 0:
            try:
                t = self.buffer.lookup_transform(self.world_frame, frame, stamp)
            except Exception:
                t = None
        if t is None:
            try:
                t = self.buffer.lookup_transform(self.world_frame, frame, Time())
            except Exception:
                return None
        r = t.transform.rotation
        tr = t.transform.translation
        p = pt.quat_to_matrix((r.x, r.y, r.z, r.w)) @ np.array([float(v) for v in xyz]) + np.array([tr.x, tr.y, tr.z])
        return tuple(float(v) for v in p)

    def vehicle_pose(self):
        """(xyz, q, age_s) of tf.world_frame to tf.base_frame: ENU metres, x y z w, age at this read; None without."""
        found = self._lookup_aged(self.world_frame, self.base_frame)
        if found is None:
            return None
        t, age = found
        tr, r = t.transform.translation, t.transform.rotation
        return (tr.x, tr.y, tr.z), (r.x, r.y, r.z, r.w), age

    def feed_vehicle(self, vehicle):
        """Feeds the world_frame to base_frame transform, stamped with its age, into a VehicleState; True when fed."""
        if vehicle is None:
            return False
        found = self._lookup_aged(self.world_frame, self.base_frame)
        if found is None:
            return False
        t, age = found
        return bool(vehicle.feed_transform(t, age_s=age))

    def close(self):
        for broadcaster in (self._static, self._dynamic):
            try:
                self.node.destroy_publisher(broadcaster.pub_tf)
            except Exception:
                pass
        executor, self._listen_exec = self._listen_exec, None
        if executor is not None:
            executor.shutdown(timeout_sec=1.0)
        thread, self._listen_thread = self._listen_thread, None
        if thread is not None:
            thread.join(timeout=2.0)
        if self._listener is not None:
            try:
                self._listener.unregister()
            except Exception:
                pass
            self._listener = None
        node, self._listen_node = self._listen_node, None
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
