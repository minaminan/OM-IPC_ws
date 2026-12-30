#!/usr/bin/env python3
"""Bridge between PX4 SITL (via MAVROS) + Gazebo 3D LiDAR and OM-IPC.

Key frame guarantees:
- MAVROS /mavros/local_position/pose provides ENU world position and body->world quaternion.
- MAVROS /mavros/local_position/velocity_local provides ENU world linear velocity
  (unlike /mavros/local_position/odom whose twist.linear is in base_link frame).
- Gazebo /gazebo/lidar/points is in lidar_link (FLU, offset +0.12 m Z in base_link);
  this node transforms points into world ENU and filters self-hits and ground.
- Automatically streams/waits for >=25 OM-IPC AttitudeTarget setpoints, then requests
  OFFBOARD mode and arming at 1 Hz when ~auto_arm_offboard is true.
"""

import math
import os
import threading
import xml.etree.ElementTree as ET

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from mavros_msgs.msg import AttitudeTarget, State
from mavros_msgs.srv import CommandBool, MessageInterval, SetMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud, PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray

try:
    from gazebo_msgs.msg import ModelStates
except ImportError:
    ModelStates = None


def quat_to_rot_matrix(qx, qy, qz, qw):
    """Return 3x3 body->world rotation matrix from quaternion (x, y, z, w)."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-9:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def pointcloud2_to_xyz(msg):
    """Fast vectorized extraction of float32 XYZ array (N, 3) from PointCloud2."""
    n_pts = msg.width * msg.height
    if n_pts == 0 or not msg.data:
        return np.empty((0, 3), dtype=np.float64)

    offsets = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            offsets[f.name] = (f.offset, f.datatype)
    if len(offsets) < 3:
        return np.empty((0, 3), dtype=np.float64)

    dtype_map = {
        PointField.FLOAT32: np.float32,
        PointField.FLOAT64: np.float64,
    }
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    expected = n_pts * msg.point_step
    if raw.size < expected:
        n_pts = raw.size // msg.point_step
        if n_pts == 0:
            return np.empty((0, 3), dtype=np.float64)
    raw = raw[: n_pts * msg.point_step].reshape(n_pts, msg.point_step)

    endian = ">" if msg.is_bigendian else "<"
    cols = []
    for axis in ("x", "y", "z"):
        off, dt = offsets[axis]
        np_dt = np.dtype(dtype_map.get(dt, np.float32)).newbyteorder(endian)
        sz = np_dt.itemsize
        cols.append(raw[:, off : off + sz].copy().view(np_dt).reshape(-1).astype(np.float64))
    return np.column_stack(cols)


def xyz_to_pointcloud2(xyz, stamp, frame_id="world"):
    """Pack float32 (N, 3) XYZ array into sensor_msgs/PointCloud2."""
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(xyz.shape[0])
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    if msg.width > 0:
        msg.data = np.asarray(xyz, dtype=np.float32).tobytes()
    else:
        msg.data = b""
    return msg


def rpy_to_rot_matrix(roll, pitch, yaw):
    """Return 3x3 rotation matrix from SDF roll-pitch-yaw (rad)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def rot_matrix_to_quat(R):
    """Return quaternion (x, y, z, w) from 3x3 rotation matrix."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / n, y / n, z / n, w / n)


def parse_sdf_pose(elem):
    """Parse an optional <pose>x y z r p y</pose> child into (t, R)."""
    if elem is None:
        return np.zeros(3, dtype=np.float64), np.eye(3, dtype=np.float64)
    pose_el = elem.find("pose")
    if pose_el is None or not pose_el.text:
        return np.zeros(3, dtype=np.float64), np.eye(3, dtype=np.float64)
    vals = [float(v) for v in pose_el.text.strip().split()]
    while len(vals) < 6:
        vals.append(0.0)
    t = np.array(vals[:3], dtype=np.float64)
    R = rpy_to_rot_matrix(vals[3], vals[4], vals[5])
    return t, R


def compose_pose(t1, R1, t2, R2):
    """Compose two SE(3) poses: T1 * T2."""
    return t1 + R1 @ t2, R1 @ R2


GAZEBO_MATERIAL_RGBA = {
    "Gazebo/Orange": (0.95, 0.45, 0.10, 0.82),
    "Gazebo/Red": (0.85, 0.20, 0.20, 0.82),
    "Gazebo/Green": (0.20, 0.72, 0.30, 0.82),
    "Gazebo/Blue": (0.20, 0.45, 0.88, 0.82),
    "Gazebo/Yellow": (0.92, 0.80, 0.15, 0.82),
    "Gazebo/Grey": (0.65, 0.68, 0.72, 0.40),
    "Gazebo/DarkGrey": (0.35, 0.38, 0.42, 0.65),
    "Gazebo/White": (0.92, 0.92, 0.92, 0.60),
    "Gazebo/Black": (0.18, 0.18, 0.18, 0.80),
    "Gazebo/Wood": (0.65, 0.45, 0.28, 0.82),
}


def parse_material_rgba(visual_el, model_name):
    """Determine RViz RGBA color from SDF <material> element."""
    default_rgba = (0.62, 0.66, 0.72, 0.35) if "wall" in model_name.lower() else (0.90, 0.45, 0.15, 0.80)
    if visual_el is None:
        return default_rgba
    mat = visual_el.find("material")
    if mat is None:
        return default_rgba
    diffuse = mat.find("diffuse")
    if diffuse is not None and diffuse.text:
        vals = [float(v) for v in diffuse.text.strip().split()]
        if len(vals) >= 3:
            alpha = vals[3] if len(vals) >= 4 else default_rgba[3]
            if "wall" in model_name.lower():
                alpha = min(alpha, 0.40)
            return (vals[0], vals[1], vals[2], alpha)
    script = mat.find("script")
    if script is not None:
        name_el = script.find("name")
        if name_el is not None and name_el.text:
            rgba = GAZEBO_MATERIAL_RGBA.get(name_el.text.strip())
            if rgba is not None:
                r, g, b, a = rgba
                if "wall" in model_name.lower():
                    a = min(a, 0.35)
                return (r, g, b, a)
    return default_rgba


def parse_world_obstacles(world_file):
    """Parse primitive obstacle geometries from a Gazebo SDF .world file.

    Returns a list of dicts describing each visual/collision primitive with its
    model-level pose and local-in-model pose so dynamic /gazebo/model_states
    updates can also reposition markers live in RViz.
    """
    if not world_file or not os.path.isfile(world_file):
        return []
    try:
        tree = ET.parse(world_file)
    except Exception as exc:
        rospy.logwarn("[px4_gazebo_bridge] Failed to parse world_file %s: %s", world_file, exc)
        return []

    root = tree.getroot()
    world = root.find("world")
    if world is None:
        world = root

    skip_names = {"sun", "ground_plane", "asphalt_plane"}
    items = []
    marker_id = 0

    for model in world.findall("model"):
        m_name = model.attrib.get("name", f"model_{marker_id}")
        if m_name in skip_names or m_name.startswith("iris"):
            continue
        t_m, R_m = parse_sdf_pose(model)
        for link in model.findall("link"):
            t_l, R_l = parse_sdf_pose(link)
            geoms = link.findall("visual")
            if not geoms:
                geoms = link.findall("collision")
            for elem in geoms:
                geom = elem.find("geometry")
                if geom is None:
                    continue
                m_type = None
                scale = None
                box = geom.find("box")
                cyl = geom.find("cylinder")
                sph = geom.find("sphere")
                if box is not None:
                    size_el = box.find("size")
                    if size_el is not None and size_el.text:
                        sx, sy, sz = [float(v) for v in size_el.text.strip().split()[:3]]
                        m_type = Marker.CUBE
                        scale = (sx, sy, sz)
                elif cyl is not None:
                    rad_el = cyl.find("radius")
                    len_el = cyl.find("length")
                    if rad_el is not None and len_el is not None:
                        rad = float(rad_el.text.strip())
                        length = float(len_el.text.strip())
                        m_type = Marker.CYLINDER
                        scale = (2.0 * rad, 2.0 * rad, length)
                elif sph is not None:
                    rad_el = sph.find("radius")
                    if rad_el is not None:
                        rad = float(rad_el.text.strip())
                        m_type = Marker.SPHERE
                        scale = (2.0 * rad, 2.0 * rad, 2.0 * rad)

                if m_type is None or scale is None:
                    continue
                t_g, R_g = parse_sdf_pose(elem)
                t_local, R_local = compose_pose(t_l, R_l, t_g, R_g)
                rgba = parse_material_rgba(elem, m_name)
                items.append(
                    {
                        "id": marker_id,
                        "model_name": m_name,
                        "type": m_type,
                        "scale": scale,
                        "rgba": rgba,
                        "t_model": t_m,
                        "R_model": R_m,
                        "t_local": t_local,
                        "R_local": R_local,
                    }
                )
                marker_id += 1
    return items


class Px4GazeboBridge:
    def __init__(self):
        self.lock = threading.Lock()
        self.auto_arm_offboard = rospy.get_param("~auto_arm_offboard", True)
        self.world_frame = rospy.get_param("~world_frame", "world")
        self.body_frame = rospy.get_param("~body_frame", "base_link")
        self.lidar_offset = np.array(
            [
                rospy.get_param("~lidar_offset_x", 0.0),
                rospy.get_param("~lidar_offset_y", 0.0),
                rospy.get_param("~lidar_offset_z", 0.12),
            ],
            dtype=np.float64,
        )
        self.min_body_radius = float(rospy.get_param("~min_body_radius", 0.60))
        self.min_world_z = float(rospy.get_param("~min_world_z", 0.35))
        self.max_world_z = float(rospy.get_param("~max_world_z", 3.5))
        self.min_setpoints = int(rospy.get_param("~min_setpoints_before_offboard", 25))
        self.odom_stream_rate = float(rospy.get_param("~odom_stream_rate", 100.0))
        self.world_file = str(rospy.get_param("~world_file", ""))

        self.state = State()
        self.pose = None
        self.vel_world = np.zeros(3, dtype=np.float64)
        self.omega_body = np.zeros(3, dtype=np.float64)
        self.setpoint_count = 0
        self.pose_count = 0
        self.last_pose_count = 0
        self.last_status_time = rospy.Time.now()
        self.last_pc_pts = 0
        self.stream_rate_configured = False
        self.world_obstacles = parse_world_obstacles(self.world_file)
        self.last_model_state_pub = rospy.Time(0)

        self.tf_br = tf2_ros.TransformBroadcaster()

        self.odom_pub = rospy.Publisher("/gazebo_bridge/odom", Odometry, queue_size=10)
        self.imu_pub = rospy.Publisher("/gazebo_bridge/imu", Imu, queue_size=10)
        self.pc_pub = rospy.Publisher("/gazebo_bridge/local_pc", PointCloud2, queue_size=5)
        self.world_obs_pub = rospy.Publisher(
            "/gazebo_bridge/world_obstacles", MarkerArray, queue_size=2, latch=True
        )

        self.set_mode_srv = None
        self.arming_srv = None
        self.msg_interval_srv = None

        rospy.Subscriber("/mavros/state", State, self.state_cb, queue_size=10)
        rospy.Subscriber(
            "/mavros/local_position/pose", PoseStamped, self.pose_cb, queue_size=10, tcp_nodelay=True
        )
        rospy.Subscriber(
            "/mavros/local_position/velocity_local",
            TwistStamped,
            self.vel_cb,
            queue_size=10,
            tcp_nodelay=True,
        )
        rospy.Subscriber("/mavros/imu/data", Imu, self.imu_cb, queue_size=10, tcp_nodelay=True)
        rospy.Subscriber(
            "/mavros/setpoint_raw/attitude",
            AttitudeTarget,
            self.setpoint_cb,
            queue_size=10,
            tcp_nodelay=True,
        )
        rospy.Subscriber(
            "/gazebo/lidar/points", PointCloud, self.pc_cb, queue_size=2, tcp_nodelay=True
        )
        if ModelStates is not None and self.world_obstacles:
            rospy.Subscriber(
                "/gazebo/model_states", ModelStates, self.model_states_cb, queue_size=1
            )

        self.offboard_timer = rospy.Timer(rospy.Duration(1.0), self.offboard_timer_cb)
        self.status_timer = rospy.Timer(rospy.Duration(2.0), self.status_timer_cb)
        if self.world_obstacles:
            self.publish_world_obstacles()
            self.world_obs_timer = rospy.Timer(
                rospy.Duration(1.0), lambda _e: self.publish_world_obstacles()
            )
        rospy.loginfo(
            "[px4_gazebo_bridge] Started (auto_arm_offboard=%s, lidar_offset=%s, world_obstacles=%d)",
            self.auto_arm_offboard,
            self.lidar_offset.tolist(),
            len(self.world_obstacles),
        )

    def state_cb(self, msg):
        with self.lock:
            self.state = msg

    def vel_cb(self, msg):
        with self.lock:
            self.vel_world[0] = msg.twist.linear.x
            self.vel_world[1] = msg.twist.linear.y
            self.vel_world[2] = msg.twist.linear.z

    def imu_cb(self, msg):
        with self.lock:
            self.omega_body[0] = msg.angular_velocity.x
            self.omega_body[1] = msg.angular_velocity.y
            self.omega_body[2] = msg.angular_velocity.z
        out = msg
        out.header.frame_id = self.body_frame
        self.imu_pub.publish(out)

    def setpoint_cb(self, _msg):
        with self.lock:
            self.setpoint_count += 1

    def model_states_cb(self, msg):
        now = rospy.Time.now()
        if (now - self.last_model_state_pub).to_sec() < 0.2:
            return
        name_to_pose = dict(zip(msg.name, msg.pose))
        changed = False
        with self.lock:
            for item in self.world_obstacles:
                pose = name_to_pose.get(item["model_name"])
                if pose is None:
                    continue
                t_new = np.array(
                    [pose.position.x, pose.position.y, pose.position.z], dtype=np.float64
                )
                q = pose.orientation
                R_new = quat_to_rot_matrix(q.x, q.y, q.z, q.w)
                if (
                    np.linalg.norm(t_new - item["t_model"]) > 1e-3
                    or np.linalg.norm(R_new - item["R_model"]) > 1e-3
                ):
                    item["t_model"] = t_new
                    item["R_model"] = R_new
                    changed = True
        if changed:
            self.last_model_state_pub = now
            self.publish_world_obstacles()

    def publish_world_obstacles(self):
        if not self.world_obstacles:
            return
        arr = MarkerArray()
        stamp = rospy.Time.now()
        with self.lock:
            items = [dict(it) for it in self.world_obstacles]
        for item in items:
            t_w, R_w = compose_pose(
                item["t_model"], item["R_model"], item["t_local"], item["R_local"]
            )
            qx, qy, qz, qw = rot_matrix_to_quat(R_w)
            m = Marker()
            m.header.frame_id = self.world_frame
            m.header.stamp = stamp
            m.ns = "gazebo_world"
            m.id = item["id"]
            m.type = item["type"]
            m.action = Marker.ADD
            m.pose.position.x = float(t_w[0])
            m.pose.position.y = float(t_w[1])
            m.pose.position.z = float(t_w[2])
            m.pose.orientation.x = qx
            m.pose.orientation.y = qy
            m.pose.orientation.z = qz
            m.pose.orientation.w = qw
            m.scale.x, m.scale.y, m.scale.z = item["scale"]
            m.color.r, m.color.g, m.color.b, m.color.a = item["rgba"]
            m.lifetime = rospy.Duration(0.0)
            arr.markers.append(m)
        self.world_obs_pub.publish(arr)

    def pose_cb(self, msg):
        with self.lock:
            self.pose = msg
            self.pose_count += 1
            vel = self.vel_world.copy()
            omega = self.omega_body.copy()

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.world_frame
        odom.child_frame_id = self.body_frame
        odom.pose.pose = msg.pose
        # Explicitly place world ENU velocity in odom.twist.twist.linear for OM-IPC.
        odom.twist.twist.linear.x = vel[0]
        odom.twist.twist.linear.y = vel[1]
        odom.twist.twist.linear.z = vel[2]
        odom.twist.twist.angular.x = omega[0]
        odom.twist.twist.angular.y = omega[1]
        odom.twist.twist.angular.z = omega[2]
        self.odom_pub.publish(odom)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = self.world_frame
        tf_msg.child_frame_id = self.body_frame
        tf_msg.transform.translation.x = msg.pose.position.x
        tf_msg.transform.translation.y = msg.pose.position.y
        tf_msg.transform.translation.z = msg.pose.position.z
        tf_msg.transform.rotation = msg.pose.orientation
        self.tf_br.sendTransform(tf_msg)

    def pc_cb(self, msg):
        with self.lock:
            pose = self.pose
        if pose is None:
            return

        if not msg.points:
            empty = np.empty((0, 3), dtype=np.float64)
            self.pc_pub.publish(xyz_to_pointcloud2(empty, msg.header.stamp, self.world_frame))
            with self.lock:
                self.last_pc_pts = 0
            return

        pts = np.array([(p.x, p.y, p.z) for p in msg.points], dtype=np.float64)

        finite = np.all(np.isfinite(pts), axis=1)
        pts = pts[finite]
        if pts.shape[0] > 0:
            dist_sq = np.sum(pts * pts, axis=1)
            pts = pts[dist_sq >= (self.min_body_radius * self.min_body_radius)]

        if pts.shape[0] == 0:
            self.pc_pub.publish(xyz_to_pointcloud2(pts, msg.header.stamp, self.world_frame))
            with self.lock:
                self.last_pc_pts = 0
            return

        p_uav = np.array(
            [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z],
            dtype=np.float64,
        )
        q = pose.pose.orientation
        R = quat_to_rot_matrix(q.x, q.y, q.z, q.w)

        pts_body = pts + self.lidar_offset
        pts_world = (pts_body @ R.T) + p_uav

        z_mask = (pts_world[:, 2] > self.min_world_z) & (pts_world[:, 2] < self.max_world_z)
        pts_world = pts_world[z_mask]

        self.pc_pub.publish(xyz_to_pointcloud2(pts_world, msg.header.stamp, self.world_frame))
        with self.lock:
            self.last_pc_pts = int(pts_world.shape[0])

    def _ensure_services(self):
        if self.set_mode_srv is None:
            try:
                rospy.wait_for_service("/mavros/set_mode", timeout=0.2)
                self.set_mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)
            except (rospy.ROSException, rospy.ServiceException):
                return False
        if self.arming_srv is None:
            try:
                rospy.wait_for_service("/mavros/cmd/arming", timeout=0.2)
                self.arming_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
            except (rospy.ROSException, rospy.ServiceException):
                return False
        return True

    def _configure_mavlink_rates(self):
        """Raise PX4 LOCAL_POSITION_NED (32) and ATTITUDE_QUATERNION (31) to ~100 Hz."""
        if self.stream_rate_configured or self.odom_stream_rate <= 0.0:
            return
        if self.msg_interval_srv is None:
            try:
                rospy.wait_for_service("/mavros/set_message_interval", timeout=0.2)
                self.msg_interval_srv = rospy.ServiceProxy(
                    "/mavros/set_message_interval", MessageInterval
                )
            except (rospy.ROSException, rospy.ServiceException):
                return
        # MAVLink message IDs: 31=ATTITUDE_QUATERNION, 32=LOCAL_POSITION_NED, 105=HIGHRES_IMU
        ok_all = True
        for msg_id in (31, 32, 105):
            try:
                res = self.msg_interval_srv(message_id=msg_id, message_rate=self.odom_stream_rate)
                if not res.success:
                    ok_all = False
            except rospy.ServiceException as exc:
                rospy.logwarn("[px4_gazebo_bridge] set_message_interval(%d) failed: %s", msg_id, exc)
                ok_all = False
        if ok_all:
            self.stream_rate_configured = True
            rospy.loginfo(
                "[px4_gazebo_bridge] Configured MAVLink pose/att/imu stream rate -> %.0f Hz",
                self.odom_stream_rate,
            )

    def offboard_timer_cb(self, _event):
        with self.lock:
            connected = self.state.connected
            mode = self.state.mode
            armed = self.state.armed
            pose = self.pose
            sp_count = self.setpoint_count

        if connected and not self.stream_rate_configured:
            self._configure_mavlink_rates()

        if not self.auto_arm_offboard:
            return

        if not connected or pose is None or sp_count < self.min_setpoints:
            return

        px, py, pz = pose.pose.position.x, pose.pose.position.y, pose.pose.position.z
        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz) and abs(pz) < 5.0):
            return

        if not self._ensure_services():
            return

        if mode != "OFFBOARD":
            try:
                res = self.set_mode_srv(custom_mode="OFFBOARD")
                rospy.loginfo(
                    "[px4_gazebo_bridge] Request OFFBOARD -> mode_sent=%s", res.mode_sent
                )
            except rospy.ServiceException as exc:
                rospy.logwarn("[px4_gazebo_bridge] set_mode failed: %s", exc)
            return

        if not armed:
            try:
                res = self.arming_srv(value=True)
                rospy.loginfo("[px4_gazebo_bridge] Request ARM -> success=%s", res.success)
            except rospy.ServiceException as exc:
                rospy.logwarn("[px4_gazebo_bridge] arming failed: %s", exc)

    def status_timer_cb(self, _event):
        now = rospy.Time.now()
        with self.lock:
            mode = self.state.mode
            armed = self.state.armed
            connected = self.state.connected
            pose = self.pose
            vel = self.vel_world.copy()
            sp_count = self.setpoint_count
            pc_pts = self.last_pc_pts
            p_cnt = self.pose_count
        dt = max(1e-3, (now - self.last_status_time).to_sec())
        odom_hz = (p_cnt - self.last_pose_count) / dt
        self.last_pose_count = p_cnt
        self.last_status_time = now

        if pose is None:
            rospy.loginfo(
                "[px4_gazebo_bridge] connected=%s mode=%s armed=%s pose=WAITING setpoints=%d",
                connected,
                mode,
                armed,
                sp_count,
            )
            return

        p = pose.pose.position
        rospy.loginfo(
            "[px4_gazebo_bridge] conn=%s mode=%s armed=%s pos=(%.2f,%.2f,%.2f) vel=(%.2f,%.2f,%.2f) odom=%.0fHz sp=%d pc_pts=%d",
            connected,
            mode,
            armed,
            p.x,
            p.y,
            p.z,
            vel[0],
            vel[1],
            vel[2],
            odom_hz,
            sp_count,
            pc_pts,
        )


def main():
    rospy.init_node("px4_gazebo_bridge")
    Px4GazeboBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
