#!/usr/bin/python3

import csv
import json
import math
import time
from bisect import bisect_left
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def parse_bool(value):
    return str(value).lower() in ("true", "1", "yes", "on")


def require_columns(path, rows, required):
    if not rows:
        raise RuntimeError(f"{path} is empty")
    available = set(rows[0].keys())
    missing = sorted(required - available)
    if missing:
        raise RuntimeError(
            f"{path} is missing required columns {missing}; available columns are {sorted(available)}"
        )


def load_csv(path, required):
    path = Path(path).expanduser()
    if not path.exists():
        raise RuntimeError(f"CSV does not exist: {path}")
    with path.open(newline="") as csv_file:
        rows = list(csv.DictReader(csv_file))
    require_columns(path, rows, required)
    return rows


def as_float(row, key):
    return float(row[key])


def make_pose(frame_id, stamp, x, y, yaw, z=0.0):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = float(z)
    qx, qy, qz, qw = yaw_to_quaternion(float(yaw))
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def make_color(r, g, b, a=1.0):
    color = Marker().color
    color.r = r
    color.g = g
    color.b = b
    color.a = a
    return color


def rotate2(yaw, x, y):
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (c * x - s * y, s * x + c * y)


def make_point(x, y, z):
    point = Point()
    point.x = float(x)
    point.y = float(y)
    point.z = float(z)
    return point


class IkSimulationPathPublisher(Node):
    def __init__(self):
        super().__init__("ik_simulation_path_publisher")
        self.declare_parameter("fixed_csv", "results/simulation_fixed_vs_compensation/fixed_trajectory.csv")
        self.declare_parameter(
            "compensation_csv",
            "results/simulation_fixed_vs_compensation/compensation_trajectory.csv",
        )
        self.declare_parameter("summary_json", "results/simulation_fixed_vs_compensation/comparison_summary.json")
        self.declare_parameter("ik_mode", "base_compensation")
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("base_link_name", "base_link")
        self.declare_parameter("joint1_name", "joint1_R")
        self.declare_parameter("joint2_name", "joint2_R")
        self.declare_parameter("joint3_name", "joint3_R")
        self.declare_parameter("joint_states_topic", "/sim/joint_states")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("playback_speed", 5.0)
        self.declare_parameter("loop_playback", True)
        self.declare_parameter("show_robot_model", True)
        self.declare_parameter("robot_model_type", "marker")
        self.declare_parameter("marker_line_width", 0.01)
        self.declare_parameter("robot_alpha", 0.7)
        self.declare_parameter("base_length_m", 0.34)
        self.declare_parameter("base_width_m", 0.24)
        self.declare_parameter("link1_length_m", 0.18175)
        self.declare_parameter("link2_length_m", 0.30)
        self.declare_parameter("link3_length_m", 0.30)
        self.declare_parameter("marker_height_m", 0.05)
        self.declare_parameter("joint_marker_scale", 0.04)
        self.declare_parameter("ee_marker_scale", 0.055)

        self.fixed_csv = self.get_parameter("fixed_csv").get_parameter_value().string_value
        self.compensation_csv = self.get_parameter("compensation_csv").get_parameter_value().string_value
        self.summary_json = self.get_parameter("summary_json").get_parameter_value().string_value
        self.ik_mode = self.get_parameter("ik_mode").get_parameter_value().string_value
        self.frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        self.base_link_name = self.get_parameter("base_link_name").get_parameter_value().string_value
        self.joint_names = [
            self.get_parameter("joint1_name").get_parameter_value().string_value,
            self.get_parameter("joint2_name").get_parameter_value().string_value,
            self.get_parameter("joint3_name").get_parameter_value().string_value,
        ]
        self.joint_states_topic = self.get_parameter("joint_states_topic").get_parameter_value().string_value
        self.publish_rate_hz = max(0.1, self.get_parameter("publish_rate_hz").value)
        self.playback_speed = max(0.0, self.get_parameter("playback_speed").value)
        self.loop_playback = parse_bool(self.get_parameter("loop_playback").value)
        self.show_robot_model = parse_bool(self.get_parameter("show_robot_model").value)
        self.robot_model_type = self.get_parameter("robot_model_type").get_parameter_value().string_value
        self.marker_line_width = max(0.001, self.get_parameter("marker_line_width").value)
        self.robot_alpha = max(0.0, min(1.0, self.get_parameter("robot_alpha").value))
        self.base_length_m = self.get_parameter("base_length_m").value
        self.base_width_m = self.get_parameter("base_width_m").value
        self.link1_length_m = self.get_parameter("link1_length_m").value
        self.link2_length_m = self.get_parameter("link2_length_m").value
        self.link3_length_m = self.get_parameter("link3_length_m").value
        self.marker_height_m = self.get_parameter("marker_height_m").value
        self.joint_marker_scale = self.get_parameter("joint_marker_scale").value
        self.ee_marker_scale = self.get_parameter("ee_marker_scale").value

        fixed_required = {
            "time_s",
            "ref_x",
            "ref_y",
            "ref_yaw",
            "ee_x",
            "ee_y",
            "ee_yaw",
            "base_x",
            "base_y",
            "base_yaw",
            "q1",
            "q2",
            "q3",
            "qdot1",
            "qdot2",
            "qdot3",
        }
        comp_required = {
            "time_s",
            "ref_x",
            "ref_y",
            "ref_yaw",
            "ee_x",
            "ee_y",
            "ee_yaw",
            "base_x",
            "base_y",
            "base_yaw",
            "q1",
            "q2",
            "q3",
            "qdot1",
            "qdot2",
            "qdot3",
        }
        self.fixed_rows = load_csv(self.fixed_csv, fixed_required)
        self.comp_rows = load_csv(self.compensation_csv, comp_required)
        if self.ik_mode not in ("fixed_base", "base_compensation"):
            raise RuntimeError("ik_mode must be 'fixed_base' or 'base_compensation'")
        self.selected_rows = self.fixed_rows if self.ik_mode == "fixed_base" else self.comp_rows
        self.times = [as_float(row, "time_s") for row in self.fixed_rows]
        self.duration_s = self.times[-1] - self.times[0]
        if self.duration_s <= 0.0:
            raise RuntimeError(f"{self.fixed_csv} has non-positive duration")

        static_qos = QoSProfile(depth=1)
        static_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        static_qos.reliability = ReliabilityPolicy.RELIABLE
        dynamic_qos = QoSProfile(depth=10)

        self.reference_path_pub = self.create_publisher(PathMsg, "/sim/reference_ee_path", static_qos)
        self.selected_path_pub = self.create_publisher(PathMsg, "/sim/selected_ee_path", static_qos)
        self.fixed_path_pub = self.create_publisher(PathMsg, "/sim/fixed_base_ik_ee_path", static_qos)
        self.comp_path_pub = self.create_publisher(PathMsg, "/sim/base_compensation_ik_ee_path", static_qos)
        self.base_path_pub = self.create_publisher(PathMsg, "/sim/base_path", static_qos)

        self.reference_line_pub = self.create_publisher(Marker, "/sim/reference_ee_line", static_qos)
        self.selected_line_pub = self.create_publisher(Marker, "/sim/selected_ee_line", static_qos)
        self.fixed_line_pub = self.create_publisher(Marker, "/sim/fixed_base_ik_ee_line", static_qos)
        self.comp_line_pub = self.create_publisher(Marker, "/sim/base_compensation_ik_ee_line", static_qos)
        self.base_line_pub = self.create_publisher(Marker, "/sim/base_line", static_qos)

        self.current_reference_pub = self.create_publisher(Marker, "/sim/current_reference_point", dynamic_qos)
        self.current_ee_pub = self.create_publisher(Marker, "/sim/current_ee_point", dynamic_qos)
        self.current_fixed_pub = self.create_publisher(Marker, "/sim/current_fixed_ee_point", dynamic_qos)
        self.current_comp_pub = self.create_publisher(Marker, "/sim/current_compensation_ee_point", dynamic_qos)
        self.current_base_pub = self.create_publisher(Marker, "/sim/current_base_point", dynamic_qos)
        self.selected_robot_pub = self.create_publisher(MarkerArray, "/sim/selected_robot_markers", dynamic_qos)
        self.fixed_robot_pub = self.create_publisher(MarkerArray, "/sim/fixed_robot_markers", dynamic_qos)
        self.comp_robot_pub = self.create_publisher(MarkerArray, "/sim/compensation_robot_markers", dynamic_qos)
        self.reference_markers_pub = self.create_publisher(MarkerArray, "/sim/reference_markers", dynamic_qos)
        self.trajectory_markers_pub = self.create_publisher(MarkerArray, "/sim/trajectory_markers", static_qos)
        self.joint_state_pub = self.create_publisher(JointState, self.joint_states_topic, dynamic_qos)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.reference_color = (0.1, 0.85, 0.2, 1.0)
        self.fixed_color = (0.95, 0.1, 0.08, 1.0)
        self.comp_color = (0.1, 0.35, 1.0, 1.0)
        self.base_color = (0.95, 0.8, 0.1, 1.0)

        self.start_wall_s = time.monotonic()
        self.publish_static_visuals()
        self.log_summary()

        self.static_timer = self.create_timer(1.0, self.publish_static_visuals)
        self.dynamic_timer = self.create_timer(1.0 / self.publish_rate_hz, self.publish_current_points)

        self.get_logger().info(
            "Publishing IK simulation visualization: "
            f"fixed_csv={self.fixed_csv}, compensation_csv={self.compensation_csv}, "
            f"ik_mode={self.ik_mode}, frame_id={self.frame_id}, playback_speed={self.playback_speed}, loop={self.loop_playback}, "
            f"show_robot_model={self.show_robot_model}, robot_model_type={self.robot_model_type}"
        )

    def log_summary(self):
        path = Path(self.summary_json).expanduser()
        if not path.exists():
            self.get_logger().warning(f"summary_json does not exist: {path}")
            return
        with path.open() as json_file:
            summary = json.load(json_file)
        fixed = summary.get("fixed_base_ik", {})
        comp = summary.get("base_compensation_ik", {})
        comparison = summary.get("comparison", {})
        params = summary.get("parameters", {})
        self.get_logger().info(
            "IK simulation summary: "
            f"circle_radius_m={params.get('circle_radius_m')}, "
            f"circle_duration_s={params.get('circle_duration_s')}, "
            f"fixed_rms_position_error_m={fixed.get('rms_position_error_m')}, "
            f"comp_rms_position_error_m={comp.get('rms_position_error_m')}, "
            f"fixed_max_position_error_m={fixed.get('max_position_error_m')}, "
            f"comp_max_position_error_m={comp.get('max_position_error_m')}, "
            f"rms_position_error_reduction_ratio={comparison.get('rms_position_error_reduction_ratio')}, "
            f"fixed_rms_radial_error_m={fixed.get('rms_radial_error_m')}, "
            f"comp_rms_radial_error_m={comp.get('rms_radial_error_m')}, "
            f"fixed_saturation_ratio={fixed.get('saturation_ratio')}, "
            f"comp_saturation_ratio={comp.get('saturation_ratio')}, "
            f"fixed_qdot_abs_max_rad_s={fixed.get('qdot_abs_max_rad_s')}, "
            f"comp_qdot_abs_max_rad_s={comp.get('qdot_abs_max_rad_s')}, "
            f"fixed_qdot_sample_step_max_rad_s={fixed.get('qdot_sample_step_max_rad_s')}, "
            f"comp_qdot_sample_step_max_rad_s={comp.get('qdot_sample_step_max_rad_s')}"
        )

    def publish_static_visuals(self):
        stamp = self.get_clock().now().to_msg()
        self.reference_path_pub.publish(
            self.make_path(self.fixed_rows, stamp, "ref_x", "ref_y", yaw_key=None, z=0.02)
        )
        self.selected_path_pub.publish(
            self.make_path(self.selected_rows, stamp, "ee_x", "ee_y", yaw_key="ee_yaw", z=0.05)
        )
        self.fixed_path_pub.publish(
            self.make_path(self.fixed_rows, stamp, "ee_x", "ee_y", yaw_key="ee_yaw", z=0.03)
        )
        self.comp_path_pub.publish(
            self.make_path(self.comp_rows, stamp, "ee_x", "ee_y", yaw_key="ee_yaw", z=0.04)
        )
        self.base_path_pub.publish(
            self.make_path(self.fixed_rows, stamp, "base_x", "base_y", yaw_key="base_yaw", z=0.01)
        )
        self.reference_line_pub.publish(
            self.make_line_marker("reference_ee_line", 0, self.fixed_rows, stamp, "ref_x", "ref_y", 0.02, self.reference_color)
        )
        selected_color = self.fixed_color if self.ik_mode == "fixed_base" else self.comp_color
        self.selected_line_pub.publish(
            self.make_line_marker("selected_ee_line", 0, self.selected_rows, stamp, "ee_x", "ee_y", 0.05, selected_color)
        )
        self.fixed_line_pub.publish(
            self.make_line_marker("fixed_base_ik_ee_line", 0, self.fixed_rows, stamp, "ee_x", "ee_y", 0.03, self.fixed_color)
        )
        self.comp_line_pub.publish(
            self.make_line_marker("base_compensation_ik_ee_line", 0, self.comp_rows, stamp, "ee_x", "ee_y", 0.04, self.comp_color)
        )
        self.base_line_pub.publish(
            self.make_line_marker("base_line", 0, self.fixed_rows, stamp, "base_x", "base_y", 0.01, self.base_color, width=0.01)
        )
        trajectory_markers = MarkerArray()
        trajectory_markers.markers.append(
            self.make_line_marker("trajectory_markers", 0, self.fixed_rows, stamp, "ref_x", "ref_y", 0.02, self.reference_color)
        )
        trajectory_markers.markers.append(
            self.make_line_marker("trajectory_markers", 1, self.fixed_rows, stamp, "ee_x", "ee_y", 0.03, self.fixed_color)
        )
        trajectory_markers.markers.append(
            self.make_line_marker("trajectory_markers", 2, self.comp_rows, stamp, "ee_x", "ee_y", 0.04, self.comp_color)
        )
        trajectory_markers.markers.append(
            self.make_line_marker("trajectory_markers", 3, self.fixed_rows, stamp, "base_x", "base_y", 0.01, self.base_color, width=0.01)
        )
        self.trajectory_markers_pub.publish(trajectory_markers)

    def make_path(self, rows, stamp, x_key, y_key, yaw_key=None, z=0.0):
        path = PathMsg()
        path.header.frame_id = self.frame_id
        path.header.stamp = stamp
        for row in rows:
            yaw = as_float(row, yaw_key) if yaw_key else 0.0
            path.poses.append(make_pose(self.frame_id, stamp, as_float(row, x_key), as_float(row, y_key), yaw, z))
        return path

    def make_line_marker(self, ns, marker_id, rows, stamp, x_key, y_key, z, color, width=0.006):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = stamp
        marker.ns = ns
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = width
        marker.color = make_color(*color)
        marker.pose.orientation.w = 1.0
        for row in rows:
            point = Point()
            point.x = as_float(row, x_key)
            point.y = as_float(row, y_key)
            point.z = z
            marker.points.append(point)
        return marker

    def current_index(self):
        elapsed = (time.monotonic() - self.start_wall_s) * self.playback_speed
        if self.loop_playback:
            sim_time = self.times[0] + (elapsed % self.duration_s)
        else:
            sim_time = min(self.times[-1], self.times[0] + elapsed)
        index = bisect_left(self.times, sim_time)
        if index <= 0:
            return 0
        if index >= len(self.times):
            return len(self.times) - 1
        before = self.times[index - 1]
        after = self.times[index]
        return index - 1 if abs(sim_time - before) <= abs(after - sim_time) else index

    def publish_current_points(self):
        index = self.current_index()
        stamp = self.get_clock().now().to_msg()
        fixed = self.fixed_rows[index]
        comp = self.comp_rows[min(index, len(self.comp_rows) - 1)]
        selected = fixed if self.ik_mode == "fixed_base" else comp
        selected_color = self.fixed_color if self.ik_mode == "fixed_base" else self.comp_color
        self.current_reference_pub.publish(
            self.make_sphere("current_reference_point", 0, stamp, fixed["ref_x"], fixed["ref_y"], 0.08, self.reference_color, 0.035)
        )
        self.current_ee_pub.publish(
            self.make_sphere("current_ee_point", 0, stamp, selected["ee_x"], selected["ee_y"], 0.13, selected_color, 0.04)
        )
        self.current_fixed_pub.publish(
            self.make_sphere("current_fixed_ee_point", 0, stamp, fixed["ee_x"], fixed["ee_y"], 0.10, self.fixed_color, 0.035)
        )
        self.current_comp_pub.publish(
            self.make_sphere("current_compensation_ee_point", 0, stamp, comp["ee_x"], comp["ee_y"], 0.12, self.comp_color, 0.035)
        )
        self.current_base_pub.publish(
            self.make_sphere("current_base_point", 0, stamp, fixed["base_x"], fixed["base_y"], 0.06, self.base_color, 0.025)
        )
        self.reference_markers_pub.publish(self.make_reference_marker_array(stamp, fixed, index))
        self.publish_joint_state_and_base_tf(stamp, selected)
        if self.show_robot_model and self.robot_model_type == "marker":
            self.selected_robot_pub.publish(
                self.make_robot_marker_array("selected_robot", stamp, selected, selected_color, self.robot_alpha)
            )
            self.fixed_robot_pub.publish(
                self.make_robot_marker_array("fixed_robot", stamp, fixed, self.fixed_color, self.robot_alpha)
            )
            self.comp_robot_pub.publish(
                self.make_robot_marker_array("compensation_robot", stamp, comp, self.comp_color, self.robot_alpha)
            )

    def make_sphere(self, ns, marker_id, stamp, x, y, z, color, diameter):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = stamp
        marker.ns = ns
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = float(z)
        marker.pose.orientation.w = 1.0
        marker.scale.x = diameter
        marker.scale.y = diameter
        marker.scale.z = diameter
        marker.color = make_color(*color)
        return marker

    def publish_joint_state_and_base_tf(self, stamp, row):
        joint_state = JointState()
        joint_state.header.stamp = stamp
        joint_state.name = self.joint_names + ["joint1_L", "joint2_L", "joint3_L"]
        joint_state.position = [
            as_float(row, "q1"),
            as_float(row, "q2"),
            as_float(row, "q3"),
            0.0,
            0.0,
            0.0,
        ]
        joint_state.velocity = [
            as_float(row, "qdot1"),
            as_float(row, "qdot2"),
            as_float(row, "qdot3"),
            0.0,
            0.0,
            0.0,
        ]
        self.joint_state_pub.publish(joint_state)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.frame_id
        transform.child_frame_id = self.base_link_name
        transform.transform.translation.x = as_float(row, "base_x")
        transform.transform.translation.y = as_float(row, "base_y")
        transform.transform.translation.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(as_float(row, "base_yaw"))
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)

    def make_reference_marker_array(self, stamp, row, index):
        markers = MarkerArray()
        markers.markers.append(
            self.make_sphere(
                "reference_markers", 0, stamp, row["ref_x"], row["ref_y"],
                self.marker_height_m + 0.12, self.reference_color, self.ee_marker_scale)
        )
        text = Marker()
        text.header.frame_id = self.frame_id
        text.header.stamp = stamp
        text.ns = "reference_markers"
        text.id = 1
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = as_float(row, "ref_x")
        text.pose.position.y = as_float(row, "ref_y")
        text.pose.position.z = self.marker_height_m + 0.20
        text.pose.orientation.w = 1.0
        text.scale.z = 0.045
        text.color = make_color(0.1, 0.85, 0.2, 1.0)
        text.text = f"t={self.times[index]:.1f}s  reference"
        markers.markers.append(text)
        return markers

    def robot_points(self, row):
        base_x = as_float(row, "base_x")
        base_y = as_float(row, "base_y")
        yaw = as_float(row, "base_yaw")
        q1 = as_float(row, "q1")
        q2 = as_float(row, "q2")
        q3 = as_float(row, "q3")

        points = [(base_x, base_y)]
        dx, dy = rotate2(yaw, 0.0, -self.link1_length_m)
        joint1 = (base_x + dx, base_y + dy)
        points.append(joint1)

        yaw1 = yaw - q1
        dx, dy = rotate2(yaw1, 0.0, -self.link2_length_m)
        joint2 = (joint1[0] + dx, joint1[1] + dy)
        points.append(joint2)

        yaw2 = yaw1 - q2
        dx, dy = rotate2(yaw2, 0.0, -self.link3_length_m)
        ee = (joint2[0] + dx, joint2[1] + dy)
        points.append(ee)

        heading_yaw = yaw2 - q3
        return points, heading_yaw

    def make_robot_marker_array(self, ns, stamp, row, color, alpha):
        markers = MarkerArray()
        base_x = as_float(row, "base_x")
        base_y = as_float(row, "base_y")
        base_yaw = as_float(row, "base_yaw")
        link_points, heading_yaw = self.robot_points(row)
        z = self.marker_height_m

        base = Marker()
        base.header.frame_id = self.frame_id
        base.header.stamp = stamp
        base.ns = ns
        base.id = 0
        base.type = Marker.CUBE
        base.action = Marker.ADD
        base.pose.position.x = base_x
        base.pose.position.y = base_y
        base.pose.position.z = z
        qx, qy, qz, qw = yaw_to_quaternion(base_yaw)
        base.pose.orientation.x = qx
        base.pose.orientation.y = qy
        base.pose.orientation.z = qz
        base.pose.orientation.w = qw
        base.scale.x = self.base_length_m
        base.scale.y = self.base_width_m
        base.scale.z = 0.035
        base.color = make_color(color[0], color[1], color[2], alpha * 0.45)
        markers.markers.append(base)

        arm = Marker()
        arm.header.frame_id = self.frame_id
        arm.header.stamp = stamp
        arm.ns = ns
        arm.id = 1
        arm.type = Marker.LINE_STRIP
        arm.action = Marker.ADD
        arm.scale.x = self.marker_line_width
        arm.color = make_color(color[0], color[1], color[2], alpha)
        arm.pose.orientation.w = 1.0
        for x, y in link_points:
            arm.points.append(make_point(x, y, z + 0.03))
        markers.markers.append(arm)

        for marker_id, (x, y) in enumerate(link_points[:-1], start=2):
            joint = Marker()
            joint.header.frame_id = self.frame_id
            joint.header.stamp = stamp
            joint.ns = ns
            joint.id = marker_id
            joint.type = Marker.SPHERE
            joint.action = Marker.ADD
            joint.pose.position.x = x
            joint.pose.position.y = y
            joint.pose.position.z = z + 0.035
            joint.pose.orientation.w = 1.0
            joint.scale.x = self.joint_marker_scale
            joint.scale.y = self.joint_marker_scale
            joint.scale.z = self.joint_marker_scale
            joint.color = make_color(color[0], color[1], color[2], alpha)
            markers.markers.append(joint)

        ee = Marker()
        ee.header.frame_id = self.frame_id
        ee.header.stamp = stamp
        ee.ns = ns
        ee.id = 10
        ee.type = Marker.SPHERE
        ee.action = Marker.ADD
        ee.pose.position.x = as_float(row, "ee_x")
        ee.pose.position.y = as_float(row, "ee_y")
        ee.pose.position.z = z + 0.055
        ee.pose.orientation.w = 1.0
        ee.scale.x = self.ee_marker_scale
        ee.scale.y = self.ee_marker_scale
        ee.scale.z = self.ee_marker_scale
        ee.color = make_color(color[0], color[1], color[2], min(1.0, alpha + 0.2))
        markers.markers.append(ee)

        arrow = Marker()
        arrow.header.frame_id = self.frame_id
        arrow.header.stamp = stamp
        arrow.ns = ns
        arrow.id = 11
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.orientation.w = 1.0
        arrow.scale.x = self.marker_line_width
        arrow.scale.y = self.marker_line_width * 3.0
        arrow.scale.z = self.marker_line_width * 4.0
        arrow.color = make_color(color[0], color[1], color[2], alpha)
        arrow.points.append(make_point(base_x, base_y, z + 0.08))
        hx, hy = rotate2(heading_yaw, 0.12, 0.0)
        arrow.points.append(make_point(base_x + hx, base_y + hy, z + 0.08))
        markers.markers.append(arrow)

        return markers


def main():
    rclpy.init()
    node = None
    try:
        node = IkSimulationPathPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
