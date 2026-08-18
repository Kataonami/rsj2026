#!/usr/bin/python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def is_finite(values):
    return all(math.isfinite(value) for value in values)


def normalize_quaternion(q):
    norm = math.sqrt(sum(value * value for value in q))
    if not math.isfinite(norm) or norm < 1.0e-9:
        return None
    return tuple(value / norm for value in q)


def quaternion_from_rpy(roll, pitch, yaw):
    cr = math.cos(0.5 * roll)
    sr = math.sin(0.5 * roll)
    cp = math.cos(0.5 * pitch)
    sp = math.sin(0.5 * pitch)
    cy = math.cos(0.5 * yaw)
    sy = math.sin(0.5 * yaw)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def multiply_quaternions(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return normalize_quaternion((
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ))


def rotate_vector(q, v):
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def yaw_from_quaternion(q):
    x, y, z, w = q
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


class MocapYupToWorldPlanar(Node):
    def __init__(self):
        super().__init__("mocap_yup_to_world_planar")

        self.declare_parameter("input_topic", "/vrpn_mocap/PFR_Arm/pose")
        self.declare_parameter("output_topic", "/pfr/base_pose")
        self.declare_parameter("target_frame", "world")
        self.declare_parameter("use_planar_projection", True)
        self.declare_parameter("transform_mode", "y_up_to_z_up")
        self.declare_parameter("transform_roll", math.pi / 2.0)
        self.declare_parameter("transform_pitch", 0.0)
        self.declare_parameter("transform_yaw", 0.0)
        self.declare_parameter("jump_threshold_m", 0.25)
        self.declare_parameter("jump_threshold_yaw_rad", 0.8)
        self.declare_parameter("timeout_s", 0.5)
        self.declare_parameter("quaternion_norm_min", 0.5)
        self.declare_parameter("quaternion_norm_max", 1.5)
        self.declare_parameter("input_qos", "sensor_data")
        self.declare_parameter("log_first_messages", 5)

        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.target_frame = self.get_parameter("target_frame").value
        self.use_planar_projection = self.get_parameter("use_planar_projection").value
        self.jump_threshold_m = self.get_parameter("jump_threshold_m").value
        self.jump_threshold_yaw_rad = self.get_parameter("jump_threshold_yaw_rad").value
        self.timeout_s = self.get_parameter("timeout_s").value
        self.quaternion_norm_min = self.get_parameter("quaternion_norm_min").value
        self.quaternion_norm_max = self.get_parameter("quaternion_norm_max").value
        self.input_qos = self.get_parameter("input_qos").value
        self.log_first_messages = self.get_parameter("log_first_messages").value

        mode = self.get_parameter("transform_mode").value
        if mode == "y_up_to_z_up":
            self.transform_q = normalize_quaternion(quaternion_from_rpy(math.pi / 2.0, 0.0, 0.0))
            self.transform_description = "y_up_to_z_up: x'=x, y'=-z, z'=y"
        elif mode == "rpy":
            roll = self.get_parameter("transform_roll").value
            pitch = self.get_parameter("transform_pitch").value
            yaw = self.get_parameter("transform_yaw").value
            self.transform_q = normalize_quaternion(quaternion_from_rpy(roll, pitch, yaw))
            self.transform_description = (
                "rpy: roll=%.6f, pitch=%.6f, yaw=%.6f rad" % (roll, pitch, yaw)
            )
        else:
            raise ValueError("transform_mode must be 'y_up_to_z_up' or 'rpy'")

        self.last_pose = None
        self.last_receive_time = None
        self.start_time = self.get_clock().now()
        self.received_count = 0
        self.published_count = 0
        self.publisher = self.create_publisher(PoseStamped, self.output_topic, 10)
        subscription_qos = self.make_subscription_qos(self.input_qos)
        self.subscription = self.create_subscription(
            PoseStamped,
            self.input_topic,
            self.pose_callback,
            subscription_qos,
        )
        self.timeout_timer = self.create_timer(0.2, self.timeout_callback)

        self.get_logger().info(
            "Converting mocap pose %s -> %s, target_frame='%s', planar=%s, input_qos=%s, %s."
            % (
                self.input_topic,
                self.output_topic,
                self.target_frame,
                self.use_planar_projection,
                self.input_qos,
                self.transform_description,
            )
        )

    def make_subscription_qos(self, qos_name):
        if qos_name == "reliable":
            return QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
        if qos_name == "best_effort":
            return QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
        if qos_name != "sensor_data":
            self.get_logger().warn(
                "Unknown input_qos '%s'; using sensor_data compatible best_effort." % qos_name
            )
        return QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

    def pose_callback(self, msg):
        self.received_count += 1
        if self.received_count <= self.log_first_messages:
            self.get_logger().info(
                "Received mocap pose #%d: frame_id='%s', stamp=%d.%09d."
                % (
                    self.received_count,
                    msg.header.frame_id,
                    msg.header.stamp.sec,
                    msg.header.stamp.nanosec,
                )
            )
        p = msg.pose.position
        o = msg.pose.orientation
        raw_values = (p.x, p.y, p.z, o.x, o.y, o.z, o.w)
        if not is_finite(raw_values):
            self.get_logger().warn("Ignored mocap pose with NaN or inf.", throttle_duration_sec=1.0)
            return

        raw_q_norm = math.sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w)
        if raw_q_norm < self.quaternion_norm_min or raw_q_norm > self.quaternion_norm_max:
            self.get_logger().warn(
                "Ignored mocap pose with abnormal quaternion norm %.6f." % raw_q_norm,
                throttle_duration_sec=1.0,
            )
            return

        input_q = normalize_quaternion((o.x, o.y, o.z, o.w))
        if input_q is None:
            self.get_logger().warn("Ignored mocap pose with invalid quaternion.", throttle_duration_sec=1.0)
            return

        world_position = rotate_vector(self.transform_q, (p.x, p.y, p.z))
        world_q = multiply_quaternions(self.transform_q, input_q)
        if world_q is None:
            self.get_logger().warn("Ignored mocap pose after invalid transform.", throttle_duration_sec=1.0)
            return

        yaw = yaw_from_quaternion(world_q)
        output = PoseStamped()
        output.header.stamp = msg.header.stamp
        output.header.frame_id = self.target_frame
        output.pose.position.x = world_position[0]
        output.pose.position.y = world_position[1]
        output.pose.position.z = world_position[2]

        if self.use_planar_projection:
            output.pose.position.z = 0.0
            world_q = quaternion_from_yaw(yaw)
        normalized_output_q = normalize_quaternion(world_q)
        if normalized_output_q is None:
            self.get_logger().warn("Ignored mocap pose with invalid output quaternion.", throttle_duration_sec=1.0)
            return

        output.pose.orientation.x = normalized_output_q[0]
        output.pose.orientation.y = normalized_output_q[1]
        output.pose.orientation.z = normalized_output_q[2]
        output.pose.orientation.w = normalized_output_q[3]

        if self.last_pose is not None:
            dx = output.pose.position.x - self.last_pose.pose.position.x
            dy = output.pose.position.y - self.last_pose.pose.position.y
            dz = output.pose.position.z - self.last_pose.pose.position.z
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)
            last_q = (
                self.last_pose.pose.orientation.x,
                self.last_pose.pose.orientation.y,
                self.last_pose.pose.orientation.z,
                self.last_pose.pose.orientation.w,
            )
            dyaw = math.atan2(math.sin(yaw - yaw_from_quaternion(last_q)), math.cos(yaw - yaw_from_quaternion(last_q)))
            if distance > self.jump_threshold_m or abs(dyaw) > self.jump_threshold_yaw_rad:
                self.get_logger().warn(
                    "Base pose jump detected: distance=%.4f m, dyaw=%.4f rad."
                    % (distance, dyaw),
                    throttle_duration_sec=1.0,
                )

        self.last_pose = output
        self.last_receive_time = self.get_clock().now()
        self.publisher.publish(output)
        self.published_count += 1
        if self.published_count <= self.log_first_messages:
            self.get_logger().info(
                "Published base pose #%d: frame_id='%s', xyz=(%.4f, %.4f, %.4f), yaw=%.4f."
                % (
                    self.published_count,
                    output.header.frame_id,
                    output.pose.position.x,
                    output.pose.position.y,
                    output.pose.position.z,
                    yaw,
                )
            )

    def timeout_callback(self):
        if self.last_receive_time is None:
            elapsed_since_start_s = (self.get_clock().now() - self.start_time).nanoseconds * 1.0e-9
            if elapsed_since_start_s > self.timeout_s:
                self.get_logger().warn(
                    "No mocap pose has been received yet on %s. Check topic name, bag playback, and QoS."
                    % self.input_topic,
                    throttle_duration_sec=2.0,
                )
            return
        elapsed_s = (self.get_clock().now() - self.last_receive_time).nanoseconds * 1.0e-9
        if elapsed_s > self.timeout_s:
            self.get_logger().warn(
                "No mocap pose received for %.3f s on %s." % (elapsed_s, self.input_topic),
                throttle_duration_sec=2.0,
            )


def main():
    rclpy.init()
    node = MocapYupToWorldPlanar()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
