#!/usr/bin/python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def finite_pose(msg):
    p = msg.pose.position
    q = msg.pose.orientation
    return all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))


def yaw_from_quaternion(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm < 1.0e-9:
        return None
    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def unwrap_angle(previous_unwrapped, current_wrapped):
    previous_wrapped = math.atan2(math.sin(previous_unwrapped), math.cos(previous_unwrapped))
    delta = math.atan2(math.sin(current_wrapped - previous_wrapped), math.cos(current_wrapped - previous_wrapped))
    return previous_unwrapped + delta


class BaseVelocityEstimator(Node):
    def __init__(self):
        super().__init__("base_velocity_estimator")

        self.declare_parameter("input_topic", "/pfr/base_pose")
        self.declare_parameter("output_topic", "/debug/base_twist_estimated")
        self.declare_parameter("target_frame", "world")
        self.declare_parameter("low_pass_alpha", 0.25)
        self.declare_parameter("jump_threshold_m", 0.25)
        self.declare_parameter("jump_threshold_yaw_rad", 0.8)
        self.declare_parameter("timeout_s", 0.5)
        self.declare_parameter("min_dt_s", 1.0e-4)
        self.declare_parameter("max_dt_s", 0.5)

        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.target_frame = self.get_parameter("target_frame").value
        self.alpha = self.get_parameter("low_pass_alpha").value
        self.jump_threshold_m = self.get_parameter("jump_threshold_m").value
        self.jump_threshold_yaw_rad = self.get_parameter("jump_threshold_yaw_rad").value
        self.timeout_s = self.get_parameter("timeout_s").value
        self.min_dt_s = self.get_parameter("min_dt_s").value
        self.max_dt_s = self.get_parameter("max_dt_s").value
        if self.alpha < 0.0 or self.alpha > 1.0:
            raise ValueError("low_pass_alpha must be in [0, 1]")

        self.last_pose = None
        self.last_stamp = None
        self.last_yaw_unwrapped = None
        self.filtered_vx = 0.0
        self.filtered_vy = 0.0
        self.filtered_wz = 0.0
        self.last_receive_time = None

        self.publisher = self.create_publisher(TwistStamped, self.output_topic, 10)
        self.subscription = self.create_subscription(
            PoseStamped,
            self.input_topic,
            self.pose_callback,
            qos_profile_sensor_data,
        )
        self.timeout_timer = self.create_timer(0.2, self.timeout_callback)

        self.get_logger().info(
            "Estimating planar base velocity %s -> %s in frame '%s'."
            % (self.input_topic, self.output_topic, self.target_frame)
        )

    def pose_callback(self, msg):
        if not finite_pose(msg):
            self.get_logger().warn("Ignored base pose with NaN or inf.", throttle_duration_sec=1.0)
            return

        yaw = yaw_from_quaternion(msg.pose.orientation)
        if yaw is None:
            self.get_logger().warn("Ignored base pose with invalid quaternion.", throttle_duration_sec=1.0)
            return

        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            stamp = self.get_clock().now()

        if msg.header.frame_id and msg.header.frame_id != self.target_frame:
            self.get_logger().warn(
                "Base pose frame '%s' differs from expected '%s'."
                % (msg.header.frame_id, self.target_frame),
                throttle_duration_sec=2.0,
            )

        self.last_receive_time = self.get_clock().now()
        if self.last_pose is None:
            self.last_pose = msg
            self.last_stamp = stamp
            self.last_yaw_unwrapped = yaw
            return

        dt = (stamp - self.last_stamp).nanoseconds * 1.0e-9
        if dt <= self.min_dt_s:
            self.get_logger().warn("Ignored base pose with non-positive or tiny dt %.6f s." % dt, throttle_duration_sec=1.0)
            return
        if dt > self.max_dt_s:
            self.get_logger().warn("Large base pose dt %.3f s; resetting velocity estimator." % dt, throttle_duration_sec=1.0)
            self.last_pose = msg
            self.last_stamp = stamp
            self.last_yaw_unwrapped = yaw
            self.filtered_vx = 0.0
            self.filtered_vy = 0.0
            self.filtered_wz = 0.0
            return

        yaw_unwrapped = unwrap_angle(self.last_yaw_unwrapped, yaw)
        dx = msg.pose.position.x - self.last_pose.pose.position.x
        dy = msg.pose.position.y - self.last_pose.pose.position.y
        dyaw = yaw_unwrapped - self.last_yaw_unwrapped
        distance = math.sqrt(dx * dx + dy * dy)
        if distance > self.jump_threshold_m or abs(dyaw) > self.jump_threshold_yaw_rad:
            self.get_logger().warn(
                "Base velocity jump rejected: distance=%.4f m, dyaw=%.4f rad over %.4f s."
                % (distance, dyaw, dt),
                throttle_duration_sec=1.0,
            )
            self.last_pose = msg
            self.last_stamp = stamp
            self.last_yaw_unwrapped = yaw_unwrapped
            self.filtered_vx = 0.0
            self.filtered_vy = 0.0
            self.filtered_wz = 0.0
            return

        raw_vx = dx / dt
        raw_vy = dy / dt
        raw_wz = dyaw / dt
        if not all(math.isfinite(value) for value in (raw_vx, raw_vy, raw_wz)):
            self.get_logger().warn("Ignored non-finite base velocity estimate.", throttle_duration_sec=1.0)
            return

        self.filtered_vx = self.alpha * raw_vx + (1.0 - self.alpha) * self.filtered_vx
        self.filtered_vy = self.alpha * raw_vy + (1.0 - self.alpha) * self.filtered_vy
        self.filtered_wz = self.alpha * raw_wz + (1.0 - self.alpha) * self.filtered_wz

        twist = TwistStamped()
        twist.header.stamp = msg.header.stamp
        twist.header.frame_id = self.target_frame
        twist.twist.linear.x = self.filtered_vx
        twist.twist.linear.y = self.filtered_vy
        twist.twist.linear.z = 0.0
        twist.twist.angular.x = 0.0
        twist.twist.angular.y = 0.0
        twist.twist.angular.z = self.filtered_wz
        self.publisher.publish(twist)

        self.last_pose = msg
        self.last_stamp = stamp
        self.last_yaw_unwrapped = yaw_unwrapped

    def timeout_callback(self):
        if self.last_receive_time is None:
            return
        elapsed_s = (self.get_clock().now() - self.last_receive_time).nanoseconds * 1.0e-9
        if elapsed_s > self.timeout_s:
            self.get_logger().warn(
                "No base pose received for %.3f s on %s." % (elapsed_s, self.input_topic),
                throttle_duration_sec=2.0,
            )


def main():
    rclpy.init()
    node = BaseVelocityEstimator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
