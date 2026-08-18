#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "pfr_high_level_control/pfr_high_level_control.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct TimeScaling
{
  double position;
  double velocity;
};

TimeScaling quinticTimeScaling(double elapsed_s, double duration_s)
{
  if (duration_s <= 0.0) {
    return {1.0, 0.0};
  }
  const double tau = std::clamp(elapsed_s / duration_s, 0.0, 1.0);
  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;
  const double tau4 = tau3 * tau;
  const double tau5 = tau4 * tau;
  return {
    10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5,
    (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration_s};
}

TimeScaling constantVelocityTimeScaling(double elapsed_s, double duration_s)
{
  if (duration_s <= 0.0) {
    return {1.0, 0.0};
  }
  const double tau = std::clamp(elapsed_s / duration_s, 0.0, 1.0);
  const double velocity = (tau > 0.0 && tau < 1.0) ? 1.0 / duration_s : 0.0;
  return {tau, velocity};
}

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double quaternionYaw(const geometry_msgs::msg::Quaternion & quaternion_msg)
{
  const double x = quaternion_msg.x;
  const double y = quaternion_msg.y;
  const double z = quaternion_msg.z;
  const double w = quaternion_msg.w;
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (norm < 1.0e-9) {
    return 0.0;
  }
  const double xn = x / norm;
  const double yn = y / norm;
  const double zn = z / norm;
  const double wn = w / norm;
  return std::atan2(
    2.0 * (wn * zn + xn * yn),
    1.0 - 2.0 * (yn * yn + zn * zn));
}

}

PfrHighLevelControl::PfrHighLevelControl()
: Node("pfr_high_level_control")
{
  std::cout << "PfrHighLevelControl class is established." << std::endl;

  // pub
  ee_vel_command_pub_ =
    this->create_publisher<std_msgs::msg::Float64MultiArray>("/low_level/ee_vel_cmd", 10);
  right_ee_pose_ref_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/high_level/right/ee_pose_ref", 10);
  right_ee_twist_ref_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    "/high_level/right/ee_twist_ref", 10);
  left_ee_pose_ref_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/high_level/left/ee_pose_ref", 10);
  left_ee_twist_ref_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    "/high_level/left/ee_twist_ref", 10);
  circle_start_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/debug/circle_start_pose", 10);
  circle_center_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/debug/circle_center_pose", 10);
  circle_phase_pub_ = this->create_publisher<std_msgs::msg::Float64>(
    "/debug/circle_phase", 10);
  ee_reference_jump_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
    "/debug/ee_reference_jump", 10);

  circle_radius_m_ = this->declare_parameter<double>("circle_radius_m", 0.1);
  circle_duration_s_ = this->declare_parameter<double>("circle_duration_s", 20.0);
  const double trajectory_duration_s =
    this->declare_parameter<double>("trajectory_duration_s", -1.0);
  if (trajectory_duration_s > 0.0) {
    circle_duration_s_ = trajectory_duration_s;
  }
  circle_revolutions_ = this->declare_parameter<double>("circle_revolutions", 1.0);
  trajectory_time_scaling_type_ =
    this->declare_parameter<std::string>("trajectory_time_scaling_type", "quintic");
  trajectory_publish_rate_hz_ =
    this->declare_parameter<double>("trajectory_publish_rate_hz", 20.0);
  const auto base_pose_topic =
    this->declare_parameter<std::string>("base_pose_topic", "/vrpn_mocap/PFR_Arm/pose");

  if (circle_radius_m_ <= 0.0) {
    RCLCPP_WARN(this->get_logger(), "circle_radius_m must be positive; using 0.1 m.");
    circle_radius_m_ = 0.1;
  }
  if (circle_duration_s_ <= 0.0) {
    RCLCPP_WARN(this->get_logger(), "circle_duration_s must be positive; using 20 s.");
    circle_duration_s_ = 20.0;
  }
  if (circle_revolutions_ <= 0.0) {
    RCLCPP_WARN(this->get_logger(), "circle_revolutions must be positive; using 1.");
    circle_revolutions_ = 1.0;
  }
  if (trajectory_time_scaling_type_ != "quintic" &&
    trajectory_time_scaling_type_ != "constant_velocity")
  {
    RCLCPP_WARN(
      this->get_logger(),
      "trajectory_time_scaling_type must be 'quintic' or 'constant_velocity'; using 'quintic'.");
    trajectory_time_scaling_type_ = "quintic";
  }
  if (trajectory_publish_rate_hz_ <= 0.0) {
    RCLCPP_WARN(
      this->get_logger(), "trajectory_publish_rate_hz must be positive; using 20 Hz.");
    trajectory_publish_rate_hz_ = 20.0;
  }

  // sub
  ee_vel_command_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/ee_vel_cmd", 10, std::bind(&PfrHighLevelControl::eeVelCommandCallback, this, std::placeholders::_1));
  circle_trajectory_command_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
    "/circle_trajectory_cmd", 10,
    std::bind(
      &PfrHighLevelControl::circleTrajectoryCommandCallback, this,
      std::placeholders::_1));
  right_ee_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/current_ee_pose_R", 10,
    std::bind(&PfrHighLevelControl::rightEePoseCallback, this, std::placeholders::_1));
  left_ee_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/current_ee_pose_L", 10,
    std::bind(&PfrHighLevelControl::leftEePoseCallback, this, std::placeholders::_1));
  right_joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/pfr_state_estimator/right/current_joint_states", 10,
    std::bind(
      &PfrHighLevelControl::rightJointStateCallback, this,
      std::placeholders::_1));
  left_joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/pfr_state_estimator/left/current_joint_states", 10,
    std::bind(
      &PfrHighLevelControl::leftJointStateCallback, this,
      std::placeholders::_1));

  base_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    base_pose_topic, rclcpp::SensorDataQoS(),
    std::bind(&PfrHighLevelControl::basePoseCallback, this, std::placeholders::_1));

  // timer
  const auto timer_period = std::chrono::duration<double>(1.0 / trajectory_publish_rate_hz_);
  trajectory_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
    std::bind(&PfrHighLevelControl::trajectoryTimerCallback, this));

  parameters_callback_handle_ = this->add_on_set_parameters_callback(
    std::bind(&PfrHighLevelControl::parametersCallback, this, std::placeholders::_1));

}

void PfrHighLevelControl::eeVelCommandCallback(const std_msgs::msg::Float64MultiArray & ee_vel_cmd)
{
  ee_vel_cmd_ = ee_vel_cmd;
  eeVelCommandPublisher();
}

void PfrHighLevelControl::circleTrajectoryCommandCallback(
  const std_msgs::msg::UInt8 & circle_cmd)
{
  if (circle_cmd.data == kStopCircleCommand) {
    stopCircleTrajectory(right_circle_state_, "right");
    stopCircleTrajectory(left_circle_state_, "left");
    return;
  }

  if (circle_cmd.data != kRightArmCircleCommand &&
    circle_cmd.data != kLeftArmCircleCommand)
  {
    RCLCPP_WARN(
      this->get_logger(), "Unknown circle trajectory arm command: %u", circle_cmd.data);
    return;
  }

  if (circle_cmd.data == kRightArmCircleCommand) {
    startCircleTrajectory(
      right_circle_state_, right_ee_pose_ref_pub_, right_ee_twist_ref_pub_, "right");
  } else {
    startCircleTrajectory(
      left_circle_state_, left_ee_pose_ref_pub_, left_ee_twist_ref_pub_, "left");
  }
}

void PfrHighLevelControl::rightEePoseCallback(
  const geometry_msgs::msg::PoseStamped & pose)
{
  right_circle_state_.current_pose = pose;
  right_circle_state_.current_pose_received = true;
}

void PfrHighLevelControl::leftEePoseCallback(
  const geometry_msgs::msg::PoseStamped & pose)
{
  left_circle_state_.current_pose = pose;
  left_circle_state_.current_pose_received = true;
}

void PfrHighLevelControl::basePoseCallback(
  const geometry_msgs::msg::PoseStamped & pose)
{
  base_pose_ = pose;
  if (!base_pose_received_) {
    RCLCPP_INFO(
      this->get_logger(), "Received OptiTrack base pose on frame '%s'.",
      pose.header.frame_id.c_str());
    base_pose_received_ = true;
  }
}

void PfrHighLevelControl::rightJointStateCallback(
  const sensor_msgs::msg::JointState & joint_state)
{
  right_current_joint_state_ = joint_state;
  if (!right_joint_state_received_) {
    RCLCPP_INFO(
      this->get_logger(), "Received right-arm joint state from State Estimator.");
    right_joint_state_received_ = true;
  }
}

void PfrHighLevelControl::leftJointStateCallback(
  const sensor_msgs::msg::JointState & joint_state)
{
  left_current_joint_state_ = joint_state;
  if (!left_joint_state_received_) {
    RCLCPP_INFO(
      this->get_logger(), "Received left-arm joint state from State Estimator.");
    left_joint_state_received_ = true;
  }
}

void PfrHighLevelControl::startCircleTrajectory(
  CircleTrajectoryState & state,
  const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & pose_pub,
  const rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr & twist_pub,
  const char * arm_name)
{
  if (!state.current_pose_received) {
    RCLCPP_WARN(
      this->get_logger(),
      "%s-hand circle trajectory was not started: current end-effector pose is unavailable.",
      arm_name);
    return;
  }

  if (state.current_pose.header.frame_id != "world") {
    RCLCPP_WARN(
      this->get_logger(),
      "%s-hand circle trajectory was not started: current end-effector pose frame '%s' "
      "is not 'world'.",
      arm_name, state.current_pose.header.frame_id.c_str());
    return;
  }

  state.start_pose = state.current_pose;
  state.start_pose.header.frame_id = "world";
  state.start_time = this->now();
  state.start_pose.header.stamp = state.start_time;
  state.phase = TrajectoryPhase::kCircle;

  geometry_msgs::msg::PoseStamped initial_pose_ref = state.start_pose;
  geometry_msgs::msg::TwistStamped initial_twist_ref;
  initial_twist_ref.header = initial_pose_ref.header;

  geometry_msgs::msg::PoseStamped circle_center = state.start_pose;
  circle_center.header.stamp = state.start_time;
  circle_center.pose.position.x = state.start_pose.pose.position.x - circle_radius_m_;
  circle_center.pose.position.y = state.start_pose.pose.position.y;

  std_msgs::msg::Float64 phase_msg;
  phase_msg.data = 0.0;

  std_msgs::msg::Float64MultiArray reference_jump;
  reference_jump.layout.dim.resize(1);
  reference_jump.layout.dim[0].label = "position_jump_m,yaw_jump_rad";
  reference_jump.layout.dim[0].size = 2;
  reference_jump.layout.dim[0].stride = 2;
  reference_jump.data = {0.0, 0.0};

  pose_pub->publish(initial_pose_ref);
  twist_pub->publish(initial_twist_ref);
  circle_start_pose_pub_->publish(state.start_pose);
  circle_center_pose_pub_->publish(circle_center);
  circle_phase_pub_->publish(phase_msg);
  ee_reference_jump_pub_->publish(reference_jump);

  RCLCPP_INFO(
    this->get_logger(),
    "%s-hand world-fixed circle trajectory started at current EE pose: "
    "(%.4f, %.4f, %.4f), yaw %.4f rad, radius %.3f m, duration %.1f s, scaling '%s'.",
    arm_name,
    state.start_pose.pose.position.x,
    state.start_pose.pose.position.y,
    state.start_pose.pose.position.z,
    quaternionYaw(state.start_pose.pose.orientation),
    circle_radius_m_, circle_duration_s_, trajectory_time_scaling_type_.c_str());
}

void PfrHighLevelControl::stopCircleTrajectory(
  CircleTrajectoryState & state, const char * arm_name)
{
  if (state.phase == TrajectoryPhase::kIdle) {
    return;
  }
  state.phase = TrajectoryPhase::kIdle;
  RCLCPP_INFO(this->get_logger(), "%s-hand circle trajectory stopped; holding last reference.", arm_name);
}

void PfrHighLevelControl::trajectoryTimerCallback()
{
  publishTrajectoryReference(
    right_circle_state_, right_ee_pose_ref_pub_, right_ee_twist_ref_pub_, "right");
  publishTrajectoryReference(
    left_circle_state_, left_ee_pose_ref_pub_, left_ee_twist_ref_pub_, "left");
}

rcl_interfaces::msg::SetParametersResult PfrHighLevelControl::parametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  double next_circle_radius_m = circle_radius_m_;
  double next_circle_duration_s = circle_duration_s_;
  std::string next_scaling_type = trajectory_time_scaling_type_;

  for (const auto & parameter : parameters) {
    if (parameter.get_name() == "circle_radius_m") {
      next_circle_radius_m = parameter.as_double();
    } else if (
      parameter.get_name() == "circle_duration_s" ||
      parameter.get_name() == "trajectory_duration_s")
    {
      next_circle_duration_s = parameter.as_double();
    } else if (parameter.get_name() == "trajectory_time_scaling_type") {
      next_scaling_type = parameter.as_string();
    }
  }

  if (next_circle_radius_m <= 0.0) {
    result.successful = false;
    result.reason = "circle_radius_m must be positive";
    return result;
  }
  if (next_circle_duration_s <= 0.0) {
    result.successful = false;
    result.reason = "circle_duration_s/trajectory_duration_s must be positive";
    return result;
  }
  if (next_scaling_type != "quintic" && next_scaling_type != "constant_velocity") {
    result.successful = false;
    result.reason = "trajectory_time_scaling_type must be 'quintic' or 'constant_velocity'";
    return result;
  }

  circle_radius_m_ = next_circle_radius_m;
  circle_duration_s_ = next_circle_duration_s;
  trajectory_time_scaling_type_ = next_scaling_type;
  return result;
}

void PfrHighLevelControl::publishTrajectoryReference(
  CircleTrajectoryState & state,
  const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & pose_pub,
  const rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr & twist_pub,
  const char * arm_name)
{
  if (state.phase == TrajectoryPhase::kIdle) {
    return;
  }

  const rclcpp::Time stamp = this->now();
  const double elapsed_s = (stamp - state.start_time).seconds();

  geometry_msgs::msg::PoseStamped pose_ref;
  pose_ref.header.stamp = stamp;
  pose_ref.header.frame_id = "world";
  geometry_msgs::msg::TwistStamped twist_ref;
  twist_ref.header = pose_ref.header;

  const TimeScaling scaling =
    trajectory_time_scaling_type_ == "constant_velocity" ?
    constantVelocityTimeScaling(elapsed_s, circle_duration_s_) :
    quinticTimeScaling(elapsed_s, circle_duration_s_);
  const double total_angle = 2.0 * kPi * circle_revolutions_;
  const double phase = total_angle * scaling.position;
  const double phase_rate = total_angle * scaling.velocity;

  pose_ref.pose.position.x =
    state.start_pose.pose.position.x + circle_radius_m_ * (std::cos(phase) - 1.0);
  pose_ref.pose.position.y =
    state.start_pose.pose.position.y + circle_radius_m_ * std::sin(phase);
  pose_ref.pose.position.z = state.start_pose.pose.position.z;
  pose_ref.pose.orientation = state.start_pose.pose.orientation;
  twist_ref.twist.linear.x = -circle_radius_m_ * std::sin(phase) * phase_rate;
  twist_ref.twist.linear.y = circle_radius_m_ * std::cos(phase) * phase_rate;
  twist_ref.twist.angular.z = 0.0;

  if (elapsed_s >= circle_duration_s_) {
    pose_ref.pose.position = state.start_pose.pose.position;
    pose_ref.pose.orientation = state.start_pose.pose.orientation;
    twist_ref.twist.linear.x = 0.0;
    twist_ref.twist.linear.y = 0.0;
    twist_ref.twist.angular.z = 0.0;
    state.phase = TrajectoryPhase::kIdle;
    RCLCPP_INFO(this->get_logger(), "%s-hand circle trajectory completed.", arm_name);
  }

  pose_pub->publish(pose_ref);
  twist_pub->publish(twist_ref);

  std_msgs::msg::Float64 phase_msg;
  phase_msg.data = phase;
  circle_phase_pub_->publish(phase_msg);

  if (elapsed_s <= (1.0 / trajectory_publish_rate_hz_) + 1.0e-6) {
    const double position_jump = std::hypot(
      pose_ref.pose.position.x - state.start_pose.pose.position.x,
      pose_ref.pose.position.y - state.start_pose.pose.position.y);
    const double yaw_jump = std::abs(wrapAngle(
      quaternionYaw(pose_ref.pose.orientation) - quaternionYaw(state.start_pose.pose.orientation)));
    std_msgs::msg::Float64MultiArray reference_jump;
    reference_jump.layout.dim.resize(1);
    reference_jump.layout.dim[0].label = "position_jump_m,yaw_jump_rad";
    reference_jump.layout.dim[0].size = 2;
    reference_jump.layout.dim[0].stride = 2;
    reference_jump.data = {position_jump, yaw_jump};
    ee_reference_jump_pub_->publish(reference_jump);
  }
}

void PfrHighLevelControl::eeVelCommandPublisher()
{
  // Forward the manual Cartesian velocity command to the low-level controller.
  ee_vel_command_pub_->publish(ee_vel_cmd_);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PfrHighLevelControl>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();

  return 0;
}
