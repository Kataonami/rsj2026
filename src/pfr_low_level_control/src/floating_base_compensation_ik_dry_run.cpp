#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/config.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace
{
constexpr std::array<const char *, 3> kInputJointNames = {
  "joint1_R", "joint2_R", "joint3_R"};
constexpr std::array<const char *, 3> kModelJointNames = {
  "joint1_R", "joint2_R", "joint3_R"};
constexpr std::size_t kPlanarTaskDof = 3;
constexpr std::size_t kRightArmDof = 3;

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double quaternionYaw(const geometry_msgs::msg::Quaternion & quaternion_msg)
{
  Eigen::Quaterniond quaternion(
    quaternion_msg.w, quaternion_msg.x,
    quaternion_msg.y, quaternion_msg.z);
  if (quaternion.norm() < 1.0e-9) {
    return 0.0;
  }
  quaternion.normalize();
  const Eigen::Matrix3d rotation = quaternion.toRotationMatrix();
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

void setFloatingBaseConfiguration(
  const geometry_msgs::msg::Pose & base_pose,
  Eigen::VectorXd & q,
  Eigen::Index base_q_index)
{
  q[base_q_index + 0] = base_pose.position.x;
  q[base_q_index + 1] = base_pose.position.y;
  q[base_q_index + 2] = base_pose.position.z;

  Eigen::Quaterniond quaternion(
    base_pose.orientation.w, base_pose.orientation.x,
    base_pose.orientation.y, base_pose.orientation.z);
  if (quaternion.norm() < 1.0e-9) {
    quaternion.setIdentity();
  } else {
    quaternion.normalize();
  }
  q[base_q_index + 3] = quaternion.x();
  q[base_q_index + 4] = quaternion.y();
  q[base_q_index + 5] = quaternion.z();
  q[base_q_index + 6] = quaternion.w();
}

std_msgs::msg::Float64MultiArray makeArray3(
  const Eigen::Matrix<double, 3, 1> & values,
  const std::array<const char *, 3> & labels)
{
  std_msgs::msg::Float64MultiArray message;
  message.layout.dim.resize(1);
  message.layout.dim[0].label = std::string(labels[0]) + "," + labels[1] + "," + labels[2];
  message.layout.dim[0].size = 3;
  message.layout.dim[0].stride = 3;
  message.data = {values[0], values[1], values[2]};
  return message;
}
}  // namespace

class FloatingBaseCompensationIkDryRun : public rclcpp::Node
{
public:
  FloatingBaseCompensationIkDryRun()
  : Node("floating_base_compensation_ik_dry_run")
  {
    const auto default_urdf_path =
      ament_index_cpp::get_package_share_directory("PFR_Arm2") + "/PFR_Arm2.urdf";
    const auto urdf_path =
      this->declare_parameter<std::string>("urdf_path", default_urdf_path);
    const auto ee_frame =
      this->declare_parameter<std::string>("right_ee_frame", "joint3_R");
    const auto base_joint =
      this->declare_parameter<std::string>("base_joint", "world_to_base");
    base_frame_id_ = this->declare_parameter<std::string>("base_frame_id", "world");
    base_pose_topic_ = this->declare_parameter<std::string>("base_pose_topic", "/pfr/base_pose");
    base_twist_topic_ =
      this->declare_parameter<std::string>("base_twist_topic", "/debug/base_twist_estimated");
    current_ee_pose_topic_ =
      this->declare_parameter<std::string>("current_ee_pose_topic", "/current_ee_pose_R");
    pose_ref_topic_ =
      this->declare_parameter<std::string>("pose_ref_topic", "/high_level/right/ee_pose_ref");
    twist_ref_topic_ =
      this->declare_parameter<std::string>("twist_ref_topic", "/high_level/right/ee_twist_ref");
    joint_state_topic_ = this->declare_parameter<std::string>(
      "joint_state_topic", "/pfr_state_estimator/right/current_joint_states");
    emergency_stop_topic_ =
      this->declare_parameter<std::string>("emergency_stop_topic", "/emergency_stop");
    enable_command_output_ = this->declare_parameter<bool>("enable_command_output", false);
    ik_mode_ = this->declare_parameter<std::string>("ik_mode", "fixed_base");
    zero_command_on_shutdown_ = this->declare_parameter<bool>("zero_command_on_shutdown", true);
    task_space_gain_ = this->declare_parameter<double>("task_space_gain", 2.0);
    position_gain_x_ = this->declare_parameter<double>("position_gain_x", task_space_gain_);
    position_gain_y_ = this->declare_parameter<double>("position_gain_y", task_space_gain_);
    use_yaw_control_ = this->declare_parameter<bool>("use_yaw_control", true);
    yaw_gain_ = this->declare_parameter<double>("yaw_gain", 1.0);
    damping_ = this->declare_parameter<double>("damping", 0.05);
    max_joint_velocity_ = this->declare_parameter<double>("max_joint_velocity_rad_s", 0.5);
    input_timeout_s_ = this->declare_parameter<double>("input_timeout_s", 0.5);
    compute_rate_hz_ = this->declare_parameter<double>("compute_rate_hz", 50.0);

    if (ik_mode_ != "fixed_base" && ik_mode_ != "base_compensation") {
      throw std::invalid_argument("ik_mode must be 'fixed_base' or 'base_compensation'.");
    }
    if (task_space_gain_ <= 0.0 || position_gain_x_ <= 0.0 || position_gain_y_ <= 0.0 ||
      yaw_gain_ < 0.0 || damping_ <= 0.0 ||
      max_joint_velocity_ <= 0.0 || input_timeout_s_ <= 0.0 || compute_rate_hz_ <= 0.0)
    {
      throw std::invalid_argument("Dry-run IK parameters must be positive.");
    }

    pinocchio::urdf::buildModel(urdf_path, model_);
    data_ = std::make_unique<pinocchio::Data>(model_);
    q_ = pinocchio::neutral(model_);

    if (!model_.existJointName(base_joint)) {
      throw std::runtime_error("Floating base joint not found: " + base_joint);
    }
    const auto base_joint_id = model_.getJointId(base_joint);
    const auto & base_joint_model = model_.joints[base_joint_id];
    if (base_joint_model.nq() < 7 || base_joint_model.nv() < 6) {
      throw std::runtime_error("Expected a floating base joint with nq>=7 and nv>=6: " + base_joint);
    }
    base_q_index_ = base_joint_model.idx_q();
    base_vx_index_ = base_joint_model.idx_v() + 0;
    base_vy_index_ = base_joint_model.idx_v() + 1;
    base_wz_index_ = base_joint_model.idx_v() + 5;

    for (std::size_t index = 0; index < kModelJointNames.size(); ++index) {
      const std::string joint_name = kModelJointNames[index];
      if (!model_.existJointName(joint_name)) {
        throw std::runtime_error("URDF joint not found: " + joint_name);
      }
      const auto joint_id = model_.getJointId(joint_name);
      const auto & joint_model = model_.joints[joint_id];
      if (joint_model.nq() != 1 || joint_model.nv() != 1) {
        throw std::runtime_error("Expected one-DoF URDF joint: " + joint_name);
      }
      q_indices_[index] = joint_model.idx_q();
      v_indices_[index] = joint_model.idx_v();
    }

    if (!model_.existBodyName(ee_frame)) {
      throw std::runtime_error("Right end-effector frame not found: " + ee_frame);
    }
    ee_frame_id_ = model_.getBodyId(ee_frame);

    qdot_fixed_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/debug/qdot_fixed_base_ik", 10);
    qdot_comp_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/debug/qdot_base_compensation_ik", 10);
    ee_tracking_error_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/debug/ee_tracking_error_2d", 10);
    ee_velocity_base_component_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/debug/ee_velocity_base_component", 10);
    ee_velocity_arm_component_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/debug/ee_velocity_arm_component", 10);
    ee_velocity_arm_component_fixed_pub_ =
      this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/debug/ee_velocity_arm_component_fixed", 10);
    ee_velocity_command_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/debug/ee_velocity_command_2d", 10);
    if (enable_command_output_) {
      joint_velocity_command_pub_ =
        this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/dxl_velocity_controller/commands", 10);
    }

    base_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      base_pose_topic_, rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        base_pose_ = *msg;
        setFloatingBaseConfiguration(msg->pose, q_, base_q_index_);
        last_base_pose_time_ = this->now();
        base_pose_received_ = true;
        base_pose_frame_valid_ = frameIsValid(*msg, "base pose");
      });
    base_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      base_twist_topic_, 10,
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        base_twist_ = *msg;
        last_base_twist_time_ = this->now();
        base_twist_received_ = true;
        base_twist_frame_valid_ = frameIsValid(*msg, "base twist");
      });
    current_ee_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      current_ee_pose_topic_, 10,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        current_ee_pose_ = *msg;
        last_current_ee_pose_time_ = this->now();
        current_ee_pose_received_ = true;
        current_ee_pose_frame_valid_ = frameIsValid(*msg, "current EE pose");
      });
    pose_ref_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      pose_ref_topic_, 10,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        pose_ref_ = *msg;
        last_pose_ref_time_ = this->now();
        pose_ref_received_ = true;
        pose_ref_frame_valid_ = frameIsValid(*msg, "EE pose reference");
      });
    twist_ref_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      twist_ref_topic_, 10,
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        twist_ref_ = *msg;
        last_twist_ref_time_ = this->now();
        twist_ref_received_ = true;
        twist_ref_frame_valid_ = frameIsValid(*msg, "EE twist reference");
      });
    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, 10,
      std::bind(&FloatingBaseCompensationIkDryRun::jointStateCallback, this, std::placeholders::_1));
    emergency_stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      emergency_stop_topic_, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        emergency_stop_active_ = msg->data;
        if (emergency_stop_active_) {
          stopCommand("emergency stop is active");
        }
      });

    const auto timer_period = std::chrono::duration<double>(1.0 / compute_rate_hz_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
      std::bind(&FloatingBaseCompensationIkDryRun::timerCallback, this));
    parameters_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(
        &FloatingBaseCompensationIkDryRun::parametersCallback, this,
        std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "Floating-base compensation IK dry-run started with Pinocchio %s. "
      "enable_command_output=%s, ik_mode='%s', max_joint_velocity=%.3f rad/s, "
      "position_gain_x=%.3f, position_gain_y=%.3f, use_yaw_control=%s, yaw_gain=%.3f.",
      PINOCCHIO_VERSION, enable_command_output_ ? "true" : "false",
      ik_mode_.c_str(), max_joint_velocity_, position_gain_x_, position_gain_y_,
      use_yaw_control_ ? "true" : "false", yaw_gain_);
    if (!use_yaw_control_) {
      RCLCPP_WARN(
        this->get_logger(),
        "Yaw control is disabled. The IK task remains a 3-vector, but commanded wz, yaw "
        "tracking error, and yaw-row base compensation are set to zero.");
    }
    if (!enable_command_output_) {
      RCLCPP_WARN(
        this->get_logger(),
        "Command output is disabled. This node did not create a publisher for "
        "/dxl_velocity_controller/commands.");
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "Command output is ENABLED. This node will publish only right-arm joint velocity "
        "commands to /dxl_velocity_controller/commands.");
    }
    RCLCPP_INFO(
      this->get_logger(),
      "Planar Jacobian selection: rows [linear x, linear y, angular z], "
      "base velocity columns [free-flyer vx, vy, wz]=[%ld, %ld, %ld], arm columns [%ld, %ld, %ld]. "
      "LOCAL_WORLD_ALIGNED expresses the task rows in the world-aligned frame.",
      base_vx_index_, base_vy_index_, base_wz_index_,
      v_indices_[0], v_indices_[1], v_indices_[2]);
  }

  ~FloatingBaseCompensationIkDryRun() override
  {
    if (enable_command_output_ && zero_command_on_shutdown_ && joint_velocity_command_pub_) {
      publishZeroCommand();
      RCLCPP_WARN(this->get_logger(), "Published zero joint velocity on shutdown.");
    }
  }

private:
  template<typename StampedMessage>
  void warnFrame(const StampedMessage & msg, const char * label)
  {
    if (!msg.header.frame_id.empty() && msg.header.frame_id != base_frame_id_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "%s frame '%s' differs from expected frame '%s'.",
        label, msg.header.frame_id.c_str(), base_frame_id_.c_str());
    }
  }

  template<typename StampedMessage>
  bool frameIsValid(const StampedMessage & msg, const char * label)
  {
    if (msg.header.frame_id != base_frame_id_) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "%s frame '%s' is invalid; expected '%s'. Suppressing command output.",
        label, msg.header.frame_id.c_str(), base_frame_id_.c_str());
      return false;
    }
    return true;
  }

  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr joint_state)
  {
    if (joint_state->position.size() != joint_state->name.size()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Ignored joint state because name and position sizes differ.");
      return;
    }

    for (std::size_t message_index = 0; message_index < joint_state->name.size(); ++message_index) {
      for (std::size_t joint_index = 0; joint_index < kInputJointNames.size(); ++joint_index) {
        if (joint_state->name[message_index] == kInputJointNames[joint_index]) {
          q_[q_indices_[joint_index]] = joint_state->position[message_index];
          joint_received_[joint_index] = true;
        }
      }
    }
    last_joint_state_time_ = this->now();
  }

  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    double next_position_gain_x = position_gain_x_;
    double next_position_gain_y = position_gain_y_;
    double next_yaw_gain = yaw_gain_;
    double next_max_joint_velocity = max_joint_velocity_;
    bool next_use_yaw_control = use_yaw_control_;

    for (const auto & parameter : parameters) {
      if (parameter.get_name() == "position_gain_x") {
        next_position_gain_x = parameter.as_double();
      } else if (parameter.get_name() == "position_gain_y") {
        next_position_gain_y = parameter.as_double();
      } else if (parameter.get_name() == "task_space_gain") {
        next_position_gain_x = parameter.as_double();
        next_position_gain_y = parameter.as_double();
      } else if (parameter.get_name() == "yaw_gain") {
        next_yaw_gain = parameter.as_double();
      } else if (parameter.get_name() == "max_joint_velocity_rad_s") {
        next_max_joint_velocity = parameter.as_double();
      } else if (parameter.get_name() == "use_yaw_control") {
        next_use_yaw_control = parameter.as_bool();
      }
    }

    if (next_position_gain_x <= 0.0 || next_position_gain_y <= 0.0) {
      result.successful = false;
      result.reason = "position_gain_x and position_gain_y must be positive";
      return result;
    }
    if (next_yaw_gain < 0.0) {
      result.successful = false;
      result.reason = "yaw_gain must be non-negative";
      return result;
    }
    if (next_max_joint_velocity <= 0.0) {
      result.successful = false;
      result.reason = "max_joint_velocity_rad_s must be positive";
      return result;
    }

    position_gain_x_ = next_position_gain_x;
    position_gain_y_ = next_position_gain_y;
    yaw_gain_ = next_yaw_gain;
    max_joint_velocity_ = next_max_joint_velocity;
    use_yaw_control_ = next_use_yaw_control;
    return result;
  }

  bool inputsReady() const
  {
    const bool all_joints_received = std::all_of(
      joint_received_.begin(), joint_received_.end(), [](bool received) {return received;});
    return base_pose_received_ && base_twist_received_ && current_ee_pose_received_ &&
           pose_ref_received_ && twist_ref_received_ && all_joints_received;
  }

  bool inputsFresh(const rclcpp::Time & now) const
  {
    return
      (now - last_base_pose_time_).seconds() <= input_timeout_s_ &&
      (now - last_base_twist_time_).seconds() <= input_timeout_s_ &&
      (now - last_current_ee_pose_time_).seconds() <= input_timeout_s_ &&
      (now - last_pose_ref_time_).seconds() <= input_timeout_s_ &&
      (now - last_twist_ref_time_).seconds() <= input_timeout_s_ &&
      (now - last_joint_state_time_).seconds() <= input_timeout_s_;
  }

  bool framesValid() const
  {
    return base_pose_frame_valid_ && base_twist_frame_valid_ &&
           current_ee_pose_frame_valid_ && pose_ref_frame_valid_ && twist_ref_frame_valid_;
  }

  void publishZeroCommand()
  {
    if (!joint_velocity_command_pub_) {
      return;
    }
    std_msgs::msg::Float64MultiArray command;
    command.data = {0.0, 0.0, 0.0};
    joint_velocity_command_pub_->publish(command);
    command_active_ = false;
  }

  void stopCommand(const char * reason)
  {
    if (enable_command_output_ && joint_velocity_command_pub_) {
      publishZeroCommand();
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Command output stopped: %s.", reason);
  }

  void publishJointCommand(const Eigen::Vector3d & command_velocity)
  {
    if (!enable_command_output_ || !joint_velocity_command_pub_) {
      return;
    }
    std_msgs::msg::Float64MultiArray command;
    command.data.resize(3);
    for (Eigen::Index index = 0; index < command_velocity.size(); ++index) {
      command.data[static_cast<std::size_t>(index)] =
        std::clamp(command_velocity[index], -max_joint_velocity_, max_joint_velocity_);
    }
    joint_velocity_command_pub_->publish(command);
    command_active_ = true;
  }

  void timerCallback()
  {
    if (!inputsReady()) {
      return;
    }
    const rclcpp::Time now = this->now();
    if (!inputsFresh(now)) {
      stopCommand("IK input timed out");
      return;
    }
    if (!framesValid()) {
      stopCommand("required PoseStamped frame_id is not world");
      return;
    }
    if (emergency_stop_active_) {
      stopCommand("emergency stop is active");
      return;
    }

    pinocchio::forwardKinematics(model_, *data_, q_);
    pinocchio::updateFramePlacements(model_, *data_);

    Eigen::Matrix<double, 6, Eigen::Dynamic> full_jacobian(6, model_.nv);
    full_jacobian.setZero();
    pinocchio::computeFrameJacobian(
      model_, *data_, q_, ee_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED,
      full_jacobian);

    Eigen::Matrix<double, kPlanarTaskDof, kRightArmDof> arm_jacobian;
    for (std::size_t index = 0; index < kRightArmDof; ++index) {
      const Eigen::Index column = v_indices_[index];
      arm_jacobian(0, static_cast<Eigen::Index>(index)) = full_jacobian(0, column);
      arm_jacobian(1, static_cast<Eigen::Index>(index)) = full_jacobian(1, column);
      arm_jacobian(2, static_cast<Eigen::Index>(index)) = full_jacobian(5, column);
    }

    Eigen::Matrix<double, kPlanarTaskDof, 1> error;
    error <<
      pose_ref_.pose.position.x - current_ee_pose_.pose.position.x,
      pose_ref_.pose.position.y - current_ee_pose_.pose.position.y,
      wrapAngle(quaternionYaw(pose_ref_.pose.orientation) - quaternionYaw(current_ee_pose_.pose.orientation));
    if (!use_yaw_control_) {
      error[2] = 0.0;
    }

    Eigen::Matrix<double, kPlanarTaskDof, 1> reference_velocity;
    reference_velocity <<
      twist_ref_.twist.linear.x,
      twist_ref_.twist.linear.y,
      use_yaw_control_ ? twist_ref_.twist.angular.z : 0.0;

    Eigen::Matrix<double, kPlanarTaskDof, 1> commanded_task_velocity;
    commanded_task_velocity <<
      reference_velocity[0] + position_gain_x_ * error[0],
      reference_velocity[1] + position_gain_y_ * error[1],
      reference_velocity[2] + yaw_gain_ * error[2];
    Eigen::Matrix<double, kPlanarTaskDof, 1> base_velocity;
    base_velocity <<
      base_twist_.twist.linear.x,
      base_twist_.twist.linear.y,
      base_twist_.twist.angular.z;
    const double relative_x =
      current_ee_pose_.pose.position.x - base_pose_.pose.position.x;
    const double relative_y =
      current_ee_pose_.pose.position.y - base_pose_.pose.position.y;
    Eigen::Matrix<double, kPlanarTaskDof, 1> base_component;
    base_component <<
      base_velocity[0] - base_velocity[2] * relative_y,
      base_velocity[1] + base_velocity[2] * relative_x,
      base_velocity[2];
    if (!use_yaw_control_) {
      base_component[2] = 0.0;
    }

    const Eigen::Matrix3d damped_task_matrix =
      arm_jacobian * arm_jacobian.transpose() +
      std::pow(damping_, 2) * Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, kPlanarTaskDof, 1> compensated_task_velocity =
      commanded_task_velocity - base_component;
    Eigen::Vector3d qdot_fixed = arm_jacobian.transpose() *
      damped_task_matrix.ldlt().solve(commanded_task_velocity);
    Eigen::Vector3d qdot_comp = arm_jacobian.transpose() *
      damped_task_matrix.ldlt().solve(compensated_task_velocity);
    const Eigen::Vector3d qdot_fixed_unsaturated = qdot_fixed;
    const Eigen::Vector3d qdot_comp_unsaturated = qdot_comp;
    for (Eigen::Index index = 0; index < 3; ++index) {
      qdot_fixed[index] = std::clamp(qdot_fixed[index], -max_joint_velocity_, max_joint_velocity_);
      qdot_comp[index] = std::clamp(qdot_comp[index], -max_joint_velocity_, max_joint_velocity_);
    }
    const Eigen::Vector3d arm_component_fixed = arm_jacobian * qdot_fixed;
    const Eigen::Vector3d arm_component = arm_jacobian * qdot_comp;

    if (!qdot_fixed.allFinite() || !qdot_comp.allFinite() || !error.allFinite() ||
      !base_component.allFinite() || !arm_component_fixed.allFinite() || !arm_component.allFinite())
    {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Dry-run IK produced non-finite debug values; suppressing output.");
      stopCommand("non-finite IK value");
      return;
    }

    const bool fixed_saturated =
      (qdot_fixed - qdot_fixed_unsaturated).cwiseAbs().maxCoeff() > 1.0e-9;
    const bool comp_saturated =
      (qdot_comp - qdot_comp_unsaturated).cwiseAbs().maxCoeff() > 1.0e-9;
    if (fixed_saturated || comp_saturated) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "IK qdot saturated at max_joint_velocity_rad_s=%.3f. fixed=%s, comp=%s.",
        max_joint_velocity_, fixed_saturated ? "true" : "false",
        comp_saturated ? "true" : "false");
    }
    if ((qdot_fixed - qdot_comp).norm() < 1.0e-9 && fixed_saturated && comp_saturated &&
      base_component.norm() > 1.0e-6)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "qdot_fixed and qdot_comp are identical while both are saturated and the base "
        "component is non-zero; the velocity limit may be hiding compensation effects.");
    }

    qdot_fixed_pub_->publish(makeArray3(qdot_fixed, {"joint1_R", "joint2_R", "joint3_R"}));
    qdot_comp_pub_->publish(makeArray3(qdot_comp, {"joint1_R", "joint2_R", "joint3_R"}));
    ee_tracking_error_pub_->publish(makeArray3(error, {"ex", "ey", "etheta"}));
    ee_velocity_base_component_pub_->publish(makeArray3(base_component, {"vx", "vy", "wz"}));
    ee_velocity_arm_component_fixed_pub_->publish(
      makeArray3(arm_component_fixed, {"vx", "vy", "wz"}));
    ee_velocity_arm_component_pub_->publish(makeArray3(arm_component, {"vx", "vy", "wz"}));
    ee_velocity_command_pub_->publish(makeArray3(commanded_task_velocity, {"vx", "vy", "wz"}));
    publishJointCommand(ik_mode_ == "fixed_base" ? qdot_fixed : qdot_comp);
  }

  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  Eigen::VectorXd q_;
  Eigen::Index base_q_index_{-1};
  Eigen::Index base_vx_index_{-1};
  Eigen::Index base_vy_index_{-1};
  Eigen::Index base_wz_index_{-1};
  std::array<Eigen::Index, 3> q_indices_{};
  std::array<Eigen::Index, 3> v_indices_{};
  std::array<bool, 3> joint_received_{};
  pinocchio::FrameIndex ee_frame_id_{0};

  std::string base_frame_id_{"world"};
  std::string base_pose_topic_;
  std::string base_twist_topic_;
  std::string current_ee_pose_topic_;
  std::string pose_ref_topic_;
  std::string twist_ref_topic_;
  std::string joint_state_topic_;
  std::string emergency_stop_topic_;
  std::string ik_mode_{"fixed_base"};
  bool enable_command_output_{false};
  bool zero_command_on_shutdown_{true};
  bool emergency_stop_active_{false};
  bool command_active_{false};
  bool use_yaw_control_{true};
  double task_space_gain_{2.0};
  double position_gain_x_{2.0};
  double position_gain_y_{2.0};
  double yaw_gain_{1.0};
  double damping_{0.05};
  double max_joint_velocity_{0.1};
  double input_timeout_s_{0.5};
  double compute_rate_hz_{50.0};

  geometry_msgs::msg::TwistStamped base_twist_;
  geometry_msgs::msg::PoseStamped base_pose_;
  geometry_msgs::msg::PoseStamped current_ee_pose_;
  geometry_msgs::msg::PoseStamped pose_ref_;
  geometry_msgs::msg::TwistStamped twist_ref_;
  rclcpp::Time last_base_pose_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_base_twist_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_current_ee_pose_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_pose_ref_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_twist_ref_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_joint_state_time_{0, 0, RCL_ROS_TIME};
  bool base_pose_received_{false};
  bool base_twist_received_{false};
  bool current_ee_pose_received_{false};
  bool pose_ref_received_{false};
  bool twist_ref_received_{false};
  bool base_pose_frame_valid_{false};
  bool current_ee_pose_frame_valid_{false};
  bool pose_ref_frame_valid_{false};
  bool base_twist_frame_valid_{false};
  bool twist_ref_frame_valid_{false};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_velocity_command_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr qdot_fixed_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr qdot_comp_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ee_tracking_error_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ee_velocity_base_component_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ee_velocity_arm_component_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ee_velocity_arm_component_fixed_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ee_velocity_command_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr base_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr base_twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr current_ee_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_ref_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_ref_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_stop_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_handle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FloatingBaseCompensationIkDryRun>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
