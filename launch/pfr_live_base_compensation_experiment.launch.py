from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    launch_dir = Path(__file__).resolve().parent

    use_sim_time = LaunchConfiguration("use_sim_time")
    start_rviz = LaunchConfiguration("start_rviz")
    start_hardware = LaunchConfiguration("start_hardware")
    start_joy = LaunchConfiguration("start_joy")
    start_high_level_control = LaunchConfiguration("start_high_level_control")
    enable_command_output = LaunchConfiguration("enable_command_output")
    ik_mode = LaunchConfiguration("ik_mode")
    max_joint_velocity_rad_s = LaunchConfiguration("max_joint_velocity_rad_s")
    input_timeout_s = LaunchConfiguration("input_timeout_s")
    use_yaw_control = LaunchConfiguration("use_yaw_control")
    yaw_gain = LaunchConfiguration("yaw_gain")
    position_gain_x = LaunchConfiguration("position_gain_x")
    position_gain_y = LaunchConfiguration("position_gain_y")
    circle_radius_m = LaunchConfiguration("circle_radius_m")
    circle_duration_s = LaunchConfiguration("circle_duration_s")
    trajectory_publish_rate_hz = LaunchConfiguration("trajectory_publish_rate_hz")
    compute_rate_hz = LaunchConfiguration("compute_rate_hz")
    trajectory_time_scaling_type = LaunchConfiguration("trajectory_time_scaling_type")
    use_planar_projection = LaunchConfiguration("use_planar_projection")
    start_mocap_converter = LaunchConfiguration("start_mocap_converter")
    start_base_velocity_estimator = LaunchConfiguration("start_base_velocity_estimator")
    mocap_input_topic = LaunchConfiguration("mocap_input_topic")
    base_pose_topic = LaunchConfiguration("base_pose_topic")
    target_frame = LaunchConfiguration("target_frame")
    urdf_path = LaunchConfiguration("urdf_path")

    pfr_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_dir / "pfr_bringup.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "urdf_path": urdf_path,
            "start_hardware": start_hardware,
            "base_frame_id": target_frame,
            "base_pose_topic": base_pose_topic,
        }.items(),
    )

    joy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_dir / "joy.launch.py")),
        condition=IfCondition(start_joy),
    )

    mocap_transformer = Node(
        package="pfr_tf_broadcaster",
        executable="mocap_yup_to_world_planar.py",
        name="mocap_yup_to_world_planar_live",
        condition=IfCondition(start_mocap_converter),
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "input_topic": mocap_input_topic,
            "output_topic": base_pose_topic,
            "target_frame": target_frame,
            "use_planar_projection": use_planar_projection,
            "transform_mode": "y_up_to_z_up",
            "input_qos": "sensor_data",
        }],
    )

    base_velocity_estimator = Node(
        package="pfr_tf_broadcaster",
        executable="base_velocity_estimator.py",
        name="base_velocity_estimator_live",
        condition=IfCondition(start_base_velocity_estimator),
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "input_topic": base_pose_topic,
            "output_topic": "/debug/base_twist_estimated",
            "target_frame": target_frame,
            "timeout_s": input_timeout_s,
        }],
    )

    high_level_controller = Node(
        package="pfr_high_level_control",
        executable="pfr_high_level_control",
        name="pfr_high_level_control_live",
        condition=IfCondition(start_high_level_control),
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "trajectory_publish_rate_hz": trajectory_publish_rate_hz,
            "base_pose_topic": base_pose_topic,
            "circle_radius_m": circle_radius_m,
            "circle_duration_s": circle_duration_s,
            "trajectory_time_scaling_type": trajectory_time_scaling_type,
        }],
    )

    experiment_ik = Node(
        package="pfr_low_level_control",
        executable="floating_base_compensation_ik_dry_run",
        name="floating_base_compensation_ik_experiment",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "urdf_path": urdf_path,
            "base_frame_id": target_frame,
            "base_pose_topic": base_pose_topic,
            "base_twist_topic": "/debug/base_twist_estimated",
            "current_ee_pose_topic": "/current_ee_pose_R",
            "pose_ref_topic": "/high_level/right/ee_pose_ref",
            "twist_ref_topic": "/high_level/right/ee_twist_ref",
            "joint_state_topic": "/joint_states",
            "enable_command_output": enable_command_output,
            "ik_mode": ik_mode,
            "max_joint_velocity_rad_s": max_joint_velocity_rad_s,
            "input_timeout_s": input_timeout_s,
            "compute_rate_hz": compute_rate_hz,
            "use_yaw_control": use_yaw_control,
            "yaw_gain": yaw_gain,
            "position_gain_x": position_gain_x,
            "position_gain_y": position_gain_y,
            "emergency_stop_topic": "/emergency_stop",
        }],
    )

    ee_path_visualizer = Node(
        package="pfr_rviz_visualization",
        executable="ee_path_visualizer",
        name="pfr_live_ee_path_visualizer",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "default_frame_id": target_frame,
            "desired_pose_topic": "/high_level/right/ee_pose_ref",
            "actual_pose_topic": "/current_ee_pose_R",
            "desired_path_topic": "/pfr_visualization/right/desired_ee_path",
            "actual_path_topic": "/pfr_visualization/right/actual_ee_path",
        }],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_live_base_compensation",
        condition=IfCondition(start_rviz),
        output="screen",
        arguments=[
            "-d",
            PathJoinSubstitution([
                FindPackageShare("pfr_rviz_visualization"),
                "config",
                "pfr_rosbag_replay_analysis.rviz",
            ]),
        ],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument(
            "start_hardware",
            default_value="true",
            description="Start ros2_control/Dynamixel hardware for live joint_states.",
        ),
        DeclareLaunchArgument("start_joy", default_value="false"),
        DeclareLaunchArgument("start_high_level_control", default_value="true"),
        DeclareLaunchArgument(
            "enable_command_output",
            default_value="false",
            description="Only true creates the /dxl_velocity_controller/commands publisher.",
        ),
        DeclareLaunchArgument(
            "ik_mode",
            default_value="fixed_base",
            description="'fixed_base' or 'base_compensation'.",
        ),
        DeclareLaunchArgument("max_joint_velocity_rad_s", default_value="0.1"),
        DeclareLaunchArgument("input_timeout_s", default_value="0.5"),
        DeclareLaunchArgument("use_yaw_control", default_value="false"),
        DeclareLaunchArgument("yaw_gain", default_value="0.1"),
        DeclareLaunchArgument("position_gain_x", default_value="0.5"),
        DeclareLaunchArgument("position_gain_y", default_value="0.5"),
        DeclareLaunchArgument("circle_radius_m", default_value="0.03"),
        DeclareLaunchArgument("circle_duration_s", default_value="120.0"),
        DeclareLaunchArgument("trajectory_publish_rate_hz", default_value="20.0"),
        DeclareLaunchArgument("compute_rate_hz", default_value="50.0"),
        DeclareLaunchArgument("trajectory_time_scaling_type", default_value="quintic"),
        DeclareLaunchArgument("use_planar_projection", default_value="true"),
        DeclareLaunchArgument(
            "start_mocap_converter",
            default_value="true",
            description="Start mocap_yup_to_world_planar. Set false if it is already running.",
        ),
        DeclareLaunchArgument(
            "start_base_velocity_estimator",
            default_value="true",
            description="Start base_velocity_estimator. Set false if it is already running.",
        ),
        DeclareLaunchArgument("mocap_input_topic", default_value="/vrpn_mocap/PFR_Arm/pose"),
        DeclareLaunchArgument("base_pose_topic", default_value="/pfr/base_pose"),
        DeclareLaunchArgument("target_frame", default_value="world"),
        DeclareLaunchArgument(
            "urdf_path",
            default_value=PathJoinSubstitution([
                FindPackageShare("PFR_Arm2"),
                "PFR_Arm2.urdf",
            ]),
        ),
        pfr_bringup,
        joy,
        mocap_transformer,
        base_velocity_estimator,
        high_level_controller,
        experiment_ik,
        ee_path_visualizer,
        rviz,
    ])
