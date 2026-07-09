from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    launch_dir = Path(__file__).resolve().parent
    default_bag_path = str(
        (launch_dir.parent / "rosbag" / "rosbag2_2026_07_07-13_37_03").resolve()
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    bag_path = LaunchConfiguration("bag_path")
    play_bag = LaunchConfiguration("play_bag")
    bag_topics_mode = LaunchConfiguration("bag_topics_mode")
    start_rviz = LaunchConfiguration("start_rviz")
    use_planar_projection = LaunchConfiguration("use_planar_projection")
    start_mocap_converter = LaunchConfiguration("start_mocap_converter")
    start_base_velocity_estimator = LaunchConfiguration("start_base_velocity_estimator")
    mocap_input_topic = LaunchConfiguration("mocap_input_topic")
    base_pose_topic = LaunchConfiguration("base_pose_topic")
    target_frame = LaunchConfiguration("target_frame")
    start_dry_run_ik = LaunchConfiguration("start_dry_run_ik")
    start_state_estimator = LaunchConfiguration("start_state_estimator")
    start_high_level_control = LaunchConfiguration("start_high_level_control")
    auto_start_circle = LaunchConfiguration("auto_start_circle")
    circle_start_delay_s = LaunchConfiguration("circle_start_delay_s")
    max_joint_velocity_rad_s = LaunchConfiguration("max_joint_velocity_rad_s")
    use_yaw_control = LaunchConfiguration("use_yaw_control")
    yaw_gain = LaunchConfiguration("yaw_gain")
    position_gain_x = LaunchConfiguration("position_gain_x")
    position_gain_y = LaunchConfiguration("position_gain_y")
    circle_radius_m = LaunchConfiguration("circle_radius_m")
    circle_duration_s = LaunchConfiguration("circle_duration_s")
    trajectory_time_scaling_type = LaunchConfiguration("trajectory_time_scaling_type")
    urdf_path = LaunchConfiguration("urdf_path")

    play_raw_only_with_refs = PythonExpression([
        "'", play_bag, "'.lower() in ['true', '1', 'yes', 'on'] and '",
        bag_topics_mode, "' == 'raw_only' and '",
        start_high_level_control, "'.lower() not in ['true', '1', 'yes', 'on']",
    ])
    play_raw_only_without_refs = PythonExpression([
        "'", play_bag, "'.lower() in ['true', '1', 'yes', 'on'] and '",
        bag_topics_mode, "' == 'raw_only' and '",
        start_high_level_control, "'.lower() in ['true', '1', 'yes', 'on']",
    ])
    play_all_remapped = PythonExpression([
        "'", play_bag, "'.lower() in ['true', '1', 'yes', 'on'] and '",
        bag_topics_mode, "' != 'raw_only'",
    ])

    bag_player_raw_only = ExecuteProcess(
        condition=IfCondition(play_raw_only_with_refs),
        output="screen",
        cmd=[
            "ros2",
            "bag",
            "play",
            bag_path,
            "--clock",
            "--topics",
            "/vrpn_mocap/PFR_Arm/pose",
            "/joint_states",
            "/high_level/right/ee_pose_ref",
            "/high_level/right/ee_twist_ref",
            "/robot_description",
            "/tf",
            "/tf_static",
        ],
    )

    bag_player_raw_only_without_refs = ExecuteProcess(
        condition=IfCondition(play_raw_only_without_refs),
        output="screen",
        cmd=[
            "ros2",
            "bag",
            "play",
            bag_path,
            "--clock",
            "--topics",
            "/vrpn_mocap/PFR_Arm/pose",
            "/joint_states",
            "/robot_description",
            "/tf",
            "/tf_static",
        ],
    )

    bag_player_all_remapped = ExecuteProcess(
        condition=IfCondition(play_all_remapped),
        output="screen",
        cmd=[
            "ros2",
            "bag",
            "play",
            bag_path,
            "--clock",
            "--remap",
            "/dxl_velocity_controller/commands:=/debug/recorded_dxl_velocity_controller_commands",
        ],
    )

    mocap_transformer = Node(
        package="pfr_tf_broadcaster",
        executable="mocap_yup_to_world_planar.py",
        name="mocap_yup_to_world_planar",
        condition=IfCondition(start_mocap_converter),
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "input_topic": mocap_input_topic,
            "output_topic": base_pose_topic,
            "target_frame": target_frame,
            "use_planar_projection": use_planar_projection,
            "transform_mode": "y_up_to_z_up",
        }],
    )

    base_velocity_estimator = Node(
        package="pfr_tf_broadcaster",
        executable="base_velocity_estimator.py",
        name="base_velocity_estimator",
        condition=IfCondition(start_base_velocity_estimator),
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "input_topic": base_pose_topic,
            "output_topic": "/debug/base_twist_estimated",
            "target_frame": target_frame,
        }],
    )

    state_estimator = Node(
        package="pfr_state_estimator",
        executable="pfr_state_estimator",
        name="pfr_state_estimator_rosbag_analysis",
        condition=IfCondition(start_state_estimator),
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "urdf_path": urdf_path,
            "base_frame_id": target_frame,
            "base_pose_topic": base_pose_topic,
        }],
    )

    high_level_controller = Node(
        package="pfr_high_level_control",
        executable="pfr_high_level_control",
        name="pfr_high_level_control_rosbag_analysis",
        condition=IfCondition(start_high_level_control),
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "trajectory_publish_rate_hz": 20.0,
            "base_pose_topic": base_pose_topic,
            "circle_radius_m": circle_radius_m,
            "circle_duration_s": circle_duration_s,
            "trajectory_time_scaling_type": trajectory_time_scaling_type,
        }],
    )

    circle_auto_start = ExecuteProcess(
        condition=IfCondition(auto_start_circle),
        output="screen",
        cmd=[
            "bash",
            "-lc",
            [
                "sleep ",
                circle_start_delay_s,
                " && ros2 topic pub --once /circle_trajectory_cmd std_msgs/msg/UInt8 '{data: 1}'",
            ],
        ],
    )

    dry_run_ik = Node(
        package="pfr_low_level_control",
        executable="floating_base_compensation_ik_dry_run",
        name="floating_base_compensation_ik_dry_run",
        condition=IfCondition(start_dry_run_ik),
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
            "joint_state_topic": "/pfr_state_estimator/right/current_joint_states",
            "max_joint_velocity_rad_s": max_joint_velocity_rad_s,
            "use_yaw_control": use_yaw_control,
            "yaw_gain": yaw_gain,
            "position_gain_x": position_gain_x,
            "position_gain_y": position_gain_y,
        }],
    )

    ee_path_visualizer = Node(
        package="pfr_rviz_visualization",
        executable="ee_path_visualizer",
        name="pfr_rosbag_ee_path_visualizer",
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

    base_path_visualizer = Node(
        package="pfr_rviz_visualization",
        executable="ee_path_visualizer",
        name="pfr_rosbag_base_path_visualizer",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "default_frame_id": target_frame,
            "desired_pose_topic": mocap_input_topic,
            "actual_pose_topic": base_pose_topic,
            "desired_path_topic": "/pfr_visualization/base/raw_mocap_path",
            "actual_path_topic": "/pfr_visualization/base/transformed_base_path",
        }],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_rosbag_analysis",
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
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use /clock from rosbag play.",
        ),
        DeclareLaunchArgument(
            "bag_path",
            default_value=default_bag_path,
            description="Rosbag directory used when play_bag is true.",
        ),
        DeclareLaunchArgument(
            "play_bag",
            default_value="false",
            description="Start ros2 bag play --clock from this launch. Default is false for safety.",
        ),
        DeclareLaunchArgument(
            "bag_topics_mode",
            default_value="raw_only",
            description="'raw_only' plays only inputs needed by analysis; other values replay all topics with command remap.",
        ),
        DeclareLaunchArgument(
            "start_rviz",
            default_value="true",
            description="Start RViz2 with rosbag analysis displays.",
        ),
        DeclareLaunchArgument(
            "use_planar_projection",
            default_value="true",
            description="Project transformed mocap pose onto the 2D world plane.",
        ),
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
        DeclareLaunchArgument(
            "mocap_input_topic",
            default_value="/vrpn_mocap/PFR_Arm/pose",
            description="Raw Y-up mocap PoseStamped topic.",
        ),
        DeclareLaunchArgument(
            "base_pose_topic",
            default_value="/pfr/base_pose",
            description="Transformed Z-up planar base pose topic.",
        ),
        DeclareLaunchArgument(
            "target_frame",
            default_value="world",
            description="World/control frame for transformed base pose and debug outputs.",
        ),
        DeclareLaunchArgument(
            "start_dry_run_ik",
            default_value="true",
            description="Start debug-only fixed-base vs base-compensation IK node.",
        ),
        DeclareLaunchArgument(
            "start_state_estimator",
            default_value="true",
            description="Start state estimator from bag joint_states and transformed base pose.",
        ),
        DeclareLaunchArgument(
            "start_high_level_control",
            default_value="false",
            description="Generate new world-fixed circle references instead of replaying recorded references.",
        ),
        DeclareLaunchArgument(
            "auto_start_circle",
            default_value="false",
            description="Publish /circle_trajectory_cmd data=1 after circle_start_delay_s.",
        ),
        DeclareLaunchArgument("circle_start_delay_s", default_value="5.0"),
        DeclareLaunchArgument("max_joint_velocity_rad_s", default_value="0.5"),
        DeclareLaunchArgument("use_yaw_control", default_value="false"),
        DeclareLaunchArgument("yaw_gain", default_value="0.1"),
        DeclareLaunchArgument("position_gain_x", default_value="0.5"),
        DeclareLaunchArgument("position_gain_y", default_value="0.5"),
        DeclareLaunchArgument("circle_radius_m", default_value="0.03"),
        DeclareLaunchArgument("circle_duration_s", default_value="120.0"),
        DeclareLaunchArgument("trajectory_time_scaling_type", default_value="quintic"),
        DeclareLaunchArgument(
            "urdf_path",
            default_value=PathJoinSubstitution([
                FindPackageShare("PFR_Arm2"),
                "PFR_Arm2.urdf",
            ]),
            description="PFR URDF used by Pinocchio model consumers.",
        ),
        bag_player_raw_only,
        bag_player_raw_only_without_refs,
        bag_player_all_remapped,
        mocap_transformer,
        base_velocity_estimator,
        state_estimator,
        high_level_controller,
        circle_auto_start,
        dry_run_ik,
        ee_path_visualizer,
        base_path_visualizer,
        rviz,
    ])
