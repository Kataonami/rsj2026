from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).lower() in ("true", "1", "yes", "on")


def _load_robot_description(path, base_link_name):
    urdf_path = Path(path).expanduser()
    if not urdf_path.is_absolute():
        urdf_path = Path.cwd() / urdf_path
    if not urdf_path.exists():
        raise RuntimeError(f"URDF/xacro path does not exist: {urdf_path}")

    if urdf_path.suffix == ".xacro":
        try:
            import xacro
        except ImportError as exc:
            raise RuntimeError("xacro package is required for .xacro robot descriptions") from exc
        xml_text = xacro.process_file(str(urdf_path)).toxml()
    else:
        xml_text = urdf_path.read_text()

    root = ET.fromstring(xml_text)
    removed_parent_links = set()
    for joint in list(root.findall("joint")):
        child = joint.find("child")
        if child is not None and child.attrib.get("link") == base_link_name:
            parent = joint.find("parent")
            if parent is not None:
                removed_parent_links.add(parent.attrib.get("link"))
            root.remove(joint)

    referenced_links = set()
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is not None:
            referenced_links.add(parent.attrib.get("link"))
        if child is not None:
            referenced_links.add(child.attrib.get("link"))

    for link in list(root.findall("link")):
        name = link.attrib.get("name")
        if name in removed_parent_links and name not in referenced_links:
            root.remove(link)

    return ET.tostring(root, encoding="unicode")


def _robot_state_publisher(context, *args, **kwargs):
    show_robot_model = context.perform_substitution(LaunchConfiguration("show_robot_model"))
    robot_model_type = context.perform_substitution(LaunchConfiguration("robot_model_type"))
    if not _as_bool(show_robot_model) or robot_model_type != "urdf":
        return []

    urdf_xacro_path = context.perform_substitution(LaunchConfiguration("urdf_xacro_path"))
    base_link_name = context.perform_substitution(LaunchConfiguration("base_link_name"))
    joint_states_topic = context.perform_substitution(LaunchConfiguration("joint_states_topic"))
    robot_description_topic = context.perform_substitution(LaunchConfiguration("robot_description_topic"))
    robot_description = _load_robot_description(urdf_xacro_path, base_link_name)

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="ik_simulation_robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "publish_frequency": 50.0,
            }],
            remappings=[
                ("joint_states", joint_states_topic),
                ("robot_description", robot_description_topic),
            ],
        )
    ]


def generate_launch_description():
    launch_dir = Path(__file__).resolve().parent
    repo_root = launch_dir.parent

    fixed_csv = LaunchConfiguration("fixed_csv")
    compensation_csv = LaunchConfiguration("compensation_csv")
    summary_json = LaunchConfiguration("summary_json")
    ik_mode = LaunchConfiguration("ik_mode")
    frame_id = LaunchConfiguration("frame_id")
    base_link_name = LaunchConfiguration("base_link_name")
    joint_states_topic = LaunchConfiguration("joint_states_topic")
    joint1_name = LaunchConfiguration("joint1_name")
    joint2_name = LaunchConfiguration("joint2_name")
    joint3_name = LaunchConfiguration("joint3_name")
    publish_rate_hz = LaunchConfiguration("publish_rate_hz")
    playback_speed = LaunchConfiguration("playback_speed")
    loop_playback = LaunchConfiguration("loop_playback")
    start_rviz = LaunchConfiguration("start_rviz")
    show_robot_model = LaunchConfiguration("show_robot_model")
    robot_model_type = LaunchConfiguration("robot_model_type")
    marker_line_width = LaunchConfiguration("marker_line_width")
    robot_alpha = LaunchConfiguration("robot_alpha")
    base_length_m = LaunchConfiguration("base_length_m")
    base_width_m = LaunchConfiguration("base_width_m")
    link1_length_m = LaunchConfiguration("link1_length_m")
    link2_length_m = LaunchConfiguration("link2_length_m")
    link3_length_m = LaunchConfiguration("link3_length_m")
    marker_height_m = LaunchConfiguration("marker_height_m")
    joint_marker_scale = LaunchConfiguration("joint_marker_scale")
    ee_marker_scale = LaunchConfiguration("ee_marker_scale")

    publisher = ExecuteProcess(
        output="screen",
        cmd=[
            "python3",
            str(repo_root / "scripts" / "publish_ik_simulation_paths_to_rviz.py"),
            "--ros-args",
            "-p",
            ["fixed_csv:=", fixed_csv],
            "-p",
            ["compensation_csv:=", compensation_csv],
            "-p",
            ["summary_json:=", summary_json],
            "-p",
            ["ik_mode:=", ik_mode],
            "-p",
            ["frame_id:=", frame_id],
            "-p",
            ["base_link_name:=", base_link_name],
            "-p",
            ["joint_states_topic:=", joint_states_topic],
            "-p",
            ["joint1_name:=", joint1_name],
            "-p",
            ["joint2_name:=", joint2_name],
            "-p",
            ["joint3_name:=", joint3_name],
            "-p",
            ["publish_rate_hz:=", publish_rate_hz],
            "-p",
            ["playback_speed:=", playback_speed],
            "-p",
            ["loop_playback:=", loop_playback],
            "-p",
            ["show_robot_model:=", show_robot_model],
            "-p",
            ["robot_model_type:=", robot_model_type],
            "-p",
            ["marker_line_width:=", marker_line_width],
            "-p",
            ["robot_alpha:=", robot_alpha],
            "-p",
            ["base_length_m:=", base_length_m],
            "-p",
            ["base_width_m:=", base_width_m],
            "-p",
            ["link1_length_m:=", link1_length_m],
            "-p",
            ["link2_length_m:=", link2_length_m],
            "-p",
            ["link3_length_m:=", link3_length_m],
            "-p",
            ["marker_height_m:=", marker_height_m],
            "-p",
            ["joint_marker_scale:=", joint_marker_scale],
            "-p",
            ["ee_marker_scale:=", ee_marker_scale],
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_ik_simulation_comparison",
        condition=IfCondition(start_rviz),
        output="screen",
        arguments=[
            "-d",
            str(repo_root / "config" / "ik_simulation_comparison.rviz"),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "fixed_csv",
            default_value=str(repo_root / "results" / "simulation_fixed_vs_compensation" / "fixed_trajectory.csv"),
            description="CSV produced by simulate_fixed_vs_base_compensation_ik.py for fixed-base IK.",
        ),
        DeclareLaunchArgument(
            "compensation_csv",
            default_value=str(repo_root / "results" / "simulation_fixed_vs_compensation" / "compensation_trajectory.csv"),
            description="CSV produced by simulate_fixed_vs_base_compensation_ik.py for base-compensation IK.",
        ),
        DeclareLaunchArgument(
            "summary_json",
            default_value=str(repo_root / "results" / "simulation_fixed_vs_compensation" / "comparison_summary.json"),
            description="Summary JSON produced by simulate_fixed_vs_base_compensation_ik.py.",
        ),
        DeclareLaunchArgument("ik_mode", default_value="base_compensation"),
        DeclareLaunchArgument("frame_id", default_value="world"),
        DeclareLaunchArgument("base_link_name", default_value="base_link"),
        DeclareLaunchArgument("joint1_name", default_value="joint1_R"),
        DeclareLaunchArgument("joint2_name", default_value="joint2_R"),
        DeclareLaunchArgument("joint3_name", default_value="joint3_R"),
        DeclareLaunchArgument("joint_states_topic", default_value="/sim/joint_states"),
        DeclareLaunchArgument("robot_description_topic", default_value="/robot_description"),
        DeclareLaunchArgument(
            "urdf_xacro_path",
            default_value=str(repo_root / "install" / "PFR_Arm2" / "share" / "PFR_Arm2" / "PFR_Arm2.urdf"),
        ),
        DeclareLaunchArgument("publish_rate_hz", default_value="20.0"),
        DeclareLaunchArgument("playback_speed", default_value="5.0"),
        DeclareLaunchArgument("loop_playback", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("show_robot_model", default_value="true"),
        DeclareLaunchArgument("robot_model_type", default_value="marker"),
        DeclareLaunchArgument("marker_line_width", default_value="0.01"),
        DeclareLaunchArgument("robot_alpha", default_value="0.7"),
        DeclareLaunchArgument("base_length_m", default_value="0.34"),
        DeclareLaunchArgument("base_width_m", default_value="0.24"),
        DeclareLaunchArgument("link1_length_m", default_value="0.18175"),
        DeclareLaunchArgument("link2_length_m", default_value="0.30"),
        DeclareLaunchArgument("link3_length_m", default_value="0.30"),
        DeclareLaunchArgument("marker_height_m", default_value="0.05"),
        DeclareLaunchArgument("joint_marker_scale", default_value="0.04"),
        DeclareLaunchArgument("ee_marker_scale", default_value="0.055"),
        publisher,
        OpaqueFunction(function=_robot_state_publisher),
        rviz,
    ])
