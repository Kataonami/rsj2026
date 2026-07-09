#!/usr/bin/python3

import argparse
import csv
import itertools
import json
import math
import os
import signal
import shlex
import subprocess
import time
from pathlib import Path


TOPICS_TO_RECORD = [
    "/vrpn_mocap/PFR_Arm/pose",
    "/pfr/base_pose",
    "/debug/base_twist_estimated",
    "/current_ee_pose_R",
    "/high_level/right/ee_pose_ref",
    "/high_level/right/ee_twist_ref",
    "/joint_states",
    "/pfr_state_estimator/right/current_joint_states",
    "/debug/qdot_fixed_base_ik",
    "/debug/qdot_base_compensation_ik",
    "/debug/ee_velocity_base_component",
    "/debug/ee_velocity_arm_component_fixed",
    "/debug/ee_velocity_arm_component",
    "/debug/ee_velocity_command_2d",
    "/debug/ee_tracking_error_2d",
    "/debug/circle_start_pose",
    "/debug/circle_center_pose",
    "/debug/circle_phase",
    "/debug/ee_reference_jump",
    "/tf",
    "/tf_static",
]


FIELDNAMES = [
    "radius",
    "duration",
    "use_yaw_control",
    "yaw_gain",
    "position_gain_x",
    "position_gain_y",
    "max_joint_velocity_rad_s",
    "reference_jump_max_position_m",
    "reference_jump_max_yaw_rad",
    "qdot_diff_norm_mean",
    "base_component_norm_mean",
    "saturation_fixed_ratio",
    "saturation_comp_ratio",
    "residual_fixed_world_rms",
    "residual_comp_world_rms",
    "residual_improvement_ratio",
    "qdot_comp_differs_from_fixed",
    "compensation_term_nonzero",
    "residual_comp_world_lt_residual_fixed_world",
    "recommended_for_live_dry_run",
    "bag_path",
    "summary_json",
]


def parse_csv_values(raw, cast):
    return [cast(value.strip()) for value in raw.split(",") if value.strip()]


def bool_string(value):
    return "true" if value else "false"


def terminate_process(process, name, timeout_s=10.0):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            print(f"WARNING: killed {name} after it ignored SIGINT and SIGTERM")


def run_checked(command, env=None):
    print("+", " ".join(str(part) for part in command))
    subprocess.run(command, check=True, env=env)


def command_with_setup(command, setup_file):
    if setup_file is None:
        return command
    return ["bash", "-lc", f"source {shlex.quote(str(setup_file))} && exec {shlex.join(command)}"]


def read_summary(path):
    with open(path) as summary_file:
        return json.load(summary_file)


def residual_improvement(summary):
    fixed = summary.get("residual_fixed_world_rms")
    comp = summary.get("residual_comp_world_rms")
    if fixed is None or comp is None or fixed <= 0.0:
        return None
    return (fixed - comp) / fixed


def recommended(summary):
    judgement = summary.get("judgement", {})
    jump_pos = summary.get("reference_jump_max_position_m")
    jump_yaw = summary.get("reference_jump_max_yaw_rad")
    sat_fixed = summary.get("saturation_fixed_ratio")
    sat_comp = summary.get("saturation_comp_ratio")
    return (
        jump_pos is not None and jump_pos < 1.0e-4 and
        jump_yaw is not None and jump_yaw < 1.0e-3 and
        judgement.get("frame_consistency_ok", False) and
        judgement.get("qdot_comp_differs_from_fixed", False) and
        judgement.get("compensation_term_nonzero", False) and
        sat_fixed is not None and sat_fixed < 0.3 and
        sat_comp is not None and sat_comp < 0.3 and
        judgement.get("residual_comp_world_lt_residual_fixed_world", False)
    )


def summary_row(config, bag_path, summary_json_path, summary):
    improvement = residual_improvement(summary)
    judgement = summary.get("judgement", {})
    return {
        "radius": config["radius"],
        "duration": config["duration"],
        "use_yaw_control": bool_string(config["use_yaw_control"]),
        "yaw_gain": config["yaw_gain"],
        "position_gain_x": config["position_gain_x"],
        "position_gain_y": config["position_gain_y"],
        "max_joint_velocity_rad_s": config["max_joint_velocity_rad_s"],
        "reference_jump_max_position_m": summary.get("reference_jump_max_position_m"),
        "reference_jump_max_yaw_rad": summary.get("reference_jump_max_yaw_rad"),
        "qdot_diff_norm_mean": summary.get("qdot_diff_norm_mean"),
        "base_component_norm_mean": summary.get("base_component_norm_mean"),
        "saturation_fixed_ratio": summary.get("saturation_fixed_ratio"),
        "saturation_comp_ratio": summary.get("saturation_comp_ratio"),
        "residual_fixed_world_rms": summary.get("residual_fixed_world_rms"),
        "residual_comp_world_rms": summary.get("residual_comp_world_rms"),
        "residual_improvement_ratio": improvement,
        "qdot_comp_differs_from_fixed": judgement.get("qdot_comp_differs_from_fixed"),
        "compensation_term_nonzero": judgement.get("compensation_term_nonzero"),
        "residual_comp_world_lt_residual_fixed_world": judgement.get(
            "residual_comp_world_lt_residual_fixed_world"),
        "recommended_for_live_dry_run": recommended(summary),
        "bag_path": bag_path,
        "summary_json": summary_json_path,
    }


def write_rows(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)


def unique_output_dir(base_dir):
    if not base_dir.exists():
        return base_dir
    for index in range(2, 1000):
        candidate = base_dir.with_name(f"{base_dir.name}_{index}")
        if not candidate.exists():
            return candidate
    raise RuntimeError(f"could not find unused output directory for {base_dir}")


def run_one(repo_root, args, config):
    label = (
        f"r{config['radius']:.3f}_t{config['duration']:.0f}_"
        f"yaw{bool_string(config['use_yaw_control'])}_yg{config['yaw_gain']:.2f}"
    ).replace(".", "p")
    output_dir = args.output_dir / label
    bag_path = output_dir / "bag"
    timeseries_csv = output_dir / "ik_eval.csv"
    summary_json = output_dir / "summary.json"

    if args.skip_existing and summary_json.exists():
        summary = read_summary(summary_json)
        return summary_row(config, bag_path, summary_json, summary)

    output_dir = unique_output_dir(output_dir)
    bag_path = output_dir / "bag"
    timeseries_csv = output_dir / "ik_eval.csv"
    summary_json = output_dir / "summary.json"
    output_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.setdefault("ROS_LOG_DIR", str(args.ros_log_dir))

    record_command = ["ros2", "bag", "record", "-o", str(bag_path)] + TOPICS_TO_RECORD
    launch_command = [
        "ros2", "launch", "launch/pfr_rosbag_replay_analysis.launch.py",
        "play_bag:=true",
        f"bag_path:={args.source_bag}",
        "bag_topics_mode:=raw_only",
        "start_rviz:=false",
        "start_high_level_control:=true",
        "auto_start_circle:=true",
        f"circle_start_delay_s:={args.circle_start_delay_s}",
        f"circle_radius_m:={config['radius']}",
        f"circle_duration_s:={config['duration']}",
        f"trajectory_time_scaling_type:={args.trajectory_time_scaling_type}",
        f"use_yaw_control:={bool_string(config['use_yaw_control'])}",
        f"yaw_gain:={config['yaw_gain']}",
        f"position_gain_x:={args.position_gain_x}",
        f"position_gain_y:={args.position_gain_y}",
        f"max_joint_velocity_rad_s:={config['max_joint_velocity_rad_s']}",
    ]

    record_process = subprocess.Popen(
        command_with_setup(record_command, args.setup_file), cwd=repo_root, env=env)
    time.sleep(args.record_startup_s)
    if record_process.poll() is not None:
        raise RuntimeError(f"ros2 bag record exited before launch for {bag_path}")
    launch_process = subprocess.Popen(
        command_with_setup(launch_command, args.setup_file), cwd=repo_root, env=env)

    try:
        time.sleep(args.circle_start_delay_s + config["duration"] + args.post_circle_record_s)
    finally:
        terminate_process(launch_process, "ros2 launch")
        terminate_process(record_process, "ros2 bag record")

    run_checked(command_with_setup([
        "python3", "scripts/evaluate_ik_modes_from_rosbag_or_topics.py",
        "--bag", str(bag_path),
        "--output-csv", str(timeseries_csv),
        "--summary-json", str(summary_json),
        "--max-joint-velocity-rad-s", str(config["max_joint_velocity_rad_s"]),
    ], args.setup_file), env=env)
    summary = read_summary(summary_json)
    return summary_row(config, bag_path, summary_json, summary)


def main():
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(
        description="Run rosbag dry-run IK parameter sweep and summarize evaluation metrics."
    )
    parser.add_argument(
        "--source-bag",
        type=Path,
        default=repo_root / "rosbag" / "rosbag2_2026_07_07-13_37_03",
    )
    parser.add_argument("--output-dir", type=Path, default=repo_root / "results" / "dry_run_param_sweep")
    parser.add_argument(
        "--summary-csv",
        type=Path,
        default=repo_root / "results" / "dry_run_param_sweep_summary.csv",
    )
    parser.add_argument("--radii", default="0.03,0.05")
    parser.add_argument("--durations", default="60,90,120")
    parser.add_argument("--use-yaw-control", default="false,true")
    parser.add_argument("--yaw-gains", default="0.0,0.1,0.2")
    parser.add_argument("--max-joint-velocity-rad-s", type=float, default=0.5)
    parser.add_argument("--position-gain-x", type=float, default=2.0)
    parser.add_argument("--position-gain-y", type=float, default=2.0)
    parser.add_argument("--trajectory-time-scaling-type", default="quintic")
    parser.add_argument("--circle-start-delay-s", type=float, default=5.0)
    parser.add_argument("--record-startup-s", type=float, default=2.0)
    parser.add_argument("--post-circle-record-s", type=float, default=3.0)
    parser.add_argument("--ros-log-dir", type=Path, default=Path("/tmp/rsj2026_ros_logs"))
    parser.add_argument(
        "--setup-file",
        type=Path,
        default=repo_root / "install" / "setup.bash",
        help="ROS workspace setup file sourced before ros2 commands. Use '' to disable.",
    )
    parser.add_argument("--skip-existing", action="store_true")
    args = parser.parse_args()
    if args.setup_file is not None and str(args.setup_file) == "":
        args.setup_file = None

    radii = parse_csv_values(args.radii, float)
    durations = parse_csv_values(args.durations, float)
    yaw_controls = [
        value.lower() in ("true", "1", "yes", "on")
        for value in parse_csv_values(args.use_yaw_control, str)
    ]
    yaw_gains = parse_csv_values(args.yaw_gains, float)

    rows = []
    for radius, duration, use_yaw_control, yaw_gain in itertools.product(
        radii, durations, yaw_controls, yaw_gains
    ):
        config = {
            "radius": radius,
            "duration": duration,
            "use_yaw_control": use_yaw_control,
            "yaw_gain": yaw_gain,
            "position_gain_x": args.position_gain_x,
            "position_gain_y": args.position_gain_y,
            "max_joint_velocity_rad_s": args.max_joint_velocity_rad_s,
        }
        print("=== sweep", config, "===")
        row = run_one(repo_root, args, config)
        rows.append(row)
        write_rows(args.summary_csv, rows)

    write_rows(args.summary_csv, rows)
    print("summary_csv:", args.summary_csv)


if __name__ == "__main__":
    main()
