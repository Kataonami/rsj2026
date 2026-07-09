#!/usr/bin/python3

import argparse
import csv
import json
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message


POSE_TOPICS = {
    "ee": "/current_ee_pose_R",
    "ref": "/high_level/right/ee_pose_ref",
    "base": "/pfr/base_pose",
    "raw_base": "/vrpn_mocap/PFR_Arm/pose",
}
TWIST_TOPICS = {
    "ref_twist": "/high_level/right/ee_twist_ref",
    "base_twist": "/debug/base_twist_estimated",
}
ARRAY_TOPICS = {
    "qdot_fixed": "/debug/qdot_fixed_base_ik",
    "qdot_comp": "/debug/qdot_base_compensation_ik",
    "base_component": "/debug/ee_velocity_base_component",
    "arm_component_fixed": "/debug/ee_velocity_arm_component_fixed",
    "arm_component_comp": "/debug/ee_velocity_arm_component",
    "velocity_command": "/debug/ee_velocity_command_2d",
    "tracking_error": "/debug/ee_tracking_error_2d",
    "reference_jump": "/debug/ee_reference_jump",
    "dxl_commands": "/dxl_velocity_controller/commands",
}


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def yaw_from_quaternion(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if norm < 1.0e-9 or not math.isfinite(norm):
        return 0.0
    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def nearest(samples, target_ns, max_dt_ns):
    if not samples:
        return None
    lo = 0
    hi = len(samples)
    while lo < hi:
        mid = (lo + hi) // 2
        if samples[mid][0] < target_ns:
            lo = mid + 1
        else:
            hi = mid
    candidates = []
    if lo < len(samples):
        candidates.append(samples[lo])
    if lo > 0:
        candidates.append(samples[lo - 1])
    best = min(candidates, key=lambda item: abs(item[0] - target_ns))
    return best if abs(best[0] - target_ns) <= max_dt_ns else None


def norm(values):
    return math.sqrt(sum(value * value for value in values))


def is_number(value):
    return isinstance(value, (float, int)) and math.isfinite(value)


def get3(item):
    if item is None:
        return ["", "", ""]
    values = item[1]
    if len(values) < 3:
        return ["", "", ""]
    return [values[0], values[1], values[2]]


def finite_numbers(values):
    return [value for value in values if is_number(value)]


def valid3(values):
    return len(values) >= 3 and all(is_number(value) for value in values[:3])


def array3_samples(samples):
    return [(time_ns, values[:3]) for time_ns, values in samples if valid3(values)]


def data_length_distribution(samples):
    distribution = {}
    for _, values in samples:
        length = len(values)
        distribution[str(length)] = distribution.get(str(length), 0) + 1
    return distribution


def array_topic_summary(arrays):
    return {
        ARRAY_TOPICS[key]: {
            "samples": len(samples),
            "data_length_distribution": data_length_distribution(samples),
        }
        for key, samples in arrays.items()
    }


def solve_3x3(matrix, vector):
    a = [row[:] + [value] for row, value in zip(matrix, vector)]
    for pivot in range(3):
        best = max(range(pivot, 3), key=lambda row: abs(a[row][pivot]))
        if abs(a[best][pivot]) < 1.0e-12:
            return None
        a[pivot], a[best] = a[best], a[pivot]
        scale = a[pivot][pivot]
        for col in range(pivot, 4):
            a[pivot][col] /= scale
        for row in range(3):
            if row == pivot:
                continue
            factor = a[row][pivot]
            for col in range(pivot, 4):
                a[row][col] -= factor * a[pivot][col]
    return [a[row][3] for row in range(3)]


def estimate_circle(ref_samples):
    if len(ref_samples) < 3:
        return None
    normal = [[0.0 for _ in range(3)] for _ in range(3)]
    rhs = [0.0, 0.0, 0.0]
    for _, ref in ref_samples:
        x = ref.pose.position.x
        y = ref.pose.position.y
        row = [x, y, 1.0]
        target = -(x * x + y * y)
        for i in range(3):
            rhs[i] += row[i] * target
            for j in range(3):
                normal[i][j] += row[i] * row[j]
    solution = solve_3x3(normal, rhs)
    if solution is None:
        return None
    d, e, f = solution
    cx = -0.5 * d
    cy = -0.5 * e
    radius_sq = cx * cx + cy * cy - f
    if radius_sq <= 0.0:
        return None
    return cx, cy, math.sqrt(radius_sq)


def transform_raw_base(msg):
    return msg.pose.position.x, -msg.pose.position.z, yaw_from_quaternion(msg.pose.orientation)


def read_bag(bag_path):
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    wanted = set(POSE_TOPICS.values()) | set(TWIST_TOPICS.values()) | set(ARRAY_TOPICS.values())
    message_types = {
        topic: get_message(topic_type)
        for topic, topic_type in topic_types.items()
        if topic in wanted
    }

    poses = {key: [] for key in POSE_TOPICS}
    twists = {key: [] for key in TWIST_TOPICS}
    arrays = {key: [] for key in ARRAY_TOPICS}
    frame_ids = {key: set() for key in POSE_TOPICS | TWIST_TOPICS}
    topic_counts = {topic: 0 for topic in wanted}

    while reader.has_next():
        topic, data, bag_time_ns = reader.read_next()
        if topic not in message_types:
            continue
        topic_counts[topic] = topic_counts.get(topic, 0) + 1
        msg = deserialize_message(data, message_types[topic])
        for key, expected_topic in POSE_TOPICS.items():
            if topic == expected_topic:
                time_ns = stamp_ns(msg.header) or bag_time_ns
                poses[key].append((time_ns, msg))
                frame_ids[key].add(msg.header.frame_id)
        for key, expected_topic in TWIST_TOPICS.items():
            if topic == expected_topic:
                time_ns = stamp_ns(msg.header) or bag_time_ns
                twists[key].append((time_ns, msg))
                frame_ids[key].add(msg.header.frame_id)
        for key, expected_topic in ARRAY_TOPICS.items():
            if topic == expected_topic:
                arrays[key].append((bag_time_ns, [float(value) for value in msg.data]))

    return poses, twists, arrays, frame_ids, topic_counts


def compute_rows(poses, twists, arrays, max_pair_dt_s, max_joint_velocity):
    max_dt_ns = int(max_pair_dt_s * 1_000_000_000)
    rows = []
    ee_samples = poses["ee"]
    ref_samples = poses["ref"]
    base_samples = poses["base"] if poses["base"] else poses["raw_base"]
    if not ee_samples or not ref_samples:
        return rows

    circle = estimate_circle(ref_samples)
    for time_ns, ee in ee_samples:
        ref_item = nearest(ref_samples, time_ns, max_dt_ns)
        if ref_item is None:
            continue
        _, ref = ref_item
        ex = ee.pose.position.x - ref.pose.position.x
        ey = ee.pose.position.y - ref.pose.position.y
        yaw_error = wrap(yaw_from_quaternion(ee.pose.orientation) - yaw_from_quaternion(ref.pose.orientation))
        radial_error = ""
        if circle is not None:
            cx, cy, radius = circle
            radial_error = abs(math.hypot(ee.pose.position.x - cx, ee.pose.position.y - cy) - radius)

        base_x = base_y = base_yaw = ""
        base_item = nearest(base_samples, time_ns, max_dt_ns)
        if base_item is not None:
            _, base = base_item
            if poses["base"]:
                base_x = base.pose.position.x
                base_y = base.pose.position.y
                base_yaw = yaw_from_quaternion(base.pose.orientation)
            else:
                base_x, base_y, base_yaw = transform_raw_base(base)

        base_vx = base_vy = base_wz = ""
        base_twist_item = nearest(twists["base_twist"], time_ns, max_dt_ns)
        if base_twist_item is not None:
            _, base_twist = base_twist_item
            base_vx = base_twist.twist.linear.x
            base_vy = base_twist.twist.linear.y
            base_wz = base_twist.twist.angular.z

        qdot_fixed = get3(nearest(arrays["qdot_fixed"], time_ns, max_dt_ns))
        qdot_comp = get3(nearest(arrays["qdot_comp"], time_ns, max_dt_ns))
        base_component = get3(nearest(arrays["base_component"], time_ns, max_dt_ns))
        arm_fixed = get3(nearest(arrays["arm_component_fixed"], time_ns, max_dt_ns))
        arm_comp = get3(nearest(arrays["arm_component_comp"], time_ns, max_dt_ns))
        command = get3(nearest(arrays["velocity_command"], time_ns, max_dt_ns))
        tracking_error = get3(nearest(arrays["tracking_error"], time_ns, max_dt_ns))

        qdot_diff_norm = ""
        if all(value != "" for value in qdot_fixed + qdot_comp):
            qdot_diff_norm = norm([qdot_comp[i] - qdot_fixed[i] for i in range(3)])

        base_component_norm = ""
        if all(value != "" for value in base_component):
            base_component_norm = norm(base_component)

        saturation_fixed = ""
        if all(value != "" for value in qdot_fixed):
            saturation_fixed = any(abs(value) >= max_joint_velocity - 1.0e-9 for value in qdot_fixed)
        saturation_comp = ""
        if all(value != "" for value in qdot_comp):
            saturation_comp = any(abs(value) >= max_joint_velocity - 1.0e-9 for value in qdot_comp)
        qdot_identical_while_saturated = ""
        if qdot_diff_norm != "" and saturation_fixed != "" and saturation_comp != "":
            qdot_identical_while_saturated = (
                qdot_diff_norm < 1.0e-9 and saturation_fixed and saturation_comp
            )

        residual_fixed_world_norm = ""
        residual_comp_world_norm = ""
        if all(value != "" for value in command + base_component + arm_fixed):
            residual_fixed_world_norm = norm([
                command[i] - (base_component[i] + arm_fixed[i]) for i in range(3)
            ])
        if all(value != "" for value in command + base_component + arm_comp):
            residual_comp_world_norm = norm([
                command[i] - (base_component[i] + arm_comp[i]) for i in range(3)
            ])

        rows.append({
            "time": time_ns * 1.0e-9,
            "ee_error_x": ex,
            "ee_error_y": ey,
            "ee_error_xy": math.hypot(ex, ey),
            "ee_error_yaw": yaw_error,
            "base_x": base_x,
            "base_y": base_y,
            "base_yaw": base_yaw,
            "base_vx": base_vx,
            "base_vy": base_vy,
            "base_wz": base_wz,
            "qdot_fixed_1": qdot_fixed[0],
            "qdot_fixed_2": qdot_fixed[1],
            "qdot_fixed_3": qdot_fixed[2],
            "qdot_comp_1": qdot_comp[0],
            "qdot_comp_2": qdot_comp[1],
            "qdot_comp_3": qdot_comp[2],
            "qdot_diff_norm": qdot_diff_norm,
            "base_component_vx": base_component[0],
            "base_component_vy": base_component[1],
            "base_component_wz": base_component[2],
            "base_component_norm": base_component_norm,
            "tracking_error_xy": math.hypot(tracking_error[0], tracking_error[1])
            if tracking_error[0] != "" and tracking_error[1] != "" else "",
            "tracking_error_yaw": tracking_error[2],
            "radial_error": radial_error,
            "saturation_fixed": saturation_fixed,
            "saturation_comp": saturation_comp,
            "qdot_identical_while_saturated": qdot_identical_while_saturated,
            "residual_fixed_world_norm": residual_fixed_world_norm,
            "residual_comp_world_norm": residual_comp_world_norm,
        })
    return rows


def rms(values):
    values = finite_numbers(values)
    if not values:
        return None
    return math.sqrt(sum(value * value for value in values) / len(values))


def mean(values):
    values = finite_numbers(values)
    if not values:
        return None
    return sum(values) / len(values)


def ratio_true(values):
    filtered = [value for value in values if value is not None and value != ""]
    if not filtered:
        return None
    return sum(1 for value in filtered if value) / len(filtered)


def debug_array_metrics(arrays, max_pair_dt_s, max_joint_velocity):
    max_dt_ns = int(max_pair_dt_s * 1_000_000_000)
    qdot_fixed_samples = array3_samples(arrays["qdot_fixed"])
    qdot_comp_samples = array3_samples(arrays["qdot_comp"])
    base_component_samples = array3_samples(arrays["base_component"])
    arm_fixed_samples = array3_samples(arrays["arm_component_fixed"])
    arm_comp_samples = array3_samples(arrays["arm_component_comp"])
    command_samples = array3_samples(arrays["velocity_command"])

    qdot_fixed_norms = [norm(values) for _, values in qdot_fixed_samples]
    qdot_comp_norms = [norm(values) for _, values in qdot_comp_samples]
    base_component_norms = [norm(values) for _, values in base_component_samples]

    qdot_diff_norms = []
    qdot_identical_while_saturated = []
    saturation_fixed = []
    saturation_comp = []
    for time_ns, fixed in qdot_fixed_samples:
        comp_item = nearest(qdot_comp_samples, time_ns, max_dt_ns)
        if comp_item is None:
            continue
        comp = comp_item[1]
        fixed_saturated = any(abs(value) >= max_joint_velocity - 1.0e-9 for value in fixed)
        comp_saturated = any(abs(value) >= max_joint_velocity - 1.0e-9 for value in comp)
        diff_norm = norm([comp[index] - fixed[index] for index in range(3)])
        saturation_fixed.append(fixed_saturated)
        saturation_comp.append(comp_saturated)
        qdot_diff_norms.append(diff_norm)
        qdot_identical_while_saturated.append(
            diff_norm < 1.0e-9 and fixed_saturated and comp_saturated
        )

    residual_fixed_norms = []
    residual_comp_norms = []
    for time_ns, command in command_samples:
        base_item = nearest(base_component_samples, time_ns, max_dt_ns)
        arm_fixed_item = nearest(arm_fixed_samples, time_ns, max_dt_ns)
        arm_comp_item = nearest(arm_comp_samples, time_ns, max_dt_ns)
        if base_item is None:
            continue
        base_component = base_item[1]
        if arm_fixed_item is not None:
            arm_fixed = arm_fixed_item[1]
            residual_fixed_norms.append(norm([
                command[index] - (base_component[index] + arm_fixed[index])
                for index in range(3)
            ]))
        if arm_comp_item is not None:
            arm_comp = arm_comp_item[1]
            residual_comp_norms.append(norm([
                command[index] - (base_component[index] + arm_comp[index])
                for index in range(3)
            ]))

    return {
        "qdot_fixed_norm_mean": mean(qdot_fixed_norms),
        "qdot_comp_norm_mean": mean(qdot_comp_norms),
        "qdot_diff_norm_mean": mean(qdot_diff_norms),
        "base_component_norm_mean": mean(base_component_norms),
        "saturation_fixed_ratio": ratio_true(saturation_fixed),
        "saturation_comp_ratio": ratio_true(saturation_comp),
        "qdot_identical_while_saturated_ratio": ratio_true(qdot_identical_while_saturated),
        "residual_fixed_world_rms": rms(residual_fixed_norms),
        "residual_comp_world_rms": rms(residual_comp_norms),
        "debug_metric_pair_counts": {
            "qdot_fixed_comp_pairs": len(qdot_diff_norms),
            "residual_fixed_pairs": len(residual_fixed_norms),
            "residual_comp_pairs": len(residual_comp_norms),
        },
    }


def add_metric_warnings(summary, arrays):
    warnings = []
    metric_requirements = {
        "qdot_fixed_norm_mean": ["qdot_fixed"],
        "qdot_comp_norm_mean": ["qdot_comp"],
        "qdot_diff_norm_mean": ["qdot_fixed", "qdot_comp"],
        "base_component_norm_mean": ["base_component"],
        "saturation_fixed_ratio": ["qdot_fixed"],
        "saturation_comp_ratio": ["qdot_comp"],
        "residual_fixed_world_rms": ["velocity_command", "base_component", "arm_component_fixed"],
        "residual_comp_world_rms": ["velocity_command", "base_component", "arm_component_comp"],
    }
    for metric, required_keys in metric_requirements.items():
        if summary.get(metric) is not None:
            continue
        present = [key for key in required_keys if len(arrays.get(key, [])) > 0]
        if present:
            details = ", ".join(
                f"{ARRAY_TOPICS[key]} messages={len(arrays.get(key, []))}"
                for key in required_keys
            )
            warnings.append(f"{metric} is null although required topics have messages: {details}")
    summary["warnings"] = warnings


def summarize(rows, frame_ids, topic_counts, arrays, max_pair_dt_s, max_joint_velocity):
    summary = {
        "rows": len(rows),
        "topic_counts": topic_counts,
        "frame_ids": {key: sorted(value) for key, value in frame_ids.items() if value},
        "array_topics": array_topic_summary(arrays),
    }
    reference_jumps = [
        values for _, values in arrays.get("reference_jump", []) if len(values) >= 2
    ]
    if reference_jumps:
        summary["reference_jump_start_position_m"] = reference_jumps[0][0]
        summary["reference_jump_start_yaw_rad"] = reference_jumps[0][1]
        summary["reference_jump_max_position_m"] = max(abs(values[0]) for values in reference_jumps)
        summary["reference_jump_max_yaw_rad"] = max(abs(values[1]) for values in reference_jumps)
    else:
        summary["reference_jump_start_position_m"] = None
        summary["reference_jump_start_yaw_rad"] = None
        summary["reference_jump_max_position_m"] = None
        summary["reference_jump_max_yaw_rad"] = None

    summary.update(debug_array_metrics(arrays, max_pair_dt_s, max_joint_velocity))

    if not rows:
        add_metric_warnings(summary, arrays)
        summary["judgement"] = dry_run_judgement(summary)
        return summary
    summary.update({
        "rms_position_error_m": rms([row["ee_error_xy"] for row in rows]),
        "max_position_error_m": max(finite_numbers([row["ee_error_xy"] for row in rows]), default=None),
        "rms_radial_error_m": rms([row["radial_error"] for row in rows]),
        "rms_yaw_error_rad": rms([row["ee_error_yaw"] for row in rows]),
    })
    add_metric_warnings(summary, arrays)
    summary["judgement"] = dry_run_judgement(summary)
    return summary


def dry_run_judgement(summary):
    qdot_available = summary.get("topic_counts", {}).get(ARRAY_TOPICS["qdot_fixed"], 0) > 0 and \
        summary.get("topic_counts", {}).get(ARRAY_TOPICS["qdot_comp"], 0) > 0
    base_component_norm_mean = summary.get("base_component_norm_mean")
    qdot_diff_norm_mean = summary.get("qdot_diff_norm_mean")
    base_nonzero = base_component_norm_mean is not None and base_component_norm_mean > 1.0e-6
    qdot_diff = qdot_diff_norm_mean is not None and qdot_diff_norm_mean > 1.0e-6
    residual_fixed = summary.get("residual_fixed_world_rms")
    residual_comp = summary.get("residual_comp_world_rms")
    residual_better = (
        residual_fixed is not None and residual_comp is not None and residual_comp < residual_fixed
    )
    frame_ids = summary.get("frame_ids", {})
    frame_ok = all(
        frame_ids.get(key) == ["world"] for key in ("ee", "ref", "ref_twist", "base_twist")
    ) and (frame_ids.get("base") in (["world"], None) or "base" not in frame_ids)
    command_msgs = summary.get("topic_counts", {}).get(ARRAY_TOPICS["dxl_commands"], 0)
    identical_saturation_ratio = summary.get("qdot_identical_while_saturated_ratio")
    return {
        "qdot_fixed_and_qdot_comp_available": qdot_available,
        "compensation_term_nonzero": base_nonzero,
        "qdot_comp_differs_from_fixed": qdot_diff,
        "residual_comp_world_lt_residual_fixed_world": residual_better,
        "frame_consistency_ok": frame_ok,
        "qdot_fixed_and_comp_identical_due_to_saturation": (
            identical_saturation_ratio is not None and identical_saturation_ratio > 0.0
        ),
        "command_topic_messages_in_bag": command_msgs,
        "command_output_disabled_in_recorded_bag": command_msgs == 0,
    }


def write_csv(rows, output_path):
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(rows[0].keys()) if rows else ["time"])
        writer.writeheader()
        writer.writerows(rows)


def print_summary(summary):
    print("Dry-run IK comparison summary:")
    judgement = summary.get("judgement", dry_run_judgement(summary))
    for key, value in judgement.items():
        print(f"- {key}: {value}")
    for key in (
        "rows",
        "rms_position_error_m",
        "max_position_error_m",
        "rms_radial_error_m",
        "rms_yaw_error_rad",
        "reference_jump_start_position_m",
        "reference_jump_start_yaw_rad",
        "reference_jump_max_position_m",
        "reference_jump_max_yaw_rad",
        "qdot_fixed_norm_mean",
        "qdot_comp_norm_mean",
        "qdot_diff_norm_mean",
        "base_component_norm_mean",
        "saturation_fixed_ratio",
        "saturation_comp_ratio",
        "qdot_identical_while_saturated_ratio",
        "residual_fixed_world_rms",
        "residual_comp_world_rms",
    ):
        if key in summary:
            print(f"- {key}: {summary[key]}")
    pair_counts = summary.get("debug_metric_pair_counts")
    if pair_counts:
        print(f"- debug_metric_pair_counts: {pair_counts}")
    warnings = summary.get("warnings", [])
    for warning in warnings:
        print(f"WARNING: {warning}")


def evaluate_bag(bag_path, output_csv, max_pair_dt_s, max_joint_velocity):
    poses, twists, arrays, frame_ids, topic_counts = read_bag(bag_path)
    rows = compute_rows(poses, twists, arrays, max_pair_dt_s, max_joint_velocity)
    summary = summarize(rows, frame_ids, topic_counts, arrays, max_pair_dt_s, max_joint_velocity)
    write_csv(rows, output_csv)
    return rows, summary


def main():
    parser = argparse.ArgumentParser(
        description="Evaluate fixed-base and base-motion compensation IK debug topics from rosbag2."
    )
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--output-csv", type=Path, default=Path("ik_mode_evaluation.csv"))
    parser.add_argument("--summary-json", type=Path, default=None)
    parser.add_argument("--max-pair-dt-s", type=float, default=0.05)
    parser.add_argument("--max-joint-velocity-rad-s", type=float, default=0.1)
    args = parser.parse_args()

    _, summary = evaluate_bag(
        args.bag, args.output_csv, args.max_pair_dt_s, args.max_joint_velocity_rad_s
    )
    print_summary(summary)
    print("csv:", args.output_csv)
    if args.summary_json:
        args.summary_json.parent.mkdir(parents=True, exist_ok=True)
        with open(args.summary_json, "w") as summary_file:
            json.dump(summary, summary_file, indent=2, sort_keys=True)
        print("summary_json:", args.summary_json)


if __name__ == "__main__":
    main()
