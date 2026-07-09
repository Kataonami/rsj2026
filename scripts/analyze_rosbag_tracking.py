#!/usr/bin/python3

import argparse
import csv
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions


POSE_TOPICS = {
    "ee": "/current_ee_pose_R",
    "ref": "/high_level/right/ee_pose_ref",
    "base": "/pfr/base_pose",
    "raw_base": "/vrpn_mocap/PFR_Arm/pose",
}
TWIST_TOPICS = {
    "base_twist": "/debug/base_twist_estimated",
}
ARRAY_TOPICS = {
    "qdot_fixed": "/debug/qdot_fixed_base_ik",
    "qdot_comp": "/debug/qdot_base_compensation_ik",
    "base_component": "/debug/ee_velocity_base_component",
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


def nearest_before_or_after(samples, target_ns, max_dt_ns):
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
    if abs(best[0] - target_ns) > max_dt_ns:
        return None
    return best


def transform_yup_to_zup_pose(msg):
    # Same default as mocap_yup_to_world_planar.py: x'=x, y'=-z, z'=y.
    x = msg.pose.position.x
    y = -msg.pose.position.z
    yaw = yaw_from_quaternion(msg.pose.orientation)
    return x, y, yaw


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


def estimate_circle_from_refs(ref_samples):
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
    center_x = -0.5 * d
    center_y = -0.5 * e
    radius_sq = center_x * center_x + center_y * center_y - f
    if radius_sq <= 0.0:
        return None
    return center_x, center_y, math.sqrt(radius_sq)


def read_bag(bag_path):
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()
    }
    wanted_topics = set(POSE_TOPICS.values()) | set(TWIST_TOPICS.values()) | set(ARRAY_TOPICS.values())
    message_types = {}
    for topic, topic_type in topic_types.items():
        if topic not in wanted_topics:
            continue
        message_types[topic] = get_message(topic_type)

    poses = {key: [] for key in POSE_TOPICS}
    twists = {key: [] for key in TWIST_TOPICS}
    arrays = {key: [] for key in ARRAY_TOPICS}
    while reader.has_next():
        topic, data, bag_time_ns = reader.read_next()
        if topic not in message_types:
            continue
        msg = deserialize_message(data, message_types[topic])
        for key, expected_topic in POSE_TOPICS.items():
            if topic == expected_topic:
                time_ns = stamp_ns(msg.header) or bag_time_ns
                poses[key].append((time_ns, msg))
        for key, expected_topic in TWIST_TOPICS.items():
            if topic == expected_topic:
                time_ns = stamp_ns(msg.header) or bag_time_ns
                twists[key].append((time_ns, msg))
        for key, expected_topic in ARRAY_TOPICS.items():
            if topic == expected_topic:
                arrays[key].append((bag_time_ns, list(msg.data)))
    return poses, twists, arrays


def compute_rows(poses, twists, arrays, max_pair_dt_s):
    max_dt_ns = int(max_pair_dt_s * 1_000_000_000)
    rows = []
    ref_samples = poses["ref"]
    ee_samples = poses["ee"]
    base_samples = poses["base"] if poses["base"] else poses["raw_base"]

    if not ref_samples or not ee_samples:
        return rows

    circle = estimate_circle_from_refs(ref_samples)

    for time_ns, ee in ee_samples:
        ref_item = nearest_before_or_after(ref_samples, time_ns, max_dt_ns)
        if ref_item is None:
            continue
        _, ref = ref_item
        ex = ee.pose.position.x - ref.pose.position.x
        ey = ee.pose.position.y - ref.pose.position.y
        e_xy = math.hypot(ex, ey)
        yaw_error = wrap(yaw_from_quaternion(ee.pose.orientation) - yaw_from_quaternion(ref.pose.orientation))
        radial_error = ""
        if circle is not None:
            center_x, center_y, radius = circle
            radial_error = abs(math.hypot(ee.pose.position.x - center_x, ee.pose.position.y - center_y) - radius)

        base_x = base_y = base_yaw = ""
        base_item = nearest_before_or_after(base_samples, time_ns, max_dt_ns)
        if base_item is not None:
            _, base = base_item
            if poses["base"]:
                base_x = base.pose.position.x
                base_y = base.pose.position.y
                base_yaw = yaw_from_quaternion(base.pose.orientation)
            else:
                base_x, base_y, base_yaw = transform_yup_to_zup_pose(base)

        base_vx = base_vy = base_wz = ""
        twist_item = nearest_before_or_after(twists["base_twist"], time_ns, max_dt_ns)
        if twist_item is not None:
            _, twist = twist_item
            base_vx = twist.twist.linear.x
            base_vy = twist.twist.linear.y
            base_wz = twist.twist.angular.z

        qdot_fixed = nearest_before_or_after(arrays["qdot_fixed"], time_ns, max_dt_ns)
        qdot_comp = nearest_before_or_after(arrays["qdot_comp"], time_ns, max_dt_ns)
        base_component = nearest_before_or_after(arrays["base_component"], time_ns, max_dt_ns)
        rows.append({
            "time_s": time_ns * 1.0e-9,
            "ee_x": ee.pose.position.x,
            "ee_y": ee.pose.position.y,
            "ref_x": ref.pose.position.x,
            "ref_y": ref.pose.position.y,
            "error_x": ex,
            "error_y": ey,
            "error_xy": e_xy,
            "radial_error": radial_error,
            "yaw_error": yaw_error,
            "base_x": base_x,
            "base_y": base_y,
            "base_yaw": base_yaw,
            "base_vx": base_vx,
            "base_vy": base_vy,
            "base_wz": base_wz,
            "qdot_fixed": qdot_fixed[1] if qdot_fixed else "",
            "qdot_comp": qdot_comp[1] if qdot_comp else "",
            "ee_velocity_base_component": base_component[1] if base_component else "",
        })
    return rows


def summarize(rows):
    if not rows:
        return {}
    errors = [row["error_xy"] for row in rows]
    radial = [row["radial_error"] for row in rows if row["radial_error"] != ""]
    summary = {
        "tracking_error_rms_m": math.sqrt(sum(value * value for value in errors) / len(errors)),
        "tracking_error_max_m": max(errors),
    }
    if radial:
        summary["radial_error_rms_m"] = math.sqrt(sum(value * value for value in radial) / len(radial))
    return summary


def write_csv(rows, output_path):
    if not rows:
        return
    with open(output_path, "w", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def maybe_plot(rows, output_path):
    if not output_path:
        return
    import matplotlib.pyplot as plt

    times = [row["time_s"] - rows[0]["time_s"] for row in rows]
    errors = [row["error_xy"] for row in rows]
    plt.figure()
    plt.plot(times, errors)
    plt.xlabel("time [s]")
    plt.ylabel("EE xy tracking error [m]")
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(output_path)


def main():
    parser = argparse.ArgumentParser(description="Compute offline EE tracking metrics from a rosbag2 directory.")
    parser.add_argument("bag_path", type=Path)
    parser.add_argument("--output", type=Path, default=Path("rosbag_tracking_analysis.csv"))
    parser.add_argument("--plot", type=Path, default=None)
    parser.add_argument("--max-pair-dt-s", type=float, default=0.05)
    args = parser.parse_args()

    poses, twists, arrays = read_bag(args.bag_path)
    rows = compute_rows(poses, twists, arrays, args.max_pair_dt_s)
    write_csv(rows, args.output)
    maybe_plot(rows, args.plot)
    summary = summarize(rows)
    print("rows:", len(rows))
    for key, value in summary.items():
        print(f"{key}: {value:.6g}")
    print("csv:", args.output)
    if args.plot:
        print("plot:", args.plot)


if __name__ == "__main__":
    main()
