#!/usr/bin/python3

import argparse
import csv
import json
import math
import os
import xml.etree.ElementTree as ET
from bisect import bisect_left
from pathlib import Path

from PIL import Image, ImageDraw
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message


RIGHT_JOINTS = ("joint1_R", "joint2_R", "joint3_R")
POSE_TOPICS = {
    "base": "/pfr/base_pose",
    "raw_base": "/vrpn_mocap/PFR_Arm/pose",
}
TWIST_TOPICS = {
    "base_twist": "/debug/base_twist_estimated",
}
JOINT_TOPICS = (
    "/pfr_state_estimator/right/current_joint_states",
    "/joint_states",
)


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def normalize_quaternion(q):
    norm = math.sqrt(sum(value * value for value in q))
    if not math.isfinite(norm) or norm < 1.0e-12:
        return (0.0, 0.0, 0.0, 1.0)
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


def yaw_from_quaternion_xyzw(q):
    x, y, z, w = normalize_quaternion(q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def raw_mocap_to_world_planar(msg):
    p = msg.pose.position
    o = msg.pose.orientation
    transform_q = normalize_quaternion(quaternion_from_rpy(math.pi / 2.0, 0.0, 0.0))
    position = rotate_vector(transform_q, (p.x, p.y, p.z))
    world_q = multiply_quaternions(transform_q, (o.x, o.y, o.z, o.w))
    return (position[0], position[1], yaw_from_quaternion_xyzw(world_q))


def pose_to_planar(msg):
    p = msg.pose.position
    o = msg.pose.orientation
    return (p.x, p.y, yaw_from_quaternion_xyzw((o.x, o.y, o.z, o.w)))


def twist_to_planar(msg):
    return (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)


def parse_xyz(raw):
    values = [float(value) for value in raw.split()]
    while len(values) < 3:
        values.append(0.0)
    return values


def load_planar_arm(urdf_path):
    root = ET.parse(urdf_path).getroot()
    origins = []
    axis_signs = []
    for name in RIGHT_JOINTS:
        joint = root.find(f"./joint[@name='{name}']")
        if joint is None:
            raise RuntimeError(f"joint '{name}' not found in {urdf_path}")
        origin = joint.find("origin")
        axis = joint.find("axis")
        xyz = parse_xyz(origin.attrib.get("xyz", "0 0 0")) if origin is not None else [0.0, 0.0, 0.0]
        axis_xyz = parse_xyz(axis.attrib.get("xyz", "0 0 1")) if axis is not None else [0.0, 0.0, 1.0]
        origins.append((xyz[0], xyz[1]))
        axis_signs.append(1.0 if axis_xyz[2] >= 0.0 else -1.0)
    return origins, axis_signs


def read_bag(source_bag):
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(source_bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    wanted = set(POSE_TOPICS.values()) | set(TWIST_TOPICS.values()) | set(JOINT_TOPICS)
    message_types = {
        topic: get_message(topic_type)
        for topic, topic_type in topic_types.items()
        if topic in wanted
    }

    base_samples = []
    raw_base_samples = []
    twist_samples = []
    joint_samples = []
    while reader.has_next():
        topic, data, bag_time_ns = reader.read_next()
        if topic not in message_types:
            continue
        msg = deserialize_message(data, message_types[topic])
        if topic == POSE_TOPICS["base"]:
            time_ns = stamp_ns(msg.header) or bag_time_ns
            base_samples.append((time_ns, pose_to_planar(msg)))
        elif topic == POSE_TOPICS["raw_base"]:
            time_ns = stamp_ns(msg.header) or bag_time_ns
            raw_base_samples.append((time_ns, raw_mocap_to_world_planar(msg)))
        elif topic == TWIST_TOPICS["base_twist"]:
            time_ns = stamp_ns(msg.header) or bag_time_ns
            twist_samples.append((time_ns, twist_to_planar(msg)))
        elif topic in JOINT_TOPICS:
            names = list(msg.name)
            positions = list(msg.position)
            if all(name in names for name in RIGHT_JOINTS):
                values = [positions[names.index(name)] for name in RIGHT_JOINTS]
                time_ns = stamp_ns(msg.header) or bag_time_ns
                joint_samples.append((time_ns, values))

    base_source = POSE_TOPICS["base"] if base_samples else POSE_TOPICS["raw_base"]
    base = base_samples if base_samples else raw_base_samples
    if len(base) < 2:
        raise RuntimeError("source bag must contain /pfr/base_pose or /vrpn_mocap/PFR_Arm/pose")
    if not joint_samples:
        raise RuntimeError("source bag must contain right-arm joint states")
    base.sort(key=lambda item: item[0])
    twist_samples.sort(key=lambda item: item[0])
    joint_samples.sort(key=lambda item: item[0])
    return base, twist_samples, joint_samples, base_source


def unwrap_base_yaw(samples):
    if not samples:
        return samples
    result = []
    previous = samples[0][1][2]
    offset = 0.0
    for time_ns, (x, y, yaw) in samples:
        delta = yaw + offset - previous
        if delta > math.pi:
            offset -= 2.0 * math.pi
        elif delta < -math.pi:
            offset += 2.0 * math.pi
        unwrapped = yaw + offset
        result.append((time_ns, (x, y, unwrapped)))
        previous = unwrapped
    return result


def interp_scalar(a, b, ratio):
    return a + ratio * (b - a)


def interpolate(samples, time_ns):
    if time_ns <= samples[0][0]:
        return samples[0][1]
    if time_ns >= samples[-1][0]:
        return samples[-1][1]
    index = bisect_left([item[0] for item in samples], time_ns)
    t0, v0 = samples[index - 1]
    t1, v1 = samples[index]
    ratio = (time_ns - t0) / (t1 - t0)
    return tuple(interp_scalar(v0[i], v1[i], ratio) for i in range(len(v0)))


def nearest(samples, time_ns):
    index = bisect_left([item[0] for item in samples], time_ns)
    candidates = []
    if index < len(samples):
        candidates.append(samples[index])
    if index > 0:
        candidates.append(samples[index - 1])
    return min(candidates, key=lambda item: abs(item[0] - time_ns))[1]


def base_velocity_from_pose(base_samples, time_ns, window_s):
    window_ns = int(max(0.0, window_s) * 1_000_000_000)
    if window_ns > 0:
        half_window_ns = max(1, window_ns // 2)
        t0 = max(base_samples[0][0], time_ns - half_window_ns)
        t1 = min(base_samples[-1][0], time_ns + half_window_ns)
        if t1 > t0:
            p0 = interpolate(base_samples, t0)
            p1 = interpolate(base_samples, t1)
            dt = max((t1 - t0) * 1.0e-9, 1.0e-9)
            return ((p1[0] - p0[0]) / dt, (p1[1] - p0[1]) / dt, (p1[2] - p0[2]) / dt)

    if time_ns <= base_samples[0][0]:
        i0, i1 = 0, 1
    elif time_ns >= base_samples[-1][0]:
        i0, i1 = len(base_samples) - 2, len(base_samples) - 1
    else:
        index = bisect_left([item[0] for item in base_samples], time_ns)
        i0, i1 = max(0, index - 1), min(len(base_samples) - 1, index)
        if i0 == i1:
            i1 = min(len(base_samples) - 1, i0 + 1)
    t0, p0 = base_samples[i0]
    t1, p1 = base_samples[i1]
    dt = max((t1 - t0) * 1.0e-9, 1.0e-9)
    return ((p1[0] - p0[0]) / dt, (p1[1] - p0[1]) / dt, (p1[2] - p0[2]) / dt)


def base_velocity(base_samples, twist_samples, time_ns, window_s):
    if twist_samples:
        return interpolate(twist_samples, time_ns)
    return base_velocity_from_pose(base_samples, time_ns, window_s)


def rotate2(yaw, point):
    x, y = point
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (c * x - s * y, s * x + c * y)


def add2(a, b):
    return (a[0] + b[0], a[1] + b[1])


def fk_and_jacobian(base_pose, q, origins, axis_signs):
    base_x, base_y, base_yaw = base_pose
    joint_positions = []
    position = (base_x, base_y)
    yaw = base_yaw

    position = add2(position, rotate2(yaw, origins[0]))
    joint_positions.append(position)
    yaw += axis_signs[0] * q[0]

    position = add2(position, rotate2(yaw, origins[1]))
    joint_positions.append(position)
    yaw += axis_signs[1] * q[1]

    position = add2(position, rotate2(yaw, origins[2]))
    joint_positions.append(position)
    yaw += axis_signs[2] * q[2]

    ee = (position[0], position[1], wrap(yaw))
    jacobian = []
    for joint_position, axis_sign in zip(joint_positions, axis_signs):
        rx = ee[0] - joint_position[0]
        ry = ee[1] - joint_position[1]
        jacobian.append((-axis_sign * ry, axis_sign * rx, axis_sign))
    # Return rows [vx, vy, wz].
    return ee, [
        [jacobian[0][0], jacobian[1][0], jacobian[2][0]],
        [jacobian[0][1], jacobian[1][1], jacobian[2][1]],
        [jacobian[0][2], jacobian[1][2], jacobian[2][2]],
    ]


def solve_3x3(matrix, vector):
    a = [row[:] + [value] for row, value in zip(matrix, vector)]
    for pivot in range(3):
        best = max(range(pivot, 3), key=lambda row: abs(a[row][pivot]))
        if abs(a[best][pivot]) < 1.0e-12:
            return [0.0, 0.0, 0.0]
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


def damped_pinv_apply(jacobian, vector, damping):
    jj_t = [[0.0 for _ in range(3)] for _ in range(3)]
    for row in range(3):
        for col in range(3):
            jj_t[row][col] = sum(jacobian[row][k] * jacobian[col][k] for k in range(3))
            if row == col:
                jj_t[row][col] += damping * damping
    y = solve_3x3(jj_t, vector)
    return [sum(jacobian[row][col] * y[row] for row in range(3)) for col in range(3)]


def mat_vec(matrix, vector):
    return [sum(matrix[row][col] * vector[col] for col in range(3)) for row in range(3)]


def clamp(value, limit):
    return max(-limit, min(limit, value))


def quintic(elapsed, duration):
    tau = max(0.0, min(1.0, elapsed / duration))
    tau2 = tau * tau
    tau3 = tau2 * tau
    tau4 = tau3 * tau
    tau5 = tau4 * tau
    return (
        10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5,
        (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration,
    )


def constant_velocity(elapsed, duration):
    tau = max(0.0, min(1.0, elapsed / duration))
    return tau, (1.0 / duration if 0.0 < tau < 1.0 else 0.0)


def reference(start_ee, radius, duration, elapsed, scaling_type):
    scale = constant_velocity(elapsed, duration) if scaling_type == "constant_velocity" else quintic(elapsed, duration)
    s, sdot = scale
    phase = 2.0 * math.pi * s
    phase_rate = 2.0 * math.pi * sdot
    x0, y0, yaw0 = start_ee
    return {
        "x": x0 + radius * (math.cos(phase) - 1.0),
        "y": y0 + radius * math.sin(phase),
        "yaw": yaw0,
        "vx": -radius * math.sin(phase) * phase_rate,
        "vy": radius * math.cos(phase) * phase_rate,
        "wz": 0.0,
        "phase": phase,
        "cx": x0 - radius,
        "cy": y0,
    }


def qdot_step_max(rows):
    result = 0.0
    previous = None
    for row in rows:
        qdot = [row["qdot1"], row["qdot2"], row["qdot3"]]
        if previous is not None:
            result = max(result, max(abs(qdot[i] - previous[i]) for i in range(3)))
        previous = qdot
    return result


def qdot_abs_max(rows):
    if not rows:
        return None
    return max(max(abs(row[f"qdot{i}"]) for i in (1, 2, 3)) for row in rows)


def simulate_mode(mode, base_samples, twist_samples, start_time_ns, q0, origins, axis_signs, args):
    dt_ns = int(args.dt_s * 1_000_000_000)
    steps = int(args.circle_duration_s / args.dt_s) + 1
    q = q0[:]
    base0 = interpolate(base_samples, start_time_ns)
    start_ee, _ = fk_and_jacobian(base0, q0, origins, axis_signs)
    rows = []
    residual_norms = []
    saturation_count = 0

    for step in range(steps):
        time_ns = start_time_ns + step * dt_ns
        elapsed = step * args.dt_s
        base_pose = interpolate(base_samples, time_ns)
        base_twist = base_velocity(base_samples, twist_samples, time_ns, args.base_twist_window_s)
        ee, jacobian = fk_and_jacobian(base_pose, q, origins, axis_signs)
        ref = reference(
            start_ee, args.circle_radius_m, args.circle_duration_s,
            elapsed, args.trajectory_time_scaling_type)

        error = [ref["x"] - ee[0], ref["y"] - ee[1], wrap(ref["yaw"] - ee[2])]
        if not args.use_yaw_control:
            error[2] = 0.0
        v_cmd = [
            ref["vx"] + args.position_gain_x * error[0],
            ref["vy"] + args.position_gain_y * error[1],
            ref["wz"] + args.yaw_gain * error[2] if args.use_yaw_control else 0.0,
        ]

        rx = ee[0] - base_pose[0]
        ry = ee[1] - base_pose[1]
        base_component = [
            base_twist[0] - base_twist[2] * ry,
            base_twist[1] + base_twist[2] * rx,
            base_twist[2],
        ]
        if not args.use_yaw_control:
            base_component[2] = 0.0

        ik_rhs = v_cmd if mode == "fixed" else [v_cmd[i] - base_component[i] for i in range(3)]
        qdot_unsat = damped_pinv_apply(jacobian, ik_rhs, args.damping)
        qdot = [clamp(value, args.max_joint_velocity_rad_s) for value in qdot_unsat]
        saturated = any(abs(qdot[i] - qdot_unsat[i]) > 1.0e-9 for i in range(3))
        saturation_count += 1 if saturated else 0

        arm_component = mat_vec(jacobian, qdot)
        residual = [v_cmd[i] - (base_component[i] + arm_component[i]) for i in range(3)]
        residual_norms.append(math.sqrt(sum(value * value for value in residual)))

        radial_error = abs(math.hypot(ee[0] - ref["cx"], ee[1] - ref["cy"]) - args.circle_radius_m)
        position_error = math.hypot(error[0], error[1])
        rows.append({
            "t": elapsed,
            "time_s": elapsed,
            "base_x": base_pose[0],
            "base_y": base_pose[1],
            "base_yaw": wrap(base_pose[2]),
            "base_vx": base_twist[0],
            "base_vy": base_twist[1],
            "base_wz": base_twist[2],
            "ref_x": ref["x"],
            "ref_y": ref["y"],
            "ref_yaw": ref["yaw"],
            "ee_x": ee[0],
            "ee_y": ee[1],
            "ee_yaw": ee[2],
            "position_error": position_error,
            "radial_error": radial_error,
            "q1": q[0],
            "q2": q[1],
            "q3": q[2],
            "qdot1": qdot[0],
            "qdot2": qdot[1],
            "qdot3": qdot[2],
            "saturated": saturated,
            "residual_norm": residual_norms[-1],
        })
        for i in range(3):
            q[i] += qdot[i] * args.dt_s
    return rows, {
        "rms_position_error": rms([row["position_error"] for row in rows]),
        "max_position_error": max(row["position_error"] for row in rows),
        "rms_radial_error": rms([row["radial_error"] for row in rows]),
        "saturation_ratio": saturation_count / len(rows),
        "residual_world_rms": rms(residual_norms),
        "qdot_abs_max": qdot_abs_max(rows),
        "qdot_sample_step_max": qdot_step_max(rows),
    }


def rms(values):
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else None


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def reduction_ratio(fixed, comp):
    return (fixed - comp) / fixed if fixed and fixed > 0.0 else None


def value_range(series_list):
    values = [value for series in series_list for value in series if math.isfinite(value)]
    if not values:
        return (0.0, 1.0)
    lo = min(values)
    hi = max(values)
    if abs(hi - lo) < 1.0e-12:
        return (lo - 0.5, hi + 0.5)
    pad = 0.08 * (hi - lo)
    return lo - pad, hi + pad


def draw_plot(path, series, title, xlabel="", ylabel="", width=1000, height=650):
    image = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(image)
    margin_l, margin_r, margin_t, margin_b = 90, 30, 50, 70
    plot_w = width - margin_l - margin_r
    plot_h = height - margin_t - margin_b
    all_x = [[point[0] for point in item["points"]] for item in series]
    all_y = [[point[1] for point in item["points"]] for item in series]
    xmin, xmax = value_range(all_x)
    ymin, ymax = value_range(all_y)

    def sx(x):
        return margin_l + (x - xmin) / (xmax - xmin) * plot_w

    def sy(y):
        return margin_t + plot_h - (y - ymin) / (ymax - ymin) * plot_h

    draw.rectangle((margin_l, margin_t, margin_l + plot_w, margin_t + plot_h), outline=(40, 40, 40))
    draw.text((margin_l, 15), title, fill=(0, 0, 0))
    draw.text((margin_l + plot_w / 2 - 30, height - 35), xlabel, fill=(0, 0, 0))
    draw.text((10, margin_t + plot_h / 2), ylabel, fill=(0, 0, 0))

    for i in range(6):
        x = margin_l + i * plot_w / 5
        y = margin_t + i * plot_h / 5
        draw.line((x, margin_t, x, margin_t + plot_h), fill=(230, 230, 230))
        draw.line((margin_l, y, margin_l + plot_w, y), fill=(230, 230, 230))
    legend_x = margin_l + 10
    legend_y = margin_t + 10
    for item in series:
        points = [(sx(x), sy(y)) for x, y in item["points"]]
        if len(points) > 1:
            draw.line(points, fill=item["color"], width=item.get("width", 2))
        draw.line((legend_x, legend_y + 6, legend_x + 28, legend_y + 6), fill=item["color"], width=3)
        draw.text((legend_x + 35, legend_y), item["label"], fill=(0, 0, 0))
        legend_y += 20
    path.parent.mkdir(parents=True, exist_ok=True)
    image.save(path)


def make_plots(output_dir, fixed_rows, comp_rows):
    draw_plot(
        output_dir / "ee_xy_tracking_comparison.png",
        [
            {"label": "reference", "color": (0, 0, 0), "points": [(r["ref_x"], r["ref_y"]) for r in fixed_rows]},
            {"label": "fixed", "color": (220, 60, 40), "points": [(r["ee_x"], r["ee_y"]) for r in fixed_rows]},
            {"label": "compensation", "color": (40, 90, 220), "points": [(r["ee_x"], r["ee_y"]) for r in comp_rows]},
        ],
        "EE XY Tracking", "world x [m]", "world y [m]")
    draw_plot(
        output_dir / "position_error_comparison.png",
        [
            {"label": "fixed", "color": (220, 60, 40), "points": [(r["time_s"], r["position_error"]) for r in fixed_rows]},
            {"label": "compensation", "color": (40, 90, 220), "points": [(r["time_s"], r["position_error"]) for r in comp_rows]},
        ],
        "Position Error", "time [s]", "error [m]")
    draw_plot(
        output_dir / "radial_error_comparison.png",
        [
            {"label": "fixed", "color": (220, 60, 40), "points": [(r["time_s"], r["radial_error"]) for r in fixed_rows]},
            {"label": "compensation", "color": (40, 90, 220), "points": [(r["time_s"], r["radial_error"]) for r in comp_rows]},
        ],
        "Radial Error", "time [s]", "error [m]")
    draw_plot(
        output_dir / "qdot_comparison.png",
        [
            {"label": "fixed qdot1", "color": (220, 60, 40), "points": [(r["time_s"], r["qdot1"]) for r in fixed_rows]},
            {"label": "comp qdot1", "color": (40, 90, 220), "points": [(r["time_s"], r["qdot1"]) for r in comp_rows]},
            {"label": "fixed qdot2", "color": (240, 150, 40), "points": [(r["time_s"], r["qdot2"]) for r in fixed_rows]},
            {"label": "comp qdot2", "color": (40, 160, 90), "points": [(r["time_s"], r["qdot2"]) for r in comp_rows]},
            {"label": "fixed qdot3", "color": (120, 70, 180), "points": [(r["time_s"], r["qdot3"]) for r in fixed_rows]},
            {"label": "comp qdot3", "color": (20, 150, 170), "points": [(r["time_s"], r["qdot3"]) for r in comp_rows]},
        ],
        "Joint Velocity Comparison", "time [s]", "qdot [rad/s]")
    draw_plot(
        output_dir / "base_motion.png",
        [
            {"label": "base x", "color": (220, 60, 40), "points": [(r["time_s"], r["base_x"]) for r in fixed_rows]},
            {"label": "base y", "color": (40, 90, 220), "points": [(r["time_s"], r["base_y"]) for r in fixed_rows]},
            {"label": "base yaw", "color": (40, 160, 90), "points": [(r["time_s"], r["base_yaw"]) for r in fixed_rows]},
        ],
        "External Base Motion Replay", "time [s]", "pose")


def main():
    parser = argparse.ArgumentParser(
        description="Kinematic replay simulation comparing fixed-base and base-compensation IK."
    )
    parser.add_argument("--source-bag", type=Path, required=True)
    parser.add_argument("--urdf-path", type=Path, default=Path("install/PFR_Arm2/share/PFR_Arm2/PFR_Arm2.urdf"))
    parser.add_argument("--circle-radius-m", type=float, default=0.03)
    parser.add_argument("--circle-duration-s", type=float, default=60.0)
    parser.add_argument("--trajectory-time-scaling-type", choices=("quintic", "constant_velocity"), default="quintic")
    parser.add_argument("--use-yaw-control", default="false")
    parser.add_argument("--yaw-gain", type=float, default=0.1)
    parser.add_argument("--position-gain-x", type=float, default=0.5)
    parser.add_argument("--position-gain-y", type=float, default=0.5)
    parser.add_argument("--max-joint-velocity-rad-s", type=float, default=0.5)
    parser.add_argument("--damping", type=float, default=0.05)
    parser.add_argument("--dt-s", type=float, default=0.02)
    parser.add_argument(
        "--base-twist-window-s",
        type=float,
        default=0.2,
        help="Finite-difference window used only when /debug/base_twist_estimated is absent.",
    )
    parser.add_argument("--output-dir", type=Path, default=Path("results/simulation_fixed_vs_compensation"))
    args = parser.parse_args()
    args.use_yaw_control = str(args.use_yaw_control).lower() in ("true", "1", "yes", "on")

    origins, axis_signs = load_planar_arm(args.urdf_path)
    base_samples, twist_samples, joint_samples, base_source = read_bag(args.source_bag)
    base_samples = unwrap_base_yaw(base_samples)
    start_time_ns = max(base_samples[0][0], joint_samples[0][0])
    q0 = list(nearest(joint_samples, start_time_ns))
    base_velocity_source = (
        TWIST_TOPICS["base_twist"] if twist_samples else f"{base_source} finite difference"
    )
    replay_end_time_ns = min(base_samples[-1][0], joint_samples[-1][0])
    if twist_samples:
        replay_end_time_ns = min(replay_end_time_ns, twist_samples[-1][0])
    available_replay_duration_s = max(0.0, (replay_end_time_ns - start_time_ns) * 1.0e-9)
    warnings = []
    if args.circle_duration_s > available_replay_duration_s:
        warnings.append(
            "circle_duration_s exceeds available source bag replay duration; "
            "base/joint samples are clamped after the bag ends"
        )
        print(f"WARNING: {warnings[-1]} ({args.circle_duration_s:.3f}s > {available_replay_duration_s:.3f}s)")

    fixed_rows, fixed_summary = simulate_mode(
        "fixed", base_samples, twist_samples, start_time_ns, q0, origins, axis_signs, args)
    comp_rows, comp_summary = simulate_mode(
        "compensation", base_samples, twist_samples, start_time_ns, q0, origins, axis_signs, args)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_csv(args.output_dir / "fixed_trajectory.csv", fixed_rows)
    write_csv(args.output_dir / "compensation_trajectory.csv", comp_rows)
    make_plots(args.output_dir, fixed_rows, comp_rows)

    summary = {
        "assumptions": {
            "simulation_type": "kinematic_replay",
            "base_motion": "external replay from /pfr/base_pose or transformed /vrpn_mocap/PFR_Arm/pose",
            "base_dynamics": "not simulated",
            "base_pose_source": base_source,
            "base_velocity_source": base_velocity_source,
            "available_replay_duration_s": available_replay_duration_s,
            "kinematics": "planar 3R model parsed from URDF joint origins/axes, EE frame joint3_R",
            "v_base_meas": "known exogenous base velocity, not solved as an IK unknown",
        },
        "parameters": {
            "circle_radius_m": args.circle_radius_m,
            "circle_duration_s": args.circle_duration_s,
            "trajectory_time_scaling_type": args.trajectory_time_scaling_type,
            "use_yaw_control": args.use_yaw_control,
            "yaw_gain": args.yaw_gain,
            "position_gain_x": args.position_gain_x,
            "position_gain_y": args.position_gain_y,
            "max_joint_velocity_rad_s": args.max_joint_velocity_rad_s,
            "damping": args.damping,
            "dt_s": args.dt_s,
            "base_twist_window_s": args.base_twist_window_s,
        },
        "fixed_base_ik": {
            "rms_position_error_m": fixed_summary["rms_position_error"],
            "max_position_error_m": fixed_summary["max_position_error"],
            "rms_radial_error_m": fixed_summary["rms_radial_error"],
            "saturation_ratio": fixed_summary["saturation_ratio"],
            "qdot_abs_max_rad_s": fixed_summary["qdot_abs_max"],
            "qdot_sample_step_max_rad_s": fixed_summary["qdot_sample_step_max"],
        },
        "base_compensation_ik": {
            "rms_position_error_m": comp_summary["rms_position_error"],
            "max_position_error_m": comp_summary["max_position_error"],
            "rms_radial_error_m": comp_summary["rms_radial_error"],
            "saturation_ratio": comp_summary["saturation_ratio"],
            "qdot_abs_max_rad_s": comp_summary["qdot_abs_max"],
            "qdot_sample_step_max_rad_s": comp_summary["qdot_sample_step_max"],
        },
        "comparison": {
            "rms_position_error_reduction_ratio": reduction_ratio(
                fixed_summary["rms_position_error"], comp_summary["rms_position_error"]),
            "radial_error_reduction_ratio": reduction_ratio(
                fixed_summary["rms_radial_error"], comp_summary["rms_radial_error"]),
            "residual_fixed_world_rms": fixed_summary["residual_world_rms"],
            "residual_comp_world_rms": comp_summary["residual_world_rms"],
            "base_compensation_position_error_smaller": (
                comp_summary["rms_position_error"] < fixed_summary["rms_position_error"]),
            "base_compensation_radial_error_smaller": (
                comp_summary["rms_radial_error"] < fixed_summary["rms_radial_error"]),
        },
        "warnings": warnings,
    }
    with open(args.output_dir / "comparison_summary.json", "w") as summary_file:
        json.dump(summary, summary_file, indent=2, sort_keys=True)
    print(json.dumps(summary, indent=2, sort_keys=True))
    print("output_dir:", args.output_dir)


if __name__ == "__main__":
    main()
