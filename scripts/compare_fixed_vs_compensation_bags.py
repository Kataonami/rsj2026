#!/usr/bin/python3

import argparse
import csv
import json
from pathlib import Path

from evaluate_ik_modes_from_rosbag_or_topics import evaluate_bag


def percent_reduction(before, after):
    if before == "" or after == "" or before == 0:
        return ""
    return 100.0 * (before - after) / before


def compact(summary):
    return {
        "rms_position_error_m": summary.get("rms_position_error_m", ""),
        "max_position_error_m": summary.get("max_position_error_m", ""),
        "rms_radial_error_m": summary.get("rms_radial_error_m", ""),
        "rms_yaw_error_rad": summary.get("rms_yaw_error_rad", ""),
        "saturation_fixed_ratio": summary.get("saturation_fixed_ratio", ""),
        "saturation_comp_ratio": summary.get("saturation_comp_ratio", ""),
        "residual_fixed_world_rms": summary.get("residual_fixed_world_rms", ""),
        "residual_comp_world_rms": summary.get("residual_comp_world_rms", ""),
        "rows": summary.get("rows", 0),
    }


def write_summary_csv(result, output_path):
    rows = []
    for mode in ("fixed_base", "base_compensation"):
        row = {"mode": mode}
        row.update(result[mode])
        rows.append(row)
    improvement = {"mode": "improvement_percent"}
    improvement.update(result["improvement_percent"])
    rows.append(improvement)

    with open(output_path, "w", newline="") as csv_file:
        fieldnames = sorted({key for row in rows for key in row.keys()})
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description="Compare fixed-base and base-compensation experiment bags.")
    parser.add_argument("--fixed-bag", type=Path, required=True)
    parser.add_argument("--comp-bag", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--max-pair-dt-s", type=float, default=0.05)
    parser.add_argument("--max-joint-velocity-rad-s", type=float, default=0.1)
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)
    _, fixed_summary = evaluate_bag(
        args.fixed_bag,
        args.output_dir / "fixed_base_timeseries.csv",
        args.max_pair_dt_s,
        args.max_joint_velocity_rad_s,
    )
    _, comp_summary = evaluate_bag(
        args.comp_bag,
        args.output_dir / "base_compensation_timeseries.csv",
        args.max_pair_dt_s,
        args.max_joint_velocity_rad_s,
    )

    fixed = compact(fixed_summary)
    comp = compact(comp_summary)
    improvement = {
        "rms_position_error_reduction": percent_reduction(
            fixed["rms_position_error_m"], comp["rms_position_error_m"]
        ),
        "radial_error_reduction": percent_reduction(
            fixed["rms_radial_error_m"], comp["rms_radial_error_m"]
        ),
        "max_error_reduction": percent_reduction(
            fixed["max_position_error_m"], comp["max_position_error_m"]
        ),
        "yaw_error_reduction": percent_reduction(
            fixed["rms_yaw_error_rad"], comp["rms_yaw_error_rad"]
        ),
    }
    result = {
        "fixed_base": fixed,
        "base_compensation": comp,
        "improvement_percent": improvement,
    }

    with open(args.output_dir / "comparison_summary.json", "w") as summary_file:
        json.dump(result, summary_file, indent=2, sort_keys=True)
    write_summary_csv(result, args.output_dir / "comparison_summary.csv")

    print("fixed_base:")
    for key, value in fixed.items():
        print(f"  {key}: {value}")
    print("base_compensation:")
    for key, value in comp.items():
        print(f"  {key}: {value}")
    print("improvement:")
    for key, value in improvement.items():
        print(f"  {key} [%]: {value}")
    print("output_dir:", args.output_dir)


if __name__ == "__main__":
    main()
