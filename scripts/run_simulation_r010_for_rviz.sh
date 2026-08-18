#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

python3 scripts/simulate_fixed_vs_base_compensation_ik.py \
  --source-bag rosbag/rosbag2_2026_07_07-13_37_03 \
  --circle-radius-m 0.10 \
  --circle-duration-s 120 \
  --trajectory-time-scaling-type quintic \
  --position-gain-x 0.5 \
  --position-gain-y 0.5 \
  --use-yaw-control false \
  --max-joint-velocity-rad-s 0.5 \
  --output-dir results/simulation_fixed_vs_compensation_r010_t120
