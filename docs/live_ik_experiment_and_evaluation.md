# Live IK Experiment And Evaluation

## 1. Overview

この手順は，空気浮上ベース上の右腕 3 自由度で `fixed_base` IK と `base_compensation` IK を比較するための実機前確認・実験・評価手順である。実機で指令するのは右腕 3 関節速度のみで，ベースには指令しない。

最初は必ず `enable_command_output:=false` の live dry-run で，mocap，state estimator，high-level reference，IK debug topic だけを確認する。hardware に指令を出す実験は，dry-run と安全確認が通った後に行う。

## 2. Control Concept

fixed-base IK:

```text
qdot_fixed = pinv(J_arm) V_cmd
```

base-compensation IK:

```text
qdot_comp = pinv(J_arm) (V_cmd - J_base v_base_meas)
```

`fixed_base` はベースを物理固定する意味ではない。空気浮上ベースは自由に動くが，制御則がその運動を無視するだけである。`base_compensation` は mocap から得た実測 base twist により EE が動く分を `V_cmd` から引く。

`v_base_meas` は `/pfr/base_pose` から推定した `/debug/base_twist_estimated` である。未知数として解かない。

## 3. Node And Topic Dataflow

live の主経路:

```text
/vrpn_mocap/PFR_Arm/pose
  -> mocap_yup_to_world_planar
  -> /pfr/base_pose
  -> base_velocity_estimator
  -> /debug/base_twist_estimated

/joint_states + /pfr/base_pose
  -> pfr_state_estimator
  -> /current_ee_pose_R

/current_ee_pose_R + /circle_trajectory_cmd
  -> pfr_high_level_control
  -> /high_level/right/ee_pose_ref
  -> /high_level/right/ee_twist_ref

base pose/twist + EE pose/ref/twist + joint states
  -> floating_base_compensation_ik_dry_run
  -> fixed/comp debug topics
  -> /dxl_velocity_controller/commands only when enable_command_output:=true
```

詳細表は `docs/current_topic_dataflow.md` を参照する。

## 4. Pre-Experiment Safety Checks

実験前に必ず確認する。

- robot 周辺が安全で，人・工具・ケーブルが可動範囲にない。
- air table / air floating system の圧力，浮上状態，拘束状態を確認する。
- emergency stop が使える。
- 最初は `enable_command_output:=false` で起動する。
- `/dxl_velocity_controller/commands` に IK node publisher がいないことを確認する。
- `/pfr/base_pose` Publisher count = 1。
- duplicate node がない。
- `/pfr/base_pose frame_id = world`。
- `/current_ee_pose_R frame_id = world`。
- `/high_level/right/ee_pose_ref frame_id = world`。
- `/high_level/right/ee_twist_ref frame_id = world`。
- `/debug/base_twist_estimated` が出ている。
- `/debug/qdot_fixed_base_ik` が出ている。
- `/debug/qdot_base_compensation_ik` が出ている。
- `/debug/ee_reference_jump` がほぼ 0。これは one-shot 的に出るため，sample が取れない場合でも publisher advertised を確認する。
- qdot が `max_joint_velocity_rad_s` に張り付き続けない。
- base twist が不自然に跳ねない。

live dry-run 起動後に次を実行する。

```bash
./scripts/check_live_experiment_topics.sh
```

この script は duplicate node，`/pfr/base_pose` publisher count，required frame，required debug topic，`enable_command_output:=false` 時に IK node が `/dxl_velocity_controller/commands` を publish していないことを確認する。command 実験中に使う script ではなく，dry-run 安全確認用である。

## 5. Simulation Confirmation

10 cm kinematic replay simulation を実行する。

```bash
./scripts/run_simulation_r010_for_rviz.sh
```

期待する確認項目:

- `results/simulation_fixed_vs_compensation_r010_t120/comparison_summary.json` が生成される。
- `base_compensation_ik.rms_position_error_m < fixed_base_ik.rms_position_error_m`。
- saturation ratio が 0 または十分小さい。
- qdot max が `max_joint_velocity_rad_s` 未満。

代表結果:

- fixed RMS position error: `0.02108 m`
- comp RMS position error: `0.00279 m`
- fixed RMS radial error: `0.01692 m`
- comp RMS radial error: `0.00200 m`
- fixed saturation ratio: `0.0`
- comp saturation ratio: `0.0`

これは source bag の base motion を外生入力として与える kinematic replay simulation である。free-floating dynamics simulation ではない。

## 6. RViz Visualization Confirmation

base-compensation mode, URDF:

```bash
ros2 launch launch/view_ik_simulation_comparison.launch.py \
  fixed_csv:=results/simulation_fixed_vs_compensation_r010_t120/fixed_trajectory.csv \
  compensation_csv:=results/simulation_fixed_vs_compensation_r010_t120/compensation_trajectory.csv \
  summary_json:=results/simulation_fixed_vs_compensation_r010_t120/comparison_summary.json \
  ik_mode:=base_compensation \
  show_robot_model:=true \
  robot_model_type:=urdf \
  playback_speed:=5.0 \
  start_rviz:=true
```

fixed-base mode, URDF:

```bash
ros2 launch launch/view_ik_simulation_comparison.launch.py \
  fixed_csv:=results/simulation_fixed_vs_compensation_r010_t120/fixed_trajectory.csv \
  compensation_csv:=results/simulation_fixed_vs_compensation_r010_t120/compensation_trajectory.csv \
  summary_json:=results/simulation_fixed_vs_compensation_r010_t120/comparison_summary.json \
  ik_mode:=fixed_base \
  show_robot_model:=true \
  robot_model_type:=urdf \
  playback_speed:=5.0 \
  start_rviz:=true
```

Marker fallback:

```bash
ros2 launch launch/view_ik_simulation_comparison.launch.py \
  fixed_csv:=results/simulation_fixed_vs_compensation_r010_t120/fixed_trajectory.csv \
  compensation_csv:=results/simulation_fixed_vs_compensation_r010_t120/compensation_trajectory.csv \
  summary_json:=results/simulation_fixed_vs_compensation_r010_t120/comparison_summary.json \
  ik_mode:=base_compensation \
  show_robot_model:=true \
  robot_model_type:=marker \
  playback_speed:=5.0 \
  start_rviz:=true
```

見るべき点:

- reference EE path と selected IK mode の EE path のずれ。
- base path と EE path の関係。
- `/sim/current_reference_point` と `/sim/current_ee_point` の追従。
- URDF 表示時に `/sim/joint_states` と TF `world -> base_link` でロボットが動くこと。
- `fixed_base` と `base_compensation` を別々に表示して差を見ること。

## 7. Live Dry-Run, `enable_command_output=false`

実機センサ，mocap，state estimator，IK 計算だけを確認する。この段階ではモータに指令を出さない。

```bash
ros2 launch launch/pfr_live_base_compensation_experiment.launch.py \
  start_rviz:=true \
  enable_command_output:=false \
  ik_mode:=base_compensation \
  circle_radius_m:=0.03 \
  circle_duration_s:=120 \
  trajectory_time_scaling_type:=quintic \
  max_joint_velocity_rad_s:=0.1 \
  use_yaw_control:=false \
  position_gain_x:=0.5 \
  position_gain_y:=0.5 \
  use_sim_time:=false
```

別 terminal で右腕円軌道を開始する。

```bash
ros2 topic pub --once /circle_trajectory_cmd std_msgs/msg/UInt8 "{data: 1}"
```

確認 script:

```bash
./scripts/check_live_experiment_topics.sh
```

NG が出た場合は command 実験に進まない。

## 8. Fixed-Base IK Experiment

live dry-run が通った後，同じ条件で fixed-base IK を実行する。

```bash
ros2 launch launch/pfr_live_base_compensation_experiment.launch.py \
  start_rviz:=true \
  enable_command_output:=true \
  ik_mode:=fixed_base \
  circle_radius_m:=0.03 \
  circle_duration_s:=120 \
  trajectory_time_scaling_type:=quintic \
  max_joint_velocity_rad_s:=0.1 \
  use_yaw_control:=false \
  position_gain_x:=0.5 \
  position_gain_y:=0.5 \
  use_sim_time:=false
```

別 terminal で bag recording を開始し，右腕円軌道を `data: 1` で開始する。

## 9. Base-Compensation IK Experiment

fixed-base と同じ条件で base-compensation IK を実行する。

```bash
ros2 launch launch/pfr_live_base_compensation_experiment.launch.py \
  start_rviz:=true \
  enable_command_output:=true \
  ik_mode:=base_compensation \
  circle_radius_m:=0.03 \
  circle_duration_s:=120 \
  trajectory_time_scaling_type:=quintic \
  max_joint_velocity_rad_s:=0.1 \
  use_yaw_control:=false \
  position_gain_x:=0.5 \
  position_gain_y:=0.5 \
  use_sim_time:=false
```

fixed-base と同じ record topic，半径，duration，gain，velocity limit，yaw setting で bag を取る。

## 10. Bag Recording Topics

最低限，次を record する。

```bash
ros2 bag record -o rosbag_eval/live_ik_$(date +%Y%m%d_%H%M%S) \
  /pfr/base_pose \
  /debug/base_twist_estimated \
  /current_ee_pose_R \
  /high_level/right/ee_pose_ref \
  /high_level/right/ee_twist_ref \
  /pfr_state_estimator/right/current_joint_states \
  /joint_states \
  /debug/qdot_fixed_base_ik \
  /debug/qdot_base_compensation_ik \
  /debug/ee_velocity_command_2d \
  /debug/ee_velocity_arm_component_fixed \
  /debug/ee_velocity_arm_component \
  /debug/ee_velocity_base_component \
  /debug/ee_tracking_error_2d \
  /debug/ee_reference_jump \
  /debug/circle_start_pose \
  /debug/circle_center_pose \
  /debug/circle_phase \
  /tf \
  /tf_static
```

推奨命名:

- fixed-base: `rosbag_eval/fixed_base_ik_<date>`
- base-compensation: `rosbag_eval/base_compensation_ik_<date>`

## 11. Post-Processing Comparison

単体 bag の dry-run/evaluation:

```bash
python3 scripts/evaluate_ik_modes_from_rosbag_or_topics.py \
  --bag <bag_path> \
  --output-csv results/<name>_timeseries.csv \
  --summary-json results/<name>_summary.json \
  --max-joint-velocity-rad-s 0.1
```

fixed-base 実験 bag と base-compensation 実験 bag の比較:

```bash
python3 scripts/compare_fixed_vs_compensation_bags.py \
  --fixed-bag <fixed_base_bag_path> \
  --comp-bag <base_compensation_bag_path> \
  --output-dir results/live_ik_comparison_$(date +%Y%m%d_%H%M%S) \
  --max-joint-velocity-rad-s 0.1
```

比較項目:

- RMS position error。
- max position error。
- RMS radial error。
- qdot saturation ratio。
- qdot max。
- base motion。
- reference jump。
- EE path in RViz。

## 12. Emergency Stop And Safety Notes

- hardware powered の間は emergency stop を手元に置く。
- 最初は必ず `enable_command_output:=false`。
- 初回 command run は `max_joint_velocity_rad_s:=0.1`。
- 初期比較では `use_yaw_control:=false`。
- qdot が張り付き続ける，base twist が跳ねる，tracking が発散する，base motion が危険な場合は停止する。
- `/pfr/base_pose` publisher が 2 以上になった場合は停止して node/bag playback の重複を解消する。

## 13. Troubleshooting

- `/pfr/base_pose` Publisher count is not 1: mocap converter と rosbag replay，または converter の重複起動を止める。
- frame check fails: `target_frame:=world`，state estimator の `base_frame_id:=world`，high-level/IK topic を確認する。
- `/debug/base_twist_estimated` missing: `base_velocity_estimator`，`/pfr/base_pose`，timestamp を確認する。
- qdot topics missing: IK node inputs，joint state topic，timeout，frame mismatch を確認する。
- `/debug/ee_reference_jump` missing: one-shot の可能性がある。publisher advertised と circle start を確認する。
- qdot が fixed/comp で同じ: velocity saturation に張り付いていないか，base component が非ゼロか確認する。
- dry-run で `/dxl_velocity_controller/commands` に IK publisher が見える: 直ちに停止し，`enable_command_output:=false` で再起動する。

## 14. Launch Roles

| Launch | Purpose | Hardware command risk | `use_sim_time` | `rosbag2_player` | High-level control | IK node | `robot_state_publisher` | `/dxl_velocity_controller/commands` condition |
|---|---|---|---|---|---|---|---|---|
| `launch/pfr_rosbag_replay_analysis.launch.py` | rosbag dry-run analysis | live hardware には指令しない。recorded command は remap 可能。 | default `true` | `play_bag:=true` only | optional | dry-run IK | no dedicated RobotModel publisher | dry-run IK は default false で command publisher を作らない |
| `launch/pfr_live_base_compensation_experiment.launch.py` | live dry-run / live experiment | `start_hardware:=true` で hardware 起動，`enable_command_output:=true` で command publish | default `false` | No | Yes | experiment IK | via included bringup/visualization only | `enable_command_output:=true` のときだけ IK node が publish |
| `launch/view_ik_simulation_comparison.launch.py` | simulation CSV の RViz 表示 | None | wall time | No | No | No control IK | `robot_model_type:=urdf` かつ `show_robot_model:=true` で 1 個だけ | publish しない |
