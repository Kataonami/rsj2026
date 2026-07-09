# Implementation Summary

この文書は，現在の最終版コードが「どこで何をしているか」を，実機実験前に理解するためのまとめである。新機能追加の設計書ではなく，現実装の読み替え資料として使う。

## 1. Overall Architecture

この実装は，空気浮上ベース上の 3 自由度右腕について，次の 2 つの IK mode を同一条件で比較するためのものである。

- `fixed_base`: ベースが物理的に固定されているという意味ではない。空気浮上ベースは自由に動くが，IK 計算ではそのベース運動を無視する。
- `base_compensation`: mocap から推定した実測ベース速度による EE 速度成分を引いてから，右腕 3 関節速度を解く。

制御式は次の通り。

```text
qdot_fixed = pinv(J_arm) V_cmd
qdot_comp  = pinv(J_arm) (V_cmd - J_base v_base_meas)
```

実機で指令するのは右腕 3 関節の速度だけである。ベース速度は未知数として解かず，ベースには指令しない。`v_base_meas` は mocap 由来の実測値として扱う。

実験前に確認する経路は大きく 3 つある。

- rosbag dry-run: rosbag の mocap と joint state から base pose，base twist，current EE pose，参照軌道，IK debug topic を再生成する。`/dxl_velocity_controller/commands` には出さない。
- kinematic replay simulation: source bag の base motion を外生入力として与え，fixed-base IK と base-compensation IK の追従差を CSV/JSON/plot に出す。free-floating dynamics simulation ではない。
- RViz visualization: simulation CSV から reference path，選択した IK mode の EE path，base path，ロボット表示を publish して確認する。実機 hardware には触れない。

## 2. Control Concept

`V_cmd` は world frame の planar EE command であり，実装上は `[vx, vy, wz]` の 3 成分である。中身は high-level の参照 twist と現在 EE pose からの tracking error feedback の和である。

```text
V_cmd.x  = ee_twist_ref.linear.x  + position_gain_x * (x_ref - x_current)
V_cmd.y  = ee_twist_ref.linear.y  + position_gain_y * (y_ref - y_current)
V_cmd.wz = ee_twist_ref.angular.z + yaw_gain        * yaw_error
```

`J_arm` は右腕 3 関節速度から EE planar velocity `[vx, vy, wz]` への Jacobian である。`floating_base_compensation_ik_dry_run.cpp` では Pinocchio の `LOCAL_WORLD_ALIGNED` frame Jacobian から，linear x，linear y，angular z の行と `joint1_R`，`joint2_R`，`joint3_R` の列を取り出している。

`J_base v_base_meas` は，実測ベース速度が EE に与える world frame の planar velocity 成分である。現在実装では full Jacobian の base column を直接掛ける形ではなく，planar rigid-body kinematics として次を計算している。

```text
base_component.x  = base_vx - base_wz * (ee_y - base_y)
base_component.y  = base_vy + base_wz * (ee_x - base_x)
base_component.wz = base_wz
```

`base_compensation` では，この `base_component` を `V_cmd` から引く。つまり，ベースがすでに EE を動かしている分を右腕が重ねて出さないようにする。

`v_base_meas` は `/pfr/base_pose` を `base_velocity_estimator.py` が差分して得る `/debug/base_twist_estimated` である。これは IK の未知数ではない。

`use_yaw_control:=false` のとき，IK task は内部的には 3 成分のままだが，yaw error，commanded wz，base_component の yaw 行を 0 にする。初期実験では XY tracking の比較を優先し，yaw 制御で速度飽和しないようにするために false を推奨する。

`max_joint_velocity_rad_s` は，fixed と compensation の両方で計算された `qdot` を各関節ごとに `[-limit, +limit]` に clamp する上限である。飽和が続くと，補償の差が見えにくくなるため，debug の saturation ratio と qdot max を確認する。

## 3. Reference Trajectory

`/circle_trajectory_cmd` は `pfr_high_level_control` に円軌道開始・停止を指示する `std_msgs/UInt8` topic である。

- `0`: circle trajectory stop
- `1`: right arm circle start
- `2`: left arm circle start

比較実験で使うのは右腕なので `data: 1` を送る。`pfr_high_level_control.cpp` は `/current_ee_pose_R` を受け，その時点の current EE pose を始点として world 固定の円軌道を生成し，次を publish する。

- `/high_level/right/ee_pose_ref`
- `/high_level/right/ee_twist_ref`
- `/debug/circle_start_pose`
- `/debug/circle_center_pose`
- `/debug/circle_phase`
- `/debug/ee_reference_jump`

円軌道は world frame 固定である。開始時に

```text
x_ref(t0) = x_current
y_ref(t0) = y_current
yaw_ref(t0) = yaw_current
circle_center = (x_current - circle_radius_m, y_current)
```

となるように作る。実装では

```text
x_ref = x_start + r * (cos(phase) - 1)
y_ref = y_start + r * sin(phase)
```

なので，`phase=0` で reference は current EE pose と一致する。このため `/debug/ee_reference_jump` はほぼ 0 になる。

主要 parameter は次の通り。

- `circle_radius_m`: 円軌道半径。実機初回は `0.03` m，simulation 代表値は `0.10` m。
- `circle_duration_s`: 1 周に使う時間。実機初回と代表 simulation は `120` s。
- `trajectory_time_scaling_type`: `quintic` または `constant_velocity`。`quintic` は開始・終了速度を滑らかにする。
- `position_gain_x`, `position_gain_y`: IK node 側の XY feedback gain。参照軌道生成ではなく `V_cmd` の tracking feedback に効く。
- `yaw_gain`: yaw control を使う場合の yaw feedback gain。
- `use_yaw_control`: false の場合，yaw 方向の command と補償を 0 にして XY 比較に集中する。

## 4. Base Motion Measurement

base motion の live/dry-run 経路は次の通り。

```text
/vrpn_mocap/PFR_Arm/pose
  -> mocap_yup_to_world_planar.py
  -> /pfr/base_pose
  -> base_velocity_estimator.py
  -> /debug/base_twist_estimated
```

`/vrpn_mocap/PFR_Arm/pose` は OptiTrack/VRPN から来る raw mocap pose である。`mocap_yup_to_world_planar.py` はデフォルトで Y-up から Z-up/world への回転変換を行い，planar projection を有効にして z=0，orientation は yaw のみに落とす。出力は `/pfr/base_pose`，`frame_id` は `world` でなければならない。

`base_velocity_estimator.py` は `/pfr/base_pose` を購読し，timestamp 差分から `vx`, `vy`, `wz` を推定する。low-pass filter，jump rejection，timeout warning を持つ。`/debug/base_twist_estimated` も `frame_id=world` である必要がある。

注意点:

- `/pfr/base_pose` Publisher count は 1 にする。mocap converter と rosbag replay が同時に同名 topic を出すと破綻する。
- base twist は差分推定なので遅れとノイズを持つ。
- mocap の jump，timestamp 異常，大きすぎる dt は速度推定を乱す。
- timeout が出た場合，IK node は入力 stale と判断して command output を停止する。

## 5. State Estimation

state estimator は `/joint_states` と `/pfr/base_pose` から Pinocchio model の configuration を更新し，右腕に必要な状態を publish する。

```text
/joint_states + /pfr/base_pose
  -> pfr_state_estimator
  -> /current_ee_pose_R
  -> /pfr_state_estimator/right/current_joint_states
```

`/pfr_state_estimator/right/current_joint_states` は `/joint_states` から `joint1_R`, `joint2_R`, `joint3_R` だけを抜き出した `sensor_msgs/JointState` である。rosbag dry-run の IK node はこの topic を使う。

`/current_ee_pose_R` は world frame の current EE pose であり，high-level control と IK node が参照する。current EE pose が world frame で必要なのは，参照円軌道，base pose，base twist，IK の planar task がすべて同じ world frame で計算されるためである。

live launch では `pfr_bringup.launch.py` 内の `pfr_state_estimator` が同じ役割を担う。rosbag dry-run launch では node 名を `pfr_state_estimator_rosbag_analysis` にしている。

## 6. IK Node

比較実験の主 IK node は `src/pfr_low_level_control/src/floating_base_compensation_ik_dry_run.cpp` である。実行ファイル名は `floating_base_compensation_ik_dry_run` だが，live launch でも同じ実装を node 名 `floating_base_compensation_ik_experiment` として使う。

主な subscribe topic:

- `/pfr/base_pose`
- `/debug/base_twist_estimated`
- `/current_ee_pose_R`
- `/high_level/right/ee_pose_ref`
- `/high_level/right/ee_twist_ref`
- dry-run: `/pfr_state_estimator/right/current_joint_states`
- live: `/joint_states`
- `/emergency_stop`

主な publish topic:

- `/debug/qdot_fixed_base_ik`
- `/debug/qdot_base_compensation_ik`
- `/debug/ee_velocity_command_2d`
- `/debug/ee_velocity_arm_component_fixed`
- `/debug/ee_velocity_arm_component`
- `/debug/ee_velocity_base_component`
- `/debug/ee_tracking_error_2d`
- `/dxl_velocity_controller/commands` only when `enable_command_output:=true`

fixed-base IK と base-compensation IK は同じ timer callback 内で両方計算している。`ik_mode` は実際に command output を有効にした場合に，どちらの `qdot` を `/dxl_velocity_controller/commands` へ出すかを選ぶ。debug topic は `enable_command_output` に関係なく出る。

`enable_command_output:=false` の場合，実装は `/dxl_velocity_controller/commands` の publisher 自体を作らない。したがって dry-run では実機指令が出ない。`enable_command_output:=true` のときだけ，右腕 3 関節速度を `std_msgs/Float64MultiArray` として publish する。

`/emergency_stop` は `std_msgs/Bool` で，true の間は zero command を出して command output を止める。入力 timeout，frame mismatch，非有限値でも command output を停止する。

古い `pfr_low_level_control.cpp` は従来の low-level controller であり，`/dxl_velocity_controller/commands` と `/base_velocity_cmd` を publish する。今回の fixed-vs-compensation 実験では主経路ではない。

## 7. Simulation Scripts

`scripts/simulate_fixed_vs_base_compensation_ik.py` は kinematic replay simulation である。source bag から base motion と初期 joint state を読み，base motion を外生入力として fixed-base IK と base-compensation IK を同じ参照円に対して比較する。

読む topic:

- `/pfr/base_pose`
- `/vrpn_mocap/PFR_Arm/pose`
- `/debug/base_twist_estimated`
- `/pfr_state_estimator/right/current_joint_states`
- `/joint_states`

`/pfr/base_pose` が bag にある場合はそれを優先する。無い場合は `/vrpn_mocap/PFR_Arm/pose` を `mocap_yup_to_world_planar.py` と同じ考え方で world planar pose に変換する。これは古い bag や raw mocap だけを記録した bag でも replay simulation を行うためである。

base twist は `/debug/base_twist_estimated` が bag にある場合はそれを補間して使う。無い場合は base pose の finite difference で推定する。bag 内 twist を使う場合は実際の live estimator の遅れ・filter を反映しやすい。finite difference は再計算なので，window とノイズ処理が結果に影響する。

出力:

- `fixed_trajectory.csv`: fixed-base IK の replay trajectory。
- `compensation_trajectory.csv`: base-compensation IK の replay trajectory。
- `comparison_summary.json`: RMS/max error，radial error，saturation ratio，qdot max，仮定，parameter。
- `*.png`: XY tracking，position error，radial error，qdot，base motion の簡易 plot。

10 cm simulation の代表結果:

- output_dir: `results/simulation_fixed_vs_compensation_r010_t120`
- fixed RMS position error: `0.02108 m`
- comp RMS position error: `0.00279 m`
- RMS improvement ratio: `0.8676`
- fixed RMS radial error: `0.01692 m`
- comp RMS radial error: `0.00200 m`
- radial improvement ratio: `0.8817`
- fixed saturation ratio: `0.0`
- comp saturation ratio: `0.0`
- fixed qdot max: `0.0898 rad/s`
- comp qdot max: `0.3085 rad/s`

この simulation で言えることは，記録済み base motion を外生的に与えた場合，base-compensation の kinematic tracking error が fixed-base より小さくなる条件がある，ということまでである。ベースと腕の力学的相互作用，空気浮上ベースが制御中にどう動き直すか，実機の遅れ・摩擦・通信の影響は検証していない。

## 8. RViz Visualization

`scripts/publish_ik_simulation_paths_to_rviz.py` は simulation CSV を読み，RViz 用 topic と TF を publish する node である。`launch/view_ik_simulation_comparison.launch.py` はこの publisher，必要なら `robot_state_publisher`，RViz をまとめて起動する。

`ik_mode:=fixed_base` の場合は fixed CSV の EE path/current point/joint state を selected として publish する。`ik_mode:=base_compensation` の場合は compensation CSV を selected として使う。2 体同時表示ではなく，選択した mode のロボット 1 体を表示する。

`robot_model_type:=urdf` では，launch が URDF を読み込み，`robot_state_publisher` を 1 つだけ起動する。simulation publisher は `/sim/joint_states` と `world -> base_link` TF を publish し，RobotModel が実ロボット URDF を表示する。

`robot_model_type:=marker` では URDF が使えない環境の fallback として，簡易 MarkerArray の base/arm を表示する。

主な RViz topic:

- `/sim/reference_ee_path`: 参照 EE path。
- `/sim/selected_ee_path`: 選択した IK mode の EE path。
- `/sim/base_path`: source bag 由来の base path。
- `/sim/current_reference_point`: 再生中の current reference marker。
- `/sim/current_ee_point`: 選択した IK mode の current EE marker。
- `/sim/current_base_point`: current base marker。
- `/sim/joint_states`: URDF RobotModel 用の selected mode joint state。
- TF `world -> base_link`: URDF RobotModel の base pose。

RViz で見るべきポイント:

- reference path と selected EE path のずれ。
- base path と EE path の関係。
- current reference point と current EE point の追従。
- URDF 表示時にロボットが selected path と整合して動くこと。
- `fixed_base` と `base_compensation` を別々に起動して，追従差を確認すること。

## 9. Launch Files

### `launch/pfr_rosbag_replay_analysis.launch.py`

rosbag dry-run analysis 用 launch。デフォルトでは `play_bag:=false` なので，勝手に rosbag playback は開始しない。`use_sim_time:=true` がデフォルトで，rosbag playback の `/clock` を使う想定である。

起動できるもの:

- `rosbag2_player`: `play_bag:=true` のときだけ起動。
- `mocap_yup_to_world_planar`
- `base_velocity_estimator`
- `pfr_state_estimator_rosbag_analysis`
- `pfr_high_level_control_rosbag_analysis`
- `floating_base_compensation_ik_dry_run`
- RViz/path visualizer

hardware には指令しない。`bag_topics_mode!=raw_only` で all topic replay する場合も，記録済み `/dxl_velocity_controller/commands` は `/debug/recorded_dxl_velocity_controller_commands` に remap される。dry-run IK node は `enable_command_output` parameter を渡していないため default false であり，command publisher を作らない。

主な launch 引数:

- `bag_path`: 再生する rosbag directory。
- `play_bag`: rosbag2_player を起動するか。
- `bag_topics_mode`: `raw_only` では必要 topic のみ再生。それ以外では全 topic を command remap 付きで再生。
- `start_high_level_control`: recorded reference を使わず新規円軌道を生成するか。
- `auto_start_circle`: delay 後に `/circle_trajectory_cmd data=1` を publish するか。
- `circle_radius_m`, `circle_duration_s`, `trajectory_time_scaling_type`: high-level reference parameter。
- `position_gain_x`, `position_gain_y`, `yaw_gain`, `use_yaw_control`, `max_joint_velocity_rad_s`: IK parameter。

### `launch/pfr_live_base_compensation_experiment.launch.py`

live dry-run および live 実験用 launch。`use_sim_time:=false` がデフォルト。rosbag2_player は使わない。`pfr_bringup.launch.py` を include し，live `pfr_state_estimator` を起動する。

注意: `start_hardware:=true` がデフォルトである。実機 hardware を起動しない確認ではこの launch 自体を実行しないか，`--show-args` のみ使う。実験時に hardware を使う段階では，まず `enable_command_output:=false` で live dry-run を行う。

起動するもの:

- `pfr_bringup.launch.py`: state estimator と，`start_hardware:=true` の場合は Dynamixel/ros2_control。
- `mocap_yup_to_world_planar_live`
- `base_velocity_estimator_live`
- `pfr_high_level_control_live`
- `floating_base_compensation_ik_experiment`
- optional RViz

`/dxl_velocity_controller/commands` に publish する条件は，IK node の `enable_command_output:=true` のときだけである。`false` のときは publisher を作らない。`ik_mode` は command output が true のとき，`fixed_base` と `base_compensation` のどちらを実機へ出すかを選ぶ。

主な launch 引数:

- `enable_command_output`: true のときだけ command publisher を作る。
- `ik_mode`: `fixed_base` または `base_compensation`。
- `start_hardware`: ros2_control/Dynamixel hardware を起動するか。
- `start_mocap_converter`, `start_base_velocity_estimator`: 既に同等 node が動いている場合は false にする。
- `target_frame`: control frame。実験では `world`。
- `base_pose_topic`: 通常 `/pfr/base_pose`。
- `max_joint_velocity_rad_s`, `input_timeout_s`, `use_yaw_control`, `position_gain_x`, `position_gain_y`, `yaw_gain`: IK safety/control parameter。

### `launch/view_ik_simulation_comparison.launch.py`

simulation 結果を RViz で見るための launch。hardware には指令しない。rosbag2_player，高レベル制御，IK control node は起動しない。

起動するもの:

- `publish_ik_simulation_paths_to_rviz.py`
- `robot_state_publisher` 1 個だけ。ただし `show_robot_model:=true` かつ `robot_model_type:=urdf` の場合のみ。
- optional RViz

`use_sim_time` は使わず，publisher は wall time で CSV を replay する。`/dxl_velocity_controller/commands` は publish しない。

主な launch 引数:

- `fixed_csv`, `compensation_csv`, `summary_json`: simulation 出力。
- `ik_mode`: selected path/robot を `fixed_base` と `base_compensation` から選ぶ。
- `robot_model_type`: `urdf` または `marker`。
- `show_robot_model`: robot 表示を出すか。
- `joint_states_topic`: URDF 表示時の joint state topic。デフォルト `/sim/joint_states`。
- `urdf_xacro_path`: RobotModel 用 URDF。デフォルトは `install/PFR_Arm2/share/PFR_Arm2/PFR_Arm2.urdf`。
- `playback_speed`, `loop_playback`, `publish_rate_hz`: CSV replay の速度と周期。
