# Current Topic Dataflow

この文書は，rosbag dry-run，simulation/RViz，live experiment の topic dataflow を最終整理したものである。control frame は `world` を前提にする。

## Node Table

| Node | Input topics | Output topics | Purpose | Rosbag dry-run | Simulation/RViz | Live experiment |
|---|---|---|---|---|---|---|
| `rosbag2_player` | bag storage | recorded topics, `/clock` | source bag を再生する。`bag_topics_mode!=raw_only` では recorded command topic を debug topic へ remap する。 | Yes | simulation script の入力 bag として使用 | No |
| `mocap_yup_to_world_planar` | `/vrpn_mocap/PFR_Arm/pose` | `/pfr/base_pose` | Y-up mocap pose を world/Z-up planar base pose に変換する。 | Yes | No | Yes |
| `base_velocity_estimator` | `/pfr/base_pose` | `/debug/base_twist_estimated` | base pose の差分から measured base twist を推定する。 | Yes | No | Yes |
| `pfr_state_estimator_rosbag_analysis` | `/joint_states`, `/pfr/base_pose`, URDF | `/current_ee_pose_R`, `/current_ee_pose_L`, `/pfr_state_estimator/right/current_joint_states`, `/pfr_state_estimator/left/current_joint_states` | rosbag 用に current EE pose と arm joint states を再計算する。 | Yes | No | No |
| live state estimator (`pfr_state_estimator`) | `/joint_states`, `/pfr/base_pose`, URDF | `/current_ee_pose_R`, `/current_ee_pose_L`, `/pfr_state_estimator/right/current_joint_states`, `/pfr_state_estimator/left/current_joint_states` | live joint states と base pose から EE pose を推定する。 | No | No | Yes |
| `pfr_high_level_control` | `/current_ee_pose_R`, `/current_ee_pose_L`, `/circle_trajectory_cmd`, optional `/ee_vel_cmd` | `/high_level/right/ee_pose_ref`, `/high_level/right/ee_twist_ref`, `/debug/circle_*`, `/debug/ee_reference_jump`, `/low_level/ee_vel_cmd` | current EE pose を始点とする world 固定円軌道を生成する。 | Optional | No | Yes |
| `floating_base_compensation_ik_dry_run` | `/pfr/base_pose`, `/debug/base_twist_estimated`, `/current_ee_pose_R`, `/high_level/right/ee_pose_ref`, `/high_level/right/ee_twist_ref`, joint state topic, `/emergency_stop` | fixed/comp qdot debug topics, velocity component debug topics, optional `/dxl_velocity_controller/commands` | fixed-base IK と base-compensation IK を両方計算する。 | Yes | No | Yes, node name may be `floating_base_compensation_ik_experiment` |
| live IK / low-level control node | same as above for experiment IK. Legacy `pfr_low_level_control` uses reference and joint/base pose. | experiment IK: optional `/dxl_velocity_controller/commands`. Legacy node: `/dxl_velocity_controller/commands`, `/base_velocity_cmd`. | 今回の比較実験では experiment IK が主経路。legacy node は旧制御用。 | No | No | Yes, only experiment IK is recommended for fixed-vs-compensation |
| `simulate_fixed_vs_base_compensation_ik.py` | source bag, URDF | `fixed_trajectory.csv`, `compensation_trajectory.csv`, `comparison_summary.json`, plots | source bag の base motion を外生入力にした kinematic replay simulation。 | No | Generates CSV/JSON for RViz | No |
| `publish_ik_simulation_paths_to_rviz.py` | simulation CSV/JSON | `/sim/reference_ee_path`, `/sim/selected_ee_path`, `/sim/base_path`, `/sim/current_*`, `/sim/joint_states`, TF `world -> base_link`, marker fallback | simulation 結果を RViz 表示用に publish する。 | No | Yes | No |
| `robot_state_publisher` | `/sim/joint_states`, `robot_description` parameter/topic | robot TF, `/robot_description` | selected IK mode の URDF RobotModel を RViz に出す。 | No | Yes, `robot_model_type:=urdf` のとき 1 個だけ | No |
| RViz | `/sim/*`, `/pfr_visualization/*`, TF, `/robot_description` | display only | dry-run/live/simulation の可視化。 | Optional | Yes | Optional |

## Topic Table

| Topic | Type | Publisher | Subscriber | Frame | Required for control | Debug only | Notes |
|---|---|---|---|---|---|---|---|
| `/vrpn_mocap/PFR_Arm/pose` | `geometry_msgs/PoseStamped` | mocap / rosbag2_player | `mocap_yup_to_world_planar`, simulation script fallback | mocap/VRPN frame | Yes, before conversion | No | raw Y-up mocap pose。 |
| `/pfr/base_pose` | `geometry_msgs/PoseStamped` | `mocap_yup_to_world_planar` | `base_velocity_estimator`, state estimator, IK node, evaluation | `world` | Yes | No | Publisher count must be 1。 |
| `/debug/base_twist_estimated` | `geometry_msgs/TwistStamped` | `base_velocity_estimator` | IK node, evaluation, bag record | `world` | Yes for compensation | No | measured `v_base_meas`。遅れ・ノイズ・timeout に注意。 |
| `/current_ee_pose_R` | `geometry_msgs/PoseStamped` | state estimator | `pfr_high_level_control`, IK node, evaluation | `world` | Yes | No | reference と同じ frame で必要。 |
| `/pfr_state_estimator/right/current_joint_states` | `sensor_msgs/JointState` | state estimator | rosbag dry-run IK, high-level monitor, evaluation | n/a | Yes in dry-run | No | right 3 joints の抜き出し。 |
| `/joint_states` | `sensor_msgs/JointState` | ros2_control / rosbag2_player | state estimator, live experiment IK, simulation script | n/a | Yes live | No | live experiment IK はここから right joints を読む。 |
| `/high_level/right/ee_pose_ref` | `geometry_msgs/PoseStamped` | `pfr_high_level_control` / rosbag2_player | IK node, evaluation, RViz path visualizer | `world` | Yes | No | world 固定円軌道の pose reference。 |
| `/high_level/right/ee_twist_ref` | `geometry_msgs/TwistStamped` | `pfr_high_level_control` / rosbag2_player | IK node, evaluation | `world` | Yes | No | reference feedforward velocity。 |
| `/circle_trajectory_cmd` | `std_msgs/UInt8` | operator / launch auto-start | `pfr_high_level_control` | n/a | Starts reference | No | `1` が右腕円軌道開始。 |
| `/dxl_velocity_controller/commands` | `std_msgs/Float64MultiArray` | IK node only when `enable_command_output:=true`, legacy controller | ros2_control velocity controller | n/a | Yes only in command runs | No | dry-run では IK node publisher が存在しないことを確認する。 |
| `/emergency_stop` | `std_msgs/Bool` | safety/operator | IK node | n/a | Yes live | No | true で zero command/command stop。 |
| `/debug/qdot_fixed_base_ik` | `std_msgs/Float64MultiArray` | IK node | evaluator, bag record | n/a | No | Yes | fixed-base IK の右腕 qdot。 |
| `/debug/qdot_base_compensation_ik` | `std_msgs/Float64MultiArray` | IK node | evaluator, bag record | n/a | No | Yes | base-compensation IK の右腕 qdot。 |
| `/debug/ee_velocity_command_2d` | `std_msgs/Float64MultiArray` | IK node | evaluator, bag record | n/a | No | Yes | `V_cmd=[vx,vy,wz]`。 |
| `/debug/ee_velocity_arm_component_fixed` | `std_msgs/Float64MultiArray` | IK node | evaluator, bag record | n/a | No | Yes | `J_arm qdot_fixed`。 |
| `/debug/ee_velocity_arm_component` | `std_msgs/Float64MultiArray` | IK node | evaluator, bag record | n/a | No | Yes | `J_arm qdot_comp`。 |
| `/debug/ee_velocity_base_component` | `std_msgs/Float64MultiArray` | IK node | evaluator, bag record | n/a | No | Yes | `J_base v_base_meas` 相当。 |
| `/debug/ee_tracking_error_2d` | `std_msgs/Float64MultiArray` | IK node | evaluator, bag record | n/a | No | Yes | `[ex, ey, etheta]`。yaw off では yaw error 0。 |
| `/debug/ee_reference_jump` | `std_msgs/Float64MultiArray` | `pfr_high_level_control` | evaluator, bag record | n/a | No | Yes | start 時と最初の timer tick 周辺で出る one-shot 的 topic。 |
| `/debug/circle_start_pose` | `geometry_msgs/PoseStamped` | `pfr_high_level_control` | evaluator, bag record | `world` | No | Yes | 円軌道開始時の EE pose。 |
| `/debug/circle_center_pose` | `geometry_msgs/PoseStamped` | `pfr_high_level_control` | evaluator, bag record | `world` | No | Yes | 円中心。 |
| `/debug/circle_phase` | `std_msgs/Float64` | `pfr_high_level_control` | evaluator, bag record | n/a | No | Yes | trajectory phase。 |
| `/sim/reference_ee_path` | `nav_msgs/Path` | simulation RViz publisher | RViz | `world` | No | Visualization | reference path。 |
| `/sim/selected_ee_path` | `nav_msgs/Path` | simulation RViz publisher | RViz | `world` | No | Visualization | `ik_mode` で選択した EE path。 |
| `/sim/base_path` | `nav_msgs/Path` | simulation RViz publisher | RViz | `world` | No | Visualization | replay base path。 |
| `/sim/current_reference_point` | `visualization_msgs/Marker` | simulation RViz publisher | RViz | `world` | No | Visualization | 再生中の reference marker。 |
| `/sim/current_ee_point` | `visualization_msgs/Marker` | simulation RViz publisher | RViz | `world` | No | Visualization | selected mode の current EE marker。 |
| `/sim/current_base_point` | `visualization_msgs/Marker` | simulation RViz publisher | RViz | `world` | No | Visualization | current base marker。 |
| `/sim/joint_states` | `sensor_msgs/JointState` | simulation RViz publisher | `robot_state_publisher` | n/a | No | Visualization | selected mode の joint state。 |
| `/robot_description` | `std_msgs/String` or parameter-derived topic | `robot_state_publisher` | RViz RobotModel | n/a | No | Visualization | URDF RobotModel 用。 |
| `TF: world -> base_link` | TF | simulation RViz publisher | `robot_state_publisher`, RViz, `tf2_echo` | `world` to `base_link` | No | Visualization | selected mode の base pose。 |
| `/sim/fixed_base_ik_ee_path` | `nav_msgs/Path` | simulation RViz publisher | RViz optional | `world` | No | Legacy visualization | 旧互換・比較用。 |
| `/sim/base_compensation_ik_ee_path` | `nav_msgs/Path` | simulation RViz publisher | RViz optional | `world` | No | Legacy visualization | 旧互換・比較用。 |
