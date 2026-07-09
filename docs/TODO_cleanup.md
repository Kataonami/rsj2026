# Cleanup Candidates

削除前に `git status --short --ignored` を確認した。最終 workflow に必要なファイルは残し，不確かなものは削除せずここに残す。

## Kept As Final Workflow

- `scripts/simulate_fixed_vs_base_compensation_ik.py`
- `scripts/publish_ik_simulation_paths_to_rviz.py`
- `scripts/run_simulation_r010_for_rviz.sh`
- `launch/view_ik_simulation_comparison.launch.py`
- `config/ik_simulation_comparison.rviz`
- `scripts/evaluate_ik_modes_from_rosbag_or_topics.py`
- `scripts/check_live_experiment_topics.sh`
- `scripts/compare_fixed_vs_compensation_bags.py`
- `docs/implementation_summary.md`
- `docs/code_file_roles.md`
- `docs/current_topic_dataflow.md`
- `docs/live_ik_experiment_and_evaluation.md`

## Deletion Candidates Not Removed

- `scripts/analyze_rosbag_tracking.py`: older tracking analysis helper。最終手順では `evaluate_ik_modes_from_rosbag_or_topics.py` と `compare_fixed_vs_compensation_bags.py` を使うが，過去 bag の確認に使う可能性がある。
- `scripts/run_dry_run_ik_param_sweep.py`: dry-run gain tuning helper。最終実験コマンドには含めないが，追加 tuning で使う可能性がある。
- `scripts/run_simulation_r020_for_rviz.sh`: 20 cm simulation helper。現在の代表確認は 10 cm / 120 s であり，20 cm 条件は最終手順では使わない。
- `launch/pfr_control.launch.py`: older general control launch。今回の fixed-vs-compensation 最終 workflow では `pfr_live_base_compensation_experiment.launch.py` を使う。
- `results/`: generated simulation/evaluation outputs。`.gitignore` 済み。
- `rosbag_eval/`: generated bag/evaluation outputs。`.gitignore` 済み。

## Confirmed Ignored Generated Files

`.gitignore` で次を ignore している。

- `results/`
- `rosbag_eval/`
- `*.db3`
- `*.mcap`
- `__pycache__/`
- `.pytest_cache/`

## Notes

URDF 2 体同時表示用の未使用 launch 引数は，現在の `launch/view_ik_simulation_comparison.launch.py` には残っていないことを確認した。

- `fixed_frame_prefix`
- `comp_frame_prefix`
- `fixed_joint_states_topic`
- `comp_joint_states_topic`
- `fixed_robot_description_topic`
- `comp_robot_description_topic`
