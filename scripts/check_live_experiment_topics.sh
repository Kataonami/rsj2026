#!/usr/bin/env bash
set -u

failures=0

check_topic_once() {
  local topic="$1"
  if timeout 3 ros2 topic echo --once "${topic}" >/dev/null 2>&1; then
    echo "${topic} OK"
  else
    echo "ERROR: ${topic} did not publish one message within 3 s"
    failures=$((failures + 1))
  fi
}

check_frame_world() {
  local topic="$1"
  local frame_id
  frame_id="$(timeout 3 ros2 topic echo --once "${topic}" 2>/dev/null | awk '/frame_id:/ {print $2; exit}')"
  if [[ "${frame_id}" == "world" ]]; then
    echo "${topic} frame_id: world"
  else
    echo "ERROR: ${topic} frame_id is '${frame_id:-missing}', expected 'world'"
    failures=$((failures + 1))
  fi
}

check_single_matching_node() {
  local label="$1"
  local pattern="$2"
  local count
  count="$(ros2 node list 2>/dev/null | grep -Ec "${pattern}" || true)"
  if [[ "${count}" == "1" ]]; then
    echo "${label}: one node"
  else
    echo "ERROR: ${label}: expected one node, found ${count}"
    ros2 node list 2>/dev/null | grep -E "${pattern}" || true
    failures=$((failures + 1))
  fi
}

check_topic_advertised() {
  local topic="$1"
  local info
  info="$(ros2 topic info "${topic}" 2>/dev/null || true)"
  local publishers
  publishers="$(echo "${info}" | awk '/Publisher count:/ {print $3; exit}')"
  if [[ "${publishers}" =~ ^[1-9][0-9]*$ ]]; then
    echo "${topic} advertised by ${publishers} publisher(s)"
  else
    echo "ERROR: ${topic} has no publisher"
    failures=$((failures + 1))
  fi
}

check_topic_once_or_advertised() {
  local topic="$1"
  if timeout 3 ros2 topic echo --once "${topic}" >/dev/null 2>&1; then
    echo "${topic} OK"
    return
  fi
  local info
  info="$(ros2 topic info "${topic}" 2>/dev/null || true)"
  local publishers
  publishers="$(echo "${info}" | awk '/Publisher count:/ {print $3; exit}')"
  if [[ "${publishers}" =~ ^[1-9][0-9]*$ ]]; then
    echo "${topic} advertised by ${publishers} publisher(s); no sample within 3 s, likely one-shot"
  else
    echo "ERROR: ${topic} has no publisher and did not publish within 3 s"
    failures=$((failures + 1))
  fi
}

echo "Checking Python environment for ROS 2 Python nodes:"
echo "python3: $(which python3)"
python3 --version
if command -v conda >/dev/null 2>&1 && [[ "${CONDA_DEFAULT_ENV:-}" != "" ]]; then
  echo "WARNING: conda environment '${CONDA_DEFAULT_ENV}' is active. Run 'conda deactivate' before ROS 2 launch."
fi
if [[ "$(which python3)" != "/usr/bin/python3" ]]; then
  echo "WARNING: python3 is not /usr/bin/python3. ROS 2 Humble rclpy expects system Python 3.10."
fi

echo
echo "Checking /pfr/base_pose publisher count:"
base_pose_info="$(ros2 topic info /pfr/base_pose 2>/dev/null || true)"
echo "${base_pose_info}"
base_pose_publishers="$(echo "${base_pose_info}" | awk '/Publisher count:/ {print $3; exit}')"
if [[ "${base_pose_publishers}" != "1" ]]; then
  echo "ERROR: /pfr/base_pose Publisher count is '${base_pose_publishers:-missing}', expected 1"
  failures=$((failures + 1))
fi

echo
echo "Checking duplicate nodes:"
check_single_matching_node "mocap_yup_to_world_planar" '/mocap_yup_to_world_planar(_live)?$'
check_single_matching_node "base_velocity_estimator" '/base_velocity_estimator(_live)?$'
check_single_matching_node "pfr_high_level_control" '/pfr_high_level_control(_live)?$'
check_single_matching_node "floating_base_compensation_ik" '/floating_base_compensation_ik_(dry_run|experiment)$'

echo
echo "Checking required frames:"
check_frame_world /pfr/base_pose
check_frame_world /current_ee_pose_R
check_frame_world /high_level/right/ee_pose_ref
check_frame_world /high_level/right/ee_twist_ref

echo
echo "Checking required debug topics:"
check_topic_once /debug/base_twist_estimated
check_topic_once /debug/qdot_fixed_base_ik
check_topic_once /debug/qdot_base_compensation_ik
check_topic_once /debug/ee_velocity_command_2d
check_topic_once /debug/ee_velocity_arm_component_fixed
check_topic_once /debug/ee_velocity_arm_component
check_topic_once /debug/ee_velocity_base_component
check_topic_once /debug/ee_tracking_error_2d
check_topic_advertised /debug/circle_start_pose
check_topic_advertised /debug/circle_center_pose
check_topic_advertised /debug/circle_phase
check_topic_once_or_advertised /debug/ee_reference_jump

echo
echo "Command publisher state:"
command_info="$(ros2 topic info -v /dxl_velocity_controller/commands 2>/dev/null || true)"
if [[ -z "${command_info}" ]]; then
  echo "/dxl_velocity_controller/commands is not advertised"
elif echo "${command_info}" | grep -q "Unknown topic"; then
  echo "/dxl_velocity_controller/commands is not advertised"
else
  echo "${command_info}"
fi
if echo "${command_info}" | grep -Eq "floating_base_compensation_ik_(dry_run|experiment)"; then
  echo "ERROR: IK node is publishing /dxl_velocity_controller/commands"
  failures=$((failures + 1))
else
  echo "IK node is not a command publisher"
fi

if [[ "${failures}" -ne 0 ]]; then
  echo
  echo "NG: ${failures} check(s) failed."
  exit 1
fi

echo
echo "OK: live experiment topics look consistent."
