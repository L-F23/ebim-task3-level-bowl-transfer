#!/usr/bin/env bash
set -Eeo pipefail

source /opt/ros/jazzy/setup.bash
set -u

workspace=/workspace/EBiM_Challenge
republisher="${workspace}/task1_isaacsim/scripts/controllers/ros_joint_republisher.py"
policy="${workspace}/task3_isaacsim/scripts/run_complete_task3_policy.py"

python3 "${republisher}" \
  --bridge-prefix /bridge \
  --isaac-prefix /isaac \
  --gripper-open-position 0.0 \
  --gripper-closed-position 0.04 \
  --gripper-invert \
  --disable-browser-command-topics &
republisher_pid=$!

cleanup() {
  kill "${republisher_pid}" 2>/dev/null || true
  wait "${republisher_pid}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ready=false
for _ in $(seq 1 120); do
  if ! kill -0 "${republisher_pid}" 2>/dev/null; then
    echo "[submission] ROS joint republisher exited before readiness" >&2
    exit 1
  fi
  if timeout 2 ros2 topic echo --once \
      /isaac/base_odometry nav_msgs/msg/Odometry \
      >/dev/null 2>&1 && \
    timeout 2 ros2 topic echo --once \
      /bridge/right_joint_states sensor_msgs/msg/JointState \
      >/dev/null 2>&1; then
    ready=true
    break
  fi
  sleep 2
done

if [[ "${ready}" != "true" ]]; then
  echo "[submission] timed out waiting for the Task 3 simulator" >&2
  exit 1
fi

echo "[submission] simulator ready; starting complete Task 3 policy"
python3 "${policy}"
echo "[submission] TASK3_POLICY_COMPLETE"
