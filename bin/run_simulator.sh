#!/usr/bin/env bash
set -Eeuo pipefail

workspace=/workspace/EBiM_Challenge
scene="${workspace}/task3_isaacsim/scripts/scene_room.py"

rm -f /root/.cache/ov/_cache.lock
rm -rf /root/.cache/ov/DerivedDataCache/app_instance_lock0

view_args=(--head-camera-view)
if [[ "${TASK3_HEADLESS:-0}" == "1" ]]; then
  view_args=(--headless)
fi

exec /isaac-sim/python.sh "${scene}" \
  --gripper panda \
  --robot-usd "${workspace}/third_party/franka_description/urdfs/mobile_fr3_duo_v0_2_franka_hand.usd" \
  --room-usd "${workspace}/assets/robot_room.usd" \
  --head-placement B \
  --franka-root "${workspace}/task1_isaacsim" \
  --spine-initial-height 0.30 \
  --spine-keyboard-max 0.85 \
  --robot-x -4.599 \
  --robot-y 2.703 \
  --robot-yaw -90.0 \
  --base-control-backend root_kinematic \
  --dining-set-offset-y 0.14 \
  --disable-browser-command-topics \
  --freeze-support-objects \
  --assisted-grasp \
  "${view_args[@]}"
