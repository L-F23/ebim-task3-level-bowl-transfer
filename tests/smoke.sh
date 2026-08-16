#!/usr/bin/env bash
set -Eeuo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${project_dir}"

bash -n run.sh bin/run_simulator.sh bin/run_policy.sh tests/smoke.sh
docker compose -f docker-compose.yml config --quiet

python3 -m py_compile \
  src/overlay/scripts/scenes/scene_robot_room_keyboard.py \
  src/overlay/task1_isaacsim/scripts/controllers/ros_joint_republisher.py \
  src/overlay/task1_isaacsim/services/browser_controller/app.py \
  src/overlay/task2_isaacsim/scripts/isaacsim_fr3duo_teleop_bridge_args.py \
  src/overlay/task2_isaacsim/scripts/isaacsim_fr3duo_teleop_bridge_core.py \
  src/overlay/task3_isaacsim/scripts/*.py

python3 - <<'PY'
import ast
from pathlib import Path

expected = {
    "front_camera",
    "head_camera",
    "left_wrist_camera",
    "right_wrist_camera",
}
tree = ast.parse(
    Path(
        "src/overlay/task1_isaacsim/services/browser_controller/app.py"
    ).read_text(encoding="utf-8")
)
feeds = None
for node in tree.body:
    if not isinstance(node, ast.Assign):
        continue
    if any(
        isinstance(target, ast.Name) and target.id == "DEFAULT_CAMERA_FEEDS"
        for target in node.targets
    ):
        feeds = ast.literal_eval(node.value)
        break
if feeds is None:
    raise SystemExit("DEFAULT_CAMERA_FEEDS not found")
actual = {feed["key"] for feed in feeds}
if actual != expected:
    raise SystemExit(f"unexpected browser camera feeds: {sorted(actual)}")
PY

python3 - <<'PY'
from pathlib import Path

import numpy as np

root = Path("src/overlay/task3_isaacsim/collected_data/adapted_policy")
expected = {
    "right_arm_table_manipulation_precontact.npy",
    "right_arm_bowl_close_level_lift_v3.npy",
    "right_arm_bowl_level_place_v3.npy",
}
actual = {path.name for path in root.glob("*.npy")}
if actual != expected:
    raise SystemExit(f"unexpected policy files: {sorted(actual)}")
for path in sorted(root.glob("*.npy")):
    actions = np.load(path, allow_pickle=False)
    if actions.ndim != 2 or actions.shape[1] != 20:
        raise SystemExit(f"invalid policy shape: {path} {actions.shape}")
    if not np.isfinite(actions).all():
        raise SystemExit(f"non-finite policy action: {path}")
    print(f"{path.name}: shape={actions.shape}")
PY

if rg -n '/home/ubuntu|Desktop/Liutong' \
    --glob '!README.md' --glob '!docs/**' --glob '!tests/smoke.sh' .; then
  echo "Host-specific absolute path found in runtime files" >&2
  exit 1
fi

test -s src/overlay/assets/robot_room.usd
for asset in a.usd b.usd c.usd d.usd e.usd f.usd \
    ikea_knock_box.glb ikea_scale.glb sink_boundary.usdc; do
  test -s "src/overlay/assets/${asset}"
done
test -s src/runtime/assets/bowl2.usd
test -s src/runtime/task1_isaacsim/scripts/isaac_bridge_constants.py
test -s src/runtime/task2_isaacsim/assets/lula/mobile_fr3_duo/mobile_fr3_duo_v0_2_lula.urdf
test -s src/runtime/third_party/franka_description/urdfs/mobile_fr3_duo_v0_2_franka_hand.usd
test -s Dockerfile
test -s README.md
echo "submission smoke checks passed"
