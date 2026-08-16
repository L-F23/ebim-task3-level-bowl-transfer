# Third-party dependencies

The submission Dockerfile consumes these external components:

| Component | Pinned source | Purpose |
| --- | --- | --- |
| EBiM benchmark fork | vendored from `L-F23/benchmark@5d5943f17249b5c990d32562908f90d08db8605c` | Baseline room, ROS contracts, helper code, and assets |
| Franka description | `HCIS-Lab/franka_description@7b4a32f20b0a1fbcc0dd6bf781f0be0ac5c54899` | Mobile dual-FR3 USD, URDF, and meshes |
| NVIDIA Isaac Sim | `nvcr.io/nvidia/isaac-sim:5.1.0` | Physics, rendering, USD, and ROS bridge runtime |
| ROS 2 | `ros:jazzy-ros-base` | Policy, republisher, messages, and browser ROS graph |
| NumPy | Ubuntu/ROS image package | Deterministic trajectory loading and control math |

The room USD stored in `src/overlay/assets/robot_room.usd` is the final Task 3
scene used by the policy. The minimal baseline and Franka files are stored in
`src/runtime/`; their license and notice files are preserved. Existing EBiM
notices are retained in `NOTICE`. NVIDIA images remain subject to NVIDIA's
license and EULA; they are referenced by image name and are not redistributed
in this Git repository.
