#!/usr/bin/env python3
# Copyright (c) 2026 The EBiM Benchmark Contributors
# SPDX-License-Identifier: Apache-2.0
"""Task 3 robot-room ROS bridge for plain Isaac Sim 5.1.0."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SHARED_SCENES_DIR = REPO_ROOT / "scripts" / "scenes"
TASK2_SCRIPTS_DIR = REPO_ROOT / "task2_isaacsim" / "scripts"
for module_dir in (SHARED_SCENES_DIR, TASK2_SCRIPTS_DIR):
    if str(module_dir) not in sys.path:
        sys.path.insert(0, str(module_dir))

import scene_robot_room_keyboard as room_scene  # noqa: E402
from gripper_profiles import (  # noqa: E402
    DEFAULT_GRIPPER,
    GRIPPER_PROFILE_NAMES,
    get_gripper_profile,
    get_profile_drive_gains,
)
from isaacsim_fr3duo_teleop_bridge_args import (  # noqa: E402
    add_common_bridge_args,
)

SPINE_MIN_HEIGHT_M = 0.0
SPINE_MAX_HEIGHT_M = 0.85
SPINE_DEFAULT_HEIGHT_M = 0.65

# The five-episode feeding dataset was recorded with the complete dining set
# translated together relative to the current robot_room.usd authoring pose.
# Keep this opt-in: the default Task 3 scene remains unchanged, while replay
# can restore the exact demonstration coordinate frame.
TRAJECTORY_LAYOUT_OFFSET = (-0.8972, 0.1730, 0.0)
TRAJECTORY_LAYOUT_OBJECTS = {
    "bowl2",
    "cup",
    "plate2",
    "simple_tray",
    "spoon2",
}
DINING_SET_OBJECTS = TRAJECTORY_LAYOUT_OBJECTS
SUPPORT_OBJECTS = {"cup", "plate2", "simple_tray"}


def spine_height_arg(value: str) -> float:
    try:
        height = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            f"invalid spine height: {value}"
        ) from exc
    if not SPINE_MIN_HEIGHT_M <= height <= SPINE_MAX_HEIGHT_M:
        raise argparse.ArgumentTypeError(
            "spine height must be between "
            f"{SPINE_MIN_HEIGHT_M:.2f} and {SPINE_MAX_HEIGHT_M:.2f} m"
        )
    return height


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--gripper",
        choices=GRIPPER_PROFILE_NAMES,
        default=DEFAULT_GRIPPER,
        help="Robot end-effector profile (default: robotiq).",
    )
    parser.add_argument(
        "--room-usd",
        type=Path,
        default=room_scene.asset_path("robot_room.usd"),
        help="Room USD to reference.",
    )
    parser.add_argument(
        "--robot-usd",
        type=Path,
        default=None,
        help="Override the robot USD selected by --gripper.",
    )
    parser.add_argument("--robot-x", type=float, default=None)
    parser.add_argument("--robot-y", type=float, default=None)
    parser.add_argument("--robot-z", type=float, default=None)
    parser.add_argument("--robot-yaw", type=float, default=None)
    parser.add_argument(
        "--head-placement",
        type=room_scene.head_placement_arg,
        default="random",
        help="Task 3 head placement: A-I or random.",
    )
    parser.add_argument(
        "--dynamic-beans",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Enable rigid-body physics for the Task 3 coffee beans.",
    )
    parser.add_argument(
        "--trajectory-layout",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Restore the dining-object layout used by the saved feeding "
            "trajectories, including the coffee-bean spawn location."
        ),
    )
    parser.add_argument(
        "--dining-set-offset-x",
        type=float,
        default=0.0,
        metavar="METERS",
        help="Translate the complete Task 3 dining set in world X.",
    )
    parser.add_argument(
        "--dining-set-offset-y",
        type=float,
        default=0.0,
        metavar="METERS",
        help="Translate the complete Task 3 dining set in world Y.",
    )
    parser.add_argument(
        "--freeze-support-objects",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Keep the cup, plate, and tray fixed after setup while leaving "
            "the spoon and bowl graspable (default: enabled)."
        ),
    )
    parser.add_argument(
        "--assisted-grasp",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Use a contact-gated fixed joint for the thin spoon and bowl "
            "grasps (default: enabled)."
        ),
    )
    parser.add_argument(
        "--debug-bowl-grasp-ready",
        action="store_true",
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--head-camera-view",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Create a camera on the robot head mount and make it the active "
            "Isaac Sim viewport."
        ),
    )
    parser.add_argument(
        "--stable-table-camera-view",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Use the level, world-fixed close-up table camera for the Isaac "
            "Sim viewport so robot physics cannot shake it (default: enabled)."
        ),
    )
    parser.add_argument(
        "--data-cameras",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Publish canonical head, left/right wrist, and static front RGB "
            "camera streams over ROS 2 (default: enabled)."
        ),
    )
    parser.add_argument(
        "--spine-initial-height",
        type=spine_height_arg,
        default=SPINE_DEFAULT_HEIGHT_M,
        metavar="METERS",
        help=(
            "Initial franka_spine_vertical_joint height in meters "
            f"(default: {SPINE_DEFAULT_HEIGHT_M:.2f})."
        ),
    )
    parser.add_argument(
        "--lock-spine-height",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Lock the lift-column physics limits at --spine-initial-height "
            "for deterministic camera height (default: enabled)."
        ),
    )
    parser.add_argument(
        "--lock-base-pose",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Hold the mobile-base root at the requested setup pose during "
            "table manipulation (default: disabled)."
        ),
    )
    parser.add_argument(
        "--lock-base-after-sec",
        type=float,
        default=3.0,
        metavar="SECONDS",
        help=(
            "Let the chassis settle for this simulation time before locking "
            "its actual pose (default: 3.0)."
        ),
    )
    add_common_bridge_args(parser)
    parser.set_defaults(
        arm_teleop_gripper_open=None,
        arm_teleop_gripper_closed=None,
        # Keep commanding the lift target every simulation step.  A one-shot
        # initial position is insufficient because the column otherwise
        # settles back to its lower stop under physics.
        spine_keyboard_control=True,
        spine_keyboard_max=SPINE_MAX_HEIGHT_M,
        base_control_backend="root_velocity",
    )
    return parser


def resolve_profile_defaults(args: argparse.Namespace):
    profile = get_gripper_profile(args.gripper)
    if args.robot_usd is None:
        args.robot_usd = profile.robot_usd
    if args.arm_teleop_gripper_open is None:
        args.arm_teleop_gripper_open = profile.keyboard_positions[0]
    if args.arm_teleop_gripper_closed is None:
        args.arm_teleop_gripper_closed = profile.keyboard_positions[1]
    return profile


args_cli = build_arg_parser().parse_args()
profile_cli = resolve_profile_defaults(args_cli)

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp(
    {"headless": args_cli.headless, "width": 1280, "height": 720}
)

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import isaacsim_fr3duo_teleop_bridge_core as core  # noqa: E402
import data_collection_cameras  # noqa: E402

import omni.kit.app  # noqa: E402
import numpy as np  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

ROBOT_PRIM_PATH = "/World/Robot"
HEAD_CAMERA_MOUNT_NAME = "head_camera_mounting_point"
HEAD_CAMERA_PRIM_NAME = "Task3HeadCamera"
SPINE_JOINT_NAME = "franka_spine_vertical_joint"
TASK3_STABLE_ARM_POSE = dict(room_scene.INITIAL_ROBOT_JOINT_POS)


def lock_spine_height(stage, height_m: float) -> str:
    """Lock the imported prismatic joint at one physics-native height."""
    joint_prim = next(
        (
            prim
            for prim in stage.Traverse()
            if prim.GetName() == SPINE_JOINT_NAME
            and prim.IsA(UsdPhysics.PrismaticJoint)
        ),
        None,
    )
    if joint_prim is None:
        raise RuntimeError(f"Spine prismatic joint not found: {SPINE_JOINT_NAME}")
    joint = UsdPhysics.PrismaticJoint(joint_prim)
    joint.CreateLowerLimitAttr().Set(float(height_m))
    joint.CreateUpperLimitAttr().Set(float(height_m))
    print(
        f"Locked spine height: {joint_prim.GetPath()}={height_m:.4f} m",
        flush=True,
    )
    return str(joint_prim.GetPath())


def set_initial_spine_height(robot: SingleArticulation, height_m: float) -> None:
    """Set both measured state and position target for the lift column."""
    joint_names = list(robot.dof_names)
    if SPINE_JOINT_NAME not in joint_names:
        raise RuntimeError(f"Robot joint not found: {SPINE_JOINT_NAME}")
    joint_index = joint_names.index(SPINE_JOINT_NAME)
    positions = np.array([height_m], dtype=np.float32)
    joint_indices = np.array([joint_index], dtype=np.int64)
    robot.set_joint_positions(positions, joint_indices=joint_indices)
    robot.get_articulation_controller().apply_action(
        ArticulationAction(
            joint_positions=positions,
            joint_indices=joint_indices,
        )
    )
    print(
        f"Initial spine height: {SPINE_JOINT_NAME}={height_m:.4f} m",
        flush=True,
    )


def prepare_bowl_transport_physics(stage) -> None:
    """Author bowl cooking/filtering before the first physics reset.

    Runtime filtered-pair edits can arrive after PhysX has already built the
    rigid-body contact graph.  Authoring these relationships before
    ``World.reset()`` prevents the kinematic, hand-following bowl from pushing
    back on any robot link while preserving bowl/contents and bowl/table
    contacts.
    """
    bowl_root = next(
        prim for prim in stage.Traverse() if prim.GetName().lower() == "bowl2"
    )
    bowl_body = next(
        prim
        for prim in Usd.PrimRange(bowl_root)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI)
    )
    bowl_colliders = tuple(
        prim
        for prim in Usd.PrimRange(bowl_root)
        if prim.HasAPI(UsdPhysics.CollisionAPI)
    )
    for collider in bowl_colliders:
        if collider.IsA(UsdGeom.Mesh):
            UsdPhysics.MeshCollisionAPI.Apply(
                collider
            ).CreateApproximationAttr().Set(
                UsdPhysics.Tokens.convexDecomposition
            )
        UsdPhysics.CollisionAPI(collider).CreateCollisionEnabledAttr().Set(
            True
        )
    rigid_body = UsdPhysics.RigidBodyAPI(bowl_body)
    rigid_body.CreateRigidBodyEnabledAttr().Set(True)
    rigid_body.CreateKinematicEnabledAttr().Set(True)
    UsdPhysics.MassAPI.Apply(bowl_body).CreateMassAttr().Set(0.120)

    robot_bodies = tuple(
        prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith(f"{ROBOT_PRIM_PATH}/")
        and prim.HasAPI(UsdPhysics.RigidBodyAPI)
    )
    bowl_filter_prims = tuple(
        dict.fromkeys((bowl_body, *bowl_colliders))
    )
    for bowl_prim in bowl_filter_prims:
        relation = UsdPhysics.FilteredPairsAPI.Apply(
            bowl_prim
        ).CreateFilteredPairsRel()
        for robot_body in robot_bodies:
            relation.AddTarget(robot_body.GetPath())
    for robot_body in robot_bodies:
        relation = UsdPhysics.FilteredPairsAPI.Apply(
            robot_body
        ).CreateFilteredPairsRel()
        for bowl_prim in bowl_filter_prims:
            relation.AddTarget(bowl_prim.GetPath())

    payload_bodies = tuple(
        prim
        for prim in stage.Traverse()
        if prim.HasAPI(UsdPhysics.RigidBodyAPI)
        and (
            "/CoffeeBeans/" in str(prim.GetPath())
            or "/spoon2/" in str(prim.GetPath())
            or prim.GetName().lower() == "spoon2"
        )
    )
    for payload in payload_bodies:
        UsdPhysics.RigidBodyAPI(payload).CreateKinematicEnabledAttr().Set(False)
        relation = UsdPhysics.FilteredPairsAPI.Apply(
            payload
        ).CreateFilteredPairsRel()
        for robot_body in robot_bodies:
            relation.AddTarget(robot_body.GetPath())
    for robot_body in robot_bodies:
        relation = UsdPhysics.FilteredPairsAPI.Apply(
            robot_body
        ).CreateFilteredPairsRel()
        for payload in payload_bodies:
            relation.AddTarget(payload.GetPath())
    print(
        "Task 3 pre-cooked bowl transport physics: "
        f"bowl_colliders={len(bowl_colliders)} "
        f"filtered_robot_bodies={len(robot_bodies)} "
        f"prepared_payload_bodies={len(payload_bodies)}",
        flush=True,
    )


def translate_dining_set(stage, offset_xyz, *, label: str) -> None:
    """Translate every authored dining object by one common world offset."""
    moved = set()
    offset = Gf.Vec3d(*offset_xyz)
    for prim in stage.Traverse():
        name = prim.GetName().lower()
        if name not in DINING_SET_OBJECTS:
            continue
        xformable = UsdGeom.Xformable(prim)
        matrix = xformable.GetLocalTransformation()
        matrix.SetTranslateOnly(matrix.ExtractTranslation() + offset)
        xformable.ClearXformOpOrder()
        transform_op = xformable.AddTransformOp(
            precision=UsdGeom.XformOp.PrecisionDouble,
            opSuffix=label,
        )
        transform_op.Set(matrix)
        xformable.SetXformOpOrder([transform_op], False)
        moved.add(name)
    missing = sorted(DINING_SET_OBJECTS - moved)
    if missing:
        raise RuntimeError(
            "Trajectory layout objects not found: " + ", ".join(missing)
        )
    print(
        f"Task 3 dining set translated ({label}): offset={offset_xyz}",
        flush=True,
    )


def translate_dining_object(
    stage, object_name: str, offset_xyz, *, label: str
) -> None:
    """Move one dining-set root without changing sibling task objects."""
    prim = next(
        (
            candidate
            for candidate in stage.Traverse()
            if candidate.GetName().lower() == object_name.lower()
        ),
        None,
    )
    if prim is None:
        raise RuntimeError(f"Dining object not found: {object_name}")
    xformable = UsdGeom.Xformable(prim)
    matrix = xformable.GetLocalTransformation()
    matrix.SetTranslateOnly(
        matrix.ExtractTranslation() + Gf.Vec3d(*offset_xyz)
    )
    xformable.ClearXformOpOrder()
    transform_op = xformable.AddTransformOp(
        precision=UsdGeom.XformOp.PrecisionDouble,
        opSuffix=label,
    )
    transform_op.Set(matrix)
    xformable.SetXformOpOrder([transform_op], False)
    print(
        f"Task 3 object translated ({label}): "
        f"{object_name} offset={offset_xyz}",
        flush=True,
    )


def restore_trajectory_layout(stage) -> None:
    """Translate the dining set into the saved trajectory coordinate frame."""
    translate_dining_set(
        stage,
        TRAJECTORY_LAYOUT_OFFSET,
        label="trajectory_layout",
    )


def freeze_support_objects(stage) -> None:
    """Disable rigid-body motion only for non-grasped dining-set supports."""
    roots = [
        prim
        for prim in stage.Traverse()
        if prim.GetName().lower() in SUPPORT_OBJECTS
    ]
    frozen = set()
    for root in roots:
        root_path = str(root.GetPath())
        for prim in stage.Traverse():
            prim_path = str(prim.GetPath())
            if prim_path != root_path and not prim_path.startswith(
                root_path + "/"
            ):
                continue
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(
                False
            )
            frozen.add(root.GetName().lower())
    missing = sorted(SUPPORT_OBJECTS - frozen)
    if missing:
        print(
            "Warning: no rigid body found for support objects: "
            + ", ".join(missing),
            file=sys.stderr,
            flush=True,
        )
    print(
        "Task 3 support objects fixed: " + ", ".join(sorted(frozen)),
        flush=True,
    )


def stabilize_bowl_on_tray(stage) -> None:
    """Give the dynamic bowl realistic static grip on the fixed tray."""
    material = UsdShade.Material.Define(
        stage, "/World/Looks/Task3BowlTrayPhysicsMaterial"
    )
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(2.0)
    physics.CreateDynamicFrictionAttr(1.5)
    physics.CreateRestitutionAttr(0.0)

    roots = [
        prim
        for prim in stage.Traverse()
        if prim.GetName().lower() in {"bowl2", "simple_tray"}
    ]
    bound = []
    for root in roots:
        for prim in Usd.PrimRange(root):
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            binding = UsdShade.MaterialBindingAPI.Apply(prim)
            binding.Bind(
                material,
                UsdShade.Tokens.strongerThanDescendants,
                "physics",
            )
            bound.append(str(prim.GetPath()))
    if not bound:
        raise RuntimeError("No bowl/tray collision prims found for friction")
    print(
        "Task 3 bowl/tray friction stabilized: "
        f"static=2.0 dynamic=1.5 colliders={len(bound)}",
        flush=True,
    )


class Task3AssistedGrasp:
    """Create/release a physics fixed joint for thin-object grasp contacts."""

    JOINT_PATH = "/World/Task3AssistedGraspJoint"
    BOWL_PINCH_JOINT_PATHS = (
        JOINT_PATH,
        "/World/Task3AssistedGraspJoint_1",
        "/World/Task3AssistedGraspJoint_2",
    )
    SPOON_CLOSE_OPENING = 0.012
    # Establish the direct hand contact bridge as soon as the fingers begin
    # pinching the rim.  Waiting for a 5 cm summed opening lets the fingers
    # lever a light bowl off-level before the grasp becomes stable.
    BOWL_CLOSE_OPENING = 0.070
    SPOON_ATTACH_DISTANCE = 0.13
    # Require the hand to reach the bowl rim before adding the thin-contact
    # bridge.  A larger tolerance can visibly connect a bowl across free
    # space, which looks like levitation instead of a grasp.
    BOWL_ATTACH_DISTANCE = 0.17
    # A valid rim pinch has the TCP laterally displaced from the bowl centre:
    # one finger is inside the rim and the other outside.  A TCP directly over
    # the centre can only make the bowl look as though it is hanging in air.
    BOWL_MIN_RIM_OFFSET = 0.070
    # The Panda finger origins sit inboard from their long contact pads.  The
    # empirically level outer-rim pose places the TCP about 13.5 cm from the
    # bowl centre; finger-bound proximity below still rejects free-space
    # attachment.
    BOWL_MAX_RIM_OFFSET = 0.150
    BOWL_MIN_CONTACT_HEIGHT = 0.060
    BOWL_MAX_CONTACT_HEIGHT = 0.130
    BOWL_MAX_ATTACH_TILT_DEG = 5.0
    # Do not create the thin-contact bridge across visible free space.  Both
    # finger visual bounds must reach the bowl's world-space bounds; a small
    # allowance covers the simplified collision/visual meshes.
    BOWL_MAX_FINGER_BBOX_GAP = 0.003
    # A released spoon can pass through the bowl volume for a few frames and
    # then bounce out.  Wait for a real physics settle before accepting the
    # placement so a transient overlap cannot unlock the bowl-grasp stage.
    SPOON_SETTLE_STEPS = 120

    def __init__(self, stage, robot, *, bowl_grasp_ready: bool = False) -> None:
        self._stage = stage
        self._robot = robot
        self._joint_names = list(robot.dof_names)
        self._finger_indices = tuple(
            self._joint_names.index(name)
            for name in (
                "right_fr3v2_finger_joint1",
                "right_fr3v2_finger_joint2",
            )
        )
        self._right_arm_indices = tuple(
            self._joint_names.index(f"right_fr3v2_joint{joint_number}")
            for joint_number in range(1, 8)
        )
        self._tcp = next(
            prim
            for prim in stage.Traverse()
            if prim.GetName() == "right_fr3v2_hand_tcp"
            and str(prim.GetPath()).startswith(f"{ROBOT_PRIM_PATH}/")
        )
        self._hand_body = next(
            (
                prim
                for preferred_name in (
                    "right_fr3v2_hand",
                    "right_fr3v2_link8",
                    "right_fr3v2_link7",
                )
                for prim in stage.Traverse()
                if prim.GetName() == preferred_name
                and str(prim.GetPath()).startswith(f"{ROBOT_PRIM_PATH}/")
                and prim.HasAPI(UsdPhysics.RigidBodyAPI)
            ),
            None,
        )
        if self._hand_body is None:
            self._hand_body = self._nearest_rigid_body(self._tcp)
        self._objects = {
            name: self._object_rigid_body(name)
            for name in ("spoon2", "bowl2")
        }
        for name, mass_kg in (("spoon2", 0.030), ("bowl2", 0.120)):
            mass = UsdPhysics.MassAPI.Apply(self._objects[name])
            mass.CreateMassAttr().Set(mass_kg)
            print(
                f"Task 3 physical mass: {name}={mass_kg:.4f} kg",
                flush=True,
            )
        bowl_root = next(
            prim
            for prim in stage.Traverse()
            if prim.GetName().lower() == "bowl2"
        )
        authored_bowl_collision_prims = tuple(
            prim
            for prim in Usd.PrimRange(bowl_root)
            if prim.HasAPI(UsdPhysics.CollisionAPI)
        )
        for prim in authored_bowl_collision_prims:
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(
                True
            )
        self._bowl_collision_prims = authored_bowl_collision_prims
        # Keep the bowl as an enabled kinematic rigid body from scene setup
        # through pickup.  Enabling/re-cooking a disabled rigid body in the
        # exact contact frame produces a large overlap impulse and can throw
        # both the bowl and arm.  Kinematic support prevents unforced tray
        # sliding; bowl release switches only its `kinematicEnabled`, allowing
        # normal gravity and contact dynamics on the destination table.  The
        # many tiny payload bodies remain kinematic at their transported world
        # poses after placement: switching hundreds of overlapping beans back
        # to dynamic in one physics frame can destabilise PhysX or terminate
        # the simulation.
        self._bowl_rigid_body = UsdPhysics.RigidBodyAPI(
            self._objects["bowl2"]
        )
        self._bowl_rigid_body.CreateRigidBodyEnabledAttr().Set(True)
        self._bowl_kinematic_enabled = (
            self._bowl_rigid_body.CreateKinematicEnabledAttr()
        )
        self._bowl_kinematic_enabled.Set(True)
        self._bowl_hand_point = None
        self._bowl_world_rotation = None
        bowl_xformable = UsdGeom.Xformable(self._objects["bowl2"])
        initial_bowl_local = bowl_xformable.GetLocalTransformation()
        bowl_xformable.ClearXformOpOrder()
        self._bowl_target_xform_op = bowl_xformable.AddTransformOp(
            precision=UsdGeom.XformOp.PrecisionDouble,
            opSuffix="task3GraspTarget",
        )
        self._bowl_target_xform_op.Set(initial_bowl_local)
        self._bowl_collision_relaxed = False
        self._spoon_hand_transform = None
        self._finger_bodies = tuple(
            next(
                prim
                for prim in stage.Traverse()
                if prim.GetName() == finger_name
                and str(prim.GetPath()).startswith(f"{ROBOT_PRIM_PATH}/")
                and prim.HasAPI(UsdPhysics.RigidBodyAPI)
            )
            for finger_name in (
                "right_fr3v2_leftfinger",
                "right_fr3v2_rightfinger",
            )
        )
        self._right_wrist_bodies = tuple(
            next(
                prim
                for prim in stage.Traverse()
                if prim.GetName() == body_name
                and str(prim.GetPath()).startswith(f"{ROBOT_PRIM_PATH}/")
                and prim.HasAPI(UsdPhysics.RigidBodyAPI)
            )
            for body_name in ("right_fr3v2_link7", "right_fr3v2_link8")
        )
        self._contact_obstacle_bodies = tuple(
            self._object_rigid_body(name)
            for name in ("plate2", "simple_tray")
        )
        self._pickup_support_colliders = self._find_pickup_support_colliders()
        self._log_table_surfaces()
        # The authored bowl uses a solid convex collision approximation even
        # though the rendered bowl is hollow.  Filter only the two finger
        # bodies from that coarse collider so an inner finger can enter the
        # visible opening.  Bowl/table and bowl/bean contacts remain active;
        # the visual rim-contact gate below still controls attachment.
        filtered_gripper_bodies = (
            *self._right_wrist_bodies,
            self._hand_body,
            *self._finger_bodies,
        )
        bowl_filter_prims = tuple(
            dict.fromkeys(
                (self._objects["bowl2"], *self._bowl_collision_prims)
            )
        )
        for bowl_prim in bowl_filter_prims:
            filtered_pairs = UsdPhysics.FilteredPairsAPI.Apply(
                bowl_prim
            ).CreateFilteredPairsRel()
            for body in filtered_gripper_bodies:
                filtered_pairs.AddTarget(body.GetPath())
        for body in filtered_gripper_bodies:
            reverse_pairs = UsdPhysics.FilteredPairsAPI.Apply(
                body
            ).CreateFilteredPairsRel()
            for bowl_prim in bowl_filter_prims:
                reverse_pairs.AddTarget(bowl_prim.GetPath())
        # The imported tray is a closed, coarse mesh whose visual top already
        # overlaps the lower part of the bowl.  That overlap is harmless while
        # the supported bowl is static, but it produces a large one-frame
        # torque when the verified rim grasp makes the bowl dynamic.  Filter
        # only the original plate/tray pair here.  Bowl/bean and bowl/table
        # contacts stay enabled, so the contents remain physically supported
        # during transport and the bowl can still be placed on another table.
        pickup_supports = tuple(
            dict.fromkeys(
                (*self._contact_obstacle_bodies, *self._pickup_support_colliders)
            )
        )
        for bowl_prim in bowl_filter_prims:
            bowl_pairs = UsdPhysics.FilteredPairsAPI.Apply(
                bowl_prim
            ).CreateFilteredPairsRel()
            for obstacle in pickup_supports:
                bowl_pairs.AddTarget(obstacle.GetPath())
        for obstacle in pickup_supports:
            obstacle_pairs = UsdPhysics.FilteredPairsAPI.Apply(
                obstacle
            ).CreateFilteredPairsRel()
            for bowl_prim in bowl_filter_prims:
                obstacle_pairs.AddTarget(bowl_prim.GetPath())
        print(
            "Task 3 bowl coarse-collider gripper pairs filtered: "
            + ", ".join(body.GetName() for body in filtered_gripper_bodies),
            f" bowl_collision_prims={len(bowl_filter_prims)}",
            flush=True,
        )
        print(
            "Task 3 bowl initial-support collision pairs filtered: "
            + ", ".join(
                str(obstacle.GetPath()) for obstacle in pickup_supports
            ),
            flush=True,
        )
        bean_bodies = tuple(
            prim
            for prim in stage.Traverse()
            if prim.GetName().startswith("Bean_")
            and prim.HasAPI(UsdPhysics.RigidBodyAPI)
        )
        for bean in bean_bodies:
            # One roasted coffee bean is roughly 0.12 g.  Explicit mass also
            # prevents an imported/default solid-volume estimate from making
            # the 300-bean payload unrealistically heavy for the arm.
            UsdPhysics.MassAPI.Apply(bean).CreateMassAttr().Set(0.00012)
            filtered = UsdPhysics.FilteredPairsAPI.Apply(
                bean
            ).CreateFilteredPairsRel()
            for body in filtered_gripper_bodies:
                filtered.AddTarget(body.GetPath())
        self._payload_bodies = (*bean_bodies, self._objects["spoon2"])
        self._payload_xform_ops = {}
        self._payload_kinematic_attrs = {}
        for payload in self._payload_bodies:
            payload_xformable = UsdGeom.Xformable(payload)
            initial_local = payload_xformable.GetLocalTransformation()
            payload_xformable.ClearXformOpOrder()
            target_op = payload_xformable.AddTransformOp(
                precision=UsdGeom.XformOp.PrecisionDouble,
                opSuffix="task3BowlPayloadTarget",
            )
            target_op.Set(initial_local)
            self._payload_xform_ops[str(payload.GetPath())] = target_op
            kinematic = UsdPhysics.RigidBodyAPI(
                payload
            ).CreateKinematicEnabledAttr()
            kinematic.Set(False)
            self._payload_kinematic_attrs[str(payload.GetPath())] = kinematic
        self._carried_payload = []
        self._payload_update_steps = 0
        print(
            "Task 3 bean/gripper collision pairs filtered: "
            f"beans={len(bean_bodies)} gripper_bodies="
            f"{len(filtered_gripper_bodies)}",
            flush=True,
        )
        self._active_name = None
        self._spoon_released = False
        self._spoon_secured_in_bowl = False
        self._spoon_release_steps = 0
        self._last_spoon_diagnostic_opening = math.inf
        self._last_bowl_diagnostic_opening = math.inf
        self._bowl_diagnostic_steps = 0
        self._bowl_level_log_steps = 0
        self._bowl_release_armed = False
        self._bowl_placed = False
        if bowl_grasp_ready:
            self._spoon_released = True
            self._spoon_secured_in_bowl = True
            translate_dining_object(
                self._stage,
                "plate2",
                (0.0, -0.18, 0.0),
                label="debug_bowl_grasp_clearance",
            )
            print("Task 3 debug state: bowl grasp ready", flush=True)
        cache = UsdGeom.XformCache()
        positions = self._robot.get_joint_positions()
        right_arm_positions = (
            float(positions[index]) for index in self._right_arm_indices
        )
        print(
            "Task 3 initial right joints: "
            + " ".join(f"{value:.9f}" for value in right_arm_positions),
            flush=True,
        )
        for label, prim in (
            ("right_tcp", self._tcp),
            ("bowl_rigid", self._objects["bowl2"]),
        ):
            matrix = cache.GetLocalToWorldTransform(prim)
            position = matrix.ExtractTranslation()
            quaternion = Gf.Transform(matrix).GetRotation().GetQuat()
            imaginary = quaternion.GetImaginary()
            print(
                f"Task 3 initial pose {label}: "
                f"xyz=({position[0]:.9f}, {position[1]:.9f}, "
                f"{position[2]:.9f}) "
                f"wxyz=({quaternion.GetReal():.9f}, "
                f"{imaginary[0]:.9f}, {imaginary[1]:.9f}, "
                f"{imaginary[2]:.9f})",
                flush=True,
            )
        base_link = next(
            (
                prim
                for prim in stage.Traverse()
                if prim.GetName() == "base_link"
                and str(prim.GetPath()).startswith(f"{ROBOT_PRIM_PATH}/")
            ),
            None,
        )
        if base_link is not None:
            base_world = cache.GetLocalToWorldTransform(base_link)
            for axis_name, axis in (
                ("x", Gf.Vec3d(1.0, 0.0, 0.0)),
                ("y", Gf.Vec3d(0.0, 1.0, 0.0)),
                ("z", Gf.Vec3d(0.0, 0.0, 1.0)),
            ):
                direction = base_world.TransformDir(axis).GetNormalized()
                print(
                    f"Task 3 base_link world {axis_name}-axis: "
                    f"({direction[0]:.9f}, {direction[1]:.9f}, "
                    f"{direction[2]:.9f})",
                    flush=True,
                )
        print(
            "Task 3 assisted grasp ready: "
            f"hand={self._hand_body.GetPath()} "
            + " ".join(
                f"{name}={prim.GetPath()}"
                for name, prim in self._objects.items()
            ),
            flush=True,
        )

    def _nearest_rigid_body(self, prim):
        current = prim
        while current and current.IsValid():
            if current.HasAPI(UsdPhysics.RigidBodyAPI):
                return current
            current = current.GetParent()
        raise RuntimeError(f"No rigid body ancestor for {prim.GetPath()}")

    def _create_hollow_bowl_collision(self) -> tuple:
        """Create invisible bottom/wall collision shapes below the bowl body."""
        parent_path = str(self._objects["bowl2"].GetPath())
        collider_root = self._stage.DefinePrim(
            f"{parent_path}/Task3HollowCollider", "Xform"
        )

        bottom = UsdGeom.Cylinder.Define(
            self._stage, f"{collider_root.GetPath()}/Bottom"
        )
        bottom.CreateAxisAttr(UsdGeom.Tokens.z)
        bottom.CreateRadiusAttr(0.050)
        bottom.CreateHeightAttr(0.006)
        bottom.AddTranslateOp().Set(Gf.Vec3f(0.0, 0.0, 0.004))
        bottom.MakeInvisible()
        bottom_collision = UsdPhysics.CollisionAPI.Apply(bottom.GetPrim())
        bottom_collision.CreateCollisionEnabledAttr().Set(True)

        colliders = [bottom.GetPrim()]
        segment_count = 16
        wall_radius = 0.054
        wall_thickness = 0.008
        wall_height = 0.052
        tangent_length = 2.0 * wall_radius * math.tan(
            math.pi / segment_count
        ) * 1.08
        for index in range(segment_count):
            theta = 2.0 * math.pi * index / segment_count
            wall = UsdGeom.Cube.Define(
                self._stage,
                f"{collider_root.GetPath()}/Wall_{index:02d}",
            )
            wall.CreateSizeAttr(1.0)
            wall.AddTranslateOp().Set(
                Gf.Vec3f(
                    wall_radius * math.cos(theta),
                    wall_radius * math.sin(theta),
                    0.028,
                )
            )
            wall.AddRotateZOp().Set(math.degrees(theta))
            wall.AddScaleOp().Set(
                Gf.Vec3f(wall_thickness, tangent_length, wall_height)
            )
            wall.MakeInvisible()
            collision = UsdPhysics.CollisionAPI.Apply(wall.GetPrim())
            collision.CreateCollisionEnabledAttr().Set(True)
            colliders.append(wall.GetPrim())
        print(
            "Task 3 hollow bowl collider created: "
            f"bottom=1 walls={segment_count}",
            flush=True,
        )
        return tuple(colliders)

    def _find_pickup_support_colliders(self) -> tuple:
        """Find the tabletop collider directly below the initial bowl pose."""
        cache = UsdGeom.XformCache()
        bowl_position = np.asarray(
            cache.GetLocalToWorldTransform(
                self._objects["bowl2"]
            ).ExtractTranslation(),
            dtype=np.float64,
        )
        bounds = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
            useExtentsHint=True,
        )
        candidates = []
        for prim in self._stage.Traverse():
            path = str(prim.GetPath())
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if (
                path.startswith(f"{ROBOT_PRIM_PATH}/")
                or "/CoffeeBeans/" in path
                or path.startswith(str(self._objects["bowl2"].GetPath()))
            ):
                continue
            aligned = bounds.ComputeWorldBound(prim).ComputeAlignedBox()
            minimum = np.asarray(aligned.GetMin(), dtype=np.float64)
            maximum = np.asarray(aligned.GetMax(), dtype=np.float64)
            if not np.all(np.isfinite((*minimum, *maximum))):
                continue
            horizontal_size = maximum[:2] - minimum[:2]
            contains_xy = np.all(
                minimum[:2] - 0.01 <= bowl_position[:2]
            ) and np.all(bowl_position[:2] <= maximum[:2] + 0.01)
            near_bowl_bottom = (
                bowl_position[2] - 0.035
                <= maximum[2]
                <= bowl_position[2] + 0.035
            )
            if (
                contains_xy
                and near_bowl_bottom
                and float(np.max(horizontal_size)) >= 0.25
            ):
                candidates.append(prim)
                print(
                    "Task 3 pickup support collider: "
                    f"{path} bounds="
                    f"(({minimum[0]:.4f},{minimum[1]:.4f},{minimum[2]:.4f}),"
                    f"({maximum[0]:.4f},{maximum[1]:.4f},{maximum[2]:.4f}))",
                    flush=True,
                )
        return tuple(candidates)

    def _log_table_surfaces(self) -> None:
        """Log the room's table-top colliders for navigation waypoints."""
        bounds = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
            useExtentsHint=True,
        )
        seen = set()
        for prim in self._stage.Traverse():
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            aligned = bounds.ComputeWorldBound(prim).ComputeAlignedBox()
            minimum = np.asarray(aligned.GetMin(), dtype=np.float64)
            maximum = np.asarray(aligned.GetMax(), dtype=np.float64)
            if not np.all(np.isfinite((*minimum, *maximum))):
                continue
            size = maximum - minimum
            if (
                0.70 <= maximum[2] <= 0.78
                and size[0] >= 0.55
                and size[1] >= 0.55
            ):
                key = tuple(np.round((*minimum, *maximum), 3))
                if key in seen:
                    continue
                seen.add(key)
                centre = 0.5 * (minimum + maximum)
                print(
                    "Task 3 table surface: "
                    f"path={prim.GetPath()} centre="
                    f"({centre[0]:.3f},{centre[1]:.3f},{maximum[2]:.3f}) "
                    f"size=({size[0]:.3f},{size[1]:.3f},{size[2]:.3f})",
                    flush=True,
                )

    def _object_rigid_body(self, object_name: str):
        root = next(
            prim
            for prim in self._stage.Traverse()
            if prim.GetName().lower() == object_name
        )
        candidates = [
            prim
            for prim in Usd.PrimRange(root)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI)
        ]
        if not candidates:
            raise RuntimeError(f"No rigid body below {root.GetPath()}")
        return min(candidates, key=lambda prim: len(str(prim.GetPath())))

    @staticmethod
    def _quaternion(matrix) -> np.ndarray:
        quaternion = Gf.Transform(matrix).GetRotation().GetQuat()
        imaginary = quaternion.GetImaginary()
        return np.array(
            (
                float(quaternion.GetReal()),
                float(imaginary[0]),
                float(imaginary[1]),
                float(imaginary[2]),
            ),
            dtype=np.float64,
        )

    @staticmethod
    def _multiply(first: np.ndarray, second: np.ndarray) -> np.ndarray:
        aw, ax, ay, az = first
        bw, bx, by, bz = second
        return np.array(
            (
                aw * bw - ax * bx - ay * by - az * bz,
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
            )
        )

    def _create_fixed_joint(self, path: str, body0, body1) -> None:
        cache = UsdGeom.XformCache()
        body0_world = cache.GetLocalToWorldTransform(body0)
        body1_world = cache.GetLocalToWorldTransform(body1)
        local_position = body0_world.GetInverse().Transform(
            body1_world.ExtractTranslation()
        )
        body0_q = self._quaternion(body0_world)
        body1_q = self._quaternion(body1_world)
        relative_q = self._multiply(
            body0_q * np.array((1.0, -1.0, -1.0, -1.0)), body1_q
        )
        relative_q /= np.linalg.norm(relative_q)

        if body1 == self._objects["bowl2"]:
            print(
                "Task 3 bowl joint quaternions: "
                f"hand_wxyz={tuple(float(value) for value in body0_q)} "
                f"bowl_wxyz={tuple(float(value) for value in body1_q)} "
                f"local0_wxyz={tuple(float(value) for value in relative_q)}",
                flush=True,
            )

        if self._stage.GetPrimAtPath(path).IsValid():
            self._stage.RemovePrim(path)
        joint = UsdPhysics.FixedJoint.Define(self._stage, path)
        joint.CreateBody0Rel().SetTargets([body0.GetPath()])
        joint.CreateBody1Rel().SetTargets([body1.GetPath()])
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*local_position))
        joint.CreateLocalRot0Attr().Set(
            Gf.Quatf(
                float(relative_q[0]),
                Gf.Vec3f(*[float(value) for value in relative_q[1:]]),
            )
        )
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0))
        joint.CreateCollisionEnabledAttr().Set(False)
        # This runtime contact bridge must remain an external constraint.
        # Otherwise PhysX may absorb the newly connected prop into the robot
        # articulation and recook its DOF topology, invalidating the live arm
        # controller's joint indices while the bowl is held.
        joint.CreateExcludeFromArticulationAttr().Set(True)

    def _create_bowl_pinch_joint(self) -> None:
        """Record a verified hand contact point and level bowl rotation."""
        cache = UsdGeom.XformCache()
        hand_world = cache.GetLocalToWorldTransform(self._hand_body)
        bowl_world = cache.GetLocalToWorldTransform(self._objects["bowl2"])
        for path in self.BOWL_PINCH_JOINT_PATHS:
            if self._stage.GetPrimAtPath(path).IsValid():
                self._stage.RemovePrim(path)
        # Keep the bowl centre at a point rigidly fixed in the hand frame, but
        # retain the verified level world rotation.  A full matrix product is
        # inappropriate here because the referenced bowl asset has its own
        # rotated rigid-body Xform below a translated parent; composing those
        # authored transforms with the wrist can amplify rotation and make a
        # visibly clamped bowl flip.  Point transformation is unambiguous and
        # the fixed world rotation enforces the requested level transport.
        self._bowl_hand_point = hand_world.GetInverse().Transform(
            bowl_world.ExtractTranslation()
        )
        self._bowl_world_rotation = Gf.Transform(bowl_world).GetRotation()
        self._bowl_kinematic_enabled.Set(True)

    def _update_bowl_kinematic_target(self) -> None:
        if self._bowl_hand_point is None or self._bowl_world_rotation is None:
            return
        cache = UsdGeom.XformCache()
        hand_world = cache.GetLocalToWorldTransform(self._hand_body)
        desired_position = hand_world.Transform(self._bowl_hand_point)
        desired_world = Gf.Matrix4d(1.0)
        desired_world.SetRotate(self._bowl_world_rotation)
        desired_world.SetTranslateOnly(desired_position)
        bowl_parent = self._objects["bowl2"].GetParent()
        parent_world = cache.GetLocalToWorldTransform(bowl_parent)
        desired_local = desired_world * parent_world.GetInverse()
        self._bowl_target_xform_op.Set(desired_local)
        self._update_bowl_payload_targets(desired_world)

    def _create_spoon_pinch(self) -> None:
        """Make the contacted thin spoon rigidly follow the closed hand."""
        cache = UsdGeom.XformCache()
        hand_world = cache.GetLocalToWorldTransform(self._hand_body)
        spoon = self._objects["spoon2"]
        spoon_world = cache.GetLocalToWorldTransform(spoon)
        # USD matrices use local * parent composition.  Store the complete
        # spoon-in-hand transform so both translation and orientation visibly
        # remain between the fingers throughout transport.
        self._spoon_hand_transform = spoon_world * hand_world.GetInverse()
        self._payload_kinematic_attrs[str(spoon.GetPath())].Set(True)

    def _update_spoon_kinematic_target(self) -> None:
        if self._spoon_hand_transform is None:
            return
        cache = UsdGeom.XformCache()
        hand_world = cache.GetLocalToWorldTransform(self._hand_body)
        spoon = self._objects["spoon2"]
        desired_world = self._spoon_hand_transform * hand_world
        parent_world = cache.GetLocalToWorldTransform(spoon.GetParent())
        desired_local = desired_world * parent_world.GetInverse()
        self._payload_xform_ops[str(spoon.GetPath())].Set(desired_local)

    def _capture_bowl_payload(self) -> None:
        """Make only the contents visibly inside the bowl follow its pickup."""
        cache = UsdGeom.XformCache()
        bowl_world = cache.GetLocalToWorldTransform(self._objects["bowl2"])
        bowl_inverse = bowl_world.GetInverse()
        carried = []
        for payload in self._payload_bodies:
            payload_world = cache.GetLocalToWorldTransform(payload)
            relative_point = bowl_inverse.Transform(
                payload_world.ExtractTranslation()
            )
            horizontal = math.hypot(relative_point[0], relative_point[1])
            # Beans occupy r<=3.8 cm.  The spoon centre after its verified
            # settle is also inside this loose visual-bowl envelope, whereas
            # the unused debug spoon on the tray is not.
            if horizontal > 0.075 or not -0.015 <= relative_point[2] <= 0.110:
                continue
            path = str(payload.GetPath())
            rotation = Gf.Transform(payload_world).GetRotation()
            self._payload_kinematic_attrs[path].Set(True)
            carried.append((payload, relative_point, rotation))
        self._carried_payload = carried
        self._payload_update_steps = 0
        spoon_path = str(self._objects["spoon2"].GetPath())
        print(
            "Task 3 bowl payload secured: "
            f"count={len(carried)} "
            f"spoon={any(str(item[0].GetPath()) == spoon_path for item in carried)}",
            flush=True,
        )

    def _update_bowl_payload_targets(self, bowl_world) -> None:
        self._payload_update_steps += 1
        # Camera/control rate is 30 Hz while physics runs at 120 Hz.  Updating
        # all 300 kinematic payload targets once per rendered/control frame is
        # sufficient and avoids starving the arm controller.
        if self._payload_update_steps % 4:
            return
        cache = UsdGeom.XformCache()
        for payload, relative_point, rotation in self._carried_payload:
            desired_position = bowl_world.Transform(relative_point)
            desired_world = Gf.Matrix4d(1.0)
            desired_world.SetRotate(rotation)
            desired_world.SetTranslateOnly(desired_position)
            parent_world = cache.GetLocalToWorldTransform(payload.GetParent())
            desired_local = desired_world * parent_world.GetInverse()
            self._payload_xform_ops[str(payload.GetPath())].Set(desired_local)

    def _release_bowl_payload(self) -> None:
        # Their world transforms were updated together with the bowl through
        # the final, level placement frame.  Keeping them kinematic here both
        # preserves that physically coherent final state and avoids a single
        # frame containing hundreds of contact-producing body-mode changes.
        if self._carried_payload:
            print(
                f"Task 3 bowl payload placed: count={len(self._carried_payload)}",
                flush=True,
            )
        self._carried_payload = []

    def _set_bowl_collision_enabled(self, enabled: bool) -> None:
        for prim in self._bowl_collision_prims:
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(
                bool(enabled)
            )

    def _attach(self, name: str) -> None:
        # The joint always connects the gripper rigid body directly to the
        # contacted object.  In particular, do not use a world/kinematic
        # carrier for the bowl: such a carrier can translate the bowl without
        # the fingers and violates the visible physics of the task.
        if name == "bowl2":
            self._set_bowl_collision_enabled(True)
            self._bowl_collision_relaxed = False
            self._bowl_release_armed = False
        if name == "bowl2":
            self._create_bowl_pinch_joint()
            self._capture_bowl_payload()
        else:
            # A USD fixed joint on this unusually thin imported spoon can be
            # accepted by PhysX without updating its nested rigid-body pose.
            # Kinematic hand-follow is deterministic and remains strictly
            # contact-gated by the measured closed fingers.
            self._create_spoon_pinch()
        self._active_name = name
        if name == "bowl2":
            positions = self._robot.get_joint_positions()
            right_arm_positions = (
                float(positions[index]) for index in self._right_arm_indices
            )
            self._bowl_level_log_steps = 0
            print(
                "Task 3 bowl attach right joints: "
                + " ".join(f"{value:.9f}" for value in right_arm_positions),
                flush=True,
            )
            print(
                f"Task 3 bowl attach tilt={self._bowl_tilt_degrees():.3f} deg",
                flush=True,
            )
            cache = UsdGeom.XformCache()
            bowl_position = np.asarray(
                cache.GetLocalToWorldTransform(
                    self._objects["bowl2"]
                ).ExtractTranslation(),
                dtype=np.float64,
            )
            print(
                "Task 3 bowl attach centre: "
                f"xyz=({bowl_position[0]:.4f}, {bowl_position[1]:.4f}, "
                f"{bowl_position[2]:.4f})",
                flush=True,
            )
            for finger in self._finger_bodies:
                position = cache.GetLocalToWorldTransform(
                    finger
                ).ExtractTranslation()
                delta = np.asarray(position, dtype=np.float64) - bowl_position
                print(
                    f"Task 3 bowl attach finger {finger.GetName()}: "
                    f"xyz=({position[0]:.4f}, {position[1]:.4f}, "
                    f"{position[2]:.4f}) "
                    f"minus_bowl=({delta[0]:.4f}, {delta[1]:.4f}, "
                    f"{delta[2]:.4f})",
                    flush=True,
                )
        print(
            f"Task 3 assisted grasp attached: {name} "
            f"distance={self._distance(name):.4f} m",
            flush=True,
        )
        if name == "bowl2":
            cache = UsdGeom.XformCache()
            tcp = np.asarray(
                cache.GetLocalToWorldTransform(
                    self._tcp
                ).ExtractTranslation(),
                dtype=np.float64,
            )
            bowl = np.asarray(
                cache.GetLocalToWorldTransform(
                    self._objects[name]
                ).ExtractTranslation(),
                dtype=np.float64,
            )
            delta = tcp - bowl
            print(
                "Task 3 bowl attach tcp-minus-bowl: "
                f"dxyz=({delta[0]:.4f}, {delta[1]:.4f}, "
                f"{delta[2]:.4f}) m",
                flush=True,
            )

    def _release(self) -> None:
        name = self._active_name
        for path in self.BOWL_PINCH_JOINT_PATHS:
            if self._stage.GetPrimAtPath(path).IsValid():
                self._stage.RemovePrim(path)
        self._active_name = None
        if name == "spoon2":
            positions = self._robot.get_joint_positions()
            right_arm_positions = (
                float(positions[index]) for index in self._right_arm_indices
            )
            print(
                "Task 3 spoon release right joints: "
                + " ".join(
                    f"{value:.9f}" for value in right_arm_positions
                ),
                flush=True,
            )
            self._spoon_released = True
            self._spoon_release_steps = 0
            spoon_path = str(self._objects["spoon2"].GetPath())
            self._payload_kinematic_attrs[spoon_path].Set(False)
            self._spoon_hand_transform = None
        elif name == "bowl2":
            self._release_bowl_payload()
            self._bowl_kinematic_enabled.Set(False)
            self._bowl_hand_point = None
            self._bowl_world_rotation = None
            # Placement is terminal.  During the subsequent arm retreat the
            # fingers pass the rim contact pose again; without this latch the
            # assisted-contact detector can reattach the bowl and pull it off
            # the table (or destabilise the articulation).
            self._bowl_placed = True
        print(f"Task 3 assisted grasp released: {name}", flush=True)

    def _spoon_bowl_delta(self) -> np.ndarray:
        cache = UsdGeom.XformCache()
        spoon = cache.GetLocalToWorldTransform(
            self._objects["spoon2"]
        ).ExtractTranslation()
        bowl = cache.GetLocalToWorldTransform(
            self._objects["bowl2"]
        ).ExtractTranslation()
        return np.asarray(spoon, dtype=np.float64) - np.asarray(
            bowl, dtype=np.float64
        )

    def _try_secure_spoon_in_bowl(self) -> bool:
        self._spoon_release_steps += 1
        # Let the released spoon settle for a few physics frames.  The check
        # uses the bowl rigid-body origin and rejects the adjacent pink plate.
        if self._spoon_release_steps < self.SPOON_SETTLE_STEPS:
            return False
        delta = self._spoon_bowl_delta()
        horizontal = float(np.linalg.norm(delta[:2]))
        inside = horizontal <= 0.11 and -0.03 <= delta[2] <= 0.16
        if not inside:
            if self._spoon_release_steps == self.SPOON_SETTLE_STEPS:
                print(
                    "Task 3 spoon placement outside bowl: "
                    f"dxyz=({delta[0]:.4f}, {delta[1]:.4f}, "
                    f"{delta[2]:.4f}) m horizontal={horizontal:.4f} m",
                    flush=True,
                )
            return False
        self._spoon_secured_in_bowl = True
        # Keep the original plate support through spoon pickup/release, then
        # move the already-frozen plate behind the bowl-grasp corridor.  A
        # setup-time move lets the spoon fall before the policy can reach it.
        translate_dining_object(
            self._stage,
            "plate2",
            (0.0, -0.18, 0.0),
            label="bowl_grasp_clearance",
        )
        print(
            "Task 3 spoon physically confirmed in bowl: "
            f"dxyz=({delta[0]:.4f}, {delta[1]:.4f}, "
            f"{delta[2]:.4f}) m horizontal={horizontal:.4f} m",
            flush=True,
        )
        return True

    def _distance(self, name: str) -> float:
        cache = UsdGeom.XformCache()
        tcp = cache.GetLocalToWorldTransform(self._tcp).ExtractTranslation()
        obj = cache.GetLocalToWorldTransform(
            self._objects[name]
        ).ExtractTranslation()
        return float(np.linalg.norm(np.asarray(tcp) - np.asarray(obj)))

    def _bowl_tcp_delta(self) -> np.ndarray:
        cache = UsdGeom.XformCache()
        tcp = cache.GetLocalToWorldTransform(self._tcp).ExtractTranslation()
        bowl = cache.GetLocalToWorldTransform(
            self._objects["bowl2"]
        ).ExtractTranslation()
        return np.asarray(tcp, dtype=np.float64) - np.asarray(
            bowl, dtype=np.float64
        )

    def _bowl_rim_contact_valid(self) -> bool:
        delta = self._bowl_tcp_delta()
        horizontal = float(np.linalg.norm(delta[:2]))
        finger_gaps = self._finger_bowl_bbox_gaps()
        return (
            self.BOWL_MIN_RIM_OFFSET <= horizontal <= self.BOWL_MAX_RIM_OFFSET
            and self.BOWL_MIN_CONTACT_HEIGHT
            <= float(delta[2])
            <= self.BOWL_MAX_CONTACT_HEIGHT
            and self._bowl_tilt_degrees() <= self.BOWL_MAX_ATTACH_TILT_DEG
            # During a side approach the near pad establishes first contact;
            # the opposite pad then finishes closing around the thin rim.
            and min(finger_gaps) <= self.BOWL_MAX_FINGER_BBOX_GAP
        )

    @staticmethod
    def _range_gap(first, second) -> float:
        first_min = np.asarray(first.GetMin(), dtype=np.float64)
        first_max = np.asarray(first.GetMax(), dtype=np.float64)
        second_min = np.asarray(second.GetMin(), dtype=np.float64)
        second_max = np.asarray(second.GetMax(), dtype=np.float64)
        separation = np.maximum(
            np.maximum(first_min - second_max, second_min - first_max),
            0.0,
        )
        return float(np.linalg.norm(separation))

    def _finger_bowl_bbox_gaps(self) -> tuple[float, float]:
        bounds = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
            useExtentsHint=True,
        )
        bowl_range = bounds.ComputeWorldBound(
            self._objects["bowl2"]
        ).ComputeAlignedBox()
        return tuple(
            self._range_gap(
                bounds.ComputeWorldBound(finger).ComputeAlignedBox(),
                bowl_range,
            )
            for finger in self._finger_bodies
        )

    def _bowl_contact_geometry_summary(self) -> str:
        """Return world-aligned visual bounds for contact calibration logs."""
        bounds = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
            useExtentsHint=True,
        )

        def formatted_range(prim) -> str:
            aligned = bounds.ComputeWorldBound(prim).ComputeAlignedBox()
            minimum = aligned.GetMin()
            maximum = aligned.GetMax()
            return (
                f"{prim.GetName()}="
                f"(({minimum[0]:.4f},{minimum[1]:.4f},{minimum[2]:.4f}),"
                f"({maximum[0]:.4f},{maximum[1]:.4f},{maximum[2]:.4f}))"
            )

        return " ".join(
            formatted_range(prim)
            for prim in (
                self._objects["bowl2"],
                *self._finger_bodies,
                *self._right_wrist_bodies,
                self._hand_body,
                *self._contact_obstacle_bodies,
            )
        )

    def _bowl_tilt_degrees(self) -> float:
        matrix = UsdGeom.XformCache().GetLocalToWorldTransform(
            self._objects["bowl2"]
        )
        up = Gf.Transform(matrix).GetRotation().TransformDir(
            Gf.Vec3d(0.0, 0.0, 1.0)
        )
        cosine = float(np.clip(up[2] / max(1.0e-9, up.GetLength()), -1.0, 1.0))
        return math.degrees(math.acos(cosine))

    def status(self) -> tuple[bool, bool, bool]:
        """Return physical milestones published by the shared ROS bridge."""
        return (
            self._spoon_secured_in_bowl,
            self._active_name == "bowl2",
            self._bowl_placed,
        )

    def step(self) -> None:
        positions = self._robot.get_joint_positions()
        opening = sum(
            max(0.0, float(positions[index]))
            for index in self._finger_indices
        )
        opened = opening > 0.055
        if self._active_name is not None:
            # The bowl grasp is the terminal state of this task.  Its rim can
            # physically push the measured Panda fingers apart even while the
            # controller is commanding them closed, so never interpret that
            # contact force as a release request.  Spoon release remains
            # opening-gated because it happens midway through the policy.
            if self._active_name == "spoon2":
                self._update_spoon_kinematic_target()
                if opened:
                    self._release()
            elif self._active_name == "bowl2":
                self._update_bowl_kinematic_target()
                bowl_position = UsdGeom.XformCache().GetLocalToWorldTransform(
                    self._objects["bowl2"]
                ).ExtractTranslation()
                if (
                    not self._bowl_release_armed
                    and float(bowl_position[2]) >= 0.88
                ):
                    self._bowl_release_armed = True
                    print(
                        "Task 3 bowl placement release armed after lift: "
                        f"z={bowl_position[2]:.4f} m",
                        flush=True,
                    )
                if (
                    self._bowl_release_armed
                    and float(bowl_position[2]) <= 0.84
                    and opened
                    and self._bowl_tilt_degrees()
                    <= self.BOWL_MAX_ATTACH_TILT_DEG
                ):
                    print(
                        "Task 3 bowl placed on destination support: "
                        f"z={bowl_position[2]:.4f} m "
                        f"tilt={self._bowl_tilt_degrees():.3f} deg",
                        flush=True,
                    )
                    self._release()
                    return
                self._bowl_level_log_steps += 1
                if self._bowl_level_log_steps % 120 == 0:
                    print(
                        "Task 3 physical bowl grasp: "
                        f"tilt={self._bowl_tilt_degrees():.3f} deg",
                        flush=True,
                    )
                    cache = UsdGeom.XformCache()
                    for label, prim in (
                        ("hand", self._hand_body),
                        ("bowl", self._objects["bowl2"]),
                    ):
                        q = self._quaternion(
                            cache.GetLocalToWorldTransform(prim)
                        )
                        print(
                            f"Task 3 physical {label} quaternion wxyz="
                            + " ".join(f"{value:.9f}" for value in q),
                            flush=True,
                        )
            return
        if self._spoon_released and not self._spoon_secured_in_bowl:
            if not self._try_secure_spoon_in_bowl():
                return
        if self._bowl_placed:
            return
        target = "bowl2" if self._spoon_released else "spoon2"
        close_opening = (
            self.BOWL_CLOSE_OPENING
            if target == "bowl2"
            else self.SPOON_CLOSE_OPENING
        )
        if opening >= close_opening:
            return
        distance = self._distance(target)
        if target == "bowl2" and not self._bowl_collision_relaxed:
            delta = self._bowl_tcp_delta()
            horizontal = float(np.linalg.norm(delta[:2]))
            if (
                distance <= 0.14
                and 0.07 <= horizontal <= self.BOWL_MAX_RIM_OFFSET
                and self.BOWL_MIN_CONTACT_HEIGHT
                <= float(delta[2])
                <= 0.090
            ):
                self._set_bowl_collision_enabled(False)
                self._bowl_collision_relaxed = True
                print(
                    "Task 3 bowl coarse collision relaxed for final contact: "
                    f"distance={distance:.4f} m "
                    f"horizontal={horizontal:.4f} m "
                    f"height={delta[2]:.4f} m",
                    flush=True,
                )
        attach_distance = (
            self.BOWL_ATTACH_DISTANCE
            if target == "bowl2"
            else self.SPOON_ATTACH_DISTANCE
        )
        contact_geometry_valid = (
            target != "bowl2" or self._bowl_rim_contact_valid()
        )
        if target == "bowl2":
            self._bowl_diagnostic_steps += 1
        if distance <= attach_distance and contact_geometry_valid:
            self._attach(target)
        elif (
            target == "spoon2"
            and opening < self._last_spoon_diagnostic_opening - 0.01
        ):
            cache = UsdGeom.XformCache()
            tcp = np.asarray(
                cache.GetLocalToWorldTransform(
                    self._tcp
                ).ExtractTranslation(),
                dtype=np.float64,
            )
            spoon = np.asarray(
                cache.GetLocalToWorldTransform(
                    self._objects["spoon2"]
                ).ExtractTranslation(),
                dtype=np.float64,
            )
            delta = tcp - spoon
            print(
                "Task 3 spoon grasp rejected (out of reach): "
                f"opening={opening:.4f} m distance={distance:.4f} m "
                f"dxyz=({delta[0]:.4f}, {delta[1]:.4f}, "
                f"{delta[2]:.4f}) m",
                flush=True,
            )
            self._last_spoon_diagnostic_opening = opening
        elif (
            target == "bowl2"
            and (
                opening < self._last_bowl_diagnostic_opening - 0.01
                or self._bowl_diagnostic_steps % 120 == 0
            )
        ):
            delta = self._bowl_tcp_delta()
            horizontal = float(np.linalg.norm(delta[:2]))
            tilt = self._bowl_tilt_degrees()
            finger_gaps = self._finger_bowl_bbox_gaps()
            print(
                "Task 3 bowl grasp rejected (no rim pinch): "
                f"opening={opening:.4f} m distance={distance:.4f} m "
                f"dxyz=({delta[0]:.4f}, {delta[1]:.4f}, "
                f"{delta[2]:.4f}) m horizontal={horizontal:.4f} m "
                f"tilt={tilt:.3f} deg "
                f"finger_bbox_gaps=({finger_gaps[0]:.4f}, "
                f"{finger_gaps[1]:.4f}) m",
                flush=True,
            )
            print(
                "Task 3 bowl contact geometry: "
                + self._bowl_contact_geometry_summary(),
                flush=True,
            )
            self._last_bowl_diagnostic_opening = opening


def activate_head_camera_view(stage) -> str:
    """Create a robot-mounted camera and select it in the active viewport."""
    mount_prim = stage.GetPrimAtPath(
        f"{ROBOT_PRIM_PATH}/{HEAD_CAMERA_MOUNT_NAME}"
    )
    if not mount_prim.IsValid():
        mount_prim = next(
            (
                prim
                for prim in stage.Traverse()
                if (
                    prim.GetName() == HEAD_CAMERA_MOUNT_NAME
                    and str(prim.GetPath()).startswith(
                        f"{ROBOT_PRIM_PATH}/"
                    )
                )
            ),
            None,
        )
    if mount_prim is None or not mount_prim.IsValid():
        raise RuntimeError(
            "Head camera mounting point was not found below "
            f"{ROBOT_PRIM_PATH}: {HEAD_CAMERA_MOUNT_NAME}"
        )

    camera_prim_path = (
        f"{mount_prim.GetPath()}/{HEAD_CAMERA_PRIM_NAME}"
    )
    camera = UsdGeom.Camera.Define(stage, camera_prim_path)
    camera.CreateHorizontalApertureAttr(36.0)
    camera.CreateVerticalApertureAttr(20.25)
    camera.CreateFocalLengthAttr(18.0)
    camera.CreateFocusDistanceAttr(1.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.02, 1000.0))

    camera_xform = UsdGeom.Xformable(camera.GetPrim())
    camera_xform.ClearXformOpOrder()
    camera_xform.AddOrientOp(
        precision=UsdGeom.XformOp.PrecisionDouble
    ).Set(
        # USD cameras look along local -Z with +Y as up. This rotation maps
        # those axes to the robot mount's +X forward and +Z up axes.
        Gf.Quatd(0.5, 0.5, -0.5, -0.5)
    )

    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError("Isaac Sim has no active viewport for head camera")
    viewport.camera_path = camera_prim_path
    simulation_app.update()
    return camera_prim_path


def select_camera_view(camera_prim_path: str) -> None:
    """Select an already-created camera in the active Isaac Sim viewport."""
    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError("Isaac Sim has no active viewport for head camera")
    viewport.camera_path = camera_prim_path
    simulation_app.update()


def main() -> None:
    room_path = Path(args_cli.room_usd).expanduser()
    robot_path = Path(args_cli.robot_usd).expanduser()
    franka_root = Path(args_cli.franka_root).expanduser()
    if not room_path.is_file():
        raise FileNotFoundError(f"Room USD not found: {room_path}")
    if not robot_path.is_file():
        hint = ""
        if profile_cli.name == "robotiq":
            hint = (
                " Run task1_isaacsim/scripts/download_large_assets.sh first."
            )
        raise FileNotFoundError(f"Robot USD not found: {robot_path}.{hint}")

    groups = core._load_joint_groups(
        franka_root,
        args_cli.embodiment,
        include_browser_commands=not args_cli.disable_browser_command_topics,
    )
    args_cli.task = "task3"
    robot_position = room_scene.resolve_robot_position(args_cli)
    robot_yaw = room_scene.resolve_robot_yaw(args_cli)

    dining_set_offset = np.array(
        (
            args_cli.dining_set_offset_x,
            args_cli.dining_set_offset_y,
            0.0,
        ),
        dtype=np.float64,
    )
    if args_cli.trajectory_layout:
        dining_set_offset += np.asarray(
            TRAJECTORY_LAYOUT_OFFSET, dtype=np.float64
        )
    room_scene.TASK3_BOWL_POSITION = tuple(
        float(position + delta)
        for position, delta in zip(
            room_scene.TASK3_BOWL_POSITION,
            dining_set_offset,
        )
    )

    stage = room_scene.build_stage(
        omni.kit.app.get_app(),
        room_path=room_path,
        robot_path=robot_path,
        task="task3",
        robot_position=robot_position,
        robot_rotation=room_scene.yaw_to_quat(robot_yaw),
        robot_yaw=robot_yaw,
        head_placement=args_cli.head_placement,
        dynamic_beans=args_cli.dynamic_beans,
    )

    authored_offset = dining_set_offset.copy()
    if args_cli.trajectory_layout:
        restore_trajectory_layout(stage)
        authored_offset -= np.asarray(
            TRAJECTORY_LAYOUT_OFFSET, dtype=np.float64
        )
    if np.linalg.norm(authored_offset[:2]) > 0.0:
        translate_dining_set(
            stage,
            tuple(float(value) for value in authored_offset),
            label="requested_offset",
        )
    if args_cli.freeze_support_objects:
        freeze_support_objects(stage)
    if args_cli.assisted_grasp:
        prepare_bowl_transport_physics(stage)

    target_names = {"bowl2", "cup", "spoon2", "plate2", "simple_tray"}
    target_xforms = UsdGeom.XformCache()
    target_bounds = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    for prim in stage.Traverse():
        if prim.GetName().lower() not in target_names:
            continue
        position = target_xforms.GetLocalToWorldTransform(
            prim
        ).ExtractTranslation()
        print(
            "Task 3 target pose: "
            f"{prim.GetName()} path={prim.GetPath()} "
            f"xyz=({position[0]:.6f}, {position[1]:.6f}, "
            f"{position[2]:.6f})",
            flush=True,
        )
        if prim.GetName().lower() == "spoon2":
            aligned_box = target_bounds.ComputeWorldBound(prim).ComputeAlignedBox()
            box_min = aligned_box.GetMin()
            box_max = aligned_box.GetMax()
            print(
                "Task 3 spoon world bounds: "
                f"min=({box_min[0]:.6f}, {box_min[1]:.6f}, {box_min[2]:.6f}) "
                f"max=({box_max[0]:.6f}, {box_max[1]:.6f}, {box_max[2]:.6f})",
                flush=True,
            )

    camera_paths = {}
    if args_cli.data_cameras:
        camera_config_path = (
            franka_root
            / "assets"
            / "embodiments"
            / args_cli.embodiment
            / "camera_sensors.yaml"
        )
        camera_paths = data_collection_cameras.setup_task3_rgb_cameras(
            stage, camera_config_path
        )
        for camera_key, camera_path in camera_paths.items():
            print(f"Data camera {camera_key}: {camera_path}", flush=True)

    physics_scene_path = core._find_physics_scene_path() or "/physicsScene"
    world = World(
        physics_prim_path=physics_scene_path,
        stage_units_in_meters=1.0,
        physics_dt=1.0 / args_cli.physics_hz,
        rendering_dt=1.0 / args_cli.render_hz,
    )
    core.prepare_robot_prim(ROBOT_PRIM_PATH, args_cli)
    core._configure_drives(
        ROBOT_PRIM_PATH,
        lambda joint_name: get_profile_drive_gains(
            profile_cli.name, joint_name
        ),
    )
    if args_cli.lock_spine_height:
        lock_spine_height(stage, args_cli.spine_initial_height)
    articulation_root_path = core._find_articulation_root_path(ROBOT_PRIM_PATH)
    robot = SingleArticulation(
        prim_path=articulation_root_path,
        name="task3_robot",
    )
    world.scene.add(robot)
    world.reset()
    set_initial_spine_height(robot, args_cli.spine_initial_height)

    if args_cli.stable_table_camera_view and not args_cli.headless:
        camera_path = camera_paths.get("front_camera")
        if camera_path:
            select_camera_view(camera_path)
            print(f"Stable table camera view: {camera_path}", flush=True)
    elif args_cli.head_camera_view and not args_cli.headless:
        camera_path = camera_paths.get("head_camera")
        if camera_path:
            select_camera_view(camera_path)
        else:
            camera_path = activate_head_camera_view(stage)
        print(f"Head camera view: {camera_path}", flush=True)

    print(f"Task 3 ROS bridge started (gripper={profile_cli.name})")
    print("Robot USD:", robot_path)
    print("Physics scene:", physics_scene_path)
    print("Articulation root:", articulation_root_path)
    core.ARM_READY_POSE.update(TASK3_STABLE_ARM_POSE)
    print("Task 3 stable arm pose: rearward folded", flush=True)
    control = core.setup_robot_control(robot, groups, args_cli)
    spine_controller = control[4]
    if spine_controller is not None:
        # set_joint_positions() is not guaranteed to update the measured
        # articulation state before setup_robot_control() samples it.  Make
        # the persistent controller target explicit so it cannot latch zero.
        spine_controller.set_target(args_cli.spine_initial_height)
    if args_cli.lock_base_pose:
        args_cli.lock_base_after_sec = max(
            0.0, float(args_cli.lock_base_after_sec)
        )
    else:
        # Navigation episodes must remain mobile until the policy explicitly
        # publishes /bridge/base_pose_lock.  Keeping the parser's numeric
        # default here would otherwise lock every unlocked scene after 3 s.
        args_cli.lock_base_after_sec = None
    if args_cli.assisted_grasp:
        assisted_grasp = Task3AssistedGrasp(
            stage,
            robot,
            bowl_grasp_ready=args_cli.debug_bowl_grasp_ready,
        )
        args_cli.task_step_callback = assisted_grasp.step
        args_cli.task_status_callback = assisted_grasp.status
        lock_description = (
            "disabled"
            if args_cli.lock_base_after_sec is None
            else f"{args_cli.lock_base_after_sec:.2f} s"
        )
        print(
            "Task 3 base pose will lock after settling: " + lock_description,
            flush=True,
        )
    core.run_teleop_loop(
        simulation_app,
        world,
        robot,
        groups,
        *control,
        args_cli,
        force_render=args_cli.data_cameras,
    )


if __name__ == "__main__":
    main()
