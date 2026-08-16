#!/usr/bin/env python3
"""Adapt the successful Task 3 feeding trajectory to the current table pose.

The demonstration is represented in the recorded robot base frame.  Cartesian
TCP poses are re-anchored to the current spoon/bowl positions and rotated into
the current base frame, then converted back to smooth joint targets with a
regularized URDF inverse-kinematics solve.  Gripper timing is copied unchanged.
"""

from __future__ import annotations

import argparse
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


LEFT_SLICE = slice(3, 10)
RIGHT_SLICE = slice(10, 17)
LEFT_TCP = "left_fr3v2_hand_tcp"
RIGHT_TCP = "right_fr3v2_hand_tcp"
ARM_LIMITS = np.array(
    [
        (-2.9007400167, 2.9007400167),
        (-1.8360900167, 1.8360900167),
        (-2.9007400167, 2.9007400167),
        (-3.0770200167, -0.1169370833),
        (-2.87630335, 2.87630335),
        (0.43982265, 4.62163335),
        (-3.05083335, 3.05083335),
    ],
    dtype=np.float64,
)


def _numbers(text: str | None, count: int, default: tuple[float, ...]):
    if not text:
        return np.asarray(default, dtype=np.float64)
    values = np.fromstring(text, sep=" ", dtype=np.float64)
    if values.shape != (count,):
        raise ValueError(f"expected {count} numbers, got {text!r}")
    return values


def _transform(position, rotation: Rotation) -> np.ndarray:
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation.as_matrix()
    matrix[:3, 3] = position
    return matrix


@dataclass(frozen=True)
class Joint:
    name: str
    parent: str
    child: str
    kind: str
    origin: np.ndarray
    axis: np.ndarray


class UrdfKinematics:
    def __init__(self, urdf_path: Path) -> None:
        root = ET.parse(urdf_path).getroot()
        child_to_joint: dict[str, Joint] = {}
        for element in root.findall("joint"):
            origin = element.find("origin")
            xyz = _numbers(
                None if origin is None else origin.get("xyz"),
                3,
                (0.0, 0.0, 0.0),
            )
            rpy = _numbers(
                None if origin is None else origin.get("rpy"),
                3,
                (0.0, 0.0, 0.0),
            )
            axis_element = element.find("axis")
            axis = _numbers(
                None if axis_element is None else axis_element.get("xyz"),
                3,
                (1.0, 0.0, 0.0),
            )
            joint = Joint(
                name=str(element.get("name")),
                parent=str(element.find("parent").get("link")),
                child=str(element.find("child").get("link")),
                kind=str(element.get("type")),
                origin=_transform(xyz, Rotation.from_euler("xyz", rpy)),
                axis=axis,
            )
            child_to_joint[joint.child] = joint
        self._child_to_joint = child_to_joint
        self._chains: dict[str, tuple[Joint, ...]] = {}

    def _chain(self, end_link: str) -> tuple[Joint, ...]:
        if end_link not in self._chains:
            chain = []
            link = end_link
            while link != "base_link":
                joint = self._child_to_joint[link]
                chain.append(joint)
                link = joint.parent
            self._chains[end_link] = tuple(reversed(chain))
        return self._chains[end_link]

    def fk(self, end_link: str, q: np.ndarray, spine: float) -> np.ndarray:
        side = "left" if end_link.startswith("left_") else "right"
        values = {
            f"{side}_fr3v2_joint{index + 1}": float(value)
            for index, value in enumerate(q)
        }
        values["franka_spine_vertical_joint"] = float(spine)
        result = np.eye(4, dtype=np.float64)
        for joint in self._chain(end_link):
            result = result @ joint.origin
            value = values.get(joint.name, 0.0)
            if joint.kind in {"revolute", "continuous"}:
                result = result @ _transform(
                    (0.0, 0.0, 0.0),
                    Rotation.from_rotvec(joint.axis * value),
                )
            elif joint.kind == "prismatic":
                result = result @ _transform(
                    joint.axis * value, Rotation.identity()
                )
        return result


def world_to_base(position, base_xy, base_yaw) -> np.ndarray:
    delta = np.asarray(position, dtype=np.float64).copy()
    delta[:2] -= np.asarray(base_xy, dtype=np.float64)
    return Rotation.from_euler("z", -base_yaw).apply(delta)


def anchor_for_frame(
    frame: int,
    spoon: np.ndarray,
    bowl: np.ndarray,
    *,
    side: str,
) -> np.ndarray:
    if side == "right":
        return bowl
    if frame >= 850:
        return bowl
    if frame <= 600:
        return spoon
    blend = np.clip((frame - 600.0) / 250.0, 0.0, 1.0)
    blend = blend * blend * (3.0 - 2.0 * blend)
    return (1.0 - blend) * spoon + blend * bowl


def solve_pose(
    kinematics: UrdfKinematics,
    end_link: str,
    target: np.ndarray,
    q_demo: np.ndarray,
    q_previous: np.ndarray,
    spine: float,
) -> tuple[np.ndarray, float, float]:
    target_position = target[:3, 3]
    target_rotation = Rotation.from_matrix(target[:3, :3])
    lower, upper = ARM_LIMITS[:, 0] + 1.0e-5, ARM_LIMITS[:, 1] - 1.0e-5

    def residual(q: np.ndarray) -> np.ndarray:
        pose = kinematics.fk(end_link, q, spine)
        position_error = pose[:3, 3] - target_position
        orientation_error = (
            target_rotation.inv() * Rotation.from_matrix(pose[:3, :3])
        ).as_rotvec()
        # Position and orientation dominate; the final terms choose a smooth,
        # demonstration-like solution among the redundant arm configurations.
        return np.concatenate(
            (
                18.0 * position_error,
                1.8 * orientation_error,
                0.10 * (q - q_demo),
                0.14 * (q - q_previous),
            )
        )

    seeds = (
        np.clip(q_previous, lower, upper),
        np.clip(q_demo, lower, upper),
        np.clip(0.65 * q_previous + 0.35 * q_demo, lower, upper),
    )
    candidates = []
    for seed in seeds:
        result = least_squares(
            residual,
            seed,
            bounds=(lower, upper),
            max_nfev=900,
            xtol=1.0e-10,
            ftol=1.0e-10,
            gtol=1.0e-10,
        )
        pose = kinematics.fk(end_link, result.x, spine)
        position_error = float(np.linalg.norm(pose[:3, 3] - target_position))
        angle_error = float(
            np.linalg.norm(
                (
                    target_rotation.inv()
                    * Rotation.from_matrix(pose[:3, :3])
                ).as_rotvec()
            )
        )
        score = (
            30.0 * position_error
            + 2.0 * angle_error
            + 0.08 * np.linalg.norm(result.x - q_previous)
            + 0.03 * np.linalg.norm(result.x - q_demo)
        )
        candidates.append((score, result.x, position_error, angle_error))
    _, q, position_error, angle_error = min(candidates, key=lambda item: item[0])
    return q, position_error, angle_error


def cosine_interpolate(first: np.ndarray, second: np.ndarray, count: int):
    phase = np.linspace(0.0, 1.0, count, endpoint=False)
    blend = 0.5 - 0.5 * np.cos(np.pi * phase)
    return first + blend[:, None] * (second - first)


def adapt_arm(
    actions: np.ndarray,
    kinematics: UrdfKinematics,
    side: str,
    start_frame: int,
    stop_frame: int,
    step: int,
    demo_spoon: np.ndarray,
    demo_bowl: np.ndarray,
    current_spoon: np.ndarray,
    current_bowl: np.ndarray,
    frame_rotation: Rotation,
    spine: float,
) -> None:
    arm_slice = LEFT_SLICE if side == "left" else RIGHT_SLICE
    end_link = LEFT_TCP if side == "left" else RIGHT_TCP
    frames = list(range(start_frame, stop_frame, step))
    if frames[-1] != stop_frame - 1:
        frames.append(stop_frame - 1)
    solutions: dict[int, np.ndarray] = {}
    q_previous = actions[start_frame, arm_slice].copy()
    for frame in frames:
        q_demo = actions[frame, arm_slice].copy()
        demo_pose = kinematics.fk(end_link, q_demo, spine)
        demo_anchor = anchor_for_frame(
            frame, demo_spoon, demo_bowl, side=side
        )
        current_anchor = anchor_for_frame(
            frame, current_spoon, current_bowl, side=side
        )
        if side == "right":
            # Introduce the bowl displacement before the recorded grasp,
            # instead of creating a joint discontinuity at frame 900.
            blend = np.clip((frame - 850.0) / 200.0, 0.0, 1.0)
            blend = blend * blend * (3.0 - 2.0 * blend)
            current_anchor = demo_anchor + blend * (
                current_anchor - demo_anchor
            )
        target = np.eye(4, dtype=np.float64)
        target[:3, 3] = current_anchor + frame_rotation.apply(
            demo_pose[:3, 3] - demo_anchor
        )
        target[:3, :3] = frame_rotation.as_matrix() @ demo_pose[:3, :3]
        q, position_error, angle_error = solve_pose(
            kinematics,
            end_link,
            target,
            q_demo,
            q_previous,
            spine,
        )
        if position_error > 0.012 or angle_error > math.radians(15.0):
            raise RuntimeError(
                f"{side} frame {frame} IK error: "
                f"position={position_error:.4f} m, "
                f"orientation={math.degrees(angle_error):.2f} deg"
            )
        solutions[frame] = q
        q_previous = q
        print(
            f"{side} frame={frame:4d} position_error={position_error:.4f}m "
            f"angle_error={math.degrees(angle_error):.2f}deg",
            flush=True,
        )
    solution_frames = sorted(solutions)
    for first, second in zip(solution_frames, solution_frames[1:]):
        actions[first:second, arm_slice] = cosine_interpolate(
            solutions[first], solutions[second], second - first
        )
    actions[solution_frames[-1], arm_slice] = solutions[solution_frames[-1]]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--current-base-x", type=float, required=True)
    parser.add_argument("--current-base-y", type=float, required=True)
    parser.add_argument("--current-base-yaw-deg", type=float, required=True)
    parser.add_argument("--spoon-x", type=float, required=True)
    parser.add_argument("--spoon-y", type=float, required=True)
    parser.add_argument("--bowl-x", type=float, required=True)
    parser.add_argument("--bowl-y", type=float, required=True)
    parser.add_argument("--spine", type=float, default=0.3)
    parser.add_argument("--step", type=int, default=15)
    args = parser.parse_args()

    source = np.load(args.source, allow_pickle=False).astype(np.float64)
    if source.ndim != 2 or source.shape[1] != 20:
        raise ValueError(f"expected (N, 20), got {source.shape}")
    actions = source.copy()
    kinematics = UrdfKinematics(args.urdf)

    # Episode 0 object poses and base pose from its recorded state vector.
    demo_base_xy = np.array((-4.191619, -1.499671), dtype=np.float64)
    demo_yaw = math.radians(180.0)
    demo_spoon = world_to_base(
        (-5.2388644, -1.5059248, 0.76685596), demo_base_xy, demo_yaw
    )
    demo_bowl = world_to_base(
        (-5.197486, -1.32673, 0.75424004), demo_base_xy, demo_yaw
    )
    current_yaw = math.radians(args.current_base_yaw_deg)
    current_base_xy = np.array(
        (args.current_base_x, args.current_base_y), dtype=np.float64
    )
    current_spoon = world_to_base(
        (args.spoon_x, args.spoon_y, 0.76685596),
        current_base_xy,
        current_yaw,
    )
    current_bowl = world_to_base(
        (args.bowl_x, args.bowl_y, 0.75424004),
        current_base_xy,
        current_yaw,
    )
    # Dining-object orientations are authored in the same world frame.  Map
    # demonstrated object-relative offsets/orientations between the recorded
    # and current robot base frames using their world-yaw difference.
    frame_rotation = Rotation.from_euler("z", demo_yaw - current_yaw)
    print(f"demo spoon/bowl: {demo_spoon} / {demo_bowl}")
    print(f"current spoon/bowl: {current_spoon} / {current_bowl}")

    # Start after the demonstration's initial home-to-workspace motion.  The
    # replay tool performs a slow measured-state transition to frame 300.
    adapt_arm(
        actions,
        kinematics,
        "left",
        300,
        951,
        args.step,
        demo_spoon,
        demo_bowl,
        current_spoon,
        current_bowl,
        frame_rotation,
        args.spine,
    )
    adapt_arm(
        actions,
        kinematics,
        "right",
        850,
        len(actions),
        args.step,
        demo_spoon,
        demo_bowl,
        current_spoon,
        current_bowl,
        frame_rotation,
        args.spine,
    )
    # Once the spoon has been released and the left arm has withdrawn, keep it
    # clear of the right-arm bowl grasp.  The demonstration's later left-hand
    # re-closing is not needed for this task objective.
    actions[951:, LEFT_SLICE] = actions[950, LEFT_SLICE]
    actions[850:, 17] = 1.0
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.save(args.output, actions)
    print(f"saved {actions.shape} adapted actions to {args.output}")


if __name__ == "__main__":
    main()
