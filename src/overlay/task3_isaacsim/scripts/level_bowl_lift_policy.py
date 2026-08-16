#!/usr/bin/env python3
"""Replace a verified feeding policy tail with a level bowl lift.

The spoon placement and bowl approach are copied byte-for-byte through the
closed-gripper contact frame.  The new tail dwells at contact, then moves the
TCP only in base-frame Z while keeping its contact rotation unchanged.  Since
the bowl is level on the table when the assisted grasp attaches, this avoids
the retracting wrist turn that can tip the bowl and eject its spoon.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from adapt_feeding_policy import RIGHT_TCP, UrdfKinematics, solve_pose


RIGHT_SLICE = slice(10, 17)


def smooth(value: float) -> float:
    value = float(np.clip(value, 0.0, 1.0))
    return value * value * (3.0 - 2.0 * value)


def solve_vertical_lift(
    kinematics: UrdfKinematics,
    contact_q: np.ndarray,
    spine: float,
    height: float,
    frames: int,
    step: int,
    direction: np.ndarray | None = None,
) -> np.ndarray:
    contact_pose = kinematics.fk(RIGHT_TCP, contact_q, spine)
    if direction is None:
        direction = np.array((0.0, 0.0, 1.0), dtype=np.float64)
    direction = np.asarray(direction, dtype=np.float64)
    if direction.shape != (3,) or not np.all(np.isfinite(direction)):
        raise ValueError("lift direction must contain three finite values")
    norm = float(np.linalg.norm(direction))
    if norm <= 1.0e-9:
        raise ValueError("lift direction cannot be zero")
    direction = direction / norm
    keyframes = list(range(0, frames, step))
    if keyframes[-1] != frames - 1:
        keyframes.append(frames - 1)

    solved: dict[int, np.ndarray] = {0: contact_q.copy()}
    previous = contact_q.copy()
    for frame in keyframes[1:]:
        phase = frame / (frames - 1)
        target = contact_pose.copy()
        target[:3, 3] += direction * height * smooth(phase)
        q, position_error, angle_error = solve_pose(
            kinematics,
            RIGHT_TCP,
            target,
            contact_q,
            previous,
            spine,
        )
        if position_error > 0.008 or angle_error > math.radians(8.0):
            raise RuntimeError(
                f"lift frame {frame}: position error {position_error:.4f} m, "
                f"orientation error {math.degrees(angle_error):.2f} deg"
            )
        solved[frame] = q
        previous = q

    output = np.empty((frames, 7), dtype=np.float64)
    indices = sorted(solved)
    for first, second in zip(indices, indices[1:]):
        phase = np.arange(second - first, dtype=np.float64) / (second - first)
        blend = 0.5 - 0.5 * np.cos(np.pi * phase)
        output[first:second] = solved[first] + blend[:, None] * (
            solved[second] - solved[first]
        )
    output[indices[-1]] = solved[indices[-1]]
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument(
        "--contact-frame",
        type=int,
        default=1100,
        help=(
            "Verified post-attachment frame; this includes controller/physics "
            "tracking lag before switching to the fixed-orientation lift."
        ),
    )
    parser.add_argument(
        "--contact-joints",
        type=float,
        nargs=7,
        metavar=("Q1", "Q2", "Q3", "Q4", "Q5", "Q6", "Q7"),
        help=(
            "Measured right-arm joint pose at true bowl contact. When set, "
            "the source is copied only through --contact-frame with the "
            "gripper open, then approaches these joints and closes in place."
        ),
    )
    parser.add_argument(
        "--source-contact-joints",
        type=float,
        nargs=7,
        metavar=("Q1", "Q2", "Q3", "Q4", "Q5", "Q6", "Q7"),
        help=(
            "Open-gripper pose above the bowl centre used as the start of a "
            "lift-lateral-descend rim approach."
        ),
    )
    parser.add_argument(
        "--low-side-approach-joints",
        type=float,
        nargs=7,
        metavar=("Q1", "Q2", "Q3", "Q4", "Q5", "Q6", "Q7"),
        help=(
            "Safe low pose outside the bowl. When set, descend here with "
            "the gripper open, partially close, then move horizontally to "
            "--contact-joints so the finger pads meet the rim from the side."
        ),
    )
    parser.add_argument("--side-approach-frames", type=int, default=180)
    parser.add_argument("--preclose-frames", type=int, default=120)
    parser.add_argument("--preclose-opening", type=float, default=0.75)
    parser.add_argument("--approach-clearance-height", type=float, default=0.0)
    parser.add_argument("--clearance-frames", type=int, default=180)
    parser.add_argument("--lateral-frames", type=int, default=180)
    parser.add_argument("--approach-contact-frames", type=int, default=120)
    parser.add_argument("--open-dwell-frames", type=int, default=180)
    parser.add_argument("--close-frames", type=int, default=120)
    parser.add_argument("--close-dwell-frames", type=int, default=75)
    parser.add_argument("--lift-frames", type=int, default=180)
    parser.add_argument("--hold-frames", type=int, default=90)
    parser.add_argument("--lift-height", type=float, default=0.16)
    parser.add_argument("--step", type=int, default=6)
    args = parser.parse_args()

    actions = np.load(args.source, allow_pickle=False).astype(np.float64)
    if actions.ndim != 2 or actions.shape[1] != 20:
        raise ValueError(f"expected (N, 20) actions, got {actions.shape}")
    if not 0 < args.contact_frame < len(actions):
        raise ValueError("--contact-frame is outside the source trajectory")
    for name in (
        "approach_contact_frames",
        "clearance_frames",
        "lateral_frames",
        "side_approach_frames",
        "preclose_frames",
        "open_dwell_frames",
        "close_frames",
        "close_dwell_frames",
        "lift_frames",
        "hold_frames",
        "step",
    ):
        if getattr(args, name) < 1:
            raise ValueError(f"--{name.replace('_', '-')} must be positive")
    if args.lift_height <= 0.0:
        raise ValueError("--lift-height must be positive")
    if args.approach_clearance_height < 0.0:
        raise ValueError("--approach-clearance-height cannot be negative")
    if not 0.0 < args.preclose_opening <= 1.0:
        raise ValueError("--preclose-opening must be in (0, 1]")
    if (
        args.approach_clearance_height > 0.0
        and args.source_contact_joints is None
    ):
        raise ValueError(
            "--source-contact-joints is required with "
            "--approach-clearance-height"
        )

    kinematics = UrdfKinematics(args.urdf)
    contact = actions[args.contact_frame].copy()
    if args.contact_joints is not None:
        contact[RIGHT_SLICE] = np.asarray(
            args.contact_joints, dtype=np.float64
        )
    contact[18] = 0.0
    spine = float(contact[19])
    lifted_joints = solve_vertical_lift(
        kinematics,
        contact[RIGHT_SLICE],
        spine,
        args.lift_height,
        args.lift_frames,
        args.step,
    )

    dwell = np.repeat(contact[None, :], args.close_dwell_frames, axis=0)
    lift = np.repeat(contact[None, :], args.lift_frames, axis=0)
    lift[:, RIGHT_SLICE] = lifted_joints
    hold = np.repeat(lift[-1:, :], args.hold_frames, axis=0)
    if args.contact_joints is None:
        output = np.concatenate(
            (actions[: args.contact_frame + 1], dwell, lift, hold), axis=0
        )
        output[args.contact_frame :, 18] = 0.0
    else:
        # Follow the demonstrated collision-free route while it is still
        # open, settle exactly at the measured physical contact pose, then
        # close without any simultaneous arm motion.  This prevents the
        # fingers from pushing the light bowl sideways or tipping its rim.
        prefix = actions[: args.contact_frame + 1].copy()
        prefix[-1, 18] = 1.0
        approach_target = contact.copy()
        approach_target[18] = 1.0
        if args.source_contact_joints is not None:
            approach_target[RIGHT_SLICE] = np.asarray(
                args.source_contact_joints, dtype=np.float64
            )
        approach = np.repeat(
            approach_target[None, :], args.approach_contact_frames, axis=0
        )
        phase = np.linspace(
            0.0, 1.0, args.approach_contact_frames, endpoint=True
        )
        blend = 0.5 - 0.5 * np.cos(np.pi * phase)
        approach[:, RIGHT_SLICE] = (
            prefix[-1, RIGHT_SLICE]
            + blend[:, None]
            * (approach_target[RIGHT_SLICE] - prefix[-1, RIGHT_SLICE])
        )
        approach[:, 18] = 1.0
        open_path_parts = [approach]
        if args.approach_clearance_height > 0.0:
            source_up_joints = solve_vertical_lift(
                kinematics,
                approach_target[RIGHT_SLICE],
                spine,
                args.approach_clearance_height,
                args.clearance_frames,
                args.step,
            )
            low_target = contact.copy()
            if args.low_side_approach_joints is not None:
                low_target[RIGHT_SLICE] = np.asarray(
                    args.low_side_approach_joints, dtype=np.float64
                )
                low_target[18] = 1.0
            target_up_joints = solve_vertical_lift(
                kinematics,
                low_target[RIGHT_SLICE],
                spine,
                args.approach_clearance_height,
                args.clearance_frames,
                args.step,
            )
            clearance_up = np.repeat(
                approach_target[None, :], args.clearance_frames, axis=0
            )
            clearance_up[:, RIGHT_SLICE] = source_up_joints
            clearance_up[:, 18] = 1.0
            lateral = np.repeat(
                low_target[None, :], args.lateral_frames, axis=0
            )
            lateral_phase = np.linspace(
                0.0, 1.0, args.lateral_frames, endpoint=True
            )
            lateral_blend = 0.5 - 0.5 * np.cos(np.pi * lateral_phase)
            lateral[:, RIGHT_SLICE] = (
                source_up_joints[-1]
                + lateral_blend[:, None]
                * (target_up_joints[-1] - source_up_joints[-1])
            )
            lateral[:, 18] = 1.0
            descend = np.repeat(
                low_target[None, :], args.clearance_frames, axis=0
            )
            descend[:, RIGHT_SLICE] = target_up_joints[::-1]
            descend[:, 18] = 1.0
            open_path_parts.extend(
                (clearance_up[1:], lateral[1:], descend[1:])
            )
        open_path = np.concatenate(open_path_parts, axis=0)
        open_dwell = np.repeat(
            open_path[-1:, :], args.open_dwell_frames, axis=0
        )
        side_parts = []
        close_start_opening = 1.0
        if args.low_side_approach_joints is not None:
            preclose = np.repeat(
                open_path[-1:, :], args.preclose_frames, axis=0
            )
            preclose_phase = np.linspace(
                0.0, 1.0, args.preclose_frames, endpoint=True
            )
            preclose[:, 18] = 1.0 - (
                1.0 - args.preclose_opening
            ) * np.asarray([smooth(value) for value in preclose_phase])
            side_approach = np.repeat(
                contact[None, :], args.side_approach_frames, axis=0
            )
            side_phase = np.linspace(
                0.0, 1.0, args.side_approach_frames, endpoint=True
            )
            side_blend = 0.5 - 0.5 * np.cos(np.pi * side_phase)
            side_approach[:, RIGHT_SLICE] = (
                open_path[-1, RIGHT_SLICE]
                + side_blend[:, None]
                * (contact[RIGHT_SLICE] - open_path[-1, RIGHT_SLICE])
            )
            side_approach[:, 18] = args.preclose_opening
            side_parts.extend((preclose, side_approach[1:]))
            close_start_opening = args.preclose_opening
        close = np.repeat(contact[None, :], args.close_frames, axis=0)
        close_phase = np.linspace(0.0, 1.0, args.close_frames, endpoint=True)
        close[:, 18] = close_start_opening * (
            1.0
            - np.asarray([smooth(value) for value in close_phase])
        )
        output = np.concatenate(
            (
                prefix,
                open_path[1:],
                open_dwell,
                *side_parts,
                close,
                dwell,
                lift,
                hold,
            ),
            axis=0,
        )

    first_pose = kinematics.fk(RIGHT_TCP, contact[RIGHT_SLICE], spine)
    last_pose = kinematics.fk(RIGHT_TCP, hold[-1, RIGHT_SLICE], spine)
    rotation_delta = Rotation.from_matrix(first_pose[:3, :3]).inv() * Rotation.from_matrix(
        last_pose[:3, :3]
    )
    print(
        "level lift verification: "
        f"dz={last_pose[2, 3] - first_pose[2, 3]:.4f} m "
        f"dxy={np.linalg.norm(last_pose[:2, 3] - first_pose[:2, 3]):.4f} m "
        f"rotation={math.degrees(rotation_delta.magnitude()):.3f} deg",
        flush=True,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.save(args.output, output)
    print(f"saved {output.shape} to {args.output}", flush=True)


if __name__ == "__main__":
    main()
