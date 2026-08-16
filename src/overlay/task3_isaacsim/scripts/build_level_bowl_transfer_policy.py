#!/usr/bin/env python3
"""Build the verified-contact, level bowl pickup and placement trajectories.

The recorded manipulation stops just above the bowl rim.  This builder lowers
the TCP in world Z until a finger pad is actually touching the rim, closes the
gripper at that fixed pose, and then generates a world-vertical lift.  The
placement trajectory is the exact reverse Cartesian path followed by opening
and a collision-free retreat.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from adapt_feeding_policy import RIGHT_TCP, UrdfKinematics, solve_pose
from level_bowl_lift_policy import solve_vertical_lift


RIGHT_SLICE = slice(10, 17)

# The robot base settles to a small roll/pitch in Isaac Sim.  This is world up
# expressed in the URDF kinematics frame at the saved pickup pose.
WORLD_UP_IN_BASE = np.array(
    (-0.258299710, 0.289020414, 0.921818019), dtype=np.float64
)

# Measured pose at the first strict visual rim contact after the base was
# closed-loop aligned to PICKUP_POSE (6 mm / 0.35 degree tolerance).
REFERENCE_CONTACT_Q = np.array(
    (
        0.619940877,
        -1.286283016,
        -1.001810670,
        -3.004019976,
        -1.659489036,
        1.178652287,
        1.159191728,
    ),
    dtype=np.float64,
)


def cosine_path(first: np.ndarray, last: np.ndarray, frames: int) -> np.ndarray:
    phase = np.linspace(0.0, 1.0, frames, endpoint=True)
    blend = 0.5 - 0.5 * np.cos(np.pi * phase)
    return first + blend[:, None] * (last - first)


def repeat_action(action: np.ndarray, frames: int) -> np.ndarray:
    return np.repeat(action[None, :], frames, axis=0)


def lowered_contact_joints(
    kinematics: UrdfKinematics,
    spine: float,
    lower_m: float,
) -> np.ndarray:
    if lower_m == 0.0:
        return REFERENCE_CONTACT_Q.copy()
    reference_pose = kinematics.fk(RIGHT_TCP, REFERENCE_CONTACT_Q, spine)
    target_pose = reference_pose.copy()
    target_pose[:3, 3] -= WORLD_UP_IN_BASE * lower_m
    joints, position_error, angle_error = solve_pose(
        kinematics,
        RIGHT_TCP,
        target_pose,
        REFERENCE_CONTACT_Q,
        REFERENCE_CONTACT_Q,
        spine,
    )
    if position_error > 0.002 or angle_error > np.deg2rad(2.0):
        raise RuntimeError(
            "unable to solve lowered rim contact: "
            f"position_error={position_error:.6f} m "
            f"angle_error={np.rad2deg(angle_error):.3f} deg"
        )
    return joints


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manipulation", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--contact-lower", type=float, default=0.0)
    parser.add_argument("--lift-height", type=float, default=0.160)
    args = parser.parse_args()

    manipulation = np.load(args.manipulation, allow_pickle=False).astype(
        np.float64
    )
    if manipulation.ndim != 2 or manipulation.shape[1] != 20:
        raise ValueError(f"expected (N, 20), got {manipulation.shape}")
    if args.contact_lower < 0.0 or args.lift_height <= 0.0:
        raise ValueError("contact lowering cannot be negative; lift must be positive")

    kinematics = UrdfKinematics(args.urdf)
    template = manipulation[-1].copy()
    spine = float(template[19])
    contact_q = lowered_contact_joints(
        kinematics, spine, args.contact_lower
    )

    # Move from the recorded pre-contact endpoint to verified rim contact
    # while open, then close without any simultaneous arm motion.
    approach = repeat_action(template, 120)
    approach[:, RIGHT_SLICE] = cosine_path(
        template[RIGHT_SLICE], contact_q, len(approach)
    )
    approach[:, 18] = 0.75

    contact = template.copy()
    contact[RIGHT_SLICE] = contact_q
    contact[18] = 0.0
    close = repeat_action(contact, 120)
    phase = np.linspace(0.0, 1.0, len(close), endpoint=True)
    smooth = phase * phase * (3.0 - 2.0 * phase)
    close[:, 18] = 0.75 * (1.0 - smooth)
    close_dwell = repeat_action(contact, 60)

    lifted_q = solve_vertical_lift(
        kinematics,
        contact_q,
        spine,
        args.lift_height,
        300,
        6,
        direction=WORLD_UP_IN_BASE,
    )
    lift = repeat_action(contact, len(lifted_q))
    lift[:, RIGHT_SLICE] = lifted_q
    lift_hold = repeat_action(lift[-1], 120)
    pickup = np.concatenate((approach, close, close_dwell, lift, lift_hold))

    # At the equal-height destination table, retrace the vertical path, allow
    # the bowl to settle, open, and retreat with the gripper clear.
    destination_hold = repeat_action(lift[-1], 60)
    descend = repeat_action(contact, len(lifted_q))
    descend[:, RIGHT_SLICE] = lifted_q[::-1]
    settle = repeat_action(contact, 75)
    opened = contact.copy()
    opened[18] = 1.0
    opening = repeat_action(opened, 120)
    opening[:, 18] = smooth
    release_dwell = repeat_action(opened, 60)
    retreat = repeat_action(opened, len(lifted_q))
    retreat[:, RIGHT_SLICE] = lifted_q
    retreat_hold = repeat_action(retreat[-1], 90)
    place = np.concatenate(
        (
            destination_hold,
            descend,
            settle,
            opening,
            release_dwell,
            retreat,
            retreat_hold,
        )
    )

    args.output_dir.mkdir(parents=True, exist_ok=True)
    pickup_path = args.output_dir / "right_arm_bowl_close_level_lift_v3.npy"
    place_path = args.output_dir / "right_arm_bowl_level_place_v3.npy"
    np.save(pickup_path, pickup)
    np.save(place_path, place)
    print(
        "verified rim contact: "
        f"lower={args.contact_lower:.3f} m q="
        + " ".join(f"{value:.9f}" for value in contact_q)
    )
    print(f"saved {pickup.shape} to {pickup_path}")
    print(f"saved {place.shape} to {place_path}")


if __name__ == "__main__":
    main()
