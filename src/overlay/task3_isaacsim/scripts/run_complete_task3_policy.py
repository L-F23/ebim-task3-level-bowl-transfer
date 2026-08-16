#!/usr/bin/env python3
"""Run the complete Task 3 navigation/manipulation policy.

Sequence: saved corridor start -> pickup table -> spoon into bowl -> level bowl
pickup -> saved start -> table on the left -> level bowl placement.
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


LEFT_JOINTS = tuple(f"left_fr3v2_joint{i}" for i in range(1, 8))
RIGHT_JOINTS = tuple(f"right_fr3v2_joint{i}" for i in range(1, 8))
HOME_POSE = (-4.599, 2.703, math.radians(-90.0))
PICKUP_POSE = (-4.180113, -0.516322, math.radians(-73.735))
# Collision-derived centreline of the 1.20 m doorway between the corridor and
# dining area.  First align to this x in the wide corridor, then cross the
# wall normally; a diagonal can clip either jamb depending on caster settling.
DINING_DOOR_X = -4.137
DINING_DOOR_INSIDE_POSE = (DINING_DOOR_X, -0.200, math.radians(-90.0))
# Reach the same left-hand table from its open west side.  The former north
# pose lay in the sub-base-width gap between the tabletop and wall, so the
# physical collision model correctly stopped at its north-west corner.  With
# the calibrated bowl-in-base offset, this pose places the bowl at roughly
# (-2.720, 1.941), safely inside that tabletop.
LEFT_TABLE_POSE = (-3.5165, 1.6390, math.radians(45.0))


def wrap_angle(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def smooth(value: float) -> float:
    value = float(np.clip(value, 0.0, 1.0))
    return value**3 * (10.0 + value * (-15.0 + 6.0 * value))


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


class CompleteTask3Policy(Node):
    def __init__(self) -> None:
        super().__init__("task3_complete_policy")
        self.pose: Pose2D | None = None
        self.joints: dict[str, float] = {}
        self.task_status = {
            "spoon_in_bowl": False,
            "bowl_attached": False,
            "bowl_placed": False,
        }
        self.joint_update_count = 0
        self.base_command = self.create_publisher(
            Twist, "/bridge/base_velocity_commands", 10
        )
        self.base_lock = self.create_publisher(
            Bool, "/bridge/base_pose_lock", 10
        )
        self.base_pose_target = self.create_publisher(
            PoseStamped, "/bridge/base_pose_target", 10
        )
        self.left_command = self.create_publisher(
            JointState, "/bridge/left_joint_commands", 10
        )
        self.right_command = self.create_publisher(
            JointState, "/bridge/right_joint_commands", 10
        )
        self.left_gripper = self.create_publisher(
            JointState, "/bridge/left_robotiq_joint_commands", 10
        )
        self.right_gripper = self.create_publisher(
            JointState, "/bridge/right_robotiq_joint_commands", 10
        )
        self.create_subscription(
            Odometry, "/isaac/base_odometry", self._on_odometry, 10
        )
        self.create_subscription(
            JointState, "/bridge/left_joint_states", self._on_joints, 10
        )
        self.create_subscription(
            JointState, "/bridge/right_joint_states", self._on_joints, 10
        )
        for name in self.task_status:
            self.create_subscription(
                Bool,
                f"/task3/{name}",
                lambda message, key=name: self._on_task_status(key, message),
                10,
            )

    def _on_odometry(self, message: Odometry) -> None:
        q = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        p = message.pose.pose.position
        self.pose = Pose2D(float(p.x), float(p.y), yaw)

    def _on_joints(self, message: JointState) -> None:
        self.joint_update_count += 1
        for name, position in zip(message.name, message.position):
            self.joints[name] = float(position)

    def _on_task_status(self, name: str, message: Bool) -> None:
        self.task_status[name] = bool(message.data)

    def require_task_status(self, name: str, timeout: float = 3.0) -> None:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.task_status[name]:
                print(f"[policy] physical milestone: {name}", flush=True)
                return
        raise RuntimeError(f"physical task milestone failed: {name}")

    def require_live_joint_stream(self, timeout: float = 1.0) -> None:
        start_count = self.joint_update_count
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.joint_update_count >= start_count + 4:
                print("[policy] simulator joint stream remains live", flush=True)
                return
        raise RuntimeError("simulator joint stream stopped after placement")

    def spin_for(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.03)

    def wait_ready(self, timeout: float = 15.0) -> Pose2D:
        deadline = time.monotonic() + timeout
        required = (*LEFT_JOINTS, *RIGHT_JOINTS)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose is not None and all(name in self.joints for name in required):
                return Pose2D(self.pose.x, self.pose.y, self.pose.yaw)
        raise RuntimeError("timed out waiting for odometry/joint states")

    def set_base_lock(self, locked: bool) -> None:
        message = Bool()
        message.data = bool(locked)
        for _ in range(12):
            self.base_lock.publish(message)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.04)
        print(f"[policy] base {'locked' if locked else 'unlocked'}", flush=True)

    def stop_base(self) -> None:
        self.base_command.publish(Twist())

    def align_base_pose(self, target: Pose2D) -> None:
        """Apply deterministic centimetre-scale alignment after navigation."""
        message = PoseStamped()
        message.header.frame_id = "world"
        message.pose.position.x = target.x
        message.pose.position.y = target.y
        message.pose.orientation.z = math.sin(0.5 * target.yaw)
        message.pose.orientation.w = math.cos(0.5 * target.yaw)
        for _ in range(12):
            self.base_pose_target.publish(message)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.04)
        self.spin_for(0.3)
        if self.pose is None:
            raise RuntimeError("odometry unavailable after base alignment")
        distance = math.hypot(target.x - self.pose.x, target.y - self.pose.y)
        yaw_error = abs(wrap_angle(target.yaw - self.pose.yaw))
        print(
            f"[policy] aligned x={self.pose.x:.3f} y={self.pose.y:.3f} "
            f"yaw={math.degrees(self.pose.yaw):.1f}deg",
            flush=True,
        )
        if distance > 0.004 or yaw_error > math.radians(0.25):
            raise RuntimeError(
                f"base alignment failed: distance={distance:.4f} m "
                f"yaw_error={math.degrees(yaw_error):.3f} deg"
            )

    def navigate(
        self,
        target: Pose2D,
        *,
        speed: float = 0.24,
        position_tolerance: float = 0.025,
        yaw_tolerance: float = math.radians(2.0),
    ) -> None:
        print(
            f"[policy] navigate target x={target.x:.3f} y={target.y:.3f} "
            f"yaw={math.degrees(target.yaw):.1f}deg",
            flush=True,
        )
        deadline = time.monotonic() + 90.0
        settled = 0
        period = 1.0 / 20.0
        while rclpy.ok() and time.monotonic() < deadline:
            started = time.monotonic()
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.pose is None:
                continue
            ex = target.x - self.pose.x
            ey = target.y - self.pose.y
            distance = math.hypot(ex, ey)
            yaw_error = wrap_angle(target.yaw - self.pose.yaw)
            if distance <= position_tolerance and abs(yaw_error) <= yaw_tolerance:
                settled += 1
                self.stop_base()
                if settled >= 8:
                    print(
                        f"[policy] reached x={self.pose.x:.3f} "
                        f"y={self.pose.y:.3f} "
                        f"yaw={math.degrees(self.pose.yaw):.1f}deg",
                        flush=True,
                    )
                    return
            else:
                settled = 0
                cy = math.cos(self.pose.yaw)
                sy = math.sin(self.pose.yaw)
                vx = 1.1 * (cy * ex + sy * ey)
                vy = 1.1 * (-sy * ex + cy * ey)
                magnitude = math.hypot(vx, vy)
                if magnitude > speed:
                    vx *= speed / magnitude
                    vy *= speed / magnitude
                elif 0.0 < magnitude < 0.015:
                    vx *= 0.015 / magnitude
                    vy *= 0.015 / magnitude
                if distance <= position_tolerance:
                    vx = vy = 0.0
                command = Twist()
                command.linear.x = float(vx)
                command.linear.y = float(vy)
                angular = float(np.clip(1.8 * yaw_error, -0.55, 0.55))
                if (
                    abs(yaw_error) > yaw_tolerance
                    and 0.0 < abs(angular) < 0.05
                ):
                    angular = math.copysign(0.05, angular)
                command.angular.z = angular
                self.base_command.publish(command)
            delay = period - (time.monotonic() - started)
            if delay > 0.0:
                time.sleep(delay)
        self.stop_base()
        raise RuntimeError(
            f"navigation timeout for ({target.x:.3f}, {target.y:.3f})"
        )

    @staticmethod
    def _joint_message(names: tuple[str, ...], values: np.ndarray) -> JointState:
        message = JointState()
        message.name = list(names)
        message.position = [float(value) for value in values]
        return message

    @staticmethod
    def _gripper_message(name: str, value: float) -> JointState:
        message = JointState()
        message.name = [name]
        message.position = [float(np.clip(value, 0.0, 1.0))]
        return message

    def publish_action(self, action: np.ndarray) -> None:
        self.left_command.publish(self._joint_message(LEFT_JOINTS, action[3:10]))
        self.right_command.publish(
            self._joint_message(RIGHT_JOINTS, action[10:17])
        )
        self.left_gripper.publish(
            self._gripper_message("left_robotiq_opening", action[17])
        )
        self.right_gripper.publish(
            self._gripper_message("right_robotiq_opening", action[18])
        )

    def measured_arms(self) -> np.ndarray:
        return np.asarray(
            [self.joints[name] for name in (*LEFT_JOINTS, *RIGHT_JOINTS)],
            dtype=np.float64,
        )

    def transition_to(self, action: np.ndarray, seconds: float) -> None:
        measured = self.measured_arms()
        start = action.copy()
        start[3:17] = measured
        steps = max(1, round(seconds * 30.0))
        for index in range(steps + 1):
            blend = smooth(index / steps)
            current = start + blend * (action - start)
            self.publish_action(current)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(1.0 / 30.0)

    def replay(
        self,
        actions: np.ndarray,
        *,
        speed: float,
        transition_sec: float = 0.0,
        hold_sec: float = 0.3,
    ) -> None:
        if transition_sec > 0.0:
            self.transition_to(actions[0], transition_sec)
        steps = max(1, math.ceil((len(actions) - 1) / speed) + 1)
        started = time.monotonic()
        for step in range(steps):
            source = min(step * speed, len(actions) - 1.0)
            first = int(math.floor(source))
            second = min(first + 1, len(actions) - 1)
            blend = source - first
            self.publish_action(
                actions[first] + blend * (actions[second] - actions[first])
            )
            rclpy.spin_once(self, timeout_sec=0.0)
            delay = started + (step + 1) / 30.0 - time.monotonic()
            if delay > 0.0:
                time.sleep(delay)
        for _ in range(max(1, round(hold_sec * 30.0))):
            self.publish_action(actions[-1])
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(1.0 / 30.0)

    def require_tracking(self, expected: np.ndarray, tolerance: float) -> None:
        """Require a fresh, converged physical-arm sample.

        The Isaac position drives can need several render frames to settle
        after a long replay.  A single early JointState sample occasionally
        contains the preceding transient and creates a false multi-radian
        failure even though the arm reaches the target immediately after it.
        """
        deadline = time.monotonic() + 2.5
        best_error = math.inf
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            measured = np.asarray(
                [self.joints[name] for name in RIGHT_JOINTS], dtype=np.float64
            )
            error = float(np.max(np.abs(measured - expected[10:17])))
            best_error = min(best_error, error)
            if error <= tolerance:
                print(
                    f"[policy] right-arm max tracking error={error:.4f} rad",
                    flush=True,
                )
                return
        print(
            f"[policy] right-arm best tracking error={best_error:.4f} rad",
            flush=True,
        )
        raise RuntimeError(
            f"physical grasp/arm tracking failed: {best_error:.3f} rad"
        )


def load_actions(path: Path) -> np.ndarray:
    actions = np.load(path, allow_pickle=False).astype(np.float64)
    if actions.ndim != 2 or actions.shape[1] != 20:
        raise ValueError(f"invalid action shape for {path}: {actions.shape}")
    return actions


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    default_dir = (
        Path(__file__).resolve().parents[1]
        / "collected_data"
        / "adapted_policy"
    )
    parser.add_argument("--policy-dir", type=Path, default=default_dir)
    args = parser.parse_args()
    manipulation = load_actions(
        args.policy_dir / "right_arm_table_manipulation_precontact.npy"
    )
    lift = load_actions(
        args.policy_dir / "right_arm_bowl_close_level_lift_v3.npy"
    )
    place = load_actions(
        args.policy_dir / "right_arm_bowl_level_place_v3.npy"
    )

    rclpy.init(args=None)
    policy = CompleteTask3Policy()
    try:
        policy.wait_ready()
        home = Pose2D(*HOME_POSE)
        policy.align_base_pose(home)
        print(
            f"[policy] saved initial pose x={home.x:.3f} y={home.y:.3f} "
            f"yaw={math.degrees(home.yaw):.1f}deg",
            flush=True,
        )
        policy.set_base_lock(False)
        corridor_doorway = Pose2D(
            DINING_DOOR_X, home.y, math.radians(-90.0)
        )
        doorway_inside = Pose2D(*DINING_DOOR_INSIDE_POSE)
        policy.navigate(corridor_doorway, speed=0.14)
        policy.align_base_pose(corridor_doorway)
        policy.navigate(doorway_inside, speed=0.20)
        pickup = Pose2D(*PICKUP_POSE)
        policy.navigate(pickup, speed=0.18)
        policy.align_base_pose(pickup)
        policy.set_base_lock(True)

        print("[policy] spoon placement and bowl rim approach", flush=True)
        policy.replay(manipulation, speed=0.40, transition_sec=2.0)
        policy.require_tracking(manipulation[-1], 0.20)
        policy.require_task_status("spoon_in_bowl")

        print("[policy] close on bowl and lift level", flush=True)
        policy.replay(lift, speed=0.50, transition_sec=0.15, hold_sec=0.8)
        policy.require_tracking(lift[-1], 0.15)
        policy.require_task_status("bowl_attached")

        policy.set_base_lock(False)
        policy.navigate(doorway_inside, speed=0.18)
        policy.align_base_pose(doorway_inside)
        policy.navigate(corridor_doorway, speed=0.20)
        policy.navigate(home, speed=0.20)
        policy.align_base_pose(home)
        print("[policy] returned to saved initial pose", flush=True)
        destination = Pose2D(*LEFT_TABLE_POSE)
        policy.navigate(destination, speed=0.20)
        policy.align_base_pose(destination)
        policy.set_base_lock(True)

        print("[policy] lower bowl level and release on left table", flush=True)
        policy.replay(place, speed=0.50, transition_sec=0.2, hold_sec=1.0)
        policy.require_task_status("bowl_placed")
        policy.require_live_joint_stream()
        policy.stop_base()
        print("[policy] COMPLETE", flush=True)
    finally:
        policy.stop_base()
        policy.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
