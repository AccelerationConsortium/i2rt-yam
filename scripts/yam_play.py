"""
Play taught positions in order, as a motion path.

A harness over the io layer: ``TaughtPositionStore`` for the poses,
``LimitValidator`` for the pre-flight, ``execute_path`` for the move,
``SimRobotAdapter`` for the simulator. No control logic of its own.

Runs in simulation unless given a ``--channel``, which also requires
``--allow-motion`` -- the flag scheme from ``tests/conftest.py``.

    uv run python scripts/yam_play.py home approach grasp
    uv run python scripts/yam_play.py home approach grasp --channel can0 --allow-motion
"""

from __future__ import annotations

import argparse
import pathlib
import sys
import threading

from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType
from yam_setup import release

from unitelabs.i2rt_yam.io import (
    CollisionChecker,
    JointVector,
    LimitValidator,
    MotionLimits,
    SimRobotAdapter,
    TaughtPositionStore,
    YamError,
    execute_path,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="+", help="Taught position names, in order.")
    parser.add_argument("--store", type=pathlib.Path, default=pathlib.Path("positions.json"))
    parser.add_argument("--channel", help="CAN interface. Omit to run in simulation.")
    parser.add_argument("--arm", default="yam", choices=ArmType.available_arms())
    parser.add_argument("--gripper", default="linear_4310", choices=GripperType.available_grippers())
    parser.add_argument("--allow-motion", action="store_true", help="Required to move a physical arm.")
    parser.add_argument("--max-joint-velocity", type=float, default=0.35, help="rad/s (default: 0.35)")
    args = parser.parse_args()

    sim = args.channel is None
    if not sim and not args.allow_motion:
        parser.error("--channel moves a physical arm; pass --allow-motion to confirm")

    try:
        store = TaughtPositionStore(args.store)
        waypoints = [store.get(name) for name in args.names]
    except YamError as error:
        print(f"error: {error}")
        return 1

    arm_type = ArmType.from_string_name(args.arm)
    gripper_type = GripperType.from_string_name(args.gripper)
    robot = get_yam_robot(
        channel=args.channel or "can0",
        arm_type=arm_type,
        gripper_type=gripper_type,
        zero_gravity_mode=True,
        sim=sim,
    )
    if sim:
        robot = SimRobotAdapter(robot, arm_type, gripper_type)

    limits = MotionLimits(max_joint_velocity=args.max_joint_velocity)
    validator = LimitValidator.from_robot(robot, args.max_joint_velocity)
    collisions = CollisionChecker.from_robot(robot)

    try:
        # Whole path first, so a bad waypoint fails with the arm stationary.
        for name, waypoint in zip(args.names, waypoints, strict=True):
            validator.validate_position(waypoint)
            if collisions is not None and collisions.would_collide(waypoint):
                print(f"error: {name} would self-collide")
                return 1

        print(f"{'SIMULATION' if sim else 'HARDWARE'}: {' -> '.join(args.names)} at {args.max_joint_velocity} rad/s")
        start = JointVector.from_array(robot.get_joint_pos().copy())
        if not execute_path(robot, start, waypoints, limits, threading.Event()):
            print("stopped")
            return 1
    except YamError as error:
        print(f"error: {error}")
        return 1
    except KeyboardInterrupt:
        print("\ninterrupted; arm holding position")
        return 1
    finally:
        # close() stops the control thread and the arm falls; gate on confirmation.
        release(robot, sim)

    print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
