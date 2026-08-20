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
import json
import pathlib
import sys
import threading

from i2rt.robots.utils import ArmType, GripperType
from yam_setup import check_transits, confirm, connect, release

from yam_store import TaughtPositionStore

from unitelabs.i2rt_yam.io import (
    CollisionChecker,
    JointVector,
    LimitValidator,
    MotionLimits,
    SimRobotAdapter,
    YamError,
    execute_path,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="*", help="Taught position names, in order. Omit when using --path.")
    parser.add_argument(
        "--path",
        nargs="+",
        metavar="NAME",
        help="One or more named paths, played back to back in a single connection.",
    )
    parser.add_argument("--paths", type=pathlib.Path, default=pathlib.Path("paths.json"))
    parser.add_argument("--store", type=pathlib.Path, default=pathlib.Path("positions.json"))
    parser.add_argument("--channel", help="CAN interface. Omit to run in simulation.")
    parser.add_argument("--arm", default="yam", choices=ArmType.available_arms())
    parser.add_argument("--gripper", default="linear_4310", choices=GripperType.available_grippers())
    parser.add_argument("--allow-motion", action="store_true", help="Required to move a physical arm.")
    parser.add_argument(
        "--coulomb",
        action="store_true",
        help=(
            "Add the per-joint Coulomb friction feedforward from the arm config. "
            "Cancels breakaway friction, so a joint pulling against resistance creeps "
            "instead of sticking then snapping free. Off by default in i2rt."
        ),
    )
    parser.add_argument("--max-joint-velocity", type=float, default=0.35, help="rad/s (default: 0.35)")
    parser.add_argument(
        "--gripper-velocity",
        type=float,
        help=(
            "Jaw speed cap, normalized units/s (1.0 is the full 96 mm stroke). "
            "Omit and a grip-only step takes 0.1 s, snapping the jaws shut."
        ),
    )
    parser.add_argument("--transit-threshold", type=float, default=2.5, help="rad; report joint sweeps above this")
    parser.add_argument("--allow-large-transit", action="store_true", help="Skip the transit confirmation prompt.")
    args = parser.parse_args()

    sim = args.channel is None
    if not sim and not args.allow_motion:
        parser.error("--channel moves a physical arm; pass --allow-motion to confirm")
    if bool(args.names) == bool(args.path):
        parser.error("give either position names or --path, not both")

    names = args.names
    if args.path:
        # Order lives here, not in positions.json: TaughtPositionStore rewrites
        # that file with only version+positions, dropping any key it does not own.
        names = []
        for path_name in args.path:
            try:
                document = json.loads(args.paths.read_text(encoding="utf-8"))
                names.extend(str(step) for step in document["paths"][path_name]["steps"])
            except (OSError, KeyError, ValueError) as error:
                print(f"error: cannot read path {path_name!r} from {args.paths}: {error}")
                return 1

    try:
        store = TaughtPositionStore(args.store)
        waypoints = [store.get(name) for name in names]
    except YamError as error:
        print(f"error: {error}")
        return 1

    arm_type = ArmType.from_string_name(args.arm)
    gripper_type = GripperType.from_string_name(args.gripper)
    robot = connect(
        channel=args.channel or "can0",
        arm_type=arm_type,
        gripper_type=gripper_type,
        zero_gravity_mode=True,
        sim=sim,
        use_coulomb_friction=args.coulomb,
    )
    if sim:
        robot = SimRobotAdapter(robot, arm_type, gripper_type)

    limits = MotionLimits(max_joint_velocity=args.max_joint_velocity, max_gripper_velocity=args.gripper_velocity)
    validator = LimitValidator.from_robot(robot, args.max_joint_velocity)
    collisions = CollisionChecker.from_robot(robot)

    try:
        # Whole path first, so a bad waypoint fails with the arm stationary.
        for name, waypoint in zip(names, waypoints, strict=True):
            validator.validate_position(waypoint)
            if collisions is not None and collisions.would_collide(waypoint):
                print(f"error: {name} would self-collide")
                return 1

        hazards, notes = check_transits(names, waypoints, args.transit_threshold)
        for note in notes:
            print(f"  note {note}")
        for hazard in hazards:
            print(f"  WARN {hazard}")
        if hazards:
            print("  Interpolation is linear in joint space; nothing checks the sweep between waypoints.")
            if not args.allow_large_transit and not confirm("Proceed anyway?"):
                print("aborted")
                return 1

        label = " + ".join(args.path) if args.path else " -> ".join(names)
        mode = "SIMULATION" if sim else "HARDWARE"
        print(f"{mode}: {label} ({len(names)} waypoints) at {args.max_joint_velocity} rad/s")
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
