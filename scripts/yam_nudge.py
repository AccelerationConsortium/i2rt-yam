"""
Shift a taught pose by a Cartesian offset, in millimetres.

FK the pose, move it, IK back with the original as the seed -- so position
changes and the wrist orientation does not. Use it to correct a placement
without re-teaching.

    # 3 mm in +x, and keep the derived approach/open/lift poses in step
    uv run python scripts/yam_nudge.py --pose flex_drop_b --dx 3 \\
        --also flex_drop_b_above flex_drop_b_open flex_drop_b_lift

    # went the wrong way? reverse it with double the offset
    uv run python scripts/yam_nudge.py --pose flex_drop_b --dx -6 \\
        --also flex_drop_b_above flex_drop_b_open flex_drop_b_lift

Axes are the robot base frame. At the Flex drop the arm points along -y, so
+y is toward the robot and x is across it. ``--also`` poses get the identical
offset, which preserves any vertical structure between them.

Touches no hardware: it reads the model for kinematics and rewrites the store.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import pathlib
import sys

from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType

from yam_store import TaughtPositionStore

from unitelabs.i2rt_yam.io import KinematicsEngine, YamError


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pose", required=True, help="Name of the taught pose to shift.")
    parser.add_argument("--also", nargs="*", default=[], help="Other poses to shift by the same offset.")
    parser.add_argument("--dx", type=float, default=0.0, help="Offset in mm along base x.")
    parser.add_argument("--dy", type=float, default=0.0, help="Offset in mm along base y (+ is toward the robot).")
    parser.add_argument("--dz", type=float, default=0.0, help="Offset in mm along base z (+ is up).")
    parser.add_argument(
        "--match-z",
        metavar="POSE",
        help="Set the height to match another pose instead of giving --dz. Saves measuring it first.",
    )
    parser.add_argument("--store", type=pathlib.Path, default=pathlib.Path("positions.json"))
    parser.add_argument("--arm", default="yam", choices=ArmType.available_arms())
    parser.add_argument("--gripper", default="linear_4310", choices=GripperType.available_grippers())
    parser.add_argument("--dry-run", action="store_true", help="Report the change without saving.")
    args = parser.parse_args()

    if not (args.dx or args.dy or args.dz or args.match_z):
        parser.error("give at least one of --dx, --dy, --dz, --match-z")
    if args.dz and args.match_z:
        parser.error("--dz and --match-z both set the height; pick one")

    robot = get_yam_robot(
        sim=True,
        arm_type=ArmType.from_string_name(args.arm),
        gripper_type=GripperType.from_string_name(args.gripper),
    )
    try:
        kin = KinematicsEngine.from_robot(robot)
        store = TaughtPositionStore(args.store)
        dz = args.dz / 1000.0
        if args.match_z:
            # Resolve here rather than making the caller measure it in a
            # separate run: each invocation pays a MuJoCo model load.
            reference = kin.forward(store.get(args.match_z)).z
            dz = reference - kin.forward(store.get(args.pose)).z
            print(f"matching {args.pose} height to {args.match_z}: {dz * 1000:+.1f} mm")
        offset = (args.dx / 1000.0, args.dy / 1000.0, dz)
        updates = {}
        for name in [args.pose, *args.also]:
            pose = store.get(name)
            before = kin.forward(pose)
            target = dataclasses.replace(before, x=before.x + offset[0], y=before.y + offset[1], z=before.z + offset[2])
            moved = kin.inverse(target, seed=pose)
            after = kin.forward(moved)
            error = math.dist((after.x, after.y, after.z), (target.x, target.y, target.z)) * 1000
            print(
                f"{name:<24} "
                f"({before.x:+.4f} {before.y:+.4f} {before.z:+.4f}) -> "
                f"({after.x:+.4f} {after.y:+.4f} {after.z:+.4f})   IK error {error:.3f} mm"
            )
            # Preserve the gripper value: only the position is being corrected.
            updates[name] = dataclasses.replace(moved, gripper=pose.gripper)
    except YamError as error:
        print(f"error: {error}")
        return 1
    finally:
        robot.close()

    if args.dry_run:
        print("\ndry run: nothing written")
        return 0
    for name, vector in updates.items():
        store.capture(name, vector)
    print(f"\nwrote {len(updates)} pose(s) to {args.store}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
