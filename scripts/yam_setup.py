"""
LEGACY: teaches against the arm directly over CAN, without the connector.

Use ``scripts/yam_teach.py`` instead, which teaches through the running
connector. This script is kept because it can do two things the connector
cannot: ``hold`` (grip while the arm stays hand-guidable, for teaching a drop
while carrying) and a pre-connect adapter and motor check. It opens the CAN bus
itself, so never run it while the connector is up.

Guided setup for taught positions: runs the whole sequence, start to finish.

Automates everything that can be automated -- adapter check, motor check,
connection, validation, saving -- and stops only where a human is physically
required: hand-guiding the arm, and confirming the two moments the hardware
actually moves.

    uv run python scripts/yam_setup.py --channel can0
    uv run python scripts/yam_setup.py            # simulation, no hardware

Output is a ``positions.json`` the connector reads directly
(``scripts/yam_store.py``), replayable with ``scripts/yam_sila_play.py``.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import pathlib
import sys
import threading
import time

import numpy as np

from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType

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

STEPS = 5

GRIP_PRELOAD = 0.8479
"""Jaw width commanded when gripping: 81.4 mm on the 96 mm stroke."""


def step(number: int, title: str) -> None:
    print(f"\n\033[1m[{number}/{STEPS}] {title}\033[0m")


def ok(message: str) -> None:
    print(f"  \033[32mok\033[0m   {message}")


def warn(message: str) -> None:
    print(f"  \033[33mwarn\033[0m {message}")


def fail(message: str) -> None:
    print(f"  \033[31mfail\033[0m {message}")


def confirm(question: str) -> bool:
    try:
        return input(f"  \033[1m{question} [y/N]\033[0m ").strip().lower() in {"y", "yes"}
    except EOFError:
        return False


def check_adapter(channel: str) -> bool:
    """Report whether a gs_usb adapter is attached. Always True off macOS."""
    if sys.platform != "darwin":
        ok(f"assuming socketcan on {channel} (not macOS)")
        return True
    try:
        from gs_usb.gs_usb import GsUsb

        devices = GsUsb.scan()
    except Exception as error:  # noqa: BLE001 - any import/USB failure means no adapter
        fail(f"could not scan for adapters: {error}")
        return False
    if not devices:
        fail("no gs_usb adapter found -- is the CANable plugged in?")
        return False
    ok(f"{devices[0]} -> {channel}")
    return True


def check_motors(channel: str, expected: int, rounds: int = 3) -> bool:
    """
    Ping each motor, taking the union across rounds.

    A motor that answers even once is present; the gs_usb backend drops frames
    intermittently on macOS, so a single round under-reports.
    """
    from i2rt.motor_drivers.dm_driver import ControlMode, DMSingleMotorCanInterface, MotorType

    ids = list(range(1, expected + 1))
    seen: set[int] = set()
    per_round = []
    interface = DMSingleMotorCanInterface(channel=channel, bustype="socketcan", control_mode=ControlMode.MIT)
    try:
        for _ in range(rounds):
            found = set()
            for motor_id in ids:
                try:
                    interface.motor_on(motor_id, MotorType.DM4310)
                    interface.motor_off(motor_id)
                    found.add(motor_id)
                except Exception:  # noqa: BLE001 - a silent motor is the signal
                    continue
            per_round.append(len(found))
            seen |= found
            if len(seen) == expected:
                break
    finally:
        interface.close()

    missing = sorted(set(ids) - seen)
    if missing:
        fail(f"no response from motor(s) {missing} after {len(per_round)} rounds")
        return False
    ok(f"all {expected} motors responded (per round: {per_round})")
    if min(per_round) < expected:
        warn("some rounds dropped frames; the gs_usb backend on macOS is lossy under load")
    return True


def hold_gripper(robot: object, opening: float) -> None:
    """
    Hold the gripper closed while leaving the arm hand-guidable.

    Needed to teach a pose while carrying something. The two ready-made modes
    are both all-or-nothing: ``enter_gravity_comp_idle()`` zeroes every gain, so
    the jaws drop whatever they hold, and ``Gripper.set_opening()`` re-commands
    the arm at its current position, so the arm goes stiff.

    ``command_joint_state`` takes per-joint gain arrays, so the two can be
    separated: the arm gets zero kp with its gravity-comp kd -- the same gains
    ``enter_gravity_comp_idle`` applies -- while the gripper keeps its normal
    control gains. Gravity compensation itself is added in
    ``MotorChainRobot.update`` regardless of the commands, so the arm still
    holds itself up, and ``GripperForceLimiter`` still bounds the grip force.

    Args:
        robot: The robot to command.
        opening: Gripper target, 0.0 closed to 1.0 open.
    """
    info = robot.get_robot_info()
    index = info["gripper_index"]
    if index is None:
        message = "No gripper fitted."
        raise ValueError(message)
    control_kp = np.asarray(info["kp"], dtype=float)
    control_kd = np.asarray(info["kd"], dtype=float)
    # SimRobotAdapter's info dict omits grav_comp_kd; zero damping there still
    # leaves the arm compliant, just undamped.
    idle_kd = info.get("grav_comp_kd")
    kd = np.zeros(len(control_kp)) if idle_kd is None else np.asarray(idle_kd, dtype=float).copy()
    kp = np.zeros(len(control_kp))
    kp[index] = control_kp[index]
    kd[index] = control_kd[index]
    pos = np.asarray(robot.get_joint_pos(), dtype=float).copy()
    pos[index] = opening
    robot.command_joint_state({"pos": pos, "vel": np.zeros_like(pos), "kp": kp, "kd": kd})


def teach(robot: object, store: TaughtPositionStore) -> list[str]:
    """
    Run the capture loop. Returns the names captured this session, in order.

    The gripper value captured here is whatever the jaws are physically resting
    at -- gravity-comp idle zeroes their gains, so it measures the object rather
    than commanding a grip. Preload is applied to the store afterwards.
    """
    print("  Move the arm by hand, then type a name and press Enter to capture it.")
    print("  Poses:   <name> capture, 'show' current pose, 'list' all, 'del <name>'")
    print("  Carry:   'hold [0..1]' grip while keeping the arm hand-guidable, 'relax' to let go")
    print("  Then:    'done' to finish")
    print("  To teach a pose while carrying: squeeze jaws on, 'hold', guide the arm, capture, 'relax'\n")
    captured: list[str] = []
    while True:
        try:
            line = input("  capture> ").strip()
        except EOFError:
            print()
            break
        except KeyboardInterrupt:
            # Ctrl-C must not tear down the connection: that drops the arm.
            print("\n  (type 'done' to finish -- the arm stays compliant until then)")
            continue
        if not line:
            # A stray Enter must not end the session; exiting drops the arm.
            print("    type a name to capture, or 'done' to finish")
            continue
        if line in {"done", "quit", "exit"}:
            break
        command, _, argument = line.partition(" ")
        try:
            if command == "show":
                print(f"    {_format(_read(robot))}")
            elif command == "list":
                for name in store.list_names():
                    print(f"    {name:<20} {_format(store.get(name))}")
            elif command == "del":
                store.delete(argument.strip())
                if argument.strip() in captured:
                    captured.remove(argument.strip())
                print(f"    deleted {argument.strip()!r}")
            elif command == "hold":
                opening = float(argument) if argument.strip() else GRIP_PRELOAD
                hold_gripper(robot, opening)
                time.sleep(0.5)
                actual = robot.get_observations()["gripper_pos"][0]
                print(f"    holding at {opening * 96:.1f} mm (now {actual * 96:.1f} mm); arm still hand-guidable")
            elif command == "relax":
                robot.enter_gravity_comp_idle()
                print("    all gains zero: arm compliant, gripper RELEASED")
            else:
                # "capture <name>" is the natural thing to type, and without
                # this the pose would be stored under the literal name
                # "capture" with the real name silently discarded.
                name = argument.strip() if command == "capture" else line
                if not name:
                    print("    usage: capture <name>, or just type the name")
                    continue
                vector = _read(robot)
                store.capture(name, vector)
                if name not in captured:
                    captured.append(name)
                print(f"    captured {name!r}: {_format(vector)}")
        except (YamError, ValueError) as error:
            fail(str(error))
    return captured


WRIST_JOINT = 6
"""1-indexed roll axis. A parallel gripper is symmetric about it, so a pose
taught with the wrist the other way round looks identical on the bench."""


def check_transits(
    names: list[str],
    waypoints: list[JointVector],
    threshold: float = 2.5,
) -> tuple[list[str], list[str]]:
    """
    Inspect the sweep between consecutive waypoints, which nothing else checks.

    ``LimitValidator`` and ``CollisionChecker`` both test waypoints only.
    Interpolation is linear in joint space, so a segment can sweep an arm
    through somewhere neither endpoint reveals -- and both endpoints pass.

    Two findings are distinguished. A large delta on any joint is worth seeing
    but is often legitimate (a deck-to-deck turn is a big base rotation). A
    delta near pi on the wrist roll is the signature of a pose re-taught with
    the gripper flipped 180 degrees: physically identical jaws, but the arm
    must spin the wrist a half turn to reach it, usually at working height.

    What makes that dangerous is specifically *swinging a held object* through
    a half turn while the arm is also travelling. Two cases are therefore not
    hazards, and are reported as notes instead:

    * The jaws are open at both ends of the segment -- nothing is held, so
      there is nothing to swing.
    * Only the wrist moves (every other joint is still) -- a deliberate
      reorientation in place, which is the safe way to do it and the reason
      for staging one at a high transit pose.

    Args:
        names: Waypoint names, in order.
        waypoints: The corresponding configurations.
        threshold: Radians above which any joint delta is reported.

    Returns:
        ``(hazards, notes)`` -- hazards are suspected wrist flips and should
        block; notes are large-but-plausible transits, for information.
    """
    hazards: list[str] = []
    notes: list[str] = []
    for index in range(len(waypoints) - 1):
        start, end = waypoints[index], waypoints[index + 1]
        segment = f"{names[index]} -> {names[index + 1]}"
        for joint, (before, after) in enumerate(zip(start.joints, end.joints, strict=True), start=1):
            delta = after - before
            if joint == WRIST_JOINT and abs(abs(delta) - math.pi) < 0.3:
                arm_still = all(abs(b - a) < 0.01 for a, b in zip(start.joints[:-1], end.joints[:-1], strict=True))
                holding = (start.gripper is not None and start.gripper < 0.95) or (
                    end.gripper is not None and end.gripper < 0.95
                )
                if arm_still:
                    notes.append(f"{segment}: wrist reorients {delta:+.3f} rad in place")
                elif not holding:
                    notes.append(f"{segment}: wrist sweeps {delta:+.3f} rad with the jaws open")
                else:
                    hazards.append(
                        f"{segment}: wrist sweeps {delta:+.3f} rad (~pi) while holding -- "
                        f"the load swings a half turn mid-move"
                    )
            elif abs(delta) >= threshold:
                notes.append(f"{segment}: joint {joint} sweeps {delta:+.3f} rad")
    return hazards, notes


def connect(attempts: int = 3, **kwargs: object) -> object:
    """
    Build the robot, retrying the motor handshake on transient CAN failures.

    ``get_yam_robot`` fails fast: one unanswered motor during
    ``DMChainCanInterface._motor_on`` aborts construction. On the macOS gs_usb
    backend frames drop often enough that this fires on a healthy arm, with a
    different motor ID each time. Retrying distinguishes that from a genuinely
    absent motor, which fails on the same ID every attempt.

    Args:
        attempts: How many times to try before giving up.
        **kwargs: Passed through to ``get_yam_robot``.

    Returns:
        The constructed robot.

    Raises:
        AssertionError: If every attempt fails.
    """
    for attempt in range(1, attempts + 1):
        try:
            return get_yam_robot(**kwargs)
        except AssertionError as error:
            if attempt == attempts:
                fail(f"handshake failed {attempts} times; last: {error}")
                raise
            warn(f"handshake attempt {attempt}/{attempts} failed ({error}); retrying")
            time.sleep(1.0)
    raise AssertionError  # unreachable; satisfies the type checker


def release(robot: object, sim: bool) -> None:
    """
    Hold gravity compensation until the operator confirms the arm is supported.

    ``MotorChainRobot.close()`` stops the control thread; the motors then hit
    their 400 ms timeout and drop to damping, which does NOT hold the arm up.
    So closing the connection makes the arm fall from wherever it is, and every
    exit path -- normal, Ctrl-C, or error -- goes through this gate first.

    Blocking here is the safe state: the control thread keeps running and the
    arm keeps holding itself for as long as we wait.

    Args:
        robot: The robot to release.
        sim: True in simulation, where there is nothing to fall.
    """
    robot.enter_gravity_comp_idle()
    if not sim:
        print()
        warn("The arm is holding itself with gravity compensation RIGHT NOW.")
        warn("Disconnecting stops that: the motors time out after 400 ms and go")
        warn("limp, and the arm WILL fall from wherever it is standing.")
        print("  Move it to a resting position or take its weight before confirming.")
        while True:
            try:
                answer = input("  \033[1mArm supported and safe to go limp? type 'yes'\033[0m ").strip().lower()
            except EOFError:
                warn("no terminal to confirm on -- holding for 15 s, support the arm now")
                time.sleep(15)
                break
            except KeyboardInterrupt:
                print("\n  still holding -- the arm stays up until you type 'yes'")
                continue
            if answer == "yes":
                break
            print("  still holding gravity comp")
    _shutdown(robot)


def _shutdown(robot: object) -> None:
    """
    Stop the control loop, disable the motors, then close the bus -- in that order.

    ``DMChainCanInterface.close()`` sets ``running = False`` and closes the CAN
    bus in the same breath, without joining its control thread. That thread is
    typically mid-``_set_commands``, so the bus vanishes under an in-flight
    transaction: ``set_control`` burns its 15 retries and the thread dies with a
    traceback. Nothing ever calls ``motor_off`` either, so the motors are left
    enabled and uncommanded until their 400 ms timeout drops them to damping --
    which is the state the next run's ``_motor_on`` then has to recover from.

    So we do it properly here: ask the loop to stop, give it time to finish the
    frame it is on, disable each motor while the bus is still open, and only
    then close.

    Args:
        robot: The robot to shut down.
    """
    chain = getattr(robot, "motor_chain", None)
    if chain is not None:
        try:
            # Ask the control loop to stop and let it finish its current frame
            # before anything touches the bus.
            chain.running = False
            time.sleep(0.2)
            for motor_id, _ in chain.motor_list:
                chain.motor_interface.motor_off(motor_id)
        except Exception as error:  # noqa: BLE001 - fall through to close regardless
            warn(f"could not disable motors cleanly: {error}")
    try:
        robot.close()
    except Exception as error:  # noqa: BLE001 - shutdown must not mask the original failure
        warn(f"error while closing the connection: {error}")


def _read(robot: object) -> JointVector:
    """Read the current pose as a storable command vector."""
    # get_joint_pos() returns a live reference, not a copy.
    vector = JointVector.from_array(robot.get_joint_pos().copy())
    if vector.gripper is None:
        return vector
    # A gripper resting on its calibrated stop reads a hair outside [0, 1]
    # (-1e-17 at fully closed), which validate_position rejects. The command
    # space IS [0, 1], so the excursion is measurement noise, not a real target.
    return dataclasses.replace(vector, gripper=min(1.0, max(0.0, vector.gripper)))


def _format(vector: JointVector) -> str:
    joints = "  ".join(f"{value:+.4f}" for value in vector.joints)
    return joints if vector.gripper is None else f"{joints}   grip {vector.gripper:.3f}"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--channel", help="CAN interface. Omit to run in simulation.")
    parser.add_argument("--arm", default="yam", choices=ArmType.available_arms())
    parser.add_argument("--gripper", default="linear_4310", choices=GripperType.available_grippers())
    parser.add_argument("--store", type=pathlib.Path, default=pathlib.Path("positions.json"))
    parser.add_argument("--max-joint-velocity", type=float, default=0.35, help="rad/s for the replay step")
    parser.add_argument(
        "--gripper-velocity",
        type=float,
        help=(
            "Jaw speed cap for the replay step, normalized units/s (1.0 is the full 96 mm stroke). "
            "Omit and a grip-only step takes 0.1 s, snapping the jaws shut."
        ),
    )
    args = parser.parse_args()

    sim = args.channel is None
    channel = args.channel or "can0"
    arm_type = ArmType.from_string_name(args.arm)
    gripper_type = GripperType.from_string_name(args.gripper)
    with_gripper = gripper_type is not GripperType.NO_GRIPPER

    print("\033[1mYAM taught-position setup\033[0m")
    print(f"  mode: {'SIMULATION' if sim else 'HARDWARE on ' + channel}   store: {args.store}")

    step(1, "CAN adapter")
    if sim:
        ok("skipped (simulation)")
    elif not check_adapter(channel):
        return 1

    step(2, "Motors")
    if sim:
        ok("skipped (simulation)")
    elif not check_motors(channel, 7 if with_gripper else 6):
        fail("fix the bus before teaching -- gravity comp reads joint state continuously")
        return 1

    step(3, "Connect")
    if not sim:
        if with_gripper:
            warn("the gripper will drive closed then open to calibrate its stroke")
        warn("the arm will go compliant and may settle slightly")
        if not confirm("Hands clear and arm free to move?"):
            print("  aborted")
            return 1
    robot = connect(
        channel=channel,
        arm_type=arm_type,
        gripper_type=gripper_type,
        zero_gravity_mode=True,
        sim=sim,
    )
    if sim:
        robot = SimRobotAdapter(robot, arm_type, gripper_type)
    ok("connected; arm is compliant")

    exit_code = 0
    try:
        store = TaughtPositionStore(args.store)
        if store.list_names():
            ok(f"existing positions: {', '.join(store.list_names())}")

        step(4, "Teach positions")
        captured = teach(robot, store)
        if not captured:
            warn("nothing captured")
            return 0

        step(5, "Validate")
        validator = LimitValidator.from_robot(robot, args.max_joint_velocity)
        collisions = CollisionChecker.from_robot(robot)
        if collisions is None:
            warn("self-collision checking unavailable (no GL?); positions not collision-checked")
        problems = 0
        for name in captured:
            vector = store.get(name)
            try:
                validator.validate_position(vector)
            except YamError as error:
                fail(f"{name}: {error}")
                problems += 1
                continue
            if collisions is not None and collisions.would_collide(vector):
                fail(f"{name}: self-collision")
                problems += 1
            else:
                ok(name)
        if problems:
            fail(f"{problems} position(s) unsafe to replay; they are saved but fix them before use")
            return 1

        suffix = "" if sim else f" --channel {channel} --allow-motion"
        print(f"\n  Saved {len(captured)} position(s) to {args.store}")
        print(f"  Replay: uv run python scripts/yam_play.py {' '.join(captured)}{suffix}")

        if confirm(f"\n  Replay now{'' if sim else ' ON THE REAL ARM'}?"):
            start = _read(robot)
            limits = MotionLimits(
                max_joint_velocity=args.max_joint_velocity, max_gripper_velocity=args.gripper_velocity
            )
            waypoints = [store.get(name) for name in captured]
            if execute_path(robot, start, waypoints, limits, threading.Event()):
                ok("replay complete")
            else:
                warn("replay stopped early")
    except KeyboardInterrupt:
        print("\n  interrupted")
        exit_code = 1
    finally:
        release(robot, sim)
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
