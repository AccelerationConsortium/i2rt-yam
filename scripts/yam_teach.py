"""
Teach positions through the SiLA connector, over gRPC.

The connector owns the arm; this script only talks to it. ``Relax`` puts the arm
in gravity-comp idle so it can be guided by hand, ``ReadCurrentWaypoint``
captures each pose, and ``ExecuteWaypoints`` replays them. The poses are saved
to the same ``positions.json`` that ``scripts/yam_sila_play.py`` plays.

Start the connector first, in another terminal::

    uv run python -m unitelabs.i2rt_yam                          # simulator
    YAM_USE_SIMULATOR=false uv run python -m unitelabs.i2rt_yam  # real arm

Then::

    uv run python scripts/yam_teach.py
    uv run python scripts/yam_teach.py --host 127.0.0.1 --port 50053

Leaving this script does not drop the arm: the connector keeps it in gravity
comp. Stopping the connector does -- it releases torque and the arm falls
(README "The stop commands"), so support the arm before you stop it.

Unlike the legacy ``scripts/yam_setup.py``, there is no ``hold`` for teaching
while carrying: every connector gripper command moves through ``run_move``,
which commands the arm joints too and stiffens the arm.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import pathlib
import sys
import traceback

from sila_toolkit import SilaConnectionError, connect_sila

from yam_sila_play import (
    ARM_FEATURE,
    ARM_JOINTS,
    CONNECT_BACKOFF_S,
    CONNECT_RETRIES,
    DISCOVERY_TIMEOUT_S,
    GRIP_STEPS,
    SERVER_NAME,
    TIMEOUT_S,
    WAYPOINT_FEATURE,
    halt,
    locate,
    ramp_grips,
)
from yam_store import TaughtPositionStore

from unitelabs.i2rt_yam.io import JointVector, YamError

INFO_FEATURE = "ca.accelerationconsortium/robots/RobotInformation/v1"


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


async def read_pose(features: dict) -> JointVector:
    """
    Read the arm's current configuration from the connector.

    ``ReadCurrentWaypoint`` answers with its one response under the key
    ``Response0`` (checked against the live connector), so the single value is
    taken rather than a guessed name.
    """
    result = dict(await features[WAYPOINT_FEATURE].commands["ReadCurrentWaypoint"].execute({}))
    (point,) = result.values()
    joints = tuple(float(point[f"Joint{index + 1}"]) for index in range(ARM_JOINTS))
    # A gripper on its calibrated stop reads a hair outside [0, 1], which the
    # store's validation rejects; the command space IS [0, 1].
    gripper = min(1.0, max(0.0, float(point["Gripper"])))
    return JointVector(joints=joints, gripper=gripper)


def _format(vector: JointVector) -> str:
    joints = "  ".join(f"{value:+.4f}" for value in vector.joints)
    return joints if vector.gripper is None else f"{joints}   grip {vector.gripper:.3f}"


async def teach(features: dict, store: TaughtPositionStore) -> list[str]:
    """
    Run the capture loop. Returns the names captured this session, in order.

    Ctrl-C ends the session like ``done``: the arm stays relaxed and held up by
    the connector, so leaving early cannot drop it.
    """
    print("  Move the arm by hand, then type a name and press Enter to capture it.")
    print("  Poses:   <name> capture, 'show' current pose, 'list' all, 'del <name>'")
    print("  Then:    'done' to finish\n")
    captured: list[str] = []
    while True:
        try:
            # Blocking is the point: nothing else runs on the loop while the
            # operator types, and a thread would swallow Ctrl-C.
            line = input("  capture> ").strip()  # noqa: ASYNC250
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            print("    type a name to capture, or 'done' to finish")
            continue
        if line in {"done", "quit", "exit"}:
            break
        command, _, argument = line.partition(" ")
        try:
            if command == "show":
                print(f"    {_format(await read_pose(features))}")
            elif command == "list":
                for name in store.list_names():
                    print(f"    {name:<20} {_format(store.get(name))}")
            elif command == "del":
                store.delete(argument.strip())
                if argument.strip() in captured:
                    captured.remove(argument.strip())
                print(f"    deleted {argument.strip()!r}")
            else:
                # "capture <name>" is the natural thing to type; without this the
                # pose would be stored under the literal name "capture".
                name = argument.strip() if command == "capture" else line
                if not name:
                    print("    usage: capture <name>, or just type the name")
                    continue
                vector = await read_pose(features)
                store.capture(name, vector)
                if name not in captured:
                    captured.append(name)
                print(f"    captured {name!r}: {_format(vector)}")
        except (YamError, ValueError) as error:
            fail(str(error))
    return captured


def check_limits(names: list[str], store: TaughtPositionStore, limits: list[dict]) -> int:
    """
    Check every captured pose against the joint limits the connector reports.

    These are the same limits ``ExecuteWaypoints`` enforces, so a pose that
    fails here would be refused at replay. Self-collision is checked by the
    connector itself, over the whole sequence, before a replay moves the arm.

    Returns:
        How many poses are out of limits.
    """
    problems = 0
    for name in names:
        vector = store.get(name)
        outside = [
            f"joint {index + 1} {value:+.4f} not in [{limit['Lower']:+.4f}, {limit['Upper']:+.4f}]"
            for index, (value, limit) in enumerate(zip(vector.joints, limits, strict=True))
            if not limit["Lower"] <= value <= limit["Upper"]
        ]
        if outside:
            fail(f"{name}: {'; '.join(outside)}")
            problems += 1
        else:
            ok(name)
    return problems


async def replay(features: dict, store: TaughtPositionStore, names: list[str], grip_steps: int) -> None:
    """Send the captured poses to ``ExecuteWaypoints``; Ctrl-C sends ``Halt``."""
    points = []
    for name in names:
        vector = store.get(name)
        point = {f"Joint{index + 1}": value for index, value in enumerate(vector.joints)}
        point["Gripper"] = float(vector.gripper or 0.0)
        points.append(point)
    points, labels = ramp_grips(points, names, grip_steps)
    print(f"  sending {len(points)} waypoints: {' -> '.join(labels)}", flush=True)
    try:
        execution = await features[WAYPOINT_FEATURE].commands["ExecuteWaypoints"].execute({"Waypoints": points})
        status_stream = await execution.subscribe_status()
        async for update in status_stream:
            if update.progress is not None:
                print(f"\r  {update.progress.value:6.1%}", end="", flush=True)
        print()
        await execution.get_responses()
        ok("replay complete; the arm is now powered and holding its last pose")
    except (KeyboardInterrupt, asyncio.CancelledError):
        print("\n  interrupted -- halting", flush=True)
        await halt(features[ARM_FEATURE])


async def run(args: argparse.Namespace) -> int:
    if args.port is None:
        host, port, tls = await locate(args.server_name, DISCOVERY_TIMEOUT_S)
    else:
        host, port, tls = args.host, args.port, args.tls
    print(f"connecting to {host}:{port} (tls={tls}) ...", flush=True)
    try:
        result = await connect_sila(
            host,
            port,
            feature_fqis=[WAYPOINT_FEATURE, ARM_FEATURE, INFO_FEATURE],
            tls=tls,
            timeout_ms=TIMEOUT_S * 1000,
            max_retries=CONNECT_RETRIES,
            backoff_s=CONNECT_BACKOFF_S,
        )
    except SilaConnectionError as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    client, features = result.client, result.features
    info = features[INFO_FEATURE].properties
    try:
        sim = bool(await info["IsSimulating"].read())
        arm, gripper = await info["ArmType"].read(), await info["GripperType"].read()
        print(f"\033[1mYAM teaching via the connector\033[0m   {'SIMULATION' if sim else 'REAL ARM'}")
        print(f"  arm: {arm}   gripper: {gripper}   store: {args.store}")

        store = TaughtPositionStore(args.store)
        if store.list_names():
            ok(f"existing positions: {', '.join(store.list_names())}")

        if not sim:
            warn("the arm will go compliant (gravity comp) and may settle slightly")
            warn("Relax zeroes the gripper's gains too: it lets go of anything it holds")
            if not confirm("Hands on the arm and ready to guide it?"):
                print("  aborted; nothing was sent")
                return 1
        await features[ARM_FEATURE].commands["Relax"].execute({})
        ok("arm relaxed: guide it by hand")

        captured = await teach(features, store)
        if not captured:
            warn("nothing captured")
            return 0

        print(f"\n  Saved {len(captured)} position(s) to {args.store}")
        limits = [dict(limit) for limit in await info["JointLimits"].read()]
        if check_limits(captured, store, limits):
            fail("fix the out-of-limit poses before replaying; they are saved")
            return 1
        print(f"  Replay later: uv run python scripts/yam_sila_play.py {' '.join(captured)}")

        if confirm(f"\n  Replay now{'' if sim else ' ON THE REAL ARM'}? (the arm stiffens and moves)"):
            await replay(features, store, captured, args.grip_steps)
        else:
            print("  the arm stays relaxed; the connector keeps holding it up")
    except Exception:  # noqa: BLE001 - the traceback IS the diagnostic
        print("\nerror talking to the connector:", file=sys.stderr)
        traceback.print_exc()
        return 1
    finally:
        with contextlib.suppress(Exception):
            await client.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--store", type=pathlib.Path, default=pathlib.Path("positions.json"))
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Connector hostname. Only used with --port; discovery supplies it otherwise.",
    )
    parser.add_argument(
        "--port",
        type=int,
        help="Connector port. Omit to find the connector by name over zeroconf.",
    )
    parser.add_argument(
        "--server-name",
        default=SERVER_NAME,
        help=f"SiLA server name to discover (default: {SERVER_NAME!r}).",
    )
    parser.add_argument(
        "--tls",
        action="store_true",
        help="Connect with TLS. Off by default: the CDK binds an insecure port unless given certificates.",
    )
    parser.add_argument(
        "--grip-steps",
        type=int,
        default=GRIP_STEPS,
        help=f"Waypoints per grip-only transition on replay (default: {GRIP_STEPS}).",
    )
    return asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    raise SystemExit(main())
