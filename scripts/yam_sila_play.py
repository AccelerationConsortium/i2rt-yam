"""
Play a taught waypoint flow through the SiLA connector, over gRPC.

The client owns the poses. This reads ``positions.json`` and ``paths.json``
here, resolves a path's step names to joint values, and sends the resulting
points to the connector's ``ExecuteWaypoints`` command. The connector stores
nothing -- it receives points and moves the arm.

Start the connector first, in another terminal::

    uv run python -m unitelabs.i2rt_yam                          # simulator
    YAM_USE_SIMULATOR=false uv run python -m unitelabs.i2rt_yam  # real arm

Then::

    uv run python scripts/yam_sila_play.py --path ot2_to_flex
    uv run python scripts/yam_sila_play.py approach_ot2 safe_pass_ot2 home
    uv run python scripts/yam_sila_play.py --path ot2_to_flex --dry-run

``--dry-run`` resolves and prints the points without commanding anything.

Ctrl-C sends ``Halt``: the move stops and the arm holds its pose AND its grip,
so a carried plate is not dropped. The arm stays powered afterwards -- support
it before relaxing it.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import pathlib
import sys
import traceback
import typing

from sila_toolkit import SilaConnectionError, connect_sila

WAYPOINT_FEATURE = "ca.accelerationconsortium/robots/WaypointMotionController/v1"
ARM_FEATURE = "ca.accelerationconsortium/robots/ArmMotionController/v1"

ARM_JOINTS = 6

TIMEOUT_S = 15.0
"""Cap on the whole connect. A bench script must fail loudly, never hang."""

CONNECT_RETRIES = 3
"""Connect attempts before giving up."""

CONNECT_BACKOFF_S = 2.0
"""Base backoff between connect attempts; connect_sila scales it per attempt."""

SERVER_NAME = "I2RT YAM"
"""Name the connector announces itself under; see I2rtYamConfig."""

DISCOVERY_TIMEOUT_S = 10.0
"""How long to look for the connector on the network before giving up."""

GRIP_STEPS = 8
"""
Waypoints a grip-only transition is split into.

The connector times each segment from the largest ARM joint delta. The gripper
is not one of those six, so a waypoint that only changes the grip has no delta
and falls to ``MotionLimits.min_duration_s`` -- 0.1 s, however low the velocity
limit. The jaws snap, and closing that fast onto a plate risks damaging it.

The connector executes the points it is given, so the client fixes this by
sending more of them: N waypoints at identical joints with the grip stepped
across them take N x 0.1 s. Eight puts a close near 0.8 s, comfortably beyond
the 0.1 s window ``GripperForceLimiter`` averages torque over.
"""


def resolve(
    store: pathlib.Path, paths: pathlib.Path, names: list[str], path: str | None
) -> tuple[list[dict], list[str]]:
    """
    Resolve step names to waypoint payloads, client-side.

    Args:
        store: The taught-positions file.
        paths: The named-paths file.
        names: Explicit position names, when no path is given.
        path: A named path whose steps to play instead.

    Returns:
        ``(points, names)`` -- one payload per waypoint, and the matching names.

    Raises:
        SystemExit: If a file is missing or a name is not taught.
    """
    try:
        positions = json.loads(store.read_text(encoding="utf-8"))["positions"]
    except (OSError, KeyError, ValueError) as error:
        sys.exit(f"error: cannot read positions from {store}: {error}")

    if path:
        try:
            names = [str(step) for step in json.loads(paths.read_text(encoding="utf-8"))["paths"][path]["steps"]]
        except (OSError, KeyError, ValueError) as error:
            sys.exit(f"error: cannot read path {path!r} from {paths}: {error}")

    missing = [name for name in names if name not in positions]
    if missing:
        sys.exit(f"error: not taught: {', '.join(missing)}")

    points = []
    for name in names:
        entry = positions[name]
        joints = entry["joints"]
        if len(joints) != ARM_JOINTS:
            sys.exit(f"error: {name} has {len(joints)} joints, expected {ARM_JOINTS}")
        point = {f"Joint{index + 1}": float(value) for index, value in enumerate(joints)}
        point["Gripper"] = float(entry.get("gripper", 0.0))
        points.append(point)
    return points, names


def ramp_grips(points: list[dict], names: list[str], steps: int) -> tuple[list[dict], list[str]]:
    """
    Split every grip-only transition into ``steps`` waypoints.

    A transition qualifies when the six arm joints are bit-identical across a
    pair and only the grip differs -- the shape of a taught pose paired with a
    jaws-open twin of itself. Splitting one is safe precisely because the arm
    does not move through it: the added points are the same configuration, so
    no new path is invented, only a finer ramp along one already commanded.

    Args:
        points: Waypoint payloads, in order.
        names: The matching step names.
        steps: Waypoints per qualifying transition; under two is a no-op.

    Returns:
        ``(points, names)`` with those transitions expanded.
    """
    if steps < 2 or not points:
        return points, names
    out_points, out_names = [points[0]], [names[0]]
    for index in range(1, len(points)):
        previous, current, name = points[index - 1], points[index], names[index]
        still = all(previous[f"Joint{j + 1}"] == current[f"Joint{j + 1}"] for j in range(ARM_JOINTS))
        start, end = previous["Gripper"], current["Gripper"]
        if not still or start == end:
            out_points.append(current)
            out_names.append(name)
            continue
        for step in range(1, steps + 1):
            out_points.append({**current, "Gripper": start + (end - start) * step / steps})
            out_names.append(name if step == steps else f"{name}~{step}")
    return out_points, out_names


async def locate(name: str, timeout_s: float) -> tuple[str, int, bool]:
    """
    Find the connector on the network by its advertised SiLA server name.

    The CDK binds an ephemeral port -- the OS picks it, and it changes on every
    restart -- so a hardcoded port is wrong the moment the connector bounces.
    Discovery reads the address AND the tls flag straight off the server's
    zeroconf announcement, which is authoritative in a way a CLI flag is not.

    The discovered client is closed again: it exists only to carry the config,
    and the real connection is made by ``connect_sila`` so this keeps its
    retries and error classification.

    Args:
        name: The advertised server name to look for.
        timeout_s: How long to wait before giving up.

    Returns:
        ``(hostname, port, tls)`` as announced by the server.

    Raises:
        SystemExit: If no server with that name answered in time.
    """
    from sila.client import Client

    print(f"discovering {name!r} on the network ...", flush=True)
    try:
        client = await Client.discover(name=name, timeout=timeout_s * 1000)
    except (TimeoutError, asyncio.TimeoutError):
        sys.exit(
            f"error: no SiLA server named {name!r} found in {timeout_s:.0f}s.\n"
            "       Is the connector running? Pass --host/--port to skip discovery."
        )
    config = client.config
    with contextlib.suppress(Exception):
        await client.close()
    print(f"found {name!r} at {config.hostname}:{config.port} (tls={config.tls})", flush=True)
    return config.hostname, int(config.port), bool(config.tls)


async def halt(arm_feature: typing.Any) -> None:
    """
    Stop the running move and hold pose and grip.

    ``Halt`` preempts the move and holds both, so a carried plate stays in the
    jaws. ``Relax`` is the alternative, but gravity-comp idle zeroes every gain
    including the gripper's, dropping whatever is held -- wrong mid-carry.

    Best-effort: this runs on the interrupt path and must not mask the
    interrupt, so failures are reported and swallowed.

    Args:
        arm_feature: The already-loaded ArmMotionController feature.
    """
    try:
        await arm_feature.commands["Halt"].execute()
        print("halted; arm holds its pose and whatever it is gripping")
        print("it stays powered -- support the arm before relaxing it")
    except Exception:  # noqa: BLE001 - never mask the interrupt
        print("could not halt the arm; stop the connector:", file=sys.stderr)
        traceback.print_exc()


async def play(args: argparse.Namespace, points: list[dict], names: list[str]) -> int:
    """
    Locate the connector, send the points, and follow it to completion.

    Args:
        args: Parsed arguments; supplies host/port/tls or asks for discovery.
        points: Waypoint payloads.
        names: Step names, for the progress line only.

    Returns:
        Process exit status.
    """
    if args.port is None:
        host, port, tls = await locate(args.server_name, DISCOVERY_TIMEOUT_S)
    else:
        host, port, tls = args.host, args.port, args.tls
    # connect_sila owns the whole connect dance: fresh client, open(), FDL load
    # per feature, one timeout across all of it, retry with backoff, and a
    # classified SilaConnectionError instead of a hang. Notably it defaults
    # tls=False -- the CDK binds an insecure port unless given certificates, and
    # a TLS handshake against a plaintext server hangs rather than failing.
    print(f"connecting to {host}:{port} (tls={tls}) ...", flush=True)
    try:
        result = await connect_sila(
            host,
            port,
            feature_fqis=[WAYPOINT_FEATURE, ARM_FEATURE],
            tls=tls,
            timeout_ms=TIMEOUT_S * 1000,
            max_retries=CONNECT_RETRIES,
            backoff_s=CONNECT_BACKOFF_S,
        )
    except SilaConnectionError as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    client, feature = result.client, result.features[WAYPOINT_FEATURE]
    print("connected", flush=True)
    try:
        print(f"sending {len(points)} waypoints: {' -> '.join(names)}", flush=True)
        # One positional dict keyed by SiLA identifiers (PascalCase), NOT kwargs:
        # the generic client has no access to the server's Python signatures, so
        # `execute(waypoints=...)` is rejected outright.
        execution = await feature.commands["ExecuteWaypoints"].execute({"Waypoints": points})

        # subscribe_status() is a coroutine returning the stream, so it is
        # awaited first and iterated second. Deliberately untimed after that:
        # the arm legitimately takes minutes.
        status_stream = await execution.subscribe_status()
        async for update in status_stream:
            # progress is a sila Real (wrapper with .value) carrying a 0-1
            # fraction: the connector forwards execute_path's fraction straight
            # through (features/waypoint_motion.py), despite the SiLA docstring
            # calling the field a percentage. The `%` format renders a fraction
            # as a percentage, so nothing is scaled by hand here.
            if update.progress is not None:
                print(f"\r  {update.progress.value:6.1%}", end="", flush=True)
        print()
        await execution.get_responses()
    except (KeyboardInterrupt, asyncio.CancelledError):
        # Dropping the connection does NOT stop the arm: the move runs on a
        # daemon thread in the connector that stops only when something sets
        # its stop event.
        print("\ninterrupted -- halting", flush=True)
        await halt(result.features[ARM_FEATURE])
        return 1
    except Exception:  # noqa: BLE001 - the traceback IS the diagnostic
        print("\nerror talking to the connector:", file=sys.stderr)
        traceback.print_exc()
        return 1
    finally:
        with contextlib.suppress(Exception):
            await client.close()

    print("done")
    return 0


def main() -> int:
    """
    Parse arguments and play the flow.

    Returns:
        Process exit status.
    """
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="*", help="Taught position names, in order. Omit when using --path.")
    parser.add_argument("--path", help="Named path from the paths file, played in its stored order.")
    parser.add_argument("--store", type=pathlib.Path, default=pathlib.Path("positions.json"))
    parser.add_argument("--paths", type=pathlib.Path, default=pathlib.Path("paths.json"))
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Connector hostname. Only used with --port; discovery supplies it otherwise.",
    )
    parser.add_argument(
        "--port",
        type=int,
        help="Connector port. Omit to find the connector by name over zeroconf, "
        "which is the norm: the CDK binds an ephemeral port that changes on every restart.",
    )
    parser.add_argument(
        "--server-name",
        default=SERVER_NAME,
        help=f"SiLA server name to discover (default: {SERVER_NAME!r}).",
    )
    parser.add_argument("--dry-run", action="store_true", help="Resolve and print the points; command nothing.")
    parser.add_argument(
        "--tls",
        action="store_true",
        help="Connect with TLS. Off by default: the CDK binds an insecure port unless given certificates.",
    )
    parser.add_argument(
        "--grip-steps",
        type=int,
        default=GRIP_STEPS,
        help=f"Waypoints per grip-only transition, so the jaws ramp (default: {GRIP_STEPS}). 1 sends them unsplit.",
    )
    args = parser.parse_args()

    if bool(args.names) == bool(args.path):
        parser.error("give either position names or --path, not both")

    points, names = resolve(args.store, args.paths, args.names, args.path)
    points, names = ramp_grips(points, names, args.grip_steps)

    if args.dry_run:
        print(f"{len(points)} waypoints resolved (nothing sent):")
        for name, point in zip(names, points, strict=True):
            joints = " ".join(f"{point[f'Joint{i + 1}']:+.3f}" for i in range(ARM_JOINTS))
            print(f"  {name:28} {joints}  grip {point['Gripper']:.3f}")
        return 0

    return asyncio.run(play(args, points, names))


if __name__ == "__main__":
    raise SystemExit(main())
