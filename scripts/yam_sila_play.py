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
"""

from __future__ import annotations

import argparse
import asyncio
import json
import pathlib
import sys

from sila.client import Client, ClientConfig

FEATURE = "ca.accelerationconsortium/robots/WaypointMotionController/v1"
ARM_JOINTS = 6


def load_points(store: pathlib.Path, paths: pathlib.Path, names: list[str], path_name: str | None) -> list[dict]:
    """
    Resolve step names to waypoint payloads, client-side.

    Args:
        store: The taught-positions file.
        paths: The named-paths file.
        names: Explicit position names, when no path is given.
        path_name: A named path whose steps to play instead.

    Returns:
        One dict per waypoint, keyed as the SiLA ``Waypoint`` structure.

    Raises:
        SystemExit: If a file is missing or a name is not taught.
    """
    try:
        positions = json.loads(store.read_text(encoding="utf-8"))["positions"]
    except (OSError, KeyError, ValueError) as error:
        sys.exit(f"error: cannot read positions from {store}: {error}")

    if path_name:
        try:
            names = [str(step) for step in json.loads(paths.read_text(encoding="utf-8"))["paths"][path_name]["steps"]]
        except (OSError, KeyError, ValueError) as error:
            sys.exit(f"error: cannot read path {path_name!r} from {paths}: {error}")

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
    return points


async def play(host: str, port: int, points: list[dict], names: list[str]) -> int:
    """
    Send the points to the connector and follow the command to completion.

    Args:
        host: Connector hostname.
        port: Connector gRPC port.
        points: Waypoint payloads.
        names: Step names, for the progress line only.

    Returns:
        Process exit status.
    """
    client = Client(ClientConfig(hostname=host, port=port))
    await client.open()
    try:
        await client.wait_for_ready()
        print(f"connected to {await client.get_server_name()} at {host}:{port}")

        implemented = [str(identifier) for identifier in await client.get_implemented_features()]
        if FEATURE not in implemented:
            print(f"error: {FEATURE} not implemented by this server", file=sys.stderr)
            print("       implemented:\n         " + "\n         ".join(implemented), file=sys.stderr)
            return 1

        feature = await client.get_feature(FEATURE)
        command = feature.commands["ExecuteWaypoints"]

        print(f"sending {len(points)} waypoints: {' -> '.join(names)}")
        execution = await command.execute(waypoints=points)
        async for update in execution.subscribe_status():
            progress = getattr(update, "progress", None)
            if progress is not None:
                print(f"\r  {progress * 100:5.1f}%", end="", flush=True)
        print()
        await execution.get_responses()
    except Exception as error:  # noqa: BLE001 - a CLI reports rather than tracebacks
        print(f"\nerror: {type(error).__name__}: {error}", file=sys.stderr)
        return 1
    finally:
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
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=50051)
    parser.add_argument("--dry-run", action="store_true", help="Resolve and print the points; command nothing.")
    args = parser.parse_args()

    if bool(args.names) == bool(args.path):
        parser.error("give either position names or --path, not both")

    points = load_points(args.store, args.paths, args.names, args.path)
    names = args.names or [str(step) for step in json.loads(args.paths.read_text())["paths"][args.path]["steps"]]

    if args.dry_run:
        print(f"{len(points)} waypoints resolved (nothing sent):")
        for name, point in zip(names, points, strict=True):
            joints = " ".join(f"{point[f'Joint{i + 1}']:+.3f}" for i in range(ARM_JOINTS))
            print(f"  {name:28} {joints}  grip {point['Gripper']:.3f}")
        return 0

    return asyncio.run(play(args.host, args.port, points, names))


if __name__ == "__main__":
    raise SystemExit(main())
