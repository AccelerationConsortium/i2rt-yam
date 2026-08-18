"""WaypointMotionController: the client sends the points, the connector stores nothing."""

import json
import pathlib

import pytest

from unitelabs.i2rt_yam import features, io
from unitelabs.i2rt_yam.features.waypoint_motion import Waypoint

from .conftest import FakeStatus


@pytest.fixture
def waypoints(proxy):
    return features.WaypointMotionController(proxy)


def _point(joints, gripper=0.0) -> Waypoint:
    return Waypoint(*joints, gripper=gripper)


class TestExecuteWaypoints:
    async def test_visits_every_waypoint_in_order(self, waypoints, proxy):
        sequence = [
            _point((0.2, 0.1, 0.0, 0.0, 0.0, 0.0)),
            _point((0.3, 0.2, 0.0, 0.0, 0.0, 0.0)),
            _point((0.1, 0.1, 0.0, 0.0, 0.0, 0.0)),
        ]
        await waypoints.execute_waypoints(sequence, status=FakeStatus())
        final = await proxy.get_state()
        assert final.joints[0] == pytest.approx(0.1, abs=0.05)
        assert final.joints[1] == pytest.approx(0.1, abs=0.05)

    async def test_progress_is_monotonic_and_bounded(self, waypoints):
        status = FakeStatus()
        await waypoints.execute_waypoints(
            [_point((0.2, 0.1, 0.0, 0.0, 0.0, 0.0)), _point((0.1, 0.1, 0.0, 0.0, 0.0, 0.0))], status=status
        )
        assert status.progress == sorted(status.progress)
        assert all(0.0 <= value <= 1.0 for value in status.progress), "progress must stay within [0, 1]"
        assert status.progress[-1] == pytest.approx(1.0)

    async def test_a_bad_waypoint_stops_the_whole_sequence_before_moving(self, waypoints, proxy):
        """The reason to validate up front: no half-executed transfers."""
        before = await proxy.get_state()
        sequence = [
            _point((0.2, 0.1, 0.0, 0.0, 0.0, 0.0)),
            _point((0.0, -0.1, 0.0, 0.0, 0.0, 0.0)),  # joint 2 below its raw model limit
        ]
        with pytest.raises(io.JointLimitError):
            await waypoints.execute_waypoints(sequence, status=FakeStatus())

        after = await proxy.get_state()
        for index, (first, last) in enumerate(zip(before.joints, after.joints, strict=True)):
            assert abs(first - last) < 0.02, f"Joint {index + 1} moved despite the sequence being rejected."

    async def test_empty_sequence_is_rejected(self, waypoints):
        with pytest.raises(io.VelocityLimitError):
            await waypoints.execute_waypoints([], status=FakeStatus())

    async def test_arm_joint_count_tells_a_client_the_shape(self, waypoints):
        assert await waypoints.arm_joint_count() == io.N_ARM_JOINTS


class TestRealTaughtWorkflow:
    """Runs the actual bench-taught workflow, submitted the way a client would."""

    @staticmethod
    def _load_workflow(name: str) -> list[Waypoint] | None:
        root = pathlib.Path(__file__).resolve().parents[2]
        positions_file, paths_file = root / "positions.json", root / "paths.json"
        if not (positions_file.is_file() and paths_file.is_file()):
            return None
        positions = json.loads(positions_file.read_text())["positions"]
        paths = json.loads(paths_file.read_text())["paths"]
        if name not in paths:
            return None
        steps = paths[name]["steps"]
        if any(step not in positions for step in steps):
            return None
        return [_point(tuple(positions[s]["joints"]), positions[s].get("gripper", 0.0)) for s in steps]

    async def test_ot2_to_flex_executes(self, waypoints, proxy):
        sequence = self._load_workflow("ot2_to_flex")
        if sequence is None:
            pytest.skip("positions.json / paths.json not present or out of sync")

        status = FakeStatus()
        await waypoints.execute_waypoints(sequence, status=status)
        assert status.progress[-1] == pytest.approx(1.0)

        final = await proxy.get_state()
        expected = sequence[-1]
        for index, value in enumerate((expected.joint1, expected.joint2, expected.joint3)):
            assert final.joints[index] == pytest.approx(value, abs=0.05)
