"""WaypointMotionController: the client sends the points, the connector stores nothing."""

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


class TestTeachRoundTrip:
    """Read a pose, keep it client-side, send it back -- no connector state."""

    async def test_read_current_waypoint_matches_the_arm(self, waypoints, proxy):
        await waypoints.execute_waypoints([_point((0.2, 0.1, 0.0, 0.0, 0.0, 0.0))], status=FakeStatus())
        read = await waypoints.read_current_waypoint()
        state = await proxy.get_state()
        assert read.joint1 == pytest.approx(state.joints[0], abs=1e-6)
        assert read.gripper == pytest.approx(state.gripper, abs=1e-6)

    async def test_round_trip_returns_the_arm_to_the_read_pose(self, waypoints, proxy):
        """The whole teach workflow, with the pose living only in this test."""
        await waypoints.execute_waypoints([_point((0.25, 0.15, 0.0, 0.0, 0.0, 0.0))], status=FakeStatus())
        remembered = await waypoints.read_current_waypoint()  # client keeps this

        await waypoints.execute_waypoints([_point((-0.2, 0.3, 0.0, 0.0, 0.0, 0.0))], status=FakeStatus())
        await waypoints.execute_waypoints([remembered], status=FakeStatus())

        final = await proxy.get_state()
        assert final.joints[0] == pytest.approx(remembered.joint1, abs=0.05)
        assert final.joints[1] == pytest.approx(remembered.joint2, abs=0.05)
