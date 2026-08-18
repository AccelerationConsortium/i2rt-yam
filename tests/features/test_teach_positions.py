"""TeachPositionController behaviour — the workflow a lab user reaches for first.

Hand-guide the arm in Relax, capture the pose, replay it later. The real
positions.json in this repo was produced exactly this way.
"""

import pytest

from unitelabs.i2rt_yam import io

from .conftest import FakeStatus


class TestCaptureAndReplay:
    async def test_capture_records_the_current_pose(self, teach, motion, proxy):
        await motion.move_to_joint_positions([0.2, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        await teach.capture_position("rack_a")
        assert "rack_a" in await teach.position_names()

    async def test_round_trip_returns_the_arm_to_the_taught_pose(self, teach, motion, proxy):
        await motion.move_to_joint_positions([0.2, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        await teach.capture_position("rack_a")
        await motion.move_to_joint_positions([-0.2, 0.3, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())

        await teach.move_to_named_position("rack_a", 1.0, status=FakeStatus())
        assert (await proxy.get_state()).joints[0] == pytest.approx(0.2, abs=0.05)

    async def test_capture_records_the_gripper_too(self, teach, gripper, proxy):
        """A taught pose that ignored the gripper would replay with the wrong grip."""
        await gripper.set_gripper_position(0.5, status=FakeStatus())
        await teach.capture_position("half_open")
        await gripper.close(status=FakeStatus())

        await teach.move_to_named_position("half_open", 1.0, status=FakeStatus())
        assert (await proxy.get_state()).gripper == pytest.approx(0.5, abs=0.2)

    async def test_recapture_overwrites(self, teach, motion, proxy):
        await motion.move_to_joint_positions([0.2, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        await teach.capture_position("spot")
        await motion.move_to_joint_positions([0.3, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        await teach.capture_position("spot")

        await teach.move_to_named_position("spot", 1.0, status=FakeStatus())
        assert (await proxy.get_state()).joints[0] == pytest.approx(0.3, abs=0.05)


class TestManagement:
    async def test_names_start_empty_and_sort(self, teach, motion):
        assert await teach.position_names() == []
        for name in ("charlie", "alpha", "bravo"):
            await teach.capture_position(name)
        assert await teach.position_names() == ["alpha", "bravo", "charlie"]

    async def test_delete_removes_a_position(self, teach):
        await teach.capture_position("temp")
        await teach.delete_position("temp")
        assert "temp" not in await teach.position_names()

    async def test_unknown_position_raises_on_move(self, teach):
        with pytest.raises(io.UnknownPositionError):
            await teach.move_to_named_position("nonexistent", 1.0, status=FakeStatus())

    async def test_unknown_position_raises_on_delete(self, teach):
        with pytest.raises(io.UnknownPositionError):
            await teach.delete_position("nonexistent")


class TestPersistence:
    async def test_positions_survive_a_new_controller(self, proxy, tmp_path):
        """Taught poses are the user's work; they must outlive the process."""
        from unitelabs.i2rt_yam import features

        path = tmp_path / "positions.json"
        first = features.TeachPositionController(proxy, io.TaughtPositionStore(path))
        await first.capture_position("persisted")

        second = features.TeachPositionController(proxy, io.TaughtPositionStore(path))
        assert "persisted" in await second.position_names()
