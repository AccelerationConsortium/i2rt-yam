"""ArmMotionController behaviour against the simulator."""

import asyncio
import math

import pytest

from unitelabs.i2rt_yam import io

from .conftest import FakeStatus


class TestMoveCommands:
    async def test_move_to_joint_positions_reaches_target_and_reports_progress(self, motion, proxy):
        status = FakeStatus()
        await motion.move_to_joint_positions([0.2, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=status)
        assert status.progress == sorted(status.progress)
        assert status.progress[-1] == pytest.approx(1.0)
        assert (await proxy.get_state()).joints[0] == pytest.approx(0.2, abs=0.05)

    async def test_move_joints_relative_is_relative_to_the_current_pose(self, motion, proxy):
        await motion.move_to_joint_positions([0.2, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        await motion.move_joints_relative([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        assert (await proxy.get_state()).joints[0] == pytest.approx(0.3, abs=0.05)

    async def test_home_without_a_configured_pose_refuses(self, motion):
        """Deliberate: all-zeros is not necessarily a safe pose for a given cell.

        Homing to an assumed default would move the arm somewhere the operator
        never chose, so an unconfigured Home is an error rather than a guess.
        """
        with pytest.raises(io.UnknownPositionError):
            await motion.home(status=FakeStatus())

    async def test_home_moves_to_the_configured_pose(self, proxy):
        from unitelabs.i2rt_yam import features

        controller = features.ArmMotionController(
            proxy, home_position=(0.15, 0.1, 0.0, 0.0, 0.0, 0.0), default_move_duration_s=1.0
        )
        await controller.move_to_joint_positions([0.3, 0.2, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        await controller.home(status=FakeStatus())
        assert (await proxy.get_state()).joints[0] == pytest.approx(0.15, abs=0.05)


class TestErrorsSurfaceAsDeclared:
    """Each declared SiLA error must actually be reachable through the feature."""

    async def test_out_of_limit_target_raises_joint_limit_error(self, motion):
        with pytest.raises(io.JointLimitError):
            await motion.move_to_joint_positions([0.0, -0.1, 0.0, 0.0, 0.0, 0.0], 2.0, status=FakeStatus())

    async def test_impossible_duration_raises_velocity_limit_error(self, motion):
        with pytest.raises(io.VelocityLimitError):
            await motion.move_to_joint_positions([1.0, 1.0, 0.5, 0.0, 0.0, 0.0], 0.02, status=FakeStatus())

    @pytest.mark.parametrize("duration", [math.nan, math.inf, 0.0, -1.0])
    async def test_non_finite_duration_is_rejected(self, motion, duration):
        with pytest.raises(io.VelocityLimitError):
            await asyncio.wait_for(
                motion.move_to_joint_positions([0.1, 0.1, 0.0, 0.0, 0.0, 0.0], duration, status=FakeStatus()),
                timeout=5,
            )

    async def test_emergency_stop_is_gated_by_default(self, motion):
        with pytest.raises(io.TorqueReleaseNotAllowedError):
            await motion.emergency_stop()

    @pytest.mark.parametrize("value", [math.nan, math.inf, -1.0])
    async def test_invalid_gains_are_rejected(self, motion, value):
        with pytest.raises(io.InvalidGainsError):
            await motion.set_gains([value] * 7, [1.0] * 7)

    async def test_wrong_length_gains_are_rejected(self, motion):
        with pytest.raises(io.InvalidGainsError):
            await motion.set_gains([1.0] * 3, [1.0] * 3)


class TestStopCommands:
    async def test_halt_preempts_a_running_move(self, motion, proxy):
        task = asyncio.create_task(
            motion.move_to_joint_positions([-0.5, 0.1, 0.0, 0.0, 0.0, 0.0], 5.0, status=FakeStatus())
        )
        await asyncio.sleep(0.4)
        await motion.halt()
        await asyncio.wait_for(task, timeout=5)
        assert (await proxy.get_state()).joints[0] != pytest.approx(-0.5, abs=0.05)

    async def test_relax_reports_relaxed(self, motion, proxy):
        await motion.relax()
        assert proxy.machine_state() is io.MachineState.RELAXED

    async def test_release_refuses_motion_until_recover(self, releasable_motion, releasable_proxy):
        """The silent-failure guard: a limp arm must reject moves, not accept them."""
        await releasable_motion.emergency_stop()
        assert releasable_proxy.machine_state() is io.MachineState.TORQUE_RELEASED
        with pytest.raises(io.TorqueReleasedError):
            await releasable_motion.move_to_joint_positions([0.1] * 6, 1.0, status=FakeStatus())
        await releasable_motion.recover()
        await releasable_motion.move_to_joint_positions([0.1, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())


class TestProperties:
    async def test_joint_positions_stream_yields(self, motion):
        stream = motion.subscribe_joint_positions()
        value = await asyncio.wait_for(anext(aiter(await stream if asyncio.iscoroutine(stream) else stream)), timeout=5)
        assert len(value) == io.N_ARM_JOINTS

    async def test_is_simulating_is_true_against_the_simulator(self, motion):
        assert await motion.is_simulating() is True
