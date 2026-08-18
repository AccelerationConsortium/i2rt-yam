"""Tier 5b: bounded motion on a physical arm. Requires ``--robot --allow-motion``.

Every test here commands a small delta from a *verified* start pose and returns
to it. The bound is meaningless without the verification: a bounded move from
an unknown pose is an unbounded move.
"""

import asyncio

import pytest

from unitelabs.i2rt_yam import io

from .conftest import BOUNDED_DELTA_RAD, assert_near

pytestmark = pytest.mark.motion

_ARRIVAL_TOLERANCE_RAD = 0.05


class TestBoundedMove:
    async def test_moves_and_returns(self, arm, start_pose, record_property):
        """The core hardware claim: commanded joint positions are actually reached."""
        target = io.JointVector(
            joints=(start_pose.joints[0] + BOUNDED_DELTA_RAD, *start_pose.joints[1:]),
            gripper=start_pose.gripper,
        )
        await arm.run_move(target, 3.0, None)
        reached = await arm.get_state()
        error = abs(reached.joints[0] - target.joints[0])
        record_property("joint1_tracking_error_rad", error)

        await arm.run_move(start_pose, 3.0, None)
        assert_near(await arm.get_state(), start_pose, _ARRIVAL_TOLERANCE_RAD)
        assert error < _ARRIVAL_TOLERANCE_RAD, f"Joint 1 settled {error:.4f} rad from target."

    async def test_progress_is_monotonic_and_completes(self, arm, start_pose):
        progress: list[float] = []
        target = io.JointVector(
            joints=(start_pose.joints[0] + BOUNDED_DELTA_RAD / 2, *start_pose.joints[1:]),
            gripper=start_pose.gripper,
        )
        await arm.run_move(target, 3.0, progress.append)
        await arm.run_move(start_pose, 3.0, None)
        assert progress == sorted(progress)
        assert progress[-1] == pytest.approx(1.0)

    async def test_state_streams_during_a_move(self, arm, start_pose):
        """Observable properties must keep updating while the arm is moving."""
        target = io.JointVector(
            joints=(start_pose.joints[0] + BOUNDED_DELTA_RAD, *start_pose.joints[1:]),
            gripper=start_pose.gripper,
        )
        task = asyncio.create_task(arm.run_move(target, 6.0, None))
        await asyncio.sleep(1.0)
        samples = []
        for _ in range(5):
            samples.append((await arm.get_state()).joints[0])
            await asyncio.sleep(0.1)
        await task
        await arm.run_move(start_pose, 3.0, None)
        assert len({round(sample, 3) for sample in samples}) > 1, "Joint 1 never changed mid-move."


class TestHaltStopsTheArm:
    async def test_halt_stops_motion_and_holds(self, arm, start_pose, record_property):
        """The safety-critical claim: Halt stops the arm and it STAYS stopped.

        Under PD control, ceasing to issue setpoints is not the same as
        stopping -- the last commanded position stays latched and the arm keeps
        driving toward it. This measures how far the arm travels after Halt
        returns, which is the number that matters on a bench.
        """
        target = io.JointVector(
            joints=(start_pose.joints[0] + BOUNDED_DELTA_RAD, *start_pose.joints[1:]),
            gripper=start_pose.gripper,
        )
        task = asyncio.create_task(arm.run_move(target, 8.0, None))
        await asyncio.sleep(2.0)

        await arm.halt()
        at_halt = (await arm.get_state()).joints[0]
        await asyncio.sleep(1.5)
        after_halt = (await arm.get_state()).joints[0]
        coast = abs(after_halt - at_halt)
        record_property("post_halt_coast_rad", coast)

        with pytest.raises((asyncio.CancelledError, io.YamError)):
            await task
        await arm.run_move(start_pose, 3.0, None)
        assert coast < 0.02, f"Arm travelled {coast:.4f} rad in the 1.5 s after Halt returned."


class TestGatesRejectBeforeMoving:
    async def test_out_of_limit_target_is_refused_without_motion(self, arm, start_pose):
        identity = await arm.get_identity()
        beyond = identity.joint_limits[0][1] + 0.5
        with pytest.raises(io.JointLimitError):
            await arm.run_move(
                io.JointVector(joints=(beyond, *start_pose.joints[1:]), gripper=start_pose.gripper), 3.0, None
            )
        assert_near(await arm.get_state(), start_pose, 0.01)

    async def test_too_fast_move_is_refused_without_motion(self, arm, start_pose):
        target = io.JointVector(
            joints=(start_pose.joints[0] + BOUNDED_DELTA_RAD, *start_pose.joints[1:]),
            gripper=start_pose.gripper,
        )
        with pytest.raises(io.VelocityLimitError):
            await arm.run_move(target, 0.01, None)
        assert_near(await arm.get_state(), start_pose, 0.01)


class TestRelax:
    async def test_relax_leaves_the_arm_compliant(self, arm, start_pose):
        """Hand-guiding depends on this; it is also the teach workflow's precondition."""
        await arm.relax()
        assert arm.machine_state() is io.MachineState.RELAXED
        assert_near(await arm.get_state(), start_pose, 0.15)
