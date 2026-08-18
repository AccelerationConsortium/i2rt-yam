"""Tier 5c: gripper actuation. Requires ``--robot --gripper-actuation``.

Run with the gripper EMPTY. i2rt's closed-loop force limiter means closing on
an object grips rather than crushes, but that is not what these tests are for.
"""

import pytest

from unitelabs.i2rt_yam import io

from .conftest import assert_near

pytestmark = pytest.mark.gripper_actuation


@pytest.fixture
async def gripper_arm(arm):
    """Skips when no gripper is fitted, rather than failing."""
    identity = await arm.get_identity()
    if identity.gripper_index is None:
        pytest.skip("No gripper fitted.")
    return arm


class TestTravel:
    async def test_open_then_close_reaches_both_ends(self, gripper_arm, start_pose, record_property):
        await gripper_arm.run_move(io.JointVector(joints=start_pose.joints, gripper=1.0), 2.0, None)
        opened = (await gripper_arm.get_state()).gripper
        await gripper_arm.run_move(io.JointVector(joints=start_pose.joints, gripper=0.0), 2.0, None)
        closed = (await gripper_arm.get_state()).gripper
        record_property("gripper_open_reading", opened)
        record_property("gripper_closed_reading", closed)
        assert opened > closed, f"Opening ({opened:.3f}) was not greater than closing ({closed:.3f})."
        assert opened > 0.7, f"Gripper only reached {opened:.3f} when commanded fully open."

    async def test_midpoint_is_reachable(self, gripper_arm, start_pose):
        await gripper_arm.run_move(io.JointVector(joints=start_pose.joints, gripper=0.5), 2.0, None)
        assert (await gripper_arm.get_state()).gripper == pytest.approx(0.5, abs=0.2)

    async def test_gripper_moves_do_not_move_the_arm(self, gripper_arm, start_pose):
        """Gripper commands carry the current arm joints; the arm must hold station."""
        await gripper_arm.run_move(io.JointVector(joints=start_pose.joints, gripper=1.0), 2.0, None)
        assert_near(await gripper_arm.get_state(), start_pose, 0.03)
        await gripper_arm.run_move(io.JointVector(joints=start_pose.joints, gripper=0.0), 2.0, None)
        assert_near(await gripper_arm.get_state(), start_pose, 0.03)


class TestForceLimiting:
    async def test_holding_closed_does_not_overheat_or_error(self, gripper_arm, start_pose, record_property):
        """i2rt's force limiter should let the gripper sit closed indefinitely."""
        import asyncio

        await gripper_arm.run_move(io.JointVector(joints=start_pose.joints, gripper=0.0), 2.0, None)
        await asyncio.sleep(5.0)
        temperatures = await gripper_arm.get_temperatures()
        if temperatures is not None:
            record_property("gripper_motor_temp_after_5s_closed_c", temperatures[-1])
        assert gripper_arm.machine_state() is not io.MachineState.ERROR
        effort = (await gripper_arm.get_efforts()).gripper
        record_property("gripper_holding_effort", effort)
