"""Tier 5d: emergency stop and recovery. Requires ``--robot --torque-release``.

**THE ARM WILL FALL.** ``EmergencyStop`` zeroes the control gains, so the arm
sags under gravity from wherever it is. Before running this, cradle the arm or
lower it to a rest position where a drop is harmless, and keep clear.

This tier exists because the failure it guards against is silent: i2rt's
``zero_torque_mode`` zeroes ``_kp``/``_kd`` persistently, so without ``Recover``
every later command appears to succeed and does nothing at all.
"""

import pytest

from unitelabs.i2rt_yam import io

from .conftest import BOUNDED_DELTA_RAD, assert_near

pytestmark = pytest.mark.torque_release


class TestReleaseAndRecover:
    async def test_full_cycle(self, arm, start_pose, record_property):
        """Release, confirm motion is refused, recover, confirm motion works again."""
        await arm.emergency_stop()
        assert arm.machine_state() is io.MachineState.TORQUE_RELEASED

        sagged = await arm.get_state()
        drop = max(abs(a - b) for a, b in zip(sagged.joints, start_pose.joints, strict=True))
        record_property("sag_after_torque_release_rad", drop)

        target = io.JointVector(
            joints=(sagged.joints[0] + BOUNDED_DELTA_RAD, *sagged.joints[1:]),
            gripper=sagged.gripper,
        )
        with pytest.raises(io.TorqueReleasedError):
            await arm.run_move(target, 3.0, None)

        before_recover = await arm.get_state()
        await arm.recover()
        assert arm.machine_state() is not io.MachineState.TORQUE_RELEASED

        recovered_target = io.JointVector(
            joints=(before_recover.joints[0] + BOUNDED_DELTA_RAD / 2, *before_recover.joints[1:]),
            gripper=before_recover.gripper,
        )
        await arm.run_move(recovered_target, 3.0, None)
        assert_near(await arm.get_state(), recovered_target, 0.05)

    async def test_refusal_is_loud_not_silent(self, arm):
        """The whole point: a released arm must raise, never quietly no-op."""
        await arm.emergency_stop()
        try:
            state = await arm.get_state()
            with pytest.raises(io.TorqueReleasedError):
                await arm.command(state)
        finally:
            await arm.recover()
