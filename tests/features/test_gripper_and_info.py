"""GripperController and RobotInformation behaviour against the simulator."""

import pytest

from unitelabs.i2rt_yam import io

from .conftest import FakeStatus


class TestGripperTravel:
    async def test_open_then_close_moves_the_gripper(self, gripper, proxy):
        await gripper.open(status=FakeStatus())
        opened = (await proxy.get_state()).gripper
        await gripper.close(status=FakeStatus())
        closed = (await proxy.get_state()).gripper
        assert opened > closed

    async def test_set_position_reaches_the_requested_opening(self, gripper, proxy):
        await gripper.set_gripper_position(0.5, status=FakeStatus())
        assert (await proxy.get_state()).gripper == pytest.approx(0.5, abs=0.2)

    async def test_gripper_move_holds_the_arm_in_place(self, gripper, motion, proxy):
        """Gripper commands carry the current arm joints; the arm must not drift."""
        await motion.move_to_joint_positions([0.2, 0.1, 0.0, 0.0, 0.0, 0.0], 1.0, status=FakeStatus())
        before = await proxy.get_state()
        await gripper.open(status=FakeStatus())
        after = await proxy.get_state()
        for index, (first, last) in enumerate(zip(before.joints, after.joints, strict=True)):
            assert abs(first - last) < 0.03, f"Joint {index + 1} moved during a gripper command."

    async def test_reports_progress(self, gripper):
        status = FakeStatus()
        await gripper.open(status=status)
        assert status.progress and status.progress[-1] == pytest.approx(1.0)


class TestGripperProperties:
    async def test_limits_are_reported(self, gripper):
        limits = await gripper.gripper_limits()
        assert limits is not None

    async def test_type_is_reported(self, gripper):
        assert await gripper.gripper_type() == "linear_4310"


class TestRobotInformation:
    async def test_identity_properties(self, info):
        assert await info.arm_type() == "yam"
        assert await info.gripper_type() == "linear_4310"
        assert await info.degrees_of_freedom() == 7
        assert await info.is_simulating() is True

    async def test_constructor_supplied_values_are_reported(self, info):
        """These cannot come from the robot, so the connector must pass them in."""
        assert await info.can_channel() == "can-test"
        assert await info.connector_version() == "9.9.9"

    async def test_joint_limits_are_structured_not_nested_lists(self, info):
        """SiLA forbids a list of lists; the feature must expose a structured type."""
        limits = await info.joint_limits()
        assert len(limits) == io.N_ARM_JOINTS
        first = limits[0]
        assert hasattr(first, "lower") and hasattr(first, "upper")
        assert first.lower < first.upper

    async def test_reported_limits_are_the_raw_model_limits(self, info):
        """i2rt widens its runtime limits by 0.15 rad; clients must see the real ones."""
        limits = await info.joint_limits()
        assert limits[1].lower == pytest.approx(0.0, abs=1e-6), (
            "Joint 2 lower bound should be the XML value, not -0.15."
        )
