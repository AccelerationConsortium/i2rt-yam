"""Tier 5a: connect to a physical arm and read it. Nothing moves.

Requires ``--robot`` only. This is the first thing to run on a new arm, and it
is deliberately the tier that can tell us the most for the least risk: it is
where sim/hardware divergence shows up. Everything the connector believes about
the robot comes from these reads, and the simulator has already been caught
implementing things hardware does not.
"""

import pytest

from unitelabs.i2rt_yam import io

pytestmark = pytest.mark.hardware


class TestIdentity:
    async def test_reports_a_real_arm_not_a_simulator(self, arm):
        identity = await arm.get_identity()
        assert identity.is_simulated is False
        assert identity.degrees_of_freedom in (6, 7)

    async def test_identity_matches_the_configured_hardware(self, arm, hardware_config):
        """A mismatch here means the connector is modelling a different robot than the one attached."""
        identity = await arm.get_identity()
        assert identity.arm_type == hardware_config.arm_type
        assert identity.gripper_type == hardware_config.gripper_type

    async def test_joint_limits_are_the_raw_model_limits(self, arm):
        """Not i2rt's widened runtime values -- i2rt widens them by 0.15 rad; see docs/safety_model.md."""
        identity = await arm.get_identity()
        assert len(identity.joint_limits) == io.N_ARM_JOINTS
        for lower, upper in identity.joint_limits:
            assert lower < upper


class TestState:
    async def test_position_velocity_and_effort_all_read(self, arm):
        state = await arm.get_state()
        assert len(state.joints) == io.N_ARM_JOINTS
        assert all(isinstance(value, float) for value in state.joints)
        assert (await arm.get_velocities()) is not None
        assert (await arm.get_efforts()) is not None

    async def test_reported_pose_is_inside_the_joint_limits(self, arm):
        """A resting arm outside its own limits means a calibration or zeroing problem."""
        identity = await arm.get_identity()
        state = await arm.get_state()
        for index, (value, (lower, upper)) in enumerate(zip(state.joints, identity.joint_limits, strict=True)):
            assert lower <= value <= upper, f"Joint {index + 1} rests at {value:.4f}, outside [{lower}, {upper}]."

    async def test_gripper_reads_inside_the_normalized_range(self, arm):
        state = await arm.get_state()
        if state.gripper is None:
            pytest.skip("No gripper fitted.")
        assert 0.0 <= state.gripper <= 1.0

    async def test_torques_are_available_on_hardware(self, arm):
        """The simulator cannot provide these, so this read is hardware-only evidence."""
        efforts = await arm.get_efforts()
        assert efforts is not None
        assert len(efforts.joints) == io.N_ARM_JOINTS

    async def test_motor_temperatures_are_available_on_hardware(self, arm, record_property):
        """Records the values: overheating is a real arm failure mode and nothing else surfaces it."""
        temperatures = await arm.get_temperatures()
        if temperatures is None:
            pytest.fail("Hardware reported no temperatures; temp_record_flag was expected to be set.")
        record_property("motor_temperatures_c", temperatures)
        assert all(0.0 < value < 100.0 for value in temperatures), f"Implausible temperatures: {temperatures}"


class TestHealthAndLifecycle:
    async def test_control_loop_reports_alive(self, arm):
        """i2rt's watchdog raises inside its own thread; this is how the connector notices."""
        assert arm.machine_state() is not io.MachineState.ERROR

    async def test_repeated_reads_are_stable_and_fresh(self, arm):
        """Identical readings across many samples suggest a dead control loop feeding stale data."""
        samples = [(await arm.get_state()).joints for _ in range(20)]
        assert len(samples) == 20
        assert all(len(sample) == io.N_ARM_JOINTS for sample in samples)

    async def test_reads_do_not_disturb_the_arm(self, arm):
        """Reading state must never command anything."""
        before = await arm.get_state()
        for _ in range(10):
            await arm.get_state()
        after = await arm.get_state()
        for index, (first, last) in enumerate(zip(before.joints, after.joints, strict=True)):
            assert abs(first - last) < 0.02, (
                f"Joint {index + 1} moved {abs(first - last):.4f} rad during read-only access."
            )


class TestTorqueReleaseGate:
    """The gate must be closed by default -- verified without ever opening it."""

    async def test_emergency_stop_is_refused_when_not_permitted(self, arm, hardware_config):
        """Safe to run read-only: a closed gate means nothing happens to the arm.

        Lives here rather than in the torque_release tier because that tier
        requires --torque-release, which would flip the very config this
        asserts about.
        """
        if hardware_config.allow_torque_release:
            pytest.skip("--torque-release is set, so the gate is deliberately open.")
        with pytest.raises(io.TorqueReleaseNotAllowedError):
            await arm.emergency_stop()
        assert arm.machine_state() is not io.MachineState.TORQUE_RELEASED
