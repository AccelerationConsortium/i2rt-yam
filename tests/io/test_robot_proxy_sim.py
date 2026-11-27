"""Tier-3 simulator tests for the io layer, driven through RobotProxy.

These run against i2rt's real ``SimRobot`` (MuJoCo), not a mock, so they
exercise the same code path the connector uses on hardware -- minus CAN.

What they cannot catch is recorded in docs/dev/TEST_PLAN.md: the simulator implements
things hardware does not (``get_joint_state``) and copies defensively where
hardware does not, so green here is necessary and not sufficient.
"""

import asyncio
import dataclasses
import typing

import pytest

from unitelabs.i2rt_yam import io


@dataclasses.dataclass
class SimConfig:
    """Minimal config satisfying RobotProxyConfig, pointed at the simulator."""

    use_simulator: bool = True
    can_channel: str = "can0"
    can_bustype: str = ""
    arm_type: str = "yam"
    gripper_type: str = "linear_4310"
    ee_site: str = "grasp_site"
    zero_gravity_mode: bool = True
    enable_auto_recovery: bool = False
    collision_checking: bool = True
    max_joint_velocity: float = 1.0
    use_coulomb_friction: bool = False
    clip_motor_torque: float = 0.0
    home_position: typing.Any = None
    default_move_duration_s: float = 2.0
    control_dt: float = 0.005
    allow_torque_release: bool = False
    gripper_limits_override: typing.Any = None


@pytest.fixture
async def proxy():
    """A simulator-backed proxy, always closed afterwards so CAN/threads are released."""
    instance = await io.RobotProxy.create(SimConfig())
    try:
        yield instance
    finally:
        await instance.close()


@pytest.fixture
async def releasable_proxy():
    """A proxy permitted to release torque, for the emergency-stop cycle."""
    instance = await io.RobotProxy.create(SimConfig(allow_torque_release=True))
    try:
        yield instance
    finally:
        await instance.close()


class TestObservation:
    async def test_identity_fills_the_gaps_simrobot_leaves(self, proxy):
        """SimRobot.get_robot_info omits arm_type/gripper_type/kp/kd (docs/dev/PLAN.md section 2)."""
        identity = await proxy.get_identity()
        assert identity.degrees_of_freedom == 7
        assert identity.arm_type
        assert identity.gripper_type
        assert identity.is_simulated

    async def test_state_reads_split_arm_from_gripper(self, proxy):
        state = await proxy.get_state()
        assert len(state.joints) == io.N_ARM_JOINTS
        assert state.gripper is not None

    async def test_observed_gripper_is_clamped_into_normalized_range(self, proxy):
        """Regression: the sim reports the closed stop as ~-6.3e-9.

        Unclamped, reading the state and commanding it straight back fails
        validate_position -- which is exactly what halt() does. Clamping happens
        at the read boundary so a genuinely out-of-range value from a *client*
        is still rejected.
        """
        state = await proxy.get_state()
        assert 0.0 <= state.gripper <= 1.0

        # The round trip that used to fail.
        await proxy.command(state)

    async def test_velocities_and_efforts_readable(self, proxy):
        assert (await proxy.get_velocities()) is not None
        assert (await proxy.get_efforts()) is not None


class TestMotion:
    async def test_move_reports_monotonic_progress_and_arrives(self, proxy):
        start = await proxy.get_state()
        target = io.JointVector(joints=(0.2, 0.1, 0.0, 0.0, 0.0, 0.0), gripper=start.gripper)
        progress: list[float] = []

        await proxy.run_move(target, 1.0, progress.append)

        assert progress == sorted(progress)
        assert progress[-1] == pytest.approx(1.0)
        assert (await proxy.get_state()).joints[0] == pytest.approx(0.2, abs=0.05)

    async def test_state_keeps_streaming_during_a_move(self, proxy):
        """Property starvation regression: reads must not queue behind a move."""
        start = await proxy.get_state()
        target = io.JointVector(joints=(-0.4, 0.1, 0.0, 0.0, 0.0, 0.0), gripper=start.gripper)
        task = asyncio.create_task(proxy.run_move(target, 4.0, None))
        await asyncio.sleep(0.3)

        samples = []
        for _ in range(5):
            samples.append((await proxy.get_state()).joints[0])
            await asyncio.sleep(0.02)

        await proxy.halt()
        await asyncio.wait_for(task, timeout=5)
        assert len({round(sample, 4) for sample in samples}) > 1

    async def test_halt_preempts_rather_than_queueing(self, proxy):
        start = await proxy.get_state()
        target = io.JointVector(joints=(-0.5, 0.1, 0.0, 0.0, 0.0, 0.0), gripper=start.gripper)
        task = asyncio.create_task(proxy.run_move(target, 5.0, None))
        await asyncio.sleep(0.4)

        loop = asyncio.get_running_loop()
        began = loop.time()
        await proxy.halt()
        elapsed = loop.time() - began
        await asyncio.wait_for(task, timeout=5)

        assert elapsed < 1.0
        assert (await proxy.get_state()).joints[0] != pytest.approx(-0.5, abs=0.05)


class TestPreflightRejection:
    async def test_rejects_target_inside_widened_but_outside_raw_limits(self, proxy):
        """Finding 9: i2rt widens limits by 0.15 rad; we validate against the raw model."""
        start = await proxy.get_state()
        outside = io.JointVector(joints=(0.0, -0.1, 0.0, 0.0, 0.0, 0.0), gripper=start.gripper)
        with pytest.raises(io.JointLimitError):
            await proxy.run_move(outside, 2.0, None)

    async def test_rejects_a_move_that_would_exceed_max_velocity(self, proxy):
        """Finding 6: nothing in i2rt rate-limits the arm."""
        start = await proxy.get_state()
        target = io.JointVector(joints=(1.0, 1.0, 0.5, 0.0, 0.0, 0.0), gripper=start.gripper)
        with pytest.raises(io.VelocityLimitError):
            await proxy.run_move(target, 0.02, None)


class TestTorqueRelease:
    async def test_emergency_stop_is_gated_by_default(self, proxy):
        """Finding 3: releasing torque drops the arm, so it is opt-in per deployment."""
        with pytest.raises(io.TorqueReleaseNotAllowedError):
            await proxy.emergency_stop()

    async def test_release_then_recover_round_trip(self, releasable_proxy):
        """Finding 3: after release, motion must FAIL loudly rather than silently no-op."""
        await releasable_proxy.emergency_stop()
        assert releasable_proxy.machine_state() is io.MachineState.TORQUE_RELEASED

        state = await releasable_proxy.get_state()
        target = io.JointVector(joints=(0.1, 0.1, 0.0, 0.0, 0.0, 0.0), gripper=state.gripper)
        with pytest.raises(io.TorqueReleasedError):
            await releasable_proxy.run_move(target, 1.0, None)

        await releasable_proxy.recover()
        assert releasable_proxy.machine_state() is not io.MachineState.TORQUE_RELEASED

        await releasable_proxy.run_move(target, 1.0, None)
        assert (await releasable_proxy.get_state()).joints[0] == pytest.approx(0.1, abs=0.05)


class TestLifecycle:
    async def test_close_is_idempotent(self):
        instance = await io.RobotProxy.create(SimConfig())
        await instance.close()
        await instance.close()

    async def test_relax_reports_relaxed(self, proxy):
        await proxy.relax()
        assert proxy.machine_state() is io.MachineState.RELAXED
