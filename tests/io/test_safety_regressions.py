"""Regressions for the safety defects found in adversarial review.

Every test here corresponds to a confirmed bug that green CI and 108 passing
tests did not catch. They are grouped separately from the feature tests so it
is obvious what they are protecting.
"""

import asyncio
import math

import pytest

from unitelabs.i2rt_yam import io

from .test_robot_proxy_sim import SimConfig

# Both endpoints are collision-free; the straight line between them is not.
_CLEAR_ENDPOINT_A = (2.124, 1.898, 0.211, -0.650, -1.125, -0.064)
_CLEAR_ENDPOINT_B = (1.482, 2.286, 0.379, -0.181, -1.554, -0.136)


@pytest.fixture
async def proxy():
    instance = await io.RobotProxy.create(SimConfig(max_joint_velocity=5.0))
    try:
        yield instance
    finally:
        await instance.close()


@pytest.fixture
async def releasable():
    instance = await io.RobotProxy.create(SimConfig(allow_torque_release=True))
    try:
        yield instance
    finally:
        await instance.close()


class TestCollisionPathIsSwept:
    """The collision-free set is not convex, so endpoint checking is unsound.

    Joint limits are a box and stay valid along any line between valid points.
    Collision does not, and this was checked only at the target: a move whose
    ends are both clear drove the arm through itself for most of its path.
    """

    def test_endpoints_are_individually_clear(self, proxy):
        checker = proxy._collision_checker
        assert checker is not None
        assert checker.would_collide(io.JointVector(joints=_CLEAR_ENDPOINT_A, gripper=0.0)) is False
        assert checker.would_collide(io.JointVector(joints=_CLEAR_ENDPOINT_B, gripper=0.0)) is False

    def test_path_between_them_is_flagged(self, proxy):
        colliding = proxy._collision_checker.path_collides(
            io.JointVector(joints=_CLEAR_ENDPOINT_A, gripper=0.0),
            io.JointVector(joints=_CLEAR_ENDPOINT_B, gripper=0.0),
        )
        assert colliding is not None, "The swept path must be rejected even though both ends are clear."

    async def test_clear_moves_are_still_permitted(self, proxy):
        """Guard against over-blocking: a gate that refuses everything is useless."""
        start = await proxy.get_state()
        for target in [(0.3, 0.4, 0.0, 0.0, 0.0, 0.0), (-0.3, 0.2, 0.1, 0.0, 0.0, 0.0)]:
            assert (
                proxy._collision_checker.path_collides(start, io.JointVector(joints=target, gripper=start.gripper))
                is None
            )


class TestTorqueReleaseLatch:
    """emergency_stop bypasses the command lock, so it lands mid-command.

    The in-flight command's completion write then overwrote TORQUE_RELEASED,
    leaving a limp arm reporting IDLE and accepting moves that did nothing —
    the exact silent failure the latch exists to prevent.
    """

    async def test_in_flight_move_cannot_clear_the_latch(self, releasable):
        state = await releasable.get_state()
        target = io.JointVector(joints=(0.2, 0.3, 0.0, 0.0, 0.0, 0.0), gripper=state.gripper)

        checker = releasable._collision_checker
        original = checker.would_collide

        def slow(vector):  # stands in for CAN latency, so the stop lands mid-command
            import time

            time.sleep(0.4)
            return original(vector)

        checker.would_collide = slow
        task = asyncio.create_task(releasable.run_move(target, 2.0, None))
        await asyncio.sleep(0.1)
        await releasable.emergency_stop()

        with pytest.raises(io.TorqueReleasedError):
            await task
        assert releasable.machine_state() is io.MachineState.TORQUE_RELEASED

    async def test_recover_is_the_only_way_back(self, releasable):
        await releasable.emergency_stop()
        assert releasable.machine_state() is io.MachineState.TORQUE_RELEASED
        await releasable.recover()
        assert releasable.machine_state() is not io.MachineState.TORQUE_RELEASED


class TestNonFiniteInputs:
    """NaN defeats every ordering comparison, so it passed both gates.

    An unchecked NaN duration produced all-NaN setpoints in a loop that never
    terminated; NaN gains were stamped onto every later command as torques.
    """

    @pytest.mark.parametrize("duration", [math.nan, math.inf, 0.0, -1.0])
    async def test_duration_is_rejected(self, proxy, duration):
        state = await proxy.get_state()
        target = io.JointVector(joints=(0.1, 0.2, 0.0, 0.0, 0.0, 0.0), gripper=state.gripper)
        with pytest.raises(io.VelocityLimitError):
            await asyncio.wait_for(proxy.run_move(target, duration, None), timeout=5)

    @pytest.mark.parametrize("value", [math.nan, math.inf])
    async def test_gains_are_rejected(self, proxy, value):
        with pytest.raises(io.InvalidGainsError):
            await proxy.set_gains([value] * 7, [1.0] * 7)


class TestHaltStopsQueuedMoves:
    """Halt only cancelled the running move; one queued on the lock then started.

    Physically: the operator halts, the arm stops, and then takes off again.
    """

    async def test_queued_move_does_not_start_after_halt(self, proxy):
        state = await proxy.get_state()
        first = io.JointVector(joints=(0.5, 0.3, 0.0, 0.0, 0.0, 0.0), gripper=state.gripper)
        second = io.JointVector(joints=(-0.5, 0.3, 0.0, 0.0, 0.0, 0.0), gripper=state.gripper)

        running = asyncio.create_task(proxy.run_move(first, 6.0, None))
        await asyncio.sleep(0.3)
        queued = asyncio.create_task(proxy.run_move(second, 6.0, None))
        await asyncio.sleep(0.3)

        await proxy.halt()
        at_halt = (await proxy.get_state()).joints[0]
        await asyncio.sleep(1.0)
        after_halt = (await proxy.get_state()).joints[0]

        # A preempted move returns normally with progress < 1.0 (documented in
        # the README); only the QUEUED move is refused outright.
        await running
        with pytest.raises(io.YamError):
            await queued

        assert abs(after_halt - at_halt) < 0.02, "The arm resumed moving after Halt returned."
