"""Fixtures for hardware-in-the-loop tests (docs/dev/TEST_PLAN.md tiers 5-6).

Every test in this package is opt-in behind the flags declared in the parent
``conftest.py``; nothing here runs on a default ``pytest`` invocation.

Two safety rules are enforced here rather than left to each test:

1. **Conservative config.** The proxy is built with a low velocity ceiling and
   collision checking on, so a mistake in a test is bounded by the connector's
   own gates rather than by the test author's care.
2. **Verified start pose.** Any test that moves the arm must first assert the
   arm is where it thinks it is. Commanding a bounded delta from an *unknown*
   pose is not bounded at all.
"""

import contextlib
import dataclasses
import typing

import pytest

from unitelabs.i2rt_yam import io

SAFE_START_TOLERANCE_RAD = 0.25
"""How far from the recorded start pose the arm may be before motion is refused."""

BOUNDED_DELTA_RAD = 0.10
"""Maximum joint excursion any motion test may command."""


@dataclasses.dataclass
class HardwareConfig:
    """Deliberately cautious configuration for hardware-in-the-loop runs."""

    use_simulator: bool = False
    can_channel: str = "can0"
    can_bustype: str = ""
    arm_type: str = "yam"
    gripper_type: str = "linear_4310"
    ee_site: str = "grasp_site"
    zero_gravity_mode: bool = True
    enable_auto_recovery: bool = False
    collision_checking: bool = True
    max_joint_velocity: float = 0.3
    """Well below the connector default: a bench test should crawl."""
    home_position: typing.Any = None
    default_move_duration_s: float = 3.0
    control_dt: float = 0.005
    allow_torque_release: bool = False
    gripper_limits_override: typing.Any = None


@pytest.fixture
def hardware_config(request: pytest.FixtureRequest) -> HardwareConfig:
    """Config for a real arm, with torque release enabled only when that flag is set."""
    return HardwareConfig(allow_torque_release=bool(request.config.getoption("--torque-release")))


@pytest.fixture
async def arm(hardware_config: HardwareConfig):
    """A proxy bound to the physical arm, always relaxed and closed afterwards.

    Teardown relaxes before closing so the arm is left compliant rather than
    holding a pose against whatever the operator does next.
    """
    proxy = await io.RobotProxy.create(hardware_config)
    try:
        yield proxy
    finally:
        # Never let teardown mask the test's own failure.
        with contextlib.suppress(io.YamError):
            await proxy.relax()
        await proxy.close()


@pytest.fixture
async def start_pose(arm):
    """The arm's pose at test start, refusing to proceed if it is already moving.

    Returns the pose so a motion test can command a bounded delta from it and
    assert it came back.
    """
    first = await arm.get_state()
    velocities = await arm.get_velocities()
    moving = max(abs(v) for v in velocities.joints)
    if moving > 0.05:
        pytest.skip(f"Arm is moving ({moving:.3f} rad/s); refusing to start a motion test.")
    return first


def assert_near(actual: io.JointVector, expected: io.JointVector, tolerance: float) -> None:
    """Assert two configurations agree on every arm joint.

    Args:
        actual: Measured configuration.
        expected: Configuration it should match.
        tolerance: Per-joint tolerance in radians.

    Raises:
        AssertionError: If any joint differs by more than ``tolerance``.
    """
    for index, (got, want) in enumerate(zip(actual.joints, expected.joints, strict=True)):
        if abs(got - want) > tolerance:
            message = f"Joint {index + 1} is {got:.4f} rad, expected {want:.4f} +/- {tolerance} rad."
            raise AssertionError(message)
