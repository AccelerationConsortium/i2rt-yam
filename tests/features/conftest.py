"""Fixtures for the SiLA feature layer, backed by the real simulator.

Features are exercised through their Python methods rather than over gRPC:
`tests/test_create_app.py` already proves they register (which is where the
CDK validates signatures and response types), so what is untested is their
*behaviour* -- what they read, what they command, and which errors they let
through.

The proxy underneath is the real one against i2rt's MuJoCo simulator, so
these are integration tests of feature-over-io, not mock theatre.
"""

import pathlib

import pytest

from unitelabs.i2rt_yam import features, io

from ..io.test_robot_proxy_sim import SimConfig


@pytest.fixture
async def proxy():
    instance = await io.RobotProxy.create(SimConfig())
    try:
        yield instance
    finally:
        await instance.close()


@pytest.fixture
async def releasable_proxy():
    instance = await io.RobotProxy.create(SimConfig(allow_torque_release=True))
    try:
        yield instance
    finally:
        await instance.close()


@pytest.fixture
def motion(proxy):
    return features.ArmMotionController(proxy, home_position=None, default_move_duration_s=1.0)


@pytest.fixture
def releasable_motion(releasable_proxy):
    return features.ArmMotionController(releasable_proxy, default_move_duration_s=1.0)


@pytest.fixture
def gripper(proxy):
    return features.GripperController(proxy, default_move_duration_s=1.0)


@pytest.fixture
def info(proxy):
    return features.RobotInformation(proxy, can_channel="can-test", connector_version="9.9.9")


@pytest.fixture
def teach(proxy, tmp_path: pathlib.Path):
    store = io.TaughtPositionStore(tmp_path / "positions.json")
    return features.TeachPositionController(proxy, store)


class FakeStatus:
    """Captures the progress a command reports, standing in for sila.Status."""

    def __init__(self) -> None:
        self.progress: list[float] = []

    def update(self, *, progress: float = 0.0, **_: object) -> None:
        self.progress.append(progress)
