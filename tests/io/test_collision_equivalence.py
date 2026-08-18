"""Pin our public-MuJoCo collision checker to i2rt's private implementation.

We stopped calling ``MujocoControlInterface._has_self_collision`` -- it is
underscore-private on a viewer class that imports glfw at module scope. Ours
is the same algorithm against public ``mujoco`` API.

This test is the safety net that makes that trade defensible: it runs both
implementations over the same configurations and requires identical verdicts.
If i2rt ever changes its contact logic, this disagrees and tells us -- which
is what the structural source-inspection tests could never do reliably.
"""

import numpy as np
import pytest

from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType
from unitelabs.i2rt_yam.io import JointVector
from unitelabs.i2rt_yam.io.safety import CollisionChecker

pytest.importorskip("mujoco")

# Configurations spanning clear poses, a known self-collision, and joint extremes.
_KNOWN_COLLIDING = (0.0, 3.0, 0.0, 0.0, -1.5, 0.0)
_KNOWN_CLEAR = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


@pytest.fixture(scope="module")
def robot():
    instance = get_yam_robot(arm_type=ArmType.YAM, gripper_type=GripperType.LINEAR_4310, sim=True)
    try:
        yield instance
    finally:
        instance.close()


@pytest.fixture(scope="module")
def ours(robot):
    checker = CollisionChecker.from_robot(robot)
    assert checker is not None, "collision checker must build in the test environment"
    return checker


@pytest.fixture(scope="module")
def theirs(robot):
    """i2rt's own checker, as the reference implementation."""
    interface = pytest.importorskip("i2rt.utils.mujoco_control_interface")
    reference = interface.MujocoControlInterface.from_robot(robot)

    def check(vector: JointVector) -> bool:
        command = np.asarray(vector.to_list(), dtype=float)
        return bool(reference._has_self_collision(command, min(len(command), reference._nq)))

    return check


def _sample_configurations(robot, count: int) -> list[JointVector]:
    """Draw configurations uniformly inside the reported joint limits."""
    limits = np.asarray(robot.get_robot_info()["joint_limits"], dtype=float)
    generator = np.random.default_rng(20260818)
    samples = [JointVector(joints=_KNOWN_CLEAR, gripper=0.0), JointVector(joints=_KNOWN_COLLIDING, gripper=0.0)]
    for _ in range(count):
        joints = generator.uniform(limits[:, 0], limits[:, 1])
        samples.append(JointVector(joints=tuple(float(value) for value in joints), gripper=float(generator.uniform())))
    return samples


def test_known_colliding_pose_is_flagged(ours):
    """A sanity anchor: the equivalence test is worthless if neither ever fires."""
    assert ours.would_collide(JointVector(joints=_KNOWN_COLLIDING, gripper=0.0)) is True


def test_known_clear_pose_is_allowed(ours):
    assert ours.would_collide(JointVector(joints=_KNOWN_CLEAR, gripper=0.0)) is False


def test_agrees_with_i2rt_across_sampled_configurations(robot, ours, theirs):
    """Identical verdicts, or we have silently diverged from i2rt on a safety gate."""
    samples = _sample_configurations(robot, count=200)
    disagreements = [
        (vector.joints, ours.would_collide(vector), theirs(vector))
        for vector in samples
        if ours.would_collide(vector) != theirs(vector)
    ]
    assert not disagreements, f"{len(disagreements)}/{len(samples)} disagreed, e.g. {disagreements[:3]}"


def test_sample_set_exercises_both_verdicts(robot, ours):
    """Guard against a vacuous pass: the samples must contain collisions and non-collisions."""
    verdicts = {ours.would_collide(vector) for vector in _sample_configurations(robot, count=200)}
    assert verdicts == {True, False}
