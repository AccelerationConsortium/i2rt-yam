"""Unit tests for io/_types.py (docs/dev/TEST_PLAN.md section 2).

JointVector is the single place the flat i2rt array layout
``[j1..j6 radians, gripper 0..1]`` is assembled and taken apart; these tests
pin that layout so unit mixups between radians and normalized gripper travel
cannot creep in.
"""

import dataclasses

import numpy as np
import pytest

from unitelabs.i2rt_yam.io._types import N_ARM_JOINTS, JointVector

SIX = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]


class TestJointVectorFromArray:
    def test_round_trip_six_elements(self):
        vector = JointVector.from_array(SIX)
        assert vector.joints == tuple(SIX)
        assert vector.gripper is None
        assert vector.to_list() == SIX

    def test_round_trip_seven_elements(self):
        vector = JointVector.from_array([*SIX, 0.75])
        assert vector.joints == tuple(SIX)
        assert vector.gripper == 0.75
        assert vector.to_list() == [*SIX, 0.75]

    def test_accepts_numpy_arrays(self):
        """i2rt hands us np.ndarray, not lists; values must come out as plain floats."""
        vector = JointVector.from_array(np.array([*SIX, 0.5]))
        assert vector.joints == tuple(SIX)
        assert all(isinstance(value, float) for value in vector.to_list())

    @pytest.mark.parametrize("length", [0, 1, 5, 8, 13])
    def test_rejects_wrong_lengths(self, length):
        with pytest.raises(ValueError, match=f"got {length}"):
            JointVector.from_array([0.0] * length)


class TestJointVectorConstructor:
    @pytest.mark.parametrize("length", [0, 5, 7])
    def test_rejects_wrong_joint_count(self, length):
        with pytest.raises(ValueError, match=f"got {length}"):
            JointVector(joints=tuple([0.0] * length))

    def test_is_frozen(self):
        """State snapshots must not be mutable after the fact."""
        vector = JointVector(joints=tuple(SIX))
        with pytest.raises(dataclasses.FrozenInstanceError):
            vector.gripper = 0.5


class TestToList:
    def test_ordering_gripper_last(self):
        """The i2rt command layout: six arm joints in order, gripper in the final slot."""
        vector = JointVector(joints=tuple(SIX), gripper=0.9)
        flat = vector.to_list()
        assert len(flat) == N_ARM_JOINTS + 1
        assert flat[:N_ARM_JOINTS] == SIX
        assert flat[N_ARM_JOINTS] == 0.9

    def test_none_gripper_omitted(self):
        """No gripper fitted -> a 6-element command, not a 7th None/zero slot."""
        assert JointVector(joints=tuple(SIX)).to_list() == SIX

    def test_gripper_zero_is_not_none(self):
        """A fully-closed gripper (0.0) is a real command and must not be dropped as falsy."""
        assert JointVector(joints=tuple(SIX), gripper=0.0).to_list() == [*SIX, 0.0]

    def test_returns_fresh_list(self):
        """i2rt mutates command arrays in place; to_list must never share storage between calls."""
        vector = JointVector(joints=tuple(SIX), gripper=0.5)
        assert vector.to_list() is not vector.to_list()
