"""
Normalized gripper control.

The gripper occupies the last slot of the i2rt command vector in normalized
``[0, 1]`` space: i2rt builds a ``JointMapper(index_range_map={gripper_index:
gripper_limits})`` that maps 0 -> ``gripper_limits[0]`` (closed) and 1 ->
``gripper_limits[1]`` (open) radians, in both the command and observation
directions. The mapping is a plain linear interpolation, so inverted hardware
limits (closed > open in motor radians) work without any special casing —
0 is always closed and 1 is always open at this layer.

There is deliberately NO runtime ``calibrate()`` here, and none should be
added: i2rt's ``detect_gripper_limits`` drives the motor chain directly and is
only ever called in ``MotorChainRobot.__init__`` BEFORE the control thread
starts. The detected limits are frozen into the ``JointMapper`` and
``GripperForceLimiter`` at construction, so there is no way to install new
limits into a live robot. Recalibrating means reconstructing the robot
(and persisting the result via ``gripper_limits_override`` so the next boot
does not re-actuate a gripper that may be holding something).
"""

from __future__ import annotations

import typing

import numpy as np

from ._errors import GripperNotAttachedError, JointLimitError

if typing.TYPE_CHECKING:
    from i2rt.robots.robot import Robot


class Gripper:
    """
    Normalized ``[0, 1]`` view of the robot's gripper, if one is fitted.

    All values at this interface are fractions of travel: 0.0 fully closed,
    1.0 fully open. Both ``SimRobot`` and ``MotorChainRobot`` already report
    ``gripper_pos`` in this command space (hardware converts motor radians via
    ``JointMapper.to_command_joint_pos_space``), so no unit conversion happens
    on reads.
    """

    def __init__(self, robot: Robot) -> None:
        self._robot = robot
        info = robot.get_robot_info()
        self._gripper_index: int | None = info.get("gripper_index")
        limits = info.get("gripper_limits")
        self._limits: tuple[float, float] | None = None if limits is None else (float(limits[0]), float(limits[1]))

    @property
    def is_attached(self) -> bool:
        """Whether the robot was built with a gripper."""
        return self._gripper_index is not None

    @property
    def limits_radians(self) -> tuple[float, float]:
        """
        The calibrated ``(closed, open)`` travel limits in motor radians.

        May be inverted (closed > open) depending on motor direction; in the
        simulator they are simply ``(0.0, 1.0)``.

        Raises:
            GripperNotAttachedError: If no gripper is fitted.
        """
        self._require_gripper()
        return typing.cast(tuple[float, float], self._limits)

    def get_opening(self) -> float:
        """
        Read the current opening as a fraction of travel.

        Returns:
            The opening: 0.0 fully closed, 1.0 fully open.

        Raises:
            GripperNotAttachedError: If no gripper is fitted.
        """
        self._require_gripper()
        return float(self._robot.get_observations()["gripper_pos"][0])

    def set_opening(self, opening: float) -> None:
        """
        Command the gripper to a fraction of travel, holding the arm in place.

        The command vector is all-or-nothing in i2rt, so the six arm joints
        are re-commanded at their current positions alongside the new gripper
        value. i2rt's ``GripperForceLimiter`` bounds the applied force, so
        closing on an object stalls gently rather than crushing it.

        Args:
            opening: Target opening: 0.0 fully closed, 1.0 fully open.

        Raises:
            GripperNotAttachedError: If no gripper is fitted.
            JointLimitError: If ``opening`` is outside ``[0, 1]``.
        """
        self._require_gripper()
        if not 0.0 <= opening <= 1.0:
            message = f"Gripper target {opening:.4f} is outside the normalized range [0, 1]."
            raise JointLimitError(message)
        # get_observations()["joint_pos"] can be a view of live state on
        # hardware; np.append allocates a fresh array, which also protects us
        # from command_joint_pos mutating its argument in place.
        arm = np.asarray(self._robot.get_observations()["joint_pos"], dtype=float)
        self._robot.command_joint_pos(np.append(arm, float(opening)))

    def opening_to_radians(self, opening: float) -> float:
        """
        Convert a fraction of travel to the motor position in radians.

        Args:
            opening: Fraction of travel in ``[0, 1]``.

        Returns:
            The motor position: ``closed + opening * (open - closed)``, which
            is correct for inverted limits too.

        Raises:
            GripperNotAttachedError: If no gripper is fitted.
        """
        closed, opened = self.limits_radians
        return closed + opening * (opened - closed)

    def radians_to_opening(self, radians: float) -> float:
        """
        Convert a motor position in radians to a fraction of travel.

        Args:
            radians: The motor position.

        Returns:
            The fraction of travel; may fall outside ``[0, 1]`` if the motor
            is beyond its calibrated range.

        Raises:
            GripperNotAttachedError: If no gripper is fitted.
            ValueError: If the calibrated limits have zero span.
        """
        closed, opened = self.limits_radians
        span = opened - closed
        if abs(span) < 1e-12:
            message = f"Gripper limits {closed!r}..{opened!r} have zero span; cannot normalize."
            raise ValueError(message)
        return (radians - closed) / span

    def _require_gripper(self) -> None:
        if self._gripper_index is None or self._limits is None:
            message = "This robot was built without a gripper (gripper_type=NO_GRIPPER or teaching handle)."
            raise GripperNotAttachedError(message)
