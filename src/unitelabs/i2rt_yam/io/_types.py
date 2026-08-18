"""
Plain data types shared across the io layer.

These deliberately contain no ``i2rt`` and no ``unitelabs`` imports so both
layers can depend on them without either depending on the other.
"""

from __future__ import annotations

import dataclasses
import enum

N_ARM_JOINTS = 6
"""Number of arm joints on a YAM. The gripper, when present, follows at index 6."""


class MachineState(enum.Enum):
    """Coarse connector-level state, surfaced as the ``MachineStatus`` property."""

    IDLE = "idle"
    MOVING = "moving"
    RELAXED = "relaxed"
    TORQUE_RELEASED = "torque_released"
    COLLISION_BLOCKED = "collision_blocked"
    ERROR = "error"


@dataclasses.dataclass(frozen=True)
class JointVector:
    """
    A full robot command/state vector: six arm joints plus optional gripper.

    ``i2rt`` uses a single flat array where the gripper occupies the last slot in
    normalized ``[0, 1]`` space while the arm joints are radians. Keeping the two
    apart in our own type stops those units from being mixed up by accident, and
    gives one place to do the assembly.
    """

    joints: tuple[float, ...]
    """The six arm joint positions, in radians."""

    gripper: float | None = None
    """Gripper opening in normalized ``[0, 1]``, or ``None`` when no gripper is fitted."""

    def __post_init__(self) -> None:
        if len(self.joints) != N_ARM_JOINTS:
            message = f"Expected {N_ARM_JOINTS} arm joints, got {len(self.joints)}."
            raise ValueError(message)

    @classmethod
    def from_array(cls, values: object) -> JointVector:
        """
        Build from a flat i2rt array of 6 (no gripper) or 7 (with gripper) elements.

        Args:
            values: A sequence of joint positions as returned by ``i2rt``.

        Returns:
            The parsed vector.

        Raises:
            ValueError: If the sequence is not 6 or 7 elements long.
        """
        flat = [float(v) for v in values]  # type: ignore[union-attr]
        if len(flat) == N_ARM_JOINTS:
            return cls(joints=tuple(flat))
        if len(flat) == N_ARM_JOINTS + 1:
            return cls(joints=tuple(flat[:N_ARM_JOINTS]), gripper=flat[N_ARM_JOINTS])
        message = f"Expected {N_ARM_JOINTS} or {N_ARM_JOINTS + 1} values, got {len(flat)}."
        raise ValueError(message)

    def to_list(self) -> list[float]:
        """
        Return the flat list i2rt expects, gripper last when fitted.

        Returns:
            The flat command vector.
        """
        return [*self.joints, self.gripper] if self.gripper is not None else list(self.joints)


@dataclasses.dataclass(frozen=True)
class Pose:
    """
    Cartesian pose of the end-effector site, expressed in the robot base frame.

    Position is in metres; orientation is a unit quaternion in w-first order,
    matching MuJoCo's convention (``mju_mat2Quat``/``mju_quat2Mat``).
    """

    x: float
    y: float
    z: float
    qw: float
    qx: float
    qy: float
    qz: float


@dataclasses.dataclass(frozen=True)
class RobotIdentity:
    """Static description of the attached robot, as reported at startup."""

    arm_type: str
    gripper_type: str
    degrees_of_freedom: int
    gripper_index: int | None
    joint_limits: tuple[tuple[float, float], ...]
    """Per-joint ``(lower, upper)`` in radians, narrowed to the raw model limits."""
    gripper_limits: tuple[float, float] | None
    is_simulated: bool


@dataclasses.dataclass(frozen=True)
class ControlGains:
    """Proportional and derivative gains, captured at startup so they can be restored."""

    kp: tuple[float, ...]
    kd: tuple[float, ...]
