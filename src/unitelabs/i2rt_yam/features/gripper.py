"""
SiLA2 feature for the YAM gripper.

The gripper is the last slot of i2rt's command vector, normalized to
``[0, 1]`` over its calibrated travel — so every command here goes through
:class:`~..io.RobotProxy` as a full :class:`~..io.JointVector` holding the
arm joints where they are. That keeps gripper motion behind the same command
serialization and safety gating as arm motion; this feature never drives the
gripper motor directly.
"""

import asyncio
import typing

from unitelabs.cdk import sila
from unitelabs.cdk.sila import constraints

from ..io import (
    GripperNotAttachedError,
    JointVector,
    RobotProxy,
    RobotUnavailableError,
    TorqueReleasedError,
)

_POLL_INTERVAL_S = 0.25
"""How often the observable property polls the proxy between yields."""

_GRIPPER_ERRORS = [
    GripperNotAttachedError,
    RobotUnavailableError,
    TorqueReleasedError,
]

_RADIAN = constraints.Unit("rad", [constraints.UnitComponent(constraints.SIUnit.DIMENSIONLESS)])

_GripperOpening = typing.Annotated[
    float,
    constraints.MinimalInclusive(0.0),
    constraints.MaximalInclusive(1.0),
]
_GripperLimits = typing.Annotated[list[typing.Annotated[float, _RADIAN]], constraints.ElementCount(2)]

_OPEN = 1.0
_CLOSED = 0.0


class GripperController(sila.Feature):
    """
    Control of the YAM's gripper over its calibrated travel.

    Positions are normalized: 0 is fully closed, 1 is fully open, mapped onto
    the calibrated motor limits reported by GripperLimits. Closing force is
    limited by i2rt's closed-loop force limiter, so Close on an object grips
    rather than crushes. Every command is refused with a defined error when
    the robot was built without a gripper.
    """

    def __init__(self, proxy: RobotProxy, default_move_duration_s: float = 2.0) -> None:
        super().__init__(
            originator="ca.accelerationconsortium",
            category="robots",
            identifier="GripperController",
            name="Gripper Controller",
            version="1.0",
        )
        self._proxy = proxy
        self._default_move_duration_s = float(default_move_duration_s)

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=_GRIPPER_ERRORS)
    async def set_gripper_position(self, position: _GripperOpening, *, status: sila.Status) -> None:
        """
        Move the gripper to a normalized opening, holding the arm in place.

        Args:
            position: Target opening between 0 (fully closed) and 1 (fully
                open), mapped onto the calibrated gripper travel.
        """
        await self._move_gripper(float(position), status)

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=_GRIPPER_ERRORS)
    async def open(self, *, status: sila.Status) -> None:
        """Open the gripper fully, holding the arm in place."""
        await self._move_gripper(_OPEN, status)

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=_GRIPPER_ERRORS)
    async def close(self, *, status: sila.Status) -> None:
        """Close the gripper fully, holding the arm in place; force is limited."""
        await self._move_gripper(_CLOSED, status)

    @sila.ObservableProperty(errors=[GripperNotAttachedError, RobotUnavailableError])
    async def subscribe_gripper_position(self) -> sila.Stream[_GripperOpening]:
        """Subscribe to the normalized gripper opening, 0 closed to 1 open."""
        await self._require_gripper()
        while True:
            state = await self._proxy.get_state()
            if state.gripper is None:
                message = "The robot stopped reporting a gripper position."
                raise GripperNotAttachedError(message)
            yield state.gripper
            await asyncio.sleep(_POLL_INTERVAL_S)

    @sila.UnobservableProperty(errors=[GripperNotAttachedError])
    async def gripper_limits(self) -> _GripperLimits:
        """Return the calibrated gripper travel as motor positions, closed then open, in radians."""
        identity = await self._proxy.get_identity()
        if identity.gripper_limits is None:
            message = "This robot was built without a gripper, so it has no gripper limits."
            raise GripperNotAttachedError(message)
        return list(identity.gripper_limits)

    @sila.UnobservableProperty()
    async def gripper_type(self) -> str:
        """Return the attached gripper model as reported by i2rt, e.g. linear_4310."""
        return (await self._proxy.get_identity()).gripper_type

    async def _move_gripper(self, position: float, status: sila.Status) -> None:
        """
        Interpolate the gripper to ``position`` with the arm joints held.

        Args:
            position: Normalized target opening in ``[0, 1]``.
            status: The executing command's status handle.

        Raises:
            GripperNotAttachedError: If the robot was built without a gripper.
        """
        await self._require_gripper()
        status.update(progress=0.0)
        current = await self._proxy.get_state()
        target = JointVector(joints=current.joints, gripper=position)

        def report(fraction: float) -> None:
            status.update(progress=fraction)

        await self._proxy.run_move(target, self._default_move_duration_s, report)

    async def _require_gripper(self) -> None:
        """
        Refuse gripper operations on a robot built without one.

        Raises:
            GripperNotAttachedError: If no gripper is fitted.
        """
        identity = await self._proxy.get_identity()
        if identity.gripper_index is None:
            message = "This robot was built without a gripper."
            raise GripperNotAttachedError(message)
