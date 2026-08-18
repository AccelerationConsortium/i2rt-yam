"""
SiLA2 feature for teaching and replaying named positions.

The workflow this serves: Relax the arm (ArmMotionController), guide it by
hand to a deck position, CapturePosition under a name, and MoveToNamedPosition
later — across connector restarts, since the store persists to disk. The
store is pure synchronous file I/O, so its calls are marshalled off the event
loop with ``asyncio.to_thread``; all robot access goes through
:class:`~..io.RobotProxy`.
"""

import asyncio
import typing

from unitelabs.cdk import sila
from unitelabs.cdk.sila import constraints

from ..io import (
    CollisionDetectedError,
    GripperNotAttachedError,
    JointLimitError,
    RobotProxy,
    RobotUnavailableError,
    TaughtPositionStore,
    TorqueReleasedError,
    UnknownPositionError,
    VelocityLimitError,
)

_MOVE_ERRORS = [
    UnknownPositionError,
    RobotUnavailableError,
    TorqueReleasedError,
    JointLimitError,
    VelocityLimitError,
    CollisionDetectedError,
    GripperNotAttachedError,
]

_SECOND = constraints.Unit("s", [constraints.UnitComponent(constraints.SIUnit.SECOND)])

# Mirrors the store's own validation so a bad name is rejected by the SiLA
# layer with a constraint violation instead of an undefined execution error.
_PositionName = typing.Annotated[str, constraints.Pattern(r"[A-Za-z0-9][A-Za-z0-9 _.\-]{0,63}")]
_Duration = typing.Annotated[float, constraints.MinimalExclusive(0.0), _SECOND]


class TeachPositionController(sila.Feature):
    """
    Teach, replay, and manage named robot positions persisted across restarts.

    A captured position records the full configuration — all six arm joints
    and the gripper opening — so replaying it restores the gripper state too.
    Names are 1-64 characters from letters, digits, space, underscore, dot,
    and hyphen; capturing under an existing name overwrites it.
    """

    def __init__(self, proxy: RobotProxy, store: TaughtPositionStore) -> None:
        super().__init__(
            originator="ca.accelerationconsortium",
            category="robots",
            identifier="TeachPositionController",
            name="Teach Position Controller",
            version="1.0",
        )
        self._proxy = proxy
        self._store = store

    @sila.UnobservableCommand(errors=[RobotUnavailableError])
    async def capture_position(self, name: _PositionName) -> None:
        """
        Save the arm's current configuration under a name, overwriting any holder.

        Args:
            name: The name to store the position under, 1-64 characters from
                letters, digits, space, underscore, dot, and hyphen.
        """
        state = await self._proxy.get_state()
        await asyncio.to_thread(self._store.capture, name, state)

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=_MOVE_ERRORS)
    async def move_to_named_position(
        self,
        name: _PositionName,
        duration: _Duration,
        *,
        status: sila.Status,
    ) -> None:
        """
        Move the arm (and gripper, if recorded) to a previously taught position.

        Args:
            name: The name the position was captured under.
            duration: Total move time in seconds. Durations implying a joint
                speed above the configured maximum are rejected.
        """
        target = await asyncio.to_thread(self._store.get, name)
        status.update(progress=0.0)

        def report(fraction: float) -> None:
            status.update(progress=fraction)

        await self._proxy.run_move(target, duration, report)

    @sila.UnobservableCommand(errors=[UnknownPositionError])
    async def delete_position(self, name: _PositionName) -> None:
        """
        Remove a taught position from the store.

        Args:
            name: The name the position was captured under.
        """
        await asyncio.to_thread(self._store.delete, name)

    @sila.UnobservableProperty()
    async def position_names(self) -> list[str]:
        """Return the names of all taught positions, sorted alphabetically."""
        return await asyncio.to_thread(self._store.list_names)
