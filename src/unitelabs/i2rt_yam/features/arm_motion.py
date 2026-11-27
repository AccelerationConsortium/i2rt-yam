"""
SiLA2 feature for YAM arm joint motion.

Joint-space control of the six arm joints: interpolated moves with live
progress, the safety commands from docs/dev/PLAN.md §5 (halt / relax / emergency stop /
recover), and streamed joint state. Backed by :class:`~..io.RobotProxy`, the
single owner of the command path — this feature never touches ``i2rt``
directly.
"""

import asyncio
import typing

from unitelabs.cdk import sila
from unitelabs.cdk.sila import constraints

from ..io import (
    N_ARM_JOINTS,
    CollisionDetectedError,
    GripperNotAttachedError,
    JointLimitError,
    JointVector,
    MachineState,
    NotSupportedInSimulationError,
    RobotProxy,
    InvalidGainsError,
    RobotUnavailableError,
    TorqueReleasedError,
    TorqueReleaseNotAllowedError,
    UnknownPositionError,
    VelocityLimitError,
)

if typing.TYPE_CHECKING:
    import collections.abc

_POLL_INTERVAL_S = 0.25
"""How often the observable properties poll the proxy between yields."""

# Expected failure modes for any commanded move; declared on the SiLA commands
# so clients receive Defined Execution Errors (with recovery hints) rather than
# opaque undefined errors.
_MOVE_ERRORS = [
    RobotUnavailableError,
    TorqueReleasedError,
    JointLimitError,
    VelocityLimitError,
    CollisionDetectedError,
    GripperNotAttachedError,
]

_RADIAN = constraints.Unit("rad", [constraints.UnitComponent(constraints.SIUnit.DIMENSIONLESS)])
_RADIANS_PER_SECOND = constraints.Unit(
    "rad/s",
    [constraints.UnitComponent(constraints.SIUnit.SECOND, exponent=-1)],
)
_NEWTON_METRE = constraints.Unit(
    "N.m",
    [
        constraints.UnitComponent(constraints.SIUnit.KILOGRAM),
        constraints.UnitComponent(constraints.SIUnit.METER, exponent=2),
        constraints.UnitComponent(constraints.SIUnit.SECOND, exponent=-2),
    ],
)
_CELSIUS = constraints.Unit("°C", [constraints.UnitComponent(constraints.SIUnit.KELVIN)], offset=273.15)
_SECOND = constraints.Unit("s", [constraints.UnitComponent(constraints.SIUnit.SECOND)])

# SiLA constraints are fixed at class-definition time, so the per-joint bounds
# in RobotIdentity.joint_limits (known only after the robot is built) cannot be
# expressed here — and a SiLA list constraint could not hold a different bound
# per index anyway. The io layer rejects out-of-range targets with a typed
# JointLimitError before anything is commanded, so nothing silently clips.
_Radians = typing.Annotated[float, _RADIAN]
_JointRadians = typing.Annotated[list[_Radians], constraints.ElementCount(N_ARM_JOINTS)]
_Duration = typing.Annotated[float, constraints.MinimalExclusive(0.0), _SECOND]
_Gain = typing.Annotated[float, constraints.MinimalInclusive(0.0)]
_Gains = typing.Annotated[
    list[_Gain],
    constraints.MinimalElementCount(N_ARM_JOINTS),
    constraints.MaximalElementCount(N_ARM_JOINTS + 1),
]
_JointRadiansPerSecond = typing.Annotated[
    list[typing.Annotated[float, _RADIANS_PER_SECOND]],
    constraints.ElementCount(N_ARM_JOINTS),
]
_JointNewtonMetres = typing.Annotated[
    list[typing.Annotated[float, _NEWTON_METRE]],
    constraints.ElementCount(N_ARM_JOINTS),
]
_Temperatures = typing.Annotated[list[typing.Annotated[float, _CELSIUS]], constraints.MinimalElementCount(1)]
_MachineStatus = typing.Annotated[str, constraints.Set([state.value for state in MachineState])]


class ArmMotionController(sila.Feature):
    """
    Joint-space motion control for the I2RT YAM arm.

    Moves are pre-validated (joint limits, velocity limit, self-collision) and
    interpolated over an explicit duration, so a client always states how fast
    the arm may travel. `Halt` preempts any running move; `Relax` drops the arm
    into hand-guidable gravity compensation; `EmergencyStop` releases all
    holding torque (deployment-gated, the arm sags) and `Recover` is its only
    way back. Collision checking covers self-collision only — the bench, deck,
    and labware are not modeled.
    """

    def __init__(
        self,
        proxy: RobotProxy,
        home_position: "collections.abc.Sequence[float] | None" = None,
        default_move_duration_s: float = 2.0,
    ) -> None:
        super().__init__(
            originator="ca.accelerationconsortium",
            category="robots",
            identifier="ArmMotionController",
            name="Arm Motion Controller",
            version="1.0",
        )
        self._proxy = proxy
        self._home_position = None if home_position is None else tuple(float(value) for value in home_position)
        self._default_move_duration_s = float(default_move_duration_s)

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=_MOVE_ERRORS)
    async def move_to_joint_positions(
        self,
        positions: _JointRadians,
        duration: _Duration,
        *,
        status: sila.Status,
    ) -> None:
        """
        Move the six arm joints to absolute positions over a fixed duration.

        Args:
            positions: Target position for each arm joint, base to wrist, in
                radians. Per-joint limits are enforced by the connector and a
                target outside them is rejected before anything moves.
            duration: Total move time in seconds. Durations implying a joint
                speed above the configured maximum are rejected.
        """
        status.update(progress=0.0)
        target = JointVector(joints=tuple(float(value) for value in positions))
        await self._proxy.run_move(target, duration, _progress_reporter(status))

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=_MOVE_ERRORS)
    async def move_joints_relative(
        self,
        deltas: _JointRadians,
        duration: _Duration,
        *,
        status: sila.Status,
    ) -> None:
        """
        Move each arm joint by an offset from its current position.

        Args:
            deltas: Signed offset for each arm joint, base to wrist, in
                radians. The resulting absolute target must lie within the
                joint limits.
            duration: Total move time in seconds. Durations implying a joint
                speed above the configured maximum are rejected.
        """
        status.update(progress=0.0)
        current = await self._proxy.get_state()
        target = JointVector(
            joints=tuple(joint + float(delta) for joint, delta in zip(current.joints, deltas, strict=True))
        )
        await self._proxy.run_move(target, duration, _progress_reporter(status))

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=[*_MOVE_ERRORS, UnknownPositionError])
    async def home(self, *, status: sila.Status) -> None:
        """
        Move the arm to the configured home pose at the default move duration.

        Raises:
            UnknownPositionError: If no home position is configured for this
                deployment.
        """
        if self._home_position is None:
            message = "No home position is configured for this deployment; set home_position in the connector config."
            raise UnknownPositionError(message)
        status.update(progress=0.0)
        target = JointVector(joints=self._home_position)
        await self._proxy.run_move(target, self._default_move_duration_s, _progress_reporter(status))

    @sila.UnobservableCommand(errors=[RobotUnavailableError])
    async def halt(self) -> None:
        """Preempt any running move immediately and hold the arm where it is."""
        await self._proxy.halt()

    @sila.UnobservableCommand(errors=[RobotUnavailableError, TorqueReleasedError])
    async def relax(self) -> None:
        """Enter gravity-compensated idle so the arm can be guided by hand."""
        await self._proxy.relax()

    @sila.UnobservableCommand(errors=[RobotUnavailableError, TorqueReleaseNotAllowedError])
    async def emergency_stop(self) -> None:
        """
        Release all holding torque immediately; the arm may sag under gravity.

        Motion stays refused until Recover is called. Disabled unless the
        deployment sets allow_torque_release.
        """
        await self._proxy.emergency_stop()

    @sila.UnobservableCommand(errors=[RobotUnavailableError])
    async def recover(self) -> None:
        """Restore the startup control gains after an emergency stop and relax."""
        await self._proxy.recover()

    @sila.UnobservableCommand(errors=[RobotUnavailableError, TorqueReleasedError, InvalidGainsError])
    async def set_gains(self, kp: _Gains, kd: _Gains) -> None:
        """
        Replace the live PD control gains until Recover restores startup's.

        Args:
            kp: Proportional gain per degree of freedom, base joint first and
                gripper last where fitted. Must match the robot's degrees of
                freedom exactly.
            kd: Derivative gain per degree of freedom, in the same order and
                of the same length as kp.
        """
        await self._proxy.set_gains([float(value) for value in kp], [float(value) for value in kd])

    @sila.ObservableProperty(errors=[RobotUnavailableError])
    async def subscribe_joint_positions(self) -> sila.Stream[_JointRadians]:
        """Subscribe to the arm joint positions in radians, base to wrist."""
        while True:
            state = await self._proxy.get_state()
            yield list(state.joints)
            await asyncio.sleep(_POLL_INTERVAL_S)

    @sila.ObservableProperty(errors=[RobotUnavailableError])
    async def subscribe_joint_velocities(self) -> sila.Stream[_JointRadiansPerSecond]:
        """Subscribe to the arm joint velocities in radians per second."""
        while True:
            velocities = await self._proxy.get_velocities()
            yield list(velocities.joints)
            await asyncio.sleep(_POLL_INTERVAL_S)

    @sila.ObservableProperty(errors=[RobotUnavailableError])
    async def subscribe_joint_torques(self) -> sila.Stream[_JointNewtonMetres]:
        """Subscribe to the arm joint torques in newton-metres."""
        while True:
            efforts = await self._proxy.get_efforts()
            yield list(efforts.joints)
            await asyncio.sleep(_POLL_INTERVAL_S)

    @sila.ObservableProperty(errors=[RobotUnavailableError, NotSupportedInSimulationError])
    async def subscribe_motor_temperatures(self) -> sila.Stream[_Temperatures]:
        """
        Subscribe to the motor MOS temperatures in degrees Celsius, one per motor.

        Raises:
            NotSupportedInSimulationError: If the backend reports no
                temperatures, as the simulator never does.
        """
        while True:
            temperatures = await self._proxy.get_temperatures()
            if temperatures is None:
                message = "The simulator does not report motor temperatures."
                raise NotSupportedInSimulationError(message)
            yield temperatures
            await asyncio.sleep(_POLL_INTERVAL_S)

    @sila.ObservableProperty()
    async def subscribe_machine_status(self) -> sila.Stream[_MachineStatus]:
        """Subscribe to the connector-level machine state, yielding on change."""
        previous: str | None = None
        while True:
            current = self._proxy.machine_state().value
            if current != previous:
                yield current
                previous = current
            await asyncio.sleep(_POLL_INTERVAL_S)

    @sila.UnobservableProperty()
    async def is_simulating(self) -> bool:
        """Whether the connector drives i2rt's MuJoCo simulator instead of hardware."""
        return (await self._proxy.get_identity()).is_simulated


def _progress_reporter(status: sila.Status) -> "collections.abc.Callable[[float], None]":
    """
    Adapt a SiLA status object to the proxy's on_progress callback.

    Args:
        status: The executing command's status handle.

    Returns:
        A callback forwarding the completed fraction to ``status.update``.
    """

    def report(fraction: float) -> None:
        status.update(progress=fraction)

    return report
