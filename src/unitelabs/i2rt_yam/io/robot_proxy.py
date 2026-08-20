"""
Async facade over one i2rt robot: the single owner of the command path.

Threading model, and why it looks the way it does:

- i2rt already runs its own control thread (``MotorChainRobot.start_server``
  or the sim physics loop); this proxy lives on the asyncio event loop and
  never blocks it — every robot call crosses via ``asyncio.to_thread``.
- EXCEPT motion. An interpolated move ticks every ``control_dt`` (5 ms); a
  ``to_thread`` hop per tick would drown in scheduling jitter, and asyncio
  task cancellation cannot stop a thread mid-``sleep``. So each move runs on
  ONE dedicated worker thread executing :func:`.motion.move_to`, preempted
  through a ``threading.Event`` that :meth:`RobotProxy.halt`,
  :meth:`RobotProxy.emergency_stop`, and task cancellation all set.
- Command and observation paths are split: writes serialize behind an
  ``asyncio.Lock`` held for a move's whole duration, while reads go straight
  to ``get_observations()`` (guarded only by i2rt's own state lock), so
  observable properties keep streaming during a move.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import threading
import time
import typing

import numpy as np

from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType

from . import motion
from ._errors import (
    InvalidGainsError,
    CollisionDetectedError,
    GripperNotAttachedError,
    RobotUnavailableError,
    TorqueReleasedError,
    VelocityLimitError,
    TorqueReleaseNotAllowedError,
    YamError,
)
from ._types import ControlGains, JointVector, MachineState, RobotIdentity
from .health import HealthMonitor
from .safety import CollisionChecker, LimitValidator
from .simulator_compat import SimRobotAdapter

if typing.TYPE_CHECKING:
    import collections.abc

    from i2rt.robots.robot import Robot

logger = logging.getLogger(__name__)

_JOIN_TIMEOUT_S = 2.0

_HANDSHAKE_ATTEMPTS = 3
"""Motor-handshake tries before giving up. The gs_usb backend drops frames."""

_HANDSHAKE_RETRY_DELAY_S = 1.0
"""Pause between handshake attempts, letting the bus settle."""

_SHUTDOWN_SETTLE_S = 0.2
"""Pause after stopping the control loop, so the frame in flight completes."""

_PREFLIGHT_ROUNDS = 3
"""Ping rounds unioned before calling a motor silent."""

_ARM_JOINTS = 6
"""Motors in the arm itself; a fitted gripper adds one more."""
"""How long to wait for the motion worker after setting its stop event.

One tick suffices in theory; the margin covers a tick stalled on a slow
``command_joint_pos`` (CAN retries on hardware, ``mj_forward`` in sim).
"""


class RobotProxyConfig(typing.Protocol):
    """
    The configuration attributes the proxy reads, duck-typed.

    A Protocol rather than the connector's real config class because the io
    layer must not import ``unitelabs`` (circular import); any object with
    these attributes works.
    """

    use_simulator: bool
    can_channel: str
    can_bustype: str
    arm_type: str
    gripper_type: str
    ee_site: str
    zero_gravity_mode: bool
    enable_auto_recovery: bool
    collision_checking: bool
    max_joint_velocity: float
    use_coulomb_friction: bool
    home_position: collections.abc.Sequence[float] | None
    default_move_duration_s: float
    control_dt: float
    allow_torque_release: bool
    gripper_limits_override: collections.abc.Sequence[float] | None


class RobotProxy:
    """
    Owns one robot: lifecycle, gated commands, and lock-free state reads.

    Build via :meth:`create`; the constructor only wires already-built parts
    together. Not safe to share across event loops: all mutable state is
    touched from the loop that created the proxy (the motion worker thread
    only ever signals back through ``call_soon_threadsafe``).
    """

    def __init__(
        self,
        robot: Robot,
        identity: RobotIdentity,
        startup_gains: ControlGains,
        validator: LimitValidator,
        collision_checker: CollisionChecker | None,
        health: HealthMonitor,
        limits: motion.MotionLimits,
        *,
        allow_torque_release: bool,
        initially_relaxed: bool,
    ) -> None:
        self._robot = robot
        self._identity = identity
        self._startup_gains = startup_gains
        self._validator = validator
        self._collision_checker = collision_checker
        self._health = health
        self._limits = limits
        self._allow_torque_release = allow_torque_release
        self._closed = False
        self._state = MachineState.RELAXED if initially_relaxed else MachineState.IDLE
        # Incremented by every emergency_stop. A command that began before the
        # stop must not write _state afterwards: emergency_stop deliberately
        # bypasses the command lock to preempt, so its latch would otherwise be
        # overwritten by the in-flight command's own completion write, leaving
        # a limp arm reporting IDLE and accepting moves that do nothing.
        self._estop_generation = 0
        # Incremented by every halt. A move that was queued on the command
        # lock when the operator halted must not start once the lock frees:
        # the arm would stop and then take off again.
        self._halt_generation = 0
        self._move_thread: threading.Thread | None = None
        self._move_stop = threading.Event()
        self._command_lock = asyncio.Lock()

    @classmethod
    async def create(cls, config: RobotProxyConfig) -> RobotProxy:
        """
        Build the robot, snapshot its gains, and wire the safety gates.

        Runs the whole blocking construction (CAN handshake or MuJoCo model
        compile) off the event loop.

        Args:
            config: Any object with the :class:`RobotProxyConfig` attributes.
                ``can_bustype`` is accepted but unused: i2rt derives the bus
                type from the channel name (``"can" in channel`` selects
                socketcan) and offers no way to pass it through.

        Returns:
            A ready proxy, in ``RELAXED`` state when ``zero_gravity_mode``
            else ``IDLE``.

        Raises:
            RobotUnavailableError: If the robot cannot be constructed —
                unknown arm/gripper name, CAN bus absent, motors silent, or
                the model XML unreadable.
        """

        def preflight(expected: int, rounds: int = _PREFLIGHT_ROUNDS) -> None:
            """
            Ping each motor before the handshake, so a silent one is named.

            ``get_yam_robot`` reports the first motor that fails to answer,
            which on a lossy bus is whichever frame happened to drop rather
            than whichever motor is actually dead. Pinging every id and taking
            the union across rounds separates the two: a motor that answers
            even once is present, so anything still missing is genuinely
            silent and worth naming in the error.

            Diagnostic only -- the handshake remains the gate. A failure to run
            the check at all is logged and ignored rather than blocking
            startup on the diagnostic itself.

            Args:
                expected: How many motors the chain should have.
                rounds: How many ping rounds to union before concluding.
            """
            from i2rt.motor_drivers.dm_driver import ControlMode, DMSingleMotorCanInterface, MotorType

            ids = list(range(1, expected + 1))
            seen: set[int] = set()
            try:
                interface = DMSingleMotorCanInterface(
                    channel=config.can_channel, bustype="socketcan", control_mode=ControlMode.MIT
                )
            except Exception as error:  # noqa: BLE001 - the handshake reports the real failure
                logger.warning("Motor pre-flight could not open %s: %s", config.can_channel, error)
                return
            try:
                for _ in range(rounds):
                    for motor_id in ids:
                        try:
                            interface.motor_on(motor_id, MotorType.DM4310)
                            interface.motor_off(motor_id)
                            seen.add(motor_id)
                        except Exception:  # noqa: BLE001 - a silent motor is the signal
                            continue
                    if len(seen) == expected:
                        break
            finally:
                with contextlib.suppress(Exception):
                    interface.close()

            missing = sorted(set(ids) - seen)
            if missing:
                logger.error(
                    "Motor pre-flight: no response from motor(s) %s after %d rounds; "
                    "startup will fail unless the bus recovers",
                    missing,
                    rounds,
                )
            else:
                logger.info("Motor pre-flight: all %d motors responded", expected)

        def connect(arm_type: ArmType, gripper_type: GripperType, attempts: int = _HANDSHAKE_ATTEMPTS) -> Robot:
            """
            Build the robot, retrying the motor handshake on transient failures.

            ``get_yam_robot`` fails fast: a single unanswered motor during
            ``DMChainCanInterface._motor_on`` aborts construction with an
            ``AssertionError``. On the macOS gs_usb backend frames drop often
            enough that this fires on a healthy arm, naming a different motor
            each time, so one attempt cannot distinguish a lossy bus from an
            absent motor. Retrying can: a genuinely dead motor fails on the
            same id every attempt, and the final error still names it.

            Args:
                arm_type: The arm to build.
                gripper_type: The gripper to build.
                attempts: How many times to try before giving up.

            Returns:
                The constructed robot.

            Raises:
                AssertionError: If every attempt fails; re-raised from the last.
            """
            override = config.gripper_limits_override
            for attempt in range(1, attempts + 1):
                try:
                    return get_yam_robot(
                        channel=config.can_channel,
                        arm_type=arm_type,
                        gripper_type=gripper_type,
                        zero_gravity_mode=config.zero_gravity_mode,
                        gripper_limits_override=None if override is None else np.asarray(override, dtype=float),
                        sim=config.use_simulator,
                        enable_auto_recovery=config.enable_auto_recovery,
                        use_coulomb_friction=config.use_coulomb_friction,
                    )
                except AssertionError as error:
                    if attempt == attempts:
                        raise
                    logger.warning("Motor handshake attempt %d/%d failed (%s); retrying", attempt, attempts, error)
                    time.sleep(_HANDSHAKE_RETRY_DELAY_S)
            raise AssertionError  # unreachable; the loop either returns or re-raises

        def build() -> tuple[Robot, LimitValidator, CollisionChecker | None]:
            arm_type = ArmType.from_string_name(config.arm_type)
            gripper_type = GripperType.from_string_name(config.gripper_type)
            if not config.use_simulator:
                preflight(_ARM_JOINTS + (0 if gripper_type is GripperType.NO_GRIPPER else 1))
            robot: Robot = connect(arm_type, gripper_type)
            if config.use_simulator:
                robot = SimRobotAdapter(robot, arm_type=arm_type, gripper_type=gripper_type)
            else:
                # Torque clipping is deliberately left at i2rt's default (inf).
                # get_yam_robot will not thread clip_motor_torque through, and
                # honoring it would mean writing a private attribute; the
                # velocity limit in safety.LimitValidator is the real
                # protection against a violent command, so the clip is
                # redundant rather than missing.
                # Temperatures only appear in get_observations() behind this
                # public flag, which get_yam_robot leaves at its False default.
                robot.temp_record_flag = True
            validator = LimitValidator.from_robot(robot, config.max_joint_velocity)
            checker = CollisionChecker.from_robot(robot) if config.collision_checking else None
            return robot, validator, checker

        try:
            robot, validator, checker = await asyncio.to_thread(build)
        except Exception as error:
            message = f"Robot startup failed: {error}"
            raise RobotUnavailableError(message) from error

        info = robot.get_robot_info()
        gripper_index = info.get("gripper_index")
        gripper_limits = info.get("gripper_limits")
        identity = RobotIdentity(
            arm_type=_enum_name(info.get("arm_type", config.arm_type)),
            gripper_type=_enum_name(info.get("gripper_type", config.gripper_type)),
            degrees_of_freedom=int(robot.num_dofs()),
            gripper_index=None if gripper_index is None else int(gripper_index),
            joint_limits=validator.joint_limits,
            gripper_limits=None if gripper_limits is None else (float(gripper_limits[0]), float(gripper_limits[1])),
            is_simulated=bool(info.get("sim", False)),
        )
        startup_gains = ControlGains(
            kp=tuple(float(value) for value in info["kp"]),
            kd=tuple(float(value) for value in info["kd"]),
        )
        return cls(
            robot,
            identity,
            startup_gains,
            validator,
            checker,
            HealthMonitor(robot),
            motion.MotionLimits(max_joint_velocity=config.max_joint_velocity, control_dt=config.control_dt),
            allow_torque_release=config.allow_torque_release,
            initially_relaxed=config.zero_gravity_mode,
        )

    async def close(self) -> None:
        """
        Stop any move and shut the robot down; idempotent.

        Raises:
            RobotUnavailableError: If shutdown itself failed. The CAN bus is
                released regardless: ``MotorChainRobot.close`` guards
                ``motor_chain.close()`` with try/finally, and this method
                retries the chain directly if ``close()`` died before
                reaching it.
        """
        if self._closed:
            return
        self._closed = True
        await self._preempt_move()
        await asyncio.to_thread(self._disable_motors)
        try:
            await asyncio.to_thread(self._robot.close)
        except Exception as error:
            chain = getattr(self._robot, "motor_chain", None)
            if chain is not None:
                with contextlib.suppress(Exception):
                    await asyncio.to_thread(chain.close)
            message = f"Robot shutdown failed: {error}"
            raise RobotUnavailableError(message) from error

    def _disable_motors(self) -> None:
        """
        Stop the control loop and disable each motor before the bus closes.

        ``DMChainCanInterface.close()`` clears ``running`` and closes the CAN
        bus in the same breath without joining its control thread. That thread
        is typically mid-``_set_commands``, so the bus disappears under an
        in-flight transaction and ``set_control`` burns its retries before the
        thread dies. Nothing calls ``motor_off`` either, leaving the motors
        enabled and uncommanded until their 400 ms timeout drops them to
        damping -- the state the next startup's ``_motor_on`` must recover
        from, and a plausible contributor to a flaky handshake.

        So the loop is asked to stop, given a moment to finish its frame, and
        each motor is disabled while the bus is still open.

        Best-effort throughout: shutdown must release the bus even if this
        fails, so every error is logged rather than raised. Simulated robots
        have no motor chain and are skipped.
        """
        chain = getattr(self._robot, "motor_chain", None)
        if chain is None:
            return
        try:
            chain.running = False
            time.sleep(_SHUTDOWN_SETTLE_S)
            for motor_id, _ in chain.motor_list:
                chain.motor_interface.motor_off(motor_id)
        except Exception as error:  # noqa: BLE001 - shutdown continues regardless
            logger.warning("Could not disable motors cleanly before closing: %s", error)

    async def get_state(self) -> JointVector:
        """
        Read the current joint positions.

        Returns:
            Arm joints in radians plus the normalized gripper opening.

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead (in which case the reading would be stale, not wrong).
        """
        return _vector_from(await self._observe(), "pos")

    async def get_velocities(self) -> JointVector:
        """
        Read the current joint velocities.

        Returns:
            Arm joint velocities in rad/s plus the gripper velocity in
            normalized units per second.

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead.
        """
        return _vector_from(await self._observe(), "vel")

    async def get_efforts(self) -> JointVector:
        """
        Read the current joint efforts.

        Returns:
            Arm joint torques in Nm plus the gripper motor effort.

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead.
        """
        return _vector_from(await self._observe(), "eff")

    async def get_temperatures(self) -> list[float] | None:
        """
        Read the motor MOS temperatures, where the backend reports them.

        Returns:
            One value in °C per motor on hardware, or ``None`` in simulation
            (``SimRobot.get_observations`` never includes temperatures).

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead.
        """
        temperatures = (await self._observe()).get("temp_mos")
        return None if temperatures is None else [float(value) for value in temperatures]

    async def get_identity(self) -> RobotIdentity:
        """
        Describe the attached robot.

        Returns:
            The identity captured at startup; static for the proxy's life.
        """
        return self._identity

    def machine_state(self) -> MachineState:
        """
        Report the connector-level state, re-deriving liveness on every call.

        Returns:
            ``ERROR`` when closed or the control loop is dead — checked
            first, because a dead loop makes every other answer a lie —
            otherwise ``TORQUE_RELEASED``, ``MOVING`` while the worker
            thread lives, or the last settled state.
        """
        if self._closed or not self._health.check():
            return MachineState.ERROR
        if self._state is MachineState.TORQUE_RELEASED:
            return self._state
        thread = self._move_thread
        if thread is not None and thread.is_alive():
            return MachineState.MOVING
        return self._state

    async def command(self, target: JointVector) -> None:
        """
        Issue a single validated position command (no interpolation).

        The robot's PD loop pulls toward the target at whatever speed its
        gains produce, so this is for small corrections; use
        :meth:`run_move` for anything far from the current pose.

        Args:
            target: The configuration to command. A missing gripper value
                holds the gripper where it is.

        Raises:
            RobotUnavailableError: If the proxy is closed, the control loop
                is dead, or i2rt rejected the command.
            TorqueReleasedError: If the arm is limp after an emergency stop.
            JointLimitError: If the target is outside the modeled range.
            CollisionDetectedError: If the target is in self-collision.
            GripperNotAttachedError: If the target commands a gripper on a
                robot built without one.
        """
        async with self._command_lock:
            self._require_motion_allowed()
            generation = self._estop_generation
            _, target = await self._preflight(target)
            # Re-check: _preflight awaited, and emergency_stop bypasses this
            # lock precisely so it can land mid-command.
            self._require_motion_allowed()
            if generation != self._estop_generation:
                message = "An emergency stop occurred while this command was validating; call recover() first."
                raise TorqueReleasedError(message)
            try:
                await asyncio.to_thread(self._robot.command_joint_pos, np.array(target.to_list(), dtype=float))
            except Exception as error:
                raise _map_error(error) from error
            self._state = MachineState.IDLE

    async def run_move(
        self,
        target: JointVector,
        duration: float,
        on_progress: collections.abc.Callable[[float], object] | None,
    ) -> None:
        """
        Interpolate to ``target`` over ``duration`` seconds on a worker thread.

        Holds the command lock for the whole move; state reads keep flowing
        (they never take that lock). Preempted by :meth:`halt`,
        :meth:`emergency_stop`, :meth:`relax`, or cancellation of the
        awaiting task — a preempted move returns normally with progress
        short of 1.0.

        Args:
            target: The configuration to reach. A missing gripper value holds
                the gripper where it is.
            duration: Total move time in seconds.
            on_progress: Called on the event loop with the completed fraction
                ``[0, 1]``, throttled to whole-percent steps.

        Raises:
            RobotUnavailableError: If the proxy is closed, the control loop
                is dead, or i2rt rejected a command mid-move.
            TorqueReleasedError: If the arm is limp after an emergency stop.
            JointLimitError: If the target is outside the modeled range.
            VelocityLimitError: If ``duration`` is not positive or implies a
                joint speed above the configured maximum.
            CollisionDetectedError: If the target is in self-collision.
            GripperNotAttachedError: If the target commands a gripper on a
                robot built without one.
        """
        halted_at = self._halt_generation
        async with self._command_lock:
            self._require_motion_allowed()
            # A halt issued while this move waited on the lock was meant to
            # stop the arm, not to stop it and let the next queued move start.
            if self._halt_generation != halted_at:
                message = "A halt was issued while this move was queued; it will not start."
                raise RobotUnavailableError(message)
            generation = self._estop_generation
            start, target = await self._preflight(target, duration=duration)

            loop = asyncio.get_running_loop()
            done = asyncio.Event()
            outcome: dict[str, object] = {}
            stop = threading.Event()

            progress: collections.abc.Callable[[float], object] | None = None
            if on_progress is not None:
                last_reported = -1.0

                def progress(fraction: float) -> None:
                    # Runs on the worker thread every 5 ms tick; throttle so
                    # the event loop is not flooded with 200 callbacks/s.
                    nonlocal last_reported
                    if fraction - last_reported >= 0.01 or fraction >= 1.0:
                        last_reported = fraction
                        loop.call_soon_threadsafe(on_progress, fraction)

            def worker() -> None:
                try:
                    outcome["completed"] = motion.move_to(
                        self._robot, start, target, duration, self._limits, stop, progress
                    )
                except Exception as error:  # noqa: BLE001 - thread boundary; re-raised typed on the loop below
                    outcome["error"] = error
                finally:
                    loop.call_soon_threadsafe(done.set)

            # Re-check after the preflight awaits: emergency_stop bypasses this
            # lock, so the arm may have been released while we were validating.
            self._require_motion_allowed()
            if generation != self._estop_generation:
                message = "An emergency stop occurred while this move was validating; call recover() first."
                raise TorqueReleasedError(message)

            thread = threading.Thread(target=worker, name="yam-motion", daemon=True)
            self._move_stop = stop
            self._move_thread = thread
            self._set_state(MachineState.MOVING, generation)
            thread.start()
            try:
                await done.wait()
            except asyncio.CancelledError:
                # Cancelling this task does NOT stop the thread; the event does.
                stop.set()
                raise
            finally:
                if self._state is MachineState.MOVING:
                    self._set_state(MachineState.IDLE, generation)
            error = outcome.get("error")
            if isinstance(error, BaseException):
                raise _map_error(error) from error

    async def run_path(
        self,
        waypoints: collections.abc.Sequence[JointVector],
        on_progress: collections.abc.Callable[[float], object] | None = None,
    ) -> None:
        """
        Move through a sequence of waypoints as one cancellable operation.

        Segment durations are derived from the configured velocity limit, so
        the whole path travels at a known speed rather than at whatever the
        caller guessed.

        Every waypoint, and the swept path between each consecutive pair, is
        validated **before the arm moves at all**. A bad step in the middle of
        a transfer therefore fails with the arm still stationary, rather than
        halfway between two instruments -- which is the property that makes a
        taught path safe to trigger remotely.

        Args:
            waypoints: The configurations to visit, in order, starting from
                wherever the arm currently is.
            on_progress: Called with 0.0-1.0 across the whole path, weighted by
                segment duration.

        Raises:
            RobotUnavailableError: If the proxy is closed, the control loop is
                dead, or a halt was issued while this path was queued.
            TorqueReleasedError: If the arm is limp after an emergency stop.
            JointLimitError: If any waypoint is outside the modeled range.
            VelocityLimitError: If the path is empty.
            CollisionDetectedError: If any waypoint, or any interpolated point
                between consecutive waypoints, is in self-collision.
            GripperNotAttachedError: If a waypoint commands an absent gripper.
        """
        if not waypoints:
            message = "A path needs at least one waypoint."
            raise VelocityLimitError(message)

        halted_at = self._halt_generation
        async with self._command_lock:
            self._require_motion_allowed()
            if self._halt_generation != halted_at:
                message = "A halt was issued while this path was queued; it will not start."
                raise RobotUnavailableError(message)
            generation = self._estop_generation

            # Validate the entire path from the live pose before issuing a
            # single setpoint. _preflight also fills each absent gripper value.
            start = _vector_from(await asyncio.to_thread(self._robot.get_observations), "pos")
            resolved: list[JointVector] = []
            previous = start
            for index, waypoint in enumerate(waypoints):
                # Position/collision/gripper only: _preflight measures velocity
                # from the LIVE pose, which is the wrong origin for every
                # segment after the first. Pacing is handled instead by
                # segment_duration, which derives a duration that respects the
                # limit by construction.
                _, checked = await self._preflight(waypoint)
                if self._collision_checker is not None:
                    colliding = await asyncio.to_thread(self._collision_checker.path_collides, previous, checked)
                    if colliding is not None:
                        self._state = MachineState.COLLISION_BLOCKED
                        message = (
                            f"Segment {index + 1} of the path would put the arm in self-collision "
                            f"(bench and labware are NOT checked): {[round(v, 4) for v in colliding.joints]}"
                        )
                        raise CollisionDetectedError(message)
                resolved.append(checked)
                previous = checked

            self._require_motion_allowed()
            if generation != self._estop_generation:
                message = "An emergency stop occurred while this path was validating; call recover() first."
                raise TorqueReleasedError(message)

            loop = asyncio.get_running_loop()
            done = asyncio.Event()
            outcome: dict[str, object] = {}
            stop = threading.Event()

            progress: collections.abc.Callable[[float], object] | None = None
            if on_progress is not None:
                last_reported = -1.0

                def progress(fraction: float) -> None:
                    # Clamped: per-segment weights are summed, so float error
                    # can carry the total a hair past 1.0 and a client may
                    # reasonably reject an out-of-range progress value.
                    nonlocal last_reported
                    bounded = min(1.0, max(0.0, fraction))
                    if bounded - last_reported >= 0.01 or bounded >= 1.0:
                        last_reported = bounded
                        loop.call_soon_threadsafe(on_progress, bounded)

            def worker() -> None:
                try:
                    outcome["completed"] = motion.execute_path(
                        self._robot, start, resolved, self._limits, stop, progress
                    )
                except Exception as error:  # noqa: BLE001 - thread boundary; re-raised typed on the loop below
                    outcome["error"] = error
                finally:
                    loop.call_soon_threadsafe(done.set)

            thread = threading.Thread(target=worker, name="yam-path", daemon=True)
            self._move_stop = stop
            self._move_thread = thread
            self._set_state(MachineState.MOVING, generation)
            thread.start()
            try:
                await done.wait()
            except asyncio.CancelledError:
                stop.set()
                raise
            finally:
                if self._state is MachineState.MOVING:
                    self._set_state(MachineState.IDLE, generation)
            error = outcome.get("error")
            if isinstance(error, BaseException):
                raise _map_error(error) from error
            if on_progress is not None and outcome.get("completed"):
                # execute_path sums per-segment weights, so the last tick can
                # land a hair under 1.0 and be swallowed by the throttle -- a
                # client watching progress would never see the path finish.
                # Safe to emit here: done.set() is queued after every progress
                # callback, so all of them have already run.
                on_progress(1.0)

    async def halt(self) -> None:
        """
        Preempt any running move and hold the arm where it is.

        Does not take the command lock — a halt that queued behind the move
        it is meant to stop would be useless. If no move is running this is
        a no-op, so halting a relaxed arm does not stiffen it.
        """
        self._halt_generation += 1
        preempted = await self._preempt_move()
        if preempted and not self._closed and self._state is not MachineState.TORQUE_RELEASED:
            current = _vector_from(await asyncio.to_thread(self._robot.get_observations), "pos")
            await asyncio.to_thread(self._robot.command_joint_pos, np.array(current.to_list(), dtype=float))
            self._state = MachineState.IDLE

    async def relax(self) -> None:
        """
        Enter gravity-comp idle so the arm can be guided by hand.

        Preempts a running move first, then waits for the command lock so
        the move's bookkeeping settles before the state changes.

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead.
            TorqueReleasedError: If the arm is limp after an emergency stop —
                gravity-comp idle would look identical while leaving the
                gains zeroed, so recovery must be explicit.
        """
        self._ensure_available()
        if self._state is MachineState.TORQUE_RELEASED:
            message = "The arm is torque-released; call recover() before relaxing."
            raise TorqueReleasedError(message)
        await self._preempt_move()
        async with self._command_lock:
            await asyncio.to_thread(self._robot.enter_gravity_comp_idle)
            self._state = MachineState.RELAXED

    async def emergency_stop(self) -> None:
        """
        Release all holding torque immediately (the arm may sag under gravity).

        Bypasses the command lock: an emergency stop that queued behind a
        running move would defeat its purpose. i2rt's ``zero_torque_mode``
        persistently zeroes the control gains, so afterwards every motion
        command raises :class:`TorqueReleasedError` rather than silently
        appearing to succeed while doing nothing; :meth:`recover` restores
        the startup gains.

        Raises:
            TorqueReleaseNotAllowedError: If ``allow_torque_release`` is
                disabled for this deployment.
            RobotUnavailableError: If the proxy is closed, or i2rt rejected
                the mode change.
        """
        if not self._allow_torque_release:
            message = (
                "Emergency stop releases holding torque and the arm drops under gravity; "
                "allow_torque_release is disabled for this deployment."
            )
            raise TorqueReleaseNotAllowedError(message)
        if self._closed:
            message = "The robot connection has been closed."
            raise RobotUnavailableError(message)
        await self._preempt_move()
        # Bump first: any command already in flight will fail its post-await
        # re-check and refuse to write state or issue setpoints.
        self._estop_generation += 1
        # State first: any command interleaving with the awaited mode change
        # must already see TORQUE_RELEASED.
        self._state = MachineState.TORQUE_RELEASED
        try:
            await asyncio.to_thread(self._robot.zero_torque_mode)
        except Exception as error:
            raise _map_error(error) from error

    async def recover(self) -> None:
        """
        Restore the startup gains and return to gravity-comp idle.

        The counterpart to :meth:`emergency_stop`: ``zero_torque_mode``
        zeroes ``_kp``/``_kd`` persistently, and this is the only path that
        puts the snapshot taken at startup back.

        Raises:
            RobotUnavailableError: If the proxy is closed, the control loop
                is dead, or i2rt rejected the restore.
        """
        self._ensure_available()
        async with self._command_lock:

            def restore() -> None:
                self._robot.update_kp_kd(
                    np.array(self._startup_gains.kp, dtype=float),
                    np.array(self._startup_gains.kd, dtype=float),
                )
                self._robot.enter_gravity_comp_idle()

            try:
                await asyncio.to_thread(restore)
            except Exception as error:
                raise _map_error(error) from error
            self._state = MachineState.RELAXED

    async def set_gains(
        self,
        kp: collections.abc.Sequence[float],
        kd: collections.abc.Sequence[float],
    ) -> None:
        """
        Replace the live control gains (until :meth:`recover` restores startup's).

        Args:
            kp: Proportional gains, one per degree of freedom (gripper last).
            kd: Derivative gains, one per degree of freedom.

        Raises:
            InvalidGainsError: If either sequence has the wrong length or a negative
                value.
            RobotUnavailableError: If the proxy is closed, the control loop
                is dead, or i2rt rejected the gains.
            TorqueReleasedError: If the arm is torque-released — new gains
                would half-recover it without re-entering gravity-comp idle.
        """
        degrees = self._identity.degrees_of_freedom
        if len(kp) != degrees or len(kd) != degrees:
            message = f"Expected {degrees} gains per array, got kp of {len(kp)} and kd of {len(kd)}."
            raise InvalidGainsError(message)
        if any(value < 0 for value in (*kp, *kd)):
            message = "Control gains must be non-negative."
            raise InvalidGainsError(message)
        # `nan < 0` is False, so NaN slips past the sign check and is then
        # stamped onto every subsequent command_joint_pos as a motor torque.
        if not all(math.isfinite(value) for value in (*kp, *kd)):
            message = "Control gains must be finite."
            raise InvalidGainsError(message)
        self._require_motion_allowed()
        async with self._command_lock:
            try:
                await asyncio.to_thread(
                    self._robot.update_kp_kd,
                    np.asarray(kp, dtype=float),
                    np.asarray(kd, dtype=float),
                )
            except Exception as error:
                raise _map_error(error) from error

    async def _observe(self) -> dict[str, np.ndarray]:
        """
        Fetch a fresh observation snapshot, refusing stale data.

        Returns:
            i2rt's observation dict.

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead.
        """
        self._ensure_available()
        return await asyncio.to_thread(self._robot.get_observations)

    async def _preflight(
        self,
        target: JointVector,
        duration: float | None = None,
    ) -> tuple[JointVector, JointVector]:
        """
        Validate a command target and fill its gripper slot.

        Args:
            target: The commanded configuration.
            duration: When given, also validate the implied joint speed.

        Returns:
            ``(start, target)``: the live configuration and the target with a
            missing gripper value replaced by the current opening (the i2rt
            command vector is all-or-nothing, so the gripper must be
            commanded somewhere every time).

        Raises:
            GripperNotAttachedError: If the target commands a gripper on a
                robot built without one.
            JointLimitError: If the target is outside the modeled range.
            VelocityLimitError: If the implied joint speed is too high.
            CollisionDetectedError: If the target is in self-collision.
        """
        start = _vector_from(await asyncio.to_thread(self._robot.get_observations), "pos")
        if target.gripper is not None and self._identity.gripper_index is None:
            message = "The target commands a gripper, but this robot was built without one."
            raise GripperNotAttachedError(message)
        if target.gripper is None and start.gripper is not None:
            # Clamp the carried value: the observed opening drifts epsilon
            # outside [0, 1] (sim physics; hardware at a calibration end), and
            # a hold-in-place must not fail validation for a reading the
            # client never commanded.
            target = JointVector(joints=target.joints, gripper=min(max(start.gripper, 0.0), 1.0))
        self._validator.validate_position(target)
        if duration is not None:
            self._validator.validate_velocity(start, target, duration)
        if self._collision_checker is not None:
            # Sweep the whole interpolated path, not just the target. The
            # collision-free set is not convex, so two clear endpoints can be
            # joined by a line that drives the arm through itself -- and the
            # motion layer interpolates linearly between exactly these two
            # configurations.
            colliding = await asyncio.to_thread(self._collision_checker.path_collides, start, target)
            if colliding is not None:
                self._state = MachineState.COLLISION_BLOCKED
                where = "the target" if colliding.joints == target.joints else "a configuration on the path to it"
                message = (
                    f"The move would put the arm in self-collision at {where} "
                    f"(bench and labware are NOT checked): {[round(v, 4) for v in colliding.joints]}"
                )
                raise CollisionDetectedError(message)
        return start, target

    async def _preempt_move(self) -> bool:
        """
        Stop the motion worker, if one is running, and wait for it to exit.

        Returns:
            True when a live move was actually preempted.
        """
        self._move_stop.set()
        thread = self._move_thread
        if thread is not None and thread.is_alive():
            await asyncio.to_thread(thread.join, _JOIN_TIMEOUT_S)
            return True
        return False

    def _ensure_available(self) -> None:
        """
        Refuse to proceed when reads would be stale or commands ignored.

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead.
        """
        if self._closed:
            message = "The robot connection has been closed."
            raise RobotUnavailableError(message)
        if not self._health.check():
            message = f"The robot control loop is not running: {self._health.last_failure}"
            raise RobotUnavailableError(message)

    def _set_state(self, state: MachineState, generation: int) -> None:
        """
        Write ``_state`` unless an emergency stop intervened.

        Args:
            state: The state to record.
            generation: The e-stop generation observed when the operation
                started. A mismatch means the arm was released mid-flight and
                the caller's view of the world is stale.
        """
        if generation != self._estop_generation or self._state is MachineState.TORQUE_RELEASED:
            return
        self._state = state

    def _require_motion_allowed(self) -> None:
        """
        Gate every torque-producing command on availability and torque state.

        Raises:
            RobotUnavailableError: If the proxy is closed or the control loop
                is dead.
            TorqueReleasedError: If the arm is limp after an emergency stop —
                i2rt zeroed the gains, so the command would otherwise appear
                to succeed and move nothing.
        """
        self._ensure_available()
        if self._state is MachineState.TORQUE_RELEASED:
            message = "The arm is torque-released after an emergency stop; call recover() before commanding motion."
            raise TorqueReleasedError(message)


def _vector_from(observations: dict[str, np.ndarray], field: str) -> JointVector:
    """
    Assemble a :class:`JointVector` from one observation field.

    ``get_observations()`` splits the arm (``joint_*``, six values) from the
    gripper (``gripper_*``, one value) — and is the ONLY safe read:
    ``get_joint_state()`` is a Protocol stub on hardware that silently
    returns ``None``.

    Args:
        observations: The dict from ``get_observations()``.
        field: One of ``pos``, ``vel``, ``eff``.

    Returns:
        The assembled vector; float extraction copies, so no live i2rt
        buffer leaks out.
    """
    joints = tuple(float(value) for value in observations[f"joint_{field}"])
    gripper_values = observations.get(f"gripper_{field}")
    gripper = None if gripper_values is None else float(np.asarray(gripper_values).reshape(-1)[0])
    if gripper is not None and field == "pos":
        # The reported opening is the inverse of a linear calibration map, so it is
        # normalized [0, 1] by definition -- but the physics reports e.g. -6.3e-9 at
        # the closed stop, and hardware can read fractionally past a calibration end.
        # Left unclamped, reading the state and commanding it straight back is
        # rejected by validate_position, which is exactly what halt() does. Clamp
        # here rather than loosening the validator: a genuinely out-of-range value
        # a *client* sends is still an error worth raising.
        gripper = min(1.0, max(0.0, gripper))
    return JointVector(joints=joints, gripper=gripper)


def _map_error(error: BaseException) -> YamError:
    """
    Translate an i2rt failure into this connector's typed errors.

    Args:
        error: Whatever the i2rt call raised — bare ``RuntimeError``,
            ``ValueError``, or ``AssertionError`` in the pinned fork.

    Returns:
        The error unchanged when already typed, else wrapped as
        :class:`RobotUnavailableError`.
    """
    if isinstance(error, YamError):
        return error
    message = f"The robot rejected the command: {error}"
    return RobotUnavailableError(message)


def _enum_name(value: object) -> str:
    """
    Flatten i2rt's ``ArmType``/``GripperType`` enums (or a plain string) to text.

    Args:
        value: An enum member or string.

    Returns:
        The enum's ``value`` string, or ``str(value)``.
    """
    return str(getattr(value, "value", value))
