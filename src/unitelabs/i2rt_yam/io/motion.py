"""
Interruptible point-to-point and multi-waypoint motion.

i2rt's own ``move_joints`` is a fixed 50-step loop of ``time.sleep`` with no
way to stop it once started, so interpolation is reimplemented here with a
``threading.Event`` checked every tick. Everything in this module BLOCKS the
calling thread by design: the robot proxy runs it on a dedicated worker
thread and cancels via the event — asyncio task cancellation alone cannot
stop a thread mid-``sleep``.

No validation happens here. Position, velocity, and collision gating are the
robot proxy's job (via :mod:`.safety`) before a worker thread ever starts;
these functions trust their inputs and only interpolate and command.
"""

from __future__ import annotations

import dataclasses
import time
import typing

import numpy as np

if typing.TYPE_CHECKING:
    import collections.abc
    import threading

    from ._types import JointVector


class RobotLike(typing.Protocol):
    """The slice of i2rt's robot surface that motion needs."""

    def command_joint_pos(self, joint_pos: np.ndarray) -> None:
        """Command all joints to a target position vector."""
        ...


@dataclasses.dataclass(frozen=True)
class MotionLimits:
    """Kinematic bounds and timing shared by every interpolated move."""

    max_joint_velocity: float
    """Maximum allowed speed of any single arm joint, rad/s."""

    control_dt: float = 0.005
    """Seconds between interpolation ticks; also the stop-event poll interval."""

    min_duration_s: float = 0.1
    """Floor for computed segment durations, so near-zero deltas still ramp."""

    max_gripper_velocity: float | None = None
    """
    Maximum jaw speed in normalized units per second, or None to ignore it.

    The gripper is not one of ``JointVector.joints``, so without this a segment
    that only closes the jaws has no delta to derive a duration from and falls
    through to ``min_duration_s`` -- the jaws snap shut in 0.1 s regardless of
    ``max_joint_velocity``. That is fine for a lone gripper command and bad when
    the jaws are closing onto something, where the impact can damage the load.

    Units match the command space: 1.0 is the full stroke, so 0.1 closes the
    jaws end to end in ten seconds. None preserves the historical behaviour.
    """

    def __post_init__(self) -> None:
        if self.max_joint_velocity <= 0 or self.control_dt <= 0 or self.min_duration_s <= 0:
            message = (
                f"MotionLimits values must be positive: max_joint_velocity={self.max_joint_velocity}, "
                f"control_dt={self.control_dt}, min_duration_s={self.min_duration_s}."
            )
            raise ValueError(message)
        if self.max_gripper_velocity is not None and self.max_gripper_velocity <= 0:
            message = (
                f"MotionLimits.max_gripper_velocity must be positive when set, "
                f"got {self.max_gripper_velocity}; pass None to ignore the gripper."
            )
            raise ValueError(message)


def check_within_limits(
    vector: JointVector,
    joint_limits: collections.abc.Sequence[tuple[float, float]],
) -> bool:
    """
    Check whether a configuration lies within per-joint position limits.

    Boolean counterpart to ``LimitValidator.validate_position`` for callers
    filtering candidate waypoints rather than rejecting a single command.

    Args:
        vector: The configuration to test.
        joint_limits: Six ``(lower, upper)`` pairs in radians.

    Returns:
        True when every arm joint is inside its range and the gripper value,
        when present, is inside normalized ``[0, 1]``.
    """
    within = all(lower <= value <= upper for value, (lower, upper) in zip(vector.joints, joint_limits, strict=True))
    if vector.gripper is not None:
        within = within and 0.0 <= vector.gripper <= 1.0
    return within


def segment_duration(start: JointVector, target: JointVector, limits: MotionLimits) -> float:
    """
    Compute how long a segment must take to respect the velocity limit.

    Args:
        start: The configuration the segment starts from.
        target: The configuration the segment ends at.
        limits: The motion limits to respect.

    Returns:
        The duration in seconds: the largest joint delta divided by the
        maximum joint velocity, floored at ``limits.min_duration_s``. When
        ``limits.max_gripper_velocity`` is set and both ends carry a gripper
        value, the jaw travel is bounded the same way and whichever of the two
        needs longer wins.
    """
    largest_delta = max(abs(t - s) for s, t in zip(start.joints, target.joints, strict=True))
    duration = largest_delta / limits.max_joint_velocity
    if limits.max_gripper_velocity is not None and start.gripper is not None and target.gripper is not None:
        # A grip-only segment has no joint delta at all, so without this it
        # takes min_duration_s no matter how far the jaws travel.
        duration = max(duration, abs(target.gripper - start.gripper) / limits.max_gripper_velocity)
    return max(duration, limits.min_duration_s)


def move_to(
    robot: RobotLike,
    start: JointVector,
    target: JointVector,
    duration_s: float,
    limits: MotionLimits,
    stop_event: threading.Event,
    on_progress: collections.abc.Callable[[float], object] | None = None,
) -> bool:
    """
    Linearly interpolate from ``start`` to ``target``, blocking until done.

    Time-based rather than step-counted: each tick commands the position for
    the elapsed fraction of ``duration_s``, so a slow tick loses resolution,
    never duration. The final tick commands ``target`` exactly.

    Args:
        robot: The robot to command.
        start: The configuration the move begins from, normally the live
            joint readout.
        target: The configuration to reach. A missing gripper value holds the
            gripper where ``start`` reports it.
        duration_s: Total move time in seconds.
        limits: Supplies the tick interval.
        stop_event: Set from any thread to abandon the move after the current
            tick; the last commanded position keeps holding.
        on_progress: Called every tick with the completed fraction ``[0, 1]``,
            on this (the worker) thread.

    Returns:
        True when the target was commanded; False when the stop event
        preempted the move.

    Raises:
        ValueError: If ``duration_s`` is not positive, or ``target`` commands
            a gripper that ``start`` does not report fitted.
    """
    if duration_s <= 0:
        message = f"Move duration must be positive, got {duration_s} s."
        raise ValueError(message)
    begin, end = _endpoints(start, target)
    delta = end - begin
    started_at = time.monotonic()
    while not stop_event.is_set():
        fraction = min((time.monotonic() - started_at) / duration_s, 1.0)
        # A fresh array every tick: hardware command_joint_pos clips its
        # argument in place, and SimRobot's defensive copy would mask any
        # buffer reuse until the code met a real arm.
        robot.command_joint_pos(begin + fraction * delta)
        if on_progress is not None:
            on_progress(fraction)
        if fraction >= 1.0:
            return True
        time.sleep(limits.control_dt)
    return False


def execute_path(
    robot: RobotLike,
    start: JointVector,
    waypoints: collections.abc.Sequence[JointVector],
    limits: MotionLimits,
    stop_event: threading.Event,
    on_progress: collections.abc.Callable[[float], object] | None = None,
) -> bool:
    """
    Move through waypoints in order, blocking until done or stopped.

    Each segment's duration comes from :func:`segment_duration`, so the path
    respects ``limits.max_joint_velocity`` throughout.

    Args:
        robot: The robot to command.
        start: The configuration the path begins from.
        waypoints: The configurations to pass through, in order.
        limits: Velocity limit and tick interval.
        stop_event: Set from any thread to abandon the path after the current
            tick.
        on_progress: Called every tick with the completed fraction of the
            WHOLE path, weighted by segment duration.

    Returns:
        True when the final waypoint was commanded; False when the stop event
        preempted the path.

    Raises:
        ValueError: If any waypoint commands a gripper that its predecessor
            does not report fitted.
    """
    if not waypoints:
        return True
    durations = []
    previous = start
    for waypoint in waypoints:
        durations.append(segment_duration(previous, waypoint, limits))
        previous = waypoint
    total = sum(durations)
    completed = 0.0
    previous = start
    for waypoint, duration_s in zip(waypoints, durations, strict=True):
        weight = duration_s / total
        scaled = None
        if on_progress is not None:

            def scaled(fraction: float, base: float = completed, weight: float = weight) -> None:
                on_progress(base + fraction * weight)

        if not move_to(robot, previous, waypoint, duration_s, limits, stop_event, scaled):
            return False
        completed += weight
        previous = waypoint
    return True


def _endpoints(start: JointVector, target: JointVector) -> tuple[np.ndarray, np.ndarray]:
    """
    Assemble matching command arrays for the two ends of a segment.

    The command vector is all-or-nothing in i2rt, so when a gripper is fitted
    every tick must command it too; a target without a gripper value holds
    the gripper at the start value rather than slamming it to zero.

    Args:
        start: The observed configuration the segment starts from.
        target: The commanded configuration.

    Returns:
        Equal-length ``(begin, end)`` float arrays, gripper slot last when
        one is fitted.

    Raises:
        ValueError: If ``target`` commands a gripper but ``start`` reports
            none fitted.
    """
    begin = np.array(start.to_list(), dtype=float)
    if start.gripper is None:
        if target.gripper is not None:
            message = "Target commands a gripper, but the start state reports none fitted."
            raise ValueError(message)
        return begin, np.array(target.to_list(), dtype=float)
    gripper = target.gripper if target.gripper is not None else start.gripper
    return begin, np.array([*target.joints, gripper], dtype=float)
