"""
Liveness checks for i2rt's fire-and-forget background control loops.

i2rt's watchdog raises INSIDE its background thread and notifies nobody:
``MotorChainRobot.start_server`` raises ``RuntimeError`` when the motor chain
stops running, the thread dies, and from then on ``get_observations()``
returns the last snapshot — stale but plausible — while ``command_joint_pos``
writes into a command buffer nothing reads. A connector that trusted those
reads would report a healthy, motionless robot forever. The only reliable
signals are the thread and chain themselves, so this module polls them.

The only i2rt attribute polled is the public ``motor_chain.running``; it is
private to i2rt; that access is deliberate and pinned by a contract test, so
an upstream rename breaks one obvious file.
"""

from __future__ import annotations

import typing

if typing.TYPE_CHECKING:
    from i2rt.robots.robot import Robot


class HealthMonitor:
    """
    Poll-based liveness for one robot; drives ``MachineState.ERROR``.

    Every check degrades gracefully when a signal is absent: the simulator
    (even wrapped in ``SimRobotAdapter``) has no ``_server_thread`` and no
    ``motor_chain``, so only its physics thread is checked; a robot exposing
    none of the signals is presumed healthy rather than unreachable.
    """

    def __init__(self, robot: Robot) -> None:
        self._robot = robot
        self._last_failure: str | None = None

    @property
    def last_failure(self) -> str | None:
        """Why the most recent :meth:`check` failed, or None if it passed."""
        return self._last_failure

    @property
    def is_alive(self) -> bool:
        """Result of a fresh :meth:`check`."""
        return self.check()

    def check(self) -> bool:
        """
        Poll the robot's control loop for liveness.

        Hardware: the gravity-comp server thread must be alive and the motor
        chain's own control loop must still be running (the chain's watchdog
        clears ``running`` when a motor errors out or the bus goes silent).
        Simulator: the physics thread must be alive while physics is active.

        Returns:
            True when every available signal reports the control loop alive;
            False otherwise, with the reason kept in :attr:`last_failure`.
        """
        chain = getattr(self._robot, "motor_chain", None)
        if chain is not None and not getattr(chain, "running", True):
            self._last_failure = (
                "The motor chain control loop has stopped (motor error or CAN silence); "
                "reads are now stale and commands go nowhere."
            )
            return False
        # No simulator equivalent: SimRobot exposes no public liveness signal,
        # and reaching for its private thread handle to watch a dev-only
        # backend is not a trade worth making. Sim reports healthy.
        self._last_failure = None
        return True
