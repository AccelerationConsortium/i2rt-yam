"""
Typed errors for the io layer.

``i2rt`` signals failure with bare ``RuntimeError``/``ValueError``/``assert``.
SiLA needs declared error types, so every failure the connector can produce is
translated into one of these before it leaves the io layer. The feature layer
lists them in ``errors=[...]`` so they appear in the SiLA feature definition.
"""


class YamError(Exception):
    """Base class for every error raised by this connector."""


class RobotUnavailableError(YamError):
    """
    The robot is not connected, or its control thread has died.

    i2rt's watchdog raises inside its own background thread, so a dead control
    loop is otherwise invisible: reads keep returning stale-but-plausible data
    while commands go nowhere.
    """


class NotHomedError(YamError):
    """The arm has not been homed since startup, so motion is refused."""


class JointLimitError(YamError):
    """
    A commanded joint position lies outside the robot's modeled range.

    i2rt would silently clip such a command. For a SiLA client, moving somewhere
    other than commanded is worse than a defined error, so we reject up front.
    """


class VelocityLimitError(YamError):
    """
    A requested move would exceed the configured maximum joint velocity.

    Nothing in i2rt rate-limits the arm, so this check is the connector's own.
    """


class CollisionDetectedError(YamError):
    """
    The requested pose would put the arm in self-collision.

    Self-collision only: contacts with the ground plane and between adjacent
    links are ignored, so this does not protect against the bench or labware.
    """


class InverseKinematicsFailedError(YamError):
    """The IK solver did not converge on a reachable joint configuration."""


class TorqueReleasedError(YamError):
    """
    The arm is limp after an emergency stop and must be recovered first.

    ``zero_torque_mode()`` persistently zeroes the control gains, so subsequent
    motion commands would silently do nothing. ``Recover`` restores them.
    """


class TorqueReleaseNotAllowedError(YamError):
    """
    Emergency stop was requested but ``allow_torque_release`` is disabled.

    Releasing torque drops the arm under gravity, so it is opt-in per deployment.
    """


class InvalidGainsError(YamError):
    """
    Control gains were the wrong length or negative.

    A bare ``ValueError`` here would reach a SiLA client as an *undefined*
    execution error, which a client cannot handle programmatically. The exact
    degree-of-freedom count is only known at runtime, so the SiLA constraint
    can bound the list length but not pin it.
    """


class GripperNotAttachedError(YamError):
    """The operation needs a gripper, but the robot was built without one."""


class NotSupportedInSimulationError(YamError):
    """The operation has no meaningful simulator equivalent."""


class UnknownPositionError(YamError):
    """No taught position is stored under the requested name."""
