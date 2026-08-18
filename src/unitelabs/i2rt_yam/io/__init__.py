"""
Hardware layer: everything that talks to ``i2rt``.

Nothing in this package may import ``unitelabs`` -- the SiLA layer depends on
this one, never the reverse.

``RobotProxy`` is the entry point; the other modules are the pieces it drives.
"""

from ._errors import (
    CollisionDetectedError,
    GripperNotAttachedError,
    InvalidGainsError,
    InverseKinematicsFailedError,
    JointLimitError,
    NotHomedError,
    NotSupportedInSimulationError,
    RobotUnavailableError,
    TorqueReleasedError,
    TorqueReleaseNotAllowedError,
    UnknownPositionError,
    VelocityLimitError,
    YamError,
)
from ._types import N_ARM_JOINTS, ControlGains, JointVector, MachineState, Pose, RobotIdentity
from .gripper import Gripper
from .health import HealthMonitor
from .kinematics import KinematicsEngine
from .motion import MotionLimits, RobotLike, check_within_limits, execute_path, move_to, segment_duration
from .robot_proxy import RobotProxy, RobotProxyConfig
from .safety import CollisionChecker, LimitValidator, load_raw_joint_limits
from .simulator_compat import SimRobotAdapter
from .teach import TaughtPositionStore

__all__ = [
    "N_ARM_JOINTS",
    "CollisionChecker",
    "CollisionDetectedError",
    "ControlGains",
    "Gripper",
    "GripperNotAttachedError",
    "HealthMonitor",
    "InvalidGainsError",
    "InverseKinematicsFailedError",
    "JointLimitError",
    "JointVector",
    "KinematicsEngine",
    "LimitValidator",
    "MachineState",
    "MotionLimits",
    "NotHomedError",
    "NotSupportedInSimulationError",
    "Pose",
    "RobotIdentity",
    "RobotLike",
    "RobotProxy",
    "RobotProxyConfig",
    "RobotUnavailableError",
    "SimRobotAdapter",
    "TaughtPositionStore",
    "TorqueReleaseNotAllowedError",
    "TorqueReleasedError",
    "UnknownPositionError",
    "VelocityLimitError",
    "YamError",
    "check_within_limits",
    "execute_path",
    "load_raw_joint_limits",
    "move_to",
    "segment_duration",
]
