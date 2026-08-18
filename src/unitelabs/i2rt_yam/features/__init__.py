"""
SiLA layer: the features a client sees, mapped onto the io layer.

Nothing in this package may import ``i2rt`` — every robot interaction goes
through :class:`~..io.RobotProxy` so command serialization and safety gating
cannot be bypassed.
"""

from .arm_motion import ArmMotionController
from .gripper import GripperController
from .waypoint_motion import WaypointMotionController
from .robot_info import RobotInformation
from .teach_positions import TeachPositionController

__all__ = [
    "ArmMotionController",
    "GripperController",
    "RobotInformation",
    "TeachPositionController",
    "WaypointMotionController",
]
