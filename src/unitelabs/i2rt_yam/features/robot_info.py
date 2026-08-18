"""
SiLA2 feature describing the attached YAM robot.

Everything here is static for the connector's lifetime: the identity is
captured by :class:`~..io.RobotProxy` at startup, and the CAN channel and
connector version are deployment facts the proxy cannot know, so they arrive
via the constructor.
"""

import dataclasses
import typing

from unitelabs.cdk import sila
from unitelabs.cdk.sila import constraints

from ..io import N_ARM_JOINTS, GripperNotAttachedError, RobotProxy

_RADIAN = constraints.Unit("rad", [constraints.UnitComponent(constraints.SIUnit.DIMENSIONLESS)])

_Radians = typing.Annotated[float, _RADIAN]


@dataclasses.dataclass
class JointLimit:
    """The allowed position range of one joint, in radians."""

    lower: _Radians
    upper: _Radians


# SiLA lists cannot nest lists, so per-joint limits are a list of structures.
_JointLimits = typing.Annotated[list[JointLimit], constraints.ElementCount(N_ARM_JOINTS)]
_GripperLimits = typing.Annotated[list[_Radians], constraints.ElementCount(2)]


class RobotInformation(sila.Feature):
    """
    Static description of the attached I2RT YAM robot and this connector.

    Joint limits are the raw model limits the connector validates against,
    not i2rt's widened runtime values, so they are exactly the bounds a
    MoveToJointPositions target must satisfy.
    """

    def __init__(self, proxy: RobotProxy, can_channel: str, connector_version: str) -> None:
        super().__init__(
            originator="ca.accelerationconsortium",
            category="robots",
            identifier="RobotInformation",
            name="Robot Information",
            version="1.0",
        )
        self._proxy = proxy
        self._can_channel = str(can_channel)
        self._connector_version = str(connector_version)

    @sila.UnobservableProperty()
    async def arm_type(self) -> str:
        """Return the arm variant as reported by i2rt, e.g. yam."""
        return (await self._proxy.get_identity()).arm_type

    @sila.UnobservableProperty()
    async def gripper_type(self) -> str:
        """Return the gripper model as reported by i2rt, e.g. linear_4310."""
        return (await self._proxy.get_identity()).gripper_type

    @sila.UnobservableProperty()
    async def degrees_of_freedom(self) -> int:
        """Return the total commanded degrees of freedom, including the gripper when fitted."""
        return (await self._proxy.get_identity()).degrees_of_freedom

    @sila.UnobservableProperty()
    async def joint_limits(self) -> _JointLimits:
        """Return the per-joint position limits in radians, base to wrist."""
        identity = await self._proxy.get_identity()
        return [JointLimit(lower=lower, upper=upper) for lower, upper in identity.joint_limits]

    @sila.UnobservableProperty(errors=[GripperNotAttachedError])
    async def gripper_limits(self) -> _GripperLimits:
        """Return the calibrated gripper travel as motor positions, closed then open, in radians."""
        identity = await self._proxy.get_identity()
        if identity.gripper_limits is None:
            message = "This robot was built without a gripper, so it has no gripper limits."
            raise GripperNotAttachedError(message)
        return list(identity.gripper_limits)

    @sila.UnobservableProperty()
    async def can_channel(self) -> str:
        """Return the CAN channel the connector was configured to use, e.g. can0."""
        return self._can_channel

    @sila.UnobservableProperty()
    async def connector_version(self) -> str:
        """Return the installed version of this connector package."""
        return self._connector_version

    @sila.UnobservableProperty()
    async def is_simulating(self) -> bool:
        """Return whether the connector drives i2rt's MuJoCo simulator instead of hardware."""
        return (await self._proxy.get_identity()).is_simulated
