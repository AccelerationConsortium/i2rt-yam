"""
Execute a client-supplied sequence of waypoints.

The connector stores nothing: the client sends the poses it wants and the arm
executes them. Where those poses came from -- taught at the bench, computed,
read from a file the client owns -- is not the connector's concern.

This is the SiLA equivalent of what ``scripts/yam_play.py`` does locally, with
the same validation: the whole sequence is checked before the arm moves, so a
bad waypoint fails with the arm stationary rather than stranded mid-transfer.
"""

import dataclasses
import typing

from unitelabs.cdk import sila
from unitelabs.cdk.sila import constraints

from ..io import (
    N_ARM_JOINTS,
    CollisionDetectedError,
    GripperNotAttachedError,
    JointLimitError,
    JointVector,
    RobotProxy,
    RobotUnavailableError,
    TorqueReleasedError,
    VelocityLimitError,
)

_Radians = typing.Annotated[
    float,
    constraints.Unit("rad", [constraints.UnitComponent(constraints.SIUnit.DIMENSIONLESS)]),
]
_Opening = typing.Annotated[float, constraints.MinimalInclusive(0.0), constraints.MaximalInclusive(1.0)]


@dataclasses.dataclass
class Waypoint:
    """
    One arm configuration: six joint angles plus the gripper opening.

    Flat named fields rather than a list of six, because SiLA forbids a list
    whose entries are themselves lists -- and a sequence of waypoints has to be
    a list.
    """

    joint1: _Radians
    joint2: _Radians
    joint3: _Radians
    joint4: _Radians
    joint5: _Radians
    joint6: _Radians
    gripper: _Opening


class WaypointMotionController(sila.Feature):
    """
    Move the arm through a sequence of waypoints supplied by the caller.

    Stateless: nothing is stored between calls. The caller owns its poses.

    The entire sequence is validated up front -- every waypoint against the
    joint limits, and every swept segment against the self-collision check --
    so a sequence that would fail partway fails before the arm moves at all.

    Self-collision only: the bench, the deck, and labware are not modelled.
    """

    def __init__(self, proxy: RobotProxy) -> None:
        super().__init__(
            originator="ca.accelerationconsortium",
            category="robots",
            identifier="WaypointMotionController",
            name="Waypoint Motion Controller",
            version="1.0",
        )
        self._proxy = proxy

    @sila.ObservableCommand(
        mode=sila.ExecutionMode.SINGLE,
        errors=[
            RobotUnavailableError,
            TorqueReleasedError,
            JointLimitError,
            VelocityLimitError,
            CollisionDetectedError,
            GripperNotAttachedError,
        ],
    )
    async def execute_waypoints(self, waypoints: list[Waypoint], *, status: sila.Status) -> None:
        """
        Move through the given waypoints in order, starting from the current pose.

        Segment durations come from the configured maximum joint velocity, so
        the sequence travels at a known speed regardless of how far apart the
        waypoints are.

        Progress is the fraction of the whole sequence completed, weighted by
        segment duration rather than waypoint count, so it tracks time.

        Args:
            waypoints: The configurations to visit, in order.
        """
        vectors = [
            JointVector(
                joints=(point.joint1, point.joint2, point.joint3, point.joint4, point.joint5, point.joint6),
                gripper=point.gripper,
            )
            for point in waypoints
        ]
        status.update(progress=0.0)
        # No trailing update(1.0): run_path forwards progress from its worker
        # thread via call_soon_threadsafe, so a queued callback can land after
        # this coroutine resumes and would make progress go backwards.
        await self._proxy.run_path(vectors, lambda fraction: status.update(progress=fraction))

    @sila.UnobservableCommand(errors=[RobotUnavailableError])
    async def read_current_waypoint(self) -> Waypoint:
        """
        Read the arm's current configuration, shaped for :meth:`execute_waypoints`.

        This is how a pose is taught: relax the arm, guide it by hand, read the
        result, and keep it. The connector does not store it -- i2rt has no
        notion of a named pose either, so a taught position exists only where
        its owner puts it.

        Returns:
            The current configuration, ready to be sent back later.
        """
        state = await self._proxy.get_state()
        return Waypoint(*state.joints, gripper=state.gripper if state.gripper is not None else 0.0)

    @sila.UnobservableProperty()
    async def arm_joint_count(self) -> int:
        """
        Return how many arm joints a waypoint must specify.

        Returns:
            The number of arm joints, excluding the gripper.
        """
        return N_ARM_JOINTS
