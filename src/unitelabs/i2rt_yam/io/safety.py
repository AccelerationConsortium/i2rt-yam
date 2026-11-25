"""
Pre-flight safety gates: self-collision checking and limit validation.

**The collision gate detects SELF-collision only.** It reuses i2rt's MuJoCo
check, which explicitly skips contacts with plane geoms and between adjacent
(parent-child) bodies. The bench, deck, labware, and anything else in the
workspace are NOT in the model and will NEVER block a move. Do not present
this to users as general collision avoidance — an operator who assumes the
arm cannot hit the bench is a safety incident waiting to happen.

This module is the ONLY place in the codebase allowed to touch
``MujocoControlInterface`` internals; see :class:`CollisionChecker` for why.

The contact filtering mirrors i2rt's ``MujocoControlInterface._has_self_collision``
(https://github.com/i2rt-robotics/i2rt, MIT License, Copyright (c) I2RT Robotics).
"""

from __future__ import annotations

import logging
import math
import typing
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import numpy as np

from ._errors import JointLimitError, VelocityLimitError
from ._types import N_ARM_JOINTS, JointVector

if typing.TYPE_CHECKING:
    from i2rt.robots.robot import Robot

logger = logging.getLogger(__name__)

I2RT_LIMIT_WIDENING_RAD = 0.15
"""
How far i2rt WIDENS each joint limit beyond the model XML (``get_robot.py``:
``joint_limits[:, 0] -= 0.15; joint_limits[:, 1] += 0.15``). Despite the
``# safety buffer`` comment there, the effect is tolerance for zero-offset
drift, not protection — commands are clipped to the widened range, 0.15 rad
*outside* the modeled range. Verified live: joint2's reported lower bound is
exactly -0.15 where the XML says 0.0.
"""


_PATH_SAMPLE_RAD = 0.02
"""Path sampling interval, as the largest per-joint step between samples.

Fine enough that a link cannot pass through another between samples at the
scale of this arm's geometry, coarse enough that a full-workspace move costs
a few hundred MuJoCo forward passes rather than thousands."""

_PENETRATION_TOLERANCE_M = -1e-3
"""Contacts shallower than this are numerical noise, matching i2rt's threshold."""


class CollisionChecker:
    """
    Headless self-collision gate reusing i2rt's own MuJoCo check.

    i2rt ships exactly one collision check, buried in the GUI class
    ``MujocoControlInterface`` as the underscore-private method
    ``_has_self_collision`` (plus the ``_nq`` model size). Rewriting the contact
    filtering (plane skip, adjacent-body skip, slide-joint denormalization,
    equality-constraint projection) would fork logic i2rt already tests, so we
    deliberately reach into those privates — but only from this class, so a
    rename upstream breaks one file with one obvious fix. Verified against the
    pinned fork: ``__init__`` builds the model, kinematics, and a scratch
    ``MjData`` without starting threads, and ``_viewer`` stays ``None`` until
    ``run()``, which we never call — so construction is genuinely headless.

    Not thread-safe: every check writes into the interface's single shared
    scratch ``_check_data`` buffer. Callers must serialize access (the robot
    proxy's worker thread is the intended sole caller).
    """

    def __init__(self, model: typing.Any, num_dofs: int) -> None:  # noqa: ANN401 - mujoco.MjModel
        # Built via from_robot(). `model` is a mujoco.MjModel, left
        # un-annotated so this module imports without mujoco present.
        import mujoco

        self._mujoco = mujoco
        self._model = model
        self._data = mujoco.MjData(model)
        # i2rt's own control loop passes the RAW command vector (arm radians +
        # gripper in normalized [0, 1]) and lets the check denormalize slide
        # joints itself. Writing an nq-sized qpos expansion here would
        # denormalize twice and silently check a different configuration.
        self._n = min(num_dofs, model.nq)

    @classmethod
    def from_robot(cls, robot: Robot) -> CollisionChecker | None:
        """
        Build a checker from the robot's own MuJoCo model, or report unavailable.

        Uses the model file i2rt already built for this arm+gripper
        (``robot.xml_path``) through public ``mujoco`` API. i2rt's equivalent
        lives underscore-private on a viewer class that imports glfw at module
        scope; going straight to MuJoCo keeps this to public API and works
        headless. ``tests/io/test_collision_equivalence.py`` pins the two
        implementations to the same verdicts.

        Args:
            robot: The robot whose model to load.

        Returns:
            A checker, or None when the model cannot be loaded — in which case
            the caller must treat collision checking as unavailable rather
            than as "no collision".
        """
        xml_path = getattr(robot, "xml_path", None)
        if xml_path is None:
            logger.warning("Robot exposes no xml_path; self-collision checking is unavailable.")
            return None
        try:
            import mujoco

            model = mujoco.MjModel.from_xml_path(str(xml_path))
        except (ImportError, ValueError, RuntimeError) as error:
            logger.warning("Could not build the collision model (%s); self-collision checking is unavailable.", error)
            return None
        return cls(model, robot.num_dofs())

    def _denormalize_slide_joints(self) -> None:
        """Scale normalized [0, 1] slide joints (the gripper) to metres."""
        model, data = self._model, self._data
        for joint in range(model.njnt):
            address = model.jnt_qposadr[joint]
            if address >= self._n:
                continue
            if model.jnt_type[joint] == self._mujoco.mjtJoint.mjJNT_SLIDE:
                lower, upper = model.jnt_range[joint]
                data.qpos[address] = lower + data.qpos[address] * (upper - lower)

    def _enforce_equality_constraints(self) -> None:
        """Project qpos so coupled joints (e.g. gripper fingers) stay consistent."""
        model, data = self._model, self._data
        for index in range(model.neq):
            if model.eq_type[index] != self._mujoco.mjtEq.mjEQ_JOINT:
                continue
            first = model.jnt_qposadr[model.eq_obj1id[index]]
            second = model.jnt_qposadr[model.eq_obj2id[index]]
            coefficients = model.eq_data[index, :5]
            data.qpos[second] = np.polyval(coefficients[::-1], data.qpos[first])

    def path_collides(self, start: JointVector, target: JointVector) -> JointVector | None:
        """
        Check the straight-line path between two configurations, not just its ends.

        Endpoint-only checking is unsound for collision because, unlike joint
        limits, the collision-free set is NOT convex: two clear configurations
        can be joined by a line that sweeps the arm through itself. Joint
        limits are a box and therefore safe to check at the endpoints; this is
        the one gate that has to be swept.

        The motion layer interpolates linearly between exactly these two
        configurations, so sampling that line is checking the real trajectory,
        not an approximation of it.

        Args:
            start: The configuration the move begins from.
            target: The configuration it ends at.

        Returns:
            The first sampled configuration found to be in self-collision, or
            None when the whole path is clear.
        """
        begin = np.asarray(start.to_list(), dtype=float)
        end = np.asarray(target.to_list(), dtype=float)
        span = float(np.max(np.abs(end - begin))) if begin.size else 0.0
        steps = max(1, math.ceil(span / _PATH_SAMPLE_RAD))
        for index in range(steps + 1):
            fraction = index / steps
            sample = JointVector.from_array(begin + (end - begin) * fraction)
            if self.would_collide(sample):
                return sample
        return None

    def would_collide(self, target: JointVector) -> bool:
        """
        Report whether a configuration puts the arm in self-collision.

        SELF-collision only: contacts with the ground plane and between
        parent-child links are ignored, so this says nothing about the bench,
        the deck, or labware.

        Not thread-safe -- one shared scratch buffer.

        Args:
            target: The configuration to test.

        Returns:
            True when two non-adjacent links would interpenetrate.
        """
        command = np.asarray(target.to_list(), dtype=float)
        self._data.qpos[: self._n] = command[: self._n]
        self._denormalize_slide_joints()
        self._enforce_equality_constraints()
        self._mujoco.mj_forward(self._model, self._data)
        for index in range(self._data.ncon):
            contact = self._data.contact[index]
            if contact.dist >= _PENETRATION_TOLERANCE_M:
                continue
            if (
                self._model.geom_type[contact.geom1] == self._mujoco.mjtGeom.mjGEOM_PLANE
                or self._model.geom_type[contact.geom2] == self._mujoco.mjtGeom.mjGEOM_PLANE
            ):
                continue
            first = self._model.geom_bodyid[contact.geom1]
            second = self._model.geom_bodyid[contact.geom2]
            if self._model.body_parentid[first] == second or self._model.body_parentid[second] == first:
                continue
            return True
        return False


class LimitValidator:
    """
    Pre-flight position and velocity validation with typed errors.

    i2rt clips out-of-range positions silently, so a SiLA client would end up
    somewhere other than commanded with no indication; and nothing in i2rt
    rate-limits the arm at all (``clip_motor_torque`` defaults to ``inf``), so
    a far target with a tiny duration is a violent full-torque yank that
    passes every i2rt safety layer. Both are rejected here before any command
    is issued. i2rt's own clipping remains as the backstop.
    """

    def __init__(
        self,
        joint_limits: tuple[tuple[float, float], ...],
        max_joint_velocity: float,
    ) -> None:
        if len(joint_limits) != N_ARM_JOINTS:
            message = f"Expected {N_ARM_JOINTS} joint limit pairs, got {len(joint_limits)}."
            raise ValueError(message)
        if max_joint_velocity <= 0:
            message = f"max_joint_velocity must be positive, got {max_joint_velocity}."
            raise ValueError(message)
        self._joint_limits = joint_limits
        self._max_joint_velocity = max_joint_velocity

    @classmethod
    def from_robot(cls, robot: Robot, max_joint_velocity: float) -> LimitValidator:
        """
        Build a validator from the robot's own model file.

        Limits are parsed from the raw MJCF the robot was constructed with,
        NOT from ``get_robot_info()["joint_limits"]`` — see
        :func:`load_raw_joint_limits`. Falls back to narrowing the reported
        limits by :data:`I2RT_LIMIT_WIDENING_RAD` only if the XML cannot be
        parsed (which should not happen with the pinned i2rt).

        Args:
            robot: An i2rt robot exposing ``xml_path`` and ``get_robot_info()``.
            max_joint_velocity: Maximum allowed joint speed, rad/s. Required —
                there is no safe universal default.

        Returns:
            The configured validator.
        """
        limits = load_raw_joint_limits(robot.xml_path)
        if limits is None:
            logger.warning(
                "Could not parse raw joint limits from %s; narrowing i2rt's widened limits by %.2f rad instead.",
                robot.xml_path,
                I2RT_LIMIT_WIDENING_RAD,
            )
            reported = robot.get_robot_info()["joint_limits"]
            limits = tuple(
                (float(lower) + I2RT_LIMIT_WIDENING_RAD, float(upper) - I2RT_LIMIT_WIDENING_RAD)
                for lower, upper in reported[:N_ARM_JOINTS]
            )
        return cls(limits, max_joint_velocity)

    @property
    def joint_limits(self) -> tuple[tuple[float, float], ...]:
        """Per-joint ``(lower, upper)`` in radians, at the raw model values."""
        return self._joint_limits

    @property
    def max_joint_velocity(self) -> float:
        """The enforced maximum joint speed, rad/s."""
        return self._max_joint_velocity

    def validate_position(self, target: JointVector) -> None:
        """
        Reject a target that i2rt would otherwise silently clip.

        Args:
            target: The commanded configuration.

        Raises:
            JointLimitError: If any arm joint is outside the raw model range,
                or the gripper value is outside normalized ``[0, 1]``.
        """
        for index, (value, (lower, upper)) in enumerate(zip(target.joints, self._joint_limits, strict=True)):
            if not lower <= value <= upper:
                message = (
                    f"Joint {index + 1} target {value:.4f} rad is outside the modeled range "
                    f"[{lower:.4f}, {upper:.4f}] rad. i2rt would clip this silently; refusing instead."
                )
                raise JointLimitError(message)
        if target.gripper is not None and not 0.0 <= target.gripper <= 1.0:
            message = f"Gripper target {target.gripper:.4f} is outside the normalized range [0, 1]."
            raise JointLimitError(message)

    def validate_velocity(self, start: JointVector, target: JointVector, duration: float) -> None:
        """
        Reject a move whose implied joint speed exceeds the configured maximum.

        Only the six arm joints are checked: the gripper command is in
        normalized units and its motor is closed-loop force-limited by i2rt's
        ``GripperForceLimiter``, so a joint-speed bound is meaningless there.

        Args:
            start: The configuration the move starts from.
            target: The commanded configuration.
            duration: Requested move duration in seconds.

        Raises:
            VelocityLimitError: If ``duration`` is not positive or
                ``max|Δq| / duration`` exceeds the configured maximum.
        """
        # NaN defeats every comparison below: `nan <= 0` and `nan > limit`
        # are both False, so an unchecked NaN reaches the interpolator and
        # produces all-NaN setpoints in a loop that never terminates.
        if not math.isfinite(duration):
            message = f"Move duration must be a finite number of seconds, got {duration!r}."
            raise VelocityLimitError(message)
        if duration <= 0:
            message = f"Move duration must be positive, got {duration} s."
            raise VelocityLimitError(message)
        deltas = [abs(t - s) for s, t in zip(target.joints, start.joints, strict=True)]
        peak = max(deltas) / duration
        if peak > self._max_joint_velocity:
            worst = deltas.index(max(deltas))
            message = (
                f"Move implies {peak:.3f} rad/s on joint {worst + 1}, above the {self._max_joint_velocity:.3f} rad/s "
                f"limit. Nothing in i2rt rate-limits the arm, so this would be executed as commanded."
            )
            raise VelocityLimitError(message)


def load_raw_joint_limits(xml_path: str | Path) -> tuple[tuple[float, float], ...] | None:
    """
    Parse the six arm joints' raw ``range`` attributes from a robot MJCF.

    This mirrors i2rt's ``_load_joint_limits_from_xml`` but reads the combined
    model the robot was actually constructed with (``robot.xml_path``), and —
    crucially — returns the values *before* i2rt widens them by
    :data:`I2RT_LIMIT_WIDENING_RAD` on each side. Deriving validation from
    the widened values would accept targets up to 0.15 rad outside the
    physically modeled range.

    Args:
        xml_path: Path to the MJCF file, e.g. ``robot.xml_path``.

    Returns:
        Six ``(lower, upper)`` pairs in radians, or ``None`` when the file
        cannot be read or does not name all of ``joint1``..``joint6``.
    """
    try:
        tree = ElementTree.parse(xml_path)
    except (OSError, ElementTree.ParseError):
        logger.exception("Failed to parse robot model XML at %s.", xml_path)
        return None
    found: dict[str, tuple[float, float]] = {}
    for element in tree.getroot().iter("joint"):
        name = element.get("name") or ""
        range_text = element.get("range")
        if range_text and name not in found:
            lower_text, upper_text = range_text.split()
            found[name] = (float(lower_text), float(upper_text))
    try:
        # Arm joints are named joint1..joint6; the gripper's finger slide
        # joints continue the numbering (joint7, joint8) and are excluded.
        return tuple(found[f"joint{i + 1}"] for i in range(N_ARM_JOINTS))
    except KeyError:
        logger.warning("Model XML %s does not define ranges for all of joint1..joint%d.", xml_path, N_ARM_JOINTS)
        return None
