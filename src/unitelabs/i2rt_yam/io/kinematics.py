"""
Cartesian forward/inverse kinematics, as a thin wrapper over i2rt's solver.

i2rt's ``Kinematics`` is mujoco + mink — the same model the robot itself was
built from — so this module adds no math of its own, only unit conversion
(:class:`~._types.Pose` <-> 4x4 transform), typed failure, and serialization.
Plain ``import mujoco`` is headless-safe; only ``mujoco.viewer`` pulls GL.
"""

from __future__ import annotations

import threading
import typing

import mujoco
import numpy as np

from i2rt.robots.kinematics import Kinematics

from ._errors import InverseKinematicsFailedError
from ._types import N_ARM_JOINTS, JointVector, Pose

if typing.TYPE_CHECKING:
    from i2rt.robots.robot import Robot

DEFAULT_EE_SITE = "grasp_site"
"""i2rt's default end-effector site; the teaching handle uses ``tcp_site``."""


class KinematicsEngine:
    """
    Forward and inverse kinematics for one robot model.

    Thread-safety: i2rt's ``Kinematics.fk`` and ``.ik`` both mutate one shared
    mink ``_configuration`` — and ``ik`` mutates it even when it fails — so
    concurrent calls corrupt each other. Every public method here holds a
    single internal lock, making this wrapper safe to call from any thread,
    but callers that need FK/IK results to be consistent with a concurrently
    executing motion must still serialize at the robot-proxy level.
    """

    def __init__(self, xml_path: str, site_name: str = DEFAULT_EE_SITE) -> None:
        self._kinematics = Kinematics(xml_path, site_name)
        self._site_name = site_name
        self._lock = threading.Lock()
        # mink's Configuration wants a full nq-sized qpos, which for models
        # with coupled gripper fingers (nq=8 on YAM + linear gripper) is
        # larger than the 6 arm joints. The finger slide joints sit downstream
        # of the end-effector site, so zeros are correct for FK/IK purposes.
        self._nq = int(mujoco.MjModel.from_xml_path(xml_path).nq)

    @classmethod
    def from_robot(cls, robot: Robot, site_name: str = DEFAULT_EE_SITE) -> KinematicsEngine:
        """
        Build an engine from the model the robot was constructed with.

        Args:
            robot: An i2rt robot exposing ``xml_path``.
            site_name: The end-effector site to solve for.

        Returns:
            The ready engine.
        """
        return cls(robot.xml_path, site_name)

    def forward(self, joints: JointVector) -> Pose:
        """
        Compute the end-effector pose for a joint configuration.

        Args:
            joints: The arm configuration; the gripper value, if any, is
                ignored (the site does not move with the fingers).

        Returns:
            The site pose in the robot base frame.
        """
        with self._lock:
            matrix = self._kinematics.fk(self._to_qpos(joints))
        return _pose_from_matrix(matrix)

    def inverse(self, pose: Pose, seed: JointVector) -> JointVector:
        """
        Solve for a joint configuration reaching the given pose.

        The solver is iterative from ``seed`` — pass the current joint
        positions so the solution stays on the arm's current branch. The
        result has NOT been collision-checked or limit-validated; run it
        through the safety gates before commanding it.

        Args:
            pose: The target end-effector pose in the robot base frame.
            seed: Initial configuration for the iteration. Its gripper value
                is carried through to the result unchanged.

        Returns:
            The converged configuration.

        Raises:
            InverseKinematicsFailedError: If the solver does not converge.
                No partial solution is ever returned.
            ValueError: If the pose's quaternion has (near-)zero norm.
        """
        target = _matrix_from_pose(pose)
        with self._lock:
            success, solution = self._kinematics.ik(target, self._site_name, init_q=self._to_qpos(seed))
            # Copy inside the lock: `solution` is mink's live configuration array.
            arm = tuple(float(value) for value in solution[:N_ARM_JOINTS])
        if not success:
            message = (
                f"IK did not converge for target ({pose.x:.4f}, {pose.y:.4f}, {pose.z:.4f}) m; "
                "the pose is likely out of reach or too far from the seed configuration."
            )
            raise InverseKinematicsFailedError(message)
        return JointVector(joints=arm, gripper=seed.gripper)

    def _to_qpos(self, joints: JointVector) -> np.ndarray:
        qpos = np.zeros(self._nq)
        qpos[:N_ARM_JOINTS] = joints.joints
        return qpos


def _pose_from_matrix(matrix: np.ndarray) -> Pose:
    quaternion = np.empty(4)
    mujoco.mju_mat2Quat(quaternion, np.asarray(matrix[:3, :3], dtype=float).flatten())
    return Pose(
        x=float(matrix[0, 3]),
        y=float(matrix[1, 3]),
        z=float(matrix[2, 3]),
        qw=float(quaternion[0]),
        qx=float(quaternion[1]),
        qy=float(quaternion[2]),
        qz=float(quaternion[3]),
    )


def _matrix_from_pose(pose: Pose) -> np.ndarray:
    quaternion = np.array([pose.qw, pose.qx, pose.qy, pose.qz], dtype=float)
    norm = float(np.linalg.norm(quaternion))
    if norm < 1e-9:
        message = "Pose quaternion has zero norm; orientation is undefined."
        raise ValueError(message)
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, quaternion / norm)
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.reshape(3, 3)
    matrix[:3, 3] = (pose.x, pose.y, pose.z)
    return matrix
