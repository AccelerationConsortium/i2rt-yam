"""
Adapter making ``SimRobot`` present ``MotorChainRobot``'s call surface.

``get_yam_robot(sim=True)`` returns a ``SimRobot`` that is a drop-in for
reads and ``command_joint_pos`` but diverges everywhere else, verified
against the pinned fork's ``sim_robot.py``:

- No ``move_joints``, ``zero_torque_mode``, ``enter_gravity_comp_idle``,
  ``update_kp_kd``, or recording methods. It has ``enable_gravity_comp()``/
  ``disable_gravity_comp()`` instead.
- ``get_robot_info()`` returns only ``{joint_limits, gripper_limits,
  gripper_index, sim, gravity_comp_factor}`` — no ``arm_type``,
  ``gripper_type``, ``kp``, or ``kd``, which the identity report and the
  proxy's recovery gain snapshot need.
- Physics needs an explicit ``start_server()`` that ``get_yam_robot`` never
  calls; without it the sim arm never obeys gravity and relax mode is a
  silent no-op.
- ``command_joint_pos`` latches gravity comp OFF for good, so the sim
  equivalent of gravity-comp idle must call ``enable_gravity_comp()``.

Wrapping those gaps here keeps :mod:`.robot_proxy` free of ``if sim:``
branches: it calls the hardware surface and this adapter translates.
"""

from __future__ import annotations

import time
import typing

import pathlib
import i2rt
import yaml
import numpy as np

from i2rt.robots.utils import ArmType, GripperType

from ._errors import NotSupportedInSimulationError

if typing.TYPE_CHECKING:
    from i2rt.robots.sim_robot import SimRobot


class SimRobotAdapter:
    """
    A ``SimRobot`` with the hardware-only methods filled in.

    Reads, ``command_joint_pos``, ``num_dofs``, ``xml_path``, and everything
    else ``SimRobot`` already gets right pass straight through via
    ``__getattr__``, so ``LimitValidator.from_robot`` and
    ``CollisionChecker.from_robot`` work on the adapter unchanged. Only the
    verified gaps above are implemented explicitly.

    Construction starts the physics thread; :meth:`close` stops it (via
    ``SimRobot.close``), so the adapter must be closed like the hardware
    robot it stands in for.
    """

    def __init__(
        self,
        robot: SimRobot,
        arm_type: ArmType,
        gripper_type: GripperType,
        kp: np.ndarray | None = None,
        kd: np.ndarray | None = None,
    ) -> None:
        # _robot must be assigned before anything else: __getattr__ reads it,
        # and an attribute lookup on a half-built adapter would otherwise
        # recurse instead of raising cleanly.
        self._robot = robot
        self._arm_type = arm_type
        self._gripper_type = gripper_type
        if kp is None or kd is None:
            with_gripper = robot.get_robot_info().get("gripper_index") is not None
            default_kp, default_kd = _default_gains(arm_type, gripper_type, with_gripper=with_gripper)
            kp = default_kp if kp is None else kp
            kd = default_kd if kd is None else kd
        self._kp = np.asarray(kp, dtype=float).copy()
        self._kd = np.asarray(kd, dtype=float).copy()
        # get_yam_robot never calls start_server(), so without this the sim
        # arm ignores gravity entirely and relax mode does nothing visible.
        robot.start_server()

    def __getattr__(self, name: str) -> typing.Any:  # noqa: ANN401 - transparent passthrough to SimRobot
        return getattr(self._robot, name)

    def get_robot_info(self) -> dict[str, typing.Any]:
        """
        Return ``SimRobot``'s info extended with the hardware-only keys.

        Returns:
            The simulator's own info dict plus ``arm_type``, ``gripper_type``
            (as the same enum types hardware reports), and copies of the
            ``kp``/``kd`` gain arrays.
        """
        info = dict(self._robot.get_robot_info())
        info["arm_type"] = self._arm_type
        info["gripper_type"] = self._gripper_type
        info["kp"] = self._kp.copy()
        info["kd"] = self._kd.copy()
        return info

    def move_joints(self, target_joint_positions: np.ndarray, time_interval_s: float = 2.0) -> None:
        """
        Mirror hardware ``move_joints``: a blocking 50-step interpolation.

        Uncancellable by design, exactly like the hardware method — prefer
        :func:`.motion.move_to`, which this adapter exists to make
        unnecessary.

        Args:
            target_joint_positions: The full command vector to reach.
            time_interval_s: Total move time in seconds.
        """
        current = self._robot.get_joint_pos()
        target = np.asarray(target_joint_positions, dtype=float)
        steps = 50
        for step in range(steps + 1):
            fraction = step / steps
            self._robot.command_joint_pos((1 - fraction) * current + fraction * target)
            time.sleep(time_interval_s / steps)

    def zero_torque_mode(self) -> None:
        """
        Simulate torque release: zero the reported gains and free the arm.

        Hardware ``zero_torque_mode`` persistently zeroes ``_kp``/``_kd`` but
        keeps applying the gravity-comp feedforward, so the arm floats rather
        than falls. Re-enabling the sim's gravity-comp physics reproduces
        that observable state; zeroing the stored gains keeps the
        ``get_robot_info`` snapshot honest about it.
        """
        self._kp = np.zeros_like(self._kp)
        self._kd = np.zeros_like(self._kd)
        self._robot.enable_gravity_comp()

    def enter_gravity_comp_idle(self) -> None:
        """
        Return to gravity-comp idle after position control.

        ``SimRobot.command_joint_pos`` latches gravity comp off, so this is
        the re-enable path — without it, relax mode in simulation silently
        keeps the arm frozen at the last commanded pose.
        """
        self._robot.enable_gravity_comp()

    def update_kp_kd(self, kp: np.ndarray, kd: np.ndarray) -> None:
        """
        Store new gains so the info snapshot tracks them, as hardware does.

        The simulator has no PD loop, so the values change nothing physical;
        they exist so ``recover()`` round-trips identically on both backends.

        Args:
            kp: Proportional gains, one per degree of freedom.
            kd: Derivative gains, one per degree of freedom.

        Raises:
            ValueError: If either array's shape differs from the current
                gains' (hardware asserts the same).
        """
        kp = np.asarray(kp, dtype=float)
        kd = np.asarray(kd, dtype=float)
        if kp.shape != self._kp.shape or kd.shape != self._kd.shape:
            message = f"Gain shape mismatch: expected {self._kp.shape}, got kp {kp.shape} and kd {kd.shape}."
            raise ValueError(message)
        self._kp = kp.copy()
        self._kd = kd.copy()

    def start_mcap_recording(self) -> typing.NoReturn:
        """
        Reject MCAP recording, which only exists on hardware.

        Raises:
            NotSupportedInSimulationError: Always.
        """
        message = "MCAP recording records live motor feedback; the simulator has none."
        raise NotSupportedInSimulationError(message)

    def stop_mcap_recording(self) -> typing.NoReturn:
        """
        Reject MCAP recording, which only exists on hardware.

        Raises:
            NotSupportedInSimulationError: Always.
        """
        message = "MCAP recording records live motor feedback; the simulator has none."
        raise NotSupportedInSimulationError(message)

    def start_recording(self, save_dir: str) -> typing.NoReturn:
        """
        Reject joint-state recording, which only exists on hardware.

        Args:
            save_dir: Ignored; present to match the hardware signature.

        Raises:
            NotSupportedInSimulationError: Always.
        """
        message = f"Joint-state recording (to {save_dir!r}) requires the hardware joint state saver."
        raise NotSupportedInSimulationError(message)

    def stop_recording(self, prefix: str = "") -> typing.NoReturn:
        """
        Reject joint-state recording, which only exists on hardware.

        Args:
            prefix: Ignored; present to match the hardware signature.

        Raises:
            NotSupportedInSimulationError: Always.
        """
        message = f"Joint-state recording (prefix {prefix!r}) requires the hardware joint state saver."
        raise NotSupportedInSimulationError(message)

    def close(self) -> None:
        """
        Stop the physics thread and close the underlying simulator.

        Explicit rather than delegated so the physics thread started in the
        constructor is guaranteed a matching stop.
        """
        self._robot.close()


def _default_gains(
    arm_type: ArmType,
    gripper_type: GripperType,
    *,
    with_gripper: bool,
) -> tuple[np.ndarray, np.ndarray]:
    """
    Reproduce the kp/kd vectors ``get_yam_robot`` would build for hardware.

    Read from i2rt's shipped ``robots/config/<arm>.yml`` -- the same data file
    its own loader reads. Going to the data rather than the private
    i2rt's private loader keeps this to public API without duplicating any
    logic: the gains are two literal lists.

    Args:
        arm_type: The arm variant whose config supplies the six arm gains.
        gripper_type: The gripper whose motor gains are appended.
        with_gripper: Whether the robot was built with a gripper slot.

    Returns:
        ``(kp, kd)`` arrays sized to the robot's degrees of freedom.
    """
    config = _read_arm_config(arm_type)
    kp = np.asarray(config["kp"], dtype=float)
    kd = np.asarray(config["kd"], dtype=float)
    if with_gripper:
        gripper_kp, gripper_kd = gripper_type.get_motor_kp_kd(arm_type)
        kp = np.append(kp, gripper_kp)
        kd = np.append(kd, gripper_kd)
    return kp, kd


def _read_arm_config(arm_type: ArmType) -> dict[str, typing.Any]:
    """
    Load i2rt's per-arm config YAML from the installed package.

    Args:
        arm_type: The arm variant to look up.

    Returns:
        The parsed config mapping.

    Raises:
        NotSupportedInSimulationError: If the arm has no shipped config, which
            means the simulator cannot report the gains hardware would use.
    """
    directory = pathlib.Path(i2rt.__file__).parent / "robots" / "config"
    candidates = sorted(directory.glob(f"{arm_type.value}_v*.yml"), reverse=True)
    if not candidates:
        message = f"No i2rt config file for arm type {arm_type.value!r} in {directory}."
        raise NotSupportedInSimulationError(message)
    with candidates[0].open() as handle:
        return yaml.safe_load(handle)
