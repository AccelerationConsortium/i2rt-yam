"""Tier 1 contract tests: pin our assumptions about the i2rt SDK (docs/dev/TEST_PLAN.md section 1).

These do not test i2rt's control logic — they pin the API facts the connector
is built on, so a fork rebase or SHA bump fails here in CI rather than on the
bench. Every test names the docs/dev/PLAN.md finding it guards and what breaks if it
regresses. Where a fact can be observed at runtime we build a ``SimRobot`` or a
partially-initialized ``MotorChainRobot`` and observe it; only facts that are
invisible at runtime without CAN hardware fall back to source inspection.

Cannot catch: behavioural changes that preserve signatures.
"""

import importlib.metadata
import inspect
import json
import pathlib
import re
import threading

import numpy as np
import pytest

import i2rt.robots.get_robot as get_robot_module
from i2rt.motor_drivers.can_backend import open_can_bus
from i2rt.motor_drivers.dm_driver import DMChainCanInterface
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.motor_chain_robot import MotorChainRobot
from i2rt.robots.robot import Robot
from i2rt.robots.sim_robot import SimRobot
from i2rt.robots.utils import ArmType, GripperType

N_ARM_JOINTS = 6
GRIPPER_INDEX = 6

OBSERVATION_KEYS = {"joint_pos", "joint_vel", "joint_eff", "gripper_pos", "gripper_vel", "gripper_eff"}
SIM_ROBOT_INFO_KEYS = {"joint_limits", "gripper_limits", "gripper_index", "sim", "gravity_comp_factor"}


@pytest.fixture(scope="module")
def sim_robot():
    """A default sim YAM, shared across the module (construction loads MuJoCo assets)."""
    robot = get_yam_robot(arm_type=ArmType.YAM, gripper_type=GripperType.LINEAR_4310, sim=True)
    yield robot
    robot.close()


class _IdentityRemapper:
    """Stand-in for i2rt's JointMapper that leaves commands untouched."""

    def to_robot_joint_pos_space(self, pos: np.ndarray) -> np.ndarray:
        return pos


def _bare_motor_chain_robot() -> MotorChainRobot:
    """A ``MotorChainRobot`` with no motor chain: ``__new__`` plus only the state its methods read.

    ``__init__`` needs live CAN hardware, but the methods under contract here
    (``zero_torque_mode``, ``command_joint_pos``, ``get_joint_pos``) only touch
    a handful of attributes. Setting exactly those lets the *real* method
    bodies run, so these are runtime observations of shipped code, not source
    inspection. If a rebase makes the methods read attributes we did not set,
    the AttributeError is itself the contract-change signal.
    """
    robot = MotorChainRobot.__new__(MotorChainRobot)
    robot._command_lock = threading.Lock()
    robot._state_lock = threading.Lock()
    robot.motor_chain = [None] * (N_ARM_JOINTS + 1)
    robot._kp = np.full(N_ARM_JOINTS + 1, 40.0)
    robot._kd = np.ones(N_ARM_JOINTS + 1)
    robot._commands = None
    robot._joint_limits = np.tile([-3.0, 3.0], (N_ARM_JOINTS, 1))
    robot._gripper_index = GRIPPER_INDEX
    robot.remapper = _IdentityRemapper()
    # __repr__ (hit by zero_torque_mode's logging) reads these.
    robot._arm_type = "contract-test"
    robot._gripper_type = "contract-test"
    return robot


class TestGetJointStateTrap:
    """Finding 1 — the single most important contract in the suite.

    ``get_joint_state()`` is implemented on ``SimRobot`` but NOT on
    ``MotorChainRobot``, which only inherits the ``Robot`` Protocol stub whose
    body is ``pass``. So ``hasattr`` is True, the call "succeeds", and it
    returns ``None`` — code using it passes every simulator test in CI and
    fails on the bench. (docs/dev/TEST_PLAN.md phrases this as ``not hasattr``; the
    Protocol inheritance makes ``hasattr`` True, which is precisely why the
    trap is invisible to a hasattr-style probe and must be pinned by
    ``__dict__`` membership instead.)

    If this fails because upstream *added* a real implementation, that is a
    deliberate decision point — do not silently start using it; the connector's
    state reads go through ``get_observations()`` everywhere.
    """

    def test_motor_chain_robot_does_not_implement_get_joint_state(self):
        assert "get_joint_state" not in MotorChainRobot.__dict__

    def test_inherited_stub_returns_none(self):
        """The inherited method is the Protocol stub, and calling it yields None — the bench failure mode."""
        assert MotorChainRobot.get_joint_state is Robot.get_joint_state
        robot = _bare_motor_chain_robot()
        assert robot.get_joint_state() is None

    def test_sim_robot_implements_it(self):
        """The sim side of the divergence: SimRobot has a real implementation, which is what makes CI green."""
        assert "get_joint_state" in SimRobot.__dict__


class TestGetObservations:
    """Our chosen state-read path (docs/dev/PLAN.md section 1): the only read implemented on both robot classes."""

    def test_present_on_both_classes(self):
        assert "get_observations" in MotorChainRobot.__dict__
        assert "get_observations" in SimRobot.__dict__

    def test_key_set(self, sim_robot):
        """The io layer assembles JointVector from exactly these keys; a rename breaks every state read."""
        assert set(sim_robot.get_observations().keys()) == OBSERVATION_KEYS

    def test_splits_arm_from_gripper(self, sim_robot):
        """joint_* are the 6 arm joints; gripper_* are separate — the 7th slot is NOT in joint_pos."""
        observations = sim_robot.get_observations()
        assert len(observations["joint_pos"]) == N_ARM_JOINTS
        assert np.shape(observations["gripper_pos"]) in ((), (1,))


class TestZeroTorqueModeOneWayDoor:
    """Finding 3 (docs/dev/PLAN.md section 9.3): zero_torque_mode persistently zeroes the _kp/_kd ATTRIBUTES.

    Not just the in-flight command — the gains themselves. command_joint_pos
    then stamps the zeroed gains onto every subsequent command, so the arm
    stays limp with no error. This is why the connector snapshots gains at
    startup and exposes Recover; if i2rt ever makes zero_torque_mode
    non-persistent, the Recover design should be revisited deliberately.
    """

    def test_zeroes_gain_attributes(self):
        robot = _bare_motor_chain_robot()
        robot.zero_torque_mode()
        assert np.all(robot._kp == 0.0)
        assert np.all(robot._kd == 0.0)

    def test_subsequent_commands_stamp_zeroed_gains(self):
        """The persistence half: a later command_joint_pos carries kp=kd=0, i.e. it silently does nothing."""
        robot = _bare_motor_chain_robot()
        robot.zero_torque_mode()
        robot.command_joint_pos(np.zeros(N_ARM_JOINTS + 1))
        assert np.all(robot._commands.kp == 0.0)
        assert np.all(robot._commands.kd == 0.0)


class TestJointLimitWidening:
    """Finding 9 (docs/dev/PLAN.md section 9.9): get_robot.py widens XML joint limits by +/-0.15 rad.

    Despite the '# safety buffer' comment the widening is a tolerance, not a
    protection — SiLA constraints must come from the raw XML limits, never from
    get_robot_info(). Verified live: joint2's XML lower bound is 0.0, so its
    reported lower bound is exactly the widening margin.
    """

    def test_reported_joint2_lower_bound_is_minus_margin(self, sim_robot):
        joint_limits = sim_robot.get_robot_info()["joint_limits"]
        assert joint_limits[1][0] == pytest.approx(-0.15)


class TestSimRobotDivergence:
    """Finding 10 / docs/dev/PLAN.md section 2: SimRobot is not API-compatible with MotorChainRobot.

    simulator_compat.py exists to bridge exactly these gaps; each assertion
    here is one row of the section-2 table. If one starts failing, a shim can
    likely be deleted — but deliberately, not by accident.
    """

    def test_robot_info_key_set_is_exactly_the_reduced_dict(self, sim_robot):
        """No arm_type/gripper_type/kp/kd: RobotInformation and the gain snapshot must not read them in sim."""
        assert set(sim_robot.get_robot_info().keys()) == SIM_ROBOT_INFO_KEYS

    @pytest.mark.parametrize(
        "method",
        ["move_joints", "zero_torque_mode", "enter_gravity_comp_idle", "update_kp_kd"],
    )
    def test_hardware_only_methods_absent(self, method):
        assert not hasattr(SimRobot, method)

    def test_start_server_exists_but_get_yam_robot_never_calls_it(self):
        """The sim arm never obeys gravity unless the CONNECTOR calls start_server(); i2rt does not."""
        assert hasattr(SimRobot, "start_server")
        assert "start_server" not in inspect.getsource(get_robot_module)

    def test_sim_robot_has_no_motor_chain(self, sim_robot):
        """The health check (section 9.5) reads motor_chain; in sim it must take the compat path."""
        assert not hasattr(sim_robot, "motor_chain")

    def test_gripper_slot_and_limits(self, sim_robot):
        """Gripper occupies index 6 and sim limits are normalized [0, 1] — the JointVector layout."""
        info = sim_robot.get_robot_info()
        assert info["gripper_index"] == GRIPPER_INDEX
        assert sim_robot.num_dofs() == N_ARM_JOINTS + 1
        assert list(info["gripper_limits"]) == [0.0, 1.0]


class TestHealthTelemetrySurface:
    """Finding 5 (docs/dev/PLAN.md section 9.5): control-thread death is silent; health.py polls these.

    The watchdog raises inside the background thread, so the only liveness
    signals are the thread object, the chain's running flag, and the
    temperature-recording flag. All are set in __init__, so with no CAN
    hardware the pin is on the shipped __init__/class source.
    """

    def test_motor_chain_robot_exposes_temp_record_flag(self):
        init_source = inspect.getsource(MotorChainRobot.__init__)
        assert "self._server_thread" in init_source
        assert "self.temp_record_flag" in init_source

    def test_motor_chain_exposes_running_flag(self):
        """get_yam_robot builds a DMChainCanInterface, whose lifecycle sets self.running."""
        assert "DMChainCanInterface" in inspect.getsource(get_robot_module)
        assert "self.running" in inspect.getsource(DMChainCanInterface)


class TestAliasingHazards:
    """docs/dev/PLAN.md section 1 table + section 13: i2rt hands out and mutates live arrays.

    get_joint_pos returns a live reference (the io layer must .copy() every
    read) and command_joint_pos mutates its argument in place via the limit
    clip (the io layer must never pass a caller-visible array). If either
    becomes copy-safe upstream, the defensive copies become dead weight —
    remove them deliberately.
    """

    def test_get_joint_pos_returns_live_reference(self):
        robot = _bare_motor_chain_robot()
        live_array = np.zeros(N_ARM_JOINTS + 1)
        robot._joint_state = type("JointState", (), {"pos": live_array})()
        assert robot.get_joint_pos() is live_array

    def test_command_joint_pos_mutates_its_argument_in_place(self):
        robot = _bare_motor_chain_robot()
        command = np.array([9.0] * N_ARM_JOINTS + [0.5])  # arm joints far outside the +/-3.0 fake limits
        robot.command_joint_pos(command)
        assert np.all(command[:N_ARM_JOINTS] == 3.0), "expected the limit clip to write through to the caller's array"

    def test_sim_robot_differs_by_copying(self, sim_robot):
        """The divergence that hides the hazard in CI: SimRobot copies where hardware aliases."""
        first = sim_robot.get_joint_pos()
        assert sim_robot.get_joint_pos() is not first
        command = np.full(N_ARM_JOINTS + 1, 99.0)
        expected = command.copy()
        sim_robot.command_joint_pos(command)
        assert np.array_equal(command, expected)


class TestAccelerationConsortiumFork:
    """docs/dev/PLAN.md section 2A: prove the AC fork is installed, not upstream i2rt-robotics.

    Upstream has no can_backend module; without the fork, macOS CAN silently
    cannot work and the pyproject pin has drifted.
    """

    def test_open_can_bus_exists_with_darwin_gs_usb_branch(self):
        assert callable(open_can_bus)
        source = inspect.getsource(open_can_bus)
        assert 'sys.platform == "darwin"' in source
        assert "gs_usb" in source

    def test_env_var_override_hook_present(self):
        """The I2RT_CAN_BUSTYPE override is surfaced as a connector config key (docs/dev/PLAN.md section 7)."""
        assert "I2RT_CAN_BUSTYPE" in inspect.getsource(open_can_bus)


def test_installed_i2rt_commit_matches_pyproject_pin():
    """Wrong-SDK-installed detection: the venv's i2rt commit must equal the pyproject.toml SHA pin.

    Every other test in this file pins behaviour of a specific commit; if the
    installed commit drifts from the declared one, those green results describe
    the wrong code. Skips (rather than fails) for a local editable install of
    the sibling ../i2rt checkout, which carries no commit metadata.
    """
    pyproject = (pathlib.Path(__file__).resolve().parents[1] / "pyproject.toml").read_text()
    match = re.search(r"i2rt\s*@\s*git\+\S+?@([0-9a-f]{40})", pyproject)
    assert match, "pyproject.toml no longer pins i2rt by full commit SHA (docs/dev/PLAN.md section 2A policy)"
    pinned_sha = match.group(1)

    direct_url_text = importlib.metadata.distribution("i2rt").read_text("direct_url.json")
    if direct_url_text is None:
        pytest.skip("i2rt has no direct_url.json; cannot determine the installed commit")
    vcs_info = json.loads(direct_url_text).get("vcs_info")
    if vcs_info is None:
        pytest.skip("i2rt is installed from a local path (editable dev install); SHA pin not applicable")
    assert vcs_info["commit_id"] == pinned_sha
