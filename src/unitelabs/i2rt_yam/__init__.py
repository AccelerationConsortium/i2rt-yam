"""
SiLA 2 connector for the I2RT YAM 6-DOF robot arm.

The connector is a thin async shell over the ``i2rt`` SDK: :mod:`~.io` owns
everything that talks to the robot, :mod:`~.features` maps that onto SiLA, and
this module wires the two together. See ``docs/dev/PLAN.md`` for the reuse rationale and
``docs/safety_model.md`` for what the safety layers do and do not cover.
"""

import collections.abc
import contextlib
import dataclasses
import logging
import os
from importlib.metadata import version

from unitelabs.cdk import Connector, ConnectorBaseConfig, SiLAServerConfig

from .io import RobotProxy

__version__ = version("unitelabs-i2rt-yam")

log = logging.getLogger(__name__)

_ENV_PREFIX = "YAM_"


@dataclasses.dataclass
class I2rtYamConfig(ConnectorBaseConfig):
    """
    Configuration for the I2RT YAM connector.

    Defaults boot the MuJoCo simulator, so the connector starts on any machine
    with no hardware attached. Set ``use_simulator=false`` for a real arm.
    """

    sila_server: SiLAServerConfig = dataclasses.field(
        default_factory=lambda: SiLAServerConfig(
            name="I2RT YAM",
            type="RobotArm",
            description="A SiLA2 connector for the I2RT YAM 6-DOF robot arm",
            version=str(__version__),
            vendor_url="https://github.com/AccelerationConsortium/i2rt-yam",
        )
    )

    use_simulator: bool = True
    """Run i2rt's MuJoCo ``SimRobot`` instead of driving hardware over CAN."""

    can_channel: str = "can0"
    """CAN interface. Unchanged across platforms: gs_usb maps ``can0`` to index 0."""

    can_bustype: str = ""
    """Overrides ``I2RT_CAN_BUSTYPE``; empty selects socketcan on Linux, gs_usb on macOS."""

    arm_type: str = "yam"
    gripper_type: str = "linear_4310"
    ee_site: str = "grasp_site"

    zero_gravity_mode: bool = True
    """Start compliant (gravity-comp idle) rather than holding a pose."""

    enable_auto_recovery: bool = False
    """i2rt's default is fail-fast; leave it that way unless a deployment needs otherwise."""

    collision_checking: bool = True
    """Gate motion on the SELF-collision check. Does not cover bench, deck, or labware."""

    max_joint_velocity: float = 0.35
    """rad/s. The only rate limit anywhere in the stack -- setting it high removes it.

    Matches ``scripts/yam_play.py``'s default, so a path plays at the same speed
    whether it is driven over SiLA or from the bench CLI."""

    use_coulomb_friction: bool = False
    """
    Add i2rt's per-joint Coulomb friction feedforward (``coulomb_friction *
    sign(q_dot)``) using the values in the arm config.

    Cancels each joint's breakaway friction so a joint pulling against
    resistance creeps rather than sticking and snapping free. i2rt defaults it
    off; it flips sign with velocity, so a joint held near zero speed can
    chatter instead of settling.
    """

    home_position: list[float] | None = None
    """Six joint angles used by ``Home``; ``None`` means all-zero."""

    default_move_duration_s: float = 2.0
    control_dt: float = 0.005

    allow_torque_release: bool = False
    """Gates ``EmergencyStop``. Releasing torque drops the arm under gravity."""

    gripper_limits_override: list[float] | None = None
    """``[closed, open]``. Set from a previous calibration to skip boot-time gripper actuation."""


def _apply_env_overrides(config: I2rtYamConfig) -> None:
    """
    Apply ``YAM_*`` environment overrides in place.

    A frozen executable run under Nomad ``raw_exec`` validates config from
    defaults only, so deployments configure it through the environment -- the
    same pattern the sibling relay connector uses.

    Args:
        config: The configuration to mutate.
    """
    for field in dataclasses.fields(config):
        raw = os.environ.get(f"{_ENV_PREFIX}{field.name.upper()}")
        if raw is None:
            continue
        try:
            annotation = str(field.type)
            if field.type in {"bool", bool}:
                setattr(config, field.name, raw.strip().lower() in {"1", "true", "yes", "on"})
            elif "list[float]" in annotation:
                # Must precede the scalar-float test: "list[float]" contains "float".
                setattr(config, field.name, [float(part) for part in raw.split(",") if part.strip()] or None)
            elif "float" in annotation:
                # Substring rather than equality so an optional float ("float | None")
                # parses as a number; matching only "float" left such a field set to
                # the raw string, which then fails downstream numeric validation.
                setattr(config, field.name, None if not raw.strip() else float(raw))
            else:
                setattr(config, field.name, raw)
        except ValueError:
            log.warning("Ignoring malformed %s%s=%r", _ENV_PREFIX, field.name.upper(), raw)


async def create_app(config: I2rtYamConfig | None = None) -> collections.abc.AsyncGenerator[Connector, None]:
    """
    Build the connector application.

    Owns one :class:`~.io.RobotProxy` for the process lifetime -- the connector
    is the sole owner of the CAN bus, so i2rt example scripts cannot run
    alongside it -- and always releases it on shutdown.

    Args:
        config: The connector configuration.

    Yields:
        The wired connector.
    """
    # `unitelabs.cdk.run` injects config=None unless it is handed a dict or a
    # ConnectorBaseConfig, so defaulting here keeps every entry point working.
    config = config if config is not None else I2rtYamConfig()
    _apply_env_overrides(config)

    # Imported here so `io` (and therefore i2rt/mujoco) is not pulled in until
    # the app is actually built, keeping `import unitelabs.i2rt_yam` cheap.
    from .features import (
        ArmMotionController,
        GripperController,
        WaypointMotionController,
        RobotInformation,
    )

    log.info(
        "Starting I2RT YAM connector v%s (simulator=%s, arm=%s, gripper=%s, channel=%s)",
        __version__,
        config.use_simulator,
        config.arm_type,
        config.gripper_type,
        config.can_channel,
    )

    app = Connector(config)
    proxy = await RobotProxy.create(config)
    try:
        home = tuple(config.home_position) if config.home_position else None

        app.register(
            ArmMotionController(
                proxy,
                home_position=home,
                default_move_duration_s=config.default_move_duration_s,
            )
        )
        app.register(GripperController(proxy, default_move_duration_s=config.default_move_duration_s))
        app.register(RobotInformation(proxy, can_channel=config.can_channel, connector_version=__version__))
        app.register(WaypointMotionController(proxy))

        if not config.allow_torque_release:
            log.info("EmergencyStop is disabled (allow_torque_release=false); Halt holds position instead.")
        if not config.collision_checking:
            log.warning(
                "Self-collision checking is DISABLED; nothing gates motion against the arm folding into itself."
            )

        yield app
    finally:
        with contextlib.suppress(Exception):
            await proxy.close()


__all__ = ["I2rtYamConfig", "__version__", "create_app"]
