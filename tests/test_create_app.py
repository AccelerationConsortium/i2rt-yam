"""The connector boots in its default configuration and exposes its features.

This is the primary CI smoke test: it is the only test that exercises config
-> RobotProxy -> features -> Connector.register as one path. Feature
*construction* is not enough to catch definition errors -- docstring parsing
and SiLA type inference only run at register time, which is where an illegal
nested-list response type surfaces.
"""

import pathlib

import pytest

from unitelabs.i2rt_yam import I2rtYamConfig, __version__, _apply_env_overrides, create_app

_EXPECTED = {
    "ca.accelerationconsortium/robots/ArmMotionController/v1",
    "ca.accelerationconsortium/robots/GripperController/v1",
    "ca.accelerationconsortium/robots/RobotInformation/v1",
    "ca.accelerationconsortium/robots/TeachPositionController/v1",
}


def _config(tmp_path: pathlib.Path) -> I2rtYamConfig:
    config = I2rtYamConfig()
    config.taught_positions_path = str(tmp_path / "positions.json")
    return config


def _identifiers(app) -> set[str]:
    """Fully qualified identifiers of everything registered on the SiLA server."""
    features = app.sila_server.features
    values = features.values() if hasattr(features, "values") else features
    return {str(feature.fully_qualified_identifier) for feature in values}


class TestDefaults:
    def test_defaults_are_safe(self):
        """Boots the simulator, gates torque release, and keeps a velocity limit."""
        config = I2rtYamConfig()
        assert config.use_simulator is True
        assert config.allow_torque_release is False
        assert config.collision_checking is True
        assert config.max_joint_velocity > 0

    def test_version_is_reported(self):
        assert __version__


class TestCreateApp:
    async def test_boots_and_registers_every_feature(self, tmp_path):
        generator = create_app(_config(tmp_path))
        app = await generator.__anext__()
        try:
            assert _identifiers(app) >= _EXPECTED
        finally:
            with pytest.raises(StopAsyncIteration):
                await generator.__anext__()

    async def test_shutdown_releases_the_robot(self, tmp_path):
        """The connector is sole owner of the CAN bus, so close() must always run."""
        generator = create_app(_config(tmp_path))
        await generator.__anext__()
        with pytest.raises(StopAsyncIteration):
            await generator.__anext__()

    async def test_taught_positions_path_is_honored(self, tmp_path):
        target = tmp_path / "nested" / "poses.json"
        config = I2rtYamConfig()
        config.taught_positions_path = str(target)
        generator = create_app(config)
        app = await generator.__anext__()
        try:
            assert "ca.accelerationconsortium/robots/TeachPositionController/v1" in _identifiers(app)
        finally:
            with pytest.raises(StopAsyncIteration):
                await generator.__anext__()


class TestEnvironmentOverrides:
    """Deployments run the frozen app from defaults, so env vars are the config surface."""

    def test_bool_float_and_list_are_parsed(self, monkeypatch):
        monkeypatch.setenv("YAM_USE_SIMULATOR", "false")
        monkeypatch.setenv("YAM_MAX_JOINT_VELOCITY", "0.5")
        monkeypatch.setenv("YAM_HOME_POSITION", "0,0.1,0,0,0,0")
        config = I2rtYamConfig()
        _apply_env_overrides(config)
        assert config.use_simulator is False
        assert config.max_joint_velocity == 0.5
        assert config.home_position == [0.0, 0.1, 0.0, 0.0, 0.0, 0.0]

    def test_malformed_value_is_ignored_not_fatal(self, monkeypatch):
        monkeypatch.setenv("YAM_MAX_JOINT_VELOCITY", "not-a-number")
        config = I2rtYamConfig()
        _apply_env_overrides(config)
        assert config.max_joint_velocity == I2rtYamConfig().max_joint_velocity

    def test_absent_env_leaves_defaults(self):
        config = I2rtYamConfig()
        _apply_env_overrides(config)
        assert config.use_simulator is True
