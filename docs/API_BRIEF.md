# API brief — verified facts for implementers

Everything here was verified by running code in this repo's venv on 2026-08-18.
**Do not deviate from these signatures. Do not guess.** If something here looks
wrong, verify with `uv run --no-sync python -c ...` before changing it.

## Installed versions

| Package | Version |
| --- | --- |
| `unitelabs-cdk` | 0.13.6 (**not** 0.9.x — flex's patterns mostly transfer, with the exceptions below) |
| `i2rt` | from AC fork @ `a4acb6ba` (tag `v1.3.1-1`; its `pyproject` says `1.1.2`, which is stale) |
| `numpy` | 2.2.6 (hard pin from i2rt) |
| `mujoco` | 3.11.0 |

## CDK 0.13 — verified working idiom

```python
import typing
from unitelabs.cdk import sila
from unitelabs.cdk.sila import constraints

Rad = typing.Annotated[
    float,
    constraints.MinimalInclusive(-3.2),
    constraints.MaximalInclusive(3.2),
    constraints.Unit("rad", [constraints.UnitComponent(constraints.SIUnit.DIMENSIONLESS)]),
]

class ProbeController(sila.Feature):
    def __init__(self, ...):
        super().__init__(
            originator="ca.accelerationconsortium",   # passes via **kwargs
            category="robots",
            identifier="ProbeController",
            name="Probe Controller",
            version="1.0",
        )

    @sila.UnobservableProperty()
    async def joint_count(self) -> int: ...

    @sila.ObservableCommand(mode=sila.ExecutionMode.SINGLE, errors=[SomeError])
    async def move(self, target: Rad, *, status: sila.Status) -> None:
        """Move somewhere.

        Args:
            target: Where to go.
        """
        status.update(progress=1.0)
```

Produces FQI `ca.accelerationconsortium/robots/ProbeController/v1`.

### Differences from flex (CDK 0.9) — these WILL bite

| flex (0.9) | here (0.13) |
| --- | --- |
| `constraints.Unit.Component(...)` | `constraints.UnitComponent(...)` (top level) |
| `constraints.Unit.SI.KILOGRAM` | `constraints.SIUnit.KILOGRAM` (top level) |
| — | `SIUnit` has **only** `DIMENSIONLESS, METER, KILOGRAM, SECOND, AMPERE, KELVIN, MOLE, CANDELA`. **There is no RADIAN** — radians are dimensionless; use `SIUnit.DIMENSIONLESS`. |
| — | `sila.ExecutionMode` = `PARALLEL`, `QUEUED`, `SINGLE`. Use `SINGLE` on motion commands. |

Other verified exports: `sila.Feature, ObservableCommand, UnobservableCommand,
ObservableProperty, UnobservableProperty, Status, Intermediate, Stream,
DefinedExecutionError, define_error, Metadata, Metadatum, ExecutionMode`.
`sila.define_error(exc)` -> `DefinedExecutionError` type.

## i2rt — verified by running `get_yam_robot(..., sim=True)`

```text
type       : SimRobot
num_dofs   : 7                       # 6 arm joints + gripper at index 6
get_joint_pos() -> array of 7        # LIVE REFERENCE, not a copy -- always .copy()
get_robot_info() -> {'joint_limits'(6x2), 'gripper_limits', 'gripper_index'=6,
                     'sim'=True, 'gravity_comp_factor'(7)}
get_observations() -> keys: joint_pos, joint_vel, joint_eff,
                            gripper_pos, gripper_vel, gripper_eff
```

**`get_observations()` splits arm from gripper.** `joint_*` are the 6 arm joints;
`gripper_*` are separate scalars. The 7-element command vector is
`[j1..j6 radians, grip 0..1]`. Do the assembly in one place (`_types.JointVector`).

### Confirmed live — the traps from docs/dev/PLAN.md §9

| Fact | Evidence |
| --- | --- |
| `get_joint_state()` is implemented on `SimRobot` but only a **stub on `MotorChainRobot`** | `hasattr` is **True on both** -- `MotorChainRobot` inherits the `Robot` Protocol method whose body is `pass`, so it silently returns `None` on hardware. Pin with `"get_joint_state" not in MotorChainRobot.__dict__`. **Never call it.** Use `get_observations()`. |
| **`SimRobot` copies defensively where hardware does not** | `SimRobot.get_joint_pos` returns `.copy()` and its `command_joint_pos` copies before clipping; `MotorChainRobot` does neither. A missing `.copy()` passes every simulator test and corrupts state only on the real arm. |
| `SimRobot` lacks `move_joints`, `zero_torque_mode`, `enter_gravity_comp_idle`, `update_kp_kd`, recording | `hasattr` -> False |
| `SimRobot.get_robot_info()` has no `arm_type`/`gripper_type`/`kp`/`kd` | see dict above -> `simulator_compat` must supply them |
| Joint limits are **widened** by ±0.15 | live joint2 lower bound is `-0.15000000000000088` (XML says 0.0) -- compare with `pytest.approx`, not equality |
| `SimRobot` physics needs an explicit `start_server()` that `get_yam_robot` never calls | `grep start_server get_robot.py` -> no hits |
| Gripper index is 6; `gripper_limits` `[0.0, 1.0]` in sim | live |

### i2rt call surface (hardware `MotorChainRobot`)

`get_joint_pos`, `get_observations`, `get_motor_torques`, `get_robot_info`,
`command_joint_pos` (**mutates its argument in place**), `command_joint_state`,
`move_joints(target, time_interval_s)` (blocking `time.sleep`, uncancellable),
`zero_torque_mode()` (**persistently zeroes `_kp`/`_kd`**), `enter_gravity_comp_idle()`,
`update_kp_kd(kp, kd)`, `start_mcap_recording()`, `stop_mcap_recording()`, `close()`.

Collision checking: the connector does **not** use i2rt's `_has_self_collision`.
`io/safety.py` runs the same algorithm against `robot.xml_path` through public
`mujoco` API, pinned to i2rt's verdicts by
`tests/io/test_collision_equivalence.py`. If you are touching that code, the
trap to know is that the check consumes the RAW command vector (arm radians +
normalized gripper); feeding it a qpos expansion denormalizes twice and reports
colliding poses as clear.

**Self-collision only** -- plane geoms and adjacent bodies are skipped, so the
bench/deck is NOT covered.

## Hard rules

1. Never call `get_joint_state()`.
2. Always `.copy()` before passing an array to `command_joint_pos`.
3. `features/` never imports `i2rt`; `io/` never imports `unitelabs`.
4. No bare `except:` — every i2rt exception maps to a typed error in `io/_errors.py`.
5. Ruff is strict (see `pyproject.toml`): Google docstrings required on public
   symbols, no `print`, no `assert` in `src/`, full type annotations.
