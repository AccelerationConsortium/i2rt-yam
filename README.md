# I2RT YAM

A SiLA2 connector for the [I2RT YAM](https://i2rt.com/) 6-DOF robot arm and gripper, built on the [UniteLabs CDK](https://docs.unitelabs.io/).

The connector is a thin asynchronous SiLA shell over the [`i2rt`](https://github.com/i2rt-robotics/i2rt) SDK. i2rt remains the canonical interface to the robot; the connector adds what SiLA structurally requires (asyncio marshalling, cancellation, typed errors, progress) plus the safety pieces i2rt does not provide (velocity limiting, recovery from torque release, control-thread health monitoring).

- **The connector is the sole owner of the CAN bus.** While it runs, nothing else may open `can0`: i2rt's example scripts, teleop and `minimum_gello` must be stopped first, and vice versa.
- It depends on the [AccelerationConsortium/i2rt](https://github.com/AccelerationConsortium/i2rt) fork (branch `macos-gs-usb-support`, pinned by commit SHA), which adds macOS CAN support on top of upstream. See [`docs/i2rt_integration.md`](docs/i2rt_integration.md) for the fork policy.

## Architecture

| Layer | Path | Rule |
|---|---|---|
| Hardware | `src/unitelabs/i2rt_yam/io/` | wraps i2rt; never imports `unitelabs` |
| SiLA | `src/unitelabs/i2rt_yam/features/` | CDK features; never imports `i2rt` |

The `io/` layer runs one dedicated worker thread that owns all motion (i2rt is synchronous; the CDK is asyncio). State reads never block behind a move, `Halt` preempts the command queue, and cancellation is checked every control tick. The move loop mirrors i2rt's own control loop (self-collision gate, then `command_joint_pos`) at the same 5 ms interval; joint-limit clipping, gravity compensation and gripper force limiting stay in i2rt. The simulator (`use_simulator: true`, the default) is i2rt's own MuJoCo `SimRobot`, not a mock.

## Verified hardware

**Nothing is validated yet. No hardware acceptance run has happened.** A hardware combination counts as supported only once it has a completed entry in [`docs/yam_acceptance.md`](docs/yam_acceptance.md). Green CI is necessary, never sufficient: the suite has already caught one bug class (`get_joint_state`) that passes in simulation and fails only on hardware.

| Arm | Gripper | Host / CAN path | Status |
|---|---|---|---|
| YAM | LINEAR_4310 | Ubuntu 22.04, SocketCAN (`can0`) | **Not validated.** Production target |
| YAM | LINEAR_4310 | macOS 15 (arm64), CANable/candleLight via gs_usb | **Not validated.** Development only; the gs_usb path has no field history |
| (simulation) | | i2rt `SimRobot` (MuJoCo), any host | Exercised in CI on every commit; cannot validate hardware behaviour |

## SiLA features

`originator: ca.accelerationconsortium`, `category: robots`. All four are implemented and registered (`tests/test_create_app.py`), and verified against the simulator only.

| Feature | Commands / properties |
|---|---|
| `ArmMotionController` | `MoveToJointPositions`, `MoveJointsRelative`, `Home` (observable); `Halt`, `Relax`, `EmergencyStop`, `Recover`, `SetGains`; `JointPositions`, `JointVelocities`, `JointTorques`, `MotorTemperatures`, `MachineStatus` (observable); `IsSimulating` |
| `GripperController` | `SetGripperPosition` (observable, normalized 0..1), `Open`, `Close`; `GripperPosition`, `GripperEffort`, `GripperLimits`, `GripperType` |
| `RobotInformation` | `ArmType`, `GripperType`, `DegreesOfFreedom`, `JointLimits`, `GripperLimits`, `ControlGains`, `CanChannel`, `ConnectorVersion`, `SdkVersion` |
| `WaypointMotionController` | `ExecuteWaypoints` (observable, client-supplied points), `ReadCurrentWaypoint`; `ArmJointCount` |

Not yet implemented: `CartesianController`, `TrajectoryController` (MCAP recording and replay), Prometheus metrics, deployment packaging (systemd or Nomad).

Deliberately absent: a blocking move command (i2rt's `move_joints` cannot be cancelled) and a runtime gripper `Calibrate` (i2rt calibrates only at construction; recalibrating means restarting the connector).

## Safety

Read [`docs/safety.md`](docs/safety.md) before powering on an arm. The short version:

- **Nothing in this stack stops the arm driving into the bench, deck, labware or a person.** The collision check covers self-collision only; the model contains nothing but the arm.
- **The only speed limit is the connector's `max_joint_velocity`** (default 0.35 rad/s). i2rt has none for the arm, and its torque clip is off by default.
- **Shutting down the connector drops the arm.** i2rt's `close()` releases all joint torque, and the connector calls it whenever it unwinds: Ctrl-C, SIGTERM, a restart, a crash, an OOM kill. Move the arm to a low, safe pose before stopping the connector, and never let a supervisor restart it unattended over anything a fall would damage. `Relax` is not a parking state.
- **The gripper actuates through its full travel on every connector start** (i2rt calibrates it at construction). Never restart with anything in the gripper; persist the detected limits via `gripper_limits_override` to skip the motion on later boots.

| Command | What the arm does | Motors | Afterwards |
|---|---|---|---|
| `Halt` | Cancels any in-flight move and **holds position**. Default stop; also the behaviour on cancellation | Powered, stiff | Ready |
| `Relax` | Goes compliant, **holds against gravity** (for hand-guiding and teaching) | Powered, compliant | Command a move to resume |
| `EmergencyStop` | Releases all joint torque: **the arm falls**. Disabled unless `allow_torque_release: true`. Not a substitute for a hardware e-stop | Torque released | **`Recover` is required**; until then every move is refused |
| `Recover` | Restores saved gains, enters gravity-comp idle | Powered, compliant | Ready |
| *(connector shutdown)* | Releases torque: **the arm falls** | Torque released | Restart the connector |

A halted move reports success with its last progress value below 1.0, not a cancellation. A client that needs to know whether a move completed must check the final progress or read `JointPositions`.

## Getting started

### Prerequisites

Python 3.11 and [uv](https://docs.astral.sh/uv/). Then, per platform:

- **Linux (production target, Ubuntu 22.04):** `sudo apt-get install -y build-essential cmake` (i2rt's `ruckig` dependency compiles from source), and bring up the bus with `sudo ip link set can0 up type can bitrate 1000000` (repeat after reboot, or persist via systemd/netplan). For persistent device names use the i2rt repo's `devices/install_devices.sh`.
- **macOS (development only):** `brew install libusb` for a CANable/candleLight (gs_usb) adapter. Missing libusb presents as `usb.core.NoBackendError: No backend available`. The `gs-usb` and `pyusb` packages come from this project's `pyproject.toml`; i2rt imports them but does not declare them.

`can_channel: can0` is correct on both platforms: the fork maps `can0` to gs_usb device index 0 on macOS.

### Installation

```sh
git clone https://github.com/AccelerationConsortium/i2rt-yam.git
cd i2rt-yam
uv sync --all-extras
```

The bench scripts in `scripts/` (`yam_teach.py`, `yam_sila_play.py`) also need `sila-toolkit` from the [uoroboros](https://github.com/AccelerationConsortium/uoroboros) repo, an opt-in group: `uv sync --all-extras --group sila`. The connector itself does not use it.

### Configuration

Set keys as environment variables with a `YAM_` prefix and the name upper-cased, for example `YAM_USE_SIMULATOR=false YAM_MAX_JOINT_VELOCITY=0.3 YAM_HOME_POSITION=0,0.1,0,0,0,0`. The CDK's `config` CLI and its `config.json` loading are not available here (see the click note below).

| Key | Default | Notes |
|---|---|---|
| `use_simulator` | `true` | i2rt `SimRobot` (MuJoCo); no hardware, no CAN |
| `can_channel` | `can0` | same on both platforms |
| `can_bustype` | empty | sets `I2RT_CAN_BUSTYPE`; empty = auto (socketcan on Linux, gs_usb on macOS); `slcan` for serial-firmware adapters |
| `arm_type` / `gripper_type` | `yam` / `linear_4310` | validated against i2rt's available arms and grippers |
| `ee_site` | `grasp_site` | `tcp_site` for the teaching handle |
| `zero_gravity_mode` | `true` | start compliant |
| `enable_auto_recovery` | `false` | i2rt's default is fail-fast |
| `collision_checking` | `true` | **self**-collision only |
| `max_joint_velocity` | `0.35` | rad/s; enforced pre-flight and per control tick. The only rate limit in the stack |
| `use_coulomb_friction` | `false` | i2rt's per-joint Coulomb friction feedforward |
| `home_position` | unset | six joint angles for `Home`. Unset, `Home` raises; all-zeros is not assumed safe |
| `default_move_duration_s` | `2.0` | |
| `control_dt` | `0.005` | control tick, matches i2rt's loop |
| `allow_torque_release` | `false` | gates `EmergencyStop` |
| `gripper_limits_override` | unset | `[closed, open]` from a previous calibration; skips boot-time gripper motion |

### Run

```sh
uv run python -m unitelabs.i2rt_yam                          # simulator
YAM_USE_SIMULATOR=false uv run python -m unitelabs.i2rt_yam  # real arm
```

The SiLA server announces itself as `I2RT YAM` over zeroconf; point the [SiLA Browser](https://gitlab.com/unitelabs/sila2/sila-browser) or any SiLA client at it. Ctrl-C shuts down and releases the arm.

The CDK's `connector` and `config` CLIs fail at import here: i2rt pins `click<8.2.0`, and the CDK's CLI uses a click 8.2 option parameter (`TypeError: ... unexpected keyword argument 'deprecated'`). `python -m unitelabs.i2rt_yam` calls the same `run(create_app)` entry point without the CLI. Re-check on any i2rt or CDK bump.

### Teaching positions

The scripts are SiLA clients; the connector owns the arm and stores nothing. Poses live client-side in `positions.json` (written by `yam_teach.py`) and named paths in `paths.json` (edited by hand). Both are bench-specific and not committed.

```sh
uv run python scripts/yam_teach.py                          # Relax, hand-guide, name each pose
uv run python scripts/yam_sila_play.py --path pick --dry-run  # show what would be sent
uv run python scripts/yam_sila_play.py --path pick
```

```json
{"version": 1, "positions": {"home": {"joints": [0.0, 1.3, 1.27, -1.55, 0.04, -0.05], "gripper": 1.0}}}
{"version": 1, "paths": {"pick": {"description": "optional", "steps": ["home", "approach", "grasp", "home"]}}}
```

Joints are radians; the gripper is normalized 0 (closed) to 1 (open). Both scripts find the connector by its server name; pass `--host`/`--port` to skip discovery. `ExecuteWaypoints` checks the whole sequence against joint limits and self-collision before moving, but nothing models the bench, so watch the first run of every path.

## Testing

```sh
uv run pytest                               # tiers 1 to 3: offline, nothing moves
uv run pytest tests/test_i2rt_contract.py   # tier 1 only, after any i2rt SHA change
```

Hardware tests (`tests/hardware/`) are opt-in behind flags that each unlock more physical risk (`--robot`, `--allow-motion`, `--gripper-actuation`, `--torque-release`, `--macos-can`). See [`docs/testing.md`](docs/testing.md) for the tiers, what each cannot catch, and CI coverage; bench runs are recorded in [`docs/yam_acceptance.md`](docs/yam_acceptance.md).

## Contribute

Conventional commits, enforced by pre-commit. Documentation changes ship in the same PR as the behaviour they describe; any new finding about i2rt goes in `docs/i2rt_integration.md`.

```sh
uv run pre-commit install
uv run pytest && uv run ruff check src tests && uv run ruff format --check src tests
```

## Documentation

- [`docs/safety.md`](docs/safety.md): hazards, what each layer protects against, and why the stop commands behave as they do
- [`docs/i2rt_integration.md`](docs/i2rt_integration.md): reuse ledger, fork policy, gs_usb notes, hard-won findings
- [`docs/testing.md`](docs/testing.md): test tiers and CI
- [`docs/yam_acceptance.md`](docs/yam_acceptance.md): hardware acceptance record

Bugs: [issue tracker](https://github.com/AccelerationConsortium/i2rt-yam/issues).
