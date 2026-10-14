# I2RT YAM

A SiLA2 connector for the [I2RT YAM](https://i2rt.com/) 6-DOF robot arm and gripper.

The connector is a thin asynchronous SiLA shell over the [`i2rt`](https://github.com/i2rt-robotics/i2rt) SDK: i2rt remains the canonical interface to the robot, and we add only what SiLA structurally requires — asyncio marshalling, cancellation, typed errors, and progress reporting — plus the safety pieces i2rt does not provide (velocity limiting, a recovery path from torque release, control-thread health monitoring).

**The connector is the sole owner of the CAN bus.** Exactly one process may hold `can0`; while the connector runs, i2rt's example scripts — `minimum_gello`, teleop, and anything else that opens the bus — cannot run concurrently. Stop the connector before using them, and vice versa.

We depend on the [AccelerationConsortium/i2rt](https://github.com/AccelerationConsortium/i2rt) fork (branch `macos-gs-usb-support`, pinned by commit SHA) which adds macOS CAN support on top of upstream. See [`docs/i2rt_integration.md`](docs/i2rt_integration.md) for why, and for the fork maintenance policy.

## Architecture

Two layers with a hard import boundary:

| Layer | Path | Rule |
|---|---|---|
| Hardware | `src/unitelabs/i2rt_yam/io/` | wraps i2rt; never imports `unitelabs` |
| SiLA | `src/unitelabs/i2rt_yam/features/` | CDK features; never imports `i2rt` |

The `io/` layer runs a single dedicated worker thread that owns all motion (i2rt is synchronous and thread-based; the CDK is asyncio). Command and observation paths are split so state reads never block behind a move, `Halt` preempts the command queue, and cancellation is a `threading.Event` checked every control tick. The motion loop mirrors i2rt's own `_control_loop` shape — IK (phase 2) → self-collision gate → `command_joint_pos` — at the same 5 ms control interval; all low-level safety (joint-limit clipping, gravity compensation, gripper force limiting) stays in i2rt's `command_joint_pos` path.

The simulator (`use_simulator: true`, the default) is i2rt's own MuJoCo-backed `SimRobot`, not a mock — using their simulator and kinematics is deliberate, maximal reuse.

## Verified hardware

**Nothing below is validated yet. No hardware acceptance run has happened.** A hardware combination is not "supported" until it has a completed entry in [`docs/yam_acceptance.md`](docs/yam_acceptance.md), recorded against the serial number, firmware, and CAN adapter of the unit under test. Green CI is necessary, never sufficient — the test suite has already caught one bug class (`get_joint_state`) that passes in simulation and fails only on hardware.

| Arm | Gripper | Host / CAN path | Verification status |
|---|---|---|---|
| YAM | LINEAR_4310 | Ubuntu 22.04, SocketCAN (`can0`) | **Not validated** — production target, awaiting first acceptance run |
| YAM | LINEAR_4310 | macOS 14 (arm64), CANable/candleLight via gs_usb | **Not validated** — development platform only; the gs_usb path has no field history |
| — (simulation) | — | i2rt `SimRobot` (MuJoCo), any host | Exercised in CI on every commit; cannot validate hardware behaviour |

## SiLA features

`originator: ca.accelerationconsortium`, `category: robots`.

**Status: the four phase-1 features below are implemented and registered.** Booting the connector exposes them over SiLA gRPC — `tests/test_create_app.py` asserts all four attach, and registration is where the CDK validates command signatures and response types, so a green boot means the definitions are well-formed. Phases 2–3 (`CartesianController`, `TrajectoryController`) are planned, not present.

**Not yet validated on physical hardware.** Everything below is verified against i2rt's MuJoCo simulator only; see the verified-hardware table above and `docs/yam_acceptance.md`.

| Feature | Status | Commands / properties |
|---|---|---|
| `ArmMotionController` | Phase 1 | `MoveToJointPositions`, `MoveJointsRelative`, `Home` (observable); `Halt`, `Relax`, `EmergencyStop`, `Recover`, `SetGains`; `JointPositions`, `JointVelocities`, `JointTorques`, `MotorTemperatures`, `MachineStatus` (observable); `IsSimulating` |
| `GripperController` | Phase 1 | `SetGripperPosition` (observable, normalized 0..1), `Open`, `Close`; `GripperPosition`, `GripperEffort`, `GripperLimits`, `GripperType` |
| `RobotInformation` | Phase 1 | `ArmType`, `GripperType`, `DegreesOfFreedom`, `JointLimits`, `GripperLimits`, `ControlGains`, `CanChannel`, `ConnectorVersion`, `SdkVersion` |
| `WaypointMotionController` | Phase 1 | `ExecuteWaypoints` (observable, client-supplied points), `ReadCurrentWaypoint`; `ArmJointCount` |
| `CartesianController` | **Planned — phase 2** | `GetPose`, `MoveToPose`, `MoveRelativeCartesian` |
| `TrajectoryController` | **Planned — phase 3** | `ExecuteTrajectory`, `StartRecording`/`StopRecording` (MCAP), `ReplayTrajectory` |

Two things are deliberately absent:

- **No blocking move command.** i2rt's `move_joints` cannot be halted or cancelled; exposing it over a network API is a trap. The cancellable move loop covers the same ground.
- **No runtime gripper `Calibrate`.** i2rt's gripper calibration is sound only at construction time; recalibrating means restarting the connector.

## ⚠ Safety

Read this before powering on an arm. The long-form rationale is in [`docs/safety_model.md`](docs/safety_model.md).

### What i2rt protects you from

Joint-limit clipping on every commanded position (a silent clip, not an error) · gravity compensation · gripper force limiting · gripper travel clipping to calibrated limits · a startup joint-limit sanity check · self-collision detection (run by the connector before every command tick).

### What NOTHING protects you from

- **Collision with the environment.** The collision gate checks **self**-collision only — the arm colliding with itself. Ground planes and everything not part of the arm's own model are invisible to it. **Nothing in this stack will stop the arm driving into the bench, the deck, labware, or a person.** Plan motions and keep people clear accordingly.
- **Excessive torque.** i2rt's motor torque clipping is inactive by default (`clip_motor_torque` defaults to infinity, and nothing sets it). If you want a torque ceiling, set `clip_motor_torque` in the config.
- **Excessive speed — except by our limit.** i2rt applies no velocity limiting to the arm. The only rate limit between a SiLA client and the motors is the connector's own `max_joint_velocity`, which is a required config key precisely so nobody runs with an accidental default. It is configurable — set it thoughtfully.

### The stop commands

Four commands, four very different outcomes. Choose deliberately:

| Command | What the arm does | Motors | Use when | Afterwards |
|---|---|---|---|---|
| `Halt` | Cancels any in-flight move and **holds position** | Powered, stiff | Default stop. Also the behaviour on command cancellation | Ready immediately |
| `Relax` | Goes compliant, **holds against gravity** (gravity-comp idle) | Powered, compliant | Hand-guiding, teaching positions | Command a move to resume |
| `EmergencyStop` | Releases all joint torque — **the arm falls under gravity** | Torque released | Last resort only. Not a substitute for a hardware e-stop | **`Recover` is required.** Nothing else restores control |
| `Recover` | Restores saved control gains, enters gravity-comp idle | Powered, compliant | After `EmergencyStop`, always | Ready |
| *(connector shutdown)* | Releases torque — **the arm falls** | Torque released | Not a command. Happens on Ctrl-C, SIGTERM, restart, crash | Restart the connector |

`EmergencyStop` is gated behind the `allow_torque_release` config key and **disabled by default**: it calls i2rt's `zero_torque_mode`, which persistently zeroes the control gains — without `Recover` the arm stays limp and every subsequent move command silently does nothing. Do not send `EmergencyStop` unless the arm falling from its current pose is acceptable, or it is cradled.

**A halted move reports success, not cancellation.** `Halt` preempts the running
move and the observable command then finishes normally with its last progress
value below 1.0 — it does not surface as a cancelled command. A client that
needs to know whether a move completed must compare the final progress against
1.0, or read `JointPositions` and check it reached the target. This is inherited
from the motion layer's preemption model and applies to every observable move
command.

### ⚠ Shutting down the connector drops the arm

**Stopping the connector releases all joint torque and the arm falls under
gravity from wherever it is.** This is not a safety feature and there is no
confirmation: it happens on `Ctrl-C`, on `SIGTERM`, on a `systemd` restart, on
a deploy, on an OOM kill, and on any unhandled crash.

The cause is i2rt's own shutdown. `MotorChainRobot.close()` — "safely close the
robot by setting all torques to zero" — stops the control thread and closes the
motor chain, and the connector calls it whenever `create_app` unwinds. There is
no state in which closing leaves the arm held.

This matters more for a connector than for a script. A script is run by someone
standing at the bench; a service is restarted by machinery, at times nobody
chose, possibly holding labware.

**Until this is addressed, treat connector shutdown as an operational hazard:**

- Do not stop the connector while the arm is extended, loaded, or over anything
  that a fall would damage. Send the arm to a low, safe pose first.
- Assume any restart — including an automatic one — drops the arm. If the
  deployment can restart unattended, the arm must be able to fall harmlessly
  from any pose a workflow leaves it in, or be mechanically supported.
- `Relax` is **not** a safe parking state for shutdown. It holds against
  gravity only while the connector is running.

The bench scripts guard this deliberately: `scripts/yam_play.py` calls
`release()` in its `finally` and gates it behind a confirmation prompt, with
the comment *"close() stops the control thread and the arm falls."* The
connector has no equivalent gate.

Options under consideration, none yet implemented: move to a configured
shutdown pose before closing; require an explicit shutdown command; or accept
the behaviour and require mechanical support in every deployment. Each trades
differently, and moving an arm during shutdown carries its own risk.

### What moves on startup

**The gripper fully actuates — opens and closes through its whole travel — on every connector start**, because i2rt calibrates gripper limits at construction time. **A connector restart while the gripper is holding a vial will drop or crush it.** Mitigation: after a first calibration, persist the detected limits via `gripper_limits_override` so subsequent boots skip the motion. Never restart the connector with anything in the gripper.

### Sole CAN ownership

While the connector runs, no other process may use `can0` — i2rt's `minimum_gello`, teleop, and example scripts will fail, or worse, interleave frames with the connector. One arm, one bus, one process.

## Getting started

### Prerequisites — Linux (production)

Ubuntu 22.04 on the control PC.

```sh
# Build tools: i2rt's ruckig dependency is sdist-only and compiles from source
sudo apt-get install -y build-essential cmake

# Bring up the CAN interface (repeat after reboot, or persist via systemd/netplan)
sudo ip link set can0 up type can bitrate 1000000
```

For persistent device naming (udev rules), use the i2rt repo's `devices/install_devices.sh`.

### Prerequisites — macOS (development)

macOS with a CANable/candleLight (gs_usb) USB-CAN adapter. This path is a development convenience with no field history — Linux remains the production target.

```sh
brew install libusb
```

Missing `libusb` is the most likely first-run failure; it presents as:

```text
usb.core.NoBackendError: No backend available
```

Note that the `gs-usb` and `pyusb` Python packages come from **this connector's** `pyproject.toml`, not from i2rt — i2rt's macOS CAN backend imports them but does not declare them. Installing i2rt alone is not enough; install this project.

### Both platforms

`can_channel: can0` works **unchanged** on both platforms. On macOS the gs_usb backend enumerates adapters by integer index, but the fork maps the trailing digits for you (`can0` → index 0) — do not change the channel per platform, even if you know gs_usb enumerates by index.

### Installation

Ensure [uv](https://docs.astral.sh/uv/) is installed (`pipx install uv`), then:

```sh
git clone https://github.com/AccelerationConsortium/i2rt-yam.git
cd i2rt-yam
uv sync --all-extras
```

The `unitelabs-cdk` dependency resolves from the UniteLabs package index (`[[tool.uv.index]]` in `pyproject.toml`, `authenticate = "auto"`); you need credentials for it.

`uv sync` also installs the `sila` group: `sila-toolkit`, which the bench scripts under `scripts/` need. It comes from the private [uoroboros](https://github.com/AccelerationConsortium/uoroboros) repo, so you need access to that too. Without it, install the connector alone with `uv sync --all-extras --no-group sila`.

### Configuration

```sh
uv run config show    # describe all configuration values
uv run config create  # write a config.json to edit (add --path for yaml / another location)
```

Key configuration values:

| Key | Default | Notes |
|---|---|---|
| `use_simulator` | `true` | i2rt `SimRobot` (MuJoCo) — no hardware, no CAN |
| `can_channel` | `can0` | works on both platforms; gs_usb maps `can0` → index 0 |
| `can_bustype` | `null` | sets `I2RT_CAN_BUSTYPE`; `null` = auto (socketcan on Linux, gs_usb on macOS); e.g. `slcan` for serial-firmware adapters |
| `arm_type` / `gripper_type` | `yam` / `linear_4310` | validated against i2rt's available arms/grippers |
| `ee_site` | `grasp_site` | `tcp_site` for the teaching handle |
| `zero_gravity_mode` | `true` | start compliant |
| `enable_auto_recovery` | `false` | i2rt default is fail-fast |
| `collision_checking` | `true` | **self**-collision only — see Safety |
| `max_joint_velocity` | **required, no default** | rad/s; enforced pre-flight and per control tick. Non-finite values are rejected |
| `home_position` | `null` | six joint angles used by `Home`. Unset, `Home` **raises** — all-zeros is not assumed to be safe |
| `default_move_duration_s` | `2.0` | |
| `control_dt` | `0.005` | control tick, matches i2rt's own loop |
| `allow_torque_release` | `false` | gates `EmergencyStop` — see Safety |
| `gripper_limits_override` | `null` (persist after first calibration) | skips boot-time gripper actuation — see Safety |

Prometheus metrics are **not implemented** (planned for phase 3); there is no `metrics_*` key yet.

Every key can be overridden by environment variable with a `YAM_` prefix and the name upper-cased (`YAM_USE_SIMULATOR`, `YAM_MAX_JOINT_VELOCITY`, `YAM_HOME_POSITION=0,0.1,0,0,0,0`), for deployments that run the connector from defaults.

### Verify the installation

Start the connector in simulator mode:

```sh
uv run python -m unitelabs.i2rt_yam
```

The SiLA gRPC server then listens on `0.0.0.0:50051`; point the SiLA Browser
or any SiLA client at it. `Ctrl-C` shuts down and releases the robot.

> **The `connector start` CLI does not work in this environment.** i2rt pins
> `click<8.2.0`, while the CDK's CLI uses a `deprecated` option parameter that
> requires click 8.2+, so `uv run connector start ...` fails at import with
> `TypeError: Parameter.__init__() got an unexpected keyword argument 'deprecated'`.
> Use `python -m unitelabs.i2rt_yam` instead — it calls the same
> `run(create_app)` entry point without going through the CLI. Resolving this
> means either an upstream click bump in i2rt or a dependency override, and
> neither is worth doing before the pin is re-checked on a rebase.

Interact with it using the [SiLA Browser](https://gitlab.com/unitelabs/sila2/sila-browser). Use `--config-path`/`-cfg` for a config file at a non-default location.

### Teaching positions

Teach and replay through the running connector. The scripts are SiLA clients: the connector owns the arm and the CAN bus, and the poses live in `positions.json` (paths in `paths.json`) on the client side.

```sh
# Start the connector first (another terminal); omit YAM_USE_SIMULATOR to rehearse in simulation
YAM_USE_SIMULATOR=false uv run python -m unitelabs.i2rt_yam

# Teach: Relax puts the arm in gravity comp; guide it by hand and name each pose
uv run python scripts/yam_teach.py

# Replay a named path, or check what it would send first
uv run python scripts/yam_sila_play.py --path pick --dry-run
uv run python scripts/yam_sila_play.py --path pick
```

Both find the connector by its SiLA server name; pass `--host`/`--port` to skip discovery. `ExecuteWaypoints` checks the whole sequence against the joint limits and self-collision before the arm moves. Nothing models the bench, deck or labware, so watch the first run of every path. Leaving `yam_teach.py` keeps the arm relaxed and held up by the connector; stopping the connector drops it (see the table above).

## Testing

The default run touches no motors, on any platform. Hardware tests are opt-in behind explicit flags, each unlocking strictly more physical risk (see `TEST_PLAN.md`).

```sh
# Default run — everything implemented so far: contract tests, io-layer unit
# tests, and bench-script compatibility tests. Fully offline; nothing moves,
# no CAN needed.
uv run pytest

# Tier 1 only: the i2rt contract tests. Run these first after any change to
# the pinned i2rt SHA — they pin every API assumption we make about i2rt,
# including the *absence* of get_joint_state on MotorChainRobot.
uv run pytest tests/test_i2rt_contract.py

# Tier 2: unit tests for the io layer, against fakes
uv run pytest tests/io

# Bench-script compatibility: pins that positions taught with scripts/ today
# load unchanged in the connector's TaughtPositionStore later
uv run pytest tests/test_bench_scripts.py
```

Simulator tests against `SimRobot` (`tests/features`, tier 3) and over-the-wire SiLA integration tests (`tests/integration`, tier 4) land together with the feature layer — see `TEST_PLAN.md` for what each tier covers and, just as importantly, what it cannot catch.

CI ([`.github/workflows/test.yml`](.github/workflows/test.yml)) runs this same default suite on Ubuntu 22.04 (Python 3.10 and 3.11) and macOS 14, preceded by a headless import smoke test (`import mujoco.viewer` pulls in glfw, so a box without GL libraries fails at import) and `ruff` lint/format checks. A weekly workflow ([`.github/workflows/drift.yml`](.github/workflows/drift.yml)) tracks how far the i2rt fork has fallen behind upstream and re-runs the tier 1 contract tests against upstream `main`, filing tracking issues instead of reddening CI.

Hardware tiers (5–6) run on a bench machine with a physical arm. Each flag has a matching pytest marker; without the flag those tests skip with an explicit reason:

| Flag | Unlocks | Physical risk |
|---|---|---|
| `--robot` | connect, read state and info | none — **no motion** |
| `--allow-motion` | small bounded joint moves from a known-safe start pose | arm moves |
| `--gripper-actuation` | gripper open/close | gripper moves |
| `--torque-release` | `EmergencyStop` → `Recover` cycle | **the arm falls** — cradle it or ensure it is at rest first |
| `--macos-can` | gs_usb CAN backend validation (macOS only) | as combined with the flags above |

Every bench run is recorded in [`docs/yam_acceptance.md`](docs/yam_acceptance.md) against the arm's serial number, firmware, and adapter model. That record — not CI — is what qualifies a hardware combination as verified.

## Deployment

Deployment packaging (systemd or Nomad on the Linux control PC) is **phase 3 scope and does not exist yet**. Until then, run the connector via `connector start` in a managed session. Whatever supervises it must respect sole CAN ownership: exactly one connector instance per bus, and no i2rt example scripts running alongside it.

## Contribute

We use [uv][] for Python packaging (requires `uv>=0.6.8`) and conventional commits (enforced by pre-commit).

```sh
git clone https://github.com/AccelerationConsortium/i2rt-yam.git
cd i2rt-yam
uv sync --all-extras
uv run pre-commit install
```

Run the checks locally before pushing:

```sh
uv run pytest
uv run ruff check src tests
uv run ruff format --check src tests
```

For development with auto-reload:

```sh
uv run connector dev --app unitelabs.i2rt_yam:create_app
```

Documentation changes ship in the same PR as the behaviour they describe. In particular: any new finding about i2rt goes into `docs/i2rt_integration.md` (and the Safety section if user-visible), and any fork rebase or SHA bump re-verifies the platform claims and the acceptance record.

## Contact

If you found a bug, please use the [issue tracker][issue-tracker].

[issue-tracker]: https://github.com/AccelerationConsortium/i2rt-yam/issues
[uv]: https://docs.astral.sh/uv/
