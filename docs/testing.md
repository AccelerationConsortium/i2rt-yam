# Testing

How the suite is organised, what each tier can and cannot catch, and which test holds each known i2rt hazard closed.

Principles:

1. **Nothing moves by accident.** Every test that actuates hardware is opt-in behind an explicit flag. The default `pytest` run touches no motors, on any platform.
2. **Green CI is necessary, never sufficient.** `get_joint_state()` works in simulation and returns `None` on hardware; a full-green suite would have shipped that bug. Every tier below says what it cannot catch.
3. **Test the seams, not i2rt.** The suite tests the connector's wrapper and its assumptions about i2rt's API, not i2rt's control logic.
4. **Every known i2rt hazard gets a regression test** (see the traceability table).

## Tiers

| Tier | Where | Runs in CI | Needs |
|---|---|---|---|
| 1 Contract | `tests/test_i2rt_contract.py` | yes | nothing |
| 2 Unit | `tests/io/test_types.py`, `tests/io/test_errors.py` | yes | nothing |
| 3 Simulator | `tests/io/test_robot_proxy_sim.py`, `tests/io/test_safety_regressions.py`, `tests/io/test_collision_equivalence.py`, `tests/features/`, `tests/test_create_app.py` | yes | MuJoCo (installed with i2rt) |
| 4 Integration over the wire | not yet written | — | — |
| 5 Hardware-in-the-loop | `tests/hardware/` | no | a physical arm, explicit flags |
| 6 macOS CAN | `tests/hardware/test_macos_can.py` | no | macOS host, gs_usb adapter, `--macos-can` |

### Tier 1: contract tests

Pin the connector's assumptions about i2rt so a fork rebase or SHA bump fails in CI rather than on the bench. Run these first after any change to the pinned i2rt SHA.

| Assertion | Guards |
|---|---|
| `"get_joint_state" not in MotorChainRobot.__dict__` (an absence) | `hasattr` is True because the class inherits the `Robot` Protocol stub, so the call returns `None` on hardware. Only a `__dict__` check sees the trap |
| `get_observations` present on `MotorChainRobot` and `SimRobot` | the state-read path the connector uses |
| `MujocoControlInterface.__init__` starts no threads | headless construction |
| `motor_chain.running` and `temp_record_flag` reachable | health monitoring and temperature telemetry |
| `zero_torque_mode` zeroes the `_kp`/`_kd` attributes | the one-way door that `Recover` exists for |
| `get_robot.py` widens joint limits by 0.15 rad each side | SiLA bounds must come from the raw XML limits |
| `SimRobot.get_robot_info()` key set, missing methods | the simulator compat surface |
| `open_can_bus` exists with a darwin → gs_usb branch | the AC fork is installed, not upstream |
| installed i2rt commit equals the `pyproject.toml` SHA | wrong-SDK-installed detection |

Cannot catch: behavioural changes that preserve signatures.

### Tier 2: unit tests against fakes

Joint-vector layout (`[j1..j6 rad, gripper 0..1]`), gripper normalisation including inverted limits, and the error hierarchy (every io-layer failure descends from `YamError`; no bare i2rt exception escapes).

Cannot catch: real timing, threading against a live control loop, CAN.

### Tier 3: simulator tests

Against i2rt's own `SimRobot` (MuJoCo), not a mock. The default CI path.

- `RobotProxy` end to end: moves reach their target, cancellation stops within a tick, `Halt` preempts, `Relax`, the `EmergencyStop` → `Recover` cycle (asserted on observed motion, because the failure mode is "silently does nothing"), velocity and joint-limit rejection pre-flight, identity fills the gaps `SimRobot.get_robot_info()` leaves.
- Collision equivalence: the connector's public-MuJoCo self-collision checker gives identical verdicts to i2rt's private implementation across sampled configurations, with a guard against a vacuous pass.
- Safety regressions: the path-sweep collision check (a move between two individually clear poses that passes through a self-collision) and other pinned pairs.
- Feature tests: every command and property over the CDK harness; declared errors reachable.
- `test_create_app.py`: boots with defaults and registers all four features. The CDK validates command signatures and response types at registration, so a green boot means the definitions are well-formed.

Cannot catch: the `get_joint_state` class of bug (the simulator implements what hardware lacks, and copies defensively where hardware does not), real CAN behaviour, timing, gripper force.

Not yet asserted by a test: that a pose driving into the ground plane is **not** blocked by the collision gate. The limitation is documented in [`safety.md`](./safety.md); a test pinning the gap would keep that documentation honest.

### Tier 4: integration over the wire

Planned, not written: an in-process SiLA gRPC server plus `SimRobot`, exercised through a real SiLA client. Would cover observable-command progress, client-initiated cancellation, property streaming during a move, and `Halt` latency.

### Tier 5: hardware-in-the-loop

Opt-in, layered so each flag unlocks strictly more physical risk. Without the flag, tests skip with an explicit reason. A test that moves the arm declares its start pose and asserts the arm is within tolerance of it before commanding anything.

| Flag | Unlocks | Physical risk |
|---|---|---|
| `--robot` | connect, read state and info | none: **no motion** |
| `--allow-motion` | small bounded joint moves from a known-safe start pose | arm moves |
| `--gripper-actuation` | gripper open/close | gripper moves |
| `--torque-release` | `EmergencyStop` → `Recover` cycle | **the arm falls**: cradle it or ensure it is at rest first |
| `--macos-can` | gs_usb CAN backend validation (macOS only) | as combined with the flags above |

Pytest markers (`hardware`, `motion`, `gripper_actuation`, `torque_release`, `macos_can`) mirror the flags. Results are recorded in [`yam_acceptance.md`](./yam_acceptance.md) against the arm's serial number, firmware and adapter.

### Tier 6: macOS CAN validation

The gs_usb path is one commit with no field history. Each failure mode it claims to fix presents as "dead motor", so each is validated separately: echo filtering, the no-reset shim (open, close, reopen without replug), bit timing at 1 Mbit/s with zero error frames, the recovery path on a wedged adapter, and parity with Linux socketcan. See the gs_usb table in [`i2rt_integration.md`](./i2rt_integration.md).

## Traceability: i2rt hazards to tests

| Hazard | Held closed by |
|---|---|
| `get_joint_state()` is a stub on `MotorChainRobot` and returns `None` on hardware | tier 1 `__dict__` absence assertion; the io layer has no call site |
| Concurrency: `Halt` must preempt, properties must keep streaming during a move, cancellation must reach the worker thread | tier 3 (`test_robot_proxy_sim.py`, `test_arm_motion.py`); tier 4 when written |
| `zero_torque_mode` persistently zeroes gains; the arm stays limp with no error | tier 1 pin; tier 3 `EmergencyStop` → `Recover` cycle; tier 5 `--torque-release` |
| Runtime gripper calibration is unsound (construction-time only) | the feature is absent by design; not pinned by a test |
| Control-thread death is silent | tier 1 pins the liveness signals; tier 5 induced fault. No tier 3 fake-fault test yet |
| i2rt has no velocity limit for the arm | tier 3 pre-flight rejection (`VelocityLimitError`); tier 5 bounded move with observed peak velocity recorded |
| Collision gate is self-collision only, and the collision-free set is not convex | tier 3 equivalence test and path-sweep regression; the ground-plane gap is documented, not tested |
| Boot-time gripper calibration actuates the gripper | tier 5 characterisation, recorded in the acceptance record |
| Reported joint limits are widened by 0.15 rad | tier 1 pin; tier 3 rejects a target outside the raw XML range |
| `SimRobot` diverges from `MotorChainRobot` | tier 1 `TestSimRobotDivergence`; tier 3 identity and compat tests |
| The AC fork must be installed, not upstream | tier 1 backend presence; tier 6 |

## What CI covers

[`test.yml`](../.github/workflows/test.yml) runs on every push and PR to `main`, on Ubuntu 22.04 and macOS 15 (Python 3.13): a headless import smoke test (`import mujoco.viewer` pulls in glfw, so a box without GL libraries fails at import), `ruff` lint and format, then the default `pytest` run (tiers 1 to 3) with coverage reported as an artifact.

The macOS leg exists to catch import-time breakage only: there is no CAN adapter on a hosted runner.

[`drift.yml`](../.github/workflows/drift.yml) runs weekly and files a tracking issue when the i2rt fork falls behind upstream `main`. It does not re-run the contract tests against upstream: the contract suite imports the fork's `can_backend` module at collection time, so it would error against upstream by construction.

CI deliberately does not:

- Touch hardware. Tiers 5 and 6 run on a bench machine; a CI job that can move a robot arm needs an interlock story before it needs a YAML file.
- Gate on coverage. The connector's risk is concentrated in paths that cannot be tested without hardware; a coverage gate would reward the wrong tests. Coverage is reported, not enforced.
- Auto-merge dependency bumps. The i2rt pin is a SHA on a fork; bumping it follows the rebase procedure in [`i2rt_integration.md`](./i2rt_integration.md).

## Running locally

```sh
uv run pytest                                  # default: tiers 1 to 3, nothing moves
uv run pytest tests/test_i2rt_contract.py      # tier 1 only, after any i2rt SHA change
uv run pytest tests/io tests/features          # tiers 2 and 3
uv run ruff check src tests && uv run ruff format --check src tests
```

Hardware runs: see the per-block commands in [`yam_acceptance.md`](./yam_acceptance.md).
