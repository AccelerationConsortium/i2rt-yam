# Test plan — i2rt-yam SiLA connector

Companion to [`PLAN.md`](./PLAN.md). Section references (§9.3 etc.) point there.

## 0. Principles

1. **Nothing moves by accident.** Every test that actuates hardware is opt-in behind an explicit flag. The default `pytest` run touches no motors, on any platform.
2. **Green CI is necessary, never sufficient.** Finding 1 is the proof: `get_joint_state()` works in simulation and returns `None` on hardware. A full-green suite would have shipped that bug. Every tier below states what it *cannot* catch.
3. **Test the seams, not i2rt.** We do not re-test i2rt's control logic — that is their tested code and re-testing it is the opposite of the reuse principle. We test *our* wrapper, and we test *our assumptions about their API*.
4. **Every §9 finding gets a regression test.** They were found by reading source; they stay closed only if a test holds them closed. §7 is the traceability matrix.

---

## 1. Tier 1 — Contract tests (`tests/test_i2rt_contract.py`)

The highest-value tests in the suite, and the least conventional. They pin our assumptions about i2rt so a fork rebase or SHA bump fails in CI rather than on the bench.

| Assertion | Guards |
|---|---|
| `"get_joint_state" not in MotorChainRobot.__dict__` — asserts an **absence** | Finding 1. Note `hasattr` is **True**: the class inherits the `Robot` Protocol stub whose body is `pass`, so it returns `None` on hardware. That is precisely why a `hasattr` probe cannot see the trap |
| `get_observations` present on both `MotorChainRobot` and `SimRobot` | our chosen state-read path |
| `MujocoControlInterface.__init__` starts no threads; `_viewer is None` after construction | headless construction |
| `motor_chain.running` and `temp_record_flag` reachable (both public) | §9.5 health, temperature telemetry |
| `zero_torque_mode` zeroes `_kp`/`_kd` attributes, not just the command | §9.3 — the one-way door |
| `get_robot.py` widens joint limits by ±0.15 | §9.9 — do not derive SiLA bounds from these |
| `SimRobot.get_robot_info()` key set | §2 divergence |
| `open_can_bus` exists; darwin→gs_usb branch present | §2A fork is actually installed |
| `i2rt.__version__` / pinned SHA matches `pyproject.toml` | wrong-SDK-installed detection |

**Cannot catch:** behavioural changes that preserve signatures.

## 2. Tier 2 — Unit tests (`tests/io/`, no robot at all)

Pure logic against fakes. Fast, run on every commit.

- **Interpolation & cancellation** — the move loop reaches its target in the expected step count; a `threading.Event` set mid-move stops it within one tick; the final commanded position is the cancellation point, not the target.
- **Velocity limiting (§9.6)** — `MoveToJointPositions(far, duration=0.05)` is rejected pre-flight; per-tick step clamp caps `Δq`. Table-driven across joint ranges.
- **Pre-flight limit validation (§9.9)** — targets are validated against **raw XML limits**, not i2rt's widened `get_robot_info()` values. Explicit case: a target 0.1 rad outside XML range but inside the widened range must be **rejected**.
- **Aliasing (§13 minor)** — `command_joint_pos(get_joint_pos())` must not mutate robot state. Assert the input array is unchanged after the call, and that we passed a copy.
- **Gripper normalization** — `[0,1]` ↔ `[closed, open]` round-trip, including inverted limits where `closed > open`.
- **Error mapping** — every i2rt `RuntimeError`/`ValueError`/assert we can trigger maps to a declared SiLA error; no bare exception escapes the io layer.

**Cannot catch:** anything about real timing, threading against a live control loop, or CAN.

## 3. Tier 3 — Simulator tests (`tests/io/`, `tests/features/`, against `SimRobot`)

The default CI path (`use_simulator: true`).

- **`simulator_compat` covers every §2 gap** — one test per row of that table. Specifically: connector calls `SimRobot.start_server()` (else the sim arm never obeys gravity and every motion test is meaningless); `RobotInformation` returns sane values despite the reduced `get_robot_info()` dict; sim `Relax` calls `enable_gravity_comp()` after a move.
- **Collision equivalence** — `tests/io/test_collision_equivalence.py` holds our public-MuJoCo checker to identical verdicts against i2rt's own implementation across sampled configurations, with a guard against a vacuous pass. This replaces the structural tests that policed the old private-API dependency.
- **Collision gate (§9.7)** — a known self-colliding pose is blocked and raises `CollisionDetected`; a known-clear pose passes. **Also assert the documented limitation:** a pose driving into the ground plane is *not* blocked. Testing the gap keeps the docs honest.
- **`EmergencyStop` → `Recover` cycle (§9.3)** — after `EmergencyStop`, a move command must not silently succeed; after `Recover`, commands work again. The failure mode is "silently does nothing", so assert on *observed motion*, not on the call returning.
- **Health monitor (§9.5)** — kill the control thread in a fake, assert `MachineStatus` → `ERROR` and in-flight commands fail rather than returning stale data.
- **Feature tests** — every command and property over the CDK harness; every declared error reachable.
- **`test_create_app.py`** — boots with defaults, registers every feature. Primary smoke test.

**Cannot catch:** finding 1 class of bug (sim implements what hardware lacks), real CAN behaviour, timing, gripper force.

## 4. Tier 4 — Integration over the wire (`tests/integration/`)

In-process SiLA gRPC server + `SimRobot`, exercised through a real SiLA client — mirroring flex's `tests/integration/`.

- Observable command progress: `MoveToJointPositions` emits monotonic progress and a terminal state.
- Client-initiated cancellation mid-move actually halts (the asyncio→thread cancellation path, §9.2).
- Observable properties keep streaming **during** a move — the property-starvation regression. Assert ≥N updates received while a move is in flight.
- `Halt` preempts a running move; measure latency and assert a bound.
- Two concurrent clients interleaving `Relax`/`MoveTo` — documents current arbitration behaviour (Q5) rather than asserting correctness, until that question is answered.

**Cannot catch:** anything CAN- or hardware-specific.

## 5. Tier 5 — Hardware-in-the-loop (`tests/hardware/`)

Opt-in, layered so each flag unlocks strictly more physical risk. Modelled on flex's marker scheme.

| Flag | Unlocks |
|---|---|
| `--robot` | connect, read state, read info. **No motion.** |
| `--allow-motion` | small bounded joint moves from a known-safe start pose |
| `--gripper-actuation` | gripper open/close |
| `--torque-release` | `EmergencyStop` → `Recover`. **Requires the arm cradled or at rest** — the arm will fall |
| `--macos-can` | gs_usb backend tests (§6) |

`conftest.py` skips these by default with a clear reason. Pytest markers mirror the flags so `-m` selection works. A test requiring motion must declare its start pose and assert the arm is within tolerance of it before commanding anything.

Content: `get_observations` returns real data where sim returns nothing (torque, temperature); commanded vs achieved position under gravity; gripper force limiting engages on a compliant object; control-thread health reports correctly after an induced fault; **boot-time gripper calibration motion is observed and characterised** (§9.8) so the README can describe exactly what a restart does.

## 6. Tier 6 — macOS CAN validation (`--macos-can`)

The gs_usb path is one commit with no field history (§10 R8). Before macOS hardware is trusted beyond development, validate each failure mode the backend claims to fix — these are precisely the ones that present as "dead motor" or "works but moves nothing":

1. **Echo filtering** — read a motor ID and assert the reply arbitration ID matches. Without the filter this exhausts retries; a passing read is the assertion.
2. **No-reset shim** — open, close, and reopen the adapter in one process without a physical replug. Frames must flow after the reopen.
3. **Bit timing** — sustained 1 Mbit/s traffic with zero error frames, on each adapter model in the lab (record model + reported clock).
4. **Recovery path** — force a wedged adapter, assert `open_can_bus` recovers on retry.
5. **Linux parity** — the same read/command sequence produces equivalent results on Linux socketcan and macOS gs_usb. This is the test that says the backend swap is transparent.

Record results in `docs/yam_acceptance.md` against adapter model and firmware.

## 7. Traceability — findings to tests

| Finding | Closed by |
|---|---|
| 1 `get_joint_state` absent | Tier 1 absence assertion + no call site in tiers 2–3 |
| 2 Concurrency model | Tier 4 (cancellation, `Halt` preemption, property streaming) |
| 3 `zero_torque_mode` one-way door | Tier 3 + Tier 5 `--torque-release` cycle |
| 4 Runtime gripper calibrate unsound | Feature absent; Tier 1 pins that `detect_gripper_limits` is construction-time |
| 5 Silent control-thread death | Tier 3 fake-fault + Tier 5 induced fault |
| 6 No velocity limiting | Tier 2 table-driven rejection + Tier 5 bounded move |
| 7 Self-collision only | Tier 3 asserts both the block *and* the ground-plane gap |
| 8 Boot gripper calibration | Tier 5 characterisation + acceptance record |
| 9 Widened joint limits | Tier 2 out-of-XML-range rejection |
| 10 SimRobot divergence | Tier 3, one test per §2 row |
| §2A fork | Tier 1 backend presence + Tier 6 |

## 8. Coverage posture

Line coverage is reported, not gated — a coverage gate on a connector whose risk is concentrated in untestable-without-hardware paths rewards the wrong tests. The gate that matters is §7: every finding has a named test. Coverage is tracked on `src/unitelabs/i2rt_yam/io/` specifically, where a drop is meaningful.
