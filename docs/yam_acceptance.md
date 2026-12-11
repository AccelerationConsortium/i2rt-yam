# YAM hardware acceptance record

The signed bench record for this connector. **A hardware combination is not "verified" in the README until it has a completed, signed entry here.** Green CI is necessary, never sufficient: the suite has already caught one bug class (`get_joint_state`) that passes in simulation and fails only on hardware.

> **Status: no acceptance run has been performed yet.** Everything below is an empty template, to be filled in on the bench. It records tiers 5–6 of [`testing.md`](./testing.md); the pytest flags for each block are listed with it. Copy the whole "Run record" section for each new run — records are append-only, never edited after sign-off.

Before starting, read the README Safety section end to end. In particular: have a plan for the boot-time gripper motion (block 2), and do not run block 6 unless the arm is cradled or resting — **it will fall**.

---

## How to run each tier

Flags are layered: each unlocks strictly more physical risk, and every flag a
test needs must be passed or it skips. Work down this list in order, and stop
at the first surprise.

```sh
# 5a  read-only: connect and read. Nothing moves. Run this first, always.
uv run pytest tests/hardware/test_readonly.py --robot -v

# 5b  bounded motion: small deltas from a verified start pose, returned after.
#     Clear the workspace. Keep the e-stop in reach.
uv run pytest tests/hardware/test_motion.py --robot --allow-motion -v

# 5c  gripper: run with the gripper EMPTY.
uv run pytest tests/hardware/test_gripper.py --robot --gripper-actuation -v

# 5d  torque release: THE ARM WILL FALL. Cradle or rest it first, keep clear.
uv run pytest tests/hardware/test_torque_release.py --robot --torque-release -v

# 6   macOS gs_usb CAN backend (macOS host with a CANable/candleLight adapter).
uv run pytest tests/hardware/test_macos_can.py --robot --macos-can -v
```

Several tests attach measurements via `record_property` — tracking error, coast
distance after `Halt`, sag after torque release, motor temperatures, gripper
travel. Run with `--junit-xml=acceptance.xml` to capture them, and copy the
numbers into the tables below rather than paraphrasing them.

## Run record — (copy this section per run)

### Unit under test

| Field | Value |
|---|---|
| Date | |
| Operator (name, signature) | |
| Arm variant (`YAM` / `YAM_PRO` / ...) | |
| Arm serial number | |
| Motor firmware version(s) | |
| Gripper type / serial | |
| CAN adapter model | |
| CAN adapter firmware | |
| Adapter clock (tier 6 only, adapter-reported MHz) | |

### Software under test

| Field | Value |
|---|---|
| Connector version / commit | |
| i2rt fork SHA (from `pyproject.toml`) | |
| Host OS + version | |
| Python version | |
| CAN path (`socketcan` / `gs_usb` / `slcan`) | |
| Config file used (attach or reference) | |
| `max_joint_velocity` used (rad/s) | |

### Block 1 — Connect and read (tier 5, `--robot`, no motion)

```sh
uv run pytest -m hardware --robot
```

| Check | Result | Pass |
|---|---|---|
| Connector boots against the physical arm; no errors in log | | ☐ |
| `get_observations()` returns live position/velocity/torque (nonzero torque under gravity) | | ☐ |
| Motor temperatures reported (`temp_record_flag` path) | | ☐ |
| `get_robot_info()` matches the physical configuration (arm type, gripper type, gripper index) | | ☐ |
| Joint readout matches a tape-measure sanity pose (record pose and readout) | | ☐ |

### Block 2 — Boot-time gripper calibration characterisation (tier 5, `--robot --gripper-actuation`)

i2rt calibrates gripper travel at construction, so the gripper actuates through its full travel on every connector start. Characterise it so the README's description stays accurate. **Gripper must be empty.**

| Observation | Value |
|---|---|
| Motion observed on boot (describe: direction, extent, duration) | |
| Detected `gripper_limits` `[closed, open]` (radians, from log/info) | |
| Limits persisted via `gripper_limits_override` and re-boot performed | ☐ |
| With override set: boot produces **no** gripper motion | ☐ |
| Restart-while-holding risk communicated to lab users of this bench | ☐ |

### Block 3 — Bounded motion (tier 5, `--robot --allow-motion`)

```sh
uv run pytest -m motion --robot --allow-motion
```

Arm starts from the declared known-safe pose; tests assert the start pose before commanding anything.

| Check | Result | Pass |
|---|---|---|
| Start pose declared and verified (record it) | | ☐ |
| Small bounded joint moves complete; commanded vs achieved error under gravity (record max error, rad) | | ☐ |
| Velocity limit respected: observed peak joint velocity ≤ configured `max_joint_velocity` (record both) | | ☐ |
| Out-of-limit target rejected pre-flight with `JointLimitError` (arm does not move) | | ☐ |
| Too-fast move rejected pre-flight with `VelocityLimitError` (arm does not move) | | ☐ |
| `Halt` mid-move: arm stops and holds; record stop latency | | ☐ |
| `Relax`: arm goes compliant and holds against gravity; hand-guiding works | | ☐ |

### Block 4 — Gripper actuation (tier 5, `--robot --gripper-actuation`)

```sh
uv run pytest -m gripper_actuation --robot --gripper-actuation
```

| Check | Result | Pass |
|---|---|---|
| Open / close through commanded fractions; observed opening tracks command | | ☐ |
| Force limiting engages on a compliant object (record object; stall is gentle, object undamaged) | | ☐ |
| Normalized readout consistent with commanded value (no double conversion) | | ☐ |

### Block 5 — Control-thread health (tier 5, `--robot`)

| Check | Result | Pass |
|---|---|---|
| Induced fault (per test procedure) drives `MachineStatus` → `ERROR` | | ☐ |
| In-flight/subsequent commands fail with `RobotUnavailableError`, not stale success | | ☐ |

### Block 6 — EmergencyStop → Recover cycle (tier 5, `--robot --torque-release`)

```sh
uv run pytest -m torque_release --robot --torque-release
```

**THE ARM WILL FALL.** Cradle it or ensure it is at rest before starting. Requires `allow_torque_release: true` in the run config.

| Check | Result | Pass |
|---|---|---|
| Arm cradled / at rest; drop path clear | | ☐ |
| `EmergencyStop` releases torque (arm goes limp; describe observed motion) | | ☐ |
| While torque-released: motion command is **refused with a typed error** — it must not silently no-op | | ☐ |
| `Recover` restores gains; arm holds against gravity again | | ☐ |
| Post-`Recover` move completes normally | | ☐ |

### Block 7 — macOS gs_usb CAN validation (tier 6, `--macos-can`)

Only for macOS + candleLight/CANable runs. Each row is a failure mode the fork claims to fix ([`i2rt_integration.md`](./i2rt_integration.md), gs_usb table); record adapter model and reported clock above.

```sh
uv run pytest -m macos_can --macos-can
```

| Check | Result | Pass |
|---|---|---|
| Echo filtering: motor read returns the motor's reply (matching arbitration ID), not the TX echo | | ☐ |
| No-reset shim: open → close → reopen in one process, frames flow after reopen, no physical replug | | ☐ |
| Bit timing: sustained 1 Mbit/s traffic, zero error frames (record duration) | | ☐ |
| Recovery path: wedged adapter recovers via `open_can_bus` retry without replug | | ☐ |
| Linux parity: same read/command sequence gives equivalent results on Linux socketcan (reference run recorded) | | ☐ |

### Deviations, anomalies, and notes

(Anything observed that the checklist did not ask about — unexpected noises, drift, thermal behaviour, log warnings. "None" must be written deliberately, not left blank.)

### Verdict

| Field | Value |
|---|---|
| Blocks completed | |
| Blocks passed | |
| Hardware combination approved for README "Verified hardware" table? | ☐ yes ☐ no |
| Operator signature / date | |
| Reviewer signature / date | |

---

## Completed runs

None yet.

| Date | Arm serial | Host / CAN path | Blocks passed | Verdict |
|---|---|---|---|---|
| — | — | — | — | — |
