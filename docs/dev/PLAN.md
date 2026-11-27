# Plan: UniteLabs SiLA 2 connector for the I2RT YAM arm

**Target repo:** [`AccelerationConsortium/i2rt-yam`](https://github.com/AccelerationConsortium/i2rt-yam) (GitHub; began private, now public)
**Device:** I2RT YAM 6-DOF research arm + gripper, CAN bus
**Template:** [UniteLabs connector-factory](https://gitlab.com/unitelabs/cdk/connector-factory)
**Reference implementations:** [`opentrons-flex`](https://github.com/AccelerationConsortium/opentrons-flex), [`opentrons-ot2`](https://github.com/AccelerationConsortium/opentrons-ot2), [`sainsmart-relay-sila`](https://github.com/AccelerationConsortium/sainsmart-relay-sila)
**SDK source:** [`AccelerationConsortium/i2rt`](https://github.com/AccelerationConsortium/i2rt) @ `macos-gs-usb-support` — AC fork, see §2A
**Companion docs:** [`TEST_PLAN.md`](./TEST_PLAN.md) · [`CI_PLAN.md`](./CI_PLAN.md) · [`DOCS_PLAN.md`](./DOCS_PLAN.md)

> **Rev 4.** Rev 3 corrected six factual errors found in an adversarial source review (errata in §11); findings 1–6 in §9 must be closed before phase 1 ships. Rev 4 adopts the AC i2rt fork for macOS hardware support (§2A) and splits test/CI/docs planning into companion documents.

---

## 0. Governing principle

**i2rt is the canonical interface to the robot. The connector is a thin async/SiLA shell over it.**

We call i2rt's tested code paths and add only what SiLA structurally requires: asyncio marshalling, cancellation, typed errors, and progress reporting. Every place we write our own control logic must be justified in the reuse ledger (§3) — the default answer is "call theirs".

The corollary the review made concrete: *reuse is only safe where the API actually exists and is reusable at runtime.* Rev 2 reused one method that doesn't exist (`get_joint_state`), one that can't be called on a live robot (`detect_gripper_limits`), and one that is a one-way door (`zero_torque_mode`). The seams are where this connector will break, not the control logic.

On MuJoCo, since it came up: MuJoCo is not an alternative to native i2rt, it *is* i2rt. `mujoco` and `mink` are hard dependencies of the `i2rt` package. `get_yam_robot(sim=True)` returns i2rt's own `SimRobot`, their `Kinematics` is mujoco+mink, and their collision check is a MuJoCo forward pass. Using their simulator and kinematics is maximal reuse.

---

## 1. What i2rt gives us (verified against source @ `1276f63d`, tagged v1.3.1 — its `pyproject` reports a stale `1.1.2`)

### Entry point

```python
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType

robot = get_yam_robot(
    channel="can0",
    arm_type=ArmType.YAM,                   # YAM | YAM_PRO | YAM_ULTRA | YAM_ULTRA_2 | BIG_YAM | NO_ARM
    gripper_type=GripperType.LINEAR_4310,   # CRANK_4310 | LINEAR_3507 | LINEAR_4310 | FLEXIBLE_4310 | YAM_TEACHING_HANDLE | NO_GRIPPER
    zero_gravity_mode=True,
    sim=False,                              # True -> i2rt SimRobot (MuJoCo)
)
```

### `MotorChainRobot` — the control surface

| SDK call | Notes |
|---|---|
| `get_joint_pos()` | **returns a live reference, not a copy** (`motor_chain_robot.py:543`) — always `.copy()` |
| `get_observations()` | pos, vel, torque. **The only state read implemented on both `MotorChainRobot` and `SimRobot`** |
| `get_motor_torques()` | |
| `get_robot_info()` | on hardware: arm/gripper type, kp, kd, joint_limits, gripper_limits, gripper_index. **Sim returns a much smaller dict** — see §2 |
| `command_joint_pos(vec)` | the primary control primitive. **Mutates its argument in place** (`_clip_robot_joint_pos_command`, `:556`) |
| `command_joint_state({"pos","vel","kp","kd"})` | |
| `move_joints(target, time_interval_s=2.0)` | convenience: 50-step linear interp, blocking `time.sleep`, uncancellable |
| `zero_torque_mode()` | **destructive**: persistently zeroes `self._kp`/`self._kd` (`:595-600`) |
| `enter_gravity_comp_idle()` | compliant, holds against gravity |
| `update_kp_kd(kp, kd)` | the only way back from `zero_torque_mode` |
| `start_mcap_recording()` / `stop_mcap_recording()` | ROS2 MCAP of every motor frame |
| `close()` | stops control thread, releases CAN |

**`get_joint_state()` does not exist on `MotorChainRobot`.** It inherits the `Robot` Protocol stub whose body is `pass`, so it returns `None` on hardware (`robot.py:39-45`). `SimRobot` *does* implement it (`sim_robot.py:230`) — so any code using it passes CI and fails on the bench. Use `get_observations()` everywhere.

### The safety stack i2rt implements — and what it does *not* cover

| Protection | Where | Caveat |
|---|---|---|
| Joint-limit clipping on every commanded position | `_clip_robot_joint_pos_command` | silent clip, not an error |
| Gravity compensation + optional Coulomb friction | `_compute_gravity_compensation` | |
| Gripper force limiting (closed-loop, per gripper type) | `GripperForceLimiter`, `limit_gripper_force=50.0` | |
| Gripper travel clipping to calibrated `[closed, open]` | `MotorChainRobot.update` | |
| Gripper auto-calibration | `detect_gripper_limits` | **construction-time only** — see §9.4 |
| Startup joint-limit sanity check | `_check_current_qpos_in_joint_limits` | |
| Motor-chain liveness watchdog | `start_server` | **raises inside the background thread; no caller is notified** — §9.5 |
| Self-collision detection | reimplemented in `io/safety.py` on public MuJoCo, pinned to i2rt's verdicts by an equivalence test | **self-collision only** — §9.7 |
| Motor torque clipping | `MotorChainRobot.update` | **inactive by default**: `clip_motor_torque=np.inf` (`:85`) and `get_yam_robot` never sets it |

**Not covered by i2rt at all — the connector must supply it:** velocity / step-rate limiting. `ruckig` is genuinely flow_base-only, so nothing between a SiLA client and the motors rate-limits the arm (§9.6).

**The 0.15 rad margin widens limits, it does not protect.** `get_robot.py:197-198` does `joint_limits[:,0] -= 0.15; joint_limits[:,1] += 0.15`. Despite i2rt's `# safety buffer` comment, the effect is a tolerance for zero-offset drift. SiLA constraints must not be derived from these raw values (§9.9).

**Gripper command space (confirmed):** `JointMapper(index_range_map={gripper_index: gripper_limits})` means the last element of the command vector is **normalized `[0.0, 1.0]`**, mapped onto `gripper_limits = [closed, open]` radians. A YAM+gripper command is `[j1..j6 rad, grip 0..1]`.

### i2rt's own canonical control loop

`MujocoControlInterface._control_loop` is the reference for higher-level control, and it does **not** use `move_joints`:

```text
target → (cartesian) kin.ik(target, ee_site, init_q) → ok?
       → self-collision check(cmd) → blocked, or
       → robot.command_joint_pos(cmd)
```

at 5 ms `control_dt`. Our motion layer follows this gate order, but validates differently: rather than checking per tick, preflight **sweeps the whole interpolated path** through the collision check before any setpoint is issued. That matters because the collision-free set is not convex — two clear endpoints can be joined by a line that drives the arm through itself. Joint limits are a box and so remain safe to check at the endpoints; collision is the one gate that has to be swept.

### Collision checking: ours, pinned to theirs

i2rt's only collision check is underscore-private on `MujocoControlInterface`, a GUI class that does `import mujoco.viewer` at module scope and so drags in glfw. The connector therefore runs the same algorithm itself in `io/safety.py`, against the model i2rt built for this arm (`robot.xml_path`), through public `mujoco` API — no private access, no GL dependency, works headless.

Because this forks safety-critical logic, `tests/io/test_collision_equivalence.py` runs both implementations over sampled configurations and requires identical verdicts, with a guard against a vacuous pass. That behavioural pin is what makes the fork defensible, and it catches upstream changes that a structural test could not.

The trap it guards: the check consumes the RAW command vector (arm radians + normalized gripper). Feeding it a `_robot_cmd_to_qpos` expansion denormalizes twice, and genuinely colliding poses read as collision-free — verified empirically during implementation.

### Facts that shape the design

1. **The SDK is synchronous and thread-based; the CDK is asyncio.** `MotorChainRobot` runs a background control thread at >100 Hz with its own `_command_lock`/`_state_lock`.
2. **`SimRobot` is not API-compatible with `MotorChainRobot`** — divergence is wider than rev 2 claimed; see §2.
3. **Nothing in i2rt ships as a service, but the arm *is* exposed over RPC in an example.** `examples/minimum_gello/minimum_gello.py` builds a `portal` server around a follower YAM. (`ruckig` is flow_base-only; `portal` is not.) This is how someone will try to share the arm — reinforces fact 4.
4. **Exactly one process may own `can0`.** The connector must be sole owner; `minimum_gello`, teleop, and other examples cannot run concurrently.
5. **`i2rt` is not on PyPI** (404). Pinned git dependency.
6. **Dependency weight:** `mujoco`, `mink`, `viser`, `rerun-sdk`, `pygame`, `qpsolvers[quadprog]`, `ruckig==0.15.3` (sdist-only, compiles from source). CI images need `build-essential`/`cmake`.
7. **Platform: Linux *and* macOS**, via the AC fork — §2A. Rev 3's "macOS dev is simulator-only" is obsolete.

---

## 2. `SimRobot` divergence — the full list

Since `use_simulator: true` is the default and the primary CI path, `simulator_compat.py` must cover all of this:

| Gap | Consequence |
|---|---|
| No `move_joints`, `zero_torque_mode`, `enter_gravity_comp_idle`, `update_kp_kd`, recording | shim or typed "not supported in simulation" |
| `get_robot_info()` returns only `joint_limits`, `gripper_limits`, `gripper_index`, `sim`, `gravity_comp_factor` (`sim_robot.py:303`) | **no `arm_type`, `gripper_type`, `kp`, `kd`** → `RobotInformation` and the gain snapshot (§9.3) KeyError on the default boot |
| No `motor_chain` attribute | breaks the health check (§9.5) |
| Physics requires an explicit `start_server()` that `get_yam_robot(sim=True)` never calls | **the sim arm never obeys gravity unless the connector starts it** |
| `command_joint_pos` latches gravity comp off (`sim_robot.py:257`) | sim `Relax` after any move needs `enable_gravity_comp()`, not a no-op |
| Implements `get_joint_state()` (hardware does not) | the divergence trap in §1 — do not use it |

---

## 2A. Platform support — the AC i2rt fork (macOS)

We depend on **[`AccelerationConsortium/i2rt`](https://github.com/AccelerationConsortium/i2rt) @ `macos-gs-usb-support`** (`a4acb6ba`), a public fork of `i2rt-robotics/i2rt`. It is **1 commit ahead** of upstream `main` and, as of 2026-08-18, **1 behind** (upstream `1276f63d` when the fork was cut) — so we get everything §1 describes, plus macOS hardware support.

### What the commit does

Two files, `+241/-1`. `can_interface.py` changes one line — `can.interface.Bus(...)` → `open_can_bus(...)` — and all the logic lives in a new `i2rt/motor_drivers/can_backend.py`. Minimally invasive, which matters for rebasing onto upstream.

SocketCAN is a Linux kernel subsystem, so `bustype="socketcan"` fails on macOS with `OSError` errno 43. The backend substitutes python-can's **`gs_usb`** interface, which drives candleLight/CANable adapters through libusb in userspace with no kernel support. Four things had to be solved:

| Problem | Fix |
|---|---|
| `gs_usb.GsUsb.start()` calls `detach_kernel_driver(0)`, unimplemented on macOS libusb → `USBError` errno 13 before the device opens | shim makes `detach_kernel_driver` / `is_kernel_driver_active` inert on darwin only |
| `GsUsb.start()` resets the device on open; on macOS that re-enumerates it and invalidates the libusb handle — **adapter reports success, moves no frames, needs a physical replug** | `usb.core.Device.reset` shimmed to a no-op on darwin |
| gs_usb echoes every transmitted frame back with `is_rx=False`; SocketCAN does not. i2rt's receive path returns the first frame and compares arbitration IDs, so an echo is consumed *in place of* the motor's reply — every exchange exhausts retries, **indistinguishable from a dead motor** | `GsUsbBus` subclass drops non-rx frames, restoring SocketCAN semantics |
| Non-48/80 MHz adapters (e.g. 170 MHz CANable2) mis-timed by the `gs_usb` package's lookup table | bit timing derived from the adapter-reported clock via `can.BitTiming.from_sample_point` |

Plus automatic recovery: on open failure it disposes/resets the adapter, waits 0.5 s, and retries once — no physical replug.

### Why this is low-risk for the Linux deployment

The Linux path is **byte-identical to upstream**. Backend substitution is gated on `bustype == "socketcan" and sys.platform == "darwin"`; both shims early-return unless `sys.platform == "darwin"`; the non-gs_usb branch calls `can.interface.Bus` exactly as before. Production on Ubuntu is unaffected.

### What this changes for the connector

- **Channel naming is preserved.** gs_usb enumerates by integer index, and `_channel_to_index` maps trailing digits: `"can0"` → `0`. Our `can_channel: can0` config works unchanged on both platforms — no per-platform config.
- **`I2RT_CAN_BUSTYPE` env var** overrides backend selection (e.g. `slcan` for serial-firmware adapters). Surface it as a config key (§7).
- **macOS becomes a real hardware dev platform.** Developers can drive the physical arm from a Mac laptop with a CANable adapter — no Linux box, no VM. This meaningfully changes the test story: hardware-in-the-loop tests are no longer gated on lab-bench Linux access (see `TEST_PLAN.md`).
- **Two undeclared dependencies.** The commit imports `usb.core` and `gs_usb.gs_usb.GsUsb` but does **not** add them to `pyproject.toml` — i2rt declares only `python-can==4.5.0`. Our connector must declare `gs_usb` and `pyusb` itself, plus the `libusb` system library (`brew install libusb`) on macOS. This is the single most likely first-run failure and belongs in the README prerequisites.

### Fork maintenance posture

Adopting a fork is an ongoing obligation, not a one-time choice. Policy:

1. **Upstream the macOS fix to `i2rt-robotics`.** It is well-scoped, well-documented, and Linux-neutral — a good PR. If merged, the fork's reason to exist shrinks to zero and we return to pinning upstream.
2. **Until then, pin the fork by commit SHA**, never by branch name — a moving branch under a pinned-SHA discipline is the worst of both worlds.
3. **Track upstream drift in CI** (`CI_PLAN.md`): a scheduled job that reports when the fork falls behind `i2rt-robotics/i2rt@main`.
4. **The fork stays a single commit.** Rev 4 proposed adding public accessors here to replace private-API access. That is no longer needed: every private dependency was removed from the connector side instead (§10 R1), so the fork carries only the macOS CAN fix and rebasing stays cheap.

---

## 3. Repository setup (UL's prescribed steps)

```sh
pipx install uv cruft pre-commit
cruft create https://gitlab.com/unitelabs/cdk/connector-factory.git
```

| Variable | Value |
|---|---|
| `connector_name` | `I2RT YAM` |
| `project_name` | `i2rt-yam` |
| `package_name` | `i2rt_yam` |
| `__package_import_name` | `unitelabs.i2rt_yam` (derived) |
| `__protocol_name` | `I2rtYam` (derived) |
| `project_description` | `A SiLA2 connector for the I2RT YAM 6-DOF robot arm` |
| `author_full_name` | `Acceleration Consortium` |
| `author_email` | `developers@accelerationconsortium.ca` |
| `project_repo` | `https://github.com/AccelerationConsortium/i2rt-yam` |
| `communication_type` | `serial` — see Q1 |
| `env` | `uv` |

Then, verbatim from the template docs:

```sh
cd i2rt-yam
pre-commit install
git add .
SKIP=protect-main git commit -m "chore: Initial commit."
gh repo create AccelerationConsortium/i2rt-yam --private --source=. --remote=origin --push
```

`gh` is authenticated as `markzporter` with `repo` scope; org access confirmed. Pin `.cruft.json` to template commit `69585dd163662d9263d1ce0ebcc6cda3524be6c1` (what both Opentrons connectors use).

### `pyproject.toml` deltas

```toml
requires-python = ">=3.10,<3.12"
dependencies = [
    "unitelabs-cdk~=0.13.6",
    # AC fork @ macos-gs-usb-support, pinned by SHA (never by branch) — §2A
    "i2rt @ git+https://github.com/AccelerationConsortium/i2rt.git@a4acb6ba...",
    "numpy==2.2.6",       # matches i2rt's hard pin
    # Undeclared by i2rt but imported by the macOS CAN backend (§2A)
    "gs-usb; sys_platform == 'darwin'",
    "pyusb; sys_platform == 'darwin'",
]
```

macOS also needs the `libusb` system library (`brew install libusb`) — a README prerequisite, not a Python dependency.

Carry over from `opentrons-flex/pyproject.toml`: the `[tool.ruff]` block, `[tool.commitizen]` with `clog` pre-bump hooks, `[tool.cruft].skip`, the `[[tool.uv.index]]` UniteLabs index, `[tool.pytest.ini_options]` with `asyncio_mode = "auto"`.

---

## 4. Reuse ledger

### Called directly from i2rt — we write no equivalent

Robot construction and lifecycle · state reads via `get_observations` / `get_motor_torques` / `get_robot_info` · the control primitive (`command_joint_pos`, `command_joint_state`) · joint-limit clipping, gravity comp, gripper force limiting · mode transitions (`zero_torque_mode`, `enter_gravity_comp_idle`, `update_kp_kd`) · FK/IK (`Kinematics`) · self-collision checking · MCAP recording · the simulator · arm/gripper enums, joint limits, XML models.

### Written by us — with justification

| We add | Why |
|---|---|
| `RobotProxy`: dedicated worker thread + async marshalling | i2rt is synchronous, CDK is asyncio. Pure marshalling. |
| Cancellable move loop mirroring `_control_loop` | `move_joints` is uncancellable with no progress. We mirror i2rt's own loop shape; all safety still lives in `command_joint_pos`. |
| **Velocity / step-rate limiting** | Genuinely absent from i2rt for the arm (§9.6). Not reimplementation — new. |
| **Gain snapshot + `Recover`** | `zero_torque_mode` is destructive and i2rt ships no restore path (§9.3). |
| **Control-thread health monitor** | i2rt's watchdog raises into a dead thread and tells nobody (§9.5). |
| `simulator_compat` shim | §2. |
| Typed error → SiLA defined-error mapping | SiLA requires declared errors; i2rt raises `RuntimeError`/`ValueError`/asserts. |
| Pre-flight limit validation | i2rt *clips* silently; a SiLA client moving somewhere other than commanded is worse than a defined error. i2rt's clip remains the backstop. |
| `allow_torque_release` gate | Policy, not mechanism. |

---

## 5. Architecture

```text
src/unitelabs/i2rt_yam/
├── __init__.py                 # I2rtYamConfig + create_app()
├── __main__.py                 # unitelabs.cdk.run(create_app)
├── io/                         # hardware layer — no SiLA imports
│   ├── _errors.py              # typed errors -> SiLA defined errors
│   ├── _types.py
│   ├── robot_proxy.py          # worker thread + asyncio marshalling; command/observation split
│   ├── health.py               # control-thread liveness -> MachineStatus
│   ├── simulator_compat.py     # covers every gap in §2
│   ├── safety.py               # headless collision gate + pre-flight limit/velocity checks
│   ├── motion.py               # cancellable move loop mirroring i2rt's _control_loop
│   ├── gripper.py
│   ├── kinematics.py           # serialized FK/IK (shared mutable mink state)
│   ├── teach.py                # named-position store
│   └── recording.py
└── features/                   # SiLA layer — no i2rt imports
    ├── _progress.py            # copy from opentrons-flex
    ├── arm_motion.py
    ├── gripper.py
    ├── cartesian.py
    ├── teach_positions.py
    ├── trajectory.py
    └── robot_info.py
```

### `RobotProxy` — concurrency model (revised)

Rev 2's "one `asyncio.Lock` over every method" was wrong in three ways (§9.2). The revised model:

- **One dedicated worker thread** owns all motion. Cancellation is a `threading.Event` the loop checks between ticks — not task cancellation, which does not stop a thread. No per-tick `to_thread` hop (it would jitter badly at `control_dt=0.005`).
- **Split command and observation paths**, as `opentrons-flex/io/hardware_proxy.py` does. State reads must not block behind a move, or `JointPositions` freezes for the whole motion — the opposite of what an observable property is for.
- **Preemptive `Halt`** bypasses the command queue, following the flex proxy's `preemptive_halt` + lock-timeout machinery. Rev 2 copied flex's lock without the machinery that makes it livable.
- **Serialize FK/IK and collision with commands.** `CollisionChecker` uses one scratch `MjData`, and i2rt's `Kinematics.fk`/`.ik` both mutate a shared mink `_configuration` (`ik` mutates even on failure). Neither is thread-safe.
- **Always pass copies.** `get_joint_pos()` returns a live reference and `command_joint_pos` mutates its argument in place, so `command_joint_pos(get_joint_pos())` corrupts the robot's own state array.

### Safety model

| SiLA command | Behaviour |
|---|---|
| `Halt` | Preemptive. Cancel in-flight move, `command_joint_pos(current_pos.copy())` — stop and hold. Default on cancellation. |
| `Relax` | `enter_gravity_comp_idle()` (sim: also `enable_gravity_comp()`). |
| `EmergencyStop` | `zero_torque_mode()`. Gated behind `allow_torque_release` (default `false`). |
| `Recover` | `update_kp_kd(saved_gains)` + `enter_gravity_comp_idle()`. **Required** — without it `EmergencyStop` is a one-way door (§9.3). |

---

## 6. SiLA feature design

`originator="ca.accelerationconsortium"`, `category="robots"`.

### `ArmMotionController` — phase 1

| Kind | Name | Backed by |
|---|---|---|
| ObservableCommand | `MoveToJointPositions(positions, duration)` | cancellable loop over `command_joint_pos` |
| ObservableCommand | `MoveJointsRelative(deltas, duration)` | same |
| ObservableCommand | `Home` | move to configured home pose |
| UnobservableCommand | `Halt` / `Relax` / `EmergencyStop` / `Recover` | §5 |
| UnobservableCommand | `SetGains(kp, kd)` | `update_kp_kd`, config-gated |
| ObservableProperty | `JointPositions`, `JointVelocities`, `JointTorques`, `MotorTemperatures` | `get_observations`, `get_motor_torques` |
| ObservableProperty | `MachineStatus` | `IDLE`/`MOVING`/`RELAXED`/`TORQUE_RELEASED`/`COLLISION_BLOCKED`/`ERROR` |
| UnobservableProperty | `IsSimulating` | |

`MoveJointsBlocking` (verbatim `move_joints`) is **dropped** — it cannot be halted or cancelled, so exposing it over a network API is a trap. Nothing is lost: the cancellable loop covers the same ground.

Joint parameters get `constraints.Unit("rad", ...)` and per-joint bounds derived from the **raw XML limits**, not i2rt's widened `get_robot_info()["joint_limits"]` (§9.9). Velocity validated pre-flight (§9.6).

Motor temperature (`temp_mos`/`temp_rotor`, in every `JointStates`) needs `robot.temp_record_flag` set post-construction — `get_yam_robot` never sets it.

### `GripperController` — phase 1

`SetGripperPosition(position: 0..1)` observable, `Open`, `Close`. Properties: `GripperPosition`, `GripperEffort`, `GripperLimits`, `GripperType`. **No runtime `Calibrate`** — see §9.4.

### `RobotInformation` — phase 1

From `get_robot_info()`, with sim fallbacks (§2): `ArmType`, `GripperType`, `DegreesOfFreedom`, `JointLimits`, `GripperLimits`, `ControlGains`, `CanChannel`, `ConnectorVersion`, `SdkVersion`.

### `WaypointMotionController` — phase 1

`ExecuteWaypoints(waypoints)` runs a client-supplied sequence; `ReadCurrentWaypoint` returns the live pose in the same shape.

**The connector stores nothing.** An earlier design had the connector persist named poses and paths, which was wrong on two counts: it put the client's data behind an API that could not version or back it up, and it invented durable state for a device that has none — i2rt itself has no named-pose concept, only live encoder reads and MCAP trajectory recording. Teaching is therefore: relax, hand-guide, read the pose, keep it wherever its owner keeps things, send it back to replay.

### `CartesianController` — phase 2

`GetPose` (FK), `MoveToPose`, `MoveRelativeCartesian`, wrapping i2rt's proven IK→collision→command path. `ik()` returning `success=False` → `InverseKinematicsFailed`; colliding solution → `CollisionDetected`. Never a silent partial move.

### `TrajectoryController` — phase 3

`ExecuteTrajectory(waypoints, durations)`, `StartRecording`/`StopRecording` (MCAP), `ReplayTrajectory`.

---

## 7. Configuration

| Key | Default | Notes |
|---|---|---|
| `use_simulator` | `true` | i2rt `SimRobot`; connector must call its `start_server()` (§2) |
| `can_channel` | `can0` | works on both platforms; gs_usb maps `can0` → index 0 (§2A) |
| `can_bustype` | `null` | sets `I2RT_CAN_BUSTYPE`; `null` = auto (socketcan on Linux, gs_usb on macOS) |
| `arm_type` / `gripper_type` | `yam` / `linear_4310` | validated against `available_arms()` / `available_grippers()` |
| `ee_site` | `grasp_site` | `tcp_site` for teaching handle |
| `zero_gravity_mode` | `true` | start compliant |
| `enable_auto_recovery` | `false` | i2rt default is fail-fast |
| `collision_checking` | `true` | self-collision only (§9.7) |
| `max_joint_velocity` | **required** | rad/s; enforced pre-flight and per-tick (§9.6) |
| `home_position` | `null` | six joint angles in radians. `null` makes `Home` raise rather than assume all-zeros is a safe pose |
| `default_move_duration_s` | `2.0` | |
| `control_dt` | `0.005` | matches i2rt's `_control_loop` |
| `allow_torque_release` | `false` | gates `EmergencyStop` |
| `gripper_limits_override` | **persisted** | avoids re-actuating the gripper every boot (§9.8) |

All keys accept a `YAM_`-prefixed environment override. Prometheus metrics remain phase 3 and are not yet a config key.

---

## 8. Testing, CI, and docs

Detailed in companion documents:

- **[`TEST_PLAN.md`](./TEST_PLAN.md)** — six test tiers from contract tests to bench acceptance, the opt-in marker scheme that keeps hardware from moving by accident, and a traceability matrix tying every §9 finding to the test that closes it.
- **[`CI_PLAN.md`](./CI_PLAN.md)** — workflows, the Linux/macOS matrix, drift detection against upstream i2rt, and release automation.
- **[`DOCS_PLAN.md`](./DOCS_PLAN.md)** — README structure, the safety documentation that findings 3/7/8 oblige us to write, and the acceptance record.

The load-bearing pieces: `tests/test_i2rt_contract.py` (pins every i2rt API we depend on, including private access and the *absence* of `get_joint_state`), and `docs/yam_acceptance.md` (the signed bench record — green CI is necessary but never sufficient, and finding 1 is the proof).

---

## 9. Findings from review — must close 1–6 before phase 1

1. **`get_joint_state()` doesn't exist on `MotorChainRobot`** — returns `None` on hardware, works in sim. Use `get_observations()`. *(Confirmed: absent from `motor_chain_robot.py`; `robot.py:39-45` stub; `sim_robot.py:230`.)*
2. **Concurrency model rewritten** — see §5. Single lock broke `Halt` preemption, starved properties, and couldn't cancel a thread. *(Confirmed against `opentrons-flex/io/hardware_proxy.py:49-89`.)*
3. **`zero_torque_mode` is a one-way door** — persistently zeroes `_kp`/`_kd` (`:595-600`), which `command_joint_pos` then stamps on every subsequent command (`:575`). Arm stays limp, no error. Requires gain snapshot + `Recover`. *(Confirmed.)*
4. **Runtime gripper `Calibrate` is unsound** — `detect_gripper_limits` drives the motor chain directly and i2rt only calls it in `__init__` before the control thread starts; new limits can't be installed into a live robot (`JointMapper`/`GripperForceLimiter` fixed at construction). **Dropped from the feature set**; recalibration = reconstruct the robot. *(Confirmed.)*
5. **Control-thread death is silent** — watchdog, runtime joint-limit re-check, and the >25 Nm gravity guard all raise *inside* the background thread. Reads keep returning stale-but-plausible data; commands go nowhere. Needs an explicit health poll driving `MachineStatus: ERROR`. *(Confirmed.)*
6. **No velocity limiting anywhere** — `command_joint_pos` accepts arbitrary jumps, torque clip is `np.inf` by default, ruckig is flow_base-only. `MoveToJointPositions(far_away, duration=0.05)` is a violent motion that passes every listed safety layer. *(Confirmed: `:85`, and `get_yam_robot` never sets `clip_motor_torque`.)*
7. **Collision gate is self-collision only** — plane geoms and adjacent bodies are skipped (`mujoco_control_interface.py:429-432`). It will never block the arm driving into the bench, deck, or labware. Environment collision is new scope, not reuse. Phase-1 exit criterion reworded accordingly.
8. **Boot-time gripper calibration actuates the gripper on every start** — `linear_4310.yml` has `needs_calibration: true, gripper_limits: null`, so a restart while holding a vial drops or crushes it. Persist detected limits and feed back via `gripper_limits_override`.
9. **The 0.15 rad margin widens limits** — derive SiLA constraints from raw XML limits instead.
10. **`SimRobot` divergence is wider than rev 2 stated** — §2.

---

## 10. Risks

1. ~~**Dependency on i2rt internals.**~~ **CLOSED.** All five private dependencies were removed without changing i2rt: the collision check was reimplemented on public MuJoCo (pinned by an equivalence test), `clip_motor_torque` was dropped as redundant against the velocity limit, `_load_arm_config` was replaced by reading i2rt's shipped config YAML, and both thread-health reads gave way to the public `motor_chain.running`. Six contract tests were deleted with it.
2. **Fork maintenance.** We now depend on an AC fork rather than upstream. The delta is one well-scoped commit, but upstream moves: the fork went from 0 to 1 behind within a day of being pinned — but this is a standing obligation. Mitigated by the §2A policy: upstream the fix, pin by SHA, track drift in CI.
3. **Git-pinned, fast-moving dependency, no PyPI release.** Scheduled CI job building against upstream `main` so drift surfaces early.
4. **Torque-release policy.** Needs sign-off (Q2) and a physical e-stop for phase 2.
5. **Sim/hardware divergence.** §2 — and finding 1 is the proof that green CI is not sufficient. Hardware acceptance is the gate.
6. **Dependency weight.** mujoco + mink + ruckig (source build) + viser + pygame make images large and frozen-executable packaging painful.
7. **Sole CAN ownership.** Any workflow using i2rt example scripts — including the `minimum_gello` portal server — breaks once the connector runs. Needs a comms heads-up.
8. **macOS CAN maturity.** The gs_usb path is one commit with no field history. Treat macOS hardware as a *development* capability until it has bench hours; Linux remains the production target.

---

## 11. Errata — rev 2 → rev 3

Six claims corrected, all verified against source:

| Rev 2 claim | Reality |
|---|---|
| `get_joint_state()` is part of the control surface | Absent on `MotorChainRobot`; returns `None` on hardware |
| "Motor torque clipping" is an active safety layer | `clip_motor_torque` defaults to `np.inf`; `get_yam_robot` never sets it |
| Joint limits get a "0.15 rad safety buffer" | The margin **widens** the limits; it's drift tolerance, not protection |
| `portal` exists only in `i2rt/flow_base/` | `examples/minimum_gello` exposes a YAM arm over portal RPC. (`ruckig` flow_base-only was correct) |
| One `asyncio.Lock` over every method, per flex | Copied flex's lock without its preemption/priority machinery; broke `Halt` |
| `move_joints` wrapped verbatim so "nothing is lost" | Un-haltable over a network API; dropped |

---

## 12. Phasing

| Phase | Scope | Exit criterion |
|---|---|---|
| **0** | `cruft create`, private repo, CI green, `create_app` boots in simulator | CI green on an empty connector |
| **1** | `RobotProxy` (revised concurrency), `simulator_compat`, `safety`, `health`, `ArmMotionController`, `GripperController`, `RobotInformation`, `TeachPositionController` | Findings 1–6 closed; joint + gripper control against `SimRobot`; SiLA Browser drives it; **self**-collision gate proven; `EmergencyStop`→`Recover` cycle proven |
| **2** | Hardware bring-up on CAN + `CartesianController` | Signed-off bench acceptance run |
| **3** | `TrajectoryController`, MCAP recording, Prometheus metrics, systemd/Nomad packaging | Deployed and observable in Grafana |

---

## 13. Open questions

- **Q1 — `communication_type`.** Factory offers `tcp` / `serial`; both Opentrons connectors chose `tcp`. CAN is neither and it only seeds boilerplate we replace. **Recommend `serial`**; confirm, or match the siblings for fleet consistency.
- **Q2 — Torque release.** Sign off that `EmergencyStop` stays config-gated and off by default, with `Halt` as the cancellation default and `Recover` always available.
- **Q3 — Hardware config.** Which arm variant and gripper — `YAM` + `LINEAR_4310` assumed. Single arm, or a YAM Cell / bimanual setup?
- **Q4 — Environment collision.** Self-collision only is what i2rt gives us. Do we need bench/deck/labware collision checking (new scope: adding scene geoms to the MuJoCo model), or is a conservative teach-and-replay workflow sufficient?
- **Q5 — Client arbitration.** The proxy serializes calls, not sessions; two SiLA clients can interleave `Relax`/`MoveTo` at command granularity. SiLA Lock Controller, a flex-style run-authority concept, or accept it?
- ~~**Q6 — Upstream posture.**~~ **RESOLVED: no fork surgery needed.** Every private dependency was removed from our side instead, so the fork stays a single macOS commit and rebases stay cheap. The only upstream contribution still worth making is the macOS CAN fix itself (§2A).
- **Q7 — macOS scope.** Is macOS hardware support a developer convenience, or does a Mac need to drive the arm in production? The answer sets how much bench validation the gs_usb path needs before phase 2 (see `TEST_PLAN.md` §6).
