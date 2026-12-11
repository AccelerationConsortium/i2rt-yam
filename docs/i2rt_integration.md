# i2rt integration — the handover document

How this connector depends on the `i2rt` SDK: what we reuse, what we wrote and why, the private APIs we reach into, the fork we pin, and the findings that cost real hours to establish. If you are inheriting this repo, read this before touching anything that imports `i2rt`.

**The dependency:** [`AccelerationConsortium/i2rt`](https://github.com/AccelerationConsortium/i2rt) @ `a4acb6ba98844b1d698c042376d24e9bc7566918` (branch `macos-gs-usb-support`, tag `v1.3.1-1`), a public fork of [`i2rt-robotics/i2rt`](https://github.com/i2rt-robotics/i2rt), pinned **by SHA** in `pyproject.toml`. At the time of pinning the fork was 1 commit ahead, 0 behind upstream `main` (`1276f63d`). i2rt is not on PyPI; it is a git dependency. Note its own `pyproject.toml` reports version `1.1.2`, which is stale — go by the SHA, never by `i2rt.__version__`.

## Governing principle

**i2rt is the canonical interface to the robot; the connector is a thin async/SiLA shell.** We call i2rt's tested code paths and add only what SiLA structurally requires, plus safety pieces i2rt genuinely lacks. Every deviation from "call theirs" is justified in the ledger below — if you find yourself writing control logic that has an i2rt equivalent, stop and re-read this section.

MuJoCo is not an alternative to i2rt, it *is* i2rt: `mujoco` and `mink` are hard dependencies of the package, `get_yam_robot(sim=True)` returns i2rt's own `SimRobot`, their `Kinematics` is mujoco+mink, and their collision check is a MuJoCo forward pass.

## Reuse ledger

### Called directly from i2rt — we write no equivalent

Robot construction and lifecycle (`get_yam_robot`, `close`) · state reads (`get_observations`, `get_motor_torques`, `get_robot_info`) · the control primitive (`command_joint_pos`, `command_joint_state`) · joint-limit clipping, gravity compensation, gripper force limiting · mode transitions (`zero_torque_mode`, `enter_gravity_comp_idle`, `update_kp_kd`) · FK/IK (`Kinematics`) · MCAP recording · the simulator (`SimRobot`) · arm/gripper enums, joint limits, XML models.

### Written by us — with justification

| We add | Where | Why |
|---|---|---|
| Worker thread + asyncio marshalling | `io/robot_proxy.py` (in development) | i2rt is synchronous and thread-based; the CDK is asyncio. Pure marshalling. |
| Cancellable move loop mirroring i2rt's `_control_loop` | `io/` motion layer | i2rt's `move_joints` is 50 blocking `time.sleep` steps, uncancellable, with no progress — a trap over a network API. We mirror i2rt's own loop *shape* (gate order, `control_dt`); all low-level safety stays in `command_joint_pos`. Prototyped in `scripts/yam_motion.py`. |
| Velocity / step-rate limiting | `io/safety.py` `LimitValidator` | Genuinely absent from i2rt for the arm (`ruckig` is flow_base/mobile-base only). New, not reimplementation. |
| Pre-flight limit validation against **raw** XML limits | `io/safety.py` | i2rt silently clips, and its reported limits are widened by ±0.15 rad. See [`safety_model.md`](./safety_model.md). |
| Gain snapshot + `Recover` | proxy layer | `zero_torque_mode` persistently zeroes `_kp`/`_kd`; i2rt ships no restore path. |
| Control-thread health monitor | `io/health.py` (in development) | i2rt's watchdogs raise inside their own background thread and tell nobody. |
| `simulator_compat` shim | `io/simulator_compat.py` (in development) | `SimRobot` diverges from `MotorChainRobot` — see the divergence table below. |
| Typed errors → SiLA defined errors | `io/_errors.py` | SiLA needs declared error types; i2rt raises bare `RuntimeError`/`ValueError`/asserts. |
| Named-position store | `io/teach.py` | Persistence is out of i2rt's scope. |
| `allow_torque_release` gate | config | Policy, not mechanism. |

## Collision checking: why we do not use i2rt's

i2rt ships exactly one collision check, and it is underscore-private on `MujocoControlInterface` — a class whose purpose is a MuJoCo GUI viewer, which does `import mujoco.viewer` at module scope and so pulls in glfw. Depending on it meant a private API, a GL dependency on headless boxes, and a set of structural tests that could only assert the symbol still existed.

The connector instead runs the check itself in `io/safety.py`, against the model i2rt already built for this arm and gripper (`robot.xml_path`), through public `mujoco` API. That is roughly forty lines: write qpos, denormalize slide joints, project joint equality constraints, `mj_forward`, then filter contacts (skip shallower than 1e-3, skip plane geoms, skip parent-child bodies).

**This forks safety-critical logic, so it is pinned by behaviour, not by hope.** `tests/io/test_collision_equivalence.py` runs our checker and i2rt's over the same sampled configurations and requires identical verdicts, with a guard asserting the sample set contains both collisions and non-collisions so it cannot pass vacuously. If i2rt changes its contact filtering, that test disagrees and says so — which is exactly what a structural "does the private method still exist" test could not do.

The trap that motivated the equivalence test is recorded in *Hard-won findings* below: feeding `_robot_cmd_to_qpos` output into the check denormalizes twice and reports genuinely colliding poses as clear.

### No private i2rt APIs remain

The connector uses i2rt purely as a library. Four other private dependencies existed during development and were removed without changing i2rt:

| Was | Now |
|---|---|
| `_clip_motor_torque` (written post-construction because `get_yam_robot` will not pass it through) | feature dropped — the connector's velocity limit is the real protection and the clip was redundant |
| `_load_arm_config` (simulator gain synthesis) | reads i2rt's shipped `robots/config/*.yml`, the same data file its loader reads |
| `_server_thread` (health) | the public `motor_chain.running` was already the primary signal |
| `_physics_thread` (simulator health) | dropped; no public signal exists, and reaching into a private handle to watch a dev-only backend is not a trade worth making |

Consequence for maintenance: a fork rebase can no longer break the connector through a private rename. `tests/test_i2rt_contract.py` still pins the *public* API facts the connector is built on — including the **absence** of `get_joint_state` on `MotorChainRobot` — but it no longer polices internals, and lost six tests when this dependency went away.

## Known dependency conflict: click

i2rt pins `click<8.2.0`. The UniteLabs CDK's CLI (`connector start`) uses a
`deprecated` keyword on a click option that only exists in click 8.2+, so the
CLI raises `TypeError: Parameter.__init__() got an unexpected keyword argument
'deprecated'` at import. The connector itself is unaffected — `python -m
unitelabs.i2rt_yam` calls the same `run(create_app)` entry point directly.

Re-check this on any fork rebase or CDK bump; if i2rt relaxes the pin, the CLI
starts working with no change here.

## The fork: purpose and maintenance policy

### Purpose

One commit on top of upstream: macOS CAN support. SocketCAN is a Linux kernel subsystem, so upstream i2rt cannot drive hardware from a Mac at all. The commit touches two files — `can_interface.py` changes one line (`can.interface.Bus(...)` → `open_can_bus(...)`) and all logic lives in the new `i2rt/motor_drivers/can_backend.py` — deliberately minimal so rebasing onto upstream stays cheap.

**The Linux path is byte-identical to upstream.** The backend substitution is gated on `bustype == "socketcan" and sys.platform == "darwin"`, and both USB shims early-return unless on darwin. Production on Ubuntu is unaffected by the fork's existence.

### Policy (docs/dev/PLAN.md §2A)

1. **Upstream the fix.** It is well-scoped and Linux-neutral — a good PR to `i2rt-robotics/i2rt`. If merged, the fork's reason to exist shrinks to zero and we return to pinning upstream.
2. **Pin by commit SHA, never by branch name.** A moving branch under a pinned-SHA discipline is the worst of both worlds. The pin lives in `pyproject.toml`; the contract tests verify the installed code actually matches it.
3. **Track drift in CI.** [`.github/workflows/drift.yml`](../.github/workflows/drift.yml) runs weekly and reports when the fork falls behind upstream `main`, filing a tracking issue rather than reddening CI.

   It does **not** try to validate our API assumptions against upstream. An earlier version did, and could not work: `tests/test_i2rt_contract.py` imports the fork's `can_backend` module at collection time, so it errors against upstream by construction and would have reported a false breakage every week. Checking the contract is step 3 of the rebase procedure below, run against the rebased SHA where the answer is meaningful.

### Rebase / SHA-bump procedure

Referenced by the drift workflow's tracking issues; keep it current.

1. Rebase `macos-gs-usb-support` onto upstream `main` in the fork repo.
2. Re-verify the §2A claims: the darwin gate still exists, the Linux path is still byte-identical (`git diff upstream/main -- . ':!*/can_backend.py' ':!*can_interface.py'` should be empty apart from the one-line call-site change), and `gs_usb`/`pyusb` are still undeclared by i2rt (if upstream declares them, drop our darwin extras).
3. Run the tier 1 contract tests against the rebased SHA: `uv run pytest tests/test_i2rt_contract.py`. Every failure is an invalidated assumption — fix the connector or the fork, never delete the assertion without understanding what changed.
4. Bump the SHA in `pyproject.toml` (and the SHA cited at the top of this file), `uv lock`, run the full suite.
5. Re-read this document and the README safety section for claims tied to specific line numbers or behaviours; update them in the same PR.
6. The hardware acceptance record ([`yam_acceptance.md`](./yam_acceptance.md)) is invalidated by an SDK change on any path it exercised — plan a re-run before trusting the bench claims again.

## The gs_usb backend (macOS CAN)

What the fork's `can_backend.py` fixes, and — because two of the failure modes present identically — how each one looks when it is *not* fixed. If macOS CAN misbehaves, diagnose against this table before blaming the motor or the adapter.

| Problem | How it presents unfixed | Fix in the fork |
|---|---|---|
| `gs_usb.GsUsb.start()` calls `detach_kernel_driver(0)`, unimplemented on macOS libusb | `usb.core.USBError` errno 13 before the device even opens | `detach_kernel_driver` / `is_kernel_driver_active` shimmed inert, darwin only |
| `GsUsb.start()` resets the device on open; macOS re-enumerates it and invalidates the libusb handle | **Looks like a dead motor**: the adapter reports success but moves no frames; only a physical replug clears it | `usb.core.Device.reset` shimmed to a no-op, darwin only |
| gs_usb echoes every transmitted frame back (`is_rx=False`); SocketCAN does not. i2rt's receive path takes the first frame and compares arbitration IDs, so the echo is consumed *in place of* the motor's reply | **Also looks like a dead motor**: every exchange exhausts its retries. Indistinguishable from the reset failure above from the outside | `GsUsbBus` subclass drops non-rx frames, restoring SocketCAN semantics |
| Non-48/80 MHz adapters (e.g. the 170 MHz CANable2) mis-timed by the `gs_usb` package's clock lookup table | Bus errors / garbage at 1 Mbit/s on specific adapter models | Bit timing derived from the adapter-reported clock via `can.BitTiming.from_sample_point` |

Plus automatic recovery: on open failure the backend disposes/resets the adapter, waits 0.5 s, and retries once — no physical replug.

Operational notes:

- **Channel naming is preserved:** gs_usb enumerates by integer index, and the backend maps trailing digits (`"can0"` → index 0), so `can_channel: can0` is correct on both platforms. Do not "fix" it per platform.
- **Two undeclared dependencies:** the backend imports `usb.core` (pyusb) and `gs_usb`, but i2rt's `pyproject.toml` declares neither — **this connector declares them itself** (darwin-only markers), plus the `libusb` system library via Homebrew. Missing libusb presents as `usb.core.NoBackendError: No backend available`.
- **`I2RT_CAN_BUSTYPE`** overrides backend selection (e.g. `slcan` for serial-firmware adapters); surfaced as the `can_bustype` config key.
- **No field history.** The gs_usb path is one commit, validated nowhere yet. Tier 6 of `docs/dev/TEST_PLAN.md` validates each row of the table above against a real adapter; results go in [`yam_acceptance.md`](./yam_acceptance.md). Until then, macOS hardware is a development convenience; Linux is the production target.

## Hard-won findings (verified during implementation)

Each of these was established empirically against the pinned fork and will save you hours. Most are also pinned by a contract or unit test — if you change related code, check the traceability matrix in `docs/dev/TEST_PLAN.md` §7.

### 1. The collision check takes the RAW command, never a qpos expansion

This applies to our `CollisionChecker` and to i2rt's `_has_self_collision` alike — the algorithm is the same, so the trap is the same. `MujocoControlInterface` exposes both `_robot_cmd_to_qpos` (expands a robot command to a full model qpos) and `_has_self_collision`, and it is tempting to compose them. **Do not.** i2rt's own `_control_loop` passes the RAW 7-element command — arm radians plus normalized `[0, 1]` gripper — straight to `_has_self_collision`, which performs its own slide-joint denormalization and equality-constraint projection internally. Feeding it the qpos expansion denormalizes the gripper **twice**, and the corrupted configuration makes genuinely colliding poses read as collision-free. Verified empirically: known self-colliding poses pass the check when the qpos expansion is passed. `io/safety.py`'s `CollisionChecker` writes the raw command with `n = min(num_dofs, model.nq)`, exactly as i2rt's loop does, and the equivalence test would catch it if that ever changed.

### 2. `hasattr(MotorChainRobot, "get_joint_state")` is True — and the method is a stub

`MotorChainRobot` inherits `get_joint_state` from the `Robot` Protocol, whose body is `pass` — so `hasattr` is `True` on both classes, the call succeeds on both, and it returns real data on `SimRobot` but **`None` on hardware**. A full-green simulator suite would ship this bug. Never call it; use `get_observations()`. The contract test pins the sharp version of the fact: `"get_joint_state" not in MotorChainRobot.__dict__` (an `hasattr` check would pass trivially and guard nothing).

### 3. `SimRobot` copies defensively where hardware does not

`SimRobot.get_joint_pos` returns `.copy()` and its `command_joint_pos` copies before clipping. `MotorChainRobot` does **neither**: `get_joint_pos` returns a live reference into robot state, and `command_joint_pos` mutates its argument in place (`_clip_robot_joint_pos_command`). Consequence: a missing `.copy()` passes every simulator test and corrupts state only on the real arm — `command_joint_pos(get_joint_pos())` writes clipped values back into the robot's own state array. Rule: always `.copy()` (or otherwise allocate) before passing any array to `command_joint_pos`, even when the simulator makes it look unnecessary.

### 4. Gripper observations are already normalized — on both backends

`get_observations()["gripper_pos"]` is in the normalized `[0, 1]` command space on hardware too, not motor radians: `MotorChainRobot._motor_state_to_joint_state` converts via `JointMapper.to_command_joint_pos_space`. So `io/gripper.py` does no unit conversion on reads, and adding one "for hardware" would double-convert. The `opening_to_radians` / `radians_to_opening` helpers exist only for reporting calibrated travel, not for the command path. The linear map also handles inverted hardware limits (closed > open in motor radians) with no special casing.

### 5. mink's `ConfigurationLimit` uses the RAW model limits

i2rt widens the limits it *reports and clips to* by ±0.15 rad, but its IK does not follow suit: mink's default `ConfigurationLimit` constrains solutions to the raw MJCF joint ranges. IK output therefore always passes our raw-limit pre-flight validation, and deriving validation from the widened limits would create a band of targets that IK can never reach but commands would accept. One more reason validation reads the XML (see [`safety_model.md`](./safety_model.md)).

### 6. Data layout

`num_dofs` is 7: six arm joints plus the gripper at index 6. The command vector is `[j1..j6 radians, gripper 0..1]`. `get_observations()` splits them: `joint_pos`/`joint_vel`/`joint_eff` are the six arm joints, `gripper_pos`/`gripper_vel`/`gripper_eff` are separate scalars. `io/_types.py` (`JointVector`) is the one place the flat array is assembled and taken apart.

CDK note: `constraints.SIUnit` has no radian; angles are `SIUnit.DIMENSIONLESS` with unit label `rad`. Motion commands use `sila.ExecutionMode.SINGLE`.

### 7. `SimRobot` divergence — the compat surface

`use_simulator: true` is the default and the primary CI path, so every gap below needs a shim or a typed "not supported in simulation" error (`io/simulator_compat.py`, in development):

| Gap | Consequence |
|---|---|
| No `move_joints`, `zero_torque_mode`, `enter_gravity_comp_idle`, `update_kp_kd`, MCAP recording | shim or `NotSupportedInSimulationError` |
| `get_robot_info()` returns only `joint_limits`, `gripper_limits`, `gripper_index`, `sim`, `gravity_comp_factor` — no `arm_type`, `gripper_type`, `kp`, `kd` | `RobotInformation` and the gain snapshot need sim fallbacks |
| No `motor_chain` attribute | health check needs a sim path |
| Physics needs an explicit `start_server()` that `get_yam_robot(sim=True)` never calls | the sim arm never obeys gravity unless the connector starts it — motion tests are meaningless without |
| `command_joint_pos` latches gravity comp off | sim `Relax` must call `enable_gravity_comp()`, not no-op |
| Implements `get_joint_state()` (hardware does not) | finding 2 above |

## Standing obligations

- **A new finding about i2rt** goes in this file (and the README safety section if user-visible), in the same PR as the code that depends on it.
- **A fork rebase or SHA bump** follows the procedure above.
- **The contract tests are the early-warning system.** When one fails, an assumption in this document is stale — update both together.
