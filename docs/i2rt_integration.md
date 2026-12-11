# i2rt integration

How this connector depends on the `i2rt` SDK: what it reuses, what it adds and why, the fork it pins, and the findings that cost real hours. Read this before touching anything that imports `i2rt`.

**The dependency:** [`AccelerationConsortium/i2rt`](https://github.com/AccelerationConsortium/i2rt) @ `a4acb6ba98844b1d698c042376d24e9bc7566918` (branch `macos-gs-usb-support`, tag `v1.3.1-1`), a fork of [`i2rt-robotics/i2rt`](https://github.com/i2rt-robotics/i2rt), pinned **by SHA** in `pyproject.toml`. i2rt is not on PyPI. Its own `pyproject.toml` reports version `1.1.2`, which is stale; go by the SHA, never by `i2rt.__version__`.

## Governing principle

i2rt is the canonical interface to the robot; the connector is a thin async/SiLA shell. It calls i2rt's tested code paths and adds only what SiLA structurally requires, plus safety pieces i2rt lacks. If you find yourself writing control logic that has an i2rt equivalent, stop. MuJoCo is not an alternative to i2rt: `mujoco` and `mink` are its hard dependencies, `get_yam_robot(sim=True)` returns its own `SimRobot`, and its collision check is a MuJoCo forward pass.

## Reuse ledger

**Called directly, no equivalent written:** robot construction and lifecycle (`get_yam_robot`, `close`), state reads (`get_observations`, `get_motor_torques`, `get_robot_info`), the control primitive (`command_joint_pos`), joint-limit clipping, gravity compensation, gripper force limiting, mode transitions (`zero_torque_mode`, `enter_gravity_comp_idle`, `update_kp_kd`), kinematics, the simulator (`SimRobot`), arm/gripper enums, joint limits and XML models.

| Added by the connector | Where | Why |
|---|---|---|
| Worker thread + asyncio marshalling | `io/robot_proxy.py` | i2rt is synchronous and thread-based; the CDK is asyncio |
| Cancellable move loop mirroring i2rt's `_control_loop` | `io/motion.py` | i2rt's `move_joints` is 50 blocking `time.sleep` steps, uncancellable, with no progress. The loop keeps i2rt's gate order and `control_dt`; all low-level safety stays in `command_joint_pos` |
| Velocity limiting | `io/safety.py` `LimitValidator` | absent from i2rt for the arm (`ruckig` is mobile-base only) |
| Pre-flight limit validation against the **raw** XML limits | `io/safety.py` | i2rt clips silently, and its reported limits are widened by 0.15 rad. See [`safety.md`](./safety.md) |
| Gain snapshot + `Recover` | `io/robot_proxy.py` | `zero_torque_mode` persistently zeroes `_kp`/`_kd`; i2rt ships no restore path |
| Control-thread health monitor | `io/health.py` | i2rt's watchdogs raise inside their own thread and tell nobody |
| `SimRobot` compat shim | `io/simulator_compat.py` | `SimRobot` diverges from `MotorChainRobot` (table below) |
| Typed errors | `io/_errors.py` | SiLA needs declared error types; i2rt raises bare `RuntimeError`/`ValueError`/asserts |
| `allow_torque_release` gate | config | policy, not mechanism |

## Collision checking: ours, pinned to theirs

i2rt's only collision check is underscore-private on `MujocoControlInterface`, a GUI viewer class that imports `mujoco.viewer` (and so glfw) at module scope. Depending on it meant a private API and a GL dependency on headless boxes.

The connector runs the same check itself in `io/safety.py`, against the model i2rt built for this arm and gripper (`robot.xml_path`), through public `mujoco` API: write qpos, denormalize slide joints, project joint equality constraints, `mj_forward`, then filter contacts (skip shallower than 1e-3, plane geoms, parent-child bodies). Because this forks safety-critical logic, `tests/io/test_collision_equivalence.py` requires identical verdicts from both implementations over sampled configurations, with a guard against a vacuous pass. If i2rt changes its contact filtering, that test says so.

No private i2rt API remains in the connector. `tests/test_i2rt_contract.py` pins the public facts it relies on (including the **absence** of `get_joint_state` on `MotorChainRobot`), so a fork rebase cannot break the connector through a private rename.

## Known dependency conflict: click

i2rt pins `click<8.2.0`. The UniteLabs CDK's CLI (`connector`, `config`) uses a `deprecated` keyword on a click option that exists only in click 8.2+, so those commands raise `TypeError: Parameter.__init__() got an unexpected keyword argument 'deprecated'` at import. The connector is unaffected: `python -m unitelabs.i2rt_yam` calls the same `run(create_app)` entry point directly. Configuration therefore goes through `YAM_*` environment variables. Re-check on any fork rebase or CDK bump.

## The fork

One commit on top of upstream: macOS CAN support. SocketCAN is a Linux kernel subsystem, so upstream i2rt cannot drive hardware from a Mac. The commit changes one line in `can_interface.py` (`can.interface.Bus(...)` → `open_can_bus(...)`) and adds `i2rt/motor_drivers/can_backend.py`. **The Linux path is byte-identical to upstream**: the substitution is gated on `sys.platform == "darwin"`, and both USB shims early-return elsewhere.

Policy:

1. **Upstream the fix.** It is well-scoped and Linux-neutral. If merged, the fork's reason to exist shrinks to zero.
2. **Pin by commit SHA, never by branch.** The contract tests verify the installed commit matches the pin.
3. **Track drift in CI.** [`drift.yml`](../.github/workflows/drift.yml) runs weekly and files a tracking issue when the fork falls behind upstream `main`. It does not run the contract tests against upstream: they import the fork's `can_backend` at collection time and would fail by construction.

### Rebase / SHA-bump procedure

1. Rebase `macos-gs-usb-support` onto upstream `main` in the fork repo.
2. Re-verify: the darwin gate still exists; the Linux path is still byte-identical (`git diff upstream/main -- . ':!*/can_backend.py' ':!*can_interface.py'` is empty apart from the one-line call-site change); `gs_usb`/`pyusb` are still undeclared by i2rt (if upstream declares them, drop the darwin extras here).
3. Run the contract tests against the rebased SHA: `uv run pytest tests/test_i2rt_contract.py`. Every failure is an invalidated assumption; fix the connector or the fork, never delete the assertion without understanding what changed.
4. Bump the SHA in `pyproject.toml` and at the top of this file, `uv lock`, run the full suite.
5. Re-read this document and [`safety.md`](./safety.md) for claims tied to line numbers or behaviours; update them in the same PR.
6. The acceptance record ([`yam_acceptance.md`](./yam_acceptance.md)) is invalidated by an SDK change on any path it exercised; plan a re-run.

## The gs_usb backend (macOS CAN)

Two of these failure modes present identically. If macOS CAN misbehaves, diagnose against this table before blaming the motor or the adapter.

| Problem | How it presents unfixed | Fix in the fork |
|---|---|---|
| `gs_usb.GsUsb.start()` calls `detach_kernel_driver(0)`, unimplemented on macOS libusb | `usb.core.USBError` errno 13 before the device opens | `detach_kernel_driver` / `is_kernel_driver_active` shimmed inert, darwin only |
| `GsUsb.start()` resets the device on open; macOS re-enumerates it and invalidates the libusb handle | **Looks like a dead motor**: the adapter reports success but moves no frames; only a physical replug clears it | `usb.core.Device.reset` shimmed to a no-op, darwin only |
| gs_usb echoes every transmitted frame back; i2rt's receive path takes the first frame, so the echo is consumed in place of the motor's reply | **Also looks like a dead motor**: every exchange exhausts its retries | `GsUsbBus` subclass drops non-rx frames, restoring SocketCAN semantics |
| Non-48/80 MHz adapters (e.g. the 170 MHz CANable2) mis-timed by the `gs_usb` package's clock table | Bus errors at 1 Mbit/s on specific adapter models | Bit timing derived from the adapter-reported clock via `can.BitTiming.from_sample_point` |

On open failure the backend disposes/resets the adapter, waits 0.5 s and retries once.

- **Channel naming is preserved:** the backend maps trailing digits (`"can0"` → index 0), so `can_channel: can0` is correct on both platforms.
- **Two undeclared dependencies:** the backend imports `usb.core` (pyusb) and `gs_usb`; i2rt declares neither, so this connector does (darwin-only markers), plus `libusb` via Homebrew. Missing libusb presents as `usb.core.NoBackendError: No backend available`.
- **`I2RT_CAN_BUSTYPE`** overrides backend selection (e.g. `slcan`); surfaced as the `can_bustype` config key.
- **No field history.** Tier 6 of [`testing.md`](./testing.md) validates each row above against a real adapter; results go in [`yam_acceptance.md`](./yam_acceptance.md). Until then, Linux is the production target.

## Hard-won findings

Established empirically against the pinned fork. Most are pinned by a contract or unit test (see the traceability table in [`testing.md`](./testing.md)).

1. **The collision check takes the raw command, never a qpos expansion.** i2rt's `_control_loop` passes the raw 7-element command (arm radians plus normalized `[0, 1]` gripper) straight to the check, which denormalizes slide joints internally. Feeding it `_robot_cmd_to_qpos` output denormalizes the gripper twice, and genuinely colliding poses read as clear. `CollisionChecker` writes the raw command with `n = min(num_dofs, model.nq)`, as i2rt does; the equivalence test would catch a regression.
2. **`hasattr(MotorChainRobot, "get_joint_state")` is True, and the method is a stub.** It is inherited from the `Robot` Protocol with body `pass`, so it returns real data on `SimRobot` and `None` on hardware. Never call it; use `get_observations()`. The contract test pins `"get_joint_state" not in MotorChainRobot.__dict__`.
3. **`SimRobot` copies defensively where hardware does not.** `SimRobot.get_joint_pos` returns a copy and its `command_joint_pos` copies before clipping; `MotorChainRobot` does neither (`get_joint_pos` is a live reference, `command_joint_pos` mutates its argument in place). A missing `.copy()` passes every simulator test and corrupts state only on the real arm. Always copy before passing an array to `command_joint_pos`.
4. **Gripper observations are already normalized on both backends.** `get_observations()["gripper_pos"]` is in `[0, 1]` on hardware too (`JointMapper.to_command_joint_pos_space`). `io/gripper.py` does no conversion on reads; adding one "for hardware" would double-convert. The linear map handles inverted hardware limits (closed > open in motor radians) without special casing.
5. **mink's `ConfigurationLimit` uses the raw model limits.** IK output always passes the raw-limit pre-flight validation; deriving validation from the widened limits would create targets IK can never reach but commands would accept.
6. **Data layout.** `num_dofs` is 7: six arm joints plus the gripper at index 6. The command vector is `[j1..j6 radians, gripper 0..1]`. `get_observations()` splits them: `joint_*` are the six arm joints, `gripper_*` are separate scalars. `io/_types.py` (`JointVector`) is the one place the flat array is assembled and taken apart. CDK note: `constraints.SIUnit` has no radian; angles are `SIUnit.DIMENSIONLESS` with unit label `rad`. Motion commands use `sila.ExecutionMode.SINGLE`.
7. **`SimRobot` divergence.** `use_simulator: true` is the default and the primary CI path, so every gap needs a shim or a typed not-supported-in-simulation error (`io/simulator_compat.py`):

   | Gap | Consequence |
   |---|---|
   | No `move_joints`, `zero_torque_mode`, `enter_gravity_comp_idle`, `update_kp_kd`, MCAP recording | shim or `NotSupportedInSimulationError` |
   | `get_robot_info()` returns only `joint_limits`, `gripper_limits`, `gripper_index`, `sim`, `gravity_comp_factor` | `RobotInformation` and the gain snapshot need sim fallbacks (gains come from i2rt's shipped `robots/config/*.yml`) |
   | No `motor_chain` attribute | health check needs a sim path |
   | Physics needs an explicit `start_server()` that `get_yam_robot(sim=True)` never calls | without it the sim arm never obeys gravity and motion tests are meaningless |
   | `command_joint_pos` latches gravity comp off | sim `Relax` must call `enable_gravity_comp()` |
   | Implements `get_joint_state()` | finding 2 |

## Standing obligations

- A new finding about i2rt goes in this file (and [`safety.md`](./safety.md) if user-visible), in the same PR as the code that depends on it.
- A fork rebase or SHA bump follows the procedure above.
- When a contract test fails, an assumption in this document is stale; update both together.
