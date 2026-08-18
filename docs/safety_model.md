# Safety model — design rationale

The long-form version of the README's Safety section. The README tells an operator what to do; this document explains why the connector is built the way it is, with references to the i2rt source facts each decision rests on (verified against the pinned fork, `AccelerationConsortium/i2rt @ a4acb6ba`; see [`i2rt_integration.md`](./i2rt_integration.md)).

**Status:** the mechanisms described here are implemented in `src/unitelabs/i2rt_yam/io/` (`safety.py`, `gripper.py`, `_errors.py`). The SiLA feature layer that exposes them (`Halt`/`Relax`/`EmergencyStop`/`Recover`, the move commands) is still being implemented. Nothing here has been validated on physical hardware yet — see [`yam_acceptance.md`](./yam_acceptance.md).

## The premise

i2rt is the canonical interface to the robot, and it ships a real safety stack: joint-limit clipping on every commanded position, gravity compensation, closed-loop gripper force limiting, gripper travel clipping, a startup joint-limit sanity check, and a self-collision check. The connector reuses all of it.

But three of the protections a reasonable user would *assume* exist do not:

1. **Environment collision checking** — the collision check is self-collision only.
2. **Velocity limiting** — nothing in i2rt rate-limits the arm.
3. **Torque clipping** — present in i2rt, inactive by default (`clip_motor_torque = np.inf`, and `get_yam_robot` never sets it).

Everything below is either a consequence of one of those gaps or a consequence of an i2rt API that is safe only when used a particular way.

## Why `EmergencyStop` is gated, and why `Recover` exists

`EmergencyStop` calls i2rt's `zero_torque_mode()`. That method is not a momentary stop — it **persistently zeroes the robot's internal `_kp` and `_kd` gain arrays** (`motor_chain_robot.py:595-600`). Because `command_joint_pos` stamps those gains onto every subsequent command, the effect outlives the call: the arm goes limp, *stays* limp, and every later motion command is accepted, returns normally, and does nothing. There is no error, no exception, no state flag. i2rt ships no restore path other than knowing the old gains and calling `update_kp_kd` yourself.

Two design decisions follow directly:

- **The gain snapshot + `Recover`.** The connector snapshots `kp`/`kd` at startup (from `get_robot_info()`), and `Recover` restores them via `update_kp_kd` and then enters gravity-comp idle. Without `Recover`, `EmergencyStop` is a one-way door whose far side looks exactly like a working robot. The connector also tracks the `TORQUE_RELEASED` state and refuses motion commands with a typed `TorqueReleasedError` rather than letting them silently no-op.
- **The `allow_torque_release` config gate (default `false`).** Releasing torque drops the arm under gravity from wherever it is. Whether that is an acceptable emergency behaviour depends on the deployment — what is under the arm, whether a hardware e-stop exists, whether the arm is routinely cradled. That is policy, not mechanism, so it is a per-deployment opt-in rather than a default. `Halt` (stop and hold, motors powered) is the default stop and the behaviour on command cancellation.

`EmergencyStop` is also deliberately *not* presented as a substitute for a physical e-stop: it goes through the same software stack, the same worker thread, and the same CAN bus as every other command.

## Why velocity limiting is ours and not i2rt's

Nothing in i2rt rate-limits the arm. Specifically:

- `command_joint_pos` accepts arbitrary position jumps; the only per-command processing is joint-limit *clipping*.
- The torque backstop is off: `clip_motor_torque` defaults to `np.inf` (`motor_chain_robot.py:85`) and `get_yam_robot` never sets it.
- i2rt does depend on `ruckig`, a proper online trajectory generator — but only in `i2rt/flow_base/`, the mobile base. It is never applied to the arm.

So a SiLA client sending `MoveToJointPositions(far_away_target, duration=0.05)` would be a violent full-torque yank that passes every i2rt safety layer. The connector closes this in `io/safety.py` (`LimitValidator.validate_velocity`), in two places:

- **Pre-flight:** `max |Δq| / duration` is checked against `max_joint_velocity` before any command is issued; violations raise a typed `VelocityLimitError`.
- **Per tick:** the move loop interpolates at `control_dt` so no single commanded step implies more than the limit.

`max_joint_velocity` is a **required** config key with no default, on purpose. Any default we picked would either be uselessly slow for real work or fast enough to be a policy decision someone never consciously made. Forcing the key means every deployment states its own answer. The gripper is exempt from the joint-velocity check: its command is in normalized `[0, 1]` units and its motor is closed-loop force-limited by i2rt's `GripperForceLimiter`, so a joint-speed bound is meaningless there.

Note that this limit is the **only** rate limit in the entire stack. Setting it high is equivalent to removing it.

## What the collision gate does — and does not — see

`io/safety.py`'s `CollisionChecker` runs the check directly against the MuJoCo model i2rt built for this arm and gripper (`robot.xml_path`), using public `mujoco` API. It is the same algorithm i2rt uses internally, and `tests/io/test_collision_equivalence.py` holds the two implementations to identical verdicts across sampled configurations (see [`i2rt_integration.md`](./i2rt_integration.md)).

What it does: run a MuJoCo forward pass on a candidate configuration and report whether any two links of the *arm itself* would be in contact. The connector sweeps the **entire straight-line path** from the current pose to the target through this check at pre-flight, sampling every 0.02 rad of the largest joint delta, and refuses the move if any sample collides.

Sweeping is not optional. Unlike joint limits — a convex box, where a line between two valid points stays valid — the collision-free set is not convex. An earlier version checked only the target, and a move between two individually-clear poses was measured driving the arm through itself for 79 of 101 sampled points along its path. `tests/io/test_safety_regressions.py` pins that exact pair.

What it deliberately skips — the same contact filtering i2rt applies:

- **Contacts involving plane geoms.** The ground plane in the model never registers, so a pose driving the end-effector through the floor is reported collision-free. Our tier 3 tests assert this gap *exists*, precisely so the documentation cannot silently rot into overclaiming.
- **Contacts between adjacent (parent-child) bodies.** Necessary to avoid false positives at every joint, but it means link-to-neighbouring-link contact is also invisible.

And the deeper limitation: **the model only contains the arm.** The bench, the deck, labware, rails, other instruments, and people are not in the MuJoCo scene, so no amount of checking can see them. The gate protects the arm from tangling with itself — nothing more. Environment collision checking would be new scope (adding scene geoms to the model), not reuse; until someone builds that, motion planning around obstacles is entirely the operator's job, and the safe workflow is conservative teach-and-replay of hand-guided poses.

`collision_checking: true` therefore must never be read as "collision avoidance is on". It is on the same footing as an interlock that covers exactly one hazard.

## Why pre-flight limit validation uses RAW model limits

i2rt widens every joint limit by 0.15 rad on each side before using it: `get_robot.py:197-198` does `joint_limits[:, 0] -= 0.15; joint_limits[:, 1] += 0.15`. The comment there says `# safety buffer`, but the arithmetic goes the wrong way for that reading — commands are *clipped to the widened range*, i.e. accepted up to 0.15 rad **outside** the physically modeled range. The actual function of the margin is tolerance for zero-offset drift between the motors' notion of zero and the model's. Verified live: with the pinned fork, joint 2's reported lower bound is exactly `-0.15` where the model XML says `0.0`.

Consequences the connector draws (`io/safety.py`):

- **Validation parses the raw MJCF.** `LimitValidator` reads the `range` attributes of `joint1..joint6` from the model file the robot was actually constructed with (`robot.xml_path`), *before* i2rt's widening. Deriving SiLA parameter constraints or pre-flight checks from `get_robot_info()["joint_limits"]` would accept targets outside the modeled range — and MuJoCo-based collision checking of a configuration outside the model's own limits is checking a configuration the model claims is impossible.
- **Rejection instead of clipping.** i2rt clips an out-of-range command silently, so a SiLA client would end up somewhere other than where it asked to go, with a successful return code. For a remote automation client, being moved to an unrequested position is worse than a failure, so the connector raises a typed `JointLimitError` pre-flight. i2rt's clip remains in place underneath as the backstop.
- **Falls back conservatively.** If the XML cannot be parsed (should not happen with the pinned fork), the validator *narrows* i2rt's widened limits by 0.15 rad rather than trusting them — erring inside the modeled range, never outside.

Related fact for anyone adding Cartesian control: mink's default `ConfigurationLimit` keeps IK solutions inside the raw model limits too, never the widened ones — so IK output and our validation agree by construction.

## What moves on startup

`MotorChainRobot.__init__` calibrates gripper travel by driving the gripper through its full range (`detect_gripper_limits`) whenever the gripper config says `needs_calibration: true` with no stored limits — which is the case for the LINEAR_4310. This happens **before** the connector's code gets control, on **every** construction: a connector restart while the gripper holds a vial drops or crushes it.

The mitigation is `gripper_limits_override`: after a first calibration, persist the detected `[closed, open]` limits and feed them back at construction, which skips the motion. There is deliberately **no runtime `Calibrate` command**: `detect_gripper_limits` drives the motor chain directly and is only sound before the control thread starts; the detected limits are frozen into the `JointMapper` and `GripperForceLimiter` at construction, so new limits cannot be installed into a live robot. Recalibration means restarting the connector — with the gripper empty.

## Silent control-thread death

i2rt's own watchdogs (motor-chain liveness, runtime joint-limit re-check, the >25 Nm gravity-torque guard) all raise **inside** i2rt's background control thread. No caller is notified: state reads keep returning stale-but-plausible data, and commands go nowhere. The connector therefore polls thread health explicitly (`io/health.py`, in development) and drives `MachineStatus` to `ERROR`, failing in-flight commands with `RobotUnavailableError` instead of letting them succeed against a dead loop. This is not a safety *actuation* concern — a dead control loop leaves the motors in their last commanded state — but it is a safety *reporting* concern: an operator acting on stale joint positions is acting on fiction.

## Summary of ownership

| Protection | Owner | Active by default |
|---|---|---|
| Joint-limit clipping (backstop) | i2rt | yes (silent) |
| Pre-flight limit validation, raw limits, typed error | connector | yes |
| Gravity compensation | i2rt | yes |
| Gripper force limiting | i2rt | yes |
| Self-collision gate | i2rt check, connector invocation | yes (`collision_checking`) |
| Environment collision | **nobody** | — |
| Velocity limiting | connector | yes (`max_joint_velocity`, required) |
| Torque clipping | i2rt mechanism only | **no** (i2rt's default is `inf`; the connector does not configure it) |
| Recovery from torque release | connector | yes (`Recover`) |
| Control-thread health reporting | connector | yes |
| Physical e-stop | the lab | **not part of this stack** |

## Shutdown releases torque

`MotorChainRobot.close()` sets all torques to zero — that is its documented
purpose — and `RobotProxy.close()` calls it whenever the app unwinds. So every
connector shutdown drops the arm, including ones nobody initiated: SIGTERM, a
systemd restart, a crash.

This is the one hazard in this document that is **not** mitigated anywhere in
the connector. It is listed here so the omission is deliberate and visible
rather than discovered.

Why it is not simply fixed: there is no closing sequence that leaves the arm
held, because holding requires a live control loop. The realistic choices are
to move the arm somewhere safe before closing (which means moving an arm during
shutdown, with its own failure modes), to refuse shutdown outside a safe pose
(awkward for a service, and unenforceable against SIGKILL), or to require
mechanical support. That is a deployment decision, not a code one, and it
should be made explicitly for each cell.

`Relax` does not help: gravity compensation is active control and stops with
the process.
