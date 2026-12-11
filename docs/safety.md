# Safety

What protects the arm and the people around it, what does not, and why the connector behaves the way it does. Source facts are against the pinned fork, `AccelerationConsortium/i2rt @ a4acb6ba` (see [`i2rt_integration.md`](./i2rt_integration.md)).

**Nothing here has been validated on physical hardware.** See [`yam_acceptance.md`](./yam_acceptance.md).

## What i2rt protects you from

Joint-limit clipping on every commanded position (a silent clip, not an error), gravity compensation, closed-loop gripper force limiting, gripper travel clipping to calibrated limits, a startup joint-limit sanity check, and a self-collision check (run by the connector before every command tick). The connector reuses all of it.

## What nothing protects you from

Three protections a reasonable user would assume exist do not:

1. **Collision with the environment.** The collision check is self-collision only. **Nothing in this stack will stop the arm driving into the bench, the deck, labware, or a person.** Plan motions and keep people clear accordingly.
2. **Excessive speed, except by the connector's own limit.** i2rt applies no velocity limiting to the arm. The only rate limit between a SiLA client and the motors is `max_joint_velocity`.
3. **Excessive torque.** i2rt's motor torque clipping exists but is inactive by default (`clip_motor_torque = np.inf`, and `get_yam_robot` never sets it). The connector does not configure it either.

A physical e-stop is not part of this stack. Every software stop goes through the same worker thread and the same CAN bus as every other command.

## The stop commands

| Command | What the arm does | Motors | Use when | Afterwards |
|---|---|---|---|---|
| `Halt` | Cancels any in-flight move and **holds position** | Powered, stiff | Default stop. Also the behaviour on command cancellation | Ready immediately |
| `Relax` | Goes compliant, **holds against gravity** (gravity-comp idle) | Powered, compliant | Hand-guiding, teaching positions | Command a move to resume |
| `EmergencyStop` | Releases all joint torque: **the arm falls under gravity** | Torque released | Last resort only. Not a substitute for a hardware e-stop | **`Recover` is required.** Nothing else restores control |
| `Recover` | Restores saved control gains, enters gravity-comp idle | Powered, compliant | After `EmergencyStop`, always | Ready |
| *(connector shutdown)* | Releases torque: **the arm falls** | Torque released | Not a command. Happens on Ctrl-C, SIGTERM, restart, crash | Restart the connector |

### Why `EmergencyStop` is gated and `Recover` exists

`EmergencyStop` calls i2rt's `zero_torque_mode()`. That is not a momentary stop: it **persistently zeroes the robot's internal `_kp` and `_kd` gain arrays** (`motor_chain_robot.py:595-600`). Because `command_joint_pos` stamps those gains onto every subsequent command, the arm goes limp, stays limp, and every later motion command is accepted, returns normally, and does nothing. There is no error and no state flag. i2rt ships no restore path.

So the connector snapshots `kp`/`kd` at startup (from `get_robot_info()`), tracks a `TORQUE_RELEASED` state in which motion commands are refused with a typed `TorqueReleasedError` rather than silently no-opping, and `Recover` restores the gains via `update_kp_kd` and enters gravity-comp idle.

Releasing torque drops the arm from wherever it is. Whether that is acceptable depends on what is under the arm, whether a hardware e-stop exists, and whether the arm is routinely cradled. That is policy, so `EmergencyStop` is behind `allow_torque_release` (default `false`). `Halt` (stop and hold, motors powered) is the default stop and the behaviour on cancellation. Do not send `EmergencyStop` unless the arm falling from its current pose is acceptable, or it is cradled.

### A halted move reports success, not cancellation

`Halt` preempts the running move and the observable command then finishes normally with its last progress value below 1.0. A client that needs to know whether a move completed must compare the final progress against 1.0, or read `JointPositions` and check it reached the target. This applies to every observable move command.

## Shutting down the connector drops the arm

**Stopping the connector releases all joint torque and the arm falls under gravity from wherever it is.** There is no confirmation. It happens on Ctrl-C, SIGTERM, a systemd restart, a deploy, an OOM kill, and any unhandled crash.

The cause is i2rt's own shutdown: `MotorChainRobot.close()` ("safely close the robot by setting all torques to zero") stops the control thread and closes the motor chain, and the connector calls it whenever `create_app` unwinds. There is no closing sequence that leaves the arm held, because holding requires a live control loop. `Relax` does not help: gravity compensation is active control and stops with the process.

This matters more for a service than for a script. A script is stopped by someone at the bench; a service is restarted by machinery, at times nobody chose, possibly holding labware. This is the one hazard in this document that the connector does not mitigate. Treat it as an operational rule:

- Do not stop the connector while the arm is extended, loaded, or over anything a fall would damage. Send it to a low, safe pose first.
- Assume any restart, including an automatic one, drops the arm. If the deployment can restart unattended, the arm must be able to fall harmlessly from any pose a workflow leaves it in, or be mechanically supported.
- Do not run the connector under a supervisor with unconditional restart.

Options not implemented: move to a configured shutdown pose before closing (moving an arm during shutdown has its own failure modes), refuse shutdown outside a safe pose (unenforceable against SIGKILL), or require mechanical support in every deployment. That is a per-cell deployment decision.

## What moves on startup

`MotorChainRobot.__init__` calibrates gripper travel by driving the gripper through its full range (`detect_gripper_limits`) whenever the gripper config says `needs_calibration: true` with no stored limits, which is the case for the LINEAR_4310. This happens before the connector's code gets control, on every construction. **A connector restart while the gripper holds a vial drops or crushes it.**

Mitigation: after a first calibration, persist the detected `[closed, open]` limits via `gripper_limits_override`; subsequent boots skip the motion. Never restart the connector with anything in the gripper.

There is deliberately no runtime `Calibrate` command. `detect_gripper_limits` drives the motor chain directly and is only sound before the control thread starts; the detected limits are frozen into i2rt's `JointMapper` and `GripperForceLimiter` at construction. Recalibration means restarting the connector, with the gripper empty.

## Velocity limiting is the connector's

Nothing in i2rt rate-limits the arm: `command_joint_pos` accepts arbitrary position jumps (its only processing is joint-limit clipping), the torque backstop is off, and i2rt's `ruckig` dependency is used only for the mobile base. A client sending `MoveToJointPositions(far_target, duration=0.05)` would be a full-torque yank that passes every i2rt safety layer.

The connector closes this in `io/safety.py` (`LimitValidator`), in two places:

- **Pre-flight:** `max |Δq| / duration` is checked against `max_joint_velocity` before any command is issued; violations raise `VelocityLimitError`.
- **Per tick:** the move loop interpolates at `control_dt` so no single commanded step implies more than the limit.

`max_joint_velocity` defaults to 0.35 rad/s. It is the **only** rate limit in the stack; setting it high is equivalent to removing it. The gripper is exempt: its command is in normalized `[0, 1]` units and its motor is closed-loop force-limited by i2rt.

## What the collision gate sees, and does not

`io/safety.py`'s `CollisionChecker` runs the same algorithm i2rt uses internally, against the MuJoCo model i2rt built for this arm and gripper (`robot.xml_path`), through public `mujoco` API. `tests/io/test_collision_equivalence.py` holds the two implementations to identical verdicts.

What it does: a MuJoCo forward pass on a candidate configuration, reporting whether any two links of the arm itself would be in contact. The connector sweeps the **entire straight-line path** from the current pose to the target at pre-flight, sampling every 0.02 rad of the largest joint delta, and refuses the move if any sample collides. Sweeping is not optional: the collision-free set is not convex, and an earlier version that checked only the target let a move between two individually clear poses drive the arm through itself for 79 of 101 sampled points. `tests/io/test_safety_regressions.py` pins that pair.

What it skips, matching i2rt's contact filtering:

- **Contacts involving plane geoms.** The ground plane never registers, so a pose driving the end-effector through the floor is reported collision-free. No test asserts this gap yet.
- **Contacts between adjacent (parent-child) bodies.** Needed to avoid false positives at every joint; link-to-neighbouring-link contact is invisible.

And the deeper limitation: **the model contains only the arm.** The bench, deck, labware, rails, other instruments and people are not in the scene. Environment collision checking would be new scope (adding scene geoms), not reuse. Until then, motion planning around obstacles is the operator's job, and the safe workflow is conservative teach-and-replay of hand-guided poses. `collision_checking: true` must never be read as "collision avoidance is on".

## Pre-flight limit validation uses the raw model limits

i2rt widens every joint limit by 0.15 rad on each side before using it (`get_robot.py:197-198`, commented `# safety buffer`). Commands are clipped to the widened range, so the margin is a tolerance for zero-offset drift, not a protection. Verified live: joint 2's reported lower bound is `-0.15` where the model XML says `0.0`.

Consequences in `io/safety.py`:

- **Validation parses the raw MJCF** (`range` of `joint1..joint6` in `robot.xml_path`), never `get_robot_info()["joint_limits"]`. Checking collisions for a configuration outside the model's own limits is checking a configuration the model claims is impossible.
- **Rejection instead of clipping.** i2rt clips silently, so a client would end up somewhere other than where it asked, with a successful return code. The connector raises `JointLimitError` pre-flight; i2rt's clip remains underneath as the backstop.
- **Conservative fallback.** If the XML cannot be parsed, the validator narrows i2rt's widened limits by 0.15 rad rather than trusting them.

mink's default `ConfigurationLimit` also keeps IK solutions inside the raw limits, so any future Cartesian control agrees with this validation by construction.

## Silent control-thread death

i2rt's watchdogs (motor-chain liveness, runtime joint-limit re-check, the >25 Nm gravity-torque guard) raise **inside** i2rt's background control thread. No caller is notified: state reads keep returning stale-but-plausible data and commands go nowhere. The connector polls thread health (`io/health.py`), drives `MachineStatus` to `ERROR`, and fails in-flight commands with `RobotUnavailableError`. A dead loop leaves the motors in their last commanded state, so this is a reporting concern, not an actuation one; but an operator acting on stale joint positions is acting on fiction.

## Ownership summary

| Protection | Owner | Active by default |
|---|---|---|
| Joint-limit clipping (backstop) | i2rt | yes (silent) |
| Pre-flight limit validation, raw limits, typed error | connector | yes |
| Gravity compensation | i2rt | yes |
| Gripper force limiting | i2rt | yes |
| Self-collision gate, path-swept | i2rt algorithm, connector invocation | yes (`collision_checking`) |
| Environment collision | **nobody** | — |
| Velocity limiting | connector | yes (`max_joint_velocity`) |
| Torque clipping | i2rt mechanism only | **no** |
| Recovery from torque release | connector | yes (`Recover`) |
| Control-thread health reporting | connector | yes |
| Holding the arm through shutdown | **nobody** | — |
| Physical e-stop | the lab | **not part of this stack** |
