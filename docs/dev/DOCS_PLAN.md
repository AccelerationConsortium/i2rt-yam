# Docs plan — i2rt-yam SiLA connector

Companion to [`PLAN.md`](./PLAN.md). Follows the structure of `opentrons-flex/README.md` and its `docs/` directory.

## 1. Principle

This connector controls a 6-DOF arm that can injure a person or destroy labware. The documentation obligation is therefore higher than for the relay or even the liquid handlers, and it is concentrated in one place: **saying plainly what the safety layers do *not* cover.**

Three findings create specific documentation duties, and each is a thing a reasonable user would otherwise assume works:

- **§9.7** — collision checking is *self*-collision only. It will never stop the arm driving into the bench, deck, or labware.
- **§9.3** — `EmergencyStop` is a one-way door without `Recover`, and it drops the arm.
- **§9.8** — the gripper fully actuates on every connector start. A restart while holding a vial drops or crushes it.

If a user learns any of these from behaviour rather than documentation, the docs failed.

## 2. `README.md`

Following the flex section order:

| Section | Content |
|---|---|
| **Overview** | What it is; that it wraps `i2rt` and is the sole owner of `can0` |
| **Architecture** | The two-layer `io/` ÷ `features/` split; the reuse principle; that i2rt is canonical and we are a thin shell |
| **Verified hardware** | Arm variant, gripper, CAN adapter model + firmware, per platform, with verification status per the flex "Verified models and environments" table. Nothing is listed as validated without a signed acceptance run |
| **SiLA features** | One table: feature → commands/properties. Same shape as flex's |
| **⚠ Safety** | Own top-level section — see §3 |
| **Getting started** | Prereqs, install, config, verification, per platform — see §4 |
| **Testing** | How to run each tier, copied in spirit from flex's annotated command list |
| **Deployment** | systemd/Nomad on the Linux control PC |
| **Contribute / Contact** | Template boilerplate |

## 3. The safety section

Not an appendix. Immediately after the feature table, before installation — a user skimming to get started must pass through it.

Content:

1. **What i2rt protects you from** — the §1 table: joint-limit clipping, gravity comp, gripper force limiting, self-collision.
2. **What nothing protects you from** — environment collision; velocity, only because *we* added the limit and it is configurable; torque clipping being inactive by default in i2rt (`clip_motor_torque = inf`).
3. **The three stop behaviours** — `Halt` (stop and hold), `Relax` (compliant), `EmergencyStop` (**the arm falls**), and that `Recover` is required afterward. A decision table, not prose.
4. **What moves on startup** — boot-time gripper calibration, with the mitigation (persisted `gripper_limits_override`).
5. **Sole ownership** — `minimum_gello`, teleop, and other i2rt scripts cannot run while the connector holds `can0`.

Written for someone about to power on an arm, not for someone auditing the design.

## 4. Getting started — two platforms

Linux and macOS diverge enough to need separate prerequisite blocks; everything after install is shared.

**Linux (production):** Ubuntu 22.04, `build-essential`, CAN bring-up (`sudo ip link set can0 up type can bitrate 1000000`), udev persistence via i2rt's `devices/install_devices.sh`.

**macOS (development):** `brew install libusb`, the CANable/candleLight adapter, and the note that `gs_usb` + `pyusb` come from *our* `pyproject.toml` because i2rt does not declare them (§2A). Missing `libusb` is the most likely first-run failure and should be documented with its actual error text, so the message is searchable.

Both: `can_channel: can0` works unchanged — say so explicitly, because a user who knows gs_usb enumerates by index will expect to have to change it.

## 5. `docs/`

| File | Purpose |
|---|---|
| **`yam_acceptance.md`** | The signed bench record. Modelled on `docs/flex_system_acceptance.md`. Serial number, firmware, adapter model, date, operator; tier 5–6 results; the `EmergencyStop`→`Recover` cycle; observed boot gripper motion. **A hardware combination is not "supported" in the README until it has an entry here.** |
| **`safety_model.md`** | The long-form version of §3 — why `zero_torque_mode` is gated, why velocity limiting is ours and not i2rt's, what the collision gate does and does not see. The design rationale the README summarises |
| **`i2rt_integration.md`** | The reuse ledger, the private-API dependency and its contract test, the fork's purpose and maintenance policy. **This is the handover document** — the one a future maintainer needs to understand why we depend on a fork and what to do when upstream moves |
| **`macos_can.md`** | The gs_usb backend: what it fixes, its failure modes and how they present (both look like "dead motor"), validated adapters. Folded into `i2rt_integration.md` if it stays short |

## 6. In-repo agent docs

`CLAUDE.md` / `AGENTS.md`, as both Opentrons connectors carry. Most valuable content is the traps that cost real time here: never use `get_joint_state`; always `.copy()` before `command_joint_pos`; `EmergencyStop` needs `Recover`; the collision gate is self-only; pin the fork by SHA, never by branch.

## 7. Maintenance

Docs change in the same PR as the behaviour. Two standing triggers:

- **A new finding about i2rt** → `i2rt_integration.md` and, if user-visible, the README safety section.
- **A fork rebase or SHA bump** → re-verify §2A's claims and the acceptance record; the tier-1 contract test tells you what to re-read.
