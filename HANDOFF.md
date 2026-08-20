# YAM plate transfer — state and fix plan (2026-08-18)

## PENDING RENAME (2026-08-19 session)

`ot2_pick_a` was captured at the **B** location. It is the B pickup, misnamed.

```text
ot2_pick_a: +1.1564 +2.3051 +2.1746 -1.2724 -0.0757 -0.2668   grip 0.896 (86.0 mm)
```

Rename to `ot2_pick_b` once the teach session has exited — the store rewrites the whole
file on every capture, so renaming while it is running gets clobbered.

Grip 86.0 mm — jaws were on the plate. Valid capture.

## The one number that matters

**The gripper reading printed at capture tells you whether the jaws were on the plate.**

- **84–87 mm** → jaws stalled against the plate. The pose encodes a real grasp.
- **~80 mm** → jaws closed on air. The pose encodes nothing; it was set by eye.

The force limiter stops the jaws closing past an obstruction, so a plate between them
*cannot* read 80 mm. Check this number on every capture before moving on. Every failure
today traces back to it.

## What is broken

The OT-2 picks and the Flex seats were taught in different reference frames:

| pose | jaws at capture | meaning |
|---|---|---|
| `pick_ot2` | 86.5 mm | plate in the jaws |
| `ot2_good_pick_b` | 86.7 mm | plate in the jaws |
| `flex_seat_a` | 80.6 mm | **no plate — closed on air** |
| `flex_seat_b` | 80.4 mm | **no plate — closed on air** |

The seats record where the *gripper* sat, not where the *plate* goes. A drop pose is only
valid for the grasp it was taught with, so a seat taught without a plate cannot place one
correctly no matter how it is nudged.

Cause: the teaching instructions said to `hold` before positioning. `hold` commands the
jaws to a fixed width (narrower than a plate), so it can only close on air. It is the right
tool for *carrying* while teaching a drop, and the wrong tool for establishing a grasp.

## Fix: teach each pick and its drop as one pair, without releasing

The plate must never leave the jaws between the two captures. Then the grasp is identical
at both ends by construction, and no arithmetic is needed to reconcile them.

```sh
uv run python scripts/yam_setup.py --channel can0
```

Per path (do A, then repeat for B):

1. `relax` — jaws completely free
2. Hand-guide so the open jaws straddle the plate in the OT-2 at the grip height you want
3. **Squeeze the jaws onto the plate by hand.** Do not use `hold` for this
4. `capture ot2_pick_a`  → **must print 84–87 mm.** If it prints ~80, reposition and redo
5. `hold` — locks that exact grip; the arm stays hand-guidable
6. Carry to the Flex, press the plate into the slot until properly seated
7. `capture flex_place_a` → still holding, so this reads ~84–87 mm too
8. `relax`

Then for B: `ot2_pick_b`, `flex_place_b`.

Four captures, one session, maybe ten minutes.

## Then (one command, no iteration)

Report the four names. Wiring needed, all mechanical:

- jaws-open twin of each pick (same joints, jaws 95.9 mm) → descend open, close in place
- jaws-open twin of each place (same joints) → open in place after seating
- substitute into `ot2_to_flex` / `ot2_to_flex_b`, keeping the existing transit poses

Set one grip width for the whole carry, a few mm tighter than the captured reading.

## Rules that must not be broken again

Each of these caused a failure today:

1. **Never alter a taught pose's orientation.** Flipping joint 6 by π leaves `grasp_site`
   unmoved but rotates the *gripper*, and with it a held plate. With an off-centre grasp the
   plate swings by twice its offset. This is what put the plate down in the wrong place.
2. **Never replace a taught motion with a derived "cleaner" one.** `post_pick_ot2` moves
   laterally while lifting because that clears the OT-2 lock. Making it vertical broke
   extraction.
3. **Only ever translate a taught pose** — `scripts/yam_nudge.py` — which preserves
   orientation and therefore how the plate hangs.
4. **One change per hardware run.** Batched changes make failures unattributable.
5. **Check the capture reading before building anything on a pose.**

## Current state

Both paths validate in simulation and use the picks that have real plate contact:

- `ot2_to_flex` — pick `pick_ot2`, drop `flex_seat_a` *(drop invalid — see above)*
- `ot2_to_flex_b` — pick `ot2_good_pick_b`, drop `flex_seat_b` *(drop invalid)*
- `ot2_to_flex_ab` — both, back to back

Grip 81.4 mm throughout. The picks are sound; only the drops need re-teaching.

Backups: ~25 timestamped `positions.backup-2026-08-18-*.json` and `paths.backup-2026-08-18*.json`.
`positions.backup-2026-08-18.json` is the original 14 poses from this morning.

## Tools

```sh
# translate a pose (and anything that must move with it), mm, base frame
uv run python scripts/yam_nudge.py --dz -3 --pose NAME --also NAME_open
uv run python scripts/yam_nudge.py --pose NAME --match-z OTHER --also NAME_open
uv run python scripts/yam_nudge.py ... --dry-run

# run a path; --channel + --allow-motion for hardware, omit both for simulation
uv run python scripts/yam_play.py --path ot2_to_flex_ab --channel can0 --allow-motion --max-joint-velocity 0.2
```

`+y` is toward the robot. The OT-2 is at `+y`, the Flex at `−y`. Facing the Flex, `+x` is
to your left.

Ctrl-C stops a run: the arm holds itself and waits for `yes` before disconnecting. It drops
the plate when it does that.
