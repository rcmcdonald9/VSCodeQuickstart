# W41b progress: R17 roll rows (base fd62d15)

Goal: find the geometric cause of main's 4 tier-1 pinch rows (all shoulder roll) in the roll frame with the checker's own
probe test, and close them with $0 printed geometry where possible; a roll range change only as an owner proposal.

## Status

- [x] Baseline `python -m rnd.pinch --joints roll` (10.9 min): 4 tier-1 / 0 exposed; people near 2; with the skirt in,
      people near 1 unguarded (`cover_yaw × roll_link`, 20.5 … 24.0 mm, the hood top at roll 45–75°).
- [x] Cause of each row in the roll-module frame (the checker's own sweep: run_joint / access2 / W32a + W33c aggregation).
- [x] Can any $0 printed geometry close them? **No** (numbers below). No CAD changed.
- [x] `rnd/pinch.py --diag` (diagnostics only; snapshot of the roll run in docs/rnd/pinch_diag.md): writes pinch_diag.md with the worst cell of every tier-1 fail, its gap per
      step and its nearest reachable samples in the roll-module frame. Gate, rules and tolerances unchanged.
- [x] Merged claude/robot-dog-p2s-printer-j4esie (W41a) as the lead asked, then `python -m rnd.check --since fd62d15` on the merged
      tree (52 min): 10/11 ✅ (basket, test_params, assembly_seq, spacing 0 hard, integration, assembly_check 0 interferences,
      swept, harness_cad 0/0/0, fastener_audit 0 without a joint, run_all --quick); pinch ❌ 4 tier-1 / 0 exposed (people near 2), as on main.

## Causes (roll-module frame: y outboard of the detach plane, roll axis X through y 70, z 0; + roll lifts the arm)

The static side near the yaw stage is the detach stack round the PITCH axis: male ferrule (Ø91 flange y 0…8, Ø64 spigot to
y 18), the stock V-band (r 47.5, y ±8.8, hinge knuckles at x ≈ −50, z ≈ −13, clock 15°) and the roll link's Ø90 boss
(y 8…12, rim r 39.6…45 behind the clamp relief). None of it is concentric with the roll axis, so any moving surface near
it sees a gap that changes with roll: only "≥ 25 at every step" can pass, never "constant" or "≤ 8".

1. `yaw_block × ferrule_m` (2.4 … 12.2): the yaw block's inboard top edge (top plate + side wall, y 24, z −52 … −57,
   x −11 … +18) meets the V-band at roll −15° (2.5 mm). From 0° to 100° the same cell slides at a constant 12.1–12.2 mm
   past the roll motor housing (shear), and a neighbouring cell is 21.3 at 0° and 24.7 from 5° on.
2. `yaw_band × ferrule_m` (3.2 … 28.6): the yaw band's inboard face / chamfer (y 21.5 … 22.7, z −61 … −64) against the
   V-band at −15° (3.2), 23.3 … 24.6 at 0°, 28.4 from 5°.
3. `cover_yaw × roll_link` (4.1 … 21.0; people near 7.6 … 14.0): the yaw hood's inboard face (y 21.5) in front of the
   can (x −30 … −62) against the roll link's Ø90 boss rim (y 12, x −45 … −26): 4.1 at −15° (lower face, z −33), 7.3–9.5
   at 0–30° (upper face, z 13), then 16–21 constant against the rear plate.
4. `cover_yaw × ferrule_m` (11.6 … 34.7; people near 12.0 … 32.0; soft-guarded by the D31 skirt): the hood's inboard face
   behind the boss (x −60 … −63, y 21.5, z −24) against the V-band hinge knuckles (x −47 … −55): 11.6 at −15°, 17.7 at 0°,
   21.0 at 5°, 28.7 at 15°, then 34.7 constant against the rear plate; with people near the worst cell is the face / top-
   inboard edge against the spigot end (x −32, y 18), the flange and the hinge, 12–20 mm at 5–45°.

## Why no $0 printed geometry closes them

- Rows 1–2: in the yaw stage's own frame at −15° the V-band sits at (y 23.7, z −61.5), i.e. on the band's face. "≥ 25 at
  every step" would need no yaw-stage material inboard of y ≈ 48 at z −50 … −70 (the Ø88 yaw spring pocket, bearing
  seats and the side wall are there). Polar check about the roll axis: the block edge (r 69) reaches φ 56.5° at −15°;
  the ferrule / clamp rim occupies φ ≈ 52–60° at r 61–81. A static shroud between them has no room (same φ). Closed by the
  range (pass from the +5° people-near limit: scan in pinch.md) or ROLL_Y ≈ +23 mm (W20a; breaks R5 stow).
- Rows 3–4: the hood must cover the yaw can (R17 exposed motor can), and the can itself passes within 14.9 mm (roll link),
  18.2 mm (clamp) of the detach stack at −15° and within 22.3 / 23.0 / 25.3 mm (link boss / clamp / ferrule) in the
  people-near window 5…100°; its top-inboard front edge (x −51 … −70, y 28 … 40, z 7 … 17) is the limit. A hood round it
  (3 mm + 2.2 mm wall) is ≤ 20 mm there, so it fails in both columns whatever its shape. Tried on the map (scratch,
  static samples at 4 × density, 2.5° steps): trimming the boss rim behind x −26 to r 39.6 and dropping HOOD_RAISE over
  the inboard top move the unguarded hood-top cell from 14.1 … 22.1 to 18.4 … 22.1: still a fail, so not built. Range does
  not help either: the people-near scan keeps both hood rows down to a lower limit of 60°.
- What would close the hood rows with people near (design study, not $0): the yaw cartridge ≈ 16 mm further aft (YAW_C
  81.5 → ≈ 97.5) puts the can 30.6 mm from the stack in 5…100° (26.5 at +8 mm, 28.6 at +12), enough for a can-hugging
  hood (≥ 25). In the full range even +20 mm leaves the can at 24.7 at −15°, so the full-range gate still needs the range.

## Proposals (owner decisions)

1. Roll range: a hard lower limit at +5° (= the D25 people-near limit) closes rows 1–2 in the gate (cost recorded in D25:
   R16 across-body 71 → 49 %). It does not close rows 3–4.
2. Rows 3–4 stay soft-guarded (D31 skirt) or need the yaw cartridge moved ≈ 16 mm aft (belt centres, yaw block length,
   R2b, stow: a design study for the arm owner).
3. D31's premise has drifted: "people near: 0 rows left without a guard" is now 1 (`cover_yaw × roll_link` 20.5 … 24.0 mm,
   hood top at y 40, roll 45–75°, against the roll-link boss; see pinch_diag / skirt pass). Not closable by the trims above.

## Log

- fd62d15 baseline. No CAD, mass or cost change.
