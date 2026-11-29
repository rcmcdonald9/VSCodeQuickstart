# W32a: R2 whole-workspace margin (arm cover masses, elbow ratio) + pinch reachable-sample rule (progress)

Track files: rnd/params.py (arm masses, elbow ratio), rnd/parts/arm.py (elbow pulleys / belt stage), rnd/belts.py,
rnd/arm_sizing.py, rnd/spring.py, rnd/pinch.py, docs. Base commit: 97db9bb.

## Done
- Base (97db9bb): R2 whole workspace min = elbow 1.482× (pitch 1.5085, yaw 1.733, wrist 1.642). Also found: R4 hand calc
  11 / 7.354 = 1.496 (the scorecard prints "1.5×"; its ✅ predates W26A_DM), sag 1.94 mm.
- Arm covers in params from CAD (ARM_COVERS / COVERS_DM): +53.0 g upper bone, +130.1 g forearm (113.5 cm³ − the 11.0 the
  boot's W26a growth already carried), +160.7 g roll stage (hood, TPU skirt, front collar). spring.place_covers puts them at
  their CAD centroids (COM shift of the twin bodies); arm_sizing.point_masses likewise. R2: pitch 1.426, elbow 1.426.
- Elbow 20T:40T → 20T:44T (2.2:1, printed, $0), 295-5M → 305-5M, centre 71.21 → 70.42 (exact 69.87 + D26_OFFSET 0.55),
  +11 g: elbow 1.569 (8-seed band 1.569–1.61). CAD clearances (scratch elbow_clear): belt ↔ bone cap 3.99, ↔ cassette 3.00,
  pulley ↔ upper bone 4.50 / bone cap 4.31 mm.
- Balancer K 4.5 → 5.4 (= the bare-arm fit, a = 57.8 of the 40–60 slot): pitch 1.502 at the scored seed (8-seed band
  1.461–1.510, mean 1.494: thin). K 6.0 (pin B r 20 → 24, shoulder.py / balancer.py, not this track) → 1.539 (band 1.503–1.546).
- pinch: gap over reachable samples (run_joint / run_lift → _aggregate; tr.legacy keeps the old aggregation; the report
  lists the rows the rule changes). Method text in the module docstring item 3.
- pinch v2: every moving sample is probed at every step (v1 only probed the samples within 40 mm of a static part, so a
  hand face that only came near the base at a closing step dropped out: tier-2 rows vanished). Yaw-only test (v2,
  scratch): tier-1 0 → 0; stop-pin row old 1.8 … 2.3 ✅ → no row; cf_neck × yaw plate shear 16.0 … 16.2 → no row; upper bone ×
  yaw plate 2.2 … 2.3 → 2.2 … 2.5 ✅; tier-2 clamping rows' minima 0.1–0.2 → 0.3–0.4 (still listed ❌). On this tree the old
  aggregation no longer reads the stop-pin row ❌ (W30a's base parts shift pinch's sample seeds; the 14.8 … 16.4 was sampling).
- Main (790a015, merged-tree reports: R4 1.49, pinch 6 rows) merged in (docs only; my track's docs kept).
- pinch roll + yaw (v2 rule, scratch w32a/pinch_ry): 5 tier-1 fails = the 4 known roll rows + cover_yaw × rear plate
  (old rule 20.4 … 21.4 at 45° → new 8.8 … 9.9 at 75°); stop-pin row: old 1.8 … 2.3 ✅ → no row. The plate row is not a
  closing gap: every hood point's distance to the plate is rotation-invariant (the plate is a ring about the roll axis);
  at 10 × pinch's sample density (scratch w32a/hood_plate.py) every hood point in the 8–25 mm band keeps its gap within
  0.27 mm over −15 … 100° (max 0.62 mm anywhere, near the screw holes). The 1.0 / 1.1 mm spread is the 0.35 /mm² sampling.
- R2b stiffness (alone): 5.9 → 6.04 mm ❌ with the covers (roll-link moment 17.1 → 17.9 N·m, tubes 1.02 → 1.05);
  elbow housing inner layer STIFF_T 5.0 → 5.3 (+6.3 cm³, +8 g per arm, params bone_mass_upper): 5.91 mm ✅.
- hand_speed (read-only): people-near caps 0.270 / 0.200 / 0.150 / 0.135 m/s (base tree) → 0.240 / 0.180 / 0.150 / 0.135
  (0 / 1 / 2.5 / 4.5 kg); sw V_HAND_PN (0.345 / 0.21 / 0.16 / 0.14) is above both (pre-existing, sw owner).
- power_off (read-only): no row changes pass/fail (latch rows 30 mm ✅; people-near 0 kg 40 → 39 mm ✅).
- Read-only knock-ons: A10 tip 41.7 mm 16/16 (was 42); R4 roller sim 1.60×; R4 hand calc 1.468 (ballast 3.9 kg → 1.508,
  tip 35.1 mm 16/16: base owner); sag 2.02 mm (bones, ≤ 2: CF Ø30 × 1.5 forearm tube → 1.84); R5 1.59; R2c 0.669 → 0.721.

## Next
1. Done: rnd.check --since 97db9bb (86 min): all ✅ except pinch (5 tier-1: the 4 known roll rows + cover_yaw × rear plate,
   a rotation-invariant gap read 8.8 … 9.9 by the 0.35 /mm² sampling). Old aggregation on the same sweep: 6 (+ the stop-pin
   row 15.1 … 16.2 at 115°). Non-track reports restored to main; main merged twice (guide v5, D35).
2. Open (other owners): R4 hand calc 1.467 (ballast 4.9 → 3.9 kg: 1.508, tip 35 mm 16/16); R2 sag (bones) 2.02 mm;
   pitch margin thin (8-seed mean 1.494; K 6.0 needs pin B r 24); sw can_map / description elbow ratio 2.2.

## Resume
```bash
python -c "from rnd.spring import workspace_margins as w; print({k: round(v['m_rated'], 4) for k, v in w().items()})"
python -m rnd.pinch --joints yaw --out /tmp/pinch_yaw     # the stop-pin row under both rules
python -m rnd.check --since 97db9bb                       # includes the full pinch (≈ 33 min idle machine) and stiffness
```
