# W40a: D20 pinch gate (elbow-bay dome) — progress

Goal: R17 pinch gate on the D20 arm (owner D20: GIM8108-8 at shoulder pitch and elbow): ≤ 4 tier-1 rows (main's 4 roll rows)
and 0 exposed. Files: rnd/parts/covers.py (`_elbow_dome`), rnd/params.py (masses). Base: d20-int at f731695 (W37a handoff),
then d20-int d6c0ed0 (W40b) merged before the one check run.

## Done
- **Diagnosis** (a cached pinch Robot + the cover re-sampled from CAD, per-pose probe reach in the arm frame; scratch only):
  - pitch 60 bay × torso 17.4: the D20 dome's **top rear corner** (y −81.6, z −55.3, r 61.7), not the W36a pod chamfer;
    the torso lies along ≈ (0, −0.72, 0.69) (arm frame) and is nearer on −x (gap +0.25 mm per mm toward +x).
  - e_can exposed 57 / 83 mm²: the can's **top under the housing skin** (x ±9, y −37 … −27, z −66), not the dome: the
    pocket over the housing top between the node fence (y −42), the ±45° neck gussets and the neck socket is open from
    above, and the can top is 2.7 mm under the skin there (inside the Ø12 probe's 9.5 mm reach through a thin wall). The
    same patch at every pose (yaw −125 / roll 90 were only the worst grid alignments).
- **Fix (covers.py, $0 printed geometry, no arm.py change):**
  - `ELBOW_DOME["rear_chamfer"]` (D20): the dome's top rear corner cut on two planes, each 1.0 mm (static spacing target)
    off the can's rear top edge with a 2.0 mm wall: n (0, −0.722, 0.692) at c 11.96 and n (−0.15, −0.722, 0.692) at 12.67.
    The ELB / EEN leads behind the can stay ≥ 0.6 mm inside. Pitch 60: 17.4 → 25.9 mm (≈ 26 is the ceiling at this corner:
    the cover can come no nearer the can).
  - `ELBOW_POD_LID` (D20): the pod's top (z −48.2 … −46) carried on toward +Y over the neck pocket to y −20, x ±44, cut
    round the neck at r 31 (outside the bone-tie clamp ring r 29.6 and its nuts). 0.8 mm over the gussets, 0.3 over the
    fence (as the pod top), so the cover still slides on from −Y. It also covers the node lead (L-TRK-E) in its groove.
- **Masses:** cover_elbow_bay 60.67 → 63.40 cm³ PETG = **+3.5 g per arm**: params d20 / d20_yaw bone_mass_upper + 0.0035
  (FROM CAD). test_params 36/36.
- **Collision hulls** (rnd/out/collision_inline_d20) re-exported: elbow_cart hull 1047.4 → 1062.4 cm³ (the lid).
- **Pinch (exploratory full run before the merge): 4 tier-1 / 0 exposed** (the 4 roll rows; people-near 2 / 0).

## Checks (one run on the merged tree, W40a + d20-int d6c0ed0 (W40b); 51 min)
`python -m rnd.check --since f731695 <the 29 files changed since f731695> rnd/parts/arm.py`: the changed-file list, plus
arm.py so that rnd.stiffness runs too (no file changed since f731695 maps to it). 13/14 ✅; rnd.pinch exits 1 only for
main's 4 roll rows:

| Check | Result |
|---|---|
| pinch (R17 hard gate) | **4 tier-1 / 0 exposed** (the 4 roll rows, as on main; people-near 2 / 0). Was 5 / 2: bay × torso at pitch 60 17.4 → ≥ 25 (25.9 in the diagnostic), l/r e_can 57 / 83 mm² → 0 |
| integration (module clashes) | 0; torque reaction 17/17 |
| spacing | 0 hard; 13 under target (none on cover_elbow_bay) |
| fastener_audit | 354 pairs, 0 without a joint |
| assembly_seq | elbow swap ✅ straight out 123 mm; pitch, yaw, lift, wrist ✅; 7/7 shafts |
| stiffness R2b | 5.9 mm ✅ (≤ 6); 1.2 mm after the gravity model |
| harness_cad | static 0 / bend 0 / sweep hard 0 |
| swept, assembly_check, bom, harness, basket, test_params, run_all --quick | ✅ |

## Open / notes
- assembly_seq removes covers first, so it does not check the cover's own slide-on from −Y: the lid clears the gussets by
  0.8 mm and the fence by 0.3 mm (the same as the existing pod top). It should be checked when a cover-insertion check exists.
- The elbow ear-screw rows (±40° / ±140°, "blocked by l_arm_e_can") are the checker's pre-existing own-can rows (W37a).
- Pitch 60 has ≈ 0.9 mm margin over 25 mm; this corner cannot gain more without moving the can or the torso shell.
