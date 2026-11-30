# W36a: elbow pod pinch regressions (R17) → pre-W33c counts (progress)

Track files: rnd/parts/covers.py (_elbow_dome / ELBOW_POD), arm.py NODE_FENCE only if needed, harness_cad.py ELBOW_PLUGS only if
needed. Base: 985c523. Scratch: /tmp/claude-0/-home-user-VSCodeQuickstart/61a963f1-4a40-5b98-b071-fa4ecbb7fbcc/scratchpad/w36a/
(lprobe.py: Ø12 probe on the arm + its covers alone, 40 s; tgap.py / tgrid.py: cover ↔ torso shell gap over pitch).

## Diagnosis
- (b) exposed can/motor: the pod's inner cut opens the dome's top down to z −96 (for the ELB/EEN leads), but the pod's ±X walls
  stopped at z −78; between their bottom edge and the dome's outside (|x| ≥ 49.8, z −96…−78, y −69.4…−54) the Ø12 probe went in
  sideways onto the can's top (lprobe: can 210 samples at y −65…−53, z −99…−87; motor 8). Not the fence (that side is the housing).
- (a) the 17.9 mm nip at pitch 60 is the pod's top −Y edge (y −71.6, z −46); at pitch 60 the gap grows ≈ 0.85 mm per mm in +y
  and ≈ 0.6 per mm down (tgrid), so a chamfer, not a lower pod, clears it.

## Done
- covers.ELBOW_POD: ±X and −Y walls run down to wall_z0 −117 (the dome's outside reaches |x| 52 there) and close on the dome; the
  pocket over the dome's shoulders stays hollow (the dome's inner cylinder is cut again). The top −Y edge is chamfered on the
  plane (y −71.6, z −62.5) – (y −59.5, z −46), 2.2 mm wall parallel inside (the plugs then move +5 mm in y, below).
  lprobe: can / cap / motor 210 / 0 / 8 → 0 / 0 / 0. tgap: pitch 60 17.7 → 27.3 mm (pitch 40 34.9). Bay cover 46.37 → 50.25 cm³.

- params.ARM_COVERS: cover_elbow_bay (+ node pod) 0.05914 → 0.06381 kg (FROM CAD, 50.25 cm³ × 1.27), centroid (0, −64.0, −106.1):
  +4.7 g per arm, +9.3 g the pair.
- Export + checker 11,15,16 (scratch chk1.log): 16.2 3 rows, the pod's chamfer inner face × the ELB XT30 socket (14.5 wide in y,
  its −Y edge at y −68.8, top z −58.1) 1.1 mm. harness_cad.ELBOW_PLUGS y −60.5 → −55.5 (both plugs; the socket's +Y edge −47.2,
  3 mm off the fence), 1.5 mm under the chamfer's inner face. harness_cad: 0 / 0 / 0 (static, sweep < 1, < 2 mm). Checker 11,15,16
  (chk2.log): 0 interferences (11.7 4 plug probes 0, 16.2 0).

- rnd.pinch (31 min): tier-1 gap fails 5 → 4 (arm_cover_elbow_bay × torso_shell gone; the 4 left are the pre-W33c roll rows),
  exposed drive parts 5 → 0 (R17 0 ✅); people near 3 → 2 fails, 5 → 0 exposed.

- rnd.stiffness: 1 kg straight out 5.9 mm (≤ 6 ✅), 1.2 mm after gravity model; yaw-seat moment 14.4 → 14.5 N·m (the +4.7 g).

- rnd.check --since 985c523 (43 min): 10/11 ✅; pinch ❌ only for the 4 pre-existing roll rows (4 / 0, was 5 / 5; R17 needs
  0 / 0). Scorecard drift from the +9.3 g: R2 at spec load 1.91 → 1.90×, R5 lift margin 1.58 → 1.57×; assembly_seq, spacing,
  integration, assembly_check, swept, harness_cad, fastener_audit, basket, test_params, run_all --quick pass.

## Next
- Lead: merge; the 4 roll rows (roll_yaw_block / roll_yaw_band / roll_cover_yaw × ferrule / link at roll −15) stay open (not W36a's).
