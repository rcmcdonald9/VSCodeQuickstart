# W26a: harness mounting features, fastener audit, fewest fasteners (progress)

Track files: rnd/parts/roll.py, shoulder.py, arm.py, upper.py; covers.py (non-base functions only); rnd/assembly_seq.py
(non-base entries); docs; rnd/fastener_audit.py (new); rnd/check.py (CAD set). Small additive edits outside the list,
needed by the new parts or asked by the coordinator: rnd/spacing.py (MATE / RUNNING rows), rnd/parts/collision.py (the
clamp in the ferrule hull), rnd/parts/harness_cad.py (pose rule: the link's convex hull), rnd/pinch.py (tessellate retry
for the W25b palm). Base commit: 54932aa. Main merged in four times (guide v4 W26b, W25b gripper, rack1, W25d base).

## Done
- Harness features (docs/rnd/W26a_features.md §1): 0 through solids / 0 feature crossings in the track's files; sweep
  0 hard / 0 soft (L-GRP × base rows settled by the convex-hull pose rule). Left: B-RING, B-LDR (base, W25d), L/R-TOF ×
  grip_rod_0 (hand, W25b).
- Fastener audit + JOINTS: 0 track gaps; structural fixes (shoulder tie, torso halves, e-deck, head bracket, belt duct);
  D33 census 435 → 380 screws (both arms).
- Coordinator items: V-band clamp own part `<side>_roll_vband_clamp`; port from |y| 172; wrist cassette behind the rim
  (arm.WRIST_CASS) + boot; guide steps 7, 8: 0 interferences; elbow cassette ring stands off 2.5 mm (seat-cap M3 tool access).
- rnd.check --since 54932aa (100 min): all ✅ except harness_cad (owners' static rows), pinch (crash on the W25b palm →
  fixed in pinch._sample; re-run), stiffness (OOM in the shared run → re-run alone: 5.89 mm ✅).

- Coordinator round 5: W26A_DM CAD masses in params (also applied on every arm-motor / roll-drive switch: test_params
  36/36); R2 whole workspace 1.505 → 1.482 ❌ (W26a parts alone cannot close it, docs §6); R4 1.499 → 1.502 ✅ after the
  shoulder tie's side-plate windows; pinch RIGID_GROUPS (7 → 5 rows, 0 exposed); stop-pin row traced to pinch's cell
  aggregation (proposal to the pinch owner, docs §6); umbilical fold: duct hole +14 on +y + walled fold well, U-UMB clear;
  wrist drum stops at the face (module clashes 0); harness_cad / fastener_audit re-export stale meshes (ensure_web_meshes,
  dated by the oldest STL).
- rnd.check --since 54932aa (63 min, full): all ✅ except pinch (5 joint-nip rows: 4 roll rows + the stop-pin row),
  harness_cad (stale base meshes in that run; fresh: L/R-TOF × grip_rod_0, hand W25b) and test_params (fixed after, 36/36).
  Non-track regenerated reports restored to 8b51d77.

## Next
1. Report.

## Resume
```bash
python -m rnd.video.web_export_cad              # ≈ 10 min: rnd/out/web/*.stl + fasteners.json
python -m rnd.parts.harness_cad                 # ≈ 2.5 min
python -m rnd.fastener_audit                    # seconds when the meshes are fresh (re-exports if stale)
python -m rnd.pinch                             # ≈ 25 min
python -m rnd.check --since 54932aa
```
