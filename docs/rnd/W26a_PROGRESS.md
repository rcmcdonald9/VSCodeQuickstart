# W26a: harness mounting features, fastener audit, fewest fasteners (progress)

Track files: rnd/parts/roll.py, shoulder.py, arm.py, upper.py; covers.py (non-base functions only); rnd/assembly_seq.py
(non-base entries); docs; rnd/fastener_audit.py (new); rnd/check.py (CAD set). Small additive edits outside the list,
needed by the new parts: rnd/spacing.py (MATE / RUNNING rows), rnd/parts/collision.py (the clamp in the ferrule hull).
Base commit: 54932aa. Main merged in twice (guide v4 W26b; W25b gripper).

## Done
- Harness features cut (docs/rnd/W26a_features.md §1). harness_cad: 0 through solids and 0 feature crossings in the
  track's files; the 2 static fails left are the base's (B-RING × deck0/2/3, B-LDR × w0_pod).
- rnd/fastener_audit.py + JOINTS tables; 0 track gaps; structural fixes (shoulder tie, torso halves, e-deck, head bracket,
  belt duct); D33 trims (census in docs/rnd/fastener_audit.md).
- Coordinator items: V-band clamp own part `<side>_roll_vband_clamp`; torso port from |y| 172 (pitch spring ring 2.6 mm
  clear); wrist-pitch cassette behind the rim (arm.WRIST_CASS) + boot round it; guide 7.3 tie fix (tie 1 mm inside the
  torso's rounded edges).
- Guide check 7, 8 (with a scratch steps file adding arm_e_spring_ring to step 9): 7.3 had 2 contacts (tie × shell edge)
  → fixed, re-running.

## Next
1. Guide 7, 8 re-check; harness_cad; fastener_audit.
2. `python -m rnd.check --since 54932aa`.
3. Report (features, harness, audit, counts, BOM / mass, guide changes, RND_LOG lines).

## Resume
```bash
python -m rnd.video.web_export_cad              # ≈ 10 min: rnd/out/web/*.stl + fasteners.json
python rnd/video/web_assembly_check.py --steps <web_steps with arm_e_spring_ring in step 9> --only 7,8 --jobs 2
python -m rnd.parts.harness_cad                 # ≈ 2.5 min
python -m rnd.fastener_audit                    # seconds when the meshes are fresh (re-exports if stale)
python -m rnd.check --since 54932aa
```
