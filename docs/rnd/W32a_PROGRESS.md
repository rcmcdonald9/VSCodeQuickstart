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
  +11 g: elbow 1.569 (8-seed band 1.569–1.61).
- Balancer K 4.5 → 5.4 (= the bare-arm fit, a = 57.8 of the 40–60 slot): pitch 1.502 at the scored seed (8-seed band
  1.461–1.510, mean 1.494: thin). K 6.0 (pin B r 20 → 24, shoulder.py / balancer.py, not this track) → 1.539 (band 1.503–1.546).
- pinch: gap over reachable samples (run_joint / run_lift → _aggregate; tr.legacy keeps the old aggregation; the report
  lists the rows the rule changes). Method text in the module docstring item 3.

## Next
1. pinch quick yaw test (scratchpad) → full pinch.
2. stiffness (heavy), CAD checks for the 44T (assembly_check, integration, spacing, swept, assembly_seq), belts / spring /
   arm_sizing docs, tip / stow / dexterity / basket / power_off / hand_speed read-only.
3. rnd.check --since 97db9bb; report (R4 and sag escalate: covers' mass).

## Resume
```bash
python -c "from rnd.spring import workspace_margins as w; print({k: round(v['m_rated'], 4) for k, v in w().items()})"
python -m rnd.pinch --joints yaw --out /tmp/pinch_yaw     # ≈ 10 min: the stop-pin row under both rules
python -m rnd.pinch                                       # ≈ 33 min (more on a loaded machine)
python -m rnd.stiffness                                   # heavy
python -m rnd.check --since 97db9bb
```
