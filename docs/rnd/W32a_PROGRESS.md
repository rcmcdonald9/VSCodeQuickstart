# W32a: R2 whole-workspace margin (arm cover masses, elbow ratio) + pinch reachable-sample rule (progress)

Track files: rnd/params.py (arm masses, elbow ratio), rnd/parts/arm.py (elbow pulleys / belt stage), rnd/belts.py,
rnd/arm_sizing.py, rnd/spring.py, rnd/pinch.py, docs. Base commit: 97db9bb.

## Done
- (nothing yet) Confirmed at the base: R2 whole-workspace min = elbow 1.482× (pitch 1.5085×, yaw 1.733×, wrist 1.642×).

## Next
1. Arm cover masses from CAD (covers.arm_frame / forearm_frame / roll_frame / pitch_frame) into params.
2. R2 fix: elbow 20T:40T → 20T:44T…48T (belt, wrap, tension, ears, speed, envelope, stiffness, pinch, spacing).
3. pinch: gap over the reachable samples only; full pinch run.
4. rnd.check --since 97db9bb; report.

## Resume
```bash
python -c "from rnd.spring import workspace_margins as w; print({k: round(v['m_rated'], 4) for k, v in w().items()})"
python -m rnd.pinch                             # ≈ 33 min
python -m rnd.check --since 97db9bb
```
