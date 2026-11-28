# W23a progress (hand capability study)

Base commit: fdcc3c3 (branch worktree-agent-ad9f4445edf3a0a35)

Owner (2026-11-28): "I'm very dubious that the hand will be able to handle the actual useful tasks." Study, not a
redesign: the default CAD (rnd/parts/hand.py) is not changed.

## Done
- Plan; lead's rule (RND_PLAN §1 "Cost and scope discipline"): adequate → say so and stop; rank fixes by cost ($0
  printed first); per change: task unlocked, cost, mass, can it wait for the Step 2 bench grip test.
- Benchmark (web search; arxiv.org / github.io not fetchable from this session) → BENCH in rnd/hand_study.py.
- CAD findings (rnd/hand_study.py cad_geometry/kinematics/table_reach):
  - jaw range −93.9° (base) … **+45.4° (moving jaw's mount plate hits the servo sleeve)**; at the closing limit the
    fin-ray gap is still **10.1 mm** (CAD distance); the moving tip's arc (r 44.8 mm about the shaft) never reaches
    the fixed face below 16 mm above the fixed fingertip: thinnest pinch 11 mm, 31 mm at 2 mm above the tip.
  - the D21 hook foot is the lowest point (8 mm under the fin-ray tips): the pinch point is ≥ 23 mm above a table
    at any wrist tilt; max cylinder ≈ Ø70 (wedge ejects past ≈ Ø60), Ø82 does not fit.
  - force: 22–39 N at rated torque (lever 25–45 mm); continuous ≈ 0.57 N·m (ESTIMATE thermal) → ≈ 13–16 N.
- Fin-ray frame FEA written (finray_fea), being checked.

## Next
1. Benchmark public grippers/hands (web, cited) → docs/rnd/hand_study.md §1.
2. Task requirements per use case (rnd/hand_study.py `requirements`).
3. Current gripper analysis from the CAD (kinematics sweep, force, thermal, fin-ray frame FEA, table reach, hook).
4. MuJoCo grasp trials (rnd/hand_sim/): current + alternatives, pose noise, cloth pinch, vacuum hold.
5. Recommendation + M1 Step 2 bench plan; `python -m rnd.check --since fdcc3c3`.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-ad9f4445edf3a0a35
git log --oneline fdcc3c3..HEAD
python -m rnd.hand_study            # analysis + sim → docs/rnd/hand_study.md/.json, docs/rnd/img/hand_*.png
python -m rnd.check --since fdcc3c3
```
