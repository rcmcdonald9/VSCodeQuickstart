# W23a progress (hand capability study)

Base commit: fdcc3c3 (branch worktree-agent-ad9f4445edf3a0a35)

Owner (2026-11-28): "I'm very dubious that the hand will be able to handle the actual useful tasks." Study, not a
redesign: the default CAD (rnd/parts/hand.py) is not changed.

## Done
- (nothing yet) plan written.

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
