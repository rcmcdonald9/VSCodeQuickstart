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
- Fin-ray frame FEA (finray_fea): linear 2-D frame; gives face stiffness (moving 18–24 N/mm, fixed 3.5–5 N/mm at
  10 N); it does NOT reproduce the fin-ray curl (geometric nonlinearity / rib hinging), stated as a limit.
- rnd/hand_sim/: grippers.py (current, pivot_fixed (c), parallel_rack (a), parallel_finray (b)), objects.py (11
  objects incl. flex cloth, drawer), trials.py (scripted grasps, pose noise, cloth pinch needs both jaws in contact,
  2-hand vacuum). MC run 1 started (n 20): scratchpad hand_sim_run1.json → docs/rnd/hand_sim.json.
- Requirements: "moment" kind (level vs swing-to-hang).
- Fable prompt written: docs/rnd/hand_fable_prompt.md (no Agent tool here: the lead runs it and returns the answer).
- Fable answer in docs/rnd/hand_fable_answer.md (verbatim); FABLE_NOTES in hand_study.py: adopted Ø18 module-1 pinion,
  fingertip spec, palm hook, B1–B7, ≥ 50 trials, arched fork, one-fixed-finger variant (a′); rejected the 10.3 N·m
  wrist claim (basket is carried hands-down, basket.md ≤ 0.1 N·m) and the wrist-roll-servo-as-bearing claim (D16 spindle).
- Report writer done (docs/rnd/hand_study.md, sections 1–7). MC run 2 (n 50, 5 grippers × 12 objects + vacuum) running:
  scratchpad hand_sim_run2.json.

## Next (after run 2)
1. cp the run-2 JSON to docs/rnd/hand_sim.json; `python -m rnd.hand_study` (report + rates figure + frames figure).
2. Fill SIM_NOTES (mechanistic reading of the runs) in rnd/hand_study.py; re-generate; commit.
3. `python -m rnd.check --since fdcc3c3`; hand back (benchmark, requirements, verdicts, sim, recommendation, RND_LOG lines).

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
python -m rnd.hand_study            # analysis + report from the cached docs/rnd/hand_sim.json
python -m rnd.hand_sim.trials --n 50 --out docs/rnd/hand_sim.json   # the MuJoCo matrix (≈ 40 min on 3 cores)
python -m rnd.check --since fdcc3c3
```
