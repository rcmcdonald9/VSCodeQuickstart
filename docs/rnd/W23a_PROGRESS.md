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

- Run 2 was killed by the 30-min background cap (no results). Run 3: the MC log is resumable (JSON lines, --log). Rigid
  cells n 50, cloth 10, vacuum 25. The vacuum is pushed against 25 N drag with wrist moments logged, plus a collar case.
  (a)/(a′) fingers got a root V-groove; (a′) stand-off is 10 mm. Result in docs/rnd/hand_sim.json: (a)/(a′) ≥ 94 % on every
  rigid object and cloth; drawer by friction 0 % for every parallel jaw (needs the lip); vacuum (a) 0 % (5–9° turn in
  the grip), (a′) 28 %, current 76 % (throat wedge); wrist pitch 3–4.5 N·m on the push.
- Fable answer 2 (two fingers vs a dexterous hand) recorded (hand_fable_answer2.md, FABLE2_NOTES).
- W23b findings folded in (the hook foot blocks 3 of 8 use cases; the basket elbow-rim clash): recommend (a′) with the hook
  as a lip on the fixed finger. W24c harness items folded into the §5 CAD checks.

- Report regenerated (docs/rnd/hand_study.md, figures). `python -m rnd.check --since fdcc3c3`: no check covers these
  files (all new; rnd/parts/hand.py untouched). Handed back to the lead.

## Next (for the lead / a gripper-redesign track)
1. CAD of (a′) in a new file behind a params switch (fork Robonine/Pinc'Open; ≥ 110 mm; hook lip on the fixed finger;
   W24c cassettes, palm camera, lead grooves); then pinch / dexterity / basket re-runs.
2. M1 bench B1–B3 (one STS3215, $0–3) → T0, B4–B5 (print (c)), B6–B8 as in hand_study.md §6.
3. S2 (wrist pitch/roll torque over the workspace for the bottle and the basket) in rnd/tasks_sim.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-ad9f4445edf3a0a35
git log --oneline fdcc3c3..HEAD
python -m rnd.hand_study            # analysis + report from the cached docs/rnd/hand_sim.json
python -m rnd.hand_sim.trials --n 50 --out docs/rnd/hand_sim.json   # the MuJoCo matrix (≈ 40 min on 3 cores)
python -m rnd.check --since fdcc3c3
```
