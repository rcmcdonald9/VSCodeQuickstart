# W28b: rack1 hand in the whole-robot task sim, basket $0 options, wrist torque, people-near pause time (resume file)

Brief (lead): put the drawn rack1 gripper (W25b, PIP_GRIPPER=rack1) into rnd/tasks_sim; re-run all 8 tasks (50-trial MC on
the passing ones) against W25a's table; basket $0 options (a) set-down box x ≤ 0.50 base-stopped + ramped capture + tip
re-check, (b) basket on the floor by the bed, (c) elbow-clearing postures; lift +0.10 m as comparison only; wrist pitch /
roll peak + p90 vs 3 / 0.98 N·m with W25b's pole rule; people-near 3.5 m pause time per typical run (rules unchanged).
Files: rnd/tasks_sim/*, docs/rnd/task_sim.md/json, sw/safety.py LOAD_MODES / set-down rules only + their sw tests.
Base commit: a899638 (branch worktree-agent-a20b3487900bbf58e). No CAD, params, hand_sim, electrical, guide or BOM edits ($0).

## Done
- W25a's results kept as docs/rnd/task_sim_w25a.json (the "before"); docs/rnd/task_sim.json starts empty for W28b.
- robot.py: rack1 hand (GRIPPER="rack1"; "pivot" = W25a's model): R1 constants = gripper_rack.r1_geom() (check_r1() ok),
  hand_sim pad/hard classes, finger prisms with the V-groove and 2 mm tips, hook lip + 4 mm plate on the fixed finger's back,
  plate/rods/rack/end block/garage/camera + cheeks, moving body (91.5 g FROM CAD) on a 0–110 mm slide; hand mass placed so
  the roll self-moment is the CAD's 0.113 N·m; Kin models the moving finger at its planned opening; shoulder-roll bound.
- runner.py: R17 closing (fast to w+25 mm, ≤ 50 mm/s at ≤ 15 N, then 30 N), open to w+40 mm; wrist roll torque logged; p90;
  PERSON_WS / base-fast / heavy intervals per run (people cost).
- tasks.py: grasps from the fixed face x 30 (no hook-foot terms), pre-open per object; basket: hook-only carry (jaws closed),
  lip-top targets, tilt 0 (20° put the lip 55 mm off the wrist-pitch axis: 3.2 N·m > 3 rated), camera side up, guarded seat
  (plates 6 mm into the bars), outside grip, carry x 0.45, ramped capture check (a), set-down mode (a), floor-by-bed (b),
  postures (c); vacuum: W25b pole rule (side, across the jaw, push-only), head-camera closed loop (lanes aimed + steered,
  head lifted for shifts), 5 lanes × 0.15 m.
- sw/safety.py 6c. "basket_setdown" (x ≤ 0.50, z ≤ 0.85, ≤ 10 kg, base stopped: refused while moving → "basket"; base cap 0
  while in force) + sw/test_s1.py test_load_modes. tipcheck: setdown base-stopped worst 39 mm (4/4 ≥ 30); with braking 20 mm.
- MC (rigid): fetch 45/50, can Ø66 45/50, floor 31/50, kitchen 14/50, shelf 20/50 (docs/rnd/task_sim_batch_rigid.json).
- Basket nominal: as designed ✗ (raise over bed height: upper arm × basket), (a) alone ✗ (same), (b)+(a) ✓, (c) ✗ (shoulder
  abduction: no IK, wrist pitch at its 107° limit; wrist tilt ±10°: capture fails or rim 2 mm), lift +0.10 ✗ narrowly (rack1's
  lip rides 10 mm higher on the hand than the D21 foot: 2–5 mm vs the planner's 10 mm load clearance).

- Final as designed (W25a → W28b): basket ✗ → ✗ (raise to bed height, elbows at the rim), fetch 17 → 45/50, can Ø66 ✗ → 45/50,
  floor 30 → 31/50, kitchen ✗ → 14/50, shelf 16 → 20/50, vacuum 32 → 10/50 (push-only under the W25b rule, closed head loop,
  116 s), towel ✗, T-shirt ✗ → 5/8 as designed (W25a 4/8). Basket (b) floor-by-bed + (a): 30/50. Lift +0.10: ✗ narrowly (was 8/50).
- Wrists: vacuum pitch 4.7 / roll 1.5 N·m peaks (over 3 / 0.98); basket landing transients 4–5 N·m; others p90 ≤ 1.6 / 0.14.
- People (typical home): rigid tasks +2–11 s per run (7–14 %); basket +3–4 min (SW-T7 9.5 m).
- sw.test_s1 / test_s2 pass.

## Next
1. DONE: vacuum push + pull MC 14/50; report regenerated; `python -m rnd.check --since a899638`: sw.test_s1 ✅ sw.test_s2 ✅.
2. Lead: RND_LOG + scorecard; gripper CAD owner: deeper hook lip (R2/R3 in task_sim.md); owner: basket task definition
   (b) and the people-near question.

## Resume
```
python -m rnd.tasks_sim --only fetch --var as --trials 0        # one nominal run
python -m rnd.tasks_sim --only basket,fetch,floor,kitchen,shelf,vacuum --jobs 2
python -m rnd.tasks_sim --only fetch,floor,kitchen,shelf --var as,can66 --jobs 2 --json task_sim_batch_rigid.json
python -m rnd.tasks_sim --only basket --json task_sim_batch_zbasket.json
python -m rnd.tasks_sim --only vacuum --jobs 2 --json task_sim_batch_bv.json
python -m rnd.tasks_sim --only towel,tshirt --json task_sim_batch_cloth.json
python -m rnd.tasks_sim --var as,d20,b_floor --trials 0 --no-dexmap --json task_sim_people.json && python -m rnd.tasks_sim.people
python -m rnd.tasks_sim.tipcheck
python -m rnd.tasks_sim.report
python -m sw.test_s1 && python -m sw.test_s2
python -m rnd.check --since a899638
```
