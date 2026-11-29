# W28b: rack1 hand in the whole-robot task sim, basket $0 options, wrist torque, people-near pause time (resume file)

Brief (lead): put the drawn rack1 gripper (W25b, PIP_GRIPPER=rack1) into rnd/tasks_sim; re-run all 8 tasks (50-trial MC on
the passing ones) against W25a's table; basket $0 options (a) set-down box x ≤ 0.50 base-stopped + ramped capture + tip
re-check, (b) basket on the floor by the bed, (c) elbow-clearing postures; lift +0.10 m as comparison only; wrist pitch /
roll peak + p90 vs 3 / 0.98 N·m with W25b's pole rule; people-near 3.5 m pause time per typical run (rules unchanged).
Files: rnd/tasks_sim/*, docs/rnd/task_sim.md/json, sw/safety.py LOAD_MODES / set-down rules only + their sw tests.
Base commit: a899638 (branch worktree-agent-a20b3487900bbf58e). No CAD, params, hand_sim, electrical, guide or BOM edits ($0).

## Done
- W25a's results kept as docs/rnd/task_sim_w25a.json (the "before"); docs/rnd/task_sim.json starts empty for W28b.

## Next
1. robot.py: rack1 hand model (geometry from rnd/parts/gripper_rack.r1_geom, masses FROM CAD, hand_sim pad/hard contact
   classes); runner: slide jaw, R17 closing rule, wrist roll logged; tasks: new grasp offsets, hook lip on the fixed finger.
2. Nominal runs of the 8 tasks, then MC 50 on the passing ones (≤ 2 jobs: shared machine).
3. Basket options (a)/(b)/(c), lift +0.10 comparison; tipcheck set-down mode; safety.py LOAD_MODES + tests.
4. Wrist torque table, people-near pause estimate, report, checks.

## Resume
```
python -m rnd.tasks_sim --only fetch --var as --trials 0        # one nominal run
python -m rnd.tasks_sim --only basket,fetch,floor,kitchen,shelf,vacuum --jobs 2
python -m rnd.tasks_sim.report
python -m sw.test_s1 && python -m sw.test_s2
python -m rnd.check --since a899638
```
