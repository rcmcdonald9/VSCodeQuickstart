# W25a task-sim fixes, step 12(a): progress (resume file)

Brief: RND_PLAN §4 item 12(a): $0 planner rules + supervisor load-box modes (vacuum 0.65 m out, basket 0.85 m high;
tip re-check), then re-simulate all 8 tasks (50-trial MC on each passing one + no-hook / lift +0.10 m study variants).
Base commit: c712f6e (branch worktree-agent-a4e0c03da40e4150a). Files: rnd/tasks_sim/*, sw/safety.py (load modes),
sw tests, docs/rnd/task_sim.md/json. No CAD, no BOM, no parts ($0).

## Done
- sw/safety.py 6b. LOAD_MODES: "floor_tool" (x ≤ 0.65, ≤ 2.5 kg) and "basket" (z ≤ 0.85, ≤ 10 kg), declared with
  set_payload(kg, mode=...), expire on the next set_payload without it, refused over max_kg; people boxes unchanged.
  sw/test_s1.py test_load_modes (12b).
- tip re-check rnd/tasks_sim/tipcheck.py → docs/rnd/task_sim_tip.json: floor_tool 12/12 ≥ 30 mm (worst 42), basket
  8/8 (worst 33), e-stop a30 ≥ 0.39 > 0.3 ramp, snag at the caps passes (basket 10 kg 21 % / 270 N at 0.15), SW-T6 floor
  tool 3.4 m ≤ 3.5. No extra base cap needed for the high basket.
- planner rules: 1 rad/s large transfers; denser path checks (0.04 rad); held object modelled vs arm + furniture
  (it was unchecked: the shelf box hit the boards, the fetch hook hit the table: that was the 18–25° wrist-pitch "lag");
  tracking > TRACK_FAULT now fails a run; base re-position on a failed reach (fetch, shelf, vacuum, floor);
  line → joint-space fallback; basket square-up + measured bed edge; shelf pull-out with the base; plate placed
  top-down into the rack; vacuum plans both grasps with a shared lift first; vacuum in floor_tool mode.
- nominal (as designed): basket ✗ (elbow/rim, geometry), fetch ✓, floor ✓, kitchen ✗ (hook foot: plate swings in the
  pinch; ✓ without the hook), shelf ✓ (was ✗), vacuum ✓ (was ✗), towel ✗, tshirt ✗.
- fetch MC failure cause found: the 45° can grasp is a fingertip pinch (on the hook foot's end face or the fin-ray tip
  corner) that creeps out in ≈ 10 s; tried grasp depth / tilt / level carry: no gain (gripper, not planner).

## Next
1. quick MCs → full re-run `python -m rnd.tasks_sim --jobs 3` (writes docs/rnd/task_sim.json), towel UNDER variant
2. report.py: before/after table (W23b numbers kept in task_sim_w23b.json), tip section, remaining failures + fixes
3. sw tests, rnd.check --since c712f6e, final commit

## Resume
```
python -m rnd.tasks_sim.tipcheck                                             # tip re-check of the load modes
python -m rnd.tasks_sim --jobs 3 --no-dexmap                                 # all tasks, nominal + MC (≈ 1 h on 3 cores)
python -m rnd.tasks_sim.report                                               # docs/rnd/task_sim.md
python -m sw.test_s1 && python -m sw.test_s2
python -m rnd.check --since c712f6e
```
