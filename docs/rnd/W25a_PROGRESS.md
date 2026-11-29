# W25a task-sim fixes, step 12(a): progress (resume file)

Brief: RND_PLAN §4 item 12(a): $0 planner rules + supervisor load-box modes (vacuum 0.65 m out, basket 0.85 m high;
tip re-check), then re-simulate all 8 tasks (50-trial MC on each passing one + no-hook / lift +0.10 m study variants).
Base commit: c712f6e (branch worktree-agent-a4e0c03da40e4150a). Files: rnd/tasks_sim/*, sw/safety.py (load modes),
sw tests, docs/rnd/task_sim.md/json. No CAD, no BOM, no parts ($0).

## Done
- (start) read task_sim.md, W23b_PROGRESS.md, RND_PLAN §1 / §4 item 12, tip.md method.

## Next
1. planner rules in rnd/tasks_sim (slew ≈ 1 rad/s on large transfers, sidestep, basket back-off, base re-position on a
   failed reach, counter ≤ 8 cm, filmstrip-driven fixes)
2. sw/safety.py LOAD_MODES (floor_tool, basket) + tests; tip re-check (rnd/tasks_sim/tipcheck.py)
3. re-run all tasks + MC; report

## Resume
```
python -m rnd.tasks_sim --only basket,fetch,floor,kitchen,shelf,vacuum     # rigid tasks + MC
python -m rnd.tasks_sim --only towel,tshirt                                  # cloth
python -m rnd.tasks_sim.report                                               # docs/rnd/task_sim.md
python -m sw.test_s1 && python -m sw.test_s2
python -m rnd.check --since c712f6e
```
