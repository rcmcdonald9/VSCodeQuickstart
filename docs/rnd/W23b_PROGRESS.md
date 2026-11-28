# W23b task simulation: progress (resume file)

Owner (2026-11-28): "simulating the actual activities it will be performing with the dexterity that it needs."
Base commit: 9f03998 (branch worktree-agent-a520cf5d7adc0f4fd). Deliverable: docs/rnd/task_sim.md, code in rnd/tasks_sim/.

## Done
- read RND_PLAN §1–2, basket.md, twin.py, sim.py, dexterity.py, sw/safety.py, hand CAD (rnd/parts/hand.py)
- measured the gripper aperture from the hand CAD (moving jaw −40°: 44 mm at the finger root, ≈ 60–70 mm at the tips)

## Next
- rnd/tasks_sim/robot.py (dynamic whole-robot model + 2-arm IK + supervisor caps), world.py, runner.py, tasks.py

## Resume
```
python -m rnd.tasks_sim            # all tasks, nominal + trials, writes docs/rnd/task_sim.md
python -m rnd.check --since 9f03998
```
