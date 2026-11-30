# W47a progress: vacuum/pushpull nominal under the D20 default (W46a findings §4)

Base: fdd9733. Files: rnd/tasks_sim/* and the task-sim docs only. Goal: find why wpitch_l can't track 'lane 4: pull'
under D20 and fix it at $0 (pose / IK seed / speed profile / grip pose), or report a real actuator limit with numbers.

- [ ] 1. Diagnose (nominal, D20 vs gim6010): wpitch_l ref/actual/torque vs rating, IK branch, wand contacts.
- [ ] 2. Fix in the planner/controller; nominal pushpull passes under D20; all other nominals unchanged.
- [ ] 3. MC (background): vacuum/pushpull, vacuum/as.
- [ ] 4. Docs: task_sim.md, findings §4 + remaining-failures row.
- [ ] 5. `python -m rnd.check --since fdd9733` (background, summary only).
