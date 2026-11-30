# W47a progress: vacuum/pushpull nominal under the D20 default (W46a findings §4)

Base: fdd9733. Files: rnd/tasks_sim/* and the task-sim docs only. Goal: find why wpitch_l can't track 'lane 4: pull'
under D20 and fix it at $0 (pose / IK seed / speed profile / grip pose), or report a real actuator limit with numbers.

- [ ] 1. Diagnose (nominal, D20 vs gim6010): wpitch_l ref/actual/torque vs rating, IK branch, wand contacts.
  - Same IK branch (identical q_ref, wpitch_l −66.5°). Lane 1 pushes identical on both sets (wpitch_l ≤ 4.7 N·m).
  - D20: in 'lane 1: pull' the wand slips ≈ 70 mm in the LEFT jaws (grip site in hand frame [13,−10,−9] → [−26,48,−53] mm);
    GIM6010 holds ([13,−9,−11]). After that the wrong lever saturates wpitch_l at its 7 N·m peak (rated 3) on every push
    (lanes 2–4), and lane 4 pull reads 48°. So the 48° is a consequence; the cause is the lane-1 pull slip (diag3 next).
- [ ] 2. Fix in the planner/controller; nominal pushpull passes under D20; all other nominals unchanged.
- [ ] 3. MC (background): vacuum/pushpull, vacuum/as.
- [ ] 4. Docs: task_sim.md, findings §4 + remaining-failures row.
- [ ] 5. `python -m rnd.check --since fdd9733` (background, summary only).
