# W23b task simulation: progress (resume file)

Owner (2026-11-28): "simulating the actual activities it will be performing with the dexterity that it needs."
Base commit: 9f03998 (branch worktree-agent-a520cf5d7adc0f4fd). Deliverable: docs/rnd/task_sim.md, code in rnd/tasks_sim/.

## Done
- rnd/tasks_sim/robot.py: dynamic whole-robot model from twin.build_xml (base x/y/yaw servos force-limited to the wheels;
  arm joints as torque actuators at peak, computed torque inside the supervisor's KP_MAX/KD_MAX; balancer; armature +
  Coulomb from twin.ACTUATOR_DATASHEET; lift PD + gravity FF; CAD jaw geometry incl. the D21 hook foot), two-arm IK
  (Kin: CAD hulls, furniture clearance, held-object obstacle, idle-arm re-park, jaw flip), supervisor caps (Caps: wraps
  sw.safety.Supervisor for base speed/accel; joint slew, PN hand speed, LOAD_WS / PERSON_WS).
- runner.py: scripted execution (goto with via search, Cartesian line, grasp-first approach, drive, grip, cloth pinch
  weld), logging (torque vs rated/peak, supervisor bound, ZMP vs diamond/octagon, furniture + arm–object contacts,
  load-box checks), filmstrips.
- tasks.py: basket (R2d), fetch, floor pickup, kitchen (plate to dishwasher), shelf, vacuum (2 hands), towel, T-shirt.
- dexmap.py: reachable approach directions at each task's key pose.
- __main__.py: RUNS (variants + Monte Carlo), writes docs/rnd/task_sim.json + rnd/out/tasks_sim/*.png.

## Key findings so far
- basket: as designed the handles reach only ≈ 0.74–0.77 m before the elbow meets the basket rim (lift at 1.05); a 0.55 m
  bed needs ≥ 0.83 → fails. Lift/mast +0.10 m + LOAD_WS z ≤ 0.85 → passes (wrist pitch near peak at set-down).
- D21 hook foot (9 mm proud of the fixed face at the fingertip) blocks side grasps of boxes (shelf) and drags objects on
  release; without it shelf/fetch pass. Floor pickup works by clamping on the foot's end face.
- table/counter work: the shoulder top (1.05 m) is only 0.15–0.30 m above the surfaces: counter placement ≤ ≈ 8 cm deep,
  dishwasher rack: elbow hits the rack front, towel far edge: elbow over the table top.
- vacuum: LOAD_WS x ≤ 0.45 forces the stick against the torso → fails; a 0.65 m box for a floor-supported tool → passes.

## Status (2026-11-29)
- all runs done: docs/rnd/task_sim.json + task_sim.md generated; filmstrips in rnd/out/tasks_sim/

## Next (if resumed)
- better cloth strategy (multi-node pinch, closed-loop fold, drag toward the robot); dishwasher approach from the side;
  re-run with planner rules (implication 1) to separate planner fragility from geometry.

## Resume
```
python -m rnd.tasks_sim --only basket,fetch,floor,kitchen,shelf,vacuum     # rigid tasks + MC (≈ 1 h)
python -m rnd.tasks_sim --only towel,tshirt                                  # cloth
python -m rnd.tasks_sim.report                                               # docs/rnd/task_sim.md from task_sim.json
python -m rnd.check --since 9f03998
```
