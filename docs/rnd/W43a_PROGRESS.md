# W43a progress: S0 bench gripper = the CAD rack1 jaw; jaw hulls grasp; forearm-clear expert

Base commit: f468777 (W42a merged). Files: sw/bench_env.py, sw/export_description.py, sw/teleop_sim.py, sw/virtual_arm.py,
sw/test_description.py, docs/SOFTWARE_PLAN.md (S0 rows).

## Baseline (before)
- primitive model (two symmetric stand-in finger boxes, 90 mm): expert 50/50 seeds (0–49).
- meshed model (W42a, hand × cube excluded): expert 32/50 (seeds 0–49; 12/20 on 0–19).

## Done
- [x] bench_env: GRIP (rnd/parts/gripper_rack r1_geom / FINGER / HOOK / CAMS, moving mass FROM CAD via rnd/tasks_sim R1_MOV);
      fixed finger + end block + hook + plate + rails + garage + camera on the hand; moving finger body `jaw_moving`
      (slide `jaw` = opening 0…110 mm, carriage + shroud + finger, 91.5 g); grasp site = fixed pad face at the pad centre;
      30 N force-capped servo, ≈ 85 mm/s; wrist camera at the CAD pose; grip_ctrl(); obs gripper = 1 − opening/110.
- [x] expert: site off the cube by half-width + 3 mm toward the fixed finger; hand yaw chosen among cube faces by IK + clearance
      (plan_yaw / clearance) at pick and at place; GRIP_HOLD 14 steps for the slower jaw.
- [x] export_description: rnd's hand hulls (gripbase / jaws) replaced by HAND_SPLIT (per-piece CAD hulls; the moving parts on
      the jaw_moving link, visual and collision); no hand × cube exclusion; jaw hull friction = pad μ.
- [x] expert, after: primitive 200/200, meshed 199/200 (seeds 0–199; the miss, seed 126: the 0.15 m lift over a cube at
      x 0.42 needs the wrist pitch past its 120° bound, the W14a case). Pick + place yaws planned together (plan_yaws): a
      place yaw chosen only after the grasp left seed 40 with no clear pose (49/50 → 50/50).
- [x] SOFTWARE_PLAN S0.1 / S0.2 / S0.3 rows.
- [ ] pipeline smoke (gen_demos → to_lerobot_v3 → train_bc), SOFTWARE_PLAN S0 rows, full pytest
