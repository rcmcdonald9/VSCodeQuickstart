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
- [x] expert, after: primitive 200/200, meshed 200/200 (seeds 0–199). Pick + place yaws planned together (plan_yaws, with
      the mid-twist carry pose); tilt to hand-down + twist about the hand axis (TWIST_STEP 0.07) instead of the geodesic (the
      geodesic to a yaw up to 135° away wandered teleop's warm-started IK); approach stays high until the hand points down.
- [x] teleop (test_teleop): DQ_STEP_WROLL 0.07 (the twin's wrist roll lagged past the 0.35 rad tracking stop on big twists);
      e-stop drift bound = each joint's own coast |v|·τ(1−e^(−t/τ)), τ = M_ii / damping (a pitch-led stop coasts ≈ 0.16 s × v,
      over the old fixed 0.12 s × v).
- [x] pipeline smoke: gen_demos (4 eps, 100 %) → to_lerobot_v3 (v3.0, actions exact) → train_bc (1 epoch, 2 evals) ran; the
      smoke's docs/sw lerobot_v3 / train_bc outputs reverted (the committed ones are the 200-episode runs). gen_demos'
      expert_success no longer counts a batch's surplus episodes as failures.
- [x] SOFTWARE_PLAN S0.1 / S0.2 / S0.3 rows.
- [ ] pipeline smoke (gen_demos → to_lerobot_v3 → train_bc), SOFTWARE_PLAN S0 rows, full pytest
- [x] `python -m pytest -q sw`: 34 passed (9 min 22 s). Regenerated docs/sw integrated_stop / soak_virtual_step1(_drift) /
      sysid_rehearsal outputs reverted: loop-timing fields and the worktree path only (the step-1 soak runs on the rig model,
      not the bench hand).

## Findings for others
- Nothing needed outside sw/ and docs: the CAD numbers come from rnd/parts/gripper_rack.py and rnd/tasks_sim/robot.R1_MOV
  (read only; sw/test_description.py fails if they drift). If W42b's roll/yaw CAD changes the hulls, rerun
  `python -m sw.export_description` (≈ 6 min; meshes are gitignored).
- The 0.15 m lift / 0.18 m retreat over a cube near x 0.41 needs the wrist pitch past its 120° bound (as W14a found); the
  expert/leader move on, but a top-down policy near the base inherits it.
- Expert episodes are ≈ 96 frames (were ≈ 69): the jaw is now the STS3215's speed (≈ 85 mm/s), held 14 steps per close/open.
