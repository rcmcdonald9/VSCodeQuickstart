# W44a progress: book the D20 elbow motor at its CAD position (W42a finding)

Base: dce3ee7. Files: rnd/params.py (arm mass bookkeeping), rnd/arm_sizing.py, rnd/budget.py, rnd/inline_study.py, rnd/twin.py
and the docs they generate. Not touched: CAD geometry, PIP_YAW_AFT, sw/*.

## Findings so far

- CAD (rnd/parts/arm.py `assembly()`, part "e_motor", centroid in the upper-arm frame): D20 (0, −46.4, −117.03) mm, i.e.
  83.67 mm above the elbow axis (= BELT_C, the motor axis is the belt's small-pulley centre) and 46.4 mm toward −Y (inboard).
  GIM6010 set (PIP_ARM_MOTORS=gim6010): (0, −41.4, −130.28) mm, 70.42 mm above the elbow axis (= BELT_C). So the baseline
  gim6010 CAD also has the motor up the arm; the inline study sets have no CAD (motor on the elbow axis) and stay as they are.
- Double count: `elbow_hub_mass` 0.12 kg (big pulley + hub + 2 × 61808 + tensioner, ESTIMATE) is already in `bone_mass_upper`
  via arm.masses(): "elbow shaft + integral 62T", "bearings: 2×61808 + …", the D26 direct stage (no tensioner, fixed centre),
  the belt line. Booking it again would add 0.12 kg per arm twice. → hub mass 0 for the CAD sets.

## Plan / status

1. [x] before runs (scratchpad): gates.py (spring R2 ws, R2c, R2d basket, stiffness moments, R1 / R12), rnd.tip, rnd.stiffness,
   rnd.tasks_sim --trials 0.
2. [x] params: per-set CAD motor offset; Arm.elbow_motor_at derived (l_upper − dz); elbow_hub_mass 0; with_arm_motors carries it.
3. [x] twin motor geom (non-colliding, CAD y), arm_sizing / budget / inline_study consistent.
4. [x] after runs, regenerate docs, rnd.check --since dce3ee7, sw/test_description.py.

## Results (before dce3ee7 → after, default d20)

- R2 whole workspace rated / peak 1.642 / 2.761 → 1.642 / 2.761 (binding joint not pitch/elbow; pitch rated 2.377 → 2.422,
  roll 2.373 → 2.421). d20_yaw 1.574 / 3.198 → 1.572 / 3.202; gim6010 1.530 / 2.312 → 1.557 / 2.313.
- R2c hug 1.524× (0.20 m 1.800×) unchanged (elbow-bound; the motor was never outboard of the elbow axis).
- R2d basket d20 pass, worst 1.032 → 1.039; d20_yaw 1.036 → 1.044.
- R2b 5.92 / 1.18 → 5.89 / 1.18 mm (roll-link moment 18.17 → 17.85 N·m, yaw 14.56 → 14.24, tube 1.057 → 1.045).
- R1 95.3 % → 95.3 %; R12 94.6 → 95.4 mm. A10 tip 16/16, worst 45.7 → 47.4 mm; R4 threshold 1.542× → 1.541×.
- Task sim nominal 7 → 8 pass (vacuum/pushpull tracking 26.8° → 10.5°, now passes); kitchen zmp oct/dia 92/57 → 66/21 mm (still pass).
- test_params 36/36.
- rnd.check --since dce3ee7: rnd.basket ✅, rnd.test_params ✅, rnd.run_all --quick ✅ (its quick SCORECARD / twin.md reverted to the
  full run's). sw/test_description.py: 3 passed, 2 skipped. Done; report handed back.
