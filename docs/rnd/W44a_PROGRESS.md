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
2. [ ] params: per-set CAD motor offset; Arm.elbow_motor_at derived (l_upper − dz); elbow_hub_mass 0; with_arm_motors carries it.
3. [ ] twin motor geom (non-colliding, CAD y), arm_sizing / budget / inline_study consistent.
4. [ ] after runs, regenerate docs, rnd.check --since dce3ee7, sw/test_description.py.
