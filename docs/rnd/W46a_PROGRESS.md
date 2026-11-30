# W46a progress: ZMP fail rule, basket set-down gap, fetch/can/shelf regression since W29b (task sim)

Base: 1bee70b (W45a merged). Files: rnd/tasks_sim/* and the task-sim docs only. Scratch: bisect trees and scripts in the
session scratchpad (w46a/), not committed.

## 1. ZMP fail rule (lead decision) — done, commit ab92e7a

- A run fails ("tipping (ZMP outside)") when its minimum ZMP margin is < 0 on the octagon or the diamond (the margin as
  defined: samples every 10 steps, the first 5 samples skipped). Checked after the supervisor / furniture rules.
- Honest burst counting: the object wrench in each ZMP sample is now the mean over every physics step since the last
  sample (the impulse over the window the COM finite difference spans), not the contacts at the sample instant. The
  window's peak-force step is logged as a diagnostic (`zmp_dia_peak_mm`, per MC trial `zmp_peak`).

## 2. Basket (b) set-down gap — done, commit 6aaacec

- Seed 1035: the lift sank to 0.59 m on the way down; the upper arms passed 10–17 mm over the basket's near corners
  nominally (the held box is 20 mm short at each end and is dropped at the release); the basket landed 15–20 mm nearer
  than the hands → upper_r on the corner, ≈ 160 N, ZMP −86 mm.
- Fix (planner rule): Basket.elbows_over_rim: before lowering, the basket is modelled as its four walls (Kin.placed, the
  near/far walls widened by SWING_X 20 mm for the hook play along the bars), and the lift's lower bound (Kin.lift_min) is
  raised to the lowest lift where every set-down / release pose clears them by 10 mm (nominal 0.62 m). Cleared after
  "hands up". 1035 now passes at 67/51 mm with no arm–basket contact; b_floor MC 29/50 (same failures as before, all
  before the set-down), worst passing diamond 46 mm (was −86).

## 3. Regression since W29b — cause found

- Bisect (MC fetch/can66/shelf, 50 each): W29b merge 33a5a9e 46/47/20 (reproduces W29b); W32a merge cbf8dde 46/47/20;
  D20 merge 5cfe0bb 41/40/13; W45a 41/39/14.
- On the current tree: PIP_ARM_MOTORS=gim6010 (GIM6010 hulls = the 11-28 set, current masses incl. covers, balancer,
  base) → 46/47/21; motors d20 for these tasks (D20 hulls + masses + motors) → 41/39/14, per seed identical to the
  default (GIM6010 motors on the D20 hulls). So masses, motors, base, balancer: no effect. The cause is the D20 arm's
  collision geometry (W35a hulls, covers included): upper_housing 18 mm longer / 7 mm wider, elbow cart 30 mm taller,
  pitch module 25 mm further inboard.
- Mechanisms: fetch place on the counter (upper_r × counter_top, 5 trials), fetch raise to carry (upper_r hits the
  table top, 70 N → pitch_r 27° behind: fault; 1 as / 3 can), shelf pull-out (torso × upper_r self-collision, 4 trials).
- Planner fixes (commit 6aaacec): counter place pre-checked + base back-off retry; raise-to-carry planned 15 mm clear;
  shelf pull-out falls back to the base on self-collision; IK lift scan on all-collision poses.

## Status

- [x] rule + sampling; [x] basket fix; [x] bisect; [ ] MC of the fixes; [ ] covers-vs-cans split (GIM6010 hulls with
  covers exported in scratch); [ ] full MC run + docs; [ ] rnd.check --since 1bee70b
