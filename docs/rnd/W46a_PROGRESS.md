# W46a progress: ZMP fail rule, basket set-down gap, fetch/can/shelf regression since W29b (task sim)

Base: 1bee70b (W45a merged). Files: rnd/tasks_sim/* and the task-sim docs only. Commits: ab92e7a, 6aaacec, 426db3a,
fe4776e (+ this file). Handed off at the lead's request (context). docs/rnd/task_sim.json / .md NOT regenerated yet.

## 1. ZMP fail rule (lead decision): done (ab92e7a, docs in task_sim_head.md fe4776e)

- A run fails with kind "tipping (ZMP outside)" when its minimum ZMP margin is < 0 on the octagon or the diamond. The
  margin is as defined before: samples every 10 steps, the first 5 samples skipped. The rule is checked after the
  supervisor and furniture rules (`__main__.run_one`, `metrics()["zmp_out"]`). No other rule was changed.
- Burst counting: the object wrench in each ZMP sample is now the mean over every physics step since the last sample
  (`runner._zmp_acc`, called after each `mj_step`). That is the impulse over the same window the COM finite difference
  spans. Before, it was the instantaneous contact at the sample, which is the same estimator in expectation but random.
  The window's peak-force step is kept as a diagnostic: `zmp_dia_peak_mm` on the nominal run, `zmp_peak` per MC trial.
  Nominal check: kitchen 135/99 (W45a 123/95), basket (b) 67/52.
- Text: task_sim_head.md "Tipping is measured …" paragraph and the "W46a fail rule" paragraph.

## 2. Basket (b) set-down gap: done (6aaacec)

- Cause, seed 1035: on the way down the lift sank to 0.59 m, and the upper arms passed 10–17 mm over the basket's near
  top corners even nominally. The planner's held box is 20 mm short at each end and is dropped at the release. The basket
  then landed 15–20 mm nearer the robot than the hands (the hooks slide along the bars), so upper_r pressed on the
  corner: ≈ 160 N for 0.5 s, ZMP −86 mm.
- Fix (planner rule 15): `Basket.elbows_over_rim`.
  - Before lowering, the basket is modelled as its 4 walls (`Basket.placed_walls` → `Kin.placed`: 6 mocap boxes in
    robot.Kin, 10 mm arm clearance, hands and base excluded). The near and far walls are 20 mm wider (`SWING_X`).
  - The lift's lower bound (`Kin.lift_min`) is raised to the lowest lift at which the 4 cm, set-down, hooks-down and
    hooks-in poses all clear the walls (≈ 0.62 m nominal).
  - Both are cleared after "hands up". No hardware or mass changes.
- Result:
  - 1035 passes at 67/51 with no arm–basket force.
  - b_floor MC 29/50, the same 21 failures as W45a, all before the set-down: capture 10, lift-clear 6, load box 5.
  - Worst passing diamond margin 46 mm (W45a −86).
  - Seed 1034 (already failing in the capture) reads −47 mm: with the new rule it is a ZMP failure too if it ever
    reaches the end.
- That MC ran before rule 18 (lift scan) and before the BASELINE default (neither applies to the basket path). Re-check it
  in the full run.

## 3. Regression since W29b: cause found, planner part fixed

- Bisect on the existing pre-W46a code (fetch/as, fetch/can66, shelf/as; MC 50 each):

  | Tree | fetch | can | shelf |
  |---|---|---|---|
  | 33a5a9e (W29b merge) | 46 | 47 | 20 |
  | cbf8dde (W32a merge) | 46 | 47 | 20 |
  | 5cfe0bb (D20 merge, W35a/W37b) | 41 | 40 | 13 |
  | W45a | 41 | 39 | 14 |

- Isolation on the W45a tree:
  - `PIP_ARM_MOTORS=gim6010` (the GIM6010 hull set, last exported 11-28 without covers, with all of today's masses
    including covers +344 g/arm, base, balancer, W44a) → 46 / 47 / 21. That is W29b's result.
  - motors d20 for these tasks (D20 hulls, masses and motors) → 41 / 39 / 14, the same per seed as the default (GIM6010
    motors on the D20 hulls).
  - So masses, motors, base, balancer and gripper bench have no effect. The cause is the D20 arm's collision geometry
    (W35a hull set, covers included, rnd/out/collision_inline_d20/hulls.json against collision_inline):
    - upper_housing 18 mm longer and 7 mm wider (2086 → 2706 cm³);
    - upper_elbow_cart 30 mm taller (616 → 1062 cm³);
    - torso_pitchmod 25 mm further inboard and 18 mm taller (2765 → 3766 cm³).
  - This is a real hardware (geometry) effect.
- Mechanisms:
  - fetch counter place: upper_r × counter_top on the IK, 5 trials in each of fetch and can;
  - fetch raise to carry: upper_r hits the table top, ≈ 70 N, pitch_r 27° behind, a fault; 1 trial in fetch, 3 in can;
  - shelf pull-out: torso × upper_r self-collision at 88 %, 4 trials;
  - shelf: more upper_r × shelf_b3 and idle upper_l × shelf_b2 clearance failures.
- Planner fixes (6aaacec):
  - (16) the fetch counter place is pre-checked, and the base backs off 2–4 cm (`retry_from_base`, world goal fixed,
    `sc["goal"]` from `b_place`); the raise to carry is planned 15 mm clear (`Fetch.TRANSFER_CLEAR`,
    `Kin.set_furn_clear`);
  - (17) the shelf pull-out falls back to the base on self-collision;
  - (18) `Kin.solve` retries poses whose every solution collides with the lift held higher (`LIFT_SCAN`).
- MC with the fixes (W46a tree before fe4776e):

  | | W29b | W45a | W46a |
  |---|---|---|---|
  | fetch | 46 | 41 | **47** |
  | can | 47 | 39 | **47** |
  | shelf | 20 | 14 | **17** |

  - The remaining fetch and can failures are exactly W29b's (1039 and 1048 wpitch faults, 1045 outcome).
  - Worst passing diamond margins: fetch 86, can 90, shelf 91 mm.
  - Shelf is still −3 against W29b: upper_r × shelf_b3 clearance (1010, 1016, 1024, 1038, 1045, 1049) and upper_l ×
    shelf_b2 with the base offsets "not reachable" (1004). These are the larger D20 upper arm at the 1.40 m board.
- fe4776e: tasks with no motor set now run BASELINE (D20, as designed) instead of the GIM6010/D20-hull hybrid. On the old
  planner this gave identical outcomes per seed, but it is not yet re-run with the new rules.

## Next steps (exact)

1. Optional, cheap: shelf upper_r × shelf_b3. Look at 1016/1038/1045 with the scratch `diag_ev.py`-style trial runner; try
   the reach-in pre-grasp with the lift scan, or a lower approach. Stop if not ≥ +2/50.
2. Optional: split covers from D20 cans. Export the GIM6010 hulls with covers in a scratch `git archive` copy
   (`PIP_ARM_MOTORS=gim6010 python -m rnd.parts.collision`, started then stopped here, minutes of CAD), then run the 3 MC
   slices there with `PIP_ARM_MOTORS=gim6010`. Never commit rnd/out.
3. Full run: `python -m rnd.tasks_sim --jobs 3 > log 2>&1` in the background (writes docs/rnd/task_sim.json, MC on every
   nominal pass), then `python -m rnd.tasks_sim.report`. Check the new "W46a re-run" table: nominal and MC per
   configuration, the worst passing ZMP (must be ≥ 0 under the rule), and any "tipping (ZMP outside)" failures.
4. Write the W46a findings into rnd/tasks_sim/task_sim_findings.md (sections 1–3 above with the final numbers). Add the
   remaining-failures row for the shelf (a D20 geometry effect). Re-run the report. Commit.
5. `python -m rnd.check --since 1bee70b > file 2>&1` in the background; read the summary only.
