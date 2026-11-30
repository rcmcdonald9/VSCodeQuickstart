# W45a progress: kitchen/as ZMP drop after W44a (task sim)

Base: fd2c0f7 (W44a). Files: rnd/tasks_sim/* and the task-sim docs only.

## Findings

- The worst sample after W44a (oct/dia 66/21 mm) is one 20 ms log sample at t 38.51 s in "over the slot: pre-grasp":
  the held plate's rim scrapes the dishwasher top (dw_top, 1.5 s, ≤ 39 N) and the tub front (dw_tub, 0.7 s, ≤ 50 N),
  a 3–4-step contact chatter. The ZMP adds the object contact forces on the hand *instantaneously* every 10 steps,
  so the sampled value of that chatter is random: before W44a the samples missed the peaks (that segment 112/72),
  after W44a one landed on a 50 N peak (66/21). The scrape is the same in both trees (diag on dce3ee7 and fd2c0f7).
- Cause of the scrape: a planner model error. Kitchen held the Ø270 plate as its inscribed square (half R/√2 = 95 mm),
  so the outer 40 mm of the rim was never checked against the furniture on the transfer to the slot (the hand turns
  45° → 0°, swinging the rim into the tub face and under dw_top).
- The pre-W44a worst sample (92/57, "open the jaw to the object", t 5.356) was a measurement artifact: _log runs every
  10 steps within a segment, so across a segment boundary the sample spacing is 1–10 steps, but the COM finite
  differences divided by a fixed 10 dt. With the base still creeping (0.056 m/s) at the end of the drive, the 14 ms gap
  read as a velocity drop → fake deceleration spike.
- Not the mass model, not a controller/profile transient.

## Fixes (committed)

1. tasks.Kitchen: the plate held as a cylinder (r 0.135, half 7.5 mm, axis y) — new "cyl" shape in robot.Kin
   (heldc / heldcf geoms on a 2nd mocap body) and runner.hold_object(shape=).  Nominal: no plate–furniture contact on
   the transfer any more; still passes.
2. runner._log ZMP: finite differences on the true sample spacing.
3. zmp_at (segment, t of the worst diamond sample) in the nominal JSON; zmp oct/dia per MC trial.
   Kitchen nominal after 1+2: 123/95 mm (worst now "pinch the rim", the hand pressing the plate on the rack).

## Status

- [x] diagnosis, fixes, commits 0f539a9, 965f917
- [x] full runs: W44a tree 8/21, MC 186/400; W45a 8/21, MC 183/400 (kitchen 11 -> 8: tine coin-flip; dce3ee7 tree 7/21, MC 173)
- [x] docs: task_sim_w44a.json, task_sim_w29b.json, report re-run table, findings, task_sim.md regenerated
- [x] rnd.check --since fd2c0f7: exit 0, "no checks cover" the changed files (rnd/tasks_sim/*, task-sim docs, filmstrips); the full task-sim run above is the verification. Done.
