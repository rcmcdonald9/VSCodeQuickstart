# W25c progress: pole-tool adapter, an honest evaluation

Base commit: cf8d33d (branch worktree-agent-aaab39a3231777c06)

Owner's idea (2026-11-29): a snap-on adapter that a person clips onto any household pole (mop, broom, stick vacuum,
duster) so the gripper docks into it with form closure. Owner's scope change, the same day: *"That could be a good idea
or a bad idea, don't automatically run with it."* So this is an **evaluation at concept depth** that ends in a go /
no-go / defer recommendation. No detailed CAD, no exporter, no fasteners.

Files (mine only): rnd/tool_sim/ (concept.py, sim.py, report.py; imports rnd/hand_sim read-only),
docs/rnd/pole_adapter.md + .json + img/pole_adapter_hold.png. rnd/parts/pole_adapter.py is **not** created (concept
depth; only if the owner says go).

## Done
- Read hand_study.md (§4 vacuum, §5), task_sim.md (vacuum), RND_PLAN §1, rnd/hand_sim.
- Pole survey (web, cited) → concept.SURVEY: broom/mop standard 23.8–25.4 mm, Swiffer ≈ 16, telescopic 22–38, Dyson
  wand 35, vacuum wands sometimes oval. Size set: one 90° V-saddle + TPU liner + hook-and-loop strap, Ø16–40.
- Quasi-static load calc (concept.two_hand): push along the pole is easy (≤ 30 N axial, ≈ 0 across); the **pull stroke
  needs a hand couple** (lower hand across 34 N vacuum / 71 N mop / 28 N broom) > friction (33 N), and 3.8–9.6 N·m on
  wrist pitch in the side posture. Twist on side strokes 0.75–1.4 N·m > friction 0.26–0.53.
- Sim (rnd/tool_sim/sim.py): hold trials friction / adapter geometry / weld × side / under postures × vacuum, mop
  (in-line, lateral), broom; docking with a static parked pole. Moments from efc rows (contacts + weld), J^T f.
- Docking findings while building it: ±4° tilt moves the fingertips ±13 mm (needs a ±30 mm flare); ears must cover
  the fixed finger's 10 mm stand-off; ears on the fixed-finger side only (the moving finger arrives ±9 mm off at ±8°
  yaw); yaw > ≈ 3° jams the fixed finger in the slot → orientation must come from the AprilTag + a compliant arm while
  closing. 20 noisy trials: brief noise 7/20 seated; tag-level orientation 18/20 (24 mm slot), 20/20 (30 mm slot).
- Nominal hold: weld holds every tool with wrist pitch p90 ≤ 2.9 N·m; friction fails all; adapter holds vacuum and
  broom, not the mop (the jaw is pushed open by the pull couple).

## Next
1. Full MC running: `python -m rnd.tool_sim.sim --n 50` (resumable log rnd/out/tool_sim/log.jsonl; ≈ 1.5–2 h on the
   shared machine).
2. `python -m rnd.tool_sim.report` → docs/rnd/pole_adapter.md; write the verdict (go / no-go / defer) + alternatives.
3. `python -m rnd.check --since cf8d33d`, commit, report.

## Resume
```
cd <worktree>; git log --oneline cf8d33d..HEAD
python -m rnd.tool_sim.concept          # load calc (also part of the report)
python -m rnd.tool_sim.sim --n 50       # resumes from rnd/out/tool_sim/log.jsonl (skips finished jobs)
python -m rnd.tool_sim.report           # docs/rnd/pole_adapter.md + .json + img/pole_adapter_hold.png
```
