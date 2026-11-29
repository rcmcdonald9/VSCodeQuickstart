# W25c progress: pole-tool adapter, an honest evaluation

Base commit: cf8d33d (branch worktree-agent-aaab39a3231777c06)

Owner's idea (2026-11-29): a snap-on adapter that a person clips onto any household pole (mop, broom, stick vacuum,
duster) so the gripper docks into it with form closure. Owner's scope change, the same day: *"That could be a good idea
or a bad idea, don't automatically run with it."* So this is an **evaluation at concept depth** that ends in a go /
no-go / defer recommendation. No detailed CAD, no exporter, no fasteners.

Files (mine only): rnd/tool_sim/ (concept.py, sim.py, report.py, verdict.py; imports rnd/hand_sim read-only),
rnd/out/tool_sim/log.jsonl (raw MC log), docs/rnd/pole_adapter.md + .json + img/pole_adapter_hold.png.
rnd/parts/pole_adapter.py is **not** created (concept depth; only if the owner says go).

## Status: DONE (report delivered; recommendation = defer)

## Done
- Pole survey (web, cited) → concept.SURVEY: broom/mop standard 23.8–25.4 mm, Swiffer ≈ 16, telescopic 22–38, Dyson
  wand 35, vacuum wands sometimes oval. Size set: one 90° V-saddle + TPU liner + hook-and-loop strap, Ø16–40.
- Interface spec (concept.SPEC, top of pole_adapter.md): flats W 64, ridge matching the root groove, ears flanking the
  fixed finger only (24–30 mm slot, flare to ± 30), housing z-stop, AprilTag, release, park; latch option.
- Quasi-static loads: pushes easy; the pull stroke needs a hand couple (lower hand across 34 / 71 / 28 N for vacuum /
  mop / broom) > friction 33 N; twist on side strokes 0.75–1.4 N·m > friction 0.26–0.53 N·m. Clip, ear, ridge checks OK
  at 2×, clip twist marginal on thin poles. ≈ $1.59 / adapter.
- MC, 50 noisy trials per cell (4 tool cases × friction / adapter / weld × side / under, docking 5 cases, hand_sim
  vacuum reference re-run 28 %). Key results: weld holds all (wrist pitch p90 ≤ 2.8 N·m); plain grip 'under' holds the
  vacuum (100 % secure, pitch 0.5) and the side-to-side mop; the in-line mop and the broom need the adapter (0 → 84–100 %
  secure), which holds with 6–9° play (jaw-limited). Docking: 32–36 % with ± 8° yaw; 86–94 % with tag-level orientation.
- Verdict: defer; robot vacuum for the floor; posture 'under' as a $0 rule; bench steps ($0–3) listed.
- `python -m rnd.check --since cf8d33d`: no checks map to these files; pyflakes clean; generators re-run clean.

## Next (for whoever picks it up)
- Owner decision: keep any pole task? If yes: bench steps 1–3 in pole_adapter.md §8, then rnd/parts/pole_adapter.py.
- Hand to the gripper engineer: the two interface asks (steeper root-groove flanks without a pad; hook lip reachable).
- Hand to the planner track: 'under' pole posture, push-only strokes, roll-torque rule for pole tools.

## Resume
```
cd <worktree>; git log --oneline cf8d33d..HEAD
python -m rnd.tool_sim.concept          # load calc (also part of the report)
python -m rnd.tool_sim.sim --n 50       # resumes from rnd/out/tool_sim/log.jsonl (skips finished jobs; all done now)
python -m rnd.tool_sim.report           # docs/rnd/pole_adapter.md + .json + img/pole_adapter_hold.png
```
