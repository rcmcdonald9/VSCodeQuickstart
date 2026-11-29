# W29a progress: rack1 hook lip redesign for the basket carry (gripper CAD) — DONE

Base commit: 7a80e39 (branch worktree-agent-aedc53245bf8086b0). Brief: RND_PLAN §4 item 12 (W28b basket findings R2),
docs/rnd/task_sim.md "Basket, any carry" row. Files: rnd/parts/gripper_rack.py, rnd/params.py (GRIPPERS dm only),
docs/rnd/gripper_rack.md/json. tasks_sim / hand_sim were run read-only with a runtime patch from the scratchpad
(results not written to the repo). hand.py needed no change (it dispatches to gripper_rack and takes its masses).

## Done
- Lip CAD (gripper_rack.HOOK / hook() / hook_geom()): a 13.5 mm clear seat past the 4 mm hook plate (the 12 mm bar
  fits whole, 1.5 mm spare) + a 2.5 × 2 mm up-stand at its end: 20 mm proud of the finger back (x 40 → 60; W25b 9).
  Seat z −159 (3 mm under the grasp point); underside −166 at the plate (2 mm over the tips, as W25b) rising to −162
  at the end (lip end clears a flat surface to a 12° lean, W25b 6.7°); Ø3 pin at x 46.5. Mass: plate top −124 + two
  windows between the M3s → hook 5.7 g (5.6), gripper 158.9 g (158.8): rack1 dm stays 0.051; rack2 dm 0.066 → 0.067.
- Hand calcs at 100 N: lip root SF 10.8, through the pin bore 11.7, up-stand (20 N) 52, finger root 9.1, plate at the
  hub edge 3.5 (was 3.8; the tightest, ≥ 3), screws in tension 56, in shear 32.
- lip_capture() (MuJoCo, 67 N per hand, 13.4 N side load, μ 0.15 / 0.3, box and round Ø12 bar, ±x, along, 5° tilt):
  new lip 16/16 captured (μ 0.15 along the bar: slides, stays seated); W25b lip 8/16.
- camera_seat(): 3/4 lip points in the wrist camera's view (the seat next to the plate is hidden by the plate itself).
- Full gripper_rack run: sweep clean (root 0.42), pinch 0 fails, every fastener reachable, prints ≤ 256 (hook
  42 × 22 × 20), camera 5/5 jaw points; rack1 205 mm long (194).
- R2 (rnd.spring.score) 1.505× (1.5046 with the exact +0.1 g); rnd.tip 16/16 worst 37 mm; rnd.basket passes.
- tasks_sim (scratchpad, lipsim.py): seat z −154 … −164 gives the same raise clearance (upper arm vs the basket's
  near face, side-on), so lip height neither helps nor hurts the elbows. Final lip: as designed / (a) / lift / lift+(a)
  still fail at the raise with W28b's clearances; (b) floor by the bed MC 30/50 → 32/50 (grasp 12 → 10; the other 10
  are one hand stopping ≈ 40 mm high and 6° tilted, same seeds with the old lip: reach, not the lip); kitchen 14/50,
  floor 31/50 (unchanged). Planner offsets used: approach / release `inward` +0.011 m (needed for the longer lip).
- hand_sim cad_rack1 n 50 / cloth 10 with the lip patched (hsim.py): 11/14 ≥ 80 %, every rate identical.
- D9 tactile pad count: answered in the report (RND_LOG loop 15 table: 4 pads = 2 per gripper; CAD draws 1).
- rnd.check --since 7a80e39: 8/9 ✅; harness_cad ❌ on L-TOF / R-TOF through grip_rod_0 (−1.13 mm): the ToF lead
  groove (x 36–38, z −118.5 … −116.5) crosses rod 0's end (rod_x1 = 38) — geometry unchanged since before the last
  harness_cad commit (not from the lip); fix = rods end at x F + 4 or the groove at x 40–42. Reported, not changed.
- Generated files the checks / an auto-snapshot committed (SCORECARD, assembly.md, harness_cad.json, basket.md,
  hand_sim/xml) restored to 7a80e39: not this track's files.

## W29b follow-ups (coordinator, after W29a merged; main head merged: 133a8e0) — DONE
1. ToF groove vs rod 0 (commit WIP ToF + f0c9ad4): the groove moved to x 39.6 … 42 under the end block (off rod 0's end at
   x 38; the rods keep their 8 mm seat, so stroke and carriage support are untouched); the hook plate top −124 → −118.6
   closes it from below (+0.4 g: gripper 159.3 g, dm still 0.051, R2 1.505× (1.5045 exact)); harness_cad L/R-TOF
   waypoints at F + 10.8. harness_cad (fresh CAD export): **0 routes through solids** (was 2 on main + the 2 TOF),
   0 under bend radius; sweep 1 hard = l.pitch L-GRP vs the base rim (−3.45 mm, pre-existing, base owner).
2. tasks_sim (a617423, 8731931): robot.R1 hook constants + lip2 / up-stand boxes, check_r1 covers the hook
   (consistent); tasks.Basket.lip_extra() = +0.011 m on the approach / release offsets. Full run + report: basket (b)
   30 → 32/50, (c) tilt-in now passes the capture check and fails at the raise; d20 / a / lift / lift+a unchanged;
   fetch 45 → 46, can 45 → 47, vacuum 10 → 12, push+pull 14 → 13, kitchen 14, floor 31, shelf 20 unchanged. Prose
   updated (head, findings R2b, rows).
3. hand_sim (e7a4d91): cad_rack1 hook boxes; n 50 / cloth 10: 11/14 ≥ 80 %, every rate unchanged; merged into
   docs/rnd/hand_sim_cad.json (cad_rack2 kept, its hand_sim lip still W25b's); gripper_rack.md regenerated.
4. `python -m rnd.check --since 133a8e0`: 5/6 ✅ (assembly_seq, spacing, integration, assembly_check, swept);
   harness_cad ❌ only on its exit code for the one pre-existing sweep row (l.pitch L-GRP vs the base rim −3.45 mm,
   on main before W29; base owner): static 0 through solids, 0 under bend radius.

## Next (other tracks)
- base owner: harness_cad l.pitch L-GRP vs the rim (−3.45 mm, pre-existing).

## Resume
    git log --oneline 7a80e39..HEAD
    python -m rnd.parts.gripper_rack            # --report rewrites the md only
    python -c "from rnd.parts import gripper_rack as G; print(G.lip_capture())"
    python -c "from rnd import spring; print(spring.score())"
    PIP_GRIPPER=rack1 python -m rnd.tip; python -m rnd.basket   # then restore their docs if unchanged in substance
    python -m rnd.check --since 7a80e39
