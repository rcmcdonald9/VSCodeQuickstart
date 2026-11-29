# W25a task-sim fixes, step 12(a): progress (resume file)

Brief: RND_PLAN §4 item 12(a): $0 planner rules + supervisor load-box modes (vacuum 0.65 m out, basket 0.85 m high;
tip re-check), then re-simulate all 8 tasks (50-trial MC on each passing one + no-hook / lift +0.10 m study variants).
Extra (coordinator): merge main (W24b base 3.09 kg), SW-T8 band, tests, rnd.tip 23/23.
Base commit: c712f6e (branch worktree-agent-a4e0c03da40e4150a); main merged at 72679e4. No CAD, no BOM, no parts ($0).

## Done
- sw/safety.py 6b. LOAD_MODES: "floor_tool" (x ≤ 0.65, ≤ 2.5 kg) and "basket" (z ≤ 0.85, ≤ 10 kg), declared with
  set_payload(kg, mode=...), expire on the next set_payload without it, refused over max_kg; people boxes unchanged.
  sw/test_s1.py test_load_modes (12b).
- SW-T8 (coordinator): CASTER_LOCKED_V_BY ((2.5, 0.20), (10.0, 0.15)) on the 3.09 kg base. The band edge is 2.5 kg, not 2:
  tip.py printed 2.5 with :.0f as "2" (fixed to :g). rnd.tip: snag 23/23, "= SW-T8". sw tests updated (test_locked_cap,
  test_base_stop); test_s1 16/16, test_s2 passes.
- tip re-check rnd/tasks_sim/tipcheck.py → docs/rnd/task_sim_tip.json (3.09 kg base): floor_tool 16/16 ≥ 30 mm (worst 46),
  basket 8/8 (worst 37), e-stop a30 ≥ 0.45 > 0.3 ramp, snag passes at the caps, SW-T6 floor tool 3.4 m ≤ 3.5.
- planner rules (see task_sim_head.md): 1 rad/s transfers; denser path checks; held object vs arm + furniture (W23b's 18–25°
  wrist-pitch "lag" was a hidden collision); tracking > TRACK_FAULT fails a run; re-localize after drives; base re-position
  on a failed reach; basket square-up / bed edge / soft landing (push-in rejected); shelf base pull-out + standoff; plate top-down into the rack;
  vacuum shared-lift plan + wrist camera + stroke overshoot; floor_tool mode.
- W23b results kept as docs/rnd/task_sim_w23b.json (before); report.py merges only task_sim_batch_*.json.

## Results (docs/rnd/task_sim.md, all on the merged tree)
- as designed: basket ✗ (geometry), fetch ✓ 17/50, floor ✓ 30/50, kitchen ✗ (hook foot), shelf ✓ 16/50, vacuum ✓ 32/50,
  towel ✗, T-shirt ✗ → 4/8 (W23b 2/8). No hook: fetch 32, floor 34, kitchen 7, shelf 18, vacuum 39 /50.
  Lift +0.10: basket 8, fetch 19, floor 30, shelf 31, vacuum 32 /50; kitchen ✗ (reach the rim).
- vacuum W25c rules: 'under' not reachable (wand hand 90 mm / 39° short); push-only 20/50 (vs 32/50), grip losses 7 vs 8.
- basket push-in rejected (≈ 300 N reaction: tip hazard); set-down box x ≤ 0.50 base-stopped is the next $0 candidate.

## Checks (end)
- `python -m rnd.check --since c712f6e` (176 files: this track + the merged main): 11/13 pass (sw.test_s1, sw.test_s2,
  rnd.basket, rnd.test_params, run_all --quick, the CAD checks). ❌ rnd.pinch (5 joint-nip gaps: the open R17 item, CAD on
  main, not this track) and ❌ rnd.parts.harness_cad (W24c harness gate, main). Regenerated reports of other tracks reverted.

## Next (lead)
- log + scorecard row (task_sim.md); 12(b) hook foot off the fingertip; 12(c) lift +0.10 m decision; set-down box
  x ≤ 0.50 with the base stopped (tip numbers in task_sim_tip.json) if the lift is adopted.

## Resume
```
python -m rnd.tasks_sim.tipcheck                                             # tip re-check of the load modes
python -m rnd.tasks_sim --only basket,fetch,floor,kitchen,shelf,vacuum --jobs 3   # rigid tasks + MC (≈ 1 h)
python -m rnd.tasks_sim --only towel,tshirt --json task_sim_batch_cloth.json      # cloth (parallel)
python -m rnd.tasks_sim.report                                               # docs/rnd/task_sim.md
python -m sw.test_s1 && python -m sw.test_s2 && python -m rnd.tip
python -m rnd.check --since c712f6e
```
