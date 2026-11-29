# W28a progress: BOM catch-up under the cost rule (BOM/cost engineer)

Base commit: a899638 (branch worktree-agent-a8ec9800a8997b163). Files: rnd/bom.py, docs/rnd/BOM_v4.md, docs/rnd/cost_down.md, docs/rnd/bom.json.

Landed total before: **$6,659.38** (bom.json at a899638; $6,926.18 with D20). Target $5,500. D29 ledger base $6,366.

## Done
- Read RND_PLAN §1 cost rule, D29–D34, RND_LOG 11-28/29 (W22b, W24a/b/c, W25b, D33/D34), harness.md BOM, base_fasteners.md,
  gripper_rack.md §5, safety_board_kicad.md, hardware/safety_board/fab/safety_board_bom.csv.
- Baseline `python -m rnd.bom` (47 s): total unchanged; cost_down.md's D29 row 9 now reads "not adopted" because
  tip.json's d29_caster_release.a10_ok is False after the W24b/W25a tip re-runs (the BOM still uses PIP_CASTER_RELEASE=cable).

- rnd/bom.py: W28a lines in items() (harness from harness.md's table, USB 3 FPC "bench USB 2 first", pogo kept, arm-cassette carrier;
  base fasteners from base_fasteners.json; W24a M3; rack1 gripper lines behind params.GRIPPER; board v5 line; D32 timer line renamed);
  connector / drag-chain / ribbon / torque-hanger / wheel-hub lines out; D34 assert; w28a_block (change table, CSV check 34/34,
  ledger, flags) at the top of BOM_v4.md; bom.json "w28a" + "ledger_since_d29".
- Regenerated: **$6,659 → $6,851 landed (+$192; +$167 of lines)**; with D20 $7,118; g9sa option $7,419. Ledger since D29 +$485.
  PIP_GRIPPER=pivot $6,830; PIP_BASE_TIMER=g9sa has exactly one U20 line.

- `python -m rnd.bom` ✅; `python -m rnd.check --since a899638` ✅ (1 check: rnd.bom, 47 s).

## Next (for the lead)
- Decide the 8 flags in BOM_v4.md's W28a block (chassis ring, Fasteners (other) lump, tactile count, USB 3 FPC, camera / CSI FFC
  overlap, PETG-CF, D29 row 9 status, deferrable W22a lines). RND_PLAN §4 item 7 still says $6,543 (lead's file).
- When W25d regenerates base_fasteners.json or rnd.harness regenerates harness.md, re-run `python -m rnd.bom`.

## Resume
```
cd <worktree>
python -m rnd.bom                     # ≈ 50 s; writes docs/rnd/BOM_v4.md, cost_down.md, bom.json
python -m rnd.check --since a899638
```
