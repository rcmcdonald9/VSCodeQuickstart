# W28a progress: BOM catch-up under the cost rule (BOM/cost engineer)

Base commit: a899638 (branch worktree-agent-a8ec9800a8997b163). Files: rnd/bom.py, docs/rnd/BOM_v4.md, docs/rnd/cost_down.md, docs/rnd/bom.json.

Landed total before: **$6,659.38** (bom.json at a899638; $6,926.18 with D20). Target $5,500. D29 ledger base $6,366.

## Done
- Read RND_PLAN §1 cost rule, D29–D34, RND_LOG 11-28/29 (W22b, W24a/b/c, W25b, D33/D34), harness.md BOM, base_fasteners.md,
  gripper_rack.md §5, safety_board_kicad.md, hardware/safety_board/fab/safety_board_bom.csv.
- Baseline `python -m rnd.bom` (47 s): total unchanged; cost_down.md's D29 row 9 now reads "not adopted" because
  tip.json's d29_caster_release.a10_ok is False after the W24b/W25a tip re-runs (the BOM still uses PIP_CASTER_RELEASE=cable).

## Next
1. rnd/bom.py: harness line from docs/rnd/harness.md's table (no build123d import), pogo blocks kept, USB 3 FPC split out
   ("bench USB 2 first"), arm-cassette carrier/tape kept; base fasteners from docs/rnd/base_fasteners.json (written from
   rnd.parts.base.fastener_bom() by rnd.assembly_seq); W24a M3; rack1 gripper lines; board v5 line + CSV check; timer line renamed.
2. Remove the drag chain / connectors / ribbon lines, the torque-hanger and wheel-hub fastener lines.
3. W28a block in BOM_v4.md (change table, ledger, flags); regenerate; rnd.check --since a899638.

## Resume
```
cd <worktree>
python -m rnd.bom                     # ≈ 50 s; writes docs/rnd/BOM_v4.md, cost_down.md, bom.json
python -m rnd.check --since a899638
```
