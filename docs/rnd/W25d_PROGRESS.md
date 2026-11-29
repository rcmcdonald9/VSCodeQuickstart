# W25d progress (base: joined-deck FEA, then fewer fasteners; RND_PLAN §4 item 15 + owner D33)

Base commit: e62b877 (branch worktree-agent-ae0359a418f5ca169)

Brief: joined-deck FEA (mast moment + 1 m/s² stop, 15 mm threshold bump, caster snag), then trims. **Owner D33
(2026-11-29, mid-task): a 10 kg base is OK; the goal is now as few fasteners as possible** (237 screws + 181 inserts /
nuts), every margin kept (≥ 2 printed / inserts, ≥ 1.5 steel), base ≤ 10 kg. Report before / after per joint and the
BUILD_v4 hands-on time change.

## Done
- Read RND_PLAN §1 / item 15, base_fasteners.md, W24b_PROGRESS, base.py, budget.md, rnd/fea.py.
- Mass audit (scratch): params Base.struct_mass 3.09 = base.masses() − skirt − coupling + the W24b deltas; the base
  covers (belly + liners, 0.71 kg before W24b) were never in the budget (W24b added only their +0.21 delta), and the
  caster guides (Ø68 printed block + tube, ≈ 1.3 kg solid), rim, torque hangers, ballast cradles and lids are in no budget
  line. See the report for the honest figure.

## Next
1. rnd/fea_deck.py: the 4 quarters (1 mm FEA seam gap) joined only at the bolts (seam lugs, coupling, caster guides), 3 cases.
2. Fastener cuts in base.py / covers.py / assembly_seq.py, margins recomputed in fastener_loads().
3. Checks (assembly_seq, integration, spacing, swept, assembly_check, guide steps 1–4, tip / threshold with a scratch
   params override), `python -m rnd.check --since e62b877`.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-ae0359a418f5ca169
git log --oneline e62b877..HEAD
cat docs/rnd/W25d_PROGRESS.md
```
