# W25d progress (base: joined-deck FEA, then fewer fasteners; RND_PLAN §4 item 15 + owner D33)

Base commit: e62b877 (branch worktree-agent-ae0359a418f5ca169)

Brief: joined-deck FEA (mast moment + 1 m/s² stop, 15 mm threshold bump, caster snag), then trims. **Owner D33
(2026-11-29, mid-task): a 10 kg base is OK; the goal is now as few fasteners as possible** (237 screws + 181 inserts /
nuts), every margin kept (≥ 2 printed / inserts, ≥ 1.5 steel), base ≤ 10 kg. Report before / after per joint and the
BUILD_v4 hands-on time change.

## Done
- Mass audit (scratch, `scratchpad/w25d`, `slice_base.py`: PrusaSlicer, the print plan's 4 walls / 25 %, no supports):
  the printed base parts slice to **3.76 kg** (base commit), but the budget carries only ≈ 2.50 kg of printed parts
  (struct 3.09 − fasteners 0.84 − bearings 0.16 − cam 0.05, + shell 0.33, + coupling half 0.125). Not in any budget line:
  the belly + liners (0.71 kg before W24b: struct_mass 2.0 predates the D23 covers; W24b added only their +0.21 delta),
  the 4 caster guides (0.58 kg sliced), rim (0.11), torque hangers (0.09), ballast cradles + lids (0.14). Honest base
  at the base commit ≈ 8.79 + 1.27 ≈ **10.1 kg** (D33 ceiling 10 kg).
- Seam lugs checked (suspected align bug): fine (base.MIN is centred in x, y).
- 4bf91e4: fasteners 237 → 155 screws, 181 → 117 inserts / nuts, 4 standoffs → 0 (base.py, covers.base_frame /
  battery tray; margins in base.fastener_loads(), all ≥ 2.07 on printed / inserts):
  wheel 6 → 3 per wheel (0.4 N·m), ties 4 → 2, hub → output 4 → 2, pod → deck 4 → 3 (inner pair + 1 outer; w0's outer
  one sits under the lidar: fitted before it), pod → belly 4 → 2, liners 2 → 0 (captured), caster foot 4 → 2 (x 0,
  y ±8), skirt top 8 → 0 (the 16 rim screws, M3 × 20, now clamp rim + deck + 4 top tabs per quarter), skirt bottom 8 → 0
  (Ø5 × 3 printed pegs into the belly), electronics 8 + 4 standoffs → 2 (printed belly posts), power board 4 → 2,
  battery tray 4 → 2. Fastener mass 0.84 → 0.56 kg.
- rnd/fea_deck.py (new): joined deck = 4 quarters with the seam opened to 1 mm, bolted joints as bonded plugs
  (seam lugs, coupling, caster guides), pods fixed at their bolt patches; one LU per support set (P1).
- assembly_seq.py: W25d before / after table in write_base_report, guide-change notes updated.

- ff44d2f: `python -m rnd.assembly_seq`: base tool access **155/155**; docs/rnd/base_fasteners.md (before / after table).
- Guide checker (`python -m rnd.video.web_export_cad`, then `web_assembly_check.py --only 1..4 --jobs 2`): steps 1–4
  **0 interferences, 0 findings** (no failures, so no listed findings matched).
- Re-sliced (W25d CAD): printed base parts still 3.76 kg (the cuts are steel). Honest struct_mass ≈ 4.02 kg (sliced
  printed parts except skirt and coupling 3.25 + fasteners 0.56 + bearings 0.16 + cam 0.05), **4.08** with the skirt
  (0.376 sliced vs shell_mass 0.33) and coupling (0.137 vs 0.125) under-reads folded in → honest base ≈ **9.78 kg**
  (≤ 10 ✅, D33). W24b-convention value (struct 2.0 + deltas): 3.09 − 0.248 + 0.003 = **2.85** → 8.55 kg.
- FEA solver: P1 tets are useless for the 6 mm plate (cantilever-strip calibration: 0.36× / wrong sign at h 5–6), P2 at
  h 12 reads 1.00×; ≈ 0.5 M dof is too big for a direct LU here, so PCG + one-level additive Schwarz (125 mm boxes).
- Tip (scratch copy, struct 2.85, conservative for tip) and threshold (struct 4.08, conservative for the climb):
  running in scratchpad/w25d/tipA, tipB.

- Tip (scratch copy tipA, struct 2.85): **A10 16/16, worst 36 mm** (37 at 3.09). Threshold (tipB, struct 4.08): ok15 ✅,
  ok20 ✅, planner-rule peak 15 mm 5.4 N·m (2.0×); the committed threshold.md predates the 0.12 m/s rule.
- FEA P2 h 12 (494 k dof) was OOM-killed twice (the box is shared: ≈ 7 GB for this session): Schwarz blocks 125 → 60 mm,
  one support set's factors at a time, cases ordered by support set.
- Coordinator scope add (W24c harness features, cut with the fastener pass): deck holes (lift Ø12, e-stop Ø10, lidar Ø10
  at x 147.5: W24c's Ø8 at 145.9 grazed), hanger tie tabs (r 56 … 73, z 145 … 149, 2 slots), coupling plug pocket
  (x −30 … −10, |y| ≤ 22) + 14-pin pogo note, lidar lead notch, skirt0 + ring Ø5 lead hole, 4 belly cliff windows; and
  the merge's two W24b × W24c clashes: r 45 seam lugs in the ring trunk (pair removed: seam 6 → 4, 2.1×) and the lidar
  lead through the w0 pod bridge (Ø10 hole + 4 mm groove, all 4 pods); lidar rear ear 180° → 160°. New hand-calc row:
  coupling socket front wall with the pocket 3.1×. harness_cad needs the web export first (it reads rnd/out/web).
- Count now **153 screws / 115 inserts + nuts** (fastener mass 0.55 kg).

## Next
1. FEA results → docs/rnd/fea_deck.md; decide the caster-guide count from them.
2. `python -m rnd.assembly_seq` (base tool access + docs/rnd/base_fasteners.md), then integration, spacing, swept,
   assembly_check (printability), guide checker steps 1–4, tip / threshold with a scratch params override.
3. Re-slice the changed parts for the honest mass; struct_mass for the lead.
4. `python -m rnd.check --since e62b877`; report.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-ae0359a418f5ca169
git log --oneline e62b877..HEAD
python -m rnd.fea_deck --h 12 --order 2         # joined-deck FEA → docs/rnd/fea_deck.md (P2, ≈ 0.5 M dof, PCG; ≈ 1 h on a loaded box)
python -m rnd.assembly_seq                      # base tool access + docs/rnd/base_fasteners.md
python -m rnd.video.web_export_cad && for s in 1 2 3 4; do python rnd/video/web_assembly_check.py --only $s; done
python -m rnd.check --since e62b877
```
