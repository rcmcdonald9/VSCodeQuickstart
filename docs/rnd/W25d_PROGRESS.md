# W25d progress (base: joined-deck FEA, then fewer fasteners; RND_PLAN §4 item 15 + owner D33)

Base commit: e62b877 (branch worktree-agent-ae0359a418f5ca169)

Brief: joined-deck FEA (mast moment + 1 m/s² stop, 15 mm threshold bump, caster snag), then trims. **Owner D33
(2026-11-29, mid-task): a 10 kg base is OK; the goal is now as few fasteners as possible**, every margin kept
(≥ 2 printed / inserts, ≥ 1.5 steel), base ≤ 10 kg. Scope adds from the coordinator: the W24c base harness features,
the two W24b × W24c harness clashes, and two guide-v4 (W26b) base items (electronics tray, B-BLT pre-wire step).

## Done
- **Fasteners: 237 → 153 screws, 181 → 115 inserts / nuts, 4 brass standoffs → 0** (base.py, covers.base_frame /
  battery_tray, assembly_seq.py; table in docs/rnd/base_fasteners.md). Every margin ≥ its target (lowest 2.07 pod → deck,
  2.08 seams, 2.09 caster foot, 2.10 ties, 2.12 wheel; hand calcs in base.fastener_loads()). Tool access 153/153.
  Wheel 6 → 3 bolts (0.4 N·m), ties 4 → 2, hub 4 → 2, pod → deck 4 → 3 (w0's outer bolt sits under the lidar: fitted
  before it), pod → belly 4 → 2, liners 2 → 0 (captured), caster foot 4 → 2, rim screws (M3 × 20) now clamp rim + deck
  + 4 skirt top tabs per quarter (skirt top 8 → 0), skirt bottom 8 → 0 (Ø5 printed pegs), electronics 8 + 4 standoffs
  → 2 (printed belly posts), power board 4 → 2, battery tray 4 → 2, seam 6 → 4. Fastener mass 0.84 → 0.55 kg.
- **Joined-deck FEA** (rnd/fea_deck.py → docs/rnd/fea_deck.md; P2 tets h 20, bending calibration 1.00 on a 6 mm strip,
  P1 reads 0.46; PCG + two-level additive Schwarz, because no direct solve fits this shared box):
  bolts pass (seams ≈ 0.1 kN in the mast case vs the 0.57 kN hand calc); **the 6 mm flat deck plate fails the mast case
  (99.5th pct 29 MPa vs 12, ≈ 8.6 mm sag)**; the caster snag as W24b drew it overloads it too (→ belly rings below); the
  force-controlled bump is an upper bound (≈ 150 mm: the quartered deck has almost no twist stiffness).
- Belly locating rings round the 4 caster guides (covers.CASTER_RING, r 34.3 … 36.5 × 4): the guide becomes a post
  belly–deck (505 N into the belly ring, 4×; 65 N to the deck).
- W24c harness features: deck holes (lift Ø12, e-stop Ø10, lidar Ø10 at x 147.5), hanger tie tabs (r 56 … 73, z 145 …
  149), coupling plug pocket (x −30 … −10, |y| ≤ 22; front-wall row 3.1×), lidar lead notch, skirt0 + ring Ø5 lead
  hole, 4 belly cliff windows; the lidar's rear ear 180° → 160°. Merge clashes fixed: r 45 seam lugs × B-RING (pair
  removed), B-LDR × w0 pod bridge (Ø10 hole + 4 mm groove, all 4 pods). `python -m rnd.parts.harness_cad`: **0 routes
  through solids, no base crossing left** (86 → 78 declared features).
- Guide v4 items: base_electronics drawn as a tray (floor, 4 bosses, board stack clear of the 2 screws' drivers);
  B-BLT pre-wired at step 2 / 2 with the skirt (rnd/harness.py, one entry; harness_build.md + harness_guide.json
  regenerated).
- Guide checker (fresh `web_export_cad`, `--only 1 … 4`): **0 interferences, 0 findings** on the final geometry.
- Mass audit (PrusaSlicer, 4 walls / 25 %, no supports): printed base parts 3.76 kg; the budget carried ≈ 2.50 kg of
  them (the belly + liners, caster guides, rim, hangers, cradles + lids were in no line). Honest base ≈ **9.78 kg**
  after W25d (≤ 10 ✅); honest Base.struct_mass ≈ **4.08 kg** (W24b-convention value 2.85).
- Tip (scratch copy, struct 2.85): A10 16/16, worst 36 mm. Threshold (struct 4.08): ok15 ✅ ok20 ✅.
- `python -m rnd.check --since e62b877`: 7/8 ✅ (harness, harness_cad, assembly_seq 153/153, spacing 7 under target / 0 hard, integration 19/19 + 0 in-module clashes, assembly_check 99/99 printable + 0 clashes, swept 0 / 0); pinch ❌ on the same 5 tier-1 nips / 0 exposed as the base commit (arm / shoulder, R17 item), tier-2 rows moved ≤ 0.8 mm.

## Next
- Lead: params Base.struct_mass (4.08 honest, or 2.85 by the W24b convention), BUILD_v4 row 9, RND_LOG, the guide
  changes in base_fasteners.md, and the deck-plate item (a load path from the coupling to the pods) for the queue.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-ae0359a418f5ca169
git log --oneline e62b877..HEAD
python -m rnd.fea_deck --report                 # fea_deck.md from fea_deck.json (a full run: --h 20 --order 2, ≈ 1 h)
python -m rnd.assembly_seq                      # base tool access + docs/rnd/base_fasteners.md
python -m rnd.video.web_export_cad && python -m rnd.parts.harness_cad && python -m rnd.harness
for s in 1 2 3 4; do python rnd/video/web_assembly_check.py --only $s; done
python -m rnd.check --since e62b877
```
