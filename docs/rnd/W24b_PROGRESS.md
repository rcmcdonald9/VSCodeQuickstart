# W24b progress (base fasteners, RND_PLAN §4 item 10a + rule 7a)

Base commit: fc89c8e (branch worktree-agent-a1e492cde3802449f)

## Plan
1. Fastener design for every base joint (base.py data → CAD holes/bosses/inserts → assembly_seq.base_fasteners()).
2. Base findings: belly × pod lip, battery service path, liner × belly.
3. Hand calcs (docs/rnd/base_fasteners.md), tool access (assembly_seq), guide checker steps 1–4, all checks.

## Done
- rnd/parts/base.py: fastener geometry constants (CLR / INS / HEAD / CSK / NUT), wheel train redrawn (pod plates 4 mm
  inboard and standing on the belly, 12 mm bridge to r 128 with 4 × M5 inserts from below, plate-foot M3 inserts, liner
  bosses; new `wheel_hub()` bolted to the GIM output; shaft Ø20 bore + 10 mm flange with 4 × M4 tie holes and 6 × M5
  wheel inserts; wheel holes), torque hanger flange 12 mm to r 103 (2 × M5), deck (seam lugs on the front seams, coupling
  insert bosses, all deck-top holes / countersinks / inserts), rim csk, skirt tabs + clip bosses, caster guide (M4 holes,
  square-nut side slots, solenoid holes; tube stands on the belly), caster plate 36 × 48 + 4 foot screws, cradle flange
  (+ floor joined to its wall), coupling holes (6 × M5 × 60), lidar adapter ears, electronics on 8 mm standoffs.
  `fasteners()` (422 entries: screws + inserts + nuts), `fastener_mass()`, `fastener_loads()`, `fastener_bom()`.
- rnd/parts/covers.py base_frame(): 3 mm belly split on the wheel axes, no pod cut (pods stand on it), csk holes for
  every from-below screw, battery opening + frame ring + pads, new `battery_tray()` = belly_4 (service path), liners
  0.5 mm above the belly with 2 × M3 holes.
- rnd/assembly_seq.py: wheel-shaft journals follow base.POD_PLATES; `base_fasteners()` (web_export_cad format),
  `base_tool_access()`, `write_base_report()` → docs/rnd/base_fasteners.md/.json; main() adds the W24b section.
- rnd/spacing.py: MATE += the 4 hub × motor pairs and skirt × deck (bolted now) — the only edit outside the brief's list.
- Base clash scan (module + base_frame): 0 overlaps > 0.5 mm³.

## Next
- tool access results → fix blocked screws; exporter + guide checker --only 1..4; checks; report.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a1e492cde3802449f
git log --oneline fc89c8e..HEAD
python <scratchpad>/w24b/tool.py <scratchpad>/w24b/robot.pkl --report   # base tool access only (+ base_fasteners.md)
python -m rnd.video.web_export_cad && for s in 1 2 3 4; do python rnd/video/web_assembly_check.py --only $s --jobs 4; done
python -m rnd.assembly_seq; python -m rnd.check --since fc89c8e
```
