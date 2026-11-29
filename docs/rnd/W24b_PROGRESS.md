# W24b progress (base fasteners, RND_PLAN §4 item 10a + rule 7a)

Base commit: fc89c8e (branch worktree-agent-a1e492cde3802449f)

## Done
- rnd/parts/base.py: fastener geometry constants (CLR / INS / HEAD / CSK / NUT), wheel train redrawn (pod plates 4 mm
  inboard and standing on the belly, 12 mm bridge to r 128 with 4 × M5 inserts from below, plate-foot M3 inserts, liner
  bosses; new `wheel_hub()` bolted to the GIM output; shaft Ø20 bore + 10 mm flange with 4 × M4 tie holes and 6 × M5
  wheel inserts; wheel holes), torque hanger flange 12 mm to r 103 (2 × M5), deck (seam lugs on the front seams, coupling
  insert bosses, all deck-top holes / countersinks / inserts), rim csk, skirt tabs + clip bosses, caster guide (M4 holes,
  square-nut side slots, solenoid holes; tube stands on the belly), caster plate 36 × 48 + 4 foot screws, cradle flange
  (+ floor joined to its wall), coupling holes (6 × M5 × 60), lidar adapter ears, electronics on 8 mm standoffs.
  `fasteners()` (418 entries: 237 screws + 181 inserts / nuts), `fastener_mass()` 0.84 kg, `fastener_loads()`,
  `fastener_bom()` ≈ $33.
- rnd/parts/covers.py base_frame(): 3 mm belly split on the wheel axes, no pod cut (pods stand on it), csk holes for
  every from-below screw, battery opening + frame ring + pads, new `battery_tray()` = belly_4 (service path), liners
  0.5 mm above the belly with 2 × M3 holes.
- rnd/assembly_seq.py: wheel-shaft journals follow base.POD_PLATES; `base_fasteners()` (web_export_cad format),
  `base_tool_access()` (237/237), `write_base_report()` → docs/rnd/base_fasteners.md/.json; main() W24b section.
- rnd/spacing.py: MATE += the 4 hub × motor pairs and skirt × deck (bolted now) — outside the brief's file list.
- rnd/build_guide.py rows 4c / 9 → docs/BUILD_v4.md (+1 h hands-on, 25.3 h).
- Checks: base clash scan 0 overlaps; shank-in-hole scan clean after the length fixes; guide checker (re-exported CAD)
  steps 1–4: 0 interferences, 0 findings (were 5: 4 belly × pod, 1 liner × belly); tip 16/16 (worst 33 mm; the 36 → 33
  drift is from params already on the base commit, not W24b: tip reads no changed CAD), threshold ok15, stow 554 mm.
- Mass: base.masses() 2.51 → 3.39 kg, base covers 0.71 → 0.92 kg: ≈ +1.1 kg on the base (fasteners 0.84 vs the 0.12
  line); params Base.struct_mass left to the lead.

## Next
- `python -m rnd.check --since fc89c8e` (running) → report to the lead.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a1e492cde3802449f
git log --oneline fc89c8e..HEAD
python -m rnd.assembly_seq                     # base tool access + docs/rnd/base_fasteners.md
python -m rnd.video.web_export_cad && for s in 1 2 3 4; do python rnd/video/web_assembly_check.py --only $s --jobs 3; done
python -m rnd.check --since fc89c8e
```
