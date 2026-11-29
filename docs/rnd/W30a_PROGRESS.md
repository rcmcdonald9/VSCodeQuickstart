# W30a progress (base: the deck's load path from the mast coupling to the pods, with the budgeted A11 chassis plate)

Base commit: 2f54fed (this worktree's branch)

Brief: the joined deck fails W25d's mast case (29 MPa vs 12, ≈ 8.6 mm sag: the front coupling bolts push the deck down
≈ 100 mm from the nearest pod). Use the $40 A11 3 mm 6061 laser-cut chassis ring already in the BOM (not in the CAD since
W24b) before anything new; fold it into existing bolts (D33); base ≤ 10 kg; re-run the joined-deck FEA (mast, snag, bump),
tool access, integration / spacing / assembly_check / swept, harness_cad, guide checker steps 1–4, tip + threshold.

## Done
- (starting) read fea_deck.md / .py, W25d_PROGRESS, base_fasteners.md, base.py, bom A11 line, RND_PLAN §1 + D33.

- Concept (cheapest adequate first): (b) a flat bar laid flat is far too weak (≈ 30 N·m at the pod on a 30 × 3 bar ≈ 700 MPa);
  printed ribs under the deck have no depth (ring trunk z 140, routes z 124–138) and PETG at 12 MPa needs ≈ 25 mm ribs; so (a):
  the A11 3 mm 6061 plate **in a 3 mm pocket on the deck's underside** (z 149–152; the deck prints top face down, so no
  support), clamped by the bolts already there (12 pod, 6 hanger, 4 coupling now tapped M5 in the plate: −4 bosses, −4
  inserts), every stack height unchanged. Laid on the pods in step 3, the bench-joined deck lowered over it.
- base.py: CHASSIS spec, chassis_keepout / chassis_outline / chassis_holes / chassis_plate / chassis_mass, deck pocket,
  coupling M5 × 50 tapped (no bosses / inserts), module() + masses() + DECK_OFF carry the plate.
- fea_deck.py: plate as its own gmsh volume (fragment, conformal + bonded), per-element Lamé; caster guides as posts
  (block z 78–148 + tube to the belly ring, foot held in x, y); composite strip calibration 0.96 (6 mm PETG 1.00).
- Iteration v0 (generous plate 0.44 kg), mast: PETG vm99 9.76 MPa (1.2×), plate 80 MPa (2.0× on 160), sag 1.14 mm.

## Next
- Trim the plate (mass: base budget 9.85 of 10 kg, so ≈ 0.15 kg headroom): v2 band (0.23 kg), v1 spider (0.28 kg).
- Then all 5 cases on the chosen plate; checks; docs.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a1c4fc59f2e18579d
git log --oneline 2f54fed..HEAD
```
