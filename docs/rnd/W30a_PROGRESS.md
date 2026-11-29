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

- v2 (hub 120² + band x −60…10 to the w90/w270 pods + w180 arm, 0.231 kg), mast: PETG 10.8, plate 115 (max 188 at the
  w270 inner pod bolt), sag 1.86 mm. v6 (v2 − the w180 arm, + a 44 × 44 window under the mast foot, 0.200 kg): PETG 10.6,
  plate 129 (1.24× on 160), sag 1.96 mm: the w180 arm adds little. Stress maps (scratch r_v*.json): the load goes front
  coupling bolts → band → the w90/w270 inner pod bolts (x −34, y ±133).
- Sliced deck (4 walls / 25 %, top face down): W25d 638.6 g → 607.1 g with the v2 pocket (−31.5 g).
- FEA runs OOM-killed once (memcg shared): the CAD + gmsh now run in a spawned child (memory returned before the solve).
- base.CHASSIS = v6 (provisional); assembly_seq: W30a paragraph, guide changes (step 3 plate, step 5.1 M5 × 50), open item.

## Next
- v6 snag / bump cases (running: scratch w30a/r_v6b), then decide on a w0 tie (v7 = v6 + w0 arm, 0.27 kg) vs mass.
- Then all 5 cases on the chosen plate into docs/rnd/fea_deck.md; checks; docs.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a1c4fc59f2e18579d
git log --oneline 2f54fed..HEAD
```
