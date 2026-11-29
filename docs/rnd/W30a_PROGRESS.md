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

- v6 snag: the belly rings take 499 N, the deck 0.6 MPa (snag solved by W25d's rings). v6 bump (W25d's force-controlled
  formulation, 3 pods fixed): w0 PETG 70 MPa, dmax 50 mm (W25d 146); w90 PETG 46, plate 310 MPa. v7 (+ w0 arm 0.27 kg):
  mast sag 1.38 mm, but bump w0 still PETG 51 / plate 284 MPa: the pod's 46.6 N·m goes into the deck alone (the
  belly / skirt box is not in the model). Inertia relief (the upper's g + 4.5 m/s² on the coupling) changes < 2 %.
  So the w0 arm buys mast sag only, at +70 g (over 10 kg): not taken.
- **Chosen: v8** (= base.CHASSIS: hub x −112…0 |y| ≤ 60 + band x −60…10 |y| ≤ 146, mast-foot window, rear corners
  trimmed, corners r 4): 0.185 kg. Final FEA (docs/rnd/fea_deck.md): mast PETG 10.5 MPa, plate 133 MPa, sag 2.03 mm;
  snag 135 / 45: deck < 1 MPa, rings 499 / 502 N; bump: see fea_deck.md.
- Mass (sliced deck, v6 outline): plate +0.185, deck −0.027, 4 M5 inserts −0.005, M5 × 60 → × 50 −0.005 ⇒ ≈ +0.148 kg:
  base 9.847 → ≈ 9.995 kg (≤ 10).

- Final FEA committed: docs/rnd/fea_deck.md (deck-only, W25d supports): mast PETG 10.5 (1.1×), plate 134 (1.2×), sag
  2.03 mm (1.95 calibrated); snag deck < 1 MPa (rings 499 / 502 N); bump w0 / w90 PETG 70 / 47, plate 137 / 313 (fails,
  unphysical: pods hold the deck down). docs/rnd/fea_deck_posts.md (`--posts`: pods as posts on the belly): bump w90
  PETG 10.8 ✅ plate 109 ✅; **bump w0 PETG 14.7 MPa (0.82×) ❌**, plate 106 ✅; mast 11.6 / 128 / 2.8 mm (posts compress).
- Mass (sliced, v8): plate +0.1846, deck −0.0253 (638.6 → 613.3 g), fasteners −0.011 (0.551 → 0.540) ⇒ +0.149 kg:
  Base.struct_mass 4.07 → ≈ 4.22, base 9.847 → ≈ 9.996 kg. Fasteners 153 screws (=), 115 → 111 inserts / nuts, $20.94 → $20.46.

- The plate is the part `deck_plate` (base.module; it is part of the deck, so spacing's deck mates and DECK_OFF apply:
  as `chassis_plate` spacing read 11 hard 0.0 mm contacts).
- `python -m rnd.check --since 2f54fed`: assembly_seq ✅ (base tool access 153/153), spacing ✅ (0 hard; 10 under target,
  none base), integration ✅, assembly_check ✅ (98/98 printable, 0 clashes at 3 lifts), swept ✅ (0 / 0); harness_cad ❌ on
  2 static fails L-TOF / R-TOF through hand_grip_rod_0 (W25b gripper, not base): **0 base routes through solids**.
- Tip (scratch override struct 4.22): A10 16/16, worst 42 mm (37 at 4.07). Threshold: ok15 ✅ ok20 ✅, 15 mm peak
  5.4 N·m (2.0×). Their docs restored (params is the lead's).

## Next
- Running: web_export_cad + web_assembly_check --only 1,2,3,4 --jobs 2 (scratch w30a/guide.log).

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a1c4fc59f2e18579d
git log --oneline 2f54fed..HEAD
```
