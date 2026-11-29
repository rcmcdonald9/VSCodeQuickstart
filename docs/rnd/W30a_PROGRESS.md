# W30a progress (base: the deck's load path from the mast coupling to the pods, with the budgeted A11 chassis plate)

Base commit: 2f54fed (this worktree's branch)

Brief: the joined deck fails W25d's mast case (29 MPa vs 12, ≈ 8.6 mm sag: the front coupling bolts push the deck down
≈ 100 mm from the nearest pod). Use the $40 A11 3 mm 6061 laser-cut chassis ring already in the BOM (not in the CAD since
W24b) before anything new; fold it into existing bolts (D33); base ≤ 10 kg; re-run the joined-deck FEA (mast, snag, bump),
tool access, integration / spacing / assembly_check / swept, harness_cad, guide checker steps 1–4, tip + threshold.

## Done
- **Concept, cheapest adequate first.** (b) a 6061 flat bar laid flat pod-to-pod: ≈ 30 N·m at the pod on a 30 × 3 bar ≈ 700 MPa,
  far too weak; (c) printed ribs: no depth under the deck (ring trunk z 140, routes z 124–138) and PETG at 12 MPa would need
  ≈ 25 mm ribs; so (a): **the A11 3 mm 6061-T6 plate in a 3 mm pocket on the deck's underside** (z 149–152; the deck prints top
  face down, so the pocket is its last layers, no support), clamped by bolts already there, every stack height unchanged.
- **CAD (rnd/parts/base.py):** CHASSIS spec + chassis_keepout / chassis_outline / chassis_holes / chassis_plate / chassis_mass;
  part `deck_plate` (named deck_*: deck mates, DECK_OFF and the guide's `deck*` patterns apply); deck_quarter(q) pockets it;
  the coupling's 4 bolts tap M5 into the plate (M5 × 60 into inserts in under-deck bosses → M5 × 50, bosses + 4 inserts gone);
  fastener_loads coupling row notes the 3.1 kN tapped figure (CAP tap5, ESTIMATE); masses() carries the plate.
  Plate v8: hub x −112…0 |y| ≤ 60 (44 × 44 window under the mast foot, rear corners trimmed) + band x −60…10 |y| ≤ 146 to the
  w90 / w270 inner pod bolts, corners r 4: **0.185 kg**, clamped by 2 pod + 4 hanger + 4 coupling bolts. Overlap with every
  base part 0 (scratch clash check).
- **FEA (rnd/fea_deck.py):** plate as its own gmsh volume (fragment: conformal, bonded), per-element Lamé; caster guides as
  posts (block + tube, foot held by the belly ring); CAD + mesh in a spawned child (an OOM kill on the shared memcg);
  composite strip calibration 0.96 (6 mm PETG 1.00); `--posts` (pods as posts on the belly), `--spec`, `--only`, bump0i/90i
  (inertia relief). Iterations (mast): v0 0.44 kg 9.8 / 80 MPa / 1.14 mm; v2 0.23 kg 10.8 / 115 / 1.86; v6 0.20 kg 10.6 /
  129 / 1.96; v7 (+ w0 arm) 0.27 kg 10.2 / 118 / 1.38 (over 10 kg); v8 0.185 kg 10.5 / 134 / 2.03.
- **docs/rnd/fea_deck.md** (deck-only, W25d supports): mast PETG 10.5 MPa (1.1×), plate 134 MPa (1.2× on 160), sag 2.03 mm
  (1.95 calibrated) ✅; snag 135 / 45 deck 0.6 MPa, rings 499 / 502 N ✅; bump w0 / w90 PETG 70 / 47 ❌, plate 137 / 313 ❌
  (unphysical: the 3 other pods hold the deck down by 67 N; the 46.6 N·m pod moment all in the deck). Bolts ≥ 2.1×.
  **docs/rnd/fea_deck_posts.md** (pods as posts on the belly): bump w90 PETG 10.8 ✅ plate 109 ✅; **bump w0 PETG 14.7 MPa
  (0.82×) ❌** (hot spots: w0 inner pod bolts, 45° / 315° seam lugs; the w0 quarter is not on the plate), plate 106 ✅;
  mast 11.6 / 128 / 2.8 mm (the posts' own compression).
- **Mass** (sliced deck, 4 walls / 25 %, top face down: 638.6 → 613.3 g): plate +0.1846, deck −0.0253, fasteners −0.011
  (0.551 → 0.540) ⇒ **+0.149 kg**: Base.struct_mass 4.07 → ≈ 4.22, base 9.847 → **≈ 9.996 kg** (≤ 10, 4 g spare).
  Fasteners: 153 screws (=), 115 → 111 inserts / nuts, $20.94 → $20.46.
- **Checks:** `python -m rnd.check --since 2f54fed` (after the last CAD change): assembly_seq ✅ (base tool access 153/153),
  spacing ✅ (0 hard; 10 under target, none base), integration ✅, assembly_check ✅ (98/98 printable, 0 clashes at 3 lifts),
  swept ✅ (0 / 0); harness_cad ❌ on 2 static fails L-TOF / R-TOF through hand_grip_rod_0 (W25b gripper, not base):
  **0 base routes through solids**. Tip (scratch override struct 4.22): A10 16/16, worst 42 mm. Threshold: ok15 ✅ ok20 ✅,
  15 mm peak 5.4 N·m (2.0×). (tip / threshold docs restored: params is the lead's.)
- **Guide checker** (fresh web_export_cad; `web_assembly_check.py --only 1,2,3,4 --jobs 2`): **stops before any sweep, at
  the base commit too**: web_steps.json (guide v4) still names W24b fasteners W25d removed (base_electronics_standoff,
  base_liner(_ins), base_skirt_bot, base_skirt_top; step 1 never moves fx_base_electronics_ins_*); W30a adds base_coupling_ins.
  Run through a scratch wrapper that counts those 0 and skips their moves (w30a/guide_run.py): **no interference involving
  deck_plate**; steps 1.x–4.x 0 fail except 3.13 (16: the rim lowers through its 16 fx_base_rim_skirt* screws, which the stale
  file never moves: W25d's rim + skirt-top screw rename) and 1.6 (4: the wrapper's own stand-in move for the electronics inserts).
- assembly_seq.py: W30a paragraph + "now (W25d; W30a)" count column in base_fasteners.md, guide changes (step 3 plate on the
  pods, step 5.1 M5 × 50 tapped, web_steps_v4 edits incl. the pre-existing stale names), open item.

## Next (lead)
- params Base.struct_mass 4.07 → 4.22; bom.py A11 line reworded (same $40); drop the W28a chassis-ring flag.
- The bump w0 exceedance (posts model 14.7 MPa vs 12): owner / lead call between a w0 arm on the plate (+≈ 0.07 kg, base
  ≈ 10.07 kg, over D33) and a threshold bench test; the pod-foot → belly joint (2 × M3, ≈ 1.8× on the 385 N couple, statics
  estimate) wants a measured number or a printed locating rib between the pod plates (+≈ 5 g).
- Guide owner: web_steps_v4.py base steps (see base_fasteners.md "Build guide changes needed").

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a1c4fc59f2e18579d
git log --oneline 2f54fed..HEAD
python -m rnd.fea_deck --report && python -m rnd.fea_deck --report --out fea_deck_posts   # md from the json
python -m rnd.fea_deck                                  # deck-only, 5 cases (≈ 40 min on this box; --only mast for one)
python -m rnd.fea_deck --posts --only mast,bump0,bump90 --nocal --out fea_deck_posts
python -m rnd.assembly_seq                              # base tool access + docs/rnd/base_fasteners.md
python -m rnd.check --since 2f54fed
python -m rnd.video.web_export_cad && python rnd/video/web_assembly_check.py --only 1,2,3,4 --jobs 2
```
