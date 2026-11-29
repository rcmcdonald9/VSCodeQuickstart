# W31b progress (base: the chassis plate's w0 arm behind PIP_DECK_PLATE, ≥ 70 g of base trims, the pod-foot → belly joint)

Base commit: 955a8d2 (this worktree's branch)

Brief: W30a's plated deck passes every case except the 15 mm threshold bump under w0 (posts model 14.7 MPa vs 12, 0.82×):
the w0 quarter is not on the plate. Build both options behind a switch: `PIP_DECK_PLATE=full` (the plate + a w0 arm, the
lead's default, only if ≥ 70 g of honest $0 base trims keep the base ≤ 10 kg) and `PIP_DECK_PLATE=w30a` (today's plate);
size the pod foot → belly joint (W30a open item); re-run the joined-deck FEA (both models, every case), tool access,
integration / spacing / assembly_check / swept, harness_cad, tip + threshold (scratch params override), guide checker.

## Done
- **Switch** (rnd/parts/base.py): `PIP_DECK_PLATE` = `full` (default) | `w30a`; `CHASSIS_W30A` (W30a's v8, unchanged, 0.1846 kg),
  `CHASSIS_FULL` (+ the w0 arm), `CHASSIS` picks one. (The switch lives in base.py: params.py is the lead's; move it there if wanted.)
- **The w0 arm** (CHASSIS_FULL): a 3 mm 6061 frame x −10 … 141, |y| ≤ 42, from the band through the w0 hanger's 2 M5 (x 97, y ±16)
  to the w0 pod's 2 inner M5 (x 133, y ±34): window x 18 … 88 |y| ≤ 26 (r 8), the tip open between the inner bolts (x ≥ 106,
  |y| ≤ 22, r 6) so the lidar's inserts, its lead hole (x 147.5) and the w0 outer pod bolt (under the lidar) stay clear; side
  strips 16 mm, prongs 20 mm, ligaments ≥ 5 mm round every hole. Clamped by 4 bolts already there (no fastener added, no stack
  or screw length changes). Plate 0.1846 → **0.2316 kg (+47.0 g)**; the deck's pocket grows into deck0/2/3 (sliced −3.9 g).
  Overlaps with every base part: 0 (scratch clash check). Iterations (bump w0, posts model): s_a/s_b (a narrow tip window /
  the open tip) did not mesh: build123d left zero-width slits in the outline when W30a's clockwise rear-corner triangles were
  cut after the arm's union (gmsh: overlapping facets) → in CHASSIS_FULL the corners are cut by 45° boxes (same shape);
  s_c (this): PETG 10.99 MPa (1.09×), plate 113 MPa (1.4×), 4.5 mm max displacement, cells > 12 MPa 46 → 18.
- **Trims** (PrusaSlicer, the audit's profile: 0.2 mm, 4 walls, 25 %, no supports; grams per part old → new):
  - wheel-well liners: wall 2.2 → 2.0 (base.LINER_WALL; the covers' ≥ 2 mm rule; no load: captured), 81.3 → 73.7 g × 4 = **−30.5 g**;
  - caster guide blocks hollow (base.GUIDE_CAVITY: 3 mm wall, the rod sleeves, webs, the solenoid pad, a 45° cone floor so it prints
    top face down with no bridge; the cavity is the lock plate's and the solenoid's pocket, "not drawn" since W24b),
    144.1 → 137.2 g × 4 = **−27.4 g** (hollowing a 25 % part buys little: the new walls' perimeters take back most of the infill);
  - battery tray (belly_4) walls 35 → 20 high (they only locate the pack, 0.5 mm play; the strap holds it), 88.4 → 71.2 g = **−17.2 g**;
  - **total −75.1 g** (≥ 70 ✅). Tried and dropped: a window in each pod bearing plate above the seat (−7.5 g per pod): a scratch
    pod FEA with the bearing overhang (outer seat 1.79 kN up, inner 1.42 kN down at the threshold bump; rnd/fea.py's pod case
    has only 168 N) gave 3.5 → 5.3 MPa (P1) and the pod's deflection 0.95 → 1.72 mm: not a trim.
- **Pod foot → belly** (W30a open item): `--posts` now reports the belly's reaction on each pod's feet: bump w0 (s_c) w0 feet
  470 N radial, ≈ 0 tangential. 2 × M3 in bearing (2 × 270 N) would be 1.1×, so a printed **locating rib** (base.POD_RIB,
  covers.base_frame): 2 per pod between the plate legs, 9.4 × 14 × 4, 0.3 mm play a side: 3.2 kN (rib root shear) → **6.7×**;
  the 2 × M3 keep the tangential drive reaction (178 N per pod, post statics) at 3.0× (fastener_loads pod_belly / pod_rib).
- **Deck-top screw cover (owner, mid-task: "an aesthetic cover to hide those screws"; D35: the snap-on cover is the default)**,
  `PIP_DECK_COVER` (base.py): `shell` (default): 5 pieces `top_cover_deck_q0`, `q1`, `q1a`, `q2`, `q3` (90° sectors ≤ 235 × 235 mm,
  print top face down): a 1.2 mm top inside the rim flush with it (z 161.8 … 163, 1 mm over the M5 heads), a 1.2 mm lip whose snap
  bumps (4 a segment, 0.6 mm proud; not drawn: the guide's rigid sweep reads the snap's deflection as an interference) click into a
  1 mm groove cut in the rim's inner face, 8 radial ribs to the deck (clear of every head); open round the coupling, the upper's
  lift unit (to the rim behind it: assembly_check / the guide found it clashing with the lift cover and the lift can's way in), the
  lift pigtail's run, XT30 and finger room, the lidar (ears + lead hole), the e-stop and lift-pigtail lead holes and the ballast
  hatches (q1 split in two: q1 + q1a); no screw, on by hand at the end of step 4, off by a finger under its inner edge at the
  coupling: **221 g** (solid volume; 1.2 mm walls print solid). `caps`: 37 push-on caps, one per exposed deck-top head
  (`screw_cap_<group>_NN`, floating 1 mm over the deck on the head): **11.9 g**. Cluster caps ≈ 68 g (estimate, not drawn). The
  tool-access probe leaves the cover / caps out (they come off first). Scratch clash check vs every base part: 0 overlaps.
- **Mass** (vs W30a's Base.struct_mass 4.22 → base 9.997 kg in rnd/budget.py): plate +47.0 g (full only), deck −3.9 g (full
  only), trims −75.1 g, pod ribs +5.2 g (sliced belly quarter 79.8 → 81.1 g × 4), cover +221.2 g (caps +11.9 g):
  **full + shell (the defaults): +194.4 g → struct ≈ 4.414 kg, base ≈ 10.191 kg** (≤ 12 kg, D35 ✅); full + caps 4.205 / 9.982;
  w30a + shell 4.371 / 10.148; w30a + caps 4.162 / 9.939.
- **R4** (rnd/drive.threshold_torque_45, the scorecard's 15 mm threshold peak; struct_mass override on the tree merged with main
  0014bc1): 4.22 kg → 7.354 N·m, 1.496×; **full + shell 4.414 → 7.392 N·m, 1.488×** (−0.008×); full + caps 4.205 → 1.496×;
  w30a + shell 1.490×. (Before the merge this branch read 1.515× → 1.507×.) The cover is at the thin end (1.2 mm); a 1.0 mm top
  would buy ≈ +0.001×.
- fea_deck.py: pod-feet reaction (posts), GUIDE_K for the hollow guide blocks (EI 0.32 of the solid, z 85 … 127), outputs
  per variant (`fea_deck[_posts][_w30a]`).
- assembly_seq.py: W31b paragraph + printed row in base_fasteners.md, guide changes (step 1 ribs, step 2 solenoid in the cavity,
  step 3 plate on 3 pods).

- **FEA, both variants, both models, every case** (fea_deck[_posts][_w30a].md; P2, h 20, calibration 1.00 / 0.96; the full
  plate's posts bump w90 was OOM-killed on the shared box and re-run alone, merged into the json):

  | Case | full: PETG / plate / sag | w30a: PETG / plate / sag |
  |---|---|---|
  | deck-only mast | 9.95 MPa 1.21× / 129 MPa 1.25× / 1.49 mm (1.43 cal) ✅ | 10.49 1.14× / 134 1.20× / 2.03 (1.95 cal) ✅ |
  | deck-only snag 135 / 45 | 0.65 / 0.71 MPa, rings 499 / 502 N ✅ | 0.63 / 0.68, rings 499 / 502 ✅ |
  | deck-only bump w0 / w90 (W25d's unphysical form) | 54 / 47 MPa, plate 300 / 293 ❌ | 69 / 47, 137 / 314 ❌ |
  | posts mast | 11.29 1.06× / 128 1.25× / 2.06 (1.98 cal) ✅ | 11.62 1.03× / 128 / 2.80 (2.69 cal) ❌ sag |
  | **posts bump w0** | **10.93 MPa 1.10× ✅** / 113 1.42× | **14.70 0.82× ❌** / 106 |
  | posts bump w90 | 10.47 1.15× ✅ / 97 1.66× | 10.81 1.11× ✅ / 109 |
  | posts pod feet (radial) | 470 N (w0) / 461 N (w90) | 441 / 466 N |
- **Checks** (before the merge with main): tool access 153/153 (assembly_seq; the cover / caps left out of the probe: they come
  off first); tip (struct override 4.193 full / 4.150 w30a / 4.444 full + the first 251 g cover): A10 16/16 worst 42 / 42 / 43 mm,
  real-state 10/16 worst −41 / −41 / −39 mm (as W30a); threshold sim ok15 ✅ ok20 ✅, 15 mm peak 5.4 N·m (2.0×) in all three
  (docs restored: params is the lead's); spacing 0 hard / 10 under target, none base (with the cover); assembly_check 98/98
  printable, the cover's first draft clashed with the upper's lift unit (fixed: cut round it); integration ✅.
- **Merged main 0014bc1 (guide v5, D35)** (assembly.md / json taken from main). **Guide v5's base contacts** (11 on main: finger room
  at the BMS, W180 and plug-half drops, the BMS SM4 on the lidar lead, the lidar and lift plugs' finger room at hook-up 14) fixed in
  the base routes of rnd/parts/harness_cad.py (scratch probe tool w31b/fprobe.py + scan2.py mirror the checker's connector body /
  Ø20 finger probe): B-BMS to a drop at θ 70° met straight from below beside the pack; B-W180 to θ 200° met from below heading +y;
  the plug housing (base half) 4 mm up; B-LDR's SM4 4 mm down; B-LIFT's XT30 11 mm over the deck heading +y; the deck cover open
  round the lift unit, the lift pigtail's run / plug / finger room. `python -m rnd.parts.harness_cad`: 0 routes through a solid, 0
  sweep hard. `python -m rnd.video.web_export_cad` + the checker (`--only 1,2,3,4,5,14 --jobs 2`, through w31b/guide_v5_run.py,
  whose one stand-in adds `top_cover_deck_*` to step 4: web_steps has no pattern for it yet): **0 interferences**.
- `python -m rnd.check --since 955a8d2` (final, merged tree, 78 files → 16 checks): 15 ✅ (harness, harness_cad, basket,
  test_params, assembly_seq (base tool access 153/153), spacing (0 hard), integration, assembly_check (99/99 printable, no
  clashes), swept (0 / 0), dexterity, joints, balancer, fastener_audit, run_all --quick, stiffness); pinch ❌ = main's 6 arm /
  shoulder joint-nip fails, 0 exposed parts, no base part in any tier. fastener_audit lists 22 new base pairs without a declared
  joint (the cover segments on the deck, in the rim and against each other): BASE_JOINTS (rnd/fastener_audit.py, not this track's
  file) wants `("top_cover_deck_*", "deck[0-3]", "clip", "snap-on cosmetic cover, rests on the deck")`,
  `("top_cover_deck_*", "rim", "clip", "lip bumps in the rim's groove")`, `("top_cover_deck_*", "top_cover_deck_*", "clear", "segments butt")`.
  Generated reports of other owners (SCORECARD, budget, pinch, fastener_audit) restored, not committed.

## Next (lead / owners)
- params Base.struct_mass 4.22 → ≈ 4.414 (full plate + shell cover) and the switches PIP_DECK_PLATE / PIP_DECK_COVER into params
  if wanted; bom.py A11 line (same $40, ESTIMATE: the plate's outline grows to 253 × 292 mm, 0.232 kg; a quote settles it).
- Guide owner: web_steps v5: `top_cover_deck_*` in step 4 (its last sub-step, from +z); base_fasteners.md "Build guide changes".
- rnd/harness.py owner: the B-BMS / B-W180 mate texts (θ −40° → 70°, 205° → 200°).
- Bench: the snap bumps' fit in the rim groove (not drawn), the cover's print flatness (1.2 mm, 235 mm segments).

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a0bee065c89d26f6e
git log --oneline 955a8d2..HEAD
python -m rnd.fea_deck                                         # full plate, deck-only, 5 cases  → docs/rnd/fea_deck.md
python -m rnd.fea_deck --posts --only mast,bump0,bump90        # full plate, pods as posts       → fea_deck_posts.md
PIP_DECK_PLATE=w30a python -m rnd.fea_deck                     # W30a plate                     → fea_deck_w30a.md
PIP_DECK_PLATE=w30a python -m rnd.fea_deck --posts --only mast,bump0,bump90   #                 → fea_deck_posts_w30a.md
python -m rnd.fea_deck --report [--posts] (PIP_DECK_PLATE=…)   # md from the json
python -m rnd.assembly_seq                                     # base tool access + docs/rnd/base_fasteners.md
python -m rnd.check --since 955a8d2
python -m rnd.parts.harness_cad && python -m rnd.video.web_export_cad
python <scratch>/w31b/guide_v5_run.py --only 1,2,3,4 --jobs 2   # = rnd/video/web_assembly_check.py + top_cover_deck_* stood into step 4
PIP_DECK_PLATE=w30a / PIP_DECK_COVER=caps|none                # the options (base.py)
```
