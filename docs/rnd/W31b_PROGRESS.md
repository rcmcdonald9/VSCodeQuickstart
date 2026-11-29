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
- fea_deck.py: pod-feet reaction (posts), GUIDE_K for the hollow guide blocks (EI 0.32 of the solid, z 85 … 127), outputs
  per variant (`fea_deck[_posts][_w30a]`).
- assembly_seq.py: W31b paragraph + printed row in base_fasteners.md, guide changes (step 1 ribs, step 2 solenoid in the cavity,
  step 3 plate on 3 pods).

## Next
- FEA chain (scratch w31b/chain.sh, sequential): full deck-only (5 cases) → full posts (3) → w30a deck-only → w30a posts.
- Then: READING text in fea_deck.py + `--report` for the 4 md files; masses (+ rib); tip / threshold (override); guide
  checker (w30a/guide_run.py); `python -m rnd.check --since 955a8d2`.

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
```
