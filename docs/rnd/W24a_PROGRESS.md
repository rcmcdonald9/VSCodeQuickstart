# W24a: assembly design findings (roll, yaw, elbow, mast cap, lift cover, pinch row, skirt, plate/band)

Base commit: `fc89c8e`. Files: rnd/parts/roll.py, arm.py, shoulder.py, upper.py, covers.py (arm / shoulder / mast cap /
lift cover functions only), rnd/pinch.py only if needed, docs. Not: base.py, rnd/video/*, electrical, kicad, hand_study,
tasks_sim. The guide's step JSON is not edited: path changes it needs are listed at the end.

## Resume commands (repo root of this worktree)

```bash
export PYTHONPATH=$PWD
python -m rnd.video.web_export_cad                         # ≈ 6 min → rnd/out/web/
S=<scratchpad>; python rnd/video/web_assembly_check.py --only 8.2,8.3,9.3,9.7,10.1,10.2,13.1,16.1,16.3 --jobs 3 --json $S/check.json
#   with the new parts, use --steps <scratch copy of web_steps.json with the path changes below>
python -m rnd.pinch; python -m rnd.joints; python -m rnd.stiffness; python -m rnd.dexterity; python -m rnd.stow
python -m rnd.check --since fc89c8e                         # once at the end
```

## Baseline (fc89c8e, guide checker, affected sub-steps)

0 interferences; findings: 8.2 roll motor × link 10.46; 8.3 collar × link 5.89, adapter × link 0.47; 9.3 yaw flange ×
shaft 6.77, plate_bot × band 0.36; 9.7 TPU skirt × can 1.44 / can cap 0.47 / ear screws 0.37; 10.2 cassette × bone
1.98; 13.1 mast cap × idler 2.91 / ratchet 1.08; 16.1 lift cover × can 1.43, duct 1.35, cap screws 1.25, can cap 1.20,
bracket 1.06, insert 0.20.

## Root causes found (CAD probes)

1. Roll: (a) the 7075 rear plate + 8 sleeves are drawn as one CAD part with the motor housing (`rear_metal()` inside
   `roll_gim_housing`) but sit behind the link floor, so "the motor" moving +X drags the plate through the floor (the
   3 mm / 9 cm³ overlap); (b) the clock-spring bar (printed with the link, r 37.5…61.6 at x 65…77, in front of the motor)
   is inside the Ø96 motor's, the Ø92 collar's and the Ø76 adapter's axial path (the 60–100 mm hits, the collar 5.9 and
   the adapter 0.47).
2. Yaw flange: the hex socket *is* cut in the shaft (flange alone: 0 overlap at every offset). The 6.8 mm is the C45 YAW_TIE
   clamp ring, unioned into the `yaw_flange` part but seated in the counterbore at the tube's top end, dragged up through
   the tube.
3. Elbow cassette: plate B's M5 post bosses (x ±35 ± 5.3, y 37.7…42.9) and the Ø14 spacers (x ±42) meet the bone's skin
   where its 26 mm bottom-edge fillet and 28 mm +Y corner fillet narrow the opening at the cap split (CAP_Z): free x at
   y 43 is only 33.3 mm there (41.7 mm 18 mm higher).

4. Mast cap: closed sleeve (floor round the mast and duct, top round the bracket/handle) → no straight path at all.
5. Lift cover: (a) its chimney's walls were the duct's own footprint under the duct foot; (b) the rear-cap lug bumps were
   closed below the lugs; (c) the ear-tower cuts were tower + 1 mm but the towers are wider lower down.
6. TPU skirt: (a) a 0.2 mm TPU sliver curled under the hood's rounded foot into the hood's footprint (the seated 0.46 mm³
   in the can); (b) the push-in pin heads (2.5 mm inside the wall) sweep past the can cap / ear screws on the hood's
   8-mm-behind descent (soft, designed snap pins).
7. Yaw band: its inner corners (r 28) were rounder than the plates' (r 16) and the square +X end wall: the plates'
   corners stood through the 2 mm band wall (≈ 0.5 cm³ per plate, up to ≈ 2.6 mm proud); the band could not slide on.
8. Elbow pinch row: the nearest static feature is the sleeve's outer rim (r 27, a circle about the axis: BRepExtrema
   15.03 mm at every 15°); the 1 mm spread is surface-sampling noise on a sharp edge.

## Done (CAD probes: every insertion sweep 0 mm³)

- roll.py: `rear_plate()` own part `roll_gim_housing_plate` (from −X after the motor), `rear_sleeves()` pressed into the
  link (bore −0.05); spring bar split: link keeps `spring_bar_stub()` (r ≥ 50, rear half of a ± 10 lap), the ring gets
  `spring_bar_ring()` (2 × M3 csk into inserts in the stub); YAW_TIE ring one entry with `yaw_shaft`; band cavity/outer
  follow the plates' outline (BAND_FIT 0.4 / 2.0) + lip clear of the plate skirt. Commit fc0db78.
- arm.py: CAP_Z + 1.5, SEAT_SCREW "+" head_z 4.5, CAS_NOTCH corner notches + bone-cap tabs, elbow sleeve rim r 2.
  Commit d62b09a.
- covers.py / upper.py: mast cap halves `mast_cap_l` / `mast_cap_r` (2 × M3 split bosses), lift cover chimney sleeve
  1 mm round the duct (duct foot −2 mm), lug channels to the foot, tower prism slots; skirt foot trim. Commit ea18196.
- Scratch steps with the path changes: scratchpad `patch_steps.py rnd/video/web_steps.json steps_w24a.json` (findings
  emptied so every contact shows).

## Checker after the fixes (export of b9deb55, 311 parts; steps_w24a.json, findings list empty)

5.5, 8.2, 8.3, 9.1–9.7, 10.1–10.4, 13.1, 16.1–16.3: **0 failing pairs** (no finding, nothing moved). 8.1: ferrule_m ×
pitch_hub 3.0–3.1 mm, pre-existing since W22a merged the drawn V-band clamp into ferrule_m (after the guide's last full
run on 83b4cf6); not from W24a (neither part changed): a guide item (bring the band on open / after the ferrules mate).
Soft guard: ok, crushed 0, stack margin 0.007 → 0.151 mm, live 2203 → 2184. rnd.joints: report unchanged.

## Next

- Export, run the checker with `--steps steps_w24a.json` on 5.5, 8, 9, 10, 13.1, 16; then pinch, joints, stiffness,
  dexterity, stow, rnd.check --since fc89c8e.
