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

## Done

- (nothing committed yet beyond this file)

## Next

- Fix 1–7, verify each with the checker on its sub-steps, then the full checks.
