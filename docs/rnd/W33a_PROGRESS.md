# W33a: hand harness grooves, lanes and finger room (progress, resume from here)

Owner feedback (guide v4/v5): the wiring collides during assembly and plugs end up inside closed panels. Guide v5's
checker (docs/video/assembly_check.md) sweeps the harness like CAD parts with a Ø20 mm finger probe on every plug;
the hand cluster was **167** of its 516 interferences (step 12: 129 in the gripper pre-wire, 36 at the palm, + WRP's 6).

Goal: the hand's harness-inclusive interferences → 0 (rnd/parts/hand.py, rnd/parts/gripper_rack.py, the hand leads
in rnd/parts/harness_cad.py and rnd/harness.py: L/R-TOF, TAC, CAM, GRP, WRR and the hand-ribbon end TRK-W). R2 ≥ 1.5×,
grooves remove material; hand_sim 11/14, jaw sweep, tooth stress, FoS kept. Base commit 12790d8.

## Loop (fast)

```bash
S=<scratchpad>/w33a
python $S/hand_export.py                      # only the hand STLs into rnd/out/web (same transforms as robot.build; checked)
PIP_NO_EXPORT=1 python -m rnd.parts.harness_cad   # harness_guide.json; must stay 0 through solids / 0 bend / 0 sweep
python $S/diag.py                             # final-state contacts of the hand leads (checker rules) + finger probes, grip frame
python rnd/video/web_assembly_check.py --only 12 --jobs 2 --json $S/c12.json --md $S/c12.md
```
Final verification uses the full `python -m rnd.video.web_export_cad`.

## What was wrong (W25b / W26a harness on the rack1 hand)

- Routes ran through uncut material: the plate-top grooves were too shallow for the routes' fillets, the routes cut corners
  into the plate, the end block and the dog / spindle; `via` entries hid it in harness_cad (now 0 feature crossings).
- TOF, TAC and CAM started at one point in the wire pass with the ribbon's end (they and TRK-W overlapped), and TOF + TAC
  shared one groove and the Ø4 hole; the tactile channel crossed both hook screws (y 0).
- Every plug was inside a part: ToF under the end block, tactile inside the finger, servo inside the carriage pocket,
  camera inside the camera, WRR on top of the ribbon between the palm and the wrist-pitch cassette.

## Design (hand frame; gripper_rack.HARNESS_R1, harness_cad._hand_routes_rack)

- Ribbon: down the bore 1.5 mm off axis, R 12 into a groove under the spindle face / cap (centre z −103.4, ≥ 2 mm under the
  static cap for the roll sweep), gap in the spacer boss over it (the plate rises round the laid ribbon at 12.9),
  through-slot into the **breakout bay** (the existing lightening pocket x −68.5 … −38, open to the sky behind the palm).
- GRP / TOF / TAC: start at their part (plugged or soldered on the bench), own lanes, service loop, plug DOWN into the bay
  sockets (−50, −12), (−46, 6), (−62, 6); probes go straight up into free space. Loop fixed end x −30 → −50 (riser slot).
- TOF: own Ø3.2 hole up through the end block, 2 × 1.8 groove x 33 → +Y lane y 28.2 (R 10 arc groove).
- TAC: MLX pocket 1.2 deeper, diagonal slot, back channel moved to y 2.6 … 5.6 (finger + hook groove) beside the screws,
  Ø2.6 hole straight up, plate top along the +Y edge (y 30.8). W25b's Ø4 channel removed.
- CAM: the ribbon's USB tail along the open −Y lane, over the camera, plugs into its back (new USB4 connector type, $0).
- WRR: palm +Y wall slot (hand.WRR_SLOT), service loop at z −67.5 (above the camera's roll sweep, below the wrist
  cover's install path), plugs from +Y into the ribbon's TTL tail at (13, 24, −67.5).
- Wrist-roll cassette shell: hole in its top for the ribbon's entry; spindle exit chamfer 1 → 1.6 mm; carriage lead hole Ø6.
- Mass: gripper 159.35 → 159.22 g (end-block lightening pocket offsets the removed W25b cuts), whole hand 423.9 → 423.2 g.

## Status

- [x] baseline step 12: 171 (129 gripper pre-wire 12.12 + 36 palm 12.7 + WRP 6)
- [x] step 12 after (full web_export_cad, harness_cad, `--only 12,…,17 --jobs 2`): **6** — WRP only (the wrist-pitch motor's
      XT30 drop at the forearm, not a hand lead: forearm / arm owner). Hand: 167 → **0**.
- [x] steps 13–17 unchanged by the hand work: 9 / 5 / 106 / 19 / 0 (as the v5 baseline). 16.3's wrist cover first swept
      through the WRR loop: the loop now sits inboard (x ≤ 11) and at z −67.5, between the cover's install path and the camera's roll sweep.
- [x] harness_cad 0 through solids / 0 bend / sweep 0 hard 0 soft, 0 declared feature crossings (no `via` needed in the hand)
- [x] gripper_rack re-run: jaw sweep no clash at 10 openings (min static 2.0 mm), tooth stress 18.4 / 14.3 MPa unchanged,
      FoS rows unchanged, pinch rows unchanged in verdict, every fastener reachable; hand_sim inputs unchanged (11 / 14 stands)
- [x] mass: gripper 159.35 → 159.22 g, hand 423.88 → 423.20 g; params.GRIPPERS dm 0.051 unchanged, so R2 1.505× stands
- [x] rnd.check --since 12790d8: 8/8 pass (harness, harness_cad, assembly_seq, spacing, integration, assembly_check, swept, fastener_audit)

## For the lead

- docs/video/assembly_check.md is still the v5 full run (516): with this branch step 12 reads 6, so the total is ≈ 351
  (516 − 165) until the next full sweep (steps 1–11 do not contain hand parts).
- Left in step 12: WRP (forearm owner); it plugs inside the wrist can / motor (park and probe both blocked).
