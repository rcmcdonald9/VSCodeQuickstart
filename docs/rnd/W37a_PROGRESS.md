# W37a: D20 CAD clean-up for the merge to main (progress)

Arm mechanical track on the D20 default (owner D20, 2026-11-30: GIM8108-8 at shoulder pitch and elbow; pitch 20T:63T, elbow
20T:62T). Branch: worktree-agent-a11db18e49384f0c2 (W35a CAD + W37b sw, 14.5 N·m drive cap) merged onto main at ebe5ce6
(W36a elbow-pod closure, W36c base); merge 5cfe0bb (generated docs taken from the D20 side, regenerated at the end).
Files: rnd/parts/arm.py, shoulder.py, covers.py (arm functions), harness_cad.py (arm routes), params.py, collision.py, docs.

## Done
- **Module clashes 4 → 0** (rnd.integration's module scan, arm + shoulder):
  - shoulder bracket × can 85 mm³: not wall A itself but the W26a shoulder tie's +X side plate (x −130 … −126), which the
    160° ear lobe reaches (x −129.1). shoulder.TIE_RELIEF: the plate is relieved through in front of the end wall, from the
    flange plane to the flange's far face + DIRECT_LIFT (8.5) + 0.6, from the lobe's top + 0.6 down under the tie, so the
    lobe also clears it on the swap's axial and downward moves. GIM6010: no cut.
  - slot strap × can 65 mm³ (−120° ear lobe, centre x −98, z −48.5): strap notched round each ear lobe (+0.6), its −X
    screw −26 → −36 (head + washer 1.4 mm off the lobe), the strap's −X end 7 mm longer (77 × 14 × 3; was 70 × 14 × 3).
  - upper_bone × e_can 338 / × e_motor 374 mm³: arm.NODE_FENCE (drawn for the GIM6010 housing top z −74.7) is cut by the
    cartridge's own swap envelope (sleeve + ear lobes + 0.6): an arch over the Ø102.6 can and Ø16 notches over the ±140°
    ear lobes (their driver paths and way out along −Y). The pod still closes on its top and ±X ends.
- **params inline masses:** W32A_ARM_DM (= 0.011 + 0.008, the W32a gim6010 bone growth) added to the inline sets'
  bone_mass_upper (inline 0.54, inline_dm 0.55, inline_dm8009 0.53 + 0.019); inline_study.variants() asserts pass.

- **Elbow-bay dome bosses (found here; no check looked at a cover against its own module's internals):** covers.ELBOW_DOME's
  4 M3 bosses at r 47.6 ran through the D20 can / rear cap / motor (813 / 326 / 744 mm³). D20: r 56 at ±70° / ±110° (20°
  from the cap lugs, 30° from the ears), run on to y −40 and cut to the housing + 0.3 (+2.2 g). Covers × arm / shoulder
  internals now 0.
- **assembly_seq (direct run):** elbow swap ✅ straight out 123 mm (was stuck at 0 by the bone); the ±140° ear screws are now
  blocked only by the can itself, as every ear screw on main (yaw, lift, pitch, elbow ±40°: the probe meets its own can; a
  pre-existing checker row, not D20). **Pitch swap ❌ stuck after 0.5 mm by the torso's hub tray (upper.HUB_TRAY, |y| ≤ 46):**
  the D20 can's rear face is at |y| 46.6 (GIM6010 56.6) and the swap needs 8.5 mm along −y. Not in this track's files (see Open).
- **Stiffness R2b:** arm.HOUSING D20 x 109 → 113 and SIDE_T 0 → 2.0 (inner face where the 109 skin's was: every inside
  clearance unchanged; the layer is added after the can cut). FEA elbow-housing case (P2, h 4.5, 53 k el.): rot 4.59 → 3.65
  mrad, hand 2.39 → 1.77 mm (total 6.5 → ≈ 5.9 mm). Mass +76.3 g, not ≈ +10 g: the 2 mm layer over both 196 × 87 mm side
  faces is 57 cm³ (W35a's estimate counted only the widening).
- **params d20 / d20_yaw (FROM CAD):** bone_mass_upper 1.007 → 1.085 (+76.3 g housing, +2.2 g dome bosses), pitch_module_mass
  1.126 → 1.122 (tie relief −4.2 g, strap +0.4 g). BASELINE arm: bone_mass_upper 1.2505, pitch_module_mass 1.233.
- **Harness (15 routes):** elbow leads (L/R-ELB, -EEN) up the 4 mm between the can's rear face (y −75.4) and the dome's end
  wall, inside r 51 (the bosses), then into the pod at |x| 40; node lead (L/R-TRK-E) through a 9 × 4 slot in the node
  fence, over the housing top on the centre plane, into the neck tube at its bottom end (arm.HX D20 "elb_lead", cut in the
  bone and the tube); arm ribbon (L/R-TRK-A) under the top over plates A (2.3 mm) and B (HX D20 "bone_ribbon"); pitch
  pigtail off the D20 can face (y 46.6); pitch encoder in at |y| 46 → 42 outside the can; torso lanes (U-UMB, H-LIFT,
  T-PWL) out of the tie window into the 3.6 mm between the carriage (|y| 43) and the cans' faces at |y| 44.8 (pawl ≥ 20 mm
  over the umbilical). Static: all 15 pass (route-by-route check).

## Open
