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
  clearance unchanged; the layer is added after the can cut). FEA elbow-housing case (P2, h 4.5, 54 k el.): rot 4.59 → 3.78
  mrad, hand 2.39 → 1.83 mm (with the channels and the belt-band trim below; total 6.5 → ≈ 5.94 mm). Mass +76.3 g, not ≈ +10 g: the 2 mm layer over both 196 × 87 mm side
  faces is 57 cm³ (W35a's estimate counted only the widening).
- **params d20 / d20_yaw (FROM CAD):** bone_mass_upper 1.007 → 1.079 (+76.0 g housing layers, −5.9 g harness channels, the split and
  1.2 mm cuts, +2.2 g dome bosses), pitch_module_mass 1.126 → 1.122 (tie relief, strap). BASELINE arm: bone_mass_upper
  1.2475, pitch_module_mass 1.233 kg.
- **Spacing R15:** the 2 hard arm pairs (upper_bone × e_can / e_motor 0.0) are gone. The D20 bone cuts round the can's
  envelope, the fence arch and plate A's lobe cut go 0.6 → 1.2 mm (arm.ENV_CLR; upper_bone × e_can 0.6 → 1.2, × e_cassette
  0.6 → 1.2), the tie relief and the strap notch 1.0. Left under target (not hard, D20 rows older than this track):
  upper_bone × e_belt 2.1 (belt target 3), e_cassette × e_belt 3.0. The 3 hard pairs now listed are the base's
  (power_board / logic_board / power_board_ribbon 0.0, W36c's base: W38a).
- **Harness (15 routes):** elbow leads (L/R-ELB, -EEN) up the 4 mm between the can's rear face (y −75.4) and the dome's end
  wall, inside r 51 (the bosses), then into the pod at |x| 40; node lead (L/R-TRK-E) through a 9 × 4 slot in the node
  fence, over the housing top on the centre plane, into the neck tube at its bottom end (arm.HX D20 "elb_lead", cut in the
  bone and the tube); arm ribbon (L/R-TRK-A) under the top over plates A (2.3 mm) and B (HX D20 "bone_ribbon"); pitch
  pigtail off the D20 can face (y 46.6); pitch encoder in at |y| 46 → 42 outside the can; torso lanes (U-UMB, H-LIFT,
  T-PWL) out of the tie window into the 3.6 mm between the carriage (|y| 43) and the cans' faces at |y| 44.8 (pawl ≥ 20 mm
  over the umbilical). harness_cad: static 0 / bend 0 / sweep hard 0.
- **Guide checker (arm steps 6, 8–12, 15, 16; `--jobs 2`, on rnd/out/web less the 40 W36c base parts that no guide step
  lists yet: with them web_assembly.resolve exits "parts in no step" before checking anything).** First run 37 rows; fixed
  here: 9.8 L/R-TRK-A × bone (the D20 channels now follow the routes' filleted centrelines, as the GIM6010 ones do); 11.7
  node plugs (D20 ELBOW_PLUGS: EEN + 5.5 mm, ELB + 4 mm and 1 mm toward +y: the Ø20 finger columns ran 2.1–2.8 mm into the
  housing top / can, 9–12 mm higher than on the GIM6010, and at + 8 the ELB body met the pod's W36a chamfer); 11.7 EEN mate
  × TRK-E ties (the node lead's first tie past the socket); 16.2 dome × L-ELB tie (ELB loose behind the can: no Ø5.9 tie
  ring in the 4 mm gap); 10.3 belt × bone 0.3 mm (the cassette's belt going in from below met the side layer's bottom-edge
  fillet: the layer stops at z −236.7 over the belt's band, BELT_Y ± 10.5). FEA housing term with all of it: 1.83 mm.

- **Guide checker, last run (all fixes in): 0 arm rows**; the 22 rows left are all 15.2 / 15.3 hub-board plugs × the pitch
  cans (Open 1). 10.3 also needed the D20 bone / cap split 1.5 mm higher (arm.CAP_DZ): the 62T (r 50.8) going in from below
  met the skin's own bottom-edge fillet (opening ±50.6 at z0 + 11.5); seat-cap screw heads kept where they were.

## Checks (`python -m rnd.check --since ebe5ce6`, once, 69 min; 122 files, 17 checks)
✅ basket, test_params, assembly_seq (exit), spacing (exit), integration (module clashes 0), assembly_check, swept,
harness_cad (0 / 0 / 0), balancer, joints, payload_study, sw.test_s1, sw.test_s2, run_all --quick, fastener_audit,
stiffness (R2b 6.5 → 5.9 mm ✅; housing term 1.86, bracket 1.60). ❌ pinch: 5 tier-1 / 2 exposed (Open 0).
Scorecard reads: R2c d20 1.52×, R2d pass (worst 1.03 of the rule), R2 whole workspace 1.64× (peak 2.76×), A10 16/16 (worst
43 mm), R5 lift 1.54× / 3.5 s, R5 door stow 563 mm (approach via 25 mm, stow.json not re-planned here), R1 92 % ❌ (W35a).

## Open (in this track's files, next agent)
0. **Pinch (R17), both pre-existing on the D20 branch, not fixed here:** (a) pitch 60: arm_cover_elbow_bay × torso_shell
   17.4 mm tier-1 (W35a D20 17.3; W36a's pod chamfer fixed it to ≥ 27 on the GIM6010 only: on D20 the bigger dome / pod is
   nearer the torso); (b) exposed l/r_arm_e_can 57 / 83 mm² (D20 branch 111 / 169) at yaw −125 / roll 90. Find the probe's
   entry (rnd.pinch reach points on e_can), close it in covers._elbow_dome (D20 dome / pod), re-run rnd.pinch (34 min).

## Open (not in this track's files)
1. **Torso hub tray / hub board vs the D20 pitch cans (upper.py HUB_TRAY, harness_cad HUB_SITE: torso / W33b).** The cans'
   rear faces moved 10 mm inboard (|y| 56.6 → 46.6): (a) the pitch cartridge swap is stuck after 0.5 mm by the tray (|y| ≤
   46; it needs 8.5 mm along −y); (b) guide 15.2 / 15.3: the hub board's ±40 row (PIT, PEN, TRKT plugs, connector ≤ 9 mm
   half-width, Ø20 finger) reaches |y| 49–50, 2–3.3 mm into the can / cap. Fix: the tray's ±y edges and the board's outer row
   ≤ |y| 36 over the cans' footprint (x −45 … 25 at the floor); the 20 mm grid has no spare site, so the board needs a new
   layout (e.g. rows 0 / ±18 / ±36 at 20 mm x-pitch with the rows staggered 12 mm), plus the guide's park vectors.
2. **Base parts in no guide step** (W36c / W38a): logic_board, power_board_ribbon, power_k1, power_bracket, power_clamp_a/b and
   their 28 fasteners stop web_assembly_check before it checks anything. Spacing: their 3 hard pairs (power_board ×
   logic_board / ribbon 0.0).
3. **BOM / M1 kit text:** the exit-slot strap is 77 × 14 × 3 (was 70 × 14; rnd/bom.py, rnd/m1_kit.py STRAP).
4. Lead: +75 g per upper arm for R2b (the brief's ≈ +10 g estimate missed the layer itself).
