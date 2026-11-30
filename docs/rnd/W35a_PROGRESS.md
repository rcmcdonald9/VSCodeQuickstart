# W35a: D20 adopted (GIM8108-8 at shoulder pitch + elbow, both arms) + R2c hug close-out (progress)

Owner, 2026-11-30: "Ok upgrade". Track files: rnd/params.py (motor set, ratios, masses), rnd/parts/arm.py,
rnd/parts/shoulder.py (not balancer pin B: W33c), rnd/belts.py, rnd/arm_sizing.py, rnd/spring.py, rnd/payload_study.py,
rnd/basket.py, docs. Base commit: 115615e; main merged at 985c523 (W33c: K 6.0, covers +60.7 g).

## Done
- Base (115615e, D20 behind the switch, 3:1 / 3:1, CAD masses): R2c hug at 0.25 m = 14.49 N·m at BOTH pitch and elbow
  (upper arm hanging: the pitch sees the same forearm + load moment as the elbow, and the balancer gives K·sin 0 = 0), vs
  21.375 N·m rated → 1.475× at both joints. An elbow-ratio fix alone cannot close R2c; a forearm-mass fix would need
  −0.24 N·m (≈ 175 g off the forearm shell, or 80 g off the hand), and the balancer adds nothing at pitch 0.
- Fix ($0, printed pulleys): elbow 20T:60T → 20T:62T (3.1:1, 380-5M → 385-5M PU steel cord, centre 84.32 → 83.67 = exact
  83.19 + D26 offset 0.48); pitch 20T:60T → 20T:63T (3.15:1, 355-5M → 365-5M, centre 70 unchanged, idler take-up 0.41 mm,
  travel 7.8 mm). 61T fails by a hair (1.4997×). A 62T pitch needs a 360-5M and the motor 0.9 mm in (moves the bracket,
  web, strap); 63T keeps the whole bracket. R2c: pitch 1.549×, elbow 1.524×.
- params: ARM_MOTORS default "d20" (PIP_ARM_MOTORS=gim6010 keeps the old set); d20 / d20_yaw ratios, teeth, centre;
  masses FROM CAD on the merged tree (d20 vs gim6010 arm.masses 1.2677 → 1.3160, shoulder.masses 1.1682 → 1.2238):
  bone_mass_upper 1.00 → 1.007, pitch_module_mass 1.10 → 1.126 (d20_yaw 0.997 / 1.126).
- CAD: shoulder.P_TEETH from the ratio (pulley, rim web, idler, stock belt); arm.E_GROW: the D20 housing bottom 1.59 mm
  deeper for the 62T (z0 −58 → −59.6 below the elbow axis), top 0.65 mm lower (centre); belts.stock_key().
- collision.py: the D20 set now gets the CAD hulls (covers included) like the GIM6010 default had; before, D20 fell back
  to the old drawn boxes (no covers), which made its stow/twin reads non-comparable.
- inline_study: B0 = the GIM6010 set explicitly (it used BASELINE). Pre-existing on main (also with PIP_ARM_MOTORS=gim6010):
  variants() asserts ARM_MOTOR_SETS['inline'] bone_mass_upper 0.701 vs MASS_LINES 0.718 (W33c covers; not this track).
- Knock-ons so far (D20 default / old set on the same tree): R2 whole workspace min 1.643 (wrist pitch; pitch 2.40,
  roll 2.40, yaw 1.66, elbow 3.31) vs 1.50 (pitch); R2d basket passes (equal shares); R5 lift 1.555 / 3.5 s (was 1.575);
  R4 hand calc 1.446 (was 1.455, both ❌ <1.5, base track: ballast); R4 sim with A10 mass (tip.py) 1.58×; A10 16/16 worst
  43 mm; thermal: pitch closed sleeve 103 °C ❌ → 74 °C ✅, hottest winding 79 °C (lift); R7 3.4 h (unchanged); each arm
  5.558 → 5.614 kg, upper core 9.256 → 9.384 kg, robot 38.56 → 38.80 kg.
- Belts: pitch 20:63 sustained 1.6× / peak 2.8× ultimate ⚠️ (as 60T), 6.7 teeth in mesh; elbow 20:62 2.2× / 2.8× ⚠️,
  7.4 TIM; elbow tension band 256–453 N vs the 259–467 window ⚠️ (was 254–455 at 60T: pre-existing D20 row).
- Ear tables (motor-side, ratio-independent, pre-existing for D20, now real): pitch + elbow "now" ❌: tipping 1.8× at 30 %
  preload (rule 2×), friction 15 vs 22 N·m stall (0.69×). Cheapest fix: a software motor-torque cap ≤ 14 N·m at the four
  D20 joints (sw owner, $0): M_app ≈ 13.5 → tipping 2.8×, friction 1.07×; joint peak 41–42 N·m still covers every case
  (basket floor pick 22.6 → 1.85×, carry 15.1 → 2.8×, R2c 14.5 → 2.9×). Fallback: steel compression limiters in the ear holes.
- Detach (KX-V) at 20 lb: torsion through the dowels ×1.5: hug 21.7 N·m (8.5 MPa Ø6 shear, 5 MPa bearing on the print),
  basket 33.9 N·m (13 MPa, 7.8 MPa); bending = weight × lateral offset ≈ 7–13 N·m vs 40 N·m lift-off: no bigger V-band needed.
- Joint speed (ESTIMATE 60 rpm at 24 V): pitch 1.99, elbow 2.03 rad/s (GIM6010 sets 4.2 / 5.7).
- Motor price (web, 2026-11-30): $85 bare (Robotics Center, AIFit Lab; both backordered); OpenElab $94.99–165.99 by variant.

- Stow on the re-exported D20 hulls: 563 mm ✅ (≤ 570; gaps in the pose ≥ 25 ✅) but the move into it from twin.TUCK
  reads −13 mm (linear) / −77 mm (staged) ❌ (main 29 ✅ / 27 ❌ on hulls from 2026-11-28).
- rnd.check --since 115615e (74 min): ✅ balancer, basket, harness, test_params, assembly_seq (exit), spacing (exit),
  integration (exit), assembly_check, swept, dexterity, joints, payload_study, run_all --quick, fastener_audit, stiffness
  (exit); ❌ harness_cad, pinch. Reads behind the exit codes:
  - stiffness R2b 5.9 → 6.5 mm ❌ (after the gravity model 1.3 ✅): the D20 elbow housing term 1.83 → 2.39 mm (no SIDE_T
    layer beside the Ø102.6 can, taller housing).
  - integration: 4 module clashes ❌: arm upper_bone × e_can 338 / × e_motor 374 mm³ at y −44…−42, z −75…−66 = W33c's
    node fence (arm.NODE_FENCE) over the D20 can top (z −65.7): W36a owns those lines; shoulder bracket × can 85 mm³
    (wall A at the 160° ear lobe, x −129…−126) and slot_strap × can 65 mm³ (the −120° ear lobe reaches z −55; the strap
    top is z −51): D20-branch defects older than this track (the 63T touches neither). spacing: the same 2 arm pairs hard.
  - assembly_seq: pitch and elbow cartridges now stuck (bracket / upper bone), elbow ±140° ear screws blocked by the bone.
  - harness_cad: 15 routes through solids (static), all at the D20 cans: U-UMB, H-LIFT, T-PWL, L/R-PIT, L/R-PEN (pitch
    can, ≤ 4.4 mm), L/R-ELB, L/R-EEN, L/R-TRK-E (elbow can/motor, ≤ 12.8 mm), L/R-TRK-A (cassette 0.7 mm). Sweep 0 hard.
  - pinch: 5 tier-1 (the 4 known roll rows + pitch elbow-bay cover × torso 17.9 → 17.3, W36a); exposed 5 → 2 (e_can 691 →
    169 mm²). No new pinch row from D20.
  - R1 reach 99 → 92 % ❌: mostly stale hulls; fresh hulls (quick grid) give GIM6010 93.1 %, D20 92.2 % (floor 94 → 89).
  - belts R2 peak vs ultimate 2.8× ❌ (D20 22 N·m stall, any ratio): closed by the same ≤ 14 N·m motor cap (≈ 4.4×).
  - R15 spacing 0 → 2 hard (the fence pairs above).

## Open (proposed cheapest fixes)
1. Software motor-torque cap ≤ 14 N·m at the 4 GIM8108-8 (sw owner): ear tipping/friction + belt peak.
2. shoulder.py (this track, next): strap notch round the −120° ear (+ move the −26 screw out), wall A relief at the 160°
   ear for the D20 can; re-run integration + assembly_seq.
3. arm.py fence/pod over the D20 can (W36a); then harness_cad re-routes round the Ø102.6 cans (harness owner).
4. Stiffness: D20 housing inner layer (x 109 → ≈ 113 for a 2 mm SIDE_T, ≈ +10 g) and one stiffness run.
5. sw/config/can_map.yaml: pitch 3.0 → 3.15, elbow 2.2 → 3.1, kind gim8108 (sw.can_map fails now).
6. inline_study.variants(): pre-existing 0.701 vs 0.718 MASS_LINES assert (W33c covers).
