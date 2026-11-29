# Gripper review: pivot vs parallel on an STS3215

Short version: your geometry reading is right, and a single pivot cannot cover both thin flat items and Ø75–85 objects at this hand size. I would still print candidate (c) first (about $3) because it decides the cloth question cheaply, then expect to move to a single-turn rack-and-pinion parallel jaw. Your 8 mm pinion is the one part of option (a) I would change. Calculations below are mine from your numbers; anything marked ESTIMATE is not measured.

## 1. Pivot geometry, $0 fixes, community practice

**Your reading is right.** The shaft is 45 mm to the side of the fixed face and the tip arc is r = 44.8 mm, so the moving tip cannot reach the lower part of the face. To meet the fixed tip the moving finger needs r = √(45² + 44.6²) ≈ 63 mm, and it then arrives at 45° to the face: 1 mm of sliding per 1 mm of closing. That is what (c) does, and why it needs the wrist tilt.

**Thin flat items are solvable on the pivot.** With r ≈ 63–71 mm and the arc tangent to the table at closure, the tip rises only r − √(r² − 20²) ≈ 2.9–3.3 mm over the last 20 mm. Cloth is fine with that. The cost is that every table grasp needs a committed wrist pitch, which uses up approach freedom near the table and in the dish rack.

**Large cylinders are not solvable on the pivot.** A cylinder stays in an open wedge only if the half-angle is below atan μ.
- At your Ø36 handle (57° between faces), tan 28.5° = 0.54 against μ = 0.6. That holds on paper with no margin, so the sim drop is believable.
- For Ø85 at 40° between faces, the contact must sit ≥ 85 / (2·tan 20°) ≈ 117 mm from the shaft.
- At your 0.57 N·m thermal figure that lever gives about 5 N, below the 6–7 N the mug needs and far below the bottle.
- Cupped fingers give form closure instead, but they must reach past the equator of Ø85, so the hand grows by about 50 mm and the cup ruins the flat pinch.

So the arc is a losing game for "thin on a table" and "Ø75–85" together. It only works if large objects are re-tasked: mug by rim or handle, bottle by neck. The wet Ø75 glass has no such alternative grasp, and it is the item that forces the decision.

**$0 fixes worth doing regardless:**
- **Fork model.** Real forks and spoons arch; the neck sits 5–10 mm off the table and is 6–9 mm wide. Your 3 × 22 flat bar is the worst case. Model the arch and grasp the neck before counting the fork as a failure.
- **Procedure.** Slide flat items to the table edge, or press on the tines to tip the handle up.
- **(c) face angle.** Make the faces flush at closure. The faces are then about 2.6° apart at a 3 mm gap and about 19° at 22 mm.
- **Trial count.** Twenty trials per cell gives 60 % a 95 % interval of roughly 36–81 %. Your sim cells are too small to rank candidates.

**Community practice (what I could find):**
- Many SO-101 towel-folding datasets and policies exist on the stock pivot jaw, for example a [dual-arm fold_towel set](https://huggingface.co/bryce301best/fold_towel). They do not document hardware changes. My reading, unverified, is that they pinch a wrinkle on a soft or matted surface.
- One builder reports the stock jaws "slip or bunch" fabric and fixed it with [cast silicone fingertips with FSRs](https://tabithako.github.io/projects/grippers).
- Robonine's parallel gripper has an 84 mm stroke, rack-and-pinion, Ø6 guide tubes, about $62 BOM, and its assembly guide sets Max Torque Limit to 500 ([specs](https://raw.githubusercontent.com/roboninecom/SO-ARM100-101-Parallel-Gripper/main/docs/specifications.md), [assembly guide](https://raw.githubusercontent.com/roboninecom/SO-ARM100-101-Parallel-Gripper/main/docs/assembly-guide.md)). No force figure is published.
- Their [SO-ARM 102](https://raw.githubusercontent.com/roboninecom/SO-ARM-102/main/README.md) moves to 85 mm parallel jaws.
- I found no documented community cutlery solution.
- The 50 % gripper cap (Max Torque 500, Protection Current 250, Overload Torque 25) appeared only in a [mirror of the LeRobot docs](https://www.mintlify.com/huggingface/lerobot/robots/so-101); I did not confirm it on the official page. A [HBRobotics thread](https://groups.google.com/g/hbrobotics/c/wMPp7it97i4) reports stripped gears and burned servos under sustained stall.

## 2. Parallel drive on the STS3215

**Choose rack-and-pinion.**

| Drive | Verdict | Why |
|---|---|---|
| Lead screw | Reject | A T8 × 2 does not back-drive, so a trapped finger stays trapped after the contactor opens. At 45 rpm even an 8 mm lead gives 6 mm/s and needs many turns. |
| Parallelogram linkage | Keep as fallback | Printed, pin joints, about $0–3, no racks to clog. A 60 mm crank gives only ≈ 9.5 N at 0.57 N·m, and the tips move about 26 mm in height over a 50 mm half-stroke (0.8 mm over the last 10 mm). |
| Rack-and-pinion | Choose | Best force per torque, back-drivable, straight tip path along the table. |

**The 8 mm pinion is the mistake in (a).**
- 100 mm of opening is 50 mm per rack, which is 2 turns of a Ø8 pinion.
- As far as I know (verify on your servo), the STS3215 is absolute only within one turn and loses its multi-turn count at power-off. Your e-stop contactor cuts servo power, so every e-stop loses jaw position.
- Stall force is 2.94 / 0.008 ≈ 370 N. Even the 50 % cap leaves about 180 N on a 2 mm tip.
- A Ø8 printed pinion means roughly module 0.5 teeth carrying 60 N or more. I would not trust that.
- Closing speed is about 38 mm/s, so 2.6 s for a full stroke.

**My choice: module 1.0, 18 teeth, 18 mm pitch diameter, printed.**
- It gives 56.5 mm per rack per turn, so 100 mm of opening in 318°: single-turn and absolute.
- Grip force is F = T / 18 mm: 13 N at 0.24 N·m, about 32 N at 0.57 N·m, about 54 N at rated torque.
- Closing speed is about 85 mm/s, 1.2 s for a full stroke.
- Expect 20–30 % rack and bushing friction loss (ESTIMATE), so roughly 22–25 N continuous at the pad. That only just covers the bottle.
- If the thermal test (section 5) shows more margin is needed, drop to 12 mm pitch diameter (47 N at 0.57 N·m). The 1.3 turns are then tracked on the host: store the turn index, and resolve the two candidates after power-up by opening to the hard stop.

**Force caps (at 18 mm pitch diameter):**
- Default hold: 25–30 N.
- Transient: 45 N for ≤ 2 s, only with an object confirmed.
- Hard limit: Max Torque Limit about 370 (1.08 N·m, 60 N), so a software fault cannot exceed it.
- "Grip then relax": squeeze, then drop current to 30–40 % and let gear friction hold. That is free if the bench test confirms it.

**Reduce the force needed, not the heat:**
- Your 42–59 N rows are all friction-only. Use a shallow 90° V-groove in the finger roots for Ø12–36; it multiplies friction by about 1.4 for lifting and twisting, but not for sliding along the bar, so the vacuum still needs a stop or rubber.
- Hook behind the drawer bar and the door lever.
- Push the vacuum against a handle feature.
- Carry the mug hanging, not level. Do not size for 41 N.

**Thin yet stiff.** Thin only the last 8–10 mm.
- A 2 mm × 28 mm PETG-CF tip, 8 mm long, at 14 N sees about 6 MPa. That is fine printed, with layers along the finger.
- Taper to 10 mm thick by 15 mm from the tip, and 12 × 28 mm at the root.
- A 70 mm finger of that section deflects about 0.4 mm at the tip under 30 N (E ≈ 4 GPa, ESTIMATE).
- The compliance is in the guides. Two Ø6 steel rods at 50 mm overhang give about 0.3 mm at the tip, and printed-bushing clearance adds about the same again.
- Use ≥ 25 mm bushing span and solid rods, not tubes. Print 0.5–1° of toe-in so the tips touch first.
- Steel nails are not needed for strength. Add them only if printed tips wear or will not slide under cloth.

**Variant worth one sim run: one fixed finger, one moving finger.** Same force and stroke with a 36 mm pinion. The tactile pad, its cable, the hook and the camera view all stay static, and one rack and rod set disappears. The grasp is not self-centring ("touch, then close"). All the benchmark grippers are symmetric, so treat this as unproven.

## 3. Fingertips for cloth, and the basket hook

**Fingertip details:**
- **Faces.** Vertical within ± 3° at closure. Lower edges coplanar within 0.3 mm.
- **Outer chamfer.** 30–45°, leaving a 0.5–0.8 mm land, so the tip wedges under a towel edge or plate rim.
- **Outer face.** Low friction: bare polished PETG-CF, or stainless.
- **Inner face.** High friction: 1 mm silicone or EPDM sheet at 30–40A, or a printed 85A TPU pad. Start it 1 mm above the tip edge so the edge stays hard.
- **Not grit tape.** It sheds, snags knits, loads with lint and scratches glazed plates.
- **Siping.** Cut 0.5 mm grooves across the pad for wet glass.
- **Teeth.** At most 0.5 mm ridges at 1.5 mm pitch, starting 3 mm above the edge. SpeedFolding-style interlocking teeth snag knits and thicken the pinch.
- **No sponge mat.** Provide ± 2–3 mm of passive vertical give through a flexure at the finger root, or the arm's own compliance. Press to 2–3 N, then close with the tips dragging the surface. A parallel jaw does this without the tilt trick.
- **Nail material, if added.** Your tactile pad is magnetic. Carbon or spring steel next to it will bias it. Use 304 stainless, brass or titanium at 1.5 mm, and re-zero the pad.

**The hook.**
- Take it off the fingertip. The current foot is why nothing reaches the table.
- Put a rigid PETG-CF J-hook on the non-moving palm body, on the back side, ≥ 25 mm above the tips and ≥ 8 mm deep. The 67 N then never passes through rods, racks or thin tips.
- The wrist is the real limit. 67 N at 0.156 m from the pitch axis is 10.3 N·m, above the DM-J4310's 7 N·m peak. Place the hook so the load line passes within 30 mm of the pitch axis with the hand hanging down (≤ 2 N·m), and carry the basket only in that posture.
- For the drawer bar and door lever, a 3 mm step on the back of one finger is enough for 30 N.

## 4. Failure modes I think you are missing

1. **Wrist-roll servo as a structural bearing.** 67 N from the basket and the bottle's bending moment go through the STS3215 output shaft. That needs an external bearing or a printed thrust race. A bottle held sideways 100 mm off the roll axis is 1.08 N·m, above the 0.98 N·m rating, so it becomes a thermal problem.
2. **Arm torques for the basket.** 44 N per hand at 0.5 m reach is 22 N·m at the shoulder. It is outside the question, but it may remove that task and the hook with it.
3. **Hand length is not the problem.** 6 mm more lever adds about 0.07 N·m on a bottle load of about 1.9 N·m.
4. **Hand width.** A two-rack body is about 125–130 mm wide whatever the opening. Plates sit at 25–30 mm pitch in a rack, so the fingers must be ≤ 10 mm thick to 30 mm depth, and the body must clear neighbouring plates and drawer fronts.
5. **Pinch pressure.** A 0.5 × 20 mm edge is 0.1 cm². At the roughly 300 N/cm² finger pressure limit in ISO/TS 15066 (from memory; check the table) that is about 30 N. The thin tip, not the 140 N force limit, sets your cap. Close at ≤ 50 mm/s over the last 25 mm when a person is near.
6. **E-stop behaviour.** Power is cut, so the jaw either holds on gear friction or lets go of a full mug. Find out which.
7. **Lint and hair.** Laundry lint will pack an open rack. Shroud the pinion, face the racks downward, and run them dry.
8. **Moving tactile cable.** With symmetric jaws the pad cable flexes ± 50 mm on every cycle. Use a high-flex loop with ≥ 15 mm bend radius.
9. **Fin-ray twist.** A 28 mm TPU fin-ray is soft in torsion and sideways. A 1.1 kg bottle in a side grasp will droop and rotate (ESTIMATE). A fin-ray with a ≤ 2 mm tip also folds back on table contact. Start with rigid fingers (a); (b) is a later reprint on the same carriage.
10. **Camera and ToF.** Closed 70 mm fingers hide the pinch point from a centred camera. Offset it 30–40 mm out of the jaw plane, tilted about 30°. Mask the fingers in the ToF cone at each opening.
11. **Backlash.** Printed module 1 teeth give about 0.3–0.5 mm of slop per finger. That is harmless for force-controlled grasps but not for position-based grasp detection; use current.
12. **Cloth sim.** With no bending stiffness it cannot predict the cloth pinch either way. Only the bench decides cloth.

## 5. Smallest deciding test set

**Bench tests (existing servo, a lever, a kitchen scale; about $0–3):**

| # | Test | Pass |
|---|---|---|
| B1 | Thermal: hold 0.25 / 0.4 / 0.57 / 0.8 N·m for 10 min each at 25 °C; log the servo's temperature and current registers | ≤ 60 °C steady at the chosen hold torque. It also gives the real K/W and fixes the pinion size. |
| B2 | Grip then relax: squeeze to 30 N, cut current to 35 % | ≥ 70 % of force retained after 60 s |
| B3 | Unpowered back-drive torque at the horn | ≤ 0.36 N·m (≤ 20 N to pry the jaws at 18 mm pitch diameter). Record whether a 1.1 kg bottle stays held. |
| B4 | Print (c) fingers on the pivot gripper; 20 trials each of sock on hard floor, sock on carpet, towel edge, single T-shirt layer, real fork and spoon, with ± 8 mm offsets | ≥ 18/20 per cloth item, ≥ 16/20 single-layer selection, ≥ 16/20 cutlery |
| B5 | Same build: Ø36 handle with 25 N axial pull; wet Ø75 glass; Ø82 mug | No slip over 10 s. Failure here on the glass or mug is the demonstrated need for the parallel jaw. |
| B6 | Pad friction coupons on wet glass, glazed plate, PET bottle (known normal force, pull scale) | μ ≥ your table values (wet glass ≥ 0.4) |
| B7 | Hook: 100 N static for 60 s, then 200 cycles at 67 N | No crack, < 1 mm permanent set, wrist-pitch torque ≤ 3 N·m in the carry posture |

**Simulations:**
- **S1.** Re-run your matrix for (c), (a) with the 18 mm pinion, and the fixed-finger variant, with ≥ 50 trials per cell, the arched fork, and a 30 N force cap. Pass is ≥ 90 % on the owner tasks and ≥ 80 % elsewhere. Do not act on a difference under 20 points.
- **S2.** Static wrist pitch and roll torque over the workspace for the bottle and the basket. Pass is ≤ 3 N·m continuous on pitch and ≤ 0.98 N·m on roll.

**Decision rule:**
- **Keep the pivot with (c)** if B4 passes and you accept bottle-by-neck and mug-by-rim only.
- **Replace with the parallel jaw** if B5 fails on the glass or mug, which I expect. B1 picks the pinion.
- **Buy nothing beyond rods and screws** until B1–B3 are in.