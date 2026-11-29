# Fable prompt: hand design guidance (W23a, one prompt, owner-approved 2026-11-28)

Status: written by the W23a engineer; this session has no Agent tool, so the lead runs it and sends the answer back.
The answer (or a faithful summary) and what was adopted or rejected go in docs/rnd/hand_study.md §7.

---

You are reviewing the gripper of a low-cost home robot. Please give concrete design guidance. I am not asking you to
pick a design blindly; I want the failure modes I'm missing and the simulations or bench tests that would decide.

## The robot and its constraints
- Two 6-DoF arms (0.30 + 0.28 m links, hand 0.156 m from the wrist-pitch axis to the grasp point) on a mobile base,
  shoulder height 0.35–1.05 m. Wrist pitch: a Damiao DM-J4310 (3 N·m rated, 7 peak; output-bearing rating unpublished).
  Wrist roll and gripper: Feetech STS3215 12 V serial-bus servos (345:1, 2.94 N·m stall, 0.98 N·m rated, 2.7 A stall,
  55 g, ≈ $20).
- Cost rule from the owner: no cost or parts added without a demonstrated need; the cheapest adequate fix first
  (software, procedure, printed geometry, then purchased parts); prefer a cheap bench test over designing around an
  estimate. Robot BOM is over its $5,500 target already.
- Safety: hands are force-limited in software (≤ 140 N transient, ISO/TS 15066 style); the gripper itself is allowed to
  pinch, but jaw force and speed near people matter. Servo power is cut by a contactor at e-stop.

## Tasks and per-task requirements (my derivation; SF 2 on friction, ± 8 mm approach clearance per side)
| Object / task | Opening | Mass | μ | Grip normal force needed | Fingertip need |
|---|---|---|---|---|---|
| Sock on the floor; towel edge / T-shirt on a table (fold the laundry, owner use case) | ≈ 20 mm | 0.05–0.4 kg | 0.7 | 1–6 N | tips ≤ 2 mm thick that meet at the support surface |
| Fork/spoon flat on a table (3 × 22 mm) | ≈ 20 | 0.05 | 0.5 | 1 N | same |
| Plate rim in a rack (3 mm) | ≈ 20 | 0.55 | 0.4 | 14 N | tips that meet |
| Mug by the rim wall (5 mm), one finger inside | ≈ 20 | 0.35 | 0.5 | 7 N to swing-hang, ≈ 41 N to hold level | ≤ 4 mm finger |
| Mug body Ø82, glass Ø75 (wet) | ≈ 95–100 | 0.25–0.35 | 0.4–0.5 | 6–7 N | – |
| 1 L bottle (1.1 kg) by the neck Ø30 / body Ø85 | 46 / 101 | 1.1 | 0.5 | 22 N | – |
| TV remote flat (48 × 22) | 64 | 0.15 | 0.6 | 3 N | contact ≤ 10 mm above the table |
| Shoe by the heel counter (6 mm wall) | ≈ 22 | 0.45 | 0.6 | 7 N to hang | ≤ 5 mm finger |
| Drawer bar Ø12 at 30 mm stand-off, 30 N pull | 28 | – | 0.6 | 50 N by friction, ≈ 0 if a finger hooks behind the bar | finger behind the bar |
| Door lever Ø18: push down ≈ 20 N, pull the door ≈ 25 N | 34 | – | 0.6 | 42 N by friction | – |
| Stick vacuum, 2.5 kg, both hands (owner use case), handle Ø36 + wand Ø32, push/pull ≈ 25 N | 52 | 1.25 per hand | 0.6 | ≈ 59 N per hand by friction | – |
| 20 lb laundry basket from the floor, both hands, hand-hold slots in the ends | slot wall ≈ 4 mm | 4.5 kg per hand × 1.5 dynamic | – | hook carries ≈ 67 N; jaw only retains | rigid hook ≥ 8 mm deep |

## The current gripper (CAD; not yet built)
SO-100-style: a fixed jaw plus a moving jaw on the STS3215 horn. The servo lies on its side under the gripper base; the
shaft is only **44.6 mm above the fixed fingertip** and 45 mm to the side of the fixed contact face. Both fingers are
TPU 95A fin-ray triangles (moving: 19.6 mm long × 18 deep; fixed: 37 × 18), 28 mm wide, a magnetic tactile pad in the
fixed finger, a wrist camera and palm ToF beside the fixed jaw. A rigid PETG-CF hook foot (8 mm thick) under the fixed
fingertip reaches 9 mm toward the moving jaw (for the basket slots), and two hook rails run up behind the fixed finger.

What a CAD collision sweep and a 2-D section found:
1. Jaw range −94° (open) … **+45.4° (the moving jaw's mount plate hits the servo sleeve)**. At that limit the fingers
   are still **10.1 mm apart**; the moving fingertip's arc (r 44.8 mm about the shaft) never reaches the fixed face
   lower than 16 mm above the fixed tip. Thinnest possible pinch: 11 mm (at 16 mm above the tip); 31 mm at 2 mm above it.
2. The hook foot is the lowest point, 8 mm under the fin-ray tips, and sits under the fixed face: top-down, any object
   within 9 mm of the fixed face lands on the foot. The pinch point is ≥ 23 mm above a table at any wrist tilt.
3. Largest cylinder ≈ Ø70 (past ≈ Ø60 the jaw faces open downward, a wedge that ejects the object unless μ > 0.4–0.8);
   Ø82 mug / Ø85 bottle do not fit.
4. Force at the pad: 22–39 N at rated torque (lever 25–45 mm), 66–118 N at stall; thermally (ESTIMATE ≈ 20 K/W, 4.4 Ω)
   the servo can hold ≈ 0.57 N·m continuously, i.e. 13–16 N. LeRobot caps the SO-101 gripper at 50 % torque/current
   against burnout.
5. A linear 2-D frame model of the fin-ray fingers: the moving finger is effectively rigid (18–24 N/mm at mid-face),
   the fixed one 3.5–5 N/mm; neither shows the fin-ray wrap at this size.

MuJoCo grasp trials (top-down, ± 8 mm / ± 8° pose noise, 20 trials per cell; contact model is soft-rigid, cloth is a
2-D flex grid without bending stiffness): the current gripper fails the cloth pinch, fork, plate rim, mug rim and the
large cylinders, works on the bottle neck (≈ 60 %), the remote (≈ 85 %) and the two-handed vacuum hold; the drawer pull
works only because the hook foot catches behind the bar.

## Candidates I am comparing (cost = added vs today's gripper, ESTIMATE)
- (c) Same servo and fixed finger; a cranked moving finger whose face lands on the fixed face at 44° (inside today's
  range), 1.5–2 mm steel nails on both tips, hook moved off the finger (clip-on). ≈ $3, ≈ +15 g. Sim: cloth pinch
  works with the wrist pitched 25° (so the 71 mm jaw arc stays ≈ tangent to the table); fails the flat fork (thin edge
  squeezed out by inclined faces) and drops a Ø36 handle (faces 57° apart at that opening: wedge ejection).
- (a) Parallel jaw: two 70 mm tapered fingers (2.5 mm tips, grip tape) on Ø6 rods, rack and pinion on the same STS3215
  (8 mm pinion: 30 N at 0.24 N·m, so it holds without overheating), 0–100 mm. Precedent: Robonine SO-ARM parallel
  gripper (84 mm, ≈ $62 BOM). ≈ +$25, ≈ +35 g, fingertips ≈ 6 mm lower (longer hand lever on the wrist).
- (b) As (a) with UMI-style TPU fin-ray fingers. ≈ +$27.
- Not pursued: DM-J4310-driven jaws ($125+, 300 g at the wrist), multi-finger hands (LEAP ≈ $2k, AmazingHand ≈ $200 but
  weak), Robotiq 2F-85 (≈ $5k, 0.9 kg).
Benchmark: every published cloth-folding/dish result I found (ALOHA 2: 27.9 N, parallel, flexible CF-nylon fingers;
UMI: TPU fin-ray parallel on a WSG-50; SpeedFolding: YuMi parallel with printed teeth and a sponge mat; π0: ARX/Trossen
parallel) uses parallel jaws with thin tips that meet.

## What I'd like from you
1. Is my reading of the pivot geometry right, and is there a $0 printed fix of the pivoting layout (finger shape, shaft
   position, tilt strategy) that handles both thin flat items on a table and Ø30–Ø85 objects, or does the arc make that
   a losing game? What does the SO-100 community actually do for cloth and cutlery?
2. For the parallel option on an STS3215: rack-and-pinion vs lead screw vs cam/linkage for a home robot (back-drivability
   at e-stop, holding force without heat, speed, dirt, backlash, part count). What pinion size and force cap would you
   choose, and how would you keep the fingertips thin (≤ 2 mm) yet stiff enough for a 1.1 kg bottle?
3. Fingertip and pad details for cloth from a table: nails, teeth, chamfers, a sponge-mat-free strategy, how thin, what
   material; and how to keep the D21 basket hook (67 N per hand) without spoiling the pinch.
4. Failure modes I'm missing: e.g. wrist load from a longer/heavier gripper, out-of-plane twist on fin-ray fingers,
   wear of grip tape, cable routing through the jaw, pinch hazard of a parallel jaw near people, camera occlusion.
5. The smallest set of simulations and bench tests (with pass/fail numbers) that would decide keep / modify / replace
   before anything is bought.
