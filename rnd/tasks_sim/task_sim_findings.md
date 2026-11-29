
**Bottom line.** As designed today, **2 of the 8 use cases run end to end** in simulation (fetch of a ≤ 45 mm object to a
counter, floor pickup of a TV remote), and both are fragile under realistic noise. **Three more pass with a $0 software /
planner change or with the D21 hook foot removed** (vacuum, shelf, and the floor pickup without the hook), and **the laundry
basket passes with the lift and mast 0.10 m taller plus a load-box rule change**. **The dishwasher load and both folding
tasks fail even with the cheap fixes tried**; their root cause is the same as the basket's: the shoulder cannot get high
enough above a 0.55–0.90 m work surface. Torque, thermal and tipping are **not** what limits any task (with one
caveat on the wrist pitch, F6). The limits are geometric: **shoulder height, the gripper's jaws (opening and the D21
hook foot), and the supervisor's load box**.

## Failures and root causes

**F1. The shoulder is too low for work on and over furniture (basket, kitchen, towel, T-shirt, counter depth).** The lift
tops out with the shoulder axis at 1.05 m, only 0.15 m above a counter, 0.30 m above a table and 0.50 m above a bed. To
put the hand on or over the surface at any depth the forearm has to come down from the elbow, and the elbow ends up at or
below the surface: on the basket rim (the handles stop at 0.74–0.77 m with the hands down; a 0.55 m bed needs 0.83 m for
the basket bottom to clear the mattress edge), on the dishwasher's lower-rack front, on the table top beyond ≈ 0.3 m
(towel far edge), and on the counter edge (placements only ≈ 8 cm deep). `rnd/twin.py`'s reach study did not see this:
its targets are points in free space, without the furniture or the carried object. Measured here: with the base 2 cm off a
table, a 30° pinch at the table surface reaches 0.44 m in (0.32 m with the base 13 cm off); the hand-down hook grasp at
x ≤ 0.45 m tops out at handles 0.75 / 0.77 m (0.80 / 0.82 m at x 0.50, outside the load box). +0.10 m of lift fixes the
basket (nominal pass, D20 and default motors); +0.20 m does not rescue the towel or T-shirt folds (F5).

**F2. The D21 hook foot is always in the way.** The rigid foot under the fixed fingertip (9 mm proud of the fixed face,
8 mm deep, added for the basket) is permanent in the CAD. In the side grasp of a box (shelf) it lands on the box's face and
the fingers never close on it (as designed: the box is pushed 2–4 cm back and stays on the shelf; without the foot the
same script passes); on release it hooks behind round objects and drags them back with the hand (fetch: fixed by a
12 mm sidestep before withdrawing, a planner rule); on the floor it is the lowest point of the hand, so a 22 mm remote can
only be clamped against the foot's 8 mm end face (it works, nominally); in a cloth pinch it holds the fin-ray tip 8 mm off
the table (no pinch with the foot, see the towel row).

**F3. Gripper opening.** Measured from the hand CAD, the moving jaw opened to −40° leaves **44 mm at the finger root and
60–70 mm at the fingertips** (a pivoting SO-100-style jaw, not a parallel one). A Ø66 drink can (fetch variant) is knocked
over by the jaw on the approach. Objects up to ≈ 45 mm are held normally; 45–60 mm only near the fingertips (the round
object is squeezed toward the open end of the V; the fin-ray's wrapping, not modelled, would help). Most cups, mugs,
glasses, jars, cans and fruit are 65–85 mm across: they need a rim, handle or neck grasp. This sits with W23a's hand study.

**F4. The supervisor's load box sets the reach with anything over 1 kg (vacuum, basket).** With more than LOAD_KG declared,
LOAD_WS keeps the hands at x ≤ 0.45 m and z ≤ 0.80 m (sized for tipping with the basket). A stick vacuum declares ≈ 1.75 kg
in the hands, so both hands must be within 0.45 m: the 1.1 m stick then stands steeply with its handheld unit at the torso,
and the right hand cannot reach the handle (fails). The vacuum's weight is mostly on the floor head and the tipping case
is small: a "floor-supported tool" box at x ≤ 0.65 m makes it pass (coverage ≥ 85 %, head flat on the floor 100 % of the
time, nominally). The same box (z ≤ 0.80) is the second blocker for the bed (needs 0.83–0.85).

**F5. Cloth folding: reach first, then open-loop control.** As designed the towel's first fold fails on reach (F1). With
the lift raised +0.10 / +0.20 m the motion completes (pinch both near corners, lift, carry over, lay down) but the
scripted fold drags the towel across the table instead of folding it: one welded node per corner, no cloth-state
feedback, no re-grasp. That part is a limit of this simulation's scripted pinch, not a finding about the hardware. The
T-shirt (68 × 80 cm laid flat) needs its hem carried 0.62 m away from the robot for the first fold, 0.12 m beyond the
reach even with +0.20 m of lift: an adult T-shirt cannot be folded from one side of a table by this arm; it would need a
different fold sequence (dragging the shirt toward the robot, or working from both sides of the table) which was not tried.

**F6. Torque and thermal are not the limit, with two caveats.** Shoulder pitch and elbow: the basket needs `allow_peak` on
the default motors for the whole carry (pitch / elbow above rated for ≈ 24–32 s, 0.81 of peak) but only ≈ 4 s on D20;
winding rises stay ≤ 9 K on every task (rnd/thermal.py model). **Wrist pitch (DM-J4310, 3 / 7 N·m):** at the basket set-down
with the 20°-tilted hook grasp it reaches 0.97 of peak (6.8 N·m), and large joint-space transfers at the supervisor's full
1.5 rad/s slew saturate it briefly and lag ≈ 19° (TRACK_FAULT is 20°): slow such transfers to ≈ 1 rad/s (a planner rule,
$0). The lift uses ≤ 35 % of its peak; the base and casters stay under their caps.

**F7. Tipping is fine.** Minimum dynamic ZMP margin to the locked-caster octagon ≥ 57 mm on every run (basket 62 mm, the
shelf at full reach 57 mm); to the wheels-only diamond ≥ 19 mm (only relevant with the casters released, which the
supervisor allows only with empty hands and parked arms).

**F8. Robustness under noise is low, and mostly for kinematic reasons.** Monte Carlo (pose ±3 cm / ±10°, mass ±20 %,
friction ×0.75–1.1, base ±2 cm / 2°, joint zeros σ 0.2°, perception σ 10 / 3 mm): basket (+0.10 m lift) 19/50 (12 refused
at the lift because the basket started within 1 cm of the base; 19 set down tilted on the mattress edge: the 0.45 m
load-box limit leaves the basket overhanging the bed edge by ≈ 45 mm), fetch 11/50 (the 40 mm object topples in the
45° grasp near its top; 6 hand-on-table contacts at the table edge), shelf (no hook) 20/50 (the 1.45 m grasp is at the
edge of reach), floor pickup 31/50 (15 top-down floor reaches fail by 5–16 mm: the hand reaches the floor with ≈ 1 cm
to spare at the lift's bottom; 4 remotes not captured on the hook foot), vacuum (wide box) 1/50 (21 grasps out of reach
with the shared lift; of the trials that vacuumed, about half kept 77–85 % coverage against the 85 % criterion as the
swivelling head wanders between lanes, and about half lost the vacuum from the hands under the mass / friction noise:
the grasp on a Ø30 handle with feed-forward set for the nominal weight is not secure enough). Many of these are fixable by a better planner (re-position the base, back off a basket that is too close,
grasp lower), but the low margins themselves are a design fact: several tasks only work inside a few centimetres of
the workspace boundary.

## People in the room (supervisor rules, not simulated as motion)

With a person **approaching within 3.5 m** (SW-T6) the supervisor confines the hands to x 0.10–0.35 m, z 0.20–0.60 m and
the base to 0.1 m/s, 0.1 m/s²: **every task above pauses** (none of their working poses is inside that box: tables,
counters, shelves and the bed are above 0.60 m, the floor is below 0.20 m). With a person **within 1.5 m** the arm also
slows to 0.75 rad/s and V_HAND_PN (0.35 m/s empty). With **more than 2.5 kg in the hands** (the basket) the base does not
move unless perception reports nobody within 9.5 m (SW-T7, D28). So in a home with people moving about, the robot's
working time is the time nobody is within 3.5 m. This is by design (A10 / R17); it is a product question for the owner,
not a hardware gap.

## Design implications (prioritised; cheapest adequate fix first; none implemented)

1. **Planner rules ($0, software):** slow large joint transfers to ≈ 1 rad/s (wrist pitch saturation, F6); sidestep
   12 mm before withdrawing (hook drag, F2); back the base off before lifting a basket that sits within 2 cm of it;
   re-position the holonomic base on a failed reach instead of aborting; counter placements ≤ 8 cm deep until F1 is
   resolved. Needed for any of the tasks to be robust; costs nothing.
2. **Supervisor load box ($0, software, needs a tip re-check):** a "floor-supported tool" mode (x ≤ 0.65 m when the
   object's weight is mostly on the floor: the vacuum) and z ≤ 0.85 m for the basket's bed set-down. Both change
   rnd/tip.py's load cases (the basket COM rises ≈ 5 cm); run tip.py before adopting. Fixes the vacuum (F4) and half of the
   bed problem.
3. **The D21 hook foot (owner decision; ≈ $0–2, printed):** a permanent foot costs ordinary grasps (shelf, release drag,
   cloth). Options, cheapest first: a clip-on hook fitted for laundry (a person fits it: R2d is not autonomous then), a
   spring-loaded fold-away foot that the bar pushes out (printed + one spring), or a grasp that does not need the foot
   (hands under the basket's side rims: not simulated). Rule 4 applies: ask whether R2d's hands-down hook grasp is worth
   what it costs the other tasks.
4. **Lift travel +0.10 m (hardware; mast and belt length, ≈ +0.15 kg ESTIMATE, overall height 1.29 → 1.39 m):** the
   only change simulated that makes the basket-to-bed task pass, and it eases every surface task (F1). It must be checked
   against R5 (doors, carry), R3 (the 10 kg carry pieces), the stow study, tip with the arms high, and the head camera's
   view. Do not adopt on this evidence alone: first run tasks_sim with the planner rules (1) and the load box (2), and
   re-run the towel / kitchen with a better fold and rack strategy; if they still fail on F1, the lift is the fix.
5. **Gripper opening (W23a decides):** ≥ 70–80 mm at the root would cover most cups, cans and jars by the body; until
   then the planner grasps rims, handles and necks. Not a cost item from this study.
6. **Not needed by this study:** bigger shoulder / elbow motors (D20 helps the basket's peak margin but the default set
   passes it on `allow_peak`), more ballast or caster changes (tip margin ≥ 57 mm everywhere).

## Object fit (gripper 44 mm root / 60–70 mm tips, measured from rnd/parts/hand.py)

| Object (typical size) | Grasp | Fits? |
|---|---|---|
| TV remote 45 × 22 mm, phone 75 × 8 mm, book 30 mm, toy block 40 mm, banana 35 mm, pen | across the thin side | ✅ |
| Basket rim bar 12 mm, vacuum handle Ø30, wand Ø32, plate rim 15 mm, mug handle, bowl rim | rim / bar | ✅ |
| 250 ml slim can Ø53, 500 ml bottle Ø65 | body, fingertips only | ⚠️ tips only (squeezed out of the V) |
| 355 ml can Ø66, mug / glass Ø75–85, jar Ø75, apple Ø75, cereal box 70 mm | body | ❌ (rim, neck or handle only) |
| Towel / T-shirt corner | pinch | ✅ in the simple model; ❌ with the D21 foot |

## Scorecard row (proposed for the lead)

| Metric | Value | Target |
|---|---|---|
| Task simulation (RND_PLAN §1 rule 7b; docs/rnd/task_sim.md) | 2 / 8 use cases end to end as designed; 5 / 8 with $0 rules + hook removed + lift +0.10 m; robustness 22–40 % under noise | 8 / 8, robust |
