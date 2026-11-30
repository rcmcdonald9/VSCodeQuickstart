## W46a findings (2026-11-30; full re-run W46b): ZMP fail rule, basket set-down gap, fetch/can/shelf regression since W29b

**Result (the "W46a re-run" table above).** Nominal 7/21 (W45a 8/21), Monte Carlo on the nominal passes: basket (b) 33/50
(W45a 29), vacuum 11 (10), fetch 47 (41), can 47 (39), floor 35 (30), kitchen 7 (8), shelf 17 (14). That is 197/350
against W45a's 183/400 (171/350 on the same 7 configurations); the W45a total includes vacuum/pushpull's 12/50, which failed nominally here (§4; W47a fixed it: MC 13/50, so the table's totals now read nominal 8/21, MC 210/400; one of its
trials, seed 1004, fails the ZMP rule at −11 mm). **No run, nominal or
MC, failed the new ZMP rule.** The worst passing margins (octagon / diamond, mm) are basket (b) 60 / 46, vacuum 100 / 63,
fetch 124 / 86, can 127 / 87, floor 130 / 100, kitchen 133 / 97 and shelf 121 / 90. No passing trial has a negative margin.

**1. ZMP fail rule (lead decision).** A run fails with "tipping (ZMP outside)" when its minimum ZMP margin is < 0 on the octagon
or the diamond. The margin is as before: one sample every 10 steps, the first 5 samples skipped. The rule is checked after the
supervisor and furniture rules. The object wrench in each ZMP sample is now the mean over every physics step since the last
sample. That is the impulse over the same window the COM finite difference spans. Before, it was the instantaneous contact
at the sample, so its reading of contact bursts was random (W45a findings). The window's peak-force step is kept as a
diagnostic (`zmp_dia_peak_mm`, MC `zmp_peak`). Kitchen nominal now reads 133 / 98 (W45a 123 / 95). The only W45a passes
with a negative margin were basket (b) trials (−86 mm, seed 1035). Rule 15 below fixes their cause, so the rule costs no
passes.

**2. Basket (b) set-down gap.** Seed 1035: on the way down the lift sank to 0.59 m, and the upper arms passed 10–17 mm over
the basket's near top corners even nominally. The planner's held box is 20 mm short at each end and is dropped at the release.
The basket then landed 15–20 mm nearer the robot than the hands (the hooks slide along the bars), so upper_r pressed on the
corner: ≈ 160 N for 0.5 s, ZMP −86 mm. Planner rule 15 (`Basket.elbows_over_rim`): before lowering, the basket is modelled as
its 4 walls, and the near and far walls are 20 mm wider. The lift's lower bound is raised to the lowest lift at which the 4 cm,
set-down, hooks-down and hooks-in poses all clear (≈ 0.62 m). It costs $0 and changes no hardware. Full run: MC 33/50
(W45a 29, W29b 32), worst passing diamond 46 mm (W45a −86). The 17 failures are all before the set-down: grasp 10, the
supervisor's workspace rule 6, arm–load 1.

**3. Fetch/can/shelf regression since W29b: the D20 arm's collision geometry.** A bisect (MC 50 on each tree) puts the
whole drop at the D20 merge (5cfe0bb: fetch 46 → 41, can 47 → 40, shelf 20 → 13). Swapping motors and masses on the same tree
changes nothing. The cause is the D20 hull set (W35a, covers included):
- upper_housing 18 mm longer and 7 mm wider;
- upper_elbow_cart 30 mm taller;
- torso_pitchmod 25 mm further inboard and 18 mm taller.

This is a real geometry effect. It fails runs in four ways:
- upper_r × counter_top on the fetch place IK;
- upper_r on the table top in the raise to carry (≈ 70 N, a pitch fault);
- torso × upper_r self-collision on the shelf pull-out;
- more upper_r × shelf_b3 and upper_l × shelf_b2 clearance failures.

Planner rules 16–18 ($0) work around it:
- (16) the fetch counter place is pre-checked and the base backs off 2–4 cm, and the raise to carry is planned 15 mm clear;
- (17) the shelf pull-out falls back to the base on self-collision;
- (18) poses whose every solution collides are retried with the lift held higher.

Full run: fetch 47, can 47 (W29b 46, 47). Their remaining failures are W29b's own: 2 wpitch faults and 1 outcome in each.
Shelf is 17 (W29b 20, W45a 14). It still fails upper_r × shelf_b3 / upper_l × shelf_b2 clearance (9) and reach (19). That is
the larger D20 upper arm at the 1.40 m board; see the remaining-failures table.

**4. Regression found in the full run: vacuum/pushpull fails nominally under the D20 default.** fe4776e made tasks with no
motor set run BASELINE (D20 masses and motors on the D20 hulls) instead of the GIM6010/D20-hull hybrid. On the old planner W46a
saw identical outcomes per seed for fetch, can and shelf, but that check never covered the vacuum. Now vacuum/pushpull fails
nominally with a supervisor fault: wpitch_l tracking error 48° > 20° in "lane 4: pull", a latched stop, at 40 % coverage. The
ZMP minimum is 19 / 10 mm, in lane 3. W46b isolated it on the W46a tree, nominal: with `motors="gim6010"` it passes (coverage
92 %), with the default it fails. So the cause is the D20 motor and mass set, not rules 15–18. Vacuum/as is not affected (MC 11/50,
W45a 10). **Fixed by W47a (below).**

**W47a: cause and fix (planner rule 19, $0).** The 48° is a consequence, not the wrist's own limit. Nominal, D20 against
GIM6010 on the same tree:
- Same IK branch: identical joint references through every lane (wpitch_l −66.5°). Lane 1's pushes are the same on both sets
  (wpitch_l ≤ 4.7 N·m, elbow_l lag 10.5°).
- At the end of a push the compliant arms (kp 60 N·m/rad) hold the head's drag as a preload: elbow_l ≈ 10° (≈ 10 N·m),
  wpitch_l ≈ 4° (3.7 N·m). In 'lane 1: pull' under D20 that preload sprang back at once, 1.7 s into the reversal: elbow_l
  7.9° → 2.0° in 0.16 s, the left hand's force on the wand 23 N → 0, and the wand came ≈ 70 mm out of the left jaws (grip
  point [13, −11, −10] → [−78, −12, −80] mm in the hand frame). On GIM6010 the same preload unloads smoothly over ≈ 1.4 s
  and the grip point stays within 1 mm. The heavier D20 arm only moves where the release falls; both sets carry it.
- With the wand loose in the jaws the left wrist carries the push on a longer lever: wpitch_l sits at its 7.0 N·m peak
  (DM-J4310: 3 N·m rated, 7 N·m peak) through the pushes of lanes 2–4, lags 13°, 7°, then 33–38° in lane 4, and reads 48°
  in 'lane 4: pull'. So it is not a wrist-pitch rating limit: with the grip intact the demand is 4.7 N·m peak (0.67 of
  peak, 1.56 × rated; 14 s over rated in 102 s, winding 41 °C), the same as GIM6010 and vacuum/as. No hardware change.
- Not a slower pull: a pull ≥ 8 s long (the whole segment) still lost the grip in lane 2 (32°).

Rule 19 (`Vacuum.PULL_EASE`, push + pull strokes only): each pull starts with a 5 cm ease-off over 2 s (peak 0.05 m/s), then
the rest of the pull as before. The preload unloads before the head's drag reverses. Nominal under D20: pass, coverage 93 %,
worst tracking 10.6° (elbow_l, lane 1 push), wpitch_l 4.7 N·m peak; GIM6010 the same; cycle 101.7 s. MC (W47a, 50 trials):
pushpull **13/50** (W45a 12, W29b 13 on the hybrid): supervisor 19 (wroll_r 15, wpitch_l 4 in a pull), outcome 13, reach 4,
ZMP 1 (seed 1004, −11 mm diamond in a lane-1 push, not a pull). Worst passing diamond 70 mm. Vacuum/as is unchanged
(push-only strokes don't run the rule): MC 11/50 with the same failures. No other task's code path changes (`Run.drive`
gains `T_min`, default 0); vacuum/under still fails nominally at the grasp reach, before any stroke.

## W45a findings (2026-11-30): the kitchen ZMP drop after W44a

**What dropped, and where.** After W44a moved the elbow motor into the upper arm, kitchen/as's minimum ZMP margin fell
from 92 / 57 mm (octagon / diamond) to 66 / 21 mm. The 66 / 21 is **one 20 ms sample** at t 38.51 s in *over the slot:
pre-grasp*, the transfer with the plate from the carry pose down to 156 mm above the dishwasher slot. Both its neighbours
read 146 / 110 or more. In that move the **held plate's rim scrapes the dishwasher top** (dw_top: 1.5 s, ≤ 39 N) **and the tub front** (dw_tub: 0.7 s,
≤ 50 N), in 3–4-step contact bursts. The ZMP adds the object contact forces at the sampled instant, so the reading of
that chatter is random. On the pre-W44a tree the **same scrape** is there (same forces, same times), but the samples
missed its peaks: that segment read 112 / 72. After W44a one sample landed on a 50 N peak. **So the drop was a contact event that had always been there,
not the mass model and not a planner or controller profile transient.**

**Why the plate scraped.** The planner held the Ø270 plate as its inscribed square (half-size R/√2 = 95 mm; W25a). The
outer 40 mm of the rim was never checked against the furniture. On the transfer the hand turns from the 45° pick to the
vertical place, and the rim swung into the tub face and under the dishwasher top. The run still passed, because only
robot–furniture contact fails a run, not held-object–furniture contact.

**The pre-W44a minimum (92 / 57) was a measurement artifact.** It was the first sample of *open the jaw to the object*.
`_log` samples every 10 steps within a segment, so the sample spacing across a segment boundary is 1–10 steps, but the
COM finite differences divided by a fixed 10 steps. The base was still creeping (0.056 m/s) at the end of the drive, and
the 14 ms gap read as a velocity drop: a false deceleration spike.

**Fixes ($0, task planner and measurement only; no hardware, masses or pass rules changed).**
1. The kitchen plate is held as the disc it is: a cylinder obstacle (r 135 mm, 15 mm thick) on every path check
   (`runner.hold_object(shape="cyl")`, a second mocap shape in `robot.Kin`). The transfer is now planned around the dishwasher top
   and tub, and the nominal run has no plate–furniture contact before the descent into the rack.
2. The ZMP finite differences use the true sample spacing.
3. The JSON now records where each run's minimum falls (`zmp_at`) and each Monte Carlo trial's margins.

**Result.** Kitchen nominal **123 / 95 mm** (W44a 66 / 21; pre-W44a 92 / 57). The minimum is now *pinch the rim*, the
hand pressing the plate onto the dish rack's base: a real, static load. Fix 2 also raises other tasks' nominal minima
that had been set by segment-boundary artifacts: fetch 88 → 125 mm (diamond), floor 88 → 109, vacuum 36 → 74, vacuum
'under' 3 → 113. Basket, shelf and the cloth tasks are unchanged.

**Monte Carlo (the full run, the first since W29b).**
- Nominal 8 / 21 configurations pass before and after (pre-W44a tree, dce3ee7: 7 / 21).
- Monte Carlo successes: W29b 215 / 400, pre-W44a 173 (vacuum push+pull was not run there: its nominal failed),
  W44a 186, **W45a 183**.
- Kitchen: W29b 14, pre-W44a 9, W44a 11, **W45a 8 / 50**. The 3 trials lost (seeds 1000, 1012, 1048) are not the scrape.
  With the disc the planner rejects their direct transfer (the real clearance was under the 4 mm rule) and takes a via
  path. The plate then reaches the slot 4 mm further off and lands on a tine. The kitchen's Monte Carlo is limited by the
  slot fit (± 6.7 mm for the 15 mm plate): ≈ 5° of plate tilt in the pinch (± 12 mm at the bottom edge), or a 7–10 mm y
  offset. The run-to-run spread of 8–14 / 50 sits inside that coin-flip band.
- W45a tried W28b's suggested $0 fix, a wrist-camera y correction on the slot before the descent: +1 / 50 (2 gained, 1 lost
  to reach at the slot bottom). It was not kept; plate tilt is the larger term.
- The fetch, can and shelf drops since W29b (46 → 41, 47 → 39, 20 → 14) were already in the pre-W44a tree. They come from
  the W30a–W43 changes, not from W44a or W45a, and were not caught because the Monte Carlo had not been re-run.

**Worst margins in passing trials (W45a).**
- Kitchen: 98 mm on the diamond (all trials 49).
- Fetch: 86; floor: 101; shelf: 64; vacuum: 26.
- **Basket (b) floor by the bed: −86 mm on the diamond (−34 on the octagon) in a passing trial (seed 1035).** The tree before W45a gives the same
  value. In *hooks down* / *hooks in* the right upper arm presses on the basket at ≈ 160 N (137 N up, 69 N back on the
  robot) for ≈ 0.5 s, and the ZMP leaves the support polygon backwards.
- The run passes because arm–object contact is recorded (`ocontacts`) but is not a failure criterion.
- This is a planner gap in the basket fallback, an arm–load contact that the path check's 10 mm load box does not catch
  under pose noise. It is a watch item for the next basket work, not part of this fix.
- The negative "all trials" values for the vacuum (−288 / −673 mm) are supervisor-fault trials, which are simulation
  blow-ups that already fail.


**Bottom line (W28b, 2026-11-29).** With the drawn rack1 hand, **5 of the 8 use cases run end to end as designed** (W25a: 4):
fetch, floor pickup, **kitchen** (new: the hook lip is off the pinch face), high shelf and stick vacuum. Robustness rose
where the jaw was the limit: **fetch 17 → 46/50**, and the **Ø66 can now fits** (110 mm opening; 47/50, W25a ✗); the
kitchen runs at 14/50 (W25a ✗; its no-hook study 7/50). Where reach was the limit nothing changed much (floor 30 →
31/50, shelf 16 → 20/50): l_hand is unchanged. The vacuum passes under W25b's pole rule (push-only strokes) only with a
new closed loop on the floor head and 5 lanes, and less robustly than W25a's push + pull: **MC 12/50** (W25a 32/50; W28b 10), 116 s. **Still failing as designed: the laundry basket (the elbows
at the rim when the basket is raised to bed height, as in W25a) and both cloth folds (geometry + open-loop cloth, as W25a).**
The basket's $0 fallback, **(b) set it on the floor by the bed** (with the base-stopped set-down box (a)), passes
nominally and 32/50 in the Monte Carlo with W29a's lip (W28b's lip: 30/50). Tipping and heat limit nothing. **The wrists do, in two places**: the vacuum (pitch 4.7 N·m peak / 2.1 p90 against
3 rated, roll 1.5 / 0.9 against 0.98, nominal) and W25a's tilted basket posture (3.2 N·m), now replaced by a vertical hand.

## What changed the results (W28b findings)

**R1. The parallel jaw fixes the grasp failures, not the reach ones.** Fetch's W25a failures were the Ø40 can creeping out
of the V-jaw's tip corners (22/50) and the hook foot brushing the table (11/50); on rack1's parallel pads both are gone
(W29b re-run 46/50: 3 tracking faults in the 45° reach, 1 placement; W28b 45). The Ø66 can (W25a: the 44 mm root could not take it) runs
47/50 (W28b 45). The kitchen passes as designed because the 15 mm plate is now pinched on the pads, not on the D21 foot's end face.
Floor and shelf stay reach-limited (the top-down floor reach has ≈ 1 cm to spare at the lift's bottom; the 1.45 m shelf
grasp is at the edge of reach): the rack1 fingertips are where today's are (l_hand 0.156).

**R2. The basket with rack1's hook lip: four geometric facts the sim found.**
- *Only 5 mm of lip under the bar.* The lip stands 9 mm proud of the finger back, but the first 4 mm are the hook plate the
  bar's face rests on, so 5 mm of the 12 mm bar is supported (W25a's foot: 9 mm, and the jaw clamped the bar onto it). The
  jaw cannot clamp the bar (the bar is behind the fixed finger), so the carry is hook-only. With the hand outside the end
  wall the two hands drifted apart over the carry in the Monte Carlo and the bar walked off a lip while being lowered; inside
  the wall the same drift presses the plates onto the bars (self-centring), so the inside grip is the rule.
- *The hands ride 10 mm lower on the basket.* The lip's top is 2 mm under the grasp point; the D21 foot's was 12 mm. For
  the same basket height the arms are 10 mm lower, which is W25a's whole margin at the raise: **lift + mast +0.10 m, which
  passed in W25a (MC 8/50), now fails narrowly** (the upper arm 1–2 mm from the basket, against the planner's 10 mm load
  clearance).
- *W25a's 20° tilt along the bar overloads the wrist pitch.* The hand's roll is ≈ 90° here, so that tilt is a pitch: it
  swings the lip ≈ 55 mm off the wrist-pitch axis, 3.2 N·m with 4.5 kg per hand (over the 3 N·m rating). Hands vertical:
  0.5 N·m (the rule now).
- *The camera side has to stay up.* The camera's cheeks stand 4 mm past the hook plate; tilted the other way, the right
  hand's cheek landed on the bar top and the hook stopped 13 mm short. The ramped capture check caught it before the 9 kg
  came off the floor (that is what it is for).

**R2b. W29a's hook lip (the W29b re-run).** The lip is now a 13.5 mm seat past the plate (the 12 mm bar sits on it whole)
with a 2 mm up-stand at its end, its seat at z −159 (3 mm under the grasp point; W28b's top −158). Run with the lip patched
in (W29a) and again here: (1) the lip's height does not move the raise: with the seat anywhere in z −154 … −164 the upper
arm's clearance to the basket at the raise to bed height is the same to the millimetre, because the arm meets the basket's
near face side-on, not its rim from above, so neither raising nor lowering the lip helps the elbows (the "10 mm lower"
fact above costs nothing there); (2) the floor-by-bed fallback goes 30 → **32/50**: the lip-caused capture refusals are
gone, and the 10 grasp failures left are one hand stopping ≈ 40 mm high and ≈ 6° tilted short of its bar (the same seeds
fail with W28b's lip: reach on that side, not the lip); (3) the wrists pitched 10° toward the centre ((c) tilt-in) now
pass the capture check (the up-stand holds the sloped bar) and fail later, at the raise (−10 mm), like the others;
(4) kitchen 14/50 and floor 31/50 are unchanged with the longer lip (20 mm proud of the finger). The planner's approach and
release offsets behind the lip grow by 0.011 m (the up-stand would land on the bar going down and catch it coming up).

**R3. The basket options, $0 first (table below).** (a) The base-stopped set-down box x ≤ 0.50 m passes the tip re-check
(worst 39 mm base stopped; 20 mm if the base moved: so the supervisor refuses it while moving and holds the base at 0),
and the ramped capture check works (it re-seats a hook that is not carrying its share), but neither moves the elbows at
the raise, so (a) alone still fails there. (c) No $0 posture clears the rim: abducting the shoulders even 4° leaves no IK
for a vertical hand (the wrist pitch is at its 107° limit already), tilting the wrists toward the centre slopes the lip
(W28b: the capture check failed; W29a's up-stand holds it, and the raise then fails at −10 mm), tilting them the other way still meets the rim (2 mm), W25a's tilt along the bar overloads the
wrist (R2). **(b) the floor by the bed** passes nominally and 32/50 in the Monte Carlo (W28b's lip 30/50, R2b): carried at x 0.45 the basket would land on the base front, so it is
pushed back out to x 0.496 in the set-down box (a) before it is lowered; a guarded landing (step down until the hooks
unload or the hands stop on the support, then the feed-forward to ¼ and 0) replaced W25a's lowering on the full
feed-forward, which in noisy trials faulted at 28° when the basket landed early; the basket's far side is set 6 cm from the
bed (at 3 cm it swung into the bed's side). Lift +0.10 m: the comparison above (fails narrowly).

**R4. The vacuum under W25b's pole rule.** Across the jaw, side posture, push-only (pulls only 'under', which this arm cannot
reach at the vacuum: W25a, re-checked: still no IK). Push-only with W25a's open-loop lanes covered 70–84 %: the head swivels
on its neck and drifts 3–10 cm sideways on a push, and lags a sideways shift. Closing the loop on the head camera (aim each
lane on the head, steer the push at each quarter, push on to the patch's far end, lift the head 3 cm for the shifts) and
5 lanes × 0.15 m gives 91 % nominal, at 116 s (W25a 75 s). But it is not robust (MC 12/50, W28b 10: coverage 16, tracking faults
18, mostly the wrist roll, reach 4) and it loads the wrists: steering the base sideways while the head drags puts 4–4.7 N·m
on the wand hand's wrist pitch (3 rated) and lifting the whole 2.6 kg tool by its handle 1.3–1.5 N·m on the handle hand's
roll (0.98 rated: rack1's grasp sits 10–19 mm off the roll axis, W25b). Push + pull in the side posture (W25a's design,
against the rule) with the same loop: nominal ✓ at 96 s, MC 13/50 (W28b 14; coverage 16, faults 17, reach 4), the same wrist loads. W25a's open
loop on the pivot jaw gave 32/50; on rack1 the same open loop covers only 78 % nominal (the wand sits differently in the
parallel jaw and the head drifts more), so the vacuum lost robustness with the new hand, not only with the pole rule. The vacuum's cheapest next step is a gentler steering gain and no head
lift (the return dragged, not cleaning), or W25c's pole adapter so the 'under' posture is reachable; both are $0 planner /
printed changes, not run here.

**R5. Wrist torque (table below).** Fetch, floor, kitchen, shelf: wrist pitch p90 0.4–1.6 N·m, roll p90 ≤ 0.14 N·m; peaks
above the 3 N·m pitch rating appear only as brief contact transients in some passing trials (fetch 8/45, shelf 4/20; the
J4310's peak is 7 N·m). The basket fallback: p90 0.3–0.5 N·m, but transients of 4–5 N·m at the floor landing in 19/30
passing trials (the feed-forward stepping down as the floor takes the weight: a smoother ramp is the fix). The vacuum is the
one task over both ratings in steady running (R4). W25b's pole rule holds as far as it goes: no pole is held along the hand
axis anywhere, and the roll stays ≤ 0.33 N·m in every non-pole task.

**R6. People near (rules unchanged).** Every task phase has the hands outside PERSON_WS (x ≤ 0.35, z ≤ 0.60) almost all the
time: the tasks are not done inside the person box, so each approach within 3.5 m pauses the task outright. In a typical
two-adult home (≈ 20 approaches an hour, ≈ 15 s each, ESTIMATE) the rigid tasks lose 2–11 s per run (7–14 %); in a busy room
(60 an hour, 30 s) 56–76 %. The basket is the outlier: its carry needs nobody within 9.5 m (SW-T7), which in a typical home
adds minutes per run (table below). The owner's question stays: accept the pauses, or a slower "arms-in" mode that lets
some phases continue with a person near.

## Remaining failures: cause and cheapest next fix

| Task | Still fails | Cause | Cheapest next fix | Cost | Design change? |
|---|---|---|---|---|---|
| Laundry basket onto the bed | as designed, (a), (c), lift +0.10 m | the upper arm meets the basket's near face side-on at the raise to bed height (the lip's height makes no difference: R2b) | (b) as the task definition ($0, passes); else the lift +0.10 m with a posture change, not the lip | $0 / lift ≲ $15 | owner (task definition) / lift |
| Basket, any carry | fixed (W29a) | W28b: 5 mm of lip under the 12 mm bar, no stop at its end | done: 13.5 mm seat + 2 mm up-stand, captured under a 20 % side load (gripper_rack.md) | $0 print | — |
| Basket on the floor by the bed (b) | MC 33/50 (W46a; W45a 29) | one hand stops ≈ 40 mm high, 6° tilted, short of its bar (10: reach on that side, the same seeds with W28b's lip), the hands 5–7 mm past the 0.45 box face lowering from the carry (6), the load clearance at the lift (2) | re-square the base on the wrist cameras' bar fix before the hooks go down; plan the carry 1 cm inside the box face | $0 | no |
| Kitchen | MC 7/50 (W46a; W45a 8, W29b 14, W44a 11) | the plate lands on a tine: the slot is ±6.7 mm for the 15 mm plate; W45a's trials: ≈ 5° plate tilt in the pinch (±12 mm at the bottom edge) or a 7–10 mm y offset; the base next to the open door, reach from behind the door | a firmer plate hold against tilt (pinch torsion); W45a tried the wrist-camera y fix on the slot before the descent: +1/50 only (2 gained, 1 lost to reach at the slot), not kept; a side approach past the door | $0 | no |
| Floor, shelf | MC 35, 17/50 (W46a; W29b 31, 20) | reach at the lift's bottom / the 1.45 m shelf | a tilted floor grasp; the lift +0.10 m for the shelf | $0 / lift | lift: yes |
| Shelf vs W29b (−3, D20 geometry) | MC 17/50 (W29b 20) | the D20 upper arm (18 mm longer, 7 mm wider housing; 30 mm taller elbow cart) at the 1.40 m board: upper_r × shelf_b3 clearance (1010, 1016, 1024, 1038, 1045, 1049), upper_l × shelf_b2 with the base offsets not reachable (1004) | the reach-in pre-grasp with the lift scan (rule 18), or a lower approach (W46a next step 1, not tried) | $0 | no |
| Vacuum push-pull (D20) | fixed (W47a): nominal ✅, MC 13/50 (W45a 12 on the GIM6010/D20-hull hybrid) | W46a: the push preload in the compliant arms sprang back at the pull's reversal, the wand came out of the left jaws and wpitch_l saturated (7 N·m) on the longer lever: 48° in 'lane 4: pull'. The rest: wroll_r tracking (15), coverage (13) as W45a | done: rule 19, a 5 cm / 2 s ease-off before each pull; the remainder as the vacuum row ('under' reach) | $0 | no |
| Vacuum | MC 11/50 (W46a) | coverage on the push-only lanes; time ×1.5 | the closed head loop is in; 'under' reach (a pole adapter, W25c) would allow pulls again | $0 | no |
| Towel, T-shirt | as W25a | the upper arm on the table laying the far half; the hem 0.62 m out; open-loop cloth | 12(d): closed-loop cloth (drag toward the robot, re-grasp), then the lift | $0 + the lift | the lift: yes |
