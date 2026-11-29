
**Bottom line (W28b, 2026-11-29).** With the drawn rack1 hand, **5 of the 8 use cases run end to end as designed** (W25a: 4):
fetch, floor pickup, **kitchen** (new: the hook lip is off the pinch face), high shelf and stick vacuum. Robustness rose
where the jaw was the limit: **fetch 17 → 45/50**, and the **Ø66 can now fits** (110 mm opening; 45/50, W25a ✗); the
kitchen runs at {KITCHEN}/50 (W25a ✗; its no-hook study 7/50). Where reach was the limit nothing changed much (floor 30 →
31/50, shelf 16 → 20/50): l_hand is unchanged. The vacuum passes under W25b's pole rule (push-only strokes) only with a
new closed loop on the floor head and 5 lanes: {VACUUM}. **Still failing as designed: the laundry basket (the elbows
at the rim when the basket is raised to bed height, as in W25a) and both cloth folds (geometry + open-loop cloth, as W25a).**
The basket's $0 fallback, **(b) set it on the floor by the bed** (with the base-stopped set-down box (a)), passes
{BFLOOR}. Torque, heat and tipping still limit nothing; the wrists stay within their ratings in the designed postures
(table below), but two postures were found that would not.

## What changed the results (W28b findings)

**R1. The parallel jaw fixes the grasp failures, not the reach ones.** Fetch's W25a failures were the Ø40 can creeping out
of the V-jaw's tip corners (22/50) and the hook foot brushing the table (11/50); on rack1's parallel pads both are gone
(45/50: 4 tracking faults in the 45° reach, 1 placement). The Ø66 can (W25a: the 44 mm root could not take it) runs
45/50. The kitchen passes as designed because the 15 mm plate is now pinched on the pads, not on the D21 foot's end face.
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

**R3. The basket options, $0 first (table below).** (a) The base-stopped set-down box x ≤ 0.50 m passes the tip re-check
(worst 39 mm base stopped; 20 mm if the base moved: so the supervisor refuses it while moving and holds the base at 0),
and the ramped capture check works (it re-seats a hook that is not carrying its share), but neither moves the elbows at
the raise, so (a) alone still fails there. (c) No $0 posture clears the rim: abducting the shoulders even 4° leaves no IK
for a vertical hand (the wrist pitch is at its 107° limit already), tilting the wrists toward the centre slopes the lip
(the capture check fails), tilting them the other way still meets the rim (2 mm), W25a's tilt along the bar overloads the
wrist (R2). **(b) the floor by the bed** passes {BFLOOR}: carried at x 0.45 the basket would land on the base front, so it is
pushed back out to x 0.496 in the set-down box (a) before it is lowered; a guarded landing (step down until the hooks
unload or the hands stop on the support, then the feed-forward to ¼ and 0) replaced W25a's lowering on the full
feed-forward, which in noisy trials faulted at 28° when the basket landed early; the basket's far side is set 6 cm from the
bed (at 3 cm it swung into the bed's side). Lift +0.10 m: the comparison above (fails narrowly).

**R4. The vacuum under W25b's pole rule.** Across the jaw, side posture, push-only (pulls only 'under', which this arm cannot
reach at the vacuum: W25a, re-checked). Push-only with W25a's open-loop lanes covered 70–84 %: the head swivels on its neck
and drifts 3–10 cm sideways on a push, and lags a sideways shift. Closing the loop on the head camera (aim each lane on the
head, steer the push at each quarter, push on to the patch's far end, lift the head for the shifts) and 5 lanes × 0.15 m
gives 91 % nominal; the cost is time: 116 s for the patch against W25a's 75 s (push + pull, 4 lanes). Push + pull in the side
posture (W25a's design, now against the rule) gives {PUSHPULL}.

**R5. Wrist torque (table below).** In every designed run the wrist pitch stays ≤ {WP_MAX} N·m peak (the basket's floor
landing and the kitchen) and the roll ≤ {WR_MAX} N·m; the roll exceeds 0.98 N·m only where W25b said it would: the vacuum
held in the side posture with pull strokes ({ROLL_PP}). With push-only strokes {ROLL_AS}.

**R6. People near (rules unchanged).** Every task phase has the hands outside PERSON_WS (x ≤ 0.35, z ≤ 0.60) almost all the
time: the tasks are not done inside the person box, so each approach within 3.5 m pauses the task outright. In a typical
two-adult home (≈ 20 approaches an hour, ≈ 15 s each, ESTIMATE) the rigid tasks lose 2–11 s per run (7–14 %); in a busy room
(60 an hour, 30 s) 56–76 %. The basket is the outlier: its carry needs nobody within 9.5 m (SW-T7), which in a typical home
adds minutes per run (table below). The owner's question stays: accept the pauses, or a slower "arms-in" mode that lets
some phases continue with a person near.

## Remaining failures: cause and cheapest next fix

| Task | Still fails | Cause | Cheapest next fix | Cost | Design change? |
|---|---|---|---|---|---|
| Laundry basket onto the bed | as designed, (a), (c), and now lift +0.10 m | the upper arm meets the basket at the raise to bed height; rack1's lip rides 10 mm higher on the hand than the D21 foot | (b) as the task definition ($0, passes); else lower the hook lip ≈ 10 mm (printed, the lip's underside at the tip line: the CAD owner's call; it must not reach under the pinch face) and the lift +0.10 m | $0 / $0 print / lift ≲ $15 | owner (task definition) / gripper CAD / lift |
| Basket, any carry | the 5 mm of lip under a 12 mm bar | the 4 mm hook plate takes 4 of the lip's 9 mm | lip 9 mm past the plate (13 mm proud) with a 2 mm up-stand at its end, so the bar cannot walk off | $0 print | gripper CAD (W25b owner) |
| Kitchen | MC {KITCHEN}/50 | the plate lands on a tine (±1 cm vs 32 mm pitch), the base next to the open door, reach from behind the door | wrist-camera fix on the slot before the descent; a side approach past the door | $0 | no |
| Floor, shelf | MC 31, 20/50 | reach at the lift's bottom / the 1.45 m shelf | a tilted floor grasp; the lift +0.10 m for the shelf | $0 / lift | lift: yes |
| Vacuum | MC {VACUUM_MC} | coverage on the push-only lanes; time ×1.5 | the closed head loop is in; 'under' reach (a pole adapter, W25c) would allow pulls again | $0 | no |
| Towel, T-shirt | as W25a | the upper arm on the table laying the far half; the hem 0.62 m out; open-loop cloth | 12(d): closed-loop cloth (drag toward the robot, re-grasp), then the lift | $0 + the lift | the lift: yes |
