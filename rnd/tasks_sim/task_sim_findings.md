
**Bottom line (W25a, 2026-11-29).** With the $0 planner rules and the two load-box modes, **4 of the 8 use cases now run
end to end as designed** (W23b: 2): fetch, floor pickup, **high shelf** and **stick vacuum** pass nominally and under
noise (Monte Carlo 17, 30, 16 and 32 of 50). A fifth, the kitchen, passes as soon as the D21 hook foot is off the
fingertip (12(b)).
**Still failing as designed: the laundry basket (geometry: shoulder height), the kitchen (the hook foot) and both cloth
folds (geometry + open-loop cloth).** The rules were made stricter, not looser: a tracking error past TRACK_FAULT now fails
a run, and carried objects are checked against the furniture. Robustness rose for fetch (11 → 17/50), the vacuum (1 → 32/50,
on a different configuration: the floor_tool mode is now the design) and stayed level for the floor pickup (31 → 30/50)
and the shelf (W23b ran its MC without the hook: 20 → 18/50 without, 16/50 with). Torque, heat and tipping still limit
nothing, with the people-near rules unchanged; one new tip finding came out of the planner work (W2 below).

## What changed the results (W25a findings)

**W1. W23b's wrist-pitch "lag" near TRACK_FAULT was a collision, not slew.** Slowing large transfers to 1 rad/s (the rule
asked for) changed nothing on its own. Logging the contacts showed the hand or the carried object hitting furniture between
the planner's 4 path samples per leg: on the fetch reach the D21 hook foot clipped the table edge (7 N·m at the wrist pitch,
its peak, 18° lag); on the shelf transfer the box hit the 1.40 m and 0.80 m boards (25°, over TRACK_FAULT: the real
supervisor would have latched a stop, which W23b did not count). Denser path checks (every 0.04 rad), the carried object as
an obstacle and re-localizing against the furniture after each drive brought the nominal tracking error to ≤ 4° on every
rigid task except the basket set-down (15° with the lift variant) and the vacuum (8°). Planner fragility, fixed.

**W2. A tip hazard the quasi-static check cannot see: pushing a load that is resting on furniture.** Sliding the released
basket further onto the bed with the hands (tried, to recover the overhang the load box leaves) jams the hooks under the
bar: the robot takes ≈ 300 N back and 280 N up at hand height, a dynamic ZMP metres outside the octagon (it would tip
backwards). The same mechanism, smaller, appeared at the set-down when the pick was made 1–2 cm further out (0.51–0.52 m):
a 0.2 s spike of 170 N up / 100 N back on the hands. Rejected the push; the set-down now hands the weight to the mattress in
steps. Rule for any future planner: never drive the arms into a load resting on furniture without force control.

**W3. Re-localizing is what the noise model was missing.** W23b planned furniture clearances from the base's open-loop
belief (σ 2 cm) while measuring objects relative to the robot. A head-camera fix on the furniture after each drive (σ 1 cm /
1°, ESTIMATE as HEAD_SIGMA) removed most hand–table contacts; the remaining faults on fetch (11/50 supervisor faults: the
hand or hook brushing the table in the reach) are at that 1 cm.

## Remaining failures: cause, planner or geometry, cheapest next fix

| Task | Still fails | Cause | Planner or geometry | Cheapest next fix | Cost | Design change? |
|---|---|---|---|---|---|---|
| Laundry basket | as designed (both motor sets) | the elbows reach the basket rim at handles ≈ 0.77 m; a 0.55 m bed needs 0.83 m (F1) | geometry | lift + mast +0.10 m (W25a: nominal pass, MC 8/50) | ≈ +0.15 kg, a longer mast extrusion and belt (ESTIMATE ≲ $15) | **yes: owner / lead** (12(c), R5 door, R3 pieces, stow, tip with the arms high). Or rule 4: put the basket on the floor by the bed |
| Basket, lift +0.10 m | MC 8/50 | elbow within 10 mm of the rim reaching out over the bed (15), hook capture faults (8: the 9 kg arrives on a hook not seated), the load box face (x 0.45) leaves the basket 4.5–6 cm over the mattress edge | geometry margin + planner (capture check) | a set-down box x ≤ 0.50 m **only with the base stopped** (tip: 50 mm at 9.07 kg, 43 mm at 10 kg; 24 mm with braking, so never while moving), and a ramped hook-load capture check | $0 (supervisor rule + planner) | no (software); needs the lift first |
| Kitchen | as designed: plate swings out of the pinch | the 15 mm plate is pinched on the D21 hook foot's 8 mm end face, not the fin-ray face (F2) | geometry (hook) | hook foot off the fingertip (12(b), W23a) | $0–2 printed | **yes: owner / lead** with the gripper decision |
| Kitchen, no hook | MC 7/50 | the slot plan at the edge of reach from behind the open door (15), the base next to the door (9), the plate landing on a tine / the next slot (16: ±1 cm localization vs 32 mm tine pitch) | mostly geometry (reach over the door), partly planner | wrist-camera fix on the slot before the descent (as the other tasks) and a side approach past the door | $0 | no |
| Fetch | MC 17/50 (32/50 without the hook) | the Ø40 can held at 45° only at the fingertip corners (the hook's end face, or the fin-ray tip without it) creeps out in ≈ 10 s of carry (22); hand brushes the table at the 1 cm localization (11) | gripper (rigid V-jaw: 44 mm root, line contact at the tip) | W23a's gripper (parallel or conforming fingers, hook off the tip); planner: 1 cm more hand clearance at tables | $0 planner; gripper per W23a | gripper: **yes (W23a)** |
| Floor pickup | MC 30/50 | the top-down floor reach has ≈ 1 cm to spare at the lift's bottom (14 reach failures, no base position helps) | geometry | grasp tilted along the object (TILT, not yet tuned) or a lower lift bottom | $0 / hardware | lift bottom: yes |
| High shelf | MC 16/50 (18 no hook, 31 lift +0.10) | the 1.45 m grasp is at the edge of reach (25 reach failures even with 8 base positions) | geometry (shoulder height) | lift +0.10 m (same change as the basket) | as the basket | yes |
| Stick vacuum | MC 32/50 (39/50 no hook) | lost from a hand (8), coverage < 85 % as the swivel head wanders (7), reach (3) | gripper (8) + planner (open-loop lanes) | W23a's jaw for the hold; close the loop on the head position between lanes | $0 planner; gripper per W23a | gripper: yes (W23a) |
| Towel, T-shirt | as designed and with lift +0.10 / +0.20 | the elbow on the table top laying the far half; the T-shirt's hem 0.62 m out; open-loop cloth | geometry + planner | 12(d): closed-loop cloth (drag toward the robot, re-grasp), then the lift | $0 + the lift | the lift: yes |

**Planner fragility vs geometry.** Fixed by planner rules in W25a: the vacuum (load-box mode, shared-lift planning, wrist
camera, stroke overshoot), the shelf (base re-positioning and base pull-out), the hidden collisions (W1), the basket's
base proximity and bed-edge drift. Left that a better planner could still fix: the vacuum's coverage, fetch's table
clearance, the kitchen's slot landing, the basket's hook capture. **Geometry (needs a design decision):** shoulder height
(basket, shelf reach, cloth, the kitchen from behind the door), the hook foot on the fingertip (kitchen, fetch, cloth) and
the jaw shape (fetch), the lift's bottom (floor). The order of 12(b) → 12(c) stands: the hook (cheap, printed) helps
three tasks; the lift helps the basket, the shelf and the cloth.

## Stick vacuum: the W25c pole rules (docs/rnd/pole_adapter.md), with and without

Run on the whole robot (the hand study used a compliant 6-DoF stand-in with no reach limits and no arm collisions):

| Vacuum configuration | Nominal | Monte Carlo (50) | Failures | Cycle (s) | Wrist pitch peak / rms (N·m, worst hand) |
|---|---|---|---|---|---|
| W23b: floor-supported box, side posture, push + pull | ✅ | 1/50 | reach 21 (shared lift), coverage + the vacuum slipping out 28 | 60 | — |
| **W25a as designed: floor_tool mode, side posture, push + pull** | ✅ | **32/50** | the vacuum lost from a hand (8), coverage < 85 % with both hands on (7), reach (3) | 75 | 2.5 / 0.48 |
| + push-only strokes, head lifted 3 cm for the return | ✅ | 20/50 | lost from a hand (7), coverage 64–82 % (20: only the pushes clean, the trailing swivel head leaves the lane ends), reach (3) | 80 | 2.5 / 0.46 |
| (study) without the D21 hook foot | ✅ | 39/50 | lost from a hand (6), coverage (2), reach (3) | 74 | — |
| + 'under' posture, both hands (from above) | ❌ reach | — | the lower (wand) hand cannot reach the pole 'under' anywhere: closest 90 mm / 39° (the upper 23 mm / 11°), from all 7 base positions | — | — |
| 'under' on the upper handle only (from below) | ❌ reach | — | the approach line to the handle runs out of reach (closest 9 mm) | — | — |

Reading. The W23b MC failures were not the grip: 21 were reach (fixed by planning both grasps on one shared lift height and
re-positioning the base) and the slips came from closing on the head camera's 10 mm estimate (fixed by the wrist-camera
rule). With those, the side posture still loses the vacuum from a hand in 8 of 50 trials (W23b: about half of its 28
outcome failures), and the wrist pitch stays at ≤ 0.83 of its rated 3 N·m (peak 2.5 N·m, rms 0.5): the grip, not the
wrist, is the residual limit, and it is W23a's (a parallel / conforming jaw). **The 'under' posture is not reachable by this arm at the vacuum pose** (pole_adapter.md
noted its reach was unchecked), so it is not adopted for the vacuum; it stays the rule for a pole the arm can reach from
above. **Push-only strokes are not adopted for the vacuum either:** removing the pull stroke cut the grip losses only from 8 to 7,
and it halves the cleaning strokes (20/50 against 32/50, +6 % cycle). They remain the right
rule for the mop (pole_adapter.md: its 71 N pull couple). The vacuum's remaining loss is coverage (open-loop lanes).

## Supervisor rule changes (sw/safety.py)

- **LOAD_MODES (6b.)**: "floor_tool" (x ≤ 0.65 m, ≤ 2.5 kg declared) and "basket" (z ≤ 0.85 m, ≤ 10 kg), declared with
  the payload by the task (`set_payload(kg, mode=…)`), ended by the next declaration without them, refused over max_kg;
  the accel cap, SW-T8 and the people boxes are unchanged. Tests: sw/test_s1.py 12b.
- **SW-T8** (coordinator, W24b base 3.09 kg): the 0.20 m/s band now ends at **2.5 kg** (was 6 kg); 2.5–10 kg 0.15 m/s.
  rnd/tip.py's snag section: 23/23 at the enforced caps, "= SW-T8". Its band edges were printed with `:.0f`, which showed
  2.5 kg as "2 kg"; now `:g`. The vacuum (1.75 kg declared) keeps 0.20 m/s; nothing in the task runs changed.

## People in the room (unchanged rules; an owner product question)

With a person approaching within 3.5 m (SW-T6) the hands must come into PERSON_WS (x ≤ 0.35, z ≤ 0.60) and the base to
0.1 m/s: every task above pauses, the two new modes included (PERSON_WS intersects them). With more than 2.5 kg the base
stops unless nobody is within 9.5 m (SW-T7). Measured for the owner: the basket held in the basket box with the base
stopped and a 30 N push at shoulder height has a reserve of −10 mm (today's box: −11 mm), so the stop-and-set-down rule is
what keeps it safe, not the box. A household with people moving about gets working time only when nobody is within 3.5 m;
whether that is acceptable, or a smaller "slow, arms-in" mode should let some tasks continue, is the owner's call (12(e)).

## Scorecard row (proposed for the lead)

| Metric | Value | Target |
|---|---|---|
| Task simulation (RND_PLAN §1 rule 7b; docs/rnd/task_sim.md) | W25a: 4 / 8 use cases end to end as designed (W23b 2 / 8); 5 / 8 with the hook foot off the fingertip; 6 / 8 adding the lift +0.10 m (basket); Monte Carlo 32–64 % on the passing tasks (fetch 34, floor 60, shelf 32, vacuum 64 %) | 8 / 8, robust |
