# Full test set, ORCA hand on our forearm (D37, 2026-12-29)

`python3 -m rnd.orca_reach` (≈ 2 min), `python3 -m rnd.orca_loads` (≈ 1–2 min); model `rnd/orca_twin.py`. Hand mass 1.30 kg in the load tests. **All calculated; nothing printed or measured.** Pass marks are the gripper arm's.

| Test | Result | Verdict |
|---|---|---|
| Reach: floor, low rack, table from above, shelves 1.2 / 1.4 m | 100 % of points | pass |
| Reach: washer / dryer drum from the front | 95 % (gripper 100 %) | pass |
| Reach: table / counter at 45°, grip 8 cm up; from the side, 10 cm up | 100 / 100 / 92 % | pass |
| Reach: low objects at an angle or from the side (grip 3–5 cm up) | 54 / 42 % | use a from-above grasp (100 %) |
| Hook, forearm level | hook height 0.3–0.6 m everywhere tried, 0.7 m partly, none at 0.85 m+ | **limit** |
| Tipping, 16 cases (rnd/tip.py) | 16 / 16, worst reserve 33 mm (need 30) | pass, thin |
| Tipping, bags on the hooks (up to 6.5 kg each, or one only) | reserve ≥ 112 mm | pass |
| 20 lb basket, floor pick, 0.40–0.50 m out | 1.16–1.50 × the rule | pass |
| 20 lb basket, carry | 1.16 / 1.15 / 1.00 at 0.35 / 0.40 / 0.45 m; handles at 0.80 m 0.95–0.97; on a bed 0.50 m out 0.89 | **marginal**: hold it within 0.40 m and low |
| Basket onto a 0.90 m washer | no pose | fail, as with the gripper |
| Heat, arm joints, worst 1 kg pose held | nominal 43–89 °C (limit 100) | pass |
| Heat, shoulder roll in the worst corner (35 °C room) | 137 °C steady, limit after ≈ 7 min (gripper 115 °C) | **software time limit** |
| Heat, roll motor, 1 kg / 2.5 kg | 41 / 66 °C, worst corner 56 / 97 | pass |
| Hand blocked, elbow at peak torque (110 N at the fingers) | forearm 4.0 MPa, peak 6.4 (limit 12) | pass |
| Side bump, 60 N at the fingers | 3.2 MPa, peak 5.5 | pass (our part; ORCA's own parts not analysed) |
| Self-collision, 6000 random poses | 11 % (gripper 24 %); own arm 0 | pass; planner needed, as before |
| Droop, 1 kg straight out | 9–11 mm, 1.9–2.3 mm after gravity correction (targets 6 and 2; gripper 5.9 / 1.2) | **miss** |

## What has to change
1. **Print ORCA's motor housing (`ForeArmStructure`) in PETG, not PLA.** Servo cases reach about 48 °C (firm grip), 63 °C (maximum grip) and 88 °C (maximum grip, fans half blocked); PLA softens at 55–60. ORCA's makers report 5 h of open-close cycling (about 3,500 cycles) without any motor reaching their 70 °C cut-off (arXiv 2606.14561, seen through a search summary), but that is not a held grip.
2. **The fans are needed.** Without them the box reaches ≈ 58 °C idle. Software must watch servo temperature and relax the hand at 65 °C.
3. **Limit the wrist servo.** Stalled, the HLS3950M would pull ≈ 540 N on the 6 mm belt (published ratings 26–120 N). Cap it at ≈ 19 % of stall torque: 1.3 × what 1 kg needs, ≈ 105 N.
4. **Shoulder roll:** limit a 1 kg hold straight out sideways to ≈ 5 min.
5. **Wrist sensor worth adding:** most of the extra droop is stretch in ORCA's wrist belt, which its servo cannot see. A magnetic angle sensor on the wrist axis would remove it.

## Weak points of these tests
- Servo heat uses reseller data (they disagree on resistance and rated current), and airflow is an ESTIMATE.
- Belt stretch (0.10 % per 10 N, one or two spans pulling) and ORCA's plastic flex (1 mm) are ESTIMATES, so the droop is ± 30 % or so.
- ORCA is modelled as boxes. In the reach comparison both arms must clear the table by 5 mm; the gripper scores low there partly because its hull is coarse, so don't read those rows as "ORCA is better".
- Whether ORCA's fingers can hold 4.5 kg each on a basket handle is not published in anything we could read.
- Not tested: falls, tendon wear, cable bending at the roll joint, strap retention, belt strength, layer strength of real prints.

## Re-run 2026-12-29 (real motor, ±90° roll)
Loads, heat, collisions, tipping, basket and flex re-run on the changed forearm: no result moved from pass to miss. Local stress peak with the hand blocked 6.4 → 9.8 MPa (limit 12); basket carry at 0.35 m 1.16 → 1.09. Reach re-run at ±75, 90 and 105°: no loss at ±90.
