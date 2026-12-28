# Printable dexterous hands: shortlist (D37, 2026-12-27)

Load numbers: `python -m rnd.hand_shortlist` → hand_shortlist.json. Hand data: makers' figures from GitHub repos (read) or web-search extracts (marked †; the paper and project sites are blocked from this session, so check those before buying).

| Hand | Joints / motors | Mass | Motors sit | Strength claimed | Files, licence | Cost |
|---|---|---|---|---|---|---|
| [ORCA v2.1](https://github.com/orcahand/orcahand_hardware) | 17 / 17, incl. 1 wrist; thumb abducts | 1.3 kg† whole, 330 mm† long | 16 in its forearm + 1 wrist | v1 paper via a third party†: 10.5 kg four fingers, 2 kg index finger (grip-tester at 600 mA; hold time unknown) | STEP, STL, Bambu 3MF; CC BY 4.0 | $3,500† built (Feetech); paper parts cost < 2,000 CHF† |
| [CRAFT](https://github.com/craft-hand/CRAFT-hand-3d-print-files) | 15 motors† (Dynamixel) | 0.8 kg† | outside the fingers† | 1.5 kg† (third party) | STL + Bambu profile; MIT | < $600† |
| [Aero Hand Open](https://github.com/Chestnut-Robotics/aero-hand-open) | 16 / 7 | 0.389 kg | not confirmed | 10–12 N per fingertip†, 18 kg jug held† | STEP + one-click print files; CC BY-NC-SA (non-commercial) | $314 kit |
| [Yeah Hand](https://github.com/opsobot/yeah-hand) | 15 / 5 × ST3215 | 0.65–0.75 kg | not stated | 8 kg lift, 5 kg grasp, 0.5 kg pinch | STL + Blender in releases; CERN-OHL-S | no total found |
| [AmazingHand](https://github.com/pollen-robotics/AmazingHand) | 8 / 8 × SCS0009, 4 fingers | 0.4 kg | in the hand | not stated; "not yet tested for long and complex prehensile tasks" | STL + STEP; CC BY 4.0 | < €200 |

Not shortlisted: RUKA-v2 (2-DOF wrist, motors in the forearm, ≈ $1.5k†; no v2 repo found on GitHub), Tendra (not built yet), DexHand V1 (dormant), LEAP (bulky, mass not found), SoftHand Model-W (no files found), MakerWorld / Thingiverse 9 g-servo hands (display strength).

## Our arm with each hand (route A: on today's tool plane)

Largest payload in the fingers that keeps the 1.5× motor rules and the wrist thermal limit; COM / grasp offsets are ESTIMATE. The hook column is kg per arm on a forearm hook 0.15 m from the elbow, forearm level, upper arm hanging (20 lb shared = 4.54).

| Hand | Finger payload, today's wrist motor | With DM-J4340 wrist | Forearm hook, per arm |
|---|---|---|---|
| Rack gripper | 1.03 kg | 1.15 | 6.5 kg |
| Aero | 0.61 | 0.91 | 6.0 |
| AmazingHand | 0.60 | 0.90 | 6.0 |
| Yeah Hand | 0.30 | 0.56 | 4.9 |
| CRAFT | 0.25 | 0.52 | 4.8 |
| ORCA, whole, on our wrist | 0 | 0.04 | 3.3 |

The hook also closes most of R2c's gap: the load moves from 0.25 m to ≤ 0.15 m. **Motor statics only**: the forearm's strength at the hook, reach to a basket, collisions and tipping are not checked.

## Route B: a hand that brings its own forearm (ORCA)

ORCA's forearm would replace our forearm, wrist-pitch motor and roll servo; the DM-J4310 moves to the elbow end as forearm roll. Hand calculation, all geometry ESTIMATE (1.3 kg, centre of mass 0.21 m and grasp 0.35 m from the elbow): with 1 kg in the fingers the elbow has 3.07× and the upper-arm yaw 1.50× (limit 1.5); a forearm hook at 0.15 m holds 6.8 kg per arm. Reach is ≈ 85 mm shorter than today; adding it back with an extension drops the yaw to 1.14× at 1 kg (1.54× at 0.5 kg).
Costs: a new forearm and elbow end, a rework of the wrist analyses, and one wrist axis fewer than an ideal wrist (ORCA has 1). ORCA's own wrist is not included and may be the real limit: its servo is listed at 1.9 N·m stall† (belt ratio unknown), while 1 kg at 0.10 m plus the hand (ESTIMATE 0.35 kg at 0.06 m) needs ≈ 1.2 N·m palm-level. Check before committing to route B.

**Superseded 2026-12-28:** the route B figures above are now measured from ORCA's CAD, and its wrist is not the limit feared here (27:42 belt, stronger servo in the same case): see [forearm_orca.md](forearm_orca.md).
