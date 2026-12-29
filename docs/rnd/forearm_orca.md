# Forearm for the ORCA hand (D37 route B, first pass, 2026-12-28)

CAD `rnd/parts/forearm_orca.py`, checks `python3 -m rnd.forearm_orca` (32 s; numbers in forearm_orca.json). The gripper arm stays the default; this module is separate and nothing else imports it yet.

![Forearm with the ORCA hand](img/forearm_orca.png)

*Our parts in orange and white. ORCA hand model © ORCA Dexterity, from its description repo (MIT).*

## What it is
- One printed part, 128 × 134 × 184 mm (ASA, near a motor; about 0.26 kg, ESTIMATE): elbow clamp as today, side plate, roll-motor housing, bag hook.
- The DM-J4310 that was the wrist-pitch motor turns the whole hand (forearm roll).
- One machined aluminium plate, Ø63 × 8, in place of ORCA's Franka plate, with ORCA's fixing holes. ORCA advises against printing it.
- ORCA v2.1 unchanged except the wrist servo.
- The carbon tube is gone: the link is only about 0.1 m long now.

## Results
| Check | Result | Target |
|---|---|---|
| Arm motors, 1 kg in the fingers, whole workspace, rated | pitch 1.77, roll 2.07, **yaw 1.58**, elbow 2.97 | 1.5 |
| Same with the hand at 1.30 kg instead of 1.13 | pitch 1.65, roll 1.97, **yaw 1.50**, elbow 2.82 | 1.5 |
| Hook, 112 mm from the elbow, per arm at 1.5× | 8.1 kg (1.30 kg hand) | 4.54 (20 lb shared) |
| Stress at 6.5 kg × 1.5: hook level / forearm hanging, load on the lip; hand + 1 kg × 1.5 | 0.5 / 0.9; 0.4 MPa over 99 % of the part, single corner peaks to 6.2 (blocked hand at elbow peak torque 4.0, peak 9.8) (solid model; the print is not solid) | 12 |
| Elbow fold | **120°** (10 mm clear); 150° today | – |
| Elbow to palm grasp | **386 mm**; 436 today | – |

ORCA's masses were weighed with Dynamixel motors (1.125 kg); the maker states 1.3 kg.

## Hook shape (2026-12-29)
22 mm lip (was 14) with a 6 mm inward turn, so a strap stays on with the forearm hanging straight down. Slot 24 mm, 18 at the turn, mouth 24 mm. No side walls: a strap runs across the slot and hangs down both sides, so walls would hold it out of the slot. It can only leave over the lip. Strap retention is by geometry only; not simulated or tested. With the arm rolled near 90° only friction and the lip keep it in.

## ORCA's wrist
Read from its CAD: 27T on the servo, 42T on the palm, 2 mm pitch, 6 mm belt. 1 kg at the palm, hand level, needs 1.05 N·m.

| Option | Continuous margin | Note |
|---|---|---|
| HLS3930M (as published) | 1.20× | 8.7 kg·cm rated |
| **HLS3950M** | **1.72×** | 12.5 kg·cm rated, same case size as listed; about $90–125, one shop sold out |
| DM-J4310 beside the wrist | 3 N·m, but arm yaw drops to 1.37× | Ø57 does not fit among the tendons; +0.45 kg ESTIMATE at the wrist |

Chosen: the servo swap. Open: the belt then carries about 79 N. Published working loads for this belt disagree (26 or 120 N at 6 mm; breaking about 516 N), so **the belt may be the weak point**. Test it before trusting 1 kg palm-level.

## Real motor, stops and cable (2026-12-29)
![Cable loop at −90, 0 and +90°](img/roll_cable.png)

- **Motor:** dimensions now from DAMIAO's own drawing and STEP (github.com/dmBots/DM-J4310-2EC @ db4e8cb). Our guesses were wrong: rear screws on Ø38 (we had 46), output screws on Ø27 (24), plugs 1–7 mm from the rear face (our window started at 4). Earlier files would not have fitted.
- **Roll range ±90°** (was ±120, an ESTIMATE). Same reach on all 12 tasks within the scatter of the test. Hard stop at ±95°: one M3 × 5 socket screw in a spare hole in the motor's front, in a groove in the plate. Clear at ±94, touching by ±98 (CAD).
- **Cable:** a U across the back of the can into the side slot of ORCA's Feetech back cover, 241 mm free, no ORCA part changed. Rod model (`rnd/roll_cable.py`), weight in six directions and three stiffnesses: tightest bend 24 mm, no contact with our part or the hand. It stands out up to 125 mm from the roll axis, about 70 mm past the hand's back, so **it can snag**: a stretch-fabric sleeve is planned, not modelled. Bundle stiffness and weight are ESTIMATEs.
- **Elbow ribbon:** the elbow spring's pockets and channel as on today's forearm, then a groove in the outer face and an 18 × 18 window into the web.
- **Plate:** ORCA's 2 × M5 on Ø34 left out (they face an open servo bay); that frees room for the motor's screws.
- **Print:** 140 × 184 × 134 mm, side plate on the bed, tree supports, 4 walls, 40 %. ASA, 247 g with supports, about 7 h (ESTIMATE). Files in `docs/print/forearm/`.

## Fingers with the bought sensors
- Fist: with the sensor the middle and index tips reach the palm at about 93 % of full closing (95 % bare). Index and thumb sensors can meet. (ORCA's description model; skins not included.)
- Wires: 8 thin wires bundle to about 1.8 mm (ESTIMATE). The narrowest passages in the finger segments are 2.3–3.0 mm, so the wires should pass; **the 6.6 mm wide plug (ESTIMATE from the 0.6 mm pitch) does not**. Thread bare wires and crimp after, or buy the cable with one open end. Knuckle parts, thumb base and palm: not settled by this check. Bending life at the joints unknown; a reseller quotes cable replacement at about 80 000 cycles.

## Not done
- Nothing printed or assembled yet.
- Snag sleeve over the cable loop; covers; wrist camera; wrist angle sensor.
- Fold check covers the bare upper arm, without its covers.
- DM-J4310 output bearing: no published rating found. The hand plus 1 kg puts about 3.7 N·m on it.
- ORCA's own printed parts are not analysed for strength.
