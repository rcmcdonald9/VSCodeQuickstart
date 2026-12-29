# Touch module for the ORCA fingertips (D37, first pass, 2026-12-29)

**2026-12-29: fallback only.** An off-the-shelf sensor fits the same bay and is now preferred: [touch_paxini.md](touch_paxini.md).

CAD `rnd/parts/touch_tip.py`, checks `python3 -m rnd.touch_tip <orcahand_hardware clone>` (about 45 s; touch_tip.json).

![Touch module, assembled and apart](img/touch_tip.png)

*Black: ORCA's touch finger part (© ORCA Dexterity, CC BY 4.0). Orange carrier, green sensor board, magnet, silicone pad: ours.*

ORCA's touch hand has an open bay in each last finger part for a bought sensor. Our module bolts into the same bay with the same 4 × M1.4 screws, so **no ORCA part changes**. One version fits index, middle and ring; the thumb has its own. The pinky is not done.

| Check | Finger | Thumb |
|---|---|---|
| Overlap with ORCA's part | 0 (0.04 mm at the tightest spot: may need filing) | 0 (0.14 mm) |
| Pad travel per newton, press / slide | 0.10 / 0.19 mm | 0.12 / 0.25 mm |
| Signal per newton, press / slide | 1.6 / 1.5 mT | 1.9 / 2.0 mT |
| Useful range (1.2 mm of travel) | about 12 N | about 10 N |

- **Resolution:** sensor noise alone (0.005 mT, ESTIMATE) is about 0.003 N. Silicone creep and hysteresis will dominate; expect about 0.05–0.1 N (ESTIMATE).
- **Cross-talk:** another fingertip's magnet 13 mm away (a pinch) adds about 0.5 mT, or 0.3 N of false reading; 20 mm away about 0.1 N. It needs correcting in software, because joint angles are known.
- **What it senses:** one 3-axis force per fingertip. Not where on the pad the contact is, which ORCA's module does sense.
- Silicone stiffness 0.25 MPa is an ESTIMATE; every force figure scales with it.

## Parts for three fingertips (ESTIMATE, about $120 for the first set)
Custom 10 × 14 mm boards with one MLX90393 each (batch of 5–10, about $60); shop breakout boards are too wide (15 mm or more). Skin-safe Shore 10A silicone, Ø3 × 1 N42 magnets, 36–38 AWG silicone wire, a small USB microcontroller in ORCA's forearm. All three sensors share one 4-wire bus with address pins.

## Build advice
Print ORCA's **touch** finger, thumb and palm parts from the start. Without electronics the carrier and a plain silicone pad work as an ordinary grippy fingertip, and the finger parts need not be reprinted later.

## Not done
- The board layout.
- The wire route: ORCA's touch parts have cable slots through the finger and palm, but our four wires have not been routed or checked for bending life.
- Pinky version; calibration and slip-detection software.
- Real pad tests: glue-free silicone anchors, wear, creep.
