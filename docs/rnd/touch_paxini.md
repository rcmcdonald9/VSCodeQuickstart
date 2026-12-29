# Off-the-shelf touch sensor in the ORCA fingertips (D37, 2026-12-29)

Now preferred over our own module ([touch_tip.md](touch_tip.md)), subject to the owner's OK to buy. Holder CAD: `rnd/parts/touch_paxini.py`.

![Finger, thumb, finger apart](img/touch_paxini.png)

*Black: ORCA's touch finger part (© ORCA Dexterity, CC BY 4.0). Orange: our holder. Blue: PaXini PX-6AX GEN3 DP-S2015-Elite (maker's shape).*

**Sensor (maker's manual):** 20 × 15 × 10 mm, 52 three-axis points, 0–25 N press, ±10 N slide, 0.1 N smallest force, 83 Hz, 3–5 V, 150 mA, 4 × M1.4 × 2 mm deep, 8-wire plug (DF53-8S-0.6H).

| Fit check (against ORCA's STEP parts and the maker's STEP file) | Finger (index / middle / ring) | Thumb |
|---|---|---|
| Overlap: sensor or holder with ORCA's part, sensor with holder | 0 | 0 |
| Holder thickness under the sensor's screws (2.3 needed) | 3.8 mm | 2.7 mm |
| Sensor stands proud of ORCA's plain skin | 2.5–3.3 mm | 1.9–3.2 mm |
| Fingertip longer than ORCA's part | about 2 mm | about 4 mm |
| Nearest ORCA screw to a sensor screw, sideways (centres; 2.05 needed) | 2.9 mm | 2.5 mm |

**Assembly:** sensor onto the holder from behind (4 × M1.4 × 3), plug in the cable, holder into the finger (ORCA's 4 × M1.4). ORCA's screws may enter the holder by at most **2.5 mm**; longer ones could reach the thumb sensor. Print the holders in PETG at 0.12 mm layers or finer.

**Reading it:** the bus protocol is published. Three address pins give 6 usable addresses, so several sensors can share one bus and a small microcontroller may be able to replace the $201 board. Not tried. The manual does not say how many sensors the $56 serial board reads at once.

## Not done
- Cable: 8 wires per finger through ORCA's cable slots (four were assumed for our own module), bending life at the joints, whether the plug passes the slots.
- Whether the thicker fingertips still let the hand make a full fist or pinch very thin things (fingernail-style).
- Grip of the sensor's surface; pinky version; the sensor has not been handled, only its published files.
