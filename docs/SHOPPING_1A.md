# Step 1a shopping list (for a shopping agent)

Source of truth: `docs/M1_BENCH_ARM.md` Step 1a. Budget **$844** (cap **$970** with 15 % contingency). Ship-to: the owner's address. Prices are December 2026 targets; you may pay up to +20 % on any one line if the total stays under $970.

## Rules for the agent

1. **Ask before paying** for anything over $100, and before any order that would push the total over $970.
2. Items marked **MUST MATCH** must match exactly. If the exact version is not available, stop and report back. Do not substitute.
3. Every other item can be substituted with an equivalent part that meets the spec written in the row.
4. **Skip** any tool the owner already has: the bench supply, dial indicators, magnetic bases, kitchen scale, luggage scale, laser pointer, and the 2 bench clamps (these are not bought; the owner keeps the ones they have). Confirm this list with the owner first.
5. Group the orders by store to save on shipping. Report back each store, its order number, the total, and the expected delivery date.

## A. Motors and electronics (MUST MATCH)

| # | Item | Qty | Target $ | Where | Must match |
|---|---|---|---|---|---|
| A1 | SteadyWin **GIM6010-8**, **24 V version with the SDC104 driver** | 1 | 90 | Try in this order: aifitlab.com ($90); openelab.io/products/steadywin-gim6010-8-robot-motor; Amazon B0DKF9P4TC. **Last resort:** roboticscenter.ai/store/product/steadywin-gim6010-8-planetary-reducer-servo-motor (backordered, about $135.53 shipped): **owner OK required.** | 24 V, SDC104 driver, CAN. **Not** the 48 V listing. Get the seller to confirm "24 V SDC104" in writing before paying. Exactly ONE. |
| A2 | Damiao **DM-J4310-2EC V1.1** | 1 | 150 | **Preferred:** store.foxtech.com/dm-j4310-2ec-v1-1-mit-driven-brushless-servo-joint-motor-with-dual-encoders-gear-reduction-for-robotic-arms/ ($120–129) if it is in stock. Then Robotics Center ($150); aifitlab.com/products/damiao-dm-j4310-2ec-v1-1-servo-motor (backordered); openelab.com/products/damiao-brushless-servo-dm-j4310 | "2EC" (dual encoder) and **V1.1**. The motor comes in one 24 V version: there is no voltage option to choose. |
| A3 | USB-CAN adapter, **candleLight / gs_usb firmware** (FYSETC UCAN, STM32F072), onboard 120 Ω termination with a jumper | 2 | 19 each | MatterHackers; FYSETC store; Amazon | Must enumerate as gs_usb on Linux (candleLight firmware). No adapters that need a vendor driver (no CANable "slcan-only", no PCAN clones). |
| A4 | Waveshare **2-CH CAN FD HAT**, isolated, 2 × MCP2518FD, **SKU 17075** | 1 | 46.99 | waveshare.com; thepihut.com/products/2-channel-isolated-can-fd-expansion-hat-for-raspberry-pi | SKU 17075 (isolated version). |
| A5 | Official Raspberry Pi 5 **Active Cooler** | 1 | 5 | Any Pi reseller (PiShop, CanaKit, The Pi Hut) | Official part for the Pi 5. |
| A6 | Bench power supply, adjustable **0–30 V / 10 A, CC/CV** | 1 | 65.71 | Newegg; Amazon | Has a constant-current limit (CC). At least 30 V and 10 A. *Skip if the owner has one.* |

## B. Rig stand (aluminium extrusion, see docs/M1_RIG.md §1)

| # | Item | Qty | Target $ | Spec |
|---|---|---|---|---|
| B1 | 40×40 aluminium profile, **B-type, slot 8**, **cut to length** | 2 × 900 mm, 2 × 172 mm, 2 × 469 mm (2.88 m in total) | 75 for all of B | Misumi, Motedis, 8020-compatible B-type sellers, or Amazon "4040 B-type slot 8 cut to length". |
| B2 | 40×80 profile, same system (B-type, slot 8) | 1 × 360 mm | in B | Crossbar. |
| B3 | Corner brackets for 40-series slot 8 | 10 | in B | Include their screws and T-nuts. |
| B4 | T-nuts M6 and M8 for slot 8, with matching screws | about 20 of each | in B | Drop-in or slide-in. |
| B5 | M8 core-bore screws (end connectors) for 40-series | 4 | in B | The profile ends must be tapped M8, or buy pre-tapped ends. |

## C. Metal stock and the machined part

| # | Item | Qty | Target $ | Spec / where |
|---|---|---|---|---|
| C1 | 6061-T6 plate **10 mm**, cut to **300 × 210 mm** | 1 | 38 for C1–C4 | OnlineMetals, Metals Depot, SendCutSend blank, or a local supplier. |
| C2 | 6061-T6 round bar **Ø65 mm**, 30 mm long | 1 | in C | Ø64 or larger is fine. |
| C3 | 6061-T6 plate **12 mm**, **60 × 270 mm** | 1 | in C | |
| C4 | 6061-T6 bar **50 × 40 mm**, 200 mm long | 1 | in C | |
| C5 | **Tilt mandrel**: a turned 6061-T6 part, made to the attached `tilt_mandrel.step` (Ø50 flange, Ø25 boss, Ø12 end) | 1 | ~80 landed (was 27: underestimated) | JLCCNC preliminary quote 2026-12-04: $53.21 + $25.51 shipping = $78.72 before tax, 6061-T6, standard tolerance, no finish. Also get PCBWay CNC and Xometry quotes and take the cheapest. **Up to $85 landed needs the owner's OK** (over the $60 rule). The STEP is a **blank flange with no bolt holes**: that is intended (the builder drills each motor's measured pattern), so do not ask the shop to add holes. Standard tolerance is fine: the 6001-2RS goes on the Ø12 end with Loctite 641/603 if it is loose. |
| C6 | **6001-2RS** deep-groove ball bearing (12 × 28 × 8) | 1 (buy 2) | in C5 | Any reputable brand. |
| C7 | 6061 flat bar **40 × 6 mm, 300 mm** long | 1 | 13 incl. C8 | |
| C8 | Digital luggage scale **50 kg, with peak hold** | 1 | in C7 | *Skip if the owner has one.* |

## D. Measuring and test tools (skip any the owner has)

| # | Item | Qty | Target $ | Spec |
|---|---|---|---|---|
| D1 | Dial indicator **0.01 mm resolution, 10 mm travel** | 2 | 46 for D1–D3 | Mitutoyo/Fowler/iGaging, or a generic one. |
| D2 | Magnetic base with an arm for the dial indicators | 2 | in D | |
| D3 | Steel flat bar **6 × 50 × 300 mm** (mild steel, it must be magnetic) | 1 | in D | |
| D4 | **Dial test indicator 0.002 mm** with a magnetic base | 1 | 25 | Lever-type test indicator. |
| D5 | Laser pointer + small **10 mm** mirror | 1 each | 13 for D5–D6 | Any. |
| D6 | **M6 turnbuckle** + Dyneema cord (about 2 mm, 5 m) | 1 + 1 | in D5 | |
| D7 | Kitchen scale **5 kg / 1 g** | 1 | 12 | |
| D8 | **10 k NTC thermistors** (epoxy bead, B ≈ 3950) + **Kapton tape** | 10 + 1 roll | 6 | |
| D9 | S-hook + small bucket (about 5 L) | 1 + 1 | 5 | Hardware store. |

## E. Fasteners and inserts

| # | Item | Qty | Target $ | Must match |
|---|---|---|---|---|
| E1 | Rig fasteners: 16 × **M3 × 10 class 12.9 SHCS**; 8 × **M5 × 12**; 8 × **M6 × 35** + 8 × **Ø12 × 20 mm spacers** (6.5 mm bore); 4 × **M8 × 110**; 2 × **M8 × 65 class 8.8** + nyloc nuts; 4 × **M10 nuts**; 60 × **M4 × 8 button heads** | as listed | 20 | Class 12.9 for the M3 × 10 is required (they hold the hubs). |
| E2 | Brass heat-set inserts **M4, short**, for a **Ø5.6 mm hole**, length **4.0–5.7 mm**, 100-pack | 1 | 15.93 | **MUST MATCH:** the hole is Ø5.6 mm and the insert is **no longer than 5.7 mm** (it goes in a 6 mm flange; the standard 8.1 mm M4 inserts do not fit). 5.7 mm is the maximum, not an exact size. **Approved:** McMaster 94459A130 (4.7 mm long). |
| E3 | Brass heat-set inserts **M3** (for a Ø4.0–4.1 mm hole), 100-pack | 1 | 12 | |
| E4 | Stainless screw kit: **M4 × 12 SHCS** + ISO 7089 washers + ISO 4032 nuts; M4 × 12 countersunk; M4 × 12 button heads; an M3/M4 SHCS assortment; **M5 × 30** + nyloc nuts | 1 | 25 | A2/A4 stainless. |
| E5 | **DIN 7984 M3 × 6** low-head SHCS, class 8.8 (steel), 100-pack | 1 | 10 | **MUST MATCH DIN 7984 (low head)**; ordinary ISO 4762 heads are too tall. |

## F. Consumables

| # | Item | Qty | Target $ | Spec |
|---|---|---|---|---|
| F1 | Structural epoxy (for example Loctite EA 9466, 3M DP420, or JB Weld), general bearing grease, **Loctite 243** and **Loctite 270**, PTFE washers (M4/M5 assortment) | 1 each | 15 | |
| F2 | Filament: **PETG 3 kg** (3 × 1 kg), **ASA 1 kg**, **TPU 95A 0.25 kg** (or 0.5 kg), all 1.75 mm | as listed | 90 | Any reputable brand (Polymaker, Prusament, eSun, Bambu). Black or grey. |

## Summary

| Group | Target $ |
|---|---|
| A. Motors and electronics | 395.70 |
| B. Rig stand | 75.00 |
| C. Metal and the machined part | ≈ 131 (mandrel quote) |
| D. Measuring and test tools | 107.00 |
| E. Fasteners and inserts | 82.93 |
| F. Consumables | 105.00 |
| **Total** | **≈ $897** (cap $970) |

Not in Step 1a and **not to be bought now**: the GIM8108-8 and GIM8108-36 motors, the battery, the safety board, and any hand parts (D36).
