# Safety board in KiCad (netlist v5 + the D32 board timers → schematic + two routed boards that fit the base, for review gate G-SB)

**What this is:** the electrical.md *Safety board* netlist (**v5**, rnd/electrical.py) drawn as a KiCad 7 project in
[hardware/safety_board/](../../hardware/safety_board/), generated from the netlist source so the drawing cannot drift from the
analysed design. It is the "board drawn in KiCad" that RND_PLAN §4 item 5 and the G-SB gate ([safety_board_tests.md](safety_board_tests.md))
wait for. **W22b (owner, 2026-11-28: "Fix the safety board first, then we'll review"):** the 13 netlist issues the W20b drawing patched
(N1–N13) are fixed in electrical.py itself, the open design values are chosen (*For the reviewers* below), and the board is routed.
**W27a:** D32's base OFF-delay is drawn as two independent board-level timers cross-checked at power-up (U20 = the board pair,
`PIP_BASE_TIMER=board`; the G9SA stays the `omron` option), U21's sense taps are a true Kelvin connection. **W31a:** the 240 × 160 mm
board did not fit the base (the power-board envelope in rnd/parts/base.py is 90 × 56 mm) and had 32 connections open; it is now **two
boards in the base's 315° sector**: a 4-layer power board on the belly and a 2-layer logic board stacked above it, joined by one keyed
ribbon, both routed to «ROUTE_SUMMARY» (*W31a* below). **Review revision: commit `«REVIEW_HASH»`** (the commit after it only writes this hash
into this page; W27a's `abac6de` and W22b's `065df47` are superseded) (the reviewers are the owner and the owner's father, D30; nothing
here is reviewed or signed). Not a certified safety function.

| | Result |
|---|---|
| Schematic | 6 sheets (root + Power, Clamp, Logic, Base, Connectors), **401 parts** (W27a: 382; + J30 / J31 board header, R128–R130 header pull-downs, H5–H9, and Q17–Q19 / D27–D29 / J25–J27 for the four caster solenoids, *W31a*), **190 nets** (W27a 187), every IC pin connected or flagged; each part's new **Board** field says power / logic |
| KiCad ERC (eeschema 7.0.11) | **0 errors, 0 warnings** ([safety_board_erc_kicad.rpt](../../hardware/safety_board/safety_board_erc_kicad.rpt)) |
| Netlist ERC (KiCad pin matrix on the exported netlist) | 0 errors, 0 warnings ([safety_board_erc.txt](../../hardware/safety_board/safety_board_erc.txt)) |
| Cross-check drawing ↔ model ↔ electrical.py | **0 differences**: 190/190 nets identical node-for-node; 51/51 netlist rows drawn, 211/211 net claims, 20/20 block-diagram chains ([safety_board_crosscheck.txt](../../hardware/safety_board/safety_board_crosscheck.txt)); electrical.py's caster row "Q11–Q14" is drawn as Q11, Q17–Q19 (*W31a*, electrical owner) |
| Board sim (`python -m rnd.safety_board_sim`, ngspice) | re-run on W31a: **160/160 rows keep their verdicts** (119 ✅ / 49 ❌ counter-examples, as W27a); the numbers that moved follow the merged tree's inputs, not this revision (twin 33.3 → 34.4 kg; `PIP_CASTER_RELEASE=four`, 1.1 → 1.6 A) |
| PCB | **power board** «PCB_POWER»; **logic board** «PCB_LOGIC» (*W31a*, *PCB*) |
| KiCad DRC (pcbnew 7.0.11, net classes applied) | power: «DRC_POWER» ([safety_power_drc.rpt](../../hardware/safety_board/safety_power_drc.rpt)); logic: «DRC_LOGIC» ([safety_logic_drc.rpt](../../hardware/safety_board/safety_logic_drc.rpt)) |
| Fits the base | both boards' volumes are free in the current base CAD (`python -m rnd.kicad_fit --check`: 0 occupied 2 mm columns over each board's height band; *W31a, envelope*) |
| Fabrication outputs | [hardware/safety_board/fab/](../../hardware/safety_board/fab/) `power/` and `logic/`: Gerbers (all copper layers, mask, paste, silk, edge), Excellon drill (PTH / NPTH) + drill map, front / back PDFs, pick-and-place CSV; the schematic PDF and the BOM CSV (with the Board column) at the top |

## W31a: two boards that fit the base, routed

**The problem.** The W27a board (240 × 160 mm, 2 layers) did not fit the robot: rnd/parts/base.py reserves a 90 × 56 × 45 mm
power-board envelope (`PB_X / PB_Y / PB_Z`, front-right sector), and the board's footprints alone (courtyards) add up to ≈ 9 750 mm²,
twice that envelope's area. It also had 32 open connections, and Freerouting continuations hung on it.

**Free volume, measured in the current base CAD** (`python -m rnd.kicad_fit` → [out/fit.json](../../hardware/safety_board/out/fit.json):
base.module() without its power_board placeholder + the belly pan and wheel-well liners, voxelised at 2 mm inside the skirt, 2 mm skin;
the harness routes are not obstacles, they follow the board):

| Where | Free (horizontal board) | Height |
|---|---|---|
| **315° sector** (front right; today's power-board placeholder): an L, x 46–174 / y −46…−110 + x 46–108 / y −110…−174 (left of the caster tube) | ≈ 12 160 mm² (largest rectangle 64 × 130) | **z 34–119** (85 mm) |
| **strip** y −53…−79 from the 315° sector on to x −54, between the battery tray and the w270 cartridge | 26 × 100 mm | z 34–82 (the w270 torque hanger above) |
| 45° sector (front left: the electronics tray, the dock pads) | 68 × 36 / 114 × 30 (rotated) | z 34–79 |
| over the battery, under the deck | 110 × 144 | z 99–129 (30 mm: too low for C1, the TO-247 row, the studs) |

**Options and the choice** (cost rule: the cheapest option that fits and routes):

| Option | Area needed | Result |
|---|---|---|
| (a) 4 layers alone, one board | the parts' courtyards are ≈ 9 750 mm² before any copper; the largest free level is ≈ 12 160 + 2 600 mm² | **does not fit**: 4 layers shrink routing, not the 14 studs, C1, the film caps and the TO-247 / TO-220 row |
| (c) another place alone | no free volume in the base holds the 9 750 mm² of courtyards on one level | **does not fit** |
| (b) power + logic split, 2 + 2 layers | power side 7 870 mm² of courtyards (6 720 of them through-hole), logic side 3 750 mm² | the logic side fits a 2-layer L easily (31 % courtyard); a 2-layer power board was laid out first (W31a_PROGRESS.md) and did not close: with the 37 A F1_OUT / VIN paths at Q6, 14 lug studs and VIN, VBUS and VBUS_B each having to reach K2 / J6, the base switch, the base outputs and the caster drivers, the outer layers ran out of room for the power copper |
| **(b) + (c) + (a) for the power board only: chosen** | power: the 315° L + the strip (14 760 mm²), **4 layers** (In1 PGND, In2 VBUS / VBUS_B), bottom-side SMD; logic: the same L, 2 layers, stacked above | **fits** (`kicad_fit --check`), routes to «ROUTE_SUMMARY» |

**Fabrication cost, 5 boards** (JLCPCB / PCBWay pages are not reachable from this environment (proxy 403); figures from web-search
extracts of their pages, the rest **ESTIMATE**):

| Board | Bounding box | Stack-up | 5 pcs | Basis |
|---|---|---|---|---|
| **power (W31a)** | 228 × 128 mm (L + strip, 14 760 mm²) | 4 layers, 2 oz outer / 1 oz inner, 1.6 mm, ENIG | **≈ $70–110 ESTIMATE** | JLCPCB 4-layer small-batch board charge $70.6/m² (JLCPCB 2024 price note) → ≈ $10 of board area; 2 oz outer on a 4-layer board and ENIG are surcharges not confirmed here |
| power on 2 layers (did not close) | same | 2 layers, 2 oz | ≈ $40–60 ESTIMATE | 2 oz on 2 layers: one forum data point, 112 × 96 mm, 10 pcs ≈ $45 at JLCPCB's order page (old) |
| **logic (W31a)** | 128 × 128 mm (L, 12 160 mm²) | 2 layers, 1 oz, HASL | **≈ $8–15 ESTIMATE** | JLCPCB's $2 / 5 pcs 2-layer price is for ≤ 100 × 100 mm only (JLCPCB help page, confirmed); larger boards are priced by area |
| logic on 4 layers (not needed) | same | 4 layers, 1 oz | ≈ $15–25 ESTIMATE | JLCPCB: 4-layer 100 × 100 mm, 5 pcs from **$7** (JLCPCB page, confirmed); 50 × 50 mm $2 |
| W27a single board (did not fit) | 240 × 160 mm | 2 layers, 2 oz | ≈ $45–70 ESTIMATE | – |

So the pair costs ≈ $80–125 per order of 5 (≈ $16–25 per robot, ESTIMATE) against ≈ $45–70 for the W27a board that fit nowhere: the
extra ≈ $7–11 per robot is the 4-layer power board, the one part of the change that adds cost, needed because no 2-layer power board fits
the free area (above). PCBWay's published promotion is 10 × 1–2-layer boards for $5 (≤ 100 × 100 mm); no larger or 4-layer PCBWay price
was confirmed. Re-quote on JLCPCB / PCBWay with the fab/ Gerbers before ordering (the owner decides any purchase).

### The split (no circuit change)

Every on-board part has a **Board** field (rnd/kicad_board.py `split_boards`):
- **power board:** supply input and F1_OUT / VIN, ideal diode U1 / Q6, K1 coil driver Q4 (+ D1, Z1), K2 pre-charge (+ Q5, D9) and J6,
  bulk C1 and NT2, the arm branch U19 / F3, the logic supply F2 / U2 / U3 / U32 and F5, **the clamp legs and their comparators, one-shots,
  OR gates and drivers** (U4, U33, U16, U7, U9, U23, U24, U25, U56, U31), the LM5069 base switch and its Kelvin pocket, the base clamp
  leg, the caster drivers and the DISC_B detector (U26 + U54 / U55: it needs VBUS_B and the TL431 VREF, which stay off the ribbon);
- **logic board:** watchdogs U5 / U22, the e-stop chain and its connectors, LATCH / RUN / ARM / CLR̄, K2_DRIVE / FORCE / U8 / DISC,
  supervision (UV12, OC), the D32 timer pair and its series switches, the Pi and harness connectors.

**J30 (power) / J31 (logic):** one keyed 2 × 13 IDC box-header pair and a 26-way ribbon (≈ 80–100 mm, folded), the only link. Pin map
(rnd/kicad_board.py `HEADER`; adjacent ribbon conductors are 1-2, 2-3, …):

| Pins | Net | Pins | Net |
|---|---|---|---|
| 1, 2 | +24V_L (coil chain feed) | 15 | **FORCE** (logic → U7) |
| 3, 4 | COIL+ (mushroom chain → K1 / K2 coils) | 17 | K2_DRIVE (logic → Q5) |
| 5, 6 | COIL− (K1 coil → Q4 drain) | 18 | U21_EN (timer switches → LM5069 EN) |
| 8 | +12V (U18's UVLO sense) | 20 | PRE_OK (U4 → U57) |
| 10, 11 | +3V3 (logic supply) | 21 | OC_V (U19 → R74) |
| **13** | **U8_OUT** (coil command → U9 INB) | 23 | DISC_B (U26 → R104 → GPIO24) |
| 7, 9, 12, 14, 16, 19, 22, 25, 26 | GND (the stop-path signals sit between grounds) | 24 | CASTER_REL (Pi → R105) |

**Header unplugged = safe**, checked pin by pin: the mushroom / coil chain opens (K1 and K2 cannot close), U9 INB is pulled down
(**R129**, added) so the K1 drive is off, FORCE at U7 is pulled down (**R128**, added; the clamp keeps OV and U16), PRE_OK at U57 is pulled
down (**R130**, added: K1 cannot be commanded), K2_DRIVE (R18 on Q5's base), U21_EN (R84, U21's UVLO divider: base off), CASTER_REL
(R106) already were. The clamps keep working with the logic board unplugged: their supply, sense, comparators and drivers are all on the
power board. The three added resistors are 100 kΩ 0603 (≈ $0.01 each).

**Caster drivers (the merged default).** params.py `PIP_CASTER_RELEASE` is `four` since b23a71c (D29 #9 not adopted, 2026-11-29),
after W27a was drawn with `cable`: on the merged tree the W27a generator stopped at electrical.py's row "Q11–Q14, D8". The drawing now
follows it: four IRLML2060 drivers with their gates in parallel on Q11_G (GPIO26 via R105, R106 pull-down), one per solenoid connector
(J24–J27), each with its own flyback diode (D8 = the row's, **D27–D29 added**: one diode cannot clamp four separate drain nodes).
**For the electrical owner:** electrical.py's refs "Q11–Q14" collide with the D32 timer pair's Q12–Q16 (also electrical.py); the drawing
numbers the three extra drivers **Q17–Q19** and the cross-check maps them (rnd/kicad_check.py `ROW_REFS`); rename the row's refs in
electrical.py when convenient (no value or logic changes).

### Envelope for the base engineer (rnd/parts/base.py is not changed here)

Base frame (mm, x forward, y left, z up from the floor, as base.py); outlines from rnd/kicad_layouts.py, checked free by
`python -m rnd.kicad_fit --check`.

| Item | Specification |
|---|---|
| **Power board** outline | polygon (−54, −53) → (46, −53) → (46, −46) → (174, −46) → (174, −110) → (108, −110) → (108, −174) → (46, −174) → (46, −79) → (−54, −79): the 315° L + the strip to the battery's −y side. 1.6 mm thick |
| Power board height | underside **z 34** on 6 mm belly posts (belly top z 28; bottom-side SMD and lead ends, ≤ 3 mm); parts to **z 82** over the L (C1 4.7 mF snap-in Ø30 × ≈ 45 mm ESTIMATE), to **z 62** over the strip (Q6 + its bar, the M5 studs with lugs) |
| **Logic board** outline | (46, −46) → (174, −46) → (174, −110) → (108, −110) → (108, −174) → (46, −174), directly above the power board's L; 1.6 mm |
| Logic board height | underside **z 85** (≥ 2 mm over C1), parts to **z 104** (vertical JST-VH headers ≈ 17 mm); the deck's seam lugs start at z 129 |
| **Mounting** (M3, Ø3.2 holes) | 4 stacks, each belly post (M3 insert, top z 34) → power board → M3 male-female spacer **49.4 mm** (power top z 35.6 → logic underside z 85; a 50 mm stock spacer puts the logic board at 85.6) → logic board → M3 screw: **(50.5, −106.7), (170.5, −76.0), (104.5, −170.5), (49.5, −170.5)**; plus one power-only post at **(−49.5, −66.0)** in the strip. These replace the 4 `PB_PADS` / 2 `PB_SCREWS` |
| Heatsink bars (insulated Al, on the TO-220 / TO-247 tabs) | band A: along y −46.6…−51.6, x 46.6–167.7, z 36–62 (3 mm from the w0 cartridge's can face, keep that gap open for air); strip: x 27.3–37.8 at y −53.6…−58.6 (Q6). The clamp's energy goes to the NH-50 plate (chassis), the bars take the semiconductor losses (a few W, ESTIMATE) |
| 10 AWG stud terminals (lugs from above) | **power board:** J2 F1_OUT ← F1 (19, −72), J3 battery − (85, −150), J4 VIN → K1 (40.4, −72), J5 VBUS ← K1 (78, −117), J10 VBUS → NH-50 common (161.8, −86), J7 / J8 / J9 → R1 / R2 / R3 (100.3, −70), (127.9, −70), (155.5, −70), J22 / J23 → R7 (72.7, −68) / (1.0, −72), J11 / J12 arm + / − (102.5, −142) / (102.5, −153), J20 / J21 base + / − (52, −156.5) / (63, −156.5); J6 pre-charge R5 terminal block (84.5, −102.7) |
| Harness connectors | power: caster solenoids J24–J27 (JST-VH 2-pin, in the strip, x −40…0.5, y −58…−72); logic board top edge (y −47…−61): J13 K1 coil / aux (55, −52), J14 / J15 mushrooms S1 / S2 (75, −54) / (93, −54), J16 ARM (108.5, −52), J17 TH1 (120, −52), J18 Pi (137, −50); ribbon J30 → J31 at (77, −167.5), ≈ 50 mm vertical |
| Keep-outs | nothing else inside the two volumes (z 34–104 over the L, z 34–62 over the strip); the caster tube (r 34 at (145, −145)), the w0 / w270 cartridges and liners and the battery tray bound them (2 mm skin in the probe); the B-BAT / B-PLUG / B-RING / B-DOCK / B-SOL / B-ESB harness routes in rnd/parts/harness_cad.py end at the old placeholder and are to be re-pointed to these terminals (harness owner) |
| Not in any envelope yet | the **chassis power parts**: K1 (ALEV100 contactor), F1 (60 A MIDI), R1–R3 and R7 (NH-50 on their plate + TH1), R5 (RH-50). base.py's A5 v2 note puts "K1, K2 + pre-charge, the clamp's Al plate" inside the 90 × 56 × 45 placeholder; they need their own place within ≈ 0.3 m of the studs above (base engineer) |

### What changed since abac6de (for the reviewers)

1. **Two boards instead of one** (*The split* above; no netlist change): J30 / J31 header pair, R128–R130 header-unplug pull-downs,
   H5–H9 mounting holes added in the drawing layer (Origin `added: …`).
2. **Caster drivers** follow the merged default `PIP_CASTER_RELEASE=four`: Q11 + Q17–Q19, D8 + D27–D29, J24–J27 (abac6de drew one
   driver for the `cable` option; the merged tree could not regenerate it).
3. **Power board: 4 layers** (In1 PGND solid; In2 VBUS / VBUS_B split at the base leg; outer 2 oz carries F1_OUT, VIN, the drain
   islands, the arm branch, BASE_OUT, K2_C), all clamp-loop parts and plane-net THT pins on the planes, SMD plane-net pads on a
   generator via each (*PCB*). The clamp loop now closes through the In1 / In2 plane pair (*PCB*, loop inductance).
4. **Logic board: 2 layers**, GND poured on both sides, the harness connectors on one edge.
5. **Routing** «ROUTE_SUMMARY» (*Routing status*); the stop path (CLAMP_CMD, BCLAMP_CMD, G_B, U8_OUT, FORCE, LATCH) pre-routed by the
   generator and locked first.
6. Unchanged: electrical.py (netlist v5), every value, the Kelvin pocket geometry (R79 under Q9's drain, NT3 on its pad 1), the creepage
   rules (power zones 1.0 mm / PGND-DRN 0.5 mm, 0.2 mm class track clearance: still a reviewer item), the net classes, the sim verdicts.

