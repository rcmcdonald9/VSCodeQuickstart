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
ribbon, both routed to **0 open / 0 DRC errors** (power: W36b closed run 14's last 4 connections by hand, *Routing status*) (*W31a* below).
**Review revision: `edc3ff6`** (W36b; W27a's `abac6de` and W22b's `065df47` are superseded) (the reviewers are the owner and the owner's father, D30; nothing
here is reviewed or signed). Not a certified safety function.

| | Result |
|---|---|
| Schematic | 6 sheets (root + Power, Clamp, Logic, Base, Connectors), **401 parts** (W27a: 382; + J30 / J31 board header, R128–R130 header pull-downs, H5–H9, and Q17–Q19 / D27–D29 / J25–J27 for the four caster solenoids, *W31a*), **190 nets** (W27a 187), every IC pin connected or flagged; each part's new **Board** field says power / logic |
| KiCad ERC (eeschema 7.0.11) | **0 errors, 0 warnings** ([safety_board_erc_kicad.rpt](../../hardware/safety_board/safety_board_erc_kicad.rpt)) |
| Netlist ERC (KiCad pin matrix on the exported netlist) | 0 errors, 0 warnings ([safety_board_erc.txt](../../hardware/safety_board/safety_board_erc.txt)) |
| Cross-check drawing ↔ model ↔ electrical.py | **0 differences**: 190/190 nets identical node-for-node; 51/51 netlist rows drawn, 211/211 net claims, 20/20 block-diagram chains ([safety_board_crosscheck.txt](../../hardware/safety_board/safety_board_crosscheck.txt)); electrical.py's caster row "Q11–Q14" is drawn as Q11, Q17–Q19 (*W31a*, electrical owner) |
| Board sim (`python -m rnd.safety_board_sim`, ngspice) | re-run on W31a: **160/160 rows keep their verdicts** (119 ✅ / 49 ❌ counter-examples, as W27a); the numbers that moved follow the merged tree's inputs, not this revision (twin 33.3 → 34.4 kg; `PIP_CASTER_RELEASE=four`, 1.1 → 1.6 A) |
| PCB | **power board** the L + strip (bounding box 228 × 128 mm, 14 760 mm²), 4 layers, 2 oz outer / 1 oz inner, 177 footprints, 2024 track segments (6.9 m), 295 vias, **0 connections open** (*Routing status*); **logic board** the L (bounding box 128 × 128 mm, 12 160 mm²), 2 layers, 1 oz, 211 footprints, 2643 track segments (10.2 m), 250 vias, **0 connections open** (*W31a*, *PCB*) |
| KiCad DRC (pcbnew 7.0.11, net classes applied) | power: **0 errors, 0 unconnected** (W36b); warnings only: 55 silk overlap, 19 silk over copper, 3 silk edge clearance, 6 dangling track ends (4 as before + a 1.4 mm GND and a 4.8 mm VIN stub left by W36b's removed tracks), 177 "footprint not found in library" (headless library-table artefact) ([safety_power_drc.rpt](../../hardware/safety_board/safety_power_drc.rpt)); logic: **0 errors, 0 unconnected**; warnings only: 38 silk overlap, 6 silk edge clearance, 199 "footprint not found in library" (headless library-table artefact, as before) ([safety_logic_drc.rpt](../../hardware/safety_board/safety_logic_drc.rpt)) |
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
| **(b) + (c) + (a) for the power board only: chosen** | power: the 315° L + the strip (14 760 mm²), **4 layers** (In1 PGND, In2 VBUS / VBUS_B), bottom-side SMD; logic: the same L, 2 layers, stacked above | **fits** (`kicad_fit --check`), routes to logic: 0 open / 0 DRC errors; **power: 4 connections open**, 0 other DRC errors (not finished) |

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
| Power board height | underside **z 34** on 6 mm belly posts (belly top z 28; bottom-side SMD and lead ends, ≤ 3 mm); parts to **z 82** over the L (C1 4.7 mF snap-in Ø30 × ≈ 45 mm ESTIMATE), to **z 62** over the strip (Q6 + its bar, the M5 / M4 studs with lugs, F4's ATO holder) |
| **Logic board** outline | (46, −46) → (174, −46) → (174, −110) → (108, −110) → (108, −174) → (46, −174), directly above the power board's L; 1.6 mm |
| Logic board height | underside **z 85** (≥ 2 mm over C1), parts to **z 104** (vertical JST-VH headers ≈ 17 mm); the deck's seam lugs start at z 129 |
| **Mounting** (M3, Ø3.2 holes) | 4 stacks, each belly post (M3 insert, top z 34) → power board → M3 male-female spacer **49.4 mm** (power top z 35.6 → logic underside z 85; a 50 mm stock spacer puts the logic board at 85.6) → logic board → M3 screw: **(50.5, −106.7), (170.5, −76.0), (104.5, −170.5), (49.5, −170.5)**; plus one power-only post at **(−49.5, −66.0)** in the strip. These replace the 4 `PB_PADS` / 2 `PB_SCREWS` |
| Heatsink bars (insulated Al, on the TO-220 / TO-247 tabs) | band A: along y −46.6…−51.6, x 46.6–167.7, z 36–62 (3 mm from the w0 cartridge's can face, keep that gap open for air); strip: x 27.3–37.8 at y −53.6…−58.6 (Q6). The clamp's energy goes to the NH-50 plate (chassis), the bars take the semiconductor losses (a few W, ESTIMATE) |
| 10 AWG stud terminals (lugs from above) | **power board:** J2 F1_OUT ← F1 (19, −72), J3 battery − (85, −150), J4 VIN → K1 (40.4, −72), J5 VBUS ← K1 (78, −117), J10 VBUS → NH-50 common (161.8, −86), J7 / J8 / J9 → R1 / R2 / R3 (100.3, −70), (127.9, −70), (155.5, −70), J22 / J23 → R7 (72.7, −68) / (−40, −66.5), J11 / J12 arm + / − (102.5, −142) / (102.5, −153), J20 / J21 base + / − (−4, −68) / (−22.8, −70) (in the strip, with F4 at (−14, −57)); J6 pre-charge R5 terminal block (84.5, −102.7) |
| Harness connectors | power: caster solenoids J24–J27 (JST-VH 2-pin, one column in leg B under the logic board, pins at x 62.4 / 66.4, y −126.2 / −136.2 / −146.2 / −156.2: plugged before the logic board goes on, ≈ 25 mm free above a mated plug); logic board top edge (y −47…−61): J13 K1 coil / aux (55, −52), J14 / J15 mushrooms S1 / S2 (75, −54) / (93, −54), J16 ARM (108.5, −52), J17 TH1 (120, −52), J18 Pi (137, −50); ribbon J30 → J31 at (77, −167.5), ≈ 50 mm vertical |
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
5. **Routing** logic: 0 open / 0 DRC errors; **power: 0 open / 0 DRC errors** (W36b, item 7; *Routing status*); the stop path (CLAMP_CMD, BCLAMP_CMD, G_B, U8_OUT, FORCE, LATCH) pre-routed by the
   generator and locked first.
6. Unchanged: electrical.py (netlist v5), every value, the Kelvin pocket geometry (R79 under Q9's drain, NT3 on its pad 1), the creepage
   rules (power zones 1.0 mm / PGND-DRN 0.5 mm, 0.2 mm class track clearance: still a reviewer item), the net classes, the sim verdicts.
7. **W36b: the power board's last 4 connections drawn by hand** (rnd/kicad_layouts.py `hand_routes`, fixed coordinates, locked; added
   after the leftover router on the run-14 import): +3V3 C134 pad 1 → the +3V3 track (24.8 mm, 1 via); PRE_N R50 pad 2 → R51 / U4
   (17.9 mm, 1 via); U16_Q U7 pin 3 → U16 pin 5 (37.2 mm, B.Cu); **Q4_DRV U9 pin 5 → R15 (97.6 mm, 9 vias**: the only way across the
   locked stop-path diagonals between band A and leg B; a 12 V gate-drive line into Q4's 10 Ω, ≈ 0.1 µH, reviewer item). Knock-on
   changes (each crossed track removed, its net re-joined): R50 pad 1's thin VIN sense lead now leaves through a via (0.6 mm, 2 vias);
   R43's +3V3 link, C17's +5V link (re-drawn north of Q4_DRV) and one +12V piece (hopped over on F.Cu, 2 vias) re-routed; U7's GND
   link to R49 replaced by the pour. No part moved; the stop-path nets, VIN_SNS / Q9_D, every zone and plane and all power copper
   wider than 0.3 mm are identical to `c720b24`'s board (checked item by item).

## W27a: D32's board timer pair drawn, the U21 Kelvin tap (its single 240 × 160 mm board is superseded by W31a)

**U20 = two independent board-level OFF-delay timers** (D32, owner 2026-11-28: "definitely the timers for now"; `PIP_BASE_TIMER=board`,
the default; `PIP_BASE_TIMER=omron` (or `g9sa`) regenerates the G9SA drawing of W22b unchanged: 304 parts, 0 cross-check differences).
Source: electrical.py `BOARD_TIMER`, `board_timer_values()`, netlist rows **U20** and **U73–U81**; drawn on the Base sheet
(`kicad_board.py board_timers()`). Not a certified safety function (D32).

| Block | Parts | What it does |
|---|---|---|
| Own supply | U35 L78L33 (30 V input) from +24V_L → **+3V3_T**, C71 / C72 | the timers keep timing when the logic rail (F2 / U2 / U3) dies: LATCH falls, which starts the delay, instead of the base dropping at once (a hard base stop tips the robot). The G9SA also ran from +24V_L |
| Inputs | +3V3_T ─ R109 1 k ─ S1c ─ S2c → **BT_IN1** (R107 10 k pull-down, C64 100 nF); R110 ─ S1d ─ S2d → **BT_IN2** (R108, C65) | the mushrooms' c / d blocks as before (J14 / J15 pins unchanged); U27's job (a board STOP starts the delay) is now a gate input: LATCH |
| Timer A (RC) | U64 AND3(BT_IN1, BT_IN2, LATCH) → U65 OR POR_T → RST_A → Q12 2N7002 (R111 100 Ω) holds C66 at 0 V; else R112 **1.00 MΩ 1 %** · C66 **2.2 µF film** → U66a TLV3202 against BT_REF (R113 10 k / R114 17.8 k: 0.640·VDD, ratiometric) → **EN_A** | **2.04–2.49 s** (nom. 2.249 s): R ± 1 %, C ± 5 % ± 2 % (temperature), divider ± 1 %, offset 5 mV, 10 nA leakage |
| Timer B (crystal) | U69 74HC4060 + Y1 32.768 kHz (R115 10 M, R116 330 k, C67 / C68 22 pF; free-running) → Q10 = 32 Hz → U72 AND (clock gate) → U70 74HC4040 (reset = RST_B from its own U67 / U68) → U71 NAND(Q6, Q3) = count 72 → **EN_B** | **2.218–2.250 s** ((71, 72] × 1/32 s, ± 150 ppm); the count stops itself (U72) |
| Switches | U77 AND3(EN_A, BT_PROVEN, BT_FAULT_N) → Q14 MMBTA06 → **Q13 BSS84**; U78 (same, EN_B) → Q16 → **Q15 BSS84**; +24V_L → Q13 → BT_MID → Q15 → **U21_EN** | two high-side switches in series in Q9's enable (≈ 1 mA: U21's UVLO divider and BEN_L); the first timer to expire removes base power; V_GS −15 V at 24.6 V (R119 / R120 100 k / 68 k) |
| Power-up cross-check | POR R118 3.3 M · C70 1 µF (+ D26 discharge) → U80 74LVC1G17 **BT_PORn**, U81 74LVC1G14 **POR_T** (1.5–4.0 s); U73 XOR(EN_A, EN_B) → R117 340 k · C69 1 µF (+ D25 reset) → U66b vs BT_REF → BT_MIS → U76 FF **BT_FAULT**; U74 NOR(EN_A, EN_B) → U75 FF **BT_PROVEN**; U79 → **BT_OK** → R127 → J18 pin 9 (**GPIO5**) | at every power-up both timers are held reset for the POR window (the crystal starts), then run together; neither switch may close until **both** have expired (BT_PROVEN) within **W = 0.31–0.37 s** of each other, else BT_FAULT latches until the next power-up. The same XOR checks every later stop. The Pi starts the base heartbeat only on BT_OK (sw/config/bringup.yaml `pi_gpio.base_timer_ok`), so ARM needs it |
| Test points | TP33 timer A ramp (TA_C), TP30 EN_A, TP31 EN_B, TP32 BT_OK, TP34 BT_FAULT | T17 / a power-up test |

**Not fitted in this variant:** U27 (AQV252G) + R78, the U20 harness J19 (2 × 6 Micro-Fit), SB1's second pole (J16 becomes 2-pin, SB1 a 1-NO button: LATCH in the timers' input is the reset).

| Check (electrical.py `board_timer_values()`) | Value | Limit | |
|---|---|---|---|
| timer A nominal vs the 2.25 s set point | 2.249 s | ± 1 % | ✅ |
| timer B high corner | 2.250 s | ≤ 2.25 s + 1 % | ✅ |
| largest mismatch of two healthy timers (A 2.04–2.49 vs B 2.218–2.250) < window low corner: no nuisance BT_FAULT | 0.267 s | < 0.308 s | ✅ |
| earliest base-off the cross-check cannot see (A drifted early, still within W of B at its low corner) | 1.85 s | ≥ 1.80 s (− 20 %) | ✅ |
| latest base-off with one timer dead (flagged at once; the other alone) | 2.49 s | ≤ 2.70 s (+ 20 %) | ✅ |
| POR window low corner > crystal start-up (≤ 1 s, ESTIMATE) | 1.49 s | > 1.0 s | ✅ |

So the base goes off **1.85–2.25 s** after any e-stop or board STOP with both timers healthy (G9SA: 1.8–2.2 s), and every single timer
failure that would move it outside ± 20 % is flagged before the base can be powered again.

**Sim (`python -m rnd.safety_board_sim`, §5 rows "v4 + board timers (D32, robot)", all ✅):** power-up with healthy timers (BT_PROVEN at
≈ 5.0 s, ARM, base on, mushroom → base off at +2.23 s); **timer mismatch at power-up** (A 35 % early, C66 lost capacitance: BT_FAULT at 4.55 s,
BT_OK never high, ARM refused, base never powered); A drifted to just inside the window (not flagged, by design; base off 1.91 s ≥ 1.80 s);
**timer failure at power-up** (B's crystal dead: BT_FAULT, BT_PROVEN never set; A's comparator stuck expired: BT_FAULT 2.74 s); both
inputs stuck OK (the timers never run: never proven, base never powered); A drifting −30 % after a good power-up (base off at 1.57 s,
BT_FAULT latched at that stop, the next ARM sets LATCH but the base stays off until a power cycle); the logic rail lost while running (K1 opens
at 10 ms, the base keeps power and goes off at 2.23 s). §6's base sequences use the pair's corners (1.85 / 2.25 s): every row keeps its verdict.

**U21 VIN Kelvin tap (W22b reviewer note).** U21's VIN pin (the + side of its current-limit sense) is now its own net **VIN_SNS**, joined to
VIN only by net tie **NT3** sitting on the inner end of R79's pad 1 (VIN copper reaches only the pad's outer half), with U21's decoupling
capacitor and the OVLO divider top R85 (≈ 1.5 mA in all) on it; SENSE (U21 pin 1) still taps R79's pad 2 (Q9_D carries only R79 → Q9). No
supply current shares either sense trace now: ≈ 1.5 mA × the trace's ≈ 0.1 Ω ≈ 0.15 mV against the 48.5 mV threshold (W22b: ≈ 3 mV at 30 A).

**For the tests owner (safety_board_tests.md is not this branch's file; only T4's "R3" → "R5" was changed):** T17 still states the G9SA's
band (1.8–2.2 s, "U20 set 2.0 s"); with the board pair it is **1.85–2.25 s** (TP17 / TP33 / TP30 / TP31). Proposed new robot-board test
(T17b, power-up cross-check): (a) power-up, BT_OK (TP32) high at 3.5–6.5 s, both EN edges within 0.31 s; (b) a 680 nF in place of C66 (A ≈ 30 %
early) → BT_FAULT (TP34) latched, ARM refused; (c) Y1 shorted → BT_FAULT, base never enabled; (d) logic rail (F2) pulled while armed → base
off 1.85–2.25 s later. The sim regenerates the tests file, so the generator keeps T17's G9SA text (`tests_md`) until then; a re-run also moves
T11 / T12 by ≤ 0.3 V / 3 W (the twin's mass after W25b's gripper), the tests owner's refresh.

## W22b: what changed (netlist v4 → v5, routed board)

**N1–N13 fixed at the source** (rnd/electrical.py `safety_board_lines()`; electrical.md *Safety board*, "Netlist v5" paragraph). The KiCad
generator now only checks the v5 table (`need()`) and draws it; none of these parts is `added: issue Nx` any more, and kicad_check.py
lost its R3→R5 and S1c/d special cases.

| # | W20b issue | v5 in electrical.py |
|---|---|---|
| N1 | duplicate R3 (clamp NH-50 and pre-charge RH-50) | pre-charge resistor is **R5** (row "R5"; block diagram "K2 contact ─ R5 3.3Ω RH-50") |
| N2 | +24V_L had no source | row **F5** 2 A slow-blow VIN → +24V_L (coil chain, aux loop, U20), apart from F2 |
| N3 | no 5 V for the ACS724 | row **U32** MCP1703A-5002 (+12V → +5V, U19 only); U19's row says "5 V, from U32" |
| N4 | U7 was a 2-input OR for three terms | U7 **SN74LVC1G332** 3-input OR: OV ∨ U16 ∨ FORCE |
| N5 | Q5 30 V; no K2 coil suppression | row "K2, Q5, D9": Q5 **MMBTA06** (80 V NPN, drive specified at 3.3 V), R17 1.5 k / R18 10 k, **D9** 1N4148W across the coil |
| N6 | unreferenced parts | F4, D8, R11–R13 / R14 (gate resistors), R52·C46, R67·C51, R94·C59, R95·C60, R96·C62, R20/R21/D20/C20 (were R_c / R_d / D_db / C_db), U30 (was U5a), U31 (was U22b), U57, U51, U53 |
| N7 | base clamp leg had no film cap | **C4** 10 µF film in the base leg row |
| N8 | caster GPIO unnamed | **GPIO26** (`CASTER_GPIO`), CASTER_REL on J18 pin 6 |
| N9 | SB1 not debounced | row "R62, R63, C49, U59": 10 k / 100 nF (τ 1 ms), 100 k pull-down, 74LVC1G17 |
| N10 | Q4 driven at 3.3 V; U17 would see 12 V | Q4 gate = **U9 OUTB (12 V)** via R15 / R16, U9 INB = U8_OUT; U17 = XOR(**U8_OUT**, AUX_DB) |
| N11 | boolean terms had no gates | rows "U40, U41, U60, U61" (D / STOP), "U43, U44, U62, U63, D21" (CLR̄), "U46, U47" (K2_DRIVE), "U52" (DISC → U6), "U26, U54, U55" (DISC_B), U56 (base clamp OR) |
| N12 | AUX_RAW not stiff | row "U12, U13, U58": PC817 collector + R60 pull-up → **U58 74LVC1G14** → AUX_RAW push-pull |
| N13 | 2 vs 4 NC blocks | "S1, S2": **4 NC blocks each** (a, b every board; c, d to U20); the separate S1c/d row is gone |

**Also new in v5:** brown-out supervisor **U34** (MCP120-300, open-drain on U10's CLR̄ node ∥ R9·C9); the LM5069 support values
(R79 1.5 mΩ, R82 18.7 k, C56 100 nF, C55 33 nF) with their checks in electrical.md; TL431 bias R43 560 Ω and decoupling C44 470 pF;
NT1 on the 2 mm net-tie footprint (as NT2). The logic terms (`U10_D`, `U10_CLR`), every threshold and every timer are unchanged.
The decoupling capacitors are numbered in generation order, so U34's 100 nF moved C132–C138 by one (values per IC unchanged).

**Sim re-run (`python -m rnd.safety_board_sim`):** every row has the verdict it had before (111 ✅ / 49 ❌, where the ❌ rows are the
documented counter-examples: v3 as drawn, all-joints-at-peak regen, the base bus without its clamp leg, the caster snag cases).
The only numbers that moved are in §6 (base): the twin's mass is 32.0 kg (was 31.9 kg, an upstream CAD change, not this revision),
which moves the unclamped base-bus peaks 36.45 → 36.46 V / 45.17 → 45.18 V, the clamp-leg energy 7.1 → 7.2 J and one snag force
3612 → 3613 N. The netlist-v5 changes do not enter the model (same logic, thresholds, timers). **Found and fixed:** the sim regenerates
safety_board_tests.md, and its generator still wrote the pre-D30 G-SB text (routes A–C only): a reviewer's re-run (evidence item 5)
would have silently removed route D. `tests_md()` now emits the committed D30 text; the regenerated file is byte-identical.
safety_board_tests.md itself is untouched (its T4 still says "R3 temperature" for the pre-charge resistor, now R5: for the tests owner).

## For the reviewers (W22b: every value chosen in this revision, with its source)

The owner and the owner's father review this revision for G-SB (D30). Nothing below is reviewed or signed here; each line is
a value to check. **Datasheet access:** ti.com, microchip.com and the distributor PDF hosts are not reachable from the
drafting environment, so TI/Microchip numbers were taken from web-search extracts of the datasheets on 2026-11-28 and are
marked as such; re-read them from the PDFs.

**Base switch U21 (LM5069-1) and Q9** (electrical.py `LM5069`, `BASE_SW`, `base_switch_values()`; electrical.md *LM5069-1 base switch* table)

| Part | Value | How it was chosen | Source / status |
|---|---|---|---|
| R79 sense | **1.5 mΩ 1 % 3 W 2512** (was 1 mΩ) | current limit = V_CL / R_S = 48.5 / 55 / 61.5 mV → **32.3 / 36.7 / 41.0 A**: typical ≈ the 35 A intent, low corner above the base's threshold-climb peak 28.8 A + caster solenoid 1.1 A = 29.9 A; circuit breaker 80 / 105 / 130 mV → 53 / 70 / 87 A | TI SNVS452G electrical table (web-search extract) |
| R82 power limit | **18.7 kΩ** (was 20 k ESTIMATE) | P_FET = R_PWR / (1.25·10⁵ · R_S) = **100 W** (76–124 W, the table's 19–31 mV spread taken as ± 24 %); the dv/dt start dissipates ≤ 28.8 W (25.2 V × (0.92 A inrush + 0.2 A idle + 25 mA bleeder)), so power limiting and the fault timer never run during a normal start | equation from the LM5069 eval-board text; it reproduces the datasheet test point (25 mV at 48 V, 150 kΩ). Reviewer: the power-limit accuracy at a 6 mV sense voltage (4 A × 1.5 mΩ) is the weak point |
| C56 timer | **100 nF X7R** (was 1 µF ESTIMATE) | fault time = C·4.0 V / I_flt (51 / 85 / 120 µA) = **3.3 / 4.7 / 7.8 ms**; Q9 energy at a fault ≤ 124 W × 7.8 ms = **0.97 J**; insertion delay C·4.0 V / 5.5 µA (3–8 µA) = 50 / 73 / 133 ms after U21 EN | SNVS452G (web-search extract). **Reviewer: IRFB7530 SOA at 25 V for 8 ms (≈ 5 A), not checked here** |
| C55 + R81 dv/dt | **33 nF + 1 kΩ** (was 47 nF) | VBUS_B slew = I_GATE / C = 16 µA / 33 nF = 485 V/s → **25.2 V in 52 ms** (BASE_SWITCH t_soft 50 ms); inrush into the 1.89 mF of drives + C4 = 0.92 A (T19 allows ≤ 12 A); Q9's C_gd neglected (makes the ramp slightly slower) | gate current 16 µA: SNVS452G (web-search extract) |
| R83 / R84 UVLO | 38.3 k / 10 k (unchanged) | on at 2.5 V × (1 + 38.3/10) = **12.1 V** of U21_EN (= +24V_L through U20's contacts), 21 µA × 38.3 k = 0.80 V hysteresis | 2.5 V / 21 µA: SNVS452G (web-search extract) |
| R85 / R86 OVLO | 102 k / 10 k (unchanged) | off at **28.0 V** (26.9–29.1 V with the 2.4–2.6 V threshold), above the clamp's highest VIN of 26.3 V | as above |

**Logic supply and reset**

| Part | Value | How it was chosen | Source / status |
|---|---|---|---|
| U34 brown-out | **MCP120-300** (open-drain, SOT-23-3), on LATCH_CLRn ∥ R9·C9 | the checklist asks that a brown-out below 2.5 V clears LATCH; a ≈ 3.0 V trip clears it before the TLV3202 comparators leave their 2.7 V minimum supply and stays below the 3.3 V rail's − 3 % (3.2 V, T0) | suffix → trip voltage and the reset hold-off are ESTIMATEs (Microchip MCP120 family; datasheet not reachable): **reviewer confirms the -300 threshold (≈ 2.9–3.0 V)** |
| R43 TL431 bias | **560 Ω** (was 680 Ω) | (3.2 − 2.507) / 560 = **1.24 mA** at the rail's − 3 % and the TL431B's + 0.5 % ≥ the 1 mA minimum cathode current (680 Ω gave 1.03 mA, plus the divider loads) | TL431 I_K(min) 1 mA |
| C44 TL431 decoupling | **470 pF C0G** (was 1 nF) | the TL431 is unconditionally stable for C_L < 1 nF (or > 10 µF); 1 nF sat on that bound, 470 pF leaves margin for the comparator inputs and copper (≈ 20 pF) | TI stability-boundary chart as summarised on Wikipedia; a TI E2E answer puts the unstable region's start near 6.5 nF at 2.6 mA. **Reviewer: check the chart (curve A, V_KA = V_REF) at 1.2 mA** |
| U32 5 V | MCP1703A-5002 from +12 V | the ACS724 is a 5 V part (N3); ≈ 10 mA × 7 V = 70 mW | – |
| F5 | 2 A slow-blow 1206, VIN → +24V_L | K1 coil + K2 coil + aux loop + U20 ≈ 0.4 A ESTIMATE (N2) | **reviewer: the ALEV100 coil current** |

**Coil drivers**

| Part | Value | How it was chosen | Source / status |
|---|---|---|---|
| Q5 | **MMBTA06** (80 V NPN, SOT-23; was the 30 V IRLML6344) | V_CEO 80 V ≥ 2 × 28 V (checklist); a BJT's drive is specified at 3.3 V (V_BE(sat)), which no 60 V SOT-23 MOSFET found here was | ESTIMATE: G5LE-1 24 V coil ≈ 17 mA (≈ 400 mW) |
| R17 / R18 | **1.5 kΩ / 10 kΩ** (were 100 Ω / 100 kΩ for the MOSFET) | I_B = (3.3 − 0.8) / 1.5 k = 1.7 mA → forced β ≈ 10 at 17 mA; 10 k base pull-down (dead driver = off) | – |
| D9 | 1N4148W across K2's coil | checklist: coil suppression on K2 too. A plain diode slows K2's release (ESTIMATE ≤ 10 ms): on an aborted pre-charge FORCE can overlap it, ≤ 24 V / 3.3 Ω = 7.3 A through R5 for ≤ 10 ms ≈ 1.8 J (RH-50 rating 1250 J) | reviewer: acceptable, or a Zener in series as on K1 |
| Q4 drive | U9 OUTB (12 V) → R15 10 Ω → Q4 gate, R16 10 k pull-down; U17 reads U8_OUT | N10: the IRL540N is specified at V_GS 10 V; U17's XOR stays at 3.3 V | – |

**Values unchanged but now named in electrical.py (N-fixes):** U7 74LVC1G332 (OV ∨ U16 ∨ FORCE); U58 74LVC1G14 + R60 10 k (push-pull AUX_RAW);
SB1 debounce R62 10 k / C49 100 nF (τ 1 ms) + R63 100 k + U59 74LVC1G17; C4 10 µF film on VBUS_B; the caster release on **GPIO26**
(the sw/ owner assigns it in the bring-up config); 4 NC blocks per mushroom.

**Still open for the reviewers (not changed by this revision):** the project-library pinouts drawn from memory (TLV3202, 74LVC1G74,
TLV3012, UCC27524, UCC27517, LM5069-1, AQV252G, VS-40CPQ060, G9SA-321-T, ALEV100, and now MCP120-xxxxTT from the KiCad library);
U19 pin 6 (FILTER vs BW_SEL) and the 66 mV/A sensitivity; Q11 (IRLML2060) R_DS(on) at the Pi's 3.3 V gate drive; R-78B12-2.0 for U2;
D1 + Z1 wording in the checklist. **W27a adds (board timer pair, *W27a* above):** the BT_REF / RC / window values and their
ESTIMATEs (2N7002 leakage at 3 V ≤ 10 nA, crystal start ≤ 1 s, ± 150 ppm, film ± 5 %), the 74HC4060 / 74HC4040 / L78L33 pinouts
(KiCad library symbols), BSS84's 50 V rating against the 28 V bus (1.8 ×; no inductive load on U21_EN), the mushrooms' c / d contacts
now switching ≈ 0.3 mA at 3.3 V (gold-flashed contact blocks advised, as for the b blocks), and whether a timer-pair failure should also drop the arm (today it
only keeps the base off, BT_OK to the Pi).

## PCB: two boards, placement, power copper, routing, DRC (W31a)

Board images: power [front](../../hardware/safety_board/safety_power_pcb_front.pdf) / [back](../../hardware/safety_board/safety_power_pcb_back.pdf),
logic [front](../../hardware/safety_board/safety_logic_pcb_front.pdf) / [back](../../hardware/safety_board/safety_logic_pcb_back.pdf).
Layouts: rnd/kicad_layouts.py (data), rnd/kicad_pcb.py (build, route, check). The W22b / W27a single-board layout is in git at `abac6de`.

**Power board** (`safety_power.kicad_pcb`): L + strip, bounding box 228 × 128 mm (14 760 mm²), **4 layers**, 1.6 mm (F.Cu 70 µm /
prepreg 0.21 / In1 35 µm / core 1.0 / In2 35 µm / prepreg 0.21 / B.Cu 70 µm), ENIG; 177 footprints (SMD on both sides); 5 × M3.
- **Heatsink rows:** band A's top edge (pins at board Y 9, tabs to the edge, one insulated Al bar): Q9 (base switch), Q10 + D7 (base
  clamp leg), Q1 / D4, Q2 / D5, Q3 / D6 (arm clamp legs); each leg is Q (G, D, S) then D (A, K, A), so the gate is at the leg's outer
  end and one drain island takes the Q drain and both anodes. The strip's top edge carries Q6 (ideal diode) on its own short bar, its controller U1 right beside it (VIN pin toward the drain finger).
- **Planes:** In1 = PGND (one solid zone); In2 = VBUS_B (strip, base leg, leg B left) | VBUS (arm legs, leg B right), split between
  D7 and Q1 and at leg B's middle. Every through-hole pin of PGND / VBUS / VBUS_B is joined by its plane; every SMD pad of those nets
  gets a short track and a via into its plane from the generator (21 pads; U21 pin 9 (VBUS_B, in the LM5069 pocket) is left to the router); the router never sees them.
- **Supply (37 A):** F1_OUT from J2 to Q6's source on B.Cu (+ F.Cu round J2), VIN from Q6's drain (2 mm pin finger, 0.5 mm to the
  source pin) to J4 on F.Cu + B.Cu: the two paths cross only at Q6's pins (J2 left, J4 right). VIN continues on F.Cu / B.Cu into band A
  to R79 pad 1 (outer half only), K2 pin 1, F2 / F5 / R50.
- **Base switch Kelvin pocket** (as W27a): R79 (1.5 mΩ 2512) stands under Q9's drain, the Q9_D finger reaches only pad 2's outer half,
  NT3 sits on the inner end of pad 1 (VIN_SNS), U21 and all its passives in the pocket beside it. The Kelvin pair is drawn by the
  generator and locked before any routing: VIN_SNS from NT3 pad 2 up between R79's pads (under its body) to U21 pin 2, Q9_D (SENSE) from R79 pad 2's centre
  to U21 pin 1, 0.5 mm apart side by side (runs 9 / 10 left VIN_SNS boxed in at NT3 when it was left to the routers).
- **Clamp legs:** each drain island is F.Cu + B.Cu (Q drain, both anodes, the M4 stud J7 / J8 / J9; 22.6 mm wide), the base leg's
  DRN_B island is B.Cu only, a band along its pins and a block round J22, so the B.Cu under the LM5069 pocket stays free for its
  routing (the first layout without that left the pocket single-layer and 9 of its connections open). **Commutation loop:** C2 → In2 VBUS → diode cathode … MOSFET source →
  In1 PGND → C2: a plane pair 1.0 mm apart, ≥ 27 mm wide, ≤ 40 mm long: ≈ 2 nH; with C2's ESL (≈ 10 nH) and the TO-247 / TO-220 leads
  (≈ 5–7 nH each) **≈ 22–25 nH (ESTIMATE)**, under the checklist's 30 nH (W27a: 25–30 nH on its 1.46 mm plate pair).
- **Pre-charge:** K2 (pin 1 on the VIN copper) under the base leg, K2_C on an F.Cu strip to J6 pin 1, J6 pin 2 on the VBUS plane.
- **Arm branch** (leg B right): J5 (VBUS from K1) on a local F.Cu VBUS pour (stitched to the In2 plane) to U19's IP+ pins, ARM_F (IP−)
  to F3, ARM_LEAD (F.Cu, 17 mm wide) to J11; J12 (arm −) and J3 (battery −) on a B.Cu PGND pour + In1. The B.Cu under the J5 and
  ARM_LEAD pours is left free: it is the signals' way down to J30.
- **Base outputs** (the strip, outside the logic board's shadow so the lugs go on from above): F4 and R8 on the VBUS_B plane, BASE_OUT
  (F.Cu, 15 mm wide) from F4 to J20, J21 on PGND; C4 stays in leg B on the plane. The caster drivers (Q11, Q17–Q19 + D8, D27–D29,
  J24–J27) are one block in leg B beside J30 (CASTER_REL is a short run to the header; run 8 had it open from the strip).
- **Small-signal parts** (the clamp comparators, one-shots, OR gates, drivers U9 / U31, regulators, DISC_B, Q4 / Q5 drivers): packed
  in the strip, in band A below the clamp parts and on the **bottom side** under band A; GND (logic) is a pour on both outer layers
  wherever there is no power copper, joined to PGND only at **NT2** beside C1 (the star point). NT1 ties VBUS_SNS to VBUS at the VBUS
  copper (Kelvin), as before.
- **Creepage / clearance:** outer power zones 1.0 mm to other nets (VBUS, VIN, VBUS_B, F1_OUT, BASE_OUT, ARM_*, K2_C), 0.5 mm at the
  pin fingers and for PGND / DRN; inner planes 0.3 mm (In1) / 0.5 mm (In2) to foreign pins and between VBUS and VBUS_B (IPC-2221B
  internal B1: 0.1 mm up to 30 V); class track clearance 0.2 mm (W27a, a reviewer item).
- **Copper vs current (IPC-2221, 20 K):** supply 37.3 A needs 14.5 mm external 2 oz: F1_OUT ≥ 15 mm on B.Cu, VIN ≥ 14 mm on F.Cu + B.Cu
  ✓; arm branch 20 A 6.1 mm: VBUS / ARM_F / ARM_LEAD pours ≥ 8 mm ✓; clamp leg 9.4 A rms 2.2 mm: islands 22.6 mm ✓; base branch:
  VBUS_B runs Q9 → F4 in the In2 plane (1 oz, ≥ 26 mm wide, ≈ 70 mm along the strip: ≈ 1.3 mΩ ESTIMATE, 6 mW at the 2.2 A sustained
  current, ≈ 0.5 W at the 20 A fuse rating; **reviewer:** acceptable, or add an F.Cu VBUS_B pour along the strip).

**Logic board** (`safety_logic.kicad_pcb`): the L, bounding box 128 × 128 mm (12 160 mm²), 2 layers, 1 oz, 1.6 mm; 211 footprints
(top side); 4 × M3 (the shared stacks). Harness connectors J13–J18 along the top edge (toward the base centre), J31 along the leg's
bottom edge above J30; the rest shelf-packed (2.6 mm gap) and swap-optimised (W27a); GND poured on both layers.

**Routing status (W31a + W36b): logic: 0 open / 0 DRC errors; power: 0 open / 0 DRC errors.** Flow per board: placement (shelf packer + swap optimiser; the power board's
small-signal parts partly on the bottom side) → (power) a fanout via for each SMD pad of a plane net → the stop path pre-routed by the
generator's maze router and **locked** (power: CLAMP_CMD, BCLAMP_CMD, G_B, U8_OUT, FORCE + the VIN_SNS Kelvin tap, 11 connections, all
of them, after the hand-drawn Kelvin pair and the under-body row links; logic: LATCH, U8_OUT, FORCE) → fresh **Freerouting 1.9.0** runs (each < 100 min; power: several, the layout tweaked between them) → import: Freerouting's session,
then the routed DSN's locked wiring added back, then the generator's leftover router (A*, wide search, transactional rip-up), zone fill,
zone-net pass, F.Cu ↔ B.Cu stitching of GND pour islands (power), DRC with the net classes.
- **logic:** run 1 (-mp 12, 9 min) 5 open; run 2 (-mp 40, 31 min) → import → **0 open, 0 DRC errors** (`--ses out/route/logic/safety_logic_run2.ses`).
- **power:** runs 1–14 (each a fresh run, < 100 min; the open counts after import + leftover router): 1: 98 (no vias: the 4-layer board
  now goes out as a 2-layer DSN) → 2: 53 → 3: 31 → 4: 30 → 5: 13 → 6: 2 → 7: 10 → 8: 3 → 9: 6 → 10: 7 → 12: 7 → 13: 11 → 14: **4**
  (seed 27; seed 5 also 4). Each layout change between runs fixed the previous run's open set (LM5069 pocket B.Cu, band-first
  packing, CASTER_REL with the caster block beside J30, U1 beside Q6, test points by their nets, the Kelvin pair drawn by hand,
  no small-signal parts in the strip, under-body row links, the OV_B divider over its plane), and each fresh run then left a new,
  different handful. Continuations: with the wiring unlocked they may move the stop path (not used for the board); with it
  locked they load fine but gained nothing (run 13); clearing 6 mm round the open ends and continuing made run 14 worse (6).
  **Run 14 (seed 27) import** (`PIP_PCB_SWAPSEED=27 … --ses out/route/power/safety_power_run14s27.ses`, W31a): **4 connections open**
  (+3V3 at C134; PRE_N at R50; Q4_DRV R15 ↔ U9 pin 5, 64 mm; U16_Q U7 ↔ U16), **0 other DRC errors**; all stop-path nets,
  the Kelvin taps and every power net complete.
  **W36b, board as committed:** the same command; after the leftover router the generator adds the layout's `hand_routes`
  (only on an import of `safety_power_run14s27.ses`): the 4 connections drawn as fixed coordinates and locked, the unlocked tracks
  they cross removed and their nets re-joined by the leftover router (+3V3, +5V, +12V, R50's VIN lead; GND through its pours),
  then fill, zone-net pass, stitching, DRC: **0 open, 0 DRC errors**, 2024 segments (6.9 m), 295 vias (*What changed*, item 7).
  The coordinates were found with rnd/kicad_gridroute.py (a 0.1 mm raster Dijkstra over both outer layers with through vias and
  exact clearance checks; it changes no board). Inner layers stay planes: no signal was put on In1 / In2. No new Freerouting run.
- **Found on the way** (both fixed in rnd/kicad_pcb.py): (1) Freerouting 1.9's session file carries only part of the locked ("fix")
  wiring, so the import adds it back from the DSN that was routed (`import_dsn_fixed`). W27a's import had lost pieces of its locked
  pre-route this way, which is why LATCH, U8_OUT and G_B were on its open list. (2) With whole-board wire keep-outs on In1 / In2,
  Freerouting placed no via at all: the 4-layer board now goes out as a 2-layer DSN (its vias come back through). No continuation run
  hung this time (W27a: 1.9 hung at load on its continuation DSNs).
- The SES and DSN of every run used are in hardware/safety_board/out/route/<board>/ (`*_runN.ses` / `.dsn`), so an import reproduces
  the boards exactly (placement is deterministic; checked for the logic board: 0 footprint differences).

## Tooling and how to reproduce

- **KiCad 7.0.11** from Ubuntu noble (`apt-get install -y kicad`; pulls kicad-symbols / kicad-footprints 7.0.11 and `kicad-cli`). SKiDL was not used: the generator writes KiCad's S-expression files directly (no extra dependency, exact control of symbol, footprint and fields).
- **kicad-cli 7.0.11 has no `sch erc` and no `pcb drc`** (both arrived in KiCad 8.0; the KiCad 8 PPA and Flathub are blocked from this environment). So:
  ERC = eeschema's own ERC dialog driven headless in a virtual X server (`apt-get install -y xvfb xdotool imagemagick`, `python -m rnd.kicad_erc_gui`), plus a netlist-level ERC with KiCad's default pin-conflict matrix (rnd/kicad_check.py) that runs on every generation;
  DRC = `pcbnew.WriteDRCReport` from KiCad's python module (rnd/kicad_pcb.py, system `/usr/bin/python3`, which has `pcbnew`), with the net classes re-applied first. On KiCad 8+ use `kicad-cli sch erc` / `kicad-cli pcb drc` on the same files.
- **Two boards from one schematic.** The KiCad project `safety_board.kicad_pro` holds the schematic; each board is its own `.kicad_pcb` (`safety_power`, `safety_logic`, each with a `.kicad_pro` carrying the net classes) built from the one netlist (`safety_board.net`) by the parts' **Board** field. pcbnew's *Update PCB from schematic* would pull every part into one board: regenerate with the generator instead.
- **Routing: Freerouting 1.9.0** (GitHub release jar, Java 21 from `apt-get install -y default-jre`; it needs a display even in batch mode, so it runs under `xvfb-run`). rnd/kicad_pcb.py exports a Specctra DSN per board in which the outer power copper is a set of keepouts, the pins the zones and planes already join are left out of the network, and the generator's own fanout / stop-path wiring is locked ("fix"); the 4-layer power board goes out as a **2-layer** DSN (inner layers are planes; with keep-outs on them Freerouting 1.9 placed no via). Freerouting routes the rest; the generator reads its SES back (its own parser: `pcbnew.ImportSpecctraSES` needs the GUI board in KiCad 7), finishes leftovers with its maze router, fills the zones, joins zone-net islands, runs the DRC and writes fab/. The jar is `$PIP_FREEROUTING_JAR` or `~/.cache/pip_freerouting/freerouting-1.9.0.jar` (downloaded if missing); not committed.
- **Net classes:** pcbnew's standalone `LoadBoard` does not apply the project's net-class patterns and its `Save` rewrites the .kicad_pro without them; rnd/kicad_pcb.py assigns Default / POWER / GATE itself before the DSN export and the DRC, and writes them back into each board's .kicad_pro after every save.
- **Fit:** `python -m rnd.kicad_fit` (build123d + trimesh) voxelises the base CAD into out/fit.json / fit.npz; `--check` tests both boards' outlines and height bands against it.
- First run of pcbnew on a fresh machine: `cp /usr/share/kicad/template/fp-lib-table ~/.config/kicad/7.0/` (eeschema's first-run dialog creates the symbol table; rnd/kicad_erc_gui.py clicks it).

```
python -m rnd.kicad_fit [--check]    # free volume in the base CAD (≈ 3 min) / the two boards against it
python -m rnd.kicad_board [--pcb]    # schematic + projects + netlists + PDF + BOM + cross-check + netlist ERC (--pcb: both boards, see below)
python -m rnd.kicad_erc_gui          # KiCad's own ERC (eeschema under Xvfb) → safety_board_erc_kicad.rpt
/usr/bin/python3 -m rnd.kicad_pcb --board power --dsn-only     # placement, fanout, locked stop-path pre-route → out/route/power/safety_power.dsn
cd hardware/safety_board/out/route/power && timeout 5700 xvfb-run -a java -jar ~/.cache/pip_freerouting/freerouting-1.9.0.jar \
    -de safety_power.dsn -do safety_power.ses -mp 12 -mt 1 -oit 100                     # < 100 min (the environment stops jobs at 2 h)
/usr/bin/python3 -m rnd.kicad_pcb --board power --ses hardware/safety_board/out/route/power/safety_power.ses   # import, leftovers, fill, DRC, fab/power
# the same for --board logic (safety_logic.*); /usr/bin/python3 -m rnd.kicad_pcb --fab-index rebuilds fab/'s top level
```

Switches: `PIP_PCB_SWAPS` (placement swaps, 120000), `PIP_PCB_GAP_L` (logic packing gap, 2.6), `PIP_PCB_PREROUTE=0` / `PIP_PCB_PATCH=0`
(skip the generator's pre-route / leftover router), `PIP_PCB_RIP` (rip-ups allowed to the leftover router, 30), `PIP_FR_UNLOCK=1`
(continuation DSN without "fix" wiring), `PIP_BASE_TIMER=omron` (the G9SA drawing; also split in two boards).

Files: rnd/kicad_board.py (design model + schematic writer + the board split), rnd/kicad_symbols.py (project symbol library),
rnd/kicad_sexp.py (S-expression reader / writer), rnd/kicad_check.py (cross-check + netlist ERC), rnd/kicad_layouts.py (W31a: both
boards' outlines, fixed parts, copper and packing regions), rnd/kicad_pcb.py (placement, planes and fanout, zones, Freerouting round trip,
leftover router, W36b's `hand_routes`, DRC, fabrication outputs), rnd/kicad_gridroute.py (W36b: raster router that found the hand-route
coordinates; changes no board), rnd/kicad_fit.py (free volume in the base), rnd/kicad_erc_gui.py (GUI ERC). **Do not edit
the .kicad_sch / .kicad_pcb files by hand**: change electrical.py (or the drawing / layout layer) and regenerate. If electrical.py's
table changes in a way the drawing assumed (a part, a net, a value with no constant), `need()` stops the generator with the row that drifted.

## How the drawing follows electrical.py

- **Parts**: every ref in electrical.md's ref table and block diagram is a symbol (W31a: plus a **Board** field, power / logic); the KiCad field `NetlistRef` gives the electrical.py ref (block) it implements, `Origin` says `netlist v5` (`netlist v5 (glue gate, N11)` for the named boolean gates) or `added: <why>`, `Location` board / chassis, `Variant` all / robot (base channel, not fitted on the M1 bench) / M1, `Basis` where its value comes from.
- **Values** come from electrical.py's constants where they exist (watchdog R4 from `bringup.yaml watchdog_s`, one-shots from `T_FORCE` / `T_ON_MIN`, debounce from `AUX_DEBOUNCE`, clamp divider from `CLAMP` and `CMP_FILTER`, timers from `T_PRE_TIMEOUT` / `DISC_WINDOW`, `R_PRE`, `R_BLEED`, `C_BULK`, fuses), otherwise from the table text (checked). Resistors are E96, the comparator divider 0.1 %:

| Quantity | electrical.py | Drawn |
|---|---|---|
| clamp on / off (U4, U23) | 26.00 / 25.70 V | 25.98 / 25.68 V (100k / 10.7k-class E96 + 1.1 M hysteresis, TL431B 2.495 V): inside the ± 1 % the simulation already carries |
| comparator filter | 2.0 µs | 2.14 µs (11.9 kΩ Thevenin × 180 pF C0G) |
| PRE_OK | VBUS ≥ VIN − 3 V | VBUS ≥ VIN − 3.03 V (offset network from VREF; − input 0.0991·VIN) |
| watchdog U5 / U22 | 25 ms | 25.0 ms (250 k × 100 nF C0G) |
| min on-time U16 / U24 | 50 µs | 50.3 µs (10.7 k × 4.7 nF C0G) |
| FORCE U6 / FORCE_B U25 | 100 ms | 100 ms (100 k × 1 µF) |
| pre-charge timeout U11 | 1.0 s | 1.01 s (1 M × 1 µF to 0.635·VDD) |
| discrepancy window U17 | 40 ms ± 10 % | 39.5 ms (39.2 k × 1 µF) |
| DISC_B (U26) | 50 ms | 50.3 ms |
| 12 V UVLO U18 | 10.5 V | 10.56 V (75 k / 10 k on the TLV3012's 1.242 V) |
| arm overload U19 | 16 A, 5 s | 16.2 A, 5.0 s (66 mV/A ESTIMATE) |
| debounce, R5 (pre-charge), bleeders, C1, NH-50 | as electrical.py | identical |
| LM5069 limit / P_FET / fault / ramp (U21) | 35 A intent, 50 ms (BASE_SWITCH, BASE_SW) | 36.7 A (32.3–41.0), 100 W, 4.7 ms, 52 ms (R79 1.5 mΩ, R82 18.7 k, C56 100 nF, C55 33 nF) |
| TL431 bias / decoupling (U33) | TL431_DEC | 1.24 mA at 3.2 V (R43 560 Ω); C44 470 pF C0G |

`python -m rnd.safety_board_sim` was re-run on v5 (W22b): every row keeps its verdict (*W22b: what changed*). The G-SB reviewers re-run it anyway (gate evidence item 5).

- **Pin level.** electrical.md names functions and nets, not pins. Since v5 the glue gates for the boolean terms (U10 D and CLR̄, K2_DRIVE, DISC → U6 trigger, the base clamp OR and DISC_B AND) are electrical.py rows; the drawing still adds, and marks, gate pull-downs and series resistors, decoupling (one 100 nF per IC), the comparator dividers, the LM5069 support parts, the studs and harness connectors for the chassis parts, test points.
- **Chassis parts** (F1, K1, R1–R3 / R7 NH-50, R5 pre-charge RH-50, S1, S2, SB1, TH1, U20, the supply cable J1, TP2 at the dummy bank) are drawn with `on_board no`: they are in the schematic, the full netlist and the BOM, and reach the board through M5 / M4 studs (10 AWG lugs) and keyed Micro-Fit / JST-VH harnesses.
- **Net names = electrical.py names** (all nets are global labels): VIN, VBUS, VBUS_B, COIL+ / COIL-, AUX_A / AUX_B / AUX_RAW / AUX_DB, LATCH, RUN, K2_DRIVE, PRE_OK, OV, FORCE, FORCE_B, WD_OK, WD_B, DISC, DISC_B, UV12, OC, PRE_TIMEOUT, U8_OUT, K2_C, F1_OUT, GPIO17 / 22 / 23 / 24 / 27. Two drawing-only nets: **PGND** (power return) joins **GND** (logic) only at net tie NT2 at C1−, and **VBUS_SNS** is Kelvin-tied to VBUS at NT1 (checklist layout items).

## Sheets

| Sheet | Contents |
|---|---|
| Power | supply → F1 → ideal diode U1/Q6 → VIN; K1 (chassis) and its coil driver Q4 (100 V, 12 V gate from U9 OUTB), D1 + Z1; K2 + R5 pre-charge, Q5 (MMBTA06) + D9; C1, NT1, NT2; arm branch U19 + F3; logic supply F2 → U2 → U3 (+ U32 5 V); F5 → +24V_L |
| Clamp | R1–R3 (chassis) ∥ D4–D6, Q1–Q3, R11–R13 (R_G), pull-downs, C2, D3, R6; U7 OR3 → U9; U16; U4 (OV, PRE_OK) + TL431B; R128 / R129 (W31a header pull-downs) |
| Logic | U30 + U5 watchdog; S1b·S2b chain + U13; aux opto U12 → U58 → AUX_RAW → debounce U29 → AUX_DB; STOP / ARM / CLR̄ glue; SB1 debounce; U10 LATCH (+ U34 brown-out), U28 RUN; K2_DRIVE, U11; U15, U52, U6 FORCE; U8 + U57 (+ R130); U17 + U51 DISC; U18 UV12; U19's comparator U53 (OC) |
| Base (robot only) | U20 = the D32 timer pair (U35, U64–U81, Q12–Q16, Y1); Q9 / U21 LM5069-1 + shunt; F4; R7 ∥ D7, Q10, C4, R8; U23, U24, U25, U56 → U31; U22 WD_B; U26 DISC_B; caster drivers Q11, Q17–Q19 (D8, D27–D29, J24–J27) |
| Connectors | K1 coil/aux J13; mushroom harnesses J14 / J15 and S1, S2 (4 NC each); ARM J16 + SB1; TH1 J17; Pi J18; **J30 / J31 power ↔ logic header (W31a)**; mounting holes H1–H5 (power), H6–H9 (logic) |

**Test points** (safety_board_tests.md): TP1 VBUS, TP2 VBUS at the dummy bank (off-board probe point on ARM_LEAD), TP3 Q1 drain, TP4 Q1 gate, TP5 WD_OK, TP6 Q4 gate, TP7 Q4 drain, TP8 AUX_RAW, TP9 FORCE, TP10 LATCH, TP11 K2_DRIVE, TP12 AUX_DB, TP13 RUN. Added: TP14 +12 V and TP15 +3V3 (T0), TP16 VBUS_B, TP17 Q9 enable, TP18 Q10 gate, TP19 FORCE_B, TP20 DISC_B, TP21 WD_B (T17–T19), TP22 PRE_OK, TP23 OV, TP24 PRE_TIMEOUT, TP25 DISC, TP30–TP34 the timer pair, and scope-ground points TP26 GND, TP27 PGND at Q1, TP29 PGND at Q4. Since W31a, TP5, TP8–TP13, TP21, TP24, TP25 and TP30–TP34 are on the logic board, the rest on the power board (its **Board** field).

## What the G-SB reviewers get (and what is still open)

1. **The revision to review: `edc3ff6`** (W36b; both boards 0 open / 0 DRC errors; gate evidence item 2): electrical.md / electrical.py netlist v5 with the D32 board timer pair, safety_board_sim.md as re-run, the KiCad project in hardware/safety_board/ (one schematic, the power and logic boards) and their fab/ outputs. Their own `python -m rnd.safety_board_sim` re-run (evidence item 5) reproduces safety_board_tests.md except T11 / T12's last digits and T19's caster text (four solenoids, ≈ 1.6 A: the merged `PIP_CASTER_RELEASE=four`) until the tests owner refreshes it.
2. **The values in *For the reviewers*** above, each with its source; the TI / Microchip numbers there come from web-search extracts and are to be re-read from the PDFs.
3. **The W31a items:** the split and its header (J30 / J31 pin map, the "unplugged = safe" list and R128–R130), the 4-layer power board (inner-plane clearances 0.3 / 0.5 mm, VBUS_B carried in the 1 oz In2 plane at the 20 A fuse rating, the SMD plane pads on one via each, small-signal parts on the bottom side), the caster drivers Q17–Q19 / D27–D29 (and the electrical.py ref collision), the envelope above (for the base engineer).
4. **The layout items in *PCB*:** clamp-loop inductance (ESTIMATE, now through the plane pair), the Q6 / Q9 pin necks, gate traces, the star point (NT2) and the Kelvin taps (NT1, NT3), the creepage choices (0.2 mm class track clearance: accept, or ask for 0.5 mm and a re-route), and *Routing status*, including W36b's hand routes (*What changed*, item 7: Q4_DRV's 97.6 mm / 9-via run, R50's VIN sense lead through 2 vias).
5. **Not in this revision (owner / lead / tests-owner / base-engineer calls):** the K1 coil current (sizes F5 and Q4's dissipation); the G5LE-1 coil current (Q5's base drive); safety_board_tests.md T17 for the board timers and the proposed power-up test T17b (*W27a* above); the base envelope (*W31a*: base.py still has the 90 × 56 mm placeholder) and a place for the chassis power parts (K1, F1, the NH-50 plate, R5); a re-quote of both boards before ordering (prices above are partly ESTIMATE).
6. The review itself: route D (owner primary, owner's father second, D30), each signing separately; this page does not review, sign or close anything.

## Queued for the next power-board revision (after the G-SB review of edc3ff6)
- J6 (pre-charge resistor R5 connector) to the −x end of the board strip, so the R5 → J6 lead routes at ≈ 0.25 m instead of 0.33 m (W41a; 0.33 m is accepted until then).
