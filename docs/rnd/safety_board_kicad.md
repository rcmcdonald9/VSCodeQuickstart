# Safety board in KiCad (netlist v5 + the D32 board timers → schematic + routed board, for review gate G-SB)

**What this is:** the electrical.md *Safety board* netlist (**v5**, rnd/electrical.py) drawn as a KiCad 7 project in
[hardware/safety_board/](../../hardware/safety_board/), generated from the netlist source so the drawing cannot drift from the
analysed design. It is the "board drawn in KiCad" that RND_PLAN §4 item 5 and the G-SB gate ([safety_board_tests.md](safety_board_tests.md))
wait for. **W22b (owner, 2026-11-28: "Fix the safety board first, then we'll review"):** the 13 netlist issues the W20b drawing patched
(N1–N13) are fixed in electrical.py itself, the open design values are chosen (*For the reviewers* below), and the board is routed.
**W27a:** D32's base OFF-delay is drawn as two independent board-level timers cross-checked at power-up (U20 = the board pair,
`PIP_BASE_TIMER=board`; the G9SA stays the `omron` option), U21's sense taps are a true Kelvin connection, and the board is re-placed and
re-routed (*W27a* below). **Review revision: commit `abac6de99ec6d0cd793ed158721aaec27175caa2`** (the commit after it only writes this hash into this page; W22b's
`065df47` is superseded) (the reviewers are the owner and the owner's father, D30; nothing here is reviewed or signed). Not a certified safety function.

| | Result |
|---|---|
| Schematic | 6 sheets (root + Power, Clamp, Logic, Base, Connectors), **382 parts** (W22b: 304; + 78 for the D32 timer pair, NT3 and its flag, − U27 / R78 / J19 and SB1's second pole), **187 nets** (W22b 153), every IC pin connected or flagged. `PIP_BASE_TIMER=omron` regenerates W22b's 304-part G9SA drawing (0 differences) |
| KiCad ERC (eeschema 7.0.11) | **0 errors, 0 warnings** ([safety_board_erc_kicad.rpt](../../hardware/safety_board/safety_board_erc_kicad.rpt)) |
| Netlist ERC (KiCad pin matrix on the exported netlist) | 0 errors, 0 warnings ([safety_board_erc.txt](../../hardware/safety_board/safety_board_erc.txt)) |
| Cross-check drawing ↔ model ↔ electrical.py | **0 differences**: 187/187 nets identical node-for-node; 51/51 netlist rows drawn (U20 and U73–U81 are the timer pair's rows), 211/211 net claims, 20/20 block-diagram chains ([safety_board_crosscheck.txt](../../hardware/safety_board/safety_board_crosscheck.txt)). **No generator patches left for N1–N13**: every part the W20b drawing added for them is now a netlist-v5 part (Origin `netlist v5`) |
| Board sim (`python -m rnd.safety_board_sim`, ngspice) | re-run on W27a: every earlier row keeps its verdict (the base rows at the pair's 1.85 / 2.25 s corners); 8 new board-timer rows, all ✅ (*W27a* below) |
| PCB | **240 × 160 mm**, 2 layers, 2 oz (70 µm), 369 footprints; power copper as zones; logic **4100 track segments (16.1 m), 426 vias** (clamp / stop-path nets pre-routed by the generator, the rest Freerouting 1.9.0 + the generator's leftover router); **32 connections left unrouted** (listed under *Routing status*) |
| KiCad DRC (pcbnew 7.0.11, **net classes applied**) | **0 errors** other than the unconnected items (no clearance, hole, courtyard or edge error); unconnected: 32; warnings: 52 silk overlap, 6 silk over copper, 1 silk edge clearance, 1 track dangling, 199 "footprint not found in library" (headless library-table artefact, as in W20b) ([safety_board_drc.rpt](../../hardware/safety_board/safety_board_drc.rpt)). W22b's DRC ran with the classes lost (*W27a*, PCB) |
| Fabrication outputs | [hardware/safety_board/fab/](../../hardware/safety_board/fab/): Gerbers (F/B copper, mask, paste, silk, edge), Excellon drill (PTH / NPTH) + drill map, PCB front / back PDFs, schematic PDF, BOM CSV, pick-and-place CSV |

## W27a: D32's board timer pair drawn, the U21 Kelvin tap, the board routed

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

## PCB: placement, power copper, routing, DRC (W22b; W27a changes first)

Board images: [front](../../hardware/safety_board/safety_board_pcb_front.pdf), [back](../../hardware/safety_board/safety_board_pcb_back.pdf). The W20b
placement had the power pins above their pours (499 unconnected pads) and the logic packed too tightly to route; W22b re-placed the board.

**W27a changes.**
- **240 × 160 mm** (was 135): the 78 footprints of the D32 timer pair did not fit, and the logic needed routing room. The power band (y 0–62) is unchanged; the logic area and the harness row grew by 25 mm (H1 / H2 at y 156).
- **LM5069 pocket enlarged** (x 23–37, VBUS_B's F.Cu copper pulled back from x 32 to 37.5 above y 25.5): U21 and *all* its passives (R80–R86, C55, C56, its decoupling) sit beside R79, so only U21_EN, Q9_G and GND leave the pocket (W22b ran eight of its signals through the top strip). TP16 moved to x 25.5 / y 27.5.
- **Clamp / stop-path gates under the channel:** U7, U8, U56, U57 (+ decoupling) sit right below the channel exit, so CLAMP_CMD, U8_OUT and BCLAMP_CMD are short runs.
- **Connection-aware placement:** the shelf packer still places the logic, then equal-size footprints are swapped (simulated annealing on half-perimeter wire length, fixed seed; the clamp / stop-path nets count triple, each decoupling capacitor tied to its IC): 23.0 → 13.2 m of weighted length.
- **Pre-route:** CLAMP_CMD, BCLAMP_CMD, G_B, U8_OUT, FORCE and LATCH are routed first by the generator's own maze router (A* on a 0.4 mm grid, both layers, class clearance + 0.2 mm) and **locked** ("fix" wiring in the DSN, which Freerouting keeps); what it cannot place goes to Freerouting.
- **Leftovers:** after each Freerouting import the same router joins what is still open (`patch_open`: A*, then a 0.2 mm grid, then a wider box; the stop-path nets may rip up other nets' tracks, as a transaction that is undone unless every ripped net re-joins), and after the zone fill it joins isolated pads / islands of GND and the power copper to their pour. Vias closer than the hole rule to a same-net via or plated hole are merged; tracks ending on a net-tie pad leave it on the outer side (the tie's copper bar is a net-less polygon to the DRC); NT3 is joined to R79's pad and U21's VIN pin by fixed stubs (the Kelvin tap).
- **DRC with the net classes:** pcbnew's `Save` drops the class assignment, and W22b's DRC therefore ran every net as Default (its "0 clearance errors" were Default-only). `drc()` now re-applies the classes first. The class **track** clearance is 0.2 mm for all three classes (IPC-2221B B2, external uncoated: 0.1 mm up to 30 V; the bus is ≤ 28 V, the gates 12 V); the power copper's creepage stays the zones' own 1.0 mm (VBUS, VIN, VBUS_B, F1_OUT, BASE_OUT, arm branch) / 0.5 mm (PGND, DRN) clearance. W22b's POWER 0.5 / GATE 0.25 class values were applied by neither its DRC nor Freerouting across classes (its routed taps sat at ≈ 0.22 mm). **Reviewer: accept 0.2 mm for the routed taps of power nets (dividers, sense, pull-downs), or ask for 0.5 mm and a re-route.**

**Stack-up:** 240 × 160 mm, 2 layers, 2 oz (70 µm) both sides, 1.6 mm FR4, ENIG; 4 × M3 holes (H4 moved to the left edge, x 3.5 / y 40.5, clear of Q6).

**Power stage (top band, y 0–62)**

- **One heatsink row** along the top edge (pins at y = 9, tabs to the edge, one insulated Al bar): Q6 (ideal diode), Q9 (base switch), D7 + Q10 (base clamp leg), then Q1/D4, Q2/D5, Q3/D6 (arm clamp legs). Q4 left the row (its coil current needs no heatsink) and sits with J13 in the logic area.
- **One net per layer where pins interleave** (a vertical TO-220 has G-D-S, the common-cathode TO-247 A-K-A):
  - *Supply:* F1_OUT on **B.Cu** (J2 stud → Q6 source, 16 mm wide), VIN on **F.Cu** (Q6 drain → J4 stud and R79, 16 mm; also B.Cu around J4, stitched). The Q6 drain is the middle pin: its finger is ≈ 2.2 mm wide for ≈ 1 mm below the pad before the 16 mm copper (0.5 mm power-to-power clearance there).
  - *Arm clamp:* **VBUS on F.Cu over a solid PGND plane on B.Cu** (parallel plates). Each leg's drain is an F.Cu island (Q drain, diode anode 1, M4 stud J7 / J8 / J9; 12.9 mm wide); the diode's second anode reaches the island through a **B.Cu bridge** under the cathode; the cathode and C2+ / J10 / C1+ / J5 / R6 are on the VBUS copper; the MOSFET sources, C2−, C1−, D3's anode and R6's far end on the PGND plane. J3 (supply −) and J12 (arm return) also have PGND on F.Cu at the right edge.
  - *Base:* Q9's source feeds VBUS_B on **B.Cu** (8.5 mm), stitched to the VBUS_B **F.Cu** copper that covers the base leg (D7 cathode, J23, C4+, F4, R8); the base leg's drain is a **B.Cu island** (Q10 drain, both D7 anodes, J22) under it; Q10's source, C4− and R8 on a PGND region joined to the main plane along the channel's bottom; BASE_OUT (F4 → J20) on F.Cu.
  - *Arm branch:* U19's IP+ pins on a VBUS finger, ARM_F (U19 IP− → F3) and ARM_LEAD (F3 → J11, 29 mm wide) on F.Cu; J12 next to J11.
- **Base switch Kelvin pocket:** R79 (1.5 mΩ 2512) stands vertically under Q9's drain; the copper reaches only the outer half of each pad, and U21 (LM5069) sits beside it. **W27a: a true Kelvin connection.** SENSE (U21-1) taps R79's pad 2 (Q9_D carries nothing else); U21's VIN pin is the net **VIN_SNS** (with U21's decoupling and the OVLO top R85, ≈ 1.5 mA in all), joined to VIN only by net tie **NT3** on the inner end of R79's pad 1, so no supply current shares either sense trace (W22b: its VIN tap also fed the logic VIN pads and touched the VIN zone 1–5 mm from the pad, ≈ 3 mV at 30 A). Q9_D is a 1.9 mm finger from Q9's drain to R79 (≈ 7 mm, ≈ 1 mΩ): fine for the 2.2 A sustained base current, ≈ 0.8 W for the seconds of a 30 A threshold climb (reviewer: acceptable, or widen with a B.Cu finger and vias).
- **Gates:** every gate pin leaves upward into a copper-free strip along the top edge (the zones stop at y = 7.5) and runs to its driver in the **channel** (x 58–88: U9 + R11–R13 + R40–R42, U31 + R14 + R90, the BEN_L divider; since W27a the LM5069 passives sit in its pocket; U1 sits in the top strip next to Q6). The first ≈ 3 mm of each gate trace pass under the package's own body (solder mask + lead standoff; the drain tab is on the far side). Arm clamp gate runs are ≤ ≈ 95 mm over the PGND plane (≈ 60 nH ESTIMATE, damped by the 10 Ω R_G).
- **Clamp commutation loop** (checklist: ≤ 30 nH): film cap C2 → VBUS plane (F.Cu) → diode cathode … MOSFET source → PGND plane (B.Cu) → C2. The planes are 1.46 mm apart, ≥ 20 mm wide over ≈ 40 mm: ≈ 4 nH; with C2's lead / ESL (≈ 10 nH) and the TO-247 / TO-220 leads (≈ 5–7 nH each) the loop is **≈ 25–30 nH (ESTIMATE)**. C2 sits 35–40 mm below the row: a reviewer wanting margin can ask for a 1 µF / 100 V ceramic per leg at the row.
- **Copper vs current (IPC-2221 external, 20 K rise, 70 µm):** supply 37.3 A sustained needs 14.5 mm (16 mm on each of F1_OUT and VIN ✓); the 52 A SE-1000 trip needs 23 mm (only until the supply's latch-off); arm branch 20 A needs 6.1 mm (ARM_F ≥ 8.6 mm, ARM_LEAD 29 mm ✓); a clamp leg's 9.4 A rms needs 2.2 mm (DRN islands 12.9 mm ✓); base branch 20 A fuse rating 6.1 mm (VBUS_B ≥ 8.5 mm ✓). The routed signal tracks are 0.2 mm (Default), 0.4 mm (GATE) and 0.6 mm (POWER taps: dividers, bleeders, sense lines and the solenoid).
- **Creepage:** VBUS, VIN, VBUS_B, F1_OUT, BASE_OUT and the arm-branch zones keep **1.0 mm** from every other net (checklist: ≥ 1 mm VBUS ↔ logic), except at the pin fingers between two power nets (0.5 mm); PGND / DRN zones 0.5 mm.
- **Grounds:** logic GND is a pour on both layers over the logic area (and the routed GND tracks); it meets PGND only at the net tie **NT2**, beside C1 (its PGND pad on an anchor via into the PGND plane ≈ 25 mm from C1−). NT1 ties VBUS_SNS to VBUS at the VBUS copper edge near J5. Both net ties have a no-pour / no-track area around their copper.

**Routing status (W27a).** Placement as above, then the generator pre-routes the clamp / stop-path nets (9 connections locked), Freerouting 1.9.0 routes the rest in one run (6 passes, ≈ 55 min on the shared 4-core machine, under this environment's 2 h job limit), and the generator's leftover router finishes 16 more after the import. Earlier W27a runs (before the B.Cu corridor) reached 30 open after three continuation runs; continuation runs on the final board made Freerouting 1.9 hang at load (the generator now drops the zero-length tracks of its own SES before a continuation DSN, which did not cure it), so this revision stops at one run + the leftover router.

**32 connections are not routed** (KiCad DRC 'unconnected items'; each is a ratsnest line in pcbnew):

- *clamp / stop-path nets (the brief's priority list)* (6): **G_B** pth (51, 9) ↔ track (77, 20); **LATCH** track (71, 64) ↔ pad 1 of U8 (70, 65); **LATCH** pth (56, 81) ↔ track (65, 76); **LATCH** pad 6 of U67 (69, 100) ↔ pth (56, 81); **LATCH** pad 6 of U64 (55, 130) ↔ pad 6 of U67 (69, 100); **U8_OUT** track (72, 67) ↔ pad 4 of U9 (66, 18)
- *other logic nets* (17): **BEN_L** track (67, 24) ↔ pad 2 of U54 (171, 112); **BT_FAULT_N** pad 6 of U78 (172, 117) ↔ track (171, 120); **BT_IN1** track (57, 118) ↔ pad 1 of U67 (66, 100); **BT_PORn** track (140, 115) ↔ pad 4 of U80 (189, 101); **BT_X** pad 3 of D25 (81, 115) ↔ track (152, 131); **DISCB_RC** track (160, 106) ↔ pad 5 of U26 (66, 115); **EN_A** pth (73, 117) ↔ track (138, 112); **FAULT** pad 2 of U62 (54, 102) ↔ pad 4 of U44 (174, 106); **FORCE_B** track (84, 84) ↔ pad 5 of U25 (220, 112); **HOLD** pad 6 of U8 (72, 65) ↔ pad 4 of U57 (84, 67); **OV** pth (62, 30) ↔ track (85, 63); **PT_RC** pad 2 of R64 (116, 97) ↔ track (80, 101); **TH1_OK** track (31, 147) ↔ pad 6 of U40 (121, 102); **U21_EN** track (65, 24) ↔ pad 1 of R83 (32, 21); **U21_EN** pad 3 of Q15 (80, 120) ↔ pth (77, 27); **U21_UV** pad 1 of R84 (24, 22) ↔ track (27, 20); **U24_RC** pad 7 of U24 (56, 108) ↔ track (42, 110)
- *supply / ground taps* (9): **GND** zone (1, 62) ↔ pad 4 of U28 (105, 83); **GND** track (26, 20) ↔ track (27, 14); **GND** track (70, 66) ↔ track (62, 27); **VBUS_B** pad 9 of U21 (29, 18) ↔ zone (23, 26); **VBUS_B** track (94, 114) ↔ pad 1 of R99 (59, 124); **VBUS_B** pth (46, 56) ↔ track (95, 112); **VIN** track (21, 20) ↔ track (12, 7); **VIN** via (20, 57) ↔ track (28, 82); **VIN_SNS** track (28, 24) ↔ pad 2 of U21 (25, 18)

(board coordinates in mm from the top-left corner)

**What is left is the channel ↔ logic crossing and a few long logic runs.** Most of the open lines run between the drivers / LM5069
parts in the power band (the channel x 58–88 and the pocket) and the logic area below y 63, through the corridor at y 50–62 (F.Cu x 61–88; W27a
also opened B.Cu y 55–60 by narrowing the PGND link under the channel); the rest are long logic runs (timer block ↔ its switches, the Pi
connector side). They are finished by another router pass (`--continue` → Freerouting → `--ses`; note: a continuation DSN with zero-length
tracks made Freerouting 1.9 hang at load, the generator now drops them) or by hand in pcbnew before ordering. The DRC has no other error
with them open, and every routed connection is in the Gerbers. **Not orderable until this list is empty.**

## Tooling and how to reproduce

- **KiCad 7.0.11** from Ubuntu noble (`apt-get install -y kicad`; pulls kicad-symbols / kicad-footprints 7.0.11 and `kicad-cli`). SKiDL was not used: the generator writes KiCad's S-expression files directly (no extra dependency, exact control of symbol, footprint and fields).
- **kicad-cli 7.0.11 has no `sch erc` and no `pcb drc`** (both arrived in KiCad 8.0; the KiCad 8 PPA and Flathub are blocked from this environment). So:
  ERC = eeschema's own ERC dialog driven headless in a virtual X server (`apt-get install -y xvfb xdotool imagemagick`, `python -m rnd.kicad_erc_gui`), plus a netlist-level ERC with KiCad's default pin-conflict matrix (rnd/kicad_check.py) that runs on every generation;
  DRC = `pcbnew.WriteDRCReport` from KiCad's python module (rnd/kicad_pcb.py, system `/usr/bin/python3`, which has `pcbnew`). On KiCad 8+ use `kicad-cli sch erc` / `kicad-cli pcb drc` on the same files.
- **Routing: Freerouting 1.9.0** (GitHub release jar, Java 21 from `apt-get install -y default-jre`; it needs a display even in batch mode, so it runs under `xvfb-run`). rnd/kicad_pcb.py exports a Specctra DSN in which the power copper is a set of keepouts and the pins the zones already join are left out of the network, runs Freerouting, reads its SES back (its own parser: `pcbnew.ImportSpecctraSES` needs the GUI board in KiCad 7), then fills the zones. A full run takes ≈ 1 h on one core, so it can run apart: `--dsn-only`, then the printed `xvfb-run … java -jar freerouting-1.9.0.jar -de … -do … -mp 30 -mt 1 -oit 100`, then `--ses <file>`. The jar is `$PIP_FREEROUTING_JAR` or `~/.cache/pip_freerouting/freerouting-1.9.0.jar` (downloaded if missing); not committed.
- **Net classes:** pcbnew's standalone `LoadBoard` does not apply the project's net-class patterns and its `Save` rewrites the .kicad_pro without them (the W20b project had lost them that way: its DRC ran everything as Default). rnd/kicad_pcb.py now assigns Default / POWER / GATE itself before the DSN export and the DRC, and writes them back into the .kicad_pro after every save.
- First run of pcbnew on a fresh machine: `cp /usr/share/kicad/template/fp-lib-table ~/.config/kicad/7.0/` (eeschema's first-run dialog creates the symbol table; rnd/kicad_erc_gui.py clicks it).

```
python -m rnd.kicad_board --pcb      # schematic + project + netlists + PDF + BOM + cross-check + netlist ERC, then the PCB (placement, Freerouting, zones, DRC, fab/)
/usr/bin/python3 -m rnd.kicad_pcb --dsn-only                          # PCB placement + DSN only; prints the Freerouting command
/usr/bin/python3 -m rnd.kicad_pcb --ses hardware/safety_board/out/route/safety_board.ses   # import that route, fill, DRC, fab/
python -m rnd.kicad_erc_gui          # KiCad's own ERC (eeschema under Xvfb) → safety_board_erc_kicad.rpt
python -m rnd.kicad_check            # cross-check only (after a generation)
```

W27a flow (what produced this revision): `python -m rnd.kicad_board` → `/usr/bin/python3 -m rnd.kicad_pcb --dsn-only` (placement + the locked
pre-route) → Freerouting on `out/route/safety_board.dsn` (`-mp 6`, under 100 min) → `/usr/bin/python3 -m rnd.kicad_pcb --ses <file>` (import,
leftover router, net-tie ends, fills, the post-fill zone-net pass, DRC with the classes, fab/). Switches: `PIP_PCB_H` (board height, 160),
`PIP_PCB_SWAPS` (placement swaps, 120000), `PIP_PCB_PREROUTE=0` / `PIP_PCB_PATCH=0` (skip the generator's pre-route / leftover router),
`PIP_PCB_RIP` (rip-ups allowed for the stop-path nets, 30), `PIP_FR_UNLOCK=1` (continuation DSN without "fix" wiring).

Files: rnd/kicad_board.py (design model + schematic writer), rnd/kicad_symbols.py (project symbol library), rnd/kicad_sexp.py (S-expression reader / writer, library flattening), rnd/kicad_check.py (cross-check + netlist ERC), rnd/kicad_pcb.py (board: placement, zones, Freerouting round trip, DRC, fabrication outputs), rnd/kicad_erc_gui.py (GUI ERC). **Do not edit the .kicad_sch files by hand**: change electrical.py (or the drawing layer in kicad_board.py) and regenerate. If electrical.py's table changes in a way the drawing assumed (a part, a net, a value with no constant), `need()` stops the generator with the row that drifted.

## How the drawing follows electrical.py

- **Parts**: every ref in electrical.md's ref table and block diagram is a symbol; the KiCad field `NetlistRef` gives the electrical.py ref (block) it implements, `Origin` says `netlist v5` (`netlist v5 (glue gate, N11)` for the named boolean gates) or `added: <why>`, `Location` board / chassis, `Variant` all / robot (base channel, not fitted on the M1 bench) / M1, `Basis` where its value comes from.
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
| Clamp | R1–R3 (chassis) ∥ D4–D6, Q1–Q3, R11–R13 (R_G), pull-downs, C2, D3, R6; U7 OR3 → U9; U16; U4 (OV, PRE_OK) + TL431B |
| Logic | U30 + U5 watchdog; S1b·S2b chain + U13; aux opto U12 → U58 → AUX_RAW → debounce U29 → AUX_DB; STOP / ARM / CLR̄ glue; SB1 debounce; U10 LATCH (+ U34 brown-out), U28 RUN; K2_DRIVE, U11; U15, U52, U6 FORCE; U8 + U57; U17 + U51 DISC; U18 UV12; U19's comparator U53 (OC) |
| Base (robot only) | U20 + U27; Q9 / U21 LM5069-1 + shunt; F4; R7 ∥ D7, Q10, C4, R8; U23, U24, U25, U56 → U31; U22 WD_B; U26 DISC_B; Q11 caster solenoid driver |
| Connectors | K1 coil/aux J13; mushroom harnesses J14 / J15 and S1, S2 (4 NC each); ARM J16 + SB1; TH1 J17; U20 harness J19; Pi J18; mounting holes |

**Test points** (safety_board_tests.md): TP1 VBUS, TP2 VBUS at the dummy bank (off-board probe point on ARM_LEAD), TP3 Q1 drain, TP4 Q1 gate, TP5 WD_OK, TP6 Q4 gate, TP7 Q4 drain, TP8 AUX_RAW, TP9 FORCE, TP10 LATCH, TP11 K2_DRIVE, TP12 AUX_DB, TP13 RUN. Added: TP14 +12 V and TP15 +3V3 (T0), TP16 VBUS_B, TP17 Q9 enable, TP18 Q10 gate, TP19 FORCE_B, TP20 DISC_B, TP21 WD_B (T17–T19), TP22 PRE_OK, TP23 OV, TP24 PRE_TIMEOUT, TP25 DISC, and scope-ground points TP26 GND, TP27 PGND at Q1, TP29 PGND at Q4.

## What the G-SB reviewers get (and what is still open)

1. **The revision to review:** commit `abac6de99ec6d0cd793ed158721aaec27175caa2` on this branch (W27a; gate evidence item 2): electrical.md / electrical.py netlist v5 with the D32 board timer pair, safety_board_sim.md as re-run, the KiCad project in hardware/safety_board/ and its fab/ outputs. Their own `python -m rnd.safety_board_sim` re-run (evidence item 5) reproduces safety_board_tests.md except T11 / T12's last digits (the twin's mass after W25b) until the tests owner refreshes it.
2. **The values in *For the reviewers*** above, each with its source; the TI / Microchip numbers there come from web-search extracts and are to be re-read from the PDFs.
3. **The layout items in *PCB*:** clamp-loop inductance (ESTIMATE), the Q6 / Q9 pin necks, gate traces under the package bodies, the star point and Kelvin taps, the creepage choices, and anything listed under *Routing status*.
4. **Not in this revision (owner / lead / tests-owner calls):** the K1 coil current (sizes F5 and Q4's dissipation); the G5LE-1 coil current (Q5's base drive); safety_board_tests.md T17 for the board timers and the proposed power-up test T17b (*W27a* above; T4's "R3" → "R5" is done); the board outline (240 × 160 mm) against the base's power-board envelope in the CAD (rnd/parts/base.py `PB_X / PB_Y`: 90 × 56 mm, already far smaller than W22b's 240 × 135: the base owner places the board).
5. The review itself: route D (owner primary, owner's father second, D30), each signing separately; this page does not review, sign or close anything.
