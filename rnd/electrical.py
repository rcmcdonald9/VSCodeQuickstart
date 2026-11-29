"""Electrical architecture: 24 V distribution, fusing, e-stop chain, CAN/TTL buses, connectors.  python -m rnd.electrical

Bus currents are estimated per motor as (mechanical power + copper loss) / bus voltage.
Motor constants are ESTIMATEs back-calculated from the specs: GIM6010-8 5 N·m at 10.5 A continuous → Kt ≈ 0.48 N·m/A
at the output, and a phase resistance of ~0.35 Ω.
"""
from __future__ import annotations

import math
import os
from pathlib import Path

from .params import BASELINE, CASTER_RELEASE, SPECS, G, act
from .dock_sim import PADS_V2 as _PADS, PAD_W as DOCK_PAD_W

DOCK_PADS = {n: (z, h) for n, z, h in _PADS}      # Neon #2 F12 pad layout (rnd/dock_sim.py; the CAD track adopts it)

DOCS = Path(__file__).resolve().parent.parent / "docs" / "rnd"
V_MIN, V_NOM = 20.0, 22.2           # 6S: 3.33 V/cell cut-off, 3.7 V/cell nominal
GIM = dict(kt=5.0 / 10.5, r=0.35)   # ESTIMATE
J4310 = dict(i_nom=2.5, i_peak=7.5)  # actuators.yaml


def gim_bus_current(torque, speed_rad_s, name="GIM6010-8"):
    """Bus current (A) of one drive at the motor output: (mechanical power + copper loss) / V_MIN. Constants: MOTOR_CU."""
    kt, r = MOTOR_CU.get(name, (GIM["kt"], GIM["r"]))
    i = torque / kt
    return (torque * speed_rad_s + i * i * r) / V_MIN


STS_STALL_A, BUCK_EFF = 2.7, 0.90    # STS3215-C018 stall current at 12 V (actuators.yaml); D14 24 → 12 V buck efficiency (ESTIMATE)


def arm_currents(d=BASELINE, motors=None, servos=False):
    """One arm's 24 V branch (A): the four belt / inline joints from params (or `motors` {joint: (actuator, ratio)}), the
    DM-J4310 wrist pitch and, with `servos`, the two STS3215 behind the elbow node's 12 V buck (D14; on the M1 bench the
    buck hangs on the arm branch). Rows: (joint, actuator, rated-run A, peak-stall A).
    - sustained: every big joint at 50 % of (rated torque at rated speed) + the wrist at its nominal current (+ servos at 30 % of stall);
    - peak, drive limit = peak torque: the two worst joints stalled at peak + the other two at rated run + wrist peak (+ both servos stalled);
    - peak, drive limit = rated (bring-up's default, bringup.yaml `limit: rated`): every big joint at rated torque and rated
      speed at once + the wrist at rated (+ both servos stalled)."""
    js = dict(d.arm.joints)
    js.update(motors or {})
    rows = []
    for j in ("shoulder_pitch", "shoulder_roll", "upper_yaw", "elbow"):
        name, _ = js[j]
        g = act(name)
        rows.append((j, name, gim_bus_current(g["rated"], g["speed"], name), gim_bus_current(g["peak"], 0.0, name)))
    run = [r[2] for r in rows]
    stall_gain = sorted((r[3] - r[2] for r in rows), reverse=True)
    sv_pk = 2 * STS_STALL_A * 12 / V_MIN / BUCK_EFF if servos else 0.0
    w_pk, w_nom = J4310["i_peak"] * 24 / V_MIN * 0.5, J4310["i_nom"] * 24 / V_MIN * 0.5
    cont = 0.5 * sum(run) + J4310["i_nom"] * 0.5 + 0.3 * sv_pk
    peak = sum(run) + sum(max(x, 0.0) for x in stall_gain[:2]) + w_pk + sv_pk
    peak_rated = sum(run) + 2 * w_nom + sv_pk
    return dict(rows=rows, cont=cont, peak=peak, peak_rated=peak_rated, servos=sv_pk)


def branches(d=BASELINE):
    g = act("GIM6010-8")
    rated_run = gim_bus_current(g["rated"], g["speed"])        # rated torque at rated speed
    peak_stall = gim_bus_current(g["peak"], 0.0)                # peak torque, stalled (worst copper loss)
    ac = arm_currents(d)                                        # the arm's real motor set (inline GIM8108-36 roll by default)
    arm_cont, arm_peak = ac["cont"], ac["peak"]
    names = [r[1] for r in ac["rows"]]
    arm_name = " + ".join(f"{names.count(n)} × {n}" for n in dict.fromkeys(names)) + " + DM-J4310"
    base_cont, base_peak = 4 * gim_bus_current(0.8, 12.6), 2 * peak_stall + 2 * rated_run     # carpet cruise; threshold climb
    lift_cont, lift_peak = gim_bus_current(2.4, 12.6), peak_stall
    servo12 = 6 * 2.7 * 12 / V_MIN * 0.3                        # 6 × STS3215, 30 % of stall on average
    logic = (5 * 5 + 15) / V_MIN                                 # Pi 5 (5 V 5 A max) + cameras / lidar / CAN adapters
    # arm fuse 15 → 20 A slow-blow (Fable M2): the sustained figure is ≈ 12.5 A with the inline roll; 15 A left no margin
    rows = [("Base: 4 wheel cartridges", base_cont, base_peak, 20), (f"Left arm: {arm_name}", arm_cont, arm_peak, 20),
            (f"Right arm: {arm_name}", arm_cont, arm_peak, 20), ("Lift cartridge + pawl solenoid", lift_cont, lift_peak, 10),
            ("12 V DC-DC → 6 × STS3215 (wrists, grippers, head)", servo12, 6 * 2.7 * 12 / V_MIN * 0.6, 7.5),
            ("5 V DC-DC → Pi 5, cameras, lidar, CAN/TTL adapters", logic, logic * 1.3, 5),
            ("Reserved: 24 → 19 V 3 A DC-DC → Jetson-class AI computer (D10, AI phase)", 15 / V_MIN, 25 / V_MIN, 3)]
    return rows


# ---------------------------------------------------------------------------------------------------------------------
# A5 v2 (Astra review #2b findings 17 + 18): regen clamp sized by energy and pulse rating, switched pre-charge,
# category-0 drop protection, watchdog timing budget.
# ---------------------------------------------------------------------------------------------------------------------
PAYLOAD_20LB = 4.536                 # kg, R2c (owner: 20 lb carried two-handed) -> 2.27 kg per hand
D20 = {"shoulder_pitch": ("GIM8108-8", 3.0), "elbow": ("GIM8108-8", 3.0)}   # D20: GIM8108-8 at pitch + elbow, both 3:1
V_FULL = 25.2                        # 6S full pack (4.20 V/cell); also the bench PSU setting
V_DRIVE_MAX = 28.0                   # GIM6010 manual: 12-28 V (actuators.yaml); design limit for every driver on the bus
KV_OUT = {"GIM6010-8": 420 / 24,     # rpm/V at the output: 420 rpm max at 24 V (actuators.yaml, SteadyWin manual)
          "GIM8108-8": 6.67,         # rpm/V at the output (openelab listing; aifitlab gives 6.04: the faster one is the worst case)
          "GIM8108-36": 62 / 24}     # ESTIMATE: no-load ≈ 1.3 × the 48 rpm rated (SDC303, 24 V); no published no-load speed
J_ROTOR = {"GIM6010-8": 6e-5, "GIM8108-8": 1.5e-4, "GIM8108-36": 1.5e-4}   # kg·m² at the motor shaft: ESTIMATE (outer rotor, Ø60/Ø81 class)
MOTOR_CU = {"GIM6010-8": (5.0 / 10.5, 0.35),        # output Kt (N·m/A), phase R (Ω): ESTIMATE (as GIM above)
            "GIM8108-8": (7.5 / 7.0, 0.25),         # 7.5 N·m rated at 7 A nominal (listing); R ESTIMATE
            "GIM8108-36": (3.86, 0.22)}             # SDC303: 3.86 N·m/A at the output, 9.2 A nominal, 34.1 A stall, 0.22 Ω (reseller spec tables, 2026-11-27 search)
COVER_KG = 0.5                       # D23 joint covers per arm (ESTIMATE, D23)
INERTIA_MARGIN = 1.15                # distributed-body inertia on top of the point masses (ESTIMATE)
# Clamp resistor. Was 3 × Vishay Dale RH-50 (aluminium-housed WIREWOUND: inductive, a few µH; Neon review #2 finding 1).
# Now 3 × Vishay Dale NH-50, the same housing with an Ayrton-Perry non-inductive winding; Vishay: the NH versions "have the
# same physical and electrical specifications" as the RH (50 W on the reference heatsink, short-time overload 5 × rated
# for 5 s; RH/NH datasheet 30201, Mouser RH/NH product page; resistance range down to 0.05 Ω, so 0.56 Ω exists).
# Price ESTIMATE: no 0.56 Ω NH-50 listing seen; IBS NH05050R00FE02 $15.01 (10-wk lead), Future NH05025R00FE02 $42.30
# (2026-11-27 search snapshots) → $30.
NH50 = dict(p_rated=50.0, overload=5.0, t_overload=5.0, price=30.0, L=1.0e-6)   # L: non-inductive winding + leads, ESTIMATE
RH50 = dict(p_rated=50.0, overload=5.0, t_overload=5.0, price=15.0, L=5.0e-6)   # RH: still the pre-charge R5 (netlist v4: 'R3') + dummy load (relay-switched); L ESTIMATE (2–5 µH, not published)
# Freewheel path (finding 1): a Schottky across each clamp resistor carries the winding + lead current when the MOSFET
# turns off, so the drain sees V_bus + V_F + L_loop·di/dt instead of L_res·di/dt.
FREEWHEEL = dict(name="Vishay VS-40CPQ060-N3 (60 V, 2 × 20 A common-cathode Schottky, TO-247AC, both legs in parallel)",
                 ifsm=3200.0, vf=0.6, price=1.9,
                 src="Vishay datasheet (IFSM 3200 A at 5 µs sine, VF 0.49 V at 20 A per leg); RS UK £37.00 per tube of 25 (2026-11-27 search)")
# Comparator (finding 1): the TLV3702 is a nanopower part, 36 µs propagation delay (TI product page); the TLV3202 is 40 ns
# typical, 55 ns max over −40…125 °C at 5 V / 15 pF (TI SBOS561C), push-pull, 2.7–5.5 V. Same dual pinout class.
COMP = dict(name="TI TLV3202 dual push-pull comparator (40 ns typ, 55 ns max)", t_pd=55e-9, src="TI SBOS561C")
COMP_OLD = dict(name="TI TLV3702 (nanopower)", t_pd=36e-6, src="TI TLV3702 product page: 36 µs")
CMP_FILTER, T_ON_MIN = 2e-6, 50e-6     # comparator divider RC; minimum clamp on-time (one-shot ORed into the gate): safety_board_sim.py
T_SW, L_LOOP = 0.3e-6, 30e-9         # gate-resistor-set MOSFET switching time; MOSFET–diode–film-cap loop inductance (ESTIMATE: tight layout)
IRFB7530_VDS = 60.0
# Thresholds (finding 1 asked for ~0.8 V of hysteresis): with ± 1 % on the threshold, 0.8 V cannot satisfy both "off above a full
# pack" (v_on·0.99 − h > 25.2 V) and "peak ≤ 28 − 0.5 V" (v_on·1.01 + h ≤ 27.5 V): those need h ≤ 0.6 V. Netlist v3 used 26.4 V / 0.6 V
# (on at 27.0, off at 25.8 V). Astra review #3 / rnd/safety_board_sim.py: (1) as drawn the clamp rings at MHz, because its own turn-on
# step at the board node (≈ 146 A × C1's ESR + the film cap's sag ≈ 2 V) is bigger than the 1.2 V window: a 2 µs divider filter and a
# 50 µs minimum on-time fix it, and the on-time (not the hysteresis) now sets the swing; (2) the drives sit 1–3 V above the board
# (regen current × harness R), so the window moves down: on at 26.0 V, off at 25.7 V (v_on 25.85 ± 0.15; ± 1 %: off ≥ 25.44 V > 25.2 V).
CLAMP = dict(v_on=25.85, v_tol=0.01, hyst=0.15, n_res=3, r_each=0.56, adiabatic=0.25,
             mosfet="3 × Infineon IRFB7530PbF (60 V, 2.0 mΩ max, 195 A package limit; one per resistor)")
N_DRIVERS = {"robot": 15, "M1": 5}   # 13 GIM + 2 DM-J4310; M1: 4 GIM + 1 DM-J4310
C_BULK, C_DRIVER = 4700e-6, 470e-6   # the bus capacitor + per-driver input capacitance (ESTIMATE, not published)
I_IDLE_DRIVER = 0.04                 # A per driver at 24 V, logic only (ESTIMATE)
# Contactor: TE Kilovac ALEV100 (24 V coil, 100 A, 1 Form A aux contact 2 A @ 30 VDC). LEV100 family: release 10 ms,
# operate 25 ms max (DigiKey / Xonelec listings of LEV100A5ANG; ALEV100 datasheet 2025-02). LEV100A5ANG ≈ $92 (Master Electronics).
CONTACTOR = dict(name="TE Kilovac ALEV100 (24 V coil, 1 Form A aux)", t_release=0.010, t_operate=0.025, price=110.0)
# K1 aux bounce at closing (Fable #2 M2: AUX had no debounce). No bounce figure was found in the ALEV100 / LEV100 listings
# (2026-11-28 search; the TE datasheet host was unreachable from here): ESTIMATE for a sealed armature contactor with a
# snap-action aux, a burst ≤ 3 ms after first contact whose longest closed interval is ≤ 1 ms. Board test T3 records the
# real burst on TP8 (20 closings) and the filter below is re-sized if it is longer.
K1_BOUNCE = dict(burst=0.003, closed_max=0.001, src="ESTIMATE (ALEV100 bounce not published in the listings found; T3 measures it)")
# AUX debounce (netlist v4, Fable #2 M2): AUX_RAW (U12 opto) → R_c into C_db, with a BAT54 + R_d discharge path, → U29
# 74LVC1G17 Schmitt → AUX_DB. Slow to rise (AUX_DB goes high only after the contact has stayed closed for t_stable: every
# bounce gap empties C_db through R_d and restarts it), fast to fall (an opening reaches FORCE in < 0.5 ms). Thresholds:
# SN74LVC1G17 family table at VCC 3.0–3.6 V taken wide (VT+ 1.3–2.2 V, VT− 0.6–1.5 V, ΔVT ≥ 0.4 V): ESTIMATE until the reviewer re-derives them.
AUX_DEBOUNCE = dict(r_c=100e3, r_d=4.7e3, c=47e-9, tol=0.10, vcc=3.3, v_floor=0.2, vt_pos=(1.3, 2.2), vt_neg=(0.6, 1.5), hyst_min=0.4,
                    parts="R_c 100 kΩ 1 %, R_d 4.7 kΩ 1 % + BAT54, C_db 47 nF C0G, U29 74LVC1G17")
# K1 discrepancy monitor U17: XOR(Q4 gate, AUX_DB) for longer than this → FORCE + LATCH cleared. Was 30 ms with a raw AUX; with
# the debounce it must outlast operate + bounce + the slowest t_stable (else every ARM trips it), and a welded K1 must still be
# caught within one SW2 budget of the coil going off. RC + comparator: ± 10 % (1 % R, 5 % C0G / film C, threshold ratio).
DISC_WINDOW = dict(t=0.040, tol=0.10)
# U10 (LATCH) terms: ONE definition, used by the netlist, the nets table and the review checklist (Fable #2 M2 found two).
U10_D = "S1b ∧ S2b ∧ WD_OK ∧ TH1 ∧ ¬AUX_DB (robot: ∧ WD_B)"
U10_CLR = "¬(STOP ∨ FORCE ∨ POR ∨ PRE_TIMEOUT ∨ DISC ∨ UV12 ∨ OC), STOP = ¬S1b ∨ ¬S2b ∨ ¬WD_OK ∨ ¬TH1 (robot: ∨ ¬WD_B)"


def aux_debounce():
    """AUX_RAW → AUX_DB filter at its tolerance corners: delays, what it rejects, and the discrepancy window it forces."""
    D = AUX_DEBOUNCE
    tc, td = D["r_c"] * D["c"], D["r_d"] * D["r_c"] / (D["r_d"] + D["r_c"]) * D["c"]
    vcc, vf = D["vcc"], D["v_floor"]
    lo, hi = 1 - D["tol"], 1 + D["tol"]
    rise = lambda tau, vt, v0=0.0: tau * math.log((vcc - v0) / (vcc - vt))
    fall = lambda tau, vt, v0=vcc: tau * math.log((v0 - vf) / (vt - vf))
    t_stable = (rise(tc * lo, D["vt_pos"][0]), rise(tc * hi, D["vt_pos"][1]))
    t_fall = (fall(td * lo, D["vt_neg"][1]), fall(td * hi, D["vt_neg"][0]))
    closed_reject = rise(tc * lo, D["vt_pos"][0], vf)       # fast corner: the longest closed interval (from an emptied C_db) that stays below VT+
    gap_reject = fall(td * lo, D["vt_neg"][1])              # fast corner: the longest open glitch while running that is ignored
    B, W = K1_BOUNCE, DISC_WINDOW
    need = CONTACTOR["t_operate"] + B["burst"] + t_stable[1]
    w = (W["t"] * (1 - W["tol"]), W["t"] * (1 + W["tol"]))
    checks = [("bounce: longest closed interval rejected (fast corner) vs the ESTIMATE", closed_reject, 1.5 * B["closed_max"], closed_reject >= 1.5 * B["closed_max"]),
              ("opening → AUX_DB low, slow corner (adds to the stop chain and to T7)", t_fall[1], 0.001, t_fall[1] <= 0.001),
              ("discrepancy window, low corner vs operate max + bounce + slowest t_stable (no nuisance trip at ARM)", w[0], need, w[0] >= need),
              ("discrepancy window, high corner: a welded K1 caught after the coil goes off", w[1], SW2_BUDGET, w[1] <= SW2_BUDGET)]
    return dict(tau_c=tc, tau_d=td, t_stable=t_stable, t_fall=t_fall, closed_reject=closed_reject, gap_reject=gap_reject,
                need=need, window=w, checks=checks, ok=all(c[3] for c in checks))
# Watchdog: SN74LVC1G123 retriggerable monostable on its own 3.3 V LDO, t_w ≈ R·C (TI SLVA720); retriggered by the
# heartbeat edge the Pi emits only after a complete healthy 500 Hz cycle (sw/safety.py heartbeat_ok()).
ROOT = Path(__file__).resolve().parent.parent
_BU = __import__("yaml").safe_load((ROOT / "sw" / "config" / "bringup.yaml").read_text())
JITTER = ROOT / "docs" / "sw" / "loop_jitter.json"     # python -m sw.loop_jitter (measured on this machine)
# Watchdog timeout: sw/config/bringup.yaml watchdog_s (one value for the board, the virtual bench and the bring-up check).
# Was 8 ms (four missed cycles): the measured loop (sw/loop_jitter.py) already reaches 7.9 ms between heartbeats with the
# cores loaded, so 8 ms would trip on jitter (Fable review M2) and every trip is a category-0 drop.
WATCHDOG = dict(t_nom=float(_BU.get("watchdog_s", 0.025)), tol=0.20, loop_hz=float(_BU["control_hz"]))
WD_RULE = dict(k_tail=3.0, k_max=2.0, step=0.005)   # timeout ≥ max(3 × p99.99, 2 × longest gap) of the loaded run, in 5 ms steps
SW2_BUDGET = 0.050                                  # heartbeat lost → no drive torque (SW2)
R_PRE, T_PRE_TIMEOUT = 3.3, 1.0      # switched pre-charge: RH-50 3.3 Ω through a 10 A / 30 VDC relay; 1 s timeout
T_FORCE = 0.100                      # forced bus discharge: a one-shot this long on the contactor's opening edge (not a level)
R_BLEED = 1000.0                     # permanent bus bleeder, 1 kΩ 3 W: bus to < 10 V in ≈ 7 s after any stop (no one-shot needed)
# Bench supply (Fable M2: the 10 A CC supply was a third of the arm's own peak). Mean Well SE-1000-24: 24 V 41.7 A, output
# adjustable (set 24.0–25.2 V). Overload (Neon review #2 check, 2026-11-27): the SE-1000 spec gives 105–125 % of rated power
# with "shut down o/p voltage, re-power on to recover" (Mean Well SE-1000 catalogue excerpt; the SE-1000-12 test report
# shows the shutdown at 116 %): a LATCHED shutdown, not constant-current limiting as this file said before.
# Prices: Bravo Electro $174.80, Master Electronics $170.13 (2026-11-27 search snapshots).
BENCH_PSU = dict(name="Mean Well SE-1000-24 (24 V 41.7 A, 1 kW)", i_max=41.7, trip=(1.05, 1.25), price=174.80,
                 src="Bravo Electro $174.80; Master Electronics $170.13 (2026-11-27 search snapshots)")
CC_PSU = dict(name="adjustable 0–30 V / 10 A CC/CV bench supply", i_max=10.0, price=65.71, src="Newegg generic 30 V 10 A CC/CV $65.71 (2026-11-27)")
BENCH_FUSE = 20                      # A, ATO on the arm lead (14 AWG silicone)
# Main fuse F1 (finding 1: a 40 A ATO carries 41.7 A, 104 %, indefinitely: Littelfuse ATO 110 % = 100 h minimum, 135 % =
# 0.75–600 s, 200 % = 0.15–5 s, 350 % = 0.08–0.5 s). Sized for the ROBOT pack now: ≥ 1.25 × the pack's worst sustained,
# carries the 74 A peak, and backs up the BMS's short-circuit trip. On the bench no fuse can operate before the supply's own
# latched shutdown (≤ 52 A), so the supply is the bench over-current device and the wiring is sized for its trip current.
MAIN_FUSE = dict(name="60 A MIDI bolt-down slow-blow (Littelfuse 498 class) + holder", rating=60, price=13.0, src="ESTIMATE")
ATO_CURVE = {1.10: (360000, None), 1.35: (0.75, 600), 2.00: (0.15, 5), 3.50: (0.08, 0.5)}   # Littelfuse ATO 3–40 A (s)
# Pack + BMS (Neon review #2 finding 11). The Lumenier NAV 6S 10 Ah 21700 (6S2P, XT60) is an FPV pack with no BMS: 35 A
# continuous at an 80 °C cut-off (20 A without one), 90 A burst (RaceDayQuads / GetFPV listings, 2026-11-27 search). The
# old external BMS was a "40 A JK class" ESTIMATE (trips on the 74 A peak). Now JK-B2A8S20P-HC: 4–8S, 200 A continuous,
# 350 A peak, 2 A active balance, CAN + RS485, two NTC inputs (nkon.nl €83.95; 18650batterystore $145, sold out).
PACK = dict(name="Lumenier NAV 6S 10 Ah 21700 (6S2P of 5 Ah cells, ESTIMATE)", cont=35.0, cont_nocut=20.0, burst=90.0, cells_p=2,
            dcir_cell=0.015, ocv50=3.65, price=150.0, src="racedayquads.com / getfpv.com listings (35 A cont. with 80 °C cut-off, 90 A burst)")
BMS = dict(name="JK-B2A8S20P-HC smart BMS (4–8S, 200 A cont. / 350 A peak, 2 A active balance, CAN + RS485, 2 × NTC)",
           cont=200.0, peak=350.0, price=95.0, src="nkon.nl €83.95 (≈ $95 incl. shipping share, ESTIMATE); 18650batterystore $145 (sold out)")
R_PATH = 0.010                       # BMS MOSFETs + XT90 + 10 AWG pack leads (Ω, ESTIMATE)
# Software pack-current budget (the supervisor sums the drives' estimated bus currents and scales the torque limits):
SW_PACK = dict(i_peak=70.0, i_avg=28.0, t_avg=30.0, t_cell_max=60.0)   # A instantaneous; A over a 30 s rolling mean; °C cell (BMS NTC)
V_UVLO = 10.0                        # driver under-voltage lockout: ESTIMATE (GIM range starts at 12 V)
# ---- Base channel for the category-1 base stop (W14a docs/sw/base_stop.md; W15 electrical, rnd/safety_board_sim.py §6).
# The base no longer hangs after K1: it has its own solid-state switch from VIN whose enable runs through the OFF-delay
# safety contacts of a rated time-delay safety relay (the hardware SS1 ceiling). Any board STOP or e-stop starts the delay;
# the base ramps (supervisor, or the drives' own CAN-timeout quick-stop) while its power stays on; the relay then removes
# base power whatever the software does. Never a capacitor hold-up (electrical.md *Stop category*).
BASE_SS1_G9SA = dict(t_set=2.0, tol=0.10, t_lo=1.8, t_hi=2.2, kind="omron",
                     name="Omron G9SA-321-T075 AC/DC24 time-delay safety relay (dual-channel input, OFF-delay safety contacts "
                          "settable 0.5–7.5 s, set 2.0 s)", price=501.38,
                     src="DigiKey $501.38 (13-week lead), RS UK £344.61 ex VAT (2026-11-28 search); OFF-delay accuracy not found in the listings: "
                         "± 10 % ESTIMATE, board test T17 measures it")
# ---- D32 (owner, 2026-11-28: "definitely the timers for now"): U20 = two independent board-level OFF-delay timers,
# cross-checked at power-up, set 2.25 s ± 20 %, not a certified part. PIP_BASE_TIMER=board (default); "omron" (alias "g9sa",
# the rnd/m1_kit.py / bom.py key) keeps the G9SA. W27a draws it (rnd/kicad_board.py) and models it (rnd/safety_board_sim.py).
#  A  RC timer: R·C from the timer rail, held at 0 V by an NMOS while the inputs are OK, compared with BT_REF = k·VDD
#     (ratiometric: the RC and the reference share the rail). 1 MΩ 1 % · 2.2 µF film (± 5 %, ± 2 % over temperature).
#  B  crystal counter: 32.768 kHz Pierce oscillator in a 74HC4060 (free-running), Q10 = 32 Hz clocks a 74HC4040 held in
#     reset while the inputs are OK; count 72 (Q6 ∧ Q3) ends it and gates its own clock off: (71, 72] / 32 Hz = 2.219–2.250 s.
#  Cross-check: XOR(EN_A, EN_B) for longer than the window W (RC 340 kΩ · 1 µF to the same BT_REF) latches BT_FAULT; both
#     timers must have expired once after power-up (BT_PROVEN) before either switch may close; a POR window holds both
#     timers in reset while the crystal starts, so they start together and the first cross-check runs at every power-up.
#  Switches: two BSS84 P-MOSFETs in series +24V_L → U21 EN, each driven (through an MMBTA06) by its own timer's gate.
#  Supply: its own 3.3 V (U35 L78L33 from +24V_L, as the G9SA ran from +24V_L): a dead logic rail (U2 / U3 / F2) clears
#     LATCH, which starts the delay, instead of dropping the base at once (a hard base stop tips the robot, tip.md).
BOARD_TIMER = dict(
    t_set=2.25, tol=0.20, kind="board",
    A=dict(r=1.00e6, r_tol=0.01, c=2.2e-6, c_tol=0.05, c_temp=0.02, r_top=10.0e3, r_bot=17.8e3, rd_tol=0.01, v_os=5e-3, vdd=3.3,
           i_leak=10e-9),            # comparator offset (TLV3202 ≤ 5 mV), reset-FET + board leakage at 3 V ≤ 10 nA (ESTIMATE)
    B=dict(f=32768.0, ppm=150e-6, div=1024, count=72),   # ± 150 ppm: tolerance + temperature + ageing of a tuning-fork crystal (ESTIMATE)
    W=dict(r=340e3, c=1.0e-6, r_tol=0.01, c_tol=0.05, v0=(0.0, 0.15)),   # film ± 5 %; the diode reset leaves 0–0.15 V on the window cap (ESTIMATE)
    por=dict(r=3.3e6, c=1.0e-6, c_tol=0.10, vt_pos=(1.3, 2.2)),          # 74LVC1G17 / 1G14 VT+ at 3.3 V (TI), as AUX_DEBOUNCE
    xtal_start=1.0,                  # s, 32.768 kHz tuning fork in a 74HC4060 Pierce at 3.3 V: ≤ 1 s (ESTIMATE; typ. 0.2–0.5 s)
    price=8.0,
    name="two independent board-level OFF-delay timers (A: RC 2.25 s on a TLV3202; B: 32.768 kHz crystal counter 74HC4060 + 74HC4040, "
         "count 72 of 32 Hz), cross-checked at every power-up (both must expire, within 0.35 s of each other), either one opens its own "
         "series switch in Q9's enable; set 2.25 s, ± 20 %, not a certified part",
    src="ESTIMATE ≈ $8 for both (DigiKey-class: TLV3202 $0.9, 74HC4060 + 74HC4040 $0.6, crystal $0.25, 2.2 µF + 3 × 1 µF film $1.6, "
        "L78L33 $0.3, 13 single gates / FFs $1.5, 2 × BSS84 + 2 × MMBTA06 + 2N7002 $0.4, passives $1); not a rated part")
BASE_TIMER = os.environ.get("PIP_BASE_TIMER", "board")
BASE_TIMER_KIND = {"board": "board", "omron": "omron", "g9sa": "omron"}.get(BASE_TIMER)
assert BASE_TIMER_KIND, f"PIP_BASE_TIMER must be board, omron (or g9sa), not {BASE_TIMER!r}"
BASE_SS1_ALT = BOARD_TIMER            # (old name)


def board_timer_values(bt=BOARD_TIMER):
    """D32 board timer pair: delay corners of A (RC) and B (crystal counter), the cross-check window, the POR window,
    and the checks: no nuisance fault at the corners, an undetected drift still inside ± 20 % of 2.25 s, POR > crystal start."""
    A, B, W, P = bt["A"], bt["B"], bt["W"], bt["por"]
    vdd = A["vdd"]

    def t_a(r, c, k, v_os, i_leak):
        v_inf = vdd - i_leak * r                     # leakage at the RC node lowers the asymptote
        return r * c * math.log(v_inf / (v_inf - (k * vdd + v_os)))
    k0 = A["r_bot"] / (A["r_top"] + A["r_bot"])
    t_nom = t_a(A["r"], A["c"], k0, 0.0, 0.0)
    ks = [A["r_bot"] * (1 + sb) / (A["r_top"] * (1 + st) + A["r_bot"] * (1 + sb)) for sb in (-A["rd_tol"], A["rd_tol"]) for st in (-A["rd_tol"], A["rd_tol"])]
    cc = A["c_tol"] + A["c_temp"]
    ta = [t_a(A["r"] * (1 + sr), A["c"] * (1 + sc), k, vo, il) for sr in (-A["r_tol"], A["r_tol"]) for sc in (-cc, cc) for k in ks
          for vo in (-A["v_os"], A["v_os"]) for il in (0.0, A["i_leak"])]
    a_lo, a_hi = min(ta), max(ta)
    per = B["div"] / B["f"]
    b_lo, b_hi = (B["count"] - 1) * per * (1 - B["ppm"]), B["count"] * per * (1 + B["ppm"])
    b_nom = (B["count"] - 0.5) * per

    def t_w(r, c, k, v0):
        return r * c * math.log((vdd - v0) / (vdd - k * vdd))
    tw = [t_w(W["r"] * (1 + sr), W["c"] * (1 + sc), k, v0) for sr in (-W["r_tol"], W["r_tol"]) for sc in (-W["c_tol"], W["c_tol"])
          for k in ks for v0 in W["v0"]]
    w_lo, w_hi, w_nom = min(tw), max(tw), t_w(W["r"], W["c"], k0, 0.0)
    mis_max = max(a_hi - b_lo, b_hi - a_lo)          # largest |tA − tB| of two healthy timers
    a_undet_lo = b_lo - w_hi                         # an A that drifts early is caught unless it is within W of B
    eff_lo = min(b_lo, a_lo, a_undet_lo)             # first switch to open: the earliest base-off time with no fault flagged
    eff_hi = min(b_hi, a_hi)                         # both healthy: the earlier of the two
    eff_hi_one = max(b_hi, a_hi)                     # one timer dead (flagged at once by the cross-check): the other one alone
    tp = [P["r"] * P["c"] * (1 + sc) * math.log(vdd / (vdd - vt)) for sc in (-P["c_tol"], P["c_tol"]) for vt in P["vt_pos"]]
    por_lo, por_hi = min(tp), max(tp)
    lo_lim, hi_lim = bt["t_set"] * (1 - bt["tol"]), bt["t_set"] * (1 + bt["tol"])
    checks = [("timer A nominal ≈ set point 2.25 s ± 1 % (s)", t_nom, bt["t_set"], abs(t_nom / bt["t_set"] - 1) <= 0.01),
              ("timer B (crystal) high corner ≤ set point + 1 % (s)", b_hi, bt["t_set"], b_hi <= bt["t_set"] * 1.01),
              ("largest healthy mismatch |tA − tB| < window low corner: no nuisance BT_FAULT (s)", mis_max, w_lo, mis_max < w_lo),
              ("earliest base-off with no fault flagged (A drifted early, still within W of B) ≥ − 20 % (s)", eff_lo, lo_lim, eff_lo >= lo_lim),
              ("latest base-off, one timer dead (the other alone; the cross-check flags it) ≤ + 20 % (s)", eff_hi_one, hi_lim, eff_hi_one <= hi_lim),
              ("POR window low corner > crystal start-up (both timers start together at power-up) (s)", por_lo, bt["xtal_start"], por_lo > bt["xtal_start"])]
    return dict(k=k0, a=(a_lo, t_nom, a_hi), b=(b_lo, b_nom, b_hi), w=(w_lo, w_nom, w_hi), mis_max=mis_max, eff=(eff_lo, eff_hi), eff_hi_one=eff_hi_one,
                por=(por_lo, por_hi), lim=(lo_lim, hi_lim), checks=checks, ok=all(c[3] for c in checks))


if BASE_TIMER_KIND == "board":
    _bv = board_timer_values()
    BASE_SS1 = dict(BOARD_TIMER, t_lo=_bv["eff"][0], t_hi=_bv["eff"][1])
else:
    BASE_SS1 = BASE_SS1_G9SA
BASE_SWITCH = dict(name="TI LM5069-1 hot-swap controller (latch-off) + IRFB7530 (60 V, 2 mΩ) + 1.5 mΩ sense", i_limit=35.0, t_soft=0.050,
                   price=9.0, src="ESTIMATE (DigiKey-class: LM5069 ≈ $4, IRFB7530 ≈ $3, shunt + passives ≈ $2)")
BASE_CLAMP_LEG = dict(name="1 × IRFB7530 + 1 × Vishay NH-50 0.56 Ω ∥ VS-40CPQ060-N3, TLV3202 (on 26.0 / off 25.7 V) + 2 µs filter + 50 µs "
                           "min on-time + UCC27517 gate driver; FORCE_B 100 ms on the base switch's opening edge", price=48.0,
                      src="ESTIMATE: NH-50 $30 (clamp line) + IRFB7530 $3 + VS-40CPQ060 $1.9 + TLV3202 / LVC1G123 / UCC27517 / passives ≈ $13")
DRIVE_QS = dict(a_default=0.3, a_max=0.5, can_timeout=float(_BU.get("can_timeout_s", 0.030)))   # wheel-drive quick-stop (m/s² at the rim): default / never above
LOGIC_MIN_W = 8.0                    # W, the always-on logic branch at its lowest (Pi 5 idle ≈ 3, lidar ≈ 2, screen ≈ 2, nodes ≈ 1): ESTIMATE
C_VIN_ROBOT = 1.0e-3                 # F on the robot's VIN side (BMS output, DC-DC inputs): ESTIMATE
# D18b caster-lock release on VBUS_B, per params PIP_CASTER_RELEASE (W15a D29 #9 adopted "cable": ONE 55 N JF-1264B pulling
# the 4 lock plates through cables; "four" = a 25 N JF-1039 per caster). JF-1039: 24 V 400 mA (BOM listing). JF-1264B current
# not in the listing: ≈ 1.1 A ESTIMATE (a 55 N 24 V frame solenoid of this class is ≈ 22 Ω / 27 W, e.g. Guardian T12x19).
CASTER_SOL = {"cable": dict(n=1, i_each=1.1, part="one 55 N JF-1264B pull solenoid pulling the 4 lock plates through Ø1 cables (D29 #9)", refs="Q11"),
              "four": dict(n=4, i_each=0.4, part="4 × 25 N JF-1039 pull solenoids, one per caster", refs="Q11–Q14")}[CASTER_RELEASE]
CASTER_SOLENOID_A = CASTER_SOL["n"] * CASTER_SOL["i_each"]     # A on VBUS_B while the casters are released


# ---- LM5069-1 support values (W22b, safety_board_kicad.md issue R4: "1 mΩ sense" gave ≈ 55 A, not the 35 A intent).
# Datasheet numbers: TI SNVS452G (LM5069), read from web-search extracts of its electrical table on 2026-11-28 (ti.com itself
# is not reachable from this environment): current-limit threshold VIN−SENSE 48.5 / 55 / 61.5 mV; circuit breaker 80 / 105 /
# 130 mV; fault-timer current 51 / 85 / 120 µA and insertion-time current 3 / 5.5 / 8 µA, both to the 4.0 V TIMER threshold;
# GATE charge current 16 µA; UVLO / OVLO thresholds 2.5 V (2.45–2.55 / 2.4–2.6) with a 21 µA (12–30) hysteresis current;
# power limit P_FET = R_PWR / (1.25e5 · R_S) (eval-board text; it reproduces the table's test point 25 mV at 48 V / 150 kΩ),
# power-limit sense 19 / 25 / 31 mV at that point (taken as ± 24 % on P_FET). The reviewer re-reads them from the PDF.
LM5069 = dict(v_cl=(48.5e-3, 55e-3, 61.5e-3), v_cb=(80e-3, 105e-3, 130e-3), i_flt=(51e-6, 85e-6, 120e-6), i_ins=(3e-6, 5.5e-6, 8e-6),
              v_tmr=4.0, i_gate=16e-6, v_uv=(2.45, 2.5, 2.55), v_ov=(2.4, 2.5, 2.6), i_hys=(12e-6, 21e-6, 30e-6), k_pwr=1.25e5,
              p_tol=(19 / 25, 31 / 25), src="TI SNVS452G via web-search extracts (2026-11-28); datasheet host unreachable here")
# Chosen values (drawn by rnd/kicad_board.py: R79, R82, C56, C55 + R81, R83/R84, R85/R86). R_S = 1.5 mΩ puts the minimum
# limit (48.5 mV) above the base's threshold-climb peak + the caster solenoid; P_FET 100 W keeps the dv/dt start (≈ 28 W)
# out of power limiting even at the − 24 % corner, so the fault timer only runs on a real fault; C_T 100 nF ends a fault in
# ≤ 7.8 ms (Q9 SOA: ESTIMATE, reviewer); C_dvdt 33 nF: 16 µA → 0.49 V/ms, 25.2 V in ≈ 52 ms (BASE_SWITCH t_soft 50 ms).
BASE_SW = dict(r_s=1.5e-3, r_pwr=18.7e3, c_t=100e-9, c_dvdt=33e-9, r_uv=(38.3e3, 10e3), r_ov=(102e3, 10e3), c_base=4 * 470e-6 + 10e-6,
               i_idle=0.20, r_bleed=1000.0)


def base_switch_values():
    """LM5069-1 base switch: current limit, breaker, power limit, timers, ramp, UVLO / OVLO from BASE_SW (min, typ, max)."""
    L, S = LM5069, BASE_SW
    i_lim = tuple(v / S["r_s"] for v in L["v_cl"])
    i_cb = tuple(v / S["r_s"] for v in L["v_cb"])
    p_fet = S["r_pwr"] / (L["k_pwr"] * S["r_s"])
    p_rng = (p_fet * L["p_tol"][0], p_fet, p_fet * L["p_tol"][1])
    t_flt = tuple(S["c_t"] * L["v_tmr"] / i for i in reversed(L["i_flt"]))     # min, typ, max
    t_ins = tuple(S["c_t"] * L["v_tmr"] / i for i in reversed(L["i_ins"]))
    slew = L["i_gate"] / S["c_dvdt"]                                         # V/s at VBUS_B (Q9 as a source follower)
    t_ramp = V_FULL / slew
    i_inrush = S["c_base"] * slew
    p_start = V_FULL * (i_inrush + S["i_idle"] + V_FULL / S["r_bleed"])
    base_peak = next(r[2] for r in branches() if r[0].startswith("Base")) + CASTER_SOLENOID_A
    uv_on = L["v_uv"][1] * (1 + S["r_uv"][0] / S["r_uv"][1])
    ov_off = tuple(v * (1 + S["r_ov"][0] / S["r_ov"][1]) for v in L["v_ov"])
    checks = [("current limit, low corner ≥ base peak (threshold climb) + caster solenoid (A)", i_lim[0], base_peak, i_lim[0] >= base_peak),
              ("current limit, typical ≈ the 35 A intent (BASE_SWITCH i_limit) ± 10 % (A)", i_lim[1], BASE_SWITCH["i_limit"], abs(i_lim[1] / BASE_SWITCH["i_limit"] - 1) <= 0.10),
              ("soft-start FET power (V_FULL × inrush + idle + bleeder) ≤ power limit, low corner: the timer never runs at start (W)", p_start, p_rng[0], p_start <= p_rng[0]),
              ("ramp 0 → 25.2 V ≈ BASE_SWITCH t_soft ± 20 % (ms)", 1e3 * t_ramp, 1e3 * BASE_SWITCH["t_soft"], abs(t_ramp / BASE_SWITCH["t_soft"] - 1) <= 0.20),
              ("OVLO, low corner > the clamp's highest VIN (V)", ov_off[0], 26.3, ov_off[0] > 26.3)]
    return dict(i_lim=i_lim, i_cb=i_cb, p_fet=p_rng, t_flt=t_flt, t_ins=t_ins, slew=slew, t_ramp=t_ramp, i_inrush=i_inrush, p_start=p_start,
                base_peak=base_peak, uv_on=uv_on, uv_hys=L["i_hys"][1] * S["r_uv"][0], ov_off=ov_off,
                e_fault_max=p_rng[2] * t_flt[2], checks=checks, ok=all(c[3] for c in checks))


# ---- Brown-out supervisor (W22b; G-SB checklist "brown-out below 2.5 V clears it too"): an open-drain reset on U10's CLR̄
# node, in parallel with the R9·C9 POR. Trip ≈ 2.9–3.0 V (suffix -300), i.e. before the TLV3202 comparators leave their
# 2.7 V minimum supply and well under the 3.3 V rail's − 3 % (T0). Reset hold-off ≥ 140 ms class: ESTIMATE (Microchip DS21373).
BROWNOUT = dict(ref="U34", part="Microchip MCP120-300 (open-drain active-low supervisor, SOT-23-3)", v_trip=3.0, v_trip_tol=0.03,
                src="Microchip MCP120 family (thresholds by suffix; datasheet not reachable here: ESTIMATE, reviewer confirms)")
# ---- TL431B (U33) decoupling (W22b): the TL431 is unconditionally stable for C_L < 1 nF or > 10 µF (the TI stability-boundary
# chart as summarised on Wikipedia; a TI E2E answer puts the unstable region's start near 6.5 nF at 2.6 mA): 470 pF C0G
# directly at K–A, half the 1 nF bound so the comparator inputs and copper (≈ 20 pF) cannot push it over. Bias R43 560 Ω:
# (3.2 − 2.507) / 560 = 1.24 mA at the 3.3 V rail's − 3 % ≥ the 1 mA minimum cathode current (was 680 Ω: 1.03 mA).
TL431_DEC = dict(c=470e-12, r_bias=560.0, i_k_min=1.0e-3, v_ref_max=2.507, v_rail_min=3.2,
                 src="TI TL431 stability boundary chart (Wikipedia summary: stable < 1 nF or > 10 µF); TI E2E (≈ 6.5 nF at 2.6 mA)")
# ---- Pi interface: the caster-release line (W22b, N8). GPIO17 heartbeat, 27 AUX_OK, 22 ESTOP_SENSE, 23 base heartbeat,
# 24 DISC_B; the caster release takes GPIO26 (BCM; header pin 37), clear of the SPI / CAN-HAT interrupt pins (GPIO25).
CASTER_GPIO = "GPIO26"


def _ms(x):
    return "–" if x is None else f"{1e3 * x:.1f} ms"


def _sol_short():
    return "caster-release solenoid (one, 4 cables)" if CASTER_SOL["n"] == 1 else "4 caster-lock solenoids"


def _arm_inertias(d=BASELINE, payload_hand=PAYLOAD_20LB / 2):
    """Diagonal inertia (kg·m²) about pitch, roll, yaw, elbow, arm stretched in each axis's worst direction (point masses)."""
    a = d.arm
    m = lambda j: act(D20.get(j, a.joints[j])[0])["mass"]
    lu, lf, lh = a.l_upper, a.l_fore, a.l_hand
    hand = act("STS3215-C018")["mass"] * 2 + a.gripper_mech_mass + a.wrist_cam_mass
    distal = [(a.bone_mass_fore + COVER_KG / 2, lf / 2), (m("wrist_pitch"), lf), (hand, lf + 0.08), (payload_hand, lf + lh)]
    proximal = [(a.yaw_stage_mass, a.yaw_drop), (m("upper_yaw"), a.yaw_drop + 0.04), (a.bone_mass_upper + COVER_KG / 2, (a.yaw_drop + lu) / 2),
                (m("elbow"), lu)]
    I_sh = sum(mm * r * r for mm, r in proximal) + sum(mm * (lu + r) ** 2 for mm, r in distal)
    I_el = sum(mm * r * r for mm, r in distal)
    k = INERTIA_MARGIN
    return {"shoulder_pitch": k * I_sh, "shoulder_roll": k * I_sh, "upper_yaw": k * I_el, "elbow": k * I_el}


def regen_budget(d=BASELINE, payload=PAYLOAD_20LB, arms=2, lift=True):
    """Worst-case regenerated energy and peak bus power: both arms (all four belt joints) + the lift, each decelerated at the
    drive's peak torque from the highest speed it can reach (no-load speed at a full pack, or the speed reachable within
    half the joint range at peak torque, whichever is lower). Friction ignored (conservative); copper loss subtracted from
    the peak power only (ESTIMATE constants)."""
    from .twin import JR
    rng = {"shoulder_pitch": JR["pitch"], "shoulder_roll": JR["roll"], "upper_yaw": JR["yaw"], "elbow": JR["elbow"]}
    I = _arm_inertias(d, payload / 2)
    rows = []
    for j in ("shoulder_pitch", "shoulder_roll", "upper_yaw", "elbow"):
        name, belt = D20.get(j, d.arm.joints[j])
        g = act(name)
        n = SPECS[name].get("gear_ratio", 8) * belt           # planetary (8:1; 36:1 inline roll) × belt
        Ij = I[j] + J_ROTOR[name] * n * n                     # + reflected rotor
        tau = g["peak"] * belt
        w_nl = KV_OUT[name] * V_FULL * 2 * math.pi / 60 / belt
        half = math.radians(rng[j][1] - rng[j][0]) / 2
        w = min(w_nl, math.sqrt(2 * tau * half / Ij))
        E = 0.5 * Ij * w * w
        kt, r = MOTOR_CU[name]
        i_ph = g["peak"] / kt
        P = max(tau * w - i_ph * i_ph * r, 0.0)
        rows.append((j, name, Ij, w, E, P, Ij * w / tau))
    E_arm, P_arm = sum(r[4] for r in rows), sum(r[5] for r in rows)
    out = dict(rows=rows, E_arm=E_arm, P_arm=P_arm, E=arms * E_arm, P=arms * P_arm, arms=arms, payload=payload)
    if lift:
        from .lift import moving_mass
        from .belts import pd
        g = act(d.upper.lift_motor)
        r = pd(20) / 2 / 1000
        M = moving_mass(d) + payload + 2 * sum(act(n)["mass"] - act(d.arm.joints[j][0])["mass"] for j, (n, _) in D20.items())
        M_eq = M + J_ROTOR[d.upper.lift_motor] * (8 / r) ** 2      # rotor seen at the belt (8:1 planetary)
        v = KV_OUT[d.upper.lift_motor] * V_FULL * 2 * math.pi / 60 * r
        F = g["peak"] / r
        decel = (F - M * G) / M_eq                               # braking a lowering torso: gravity works against the drive
        s = v * v / (2 * decel)
        E_l = 0.5 * M_eq * v * v + M * G * s
        kt, rr = MOTOR_CU[d.upper.lift_motor]
        P_l = F * v - (g["peak"] / kt) ** 2 * rr
        out.update(M_lift=M, M_eq=M_eq, v_lift=v, E_lift=E_l, P_lift=P_l, P_lower=M * G * v, P_lower_rated=M * G * act(d.upper.lift_motor)["speed"] * r)
        out["E"] += E_l
        out["P"] += P_l
    return out


def clamp_check(rb, m1=None):
    """Regen clamp: sink power, pulse energy, thresholds, and (Neon review #2 finding 1) the switching behaviour: comparator
    delay, hysteretic switching frequency, MOSFET turn-off overshoot with and without the freewheel diode."""
    c = CLAMP
    R = c["r_each"] / c["n_res"]
    v_lo = c["v_on"] * (1 - c["v_tol"])
    v_hi = c["v_on"] * (1 + c["v_tol"]) + c["hyst"]
    P_cap = v_lo ** 2 / R                                            # sink power at the lowest threshold
    e_rating = NH50["overload"] * NH50["p_rated"] * NH50["t_overload"]   # 1,250 J per resistor (5 × 50 W for 5 s)
    t_pulse = max(r[6] for r in rb["rows"])                          # longest joint stop at peak torque (s)
    e_sqrt = e_rating * math.sqrt(min(t_pulse, NH50["t_overload"]) / NH50["t_overload"])   # heat penetration ∝ √t below 5 s (ESTIMATE)
    e_each_allow = min(c["adiabatic"] * e_rating, e_sqrt)
    e_allow = e_each_allow * c["n_res"]
    e_each = rb["E"] / c["n_res"]
    I_each = v_hi / c["r_each"]
    sw = {}
    for which, P in (("robot", rb["P"]), ("M1", (m1 or rb)["P"])):
        C = c_bus(which)
        i_reg = P / c["v_on"]                                         # worst regen current into the bus
        rise = i_reg / C                                              # V/s with the clamp off
        fall = v_hi / R / C                                           # V/s with the clamp on and no regen (worst undershoot)
        f_max = min((v_hi / R) / (4 * C * 2 * c["hyst"]), 1 / (2 * T_ON_MIN))   # hysteretic chopper (worst at i_reg = I_clamp / 2), bounded by the on-time
        sw[which] = dict(C=C, i_reg=i_reg, f_max=f_max,
                         over_new=rise * COMP["t_pd"], over_old=rise * COMP_OLD["t_pd"],
                         under_new=fall * COMP["t_pd"], under_old=fall * COMP_OLD["t_pd"],
                         p_sw=c["v_on"] * I_each * T_SW * f_max)       # MOSFET switching loss at f_max (each)
    v_peak = v_hi + max(x["over_new"] for x in sw.values())
    v_ds_diode = v_peak + FREEWHEEL["vf"] + L_LOOP * I_each / T_SW
    v_ds_rh = v_peak + RH50["L"] * I_each / T_SW                     # no freewheel path: the winding's L·di/dt lands on the drain
    v_ds_nh = v_peak + NH50["L"] * I_each / T_SW
    tau_fw = NH50["L"] / c["r_each"]
    return dict(R=R, v_lo=v_lo, v_hi=v_hi, v_peak=v_peak, I_pk=v_hi / R, I_each=I_each, P_cap=P_cap, e_rating=e_rating,
                e_allow=e_allow, e_each=e_each, e_each_allow=e_each_allow, e_sqrt=e_sqrt, t_pulse=t_pulse, p_avg_each=e_each / t_pulse,
                ok_P=P_cap >= rb["P"], ok_E=rb["E"] <= e_allow, ok_V=v_peak + 0.5 <= V_DRIVE_MAX, ok_off=v_lo - c["hyst"] > V_FULL,
                v_off_min=v_lo - c["hyst"] - max(x["under_new"] for x in sw.values()),
                v_off_min_old=26.5 * 0.99 - 0.4 - max(x["under_old"] for x in sw.values()),
                cont=c["n_res"] * NH50["p_rated"], sw=sw, v_ds_diode=v_ds_diode, v_ds_rh=v_ds_rh, v_ds_nh=v_ds_nh,
                tau_fw=tau_fw, i_fw=I_each, ok_ds=v_ds_diode <= 0.8 * IRFB7530_VDS, ok_fw=I_each <= FREEWHEEL["ifsm"] / 10,
                e_avalanche=0.5 * RH50["L"] * I_each ** 2)


def c_bus(which="robot"):
    return C_BULK + N_DRIVERS[which] * C_DRIVER


T_AUX_LAG = 0.0005       # s: K1's aux contact opens this long after the main contacts (ESTIMATE; board test T4 measures it)
T_PHASE_DECAY = 0.001    # s: phase current decays once a drive stops switching (ESTIMATE)


def stop_chain_rows(release, discharge):
    """Heartbeat lost → no drive torque, worst tolerances: the one list of steps both rnd/electrical.py `stop_timing` and
    rnd/safety_board_sim.py `stop_chain` (netlist v4) sum, so the two cannot disagree on the chain, only on the inputs.
    release / discharge: (label, s) for the contactor release and for aux lag → FORCE → far drive below UVLO."""
    w = WATCHDOG
    return [(f"heartbeat lost just after an edge: one {1e3 / w['loop_hz']:.0f} ms cycle + {w['t_nom'] * 1e3:.0f} ms monostable at +{w['tol'] * 100:.0f} %",
             1 / w["loop_hz"] + w["t_nom"] * (1 + w["tol"])),
            release,
            ("AUX debounce, opening → AUX_DB low at the slow corner (v4)", aux_debounce()["t_fall"][1]),
            discharge,                       # index 3 (sw/test_s2.py reads rows[3] as the discharge tail)
            ("phase current decays once the drive stops switching (ESTIMATE)", T_PHASE_DECAY)]


def _f_ms(t):
    return "—" if t is None else f"{t * 1e3:.1f}"


def _sim_json():
    import json
    p = DOCS / "safety_board_sim.json"
    try:
        return json.loads(p.read_text()) if p.exists() else {}
    except ValueError:
        return {}


def stop_timing(which="robot"):
    """Hardware path with the Pi hung (worst case): heartbeat lost → monostable times out → coil MOSFET off → contactor opens
    (datasheet release) → aux contact opens → FORCE (clamp gate on) → far drive below UVLO → phase current gone.
    W18: the discharge step is the board simulation's (netlist v4, ngspice: the harness to the far drive and the aux lag,
    docs/rnd/safety_board_sim.json `discharge`), so this total is the sim's `stop_chain[which].total_datasheet`, the
    figure readiness uses. Without the sim JSON it falls back to an RC model at the board (labelled)."""
    C = c_bus(which)
    R = CLAMP["r_each"] / CLAMP["n_res"]
    t_rc = R * C * math.log(V_FULL / V_UVLO)
    t_dis_passive = C * (V_FULL - V_UVLO) / (N_DRIVERS[which] * I_IDLE_DRIVER)   # idle draw only (no forced discharge)
    sim = _sim_json()
    d = next((x for x in sim.get("discharge", []) if x.get("which") == which and x.get("t_uvlo_far")), None)
    if d:
        dis = (f"aux contact lags the mains ({T_AUX_LAG * 1e3:.1f} ms, ESTIMATE) → FORCE → far drive ({d.get('far', '?')}) below UVLO "
               f"(board sim, netlist v4: {R:.2f} Ω × {C * 1e3:.1f} mF + harness)", d["t_uvlo_far"])
    else:
        dis = (f"aux lag {T_AUX_LAG * 1e3:.1f} ms + bus {V_FULL:.1f} → {V_UVLO:.0f} V through the clamp ({R:.2f} Ω × {C * 1e3:.1f} mF), "
               "RC model at the board (no sim JSON: run `python -m rnd.safety_board_sim`)", T_AUX_LAG + t_rc)
    rows = stop_chain_rows(("coil MOSFET off → contactor main contacts open (release time, datasheet maximum)", CONTACTOR["t_release"]), dis)
    total = sum(t for _, t in rows)
    t_sim = sim.get("stop_chain", {}).get(which, {}).get("total_datasheet")
    return dict(rows=rows, total=total, t_dis_passive=t_dis_passive, C=C, t_rc=t_rc, source="sim" if d else "rc", t_sim=t_sim,
                sim_agrees=t_sim is None or abs(t_sim - total) < 1e-5,
                t_button=total - rows[0][1], t_sw=2 / WATCHDOG["loop_hz"])


def precharge(which="robot"):
    C = c_bus(which)
    tau = R_PRE * C
    R_cl = CLAMP["r_each"] / CLAMP["n_res"]
    tau_dis = R_cl * C
    return dict(C=C, tau=tau, t95=3 * tau, i_in=V_FULL / R_PRE, p_in=V_FULL ** 2 / R_PRE, E=0.5 * C * V_FULL ** 2,
                droop=N_DRIVERS[which] * I_IDLE_DRIVER * R_PRE, e_fault=V_FULL ** 2 / R_PRE * T_PRE_TIMEOUT,
                e_rating=RH50["overload"] * RH50["p_rated"] * RH50["t_overload"],   # R5 (the pre-charge resistor) stays an RH-50 (relay-switched, no fast edge)
                R_clamp=R_cl, v_fight=V_FULL * R_cl / (R_cl + R_PRE), tau_dis=tau_dis, n_tau_force=T_FORCE / tau_dis,
                E_dis=0.5 * C * V_FULL ** 2, t_bleed=R_BLEED * C * math.log(V_FULL / 10.0), i_bleed=V_FULL / R_BLEED,
                droop_bleed=V_FULL / R_BLEED * R_PRE)


def jitter():
    """Measured heartbeat intervals of the bring-up loop (sw/loop_jitter.py), or None if it has not been run."""
    import json
    if not JITTER.exists():
        return None
    return json.loads(JITTER.read_text())


def watchdog_required(js):
    """Smallest timeout the rule allows for this measurement (the loaded pass if there is one)."""
    iv = (js.get("loaded") or js)["interval_ms"]
    base = max(iv["p50"], iv["p9999"], iv["max"])
    t = max(WD_RULE["k_tail"] * iv["p9999"], WD_RULE["k_max"] * iv["max"]) / 1000.0
    return math.ceil(t / WD_RULE["step"] - 1e-9) * WD_RULE["step"], iv, base


def watchdog_lines(st, st1):
    ok = lambda b: "✅" if b else "❌"
    js = jitter()
    if js is None:
        return ["**Watchdog sizing:** run `python -m sw.loop_jitter` (no measurement in docs/sw/loop_jitter.json yet).", ""]
    req, iv, _ = watchdog_required(js)
    quiet = js["interval_ms"]
    ld = js.get("loaded")
    t_wd = WATCHDOG["t_nom"]
    tmo = float(_BU["can_timeout_s"])
    t_max = (SW2_BUDGET - (st["total"] - t_wd * (1 + WATCHDOG["tol"]))) / (1 + WATCHDOG["tol"])   # largest timeout inside SW2
    t_max = math.floor(t_max * 1e3) / 1e3
    L = [f"**Watchdog sized on a measurement (Fable M2).** `python -m sw.loop_jitter` ran sw/bringup.py's own hardware loop (RealClock, supervisor, codec, "
         f"python-can, 5 joints enabled) in wall-clock time on this machine ({js['machine']['cpus']} shared cores, non-real-time Linux): "
         f"{js['cycles']} heartbeat intervals, p50 {quiet['p50']:.2f} ms, p99.99 {quiet['p9999']:.2f} ms, longest **{quiet['max']:.2f} ms**"
         + (f"; with {ld['busy_processes']} busy processes competing, p99.99 {ld['interval_ms']['p9999']:.2f} ms, longest **{ld['interval_ms']['max']:.2f} ms** "
            f"({ld['over_ms']['8']} gaps over 8 ms)" if ld else "") + ". "
         f"The old 8 ms timeout was at the loaded longest gap: it would have tripped (a category-0 drop) on ordinary jitter. "
         f"Rule: timeout ≥ max({WD_RULE['k_tail']:.0f} × p99.99, {WD_RULE['k_max']:.0f} × longest) of the loaded run, in {WD_RULE['step'] * 1e3:.0f} ms steps "
         f"= **{req * 1e3:.0f} ms**; the stop chain must still meet the {SW2_BUDGET * 1e3:.0f} ms SW2 budget.", "",
         "| Check | Value | Limit | |", "|---|---|---|---|",
         f"| Watchdog timeout (bringup.yaml `watchdog_s`) | {t_wd * 1e3:.0f} ms | ≥ {req * 1e3:.0f} ms (measured rule) | {ok(t_wd >= req - 1e-9)} |",
         f"| Margin over the longest measured gap (loaded) | {t_wd * (1 - WATCHDOG['tol']) / (iv['max'] / 1e3):.1f}× at −{WATCHDOG['tol']:.0%} tolerance | ≥ 2× | "
         f"{ok(t_wd * (1 - WATCHDOG['tol']) >= 2 * iv['max'] / 1e3)} |",
         f"| Heartbeat lost → no drive torque (robot / M1) | {st['total'] * 1e3:.1f} / {st1['total'] * 1e3:.1f} ms | ≤ {SW2_BUDGET * 1e3:.0f} ms | "
         f"{ok(max(st['total'], st1['total']) <= SW2_BUDGET)} |",
         f"| Drive CAN timeout (bringup.yaml `can_timeout_s`; also sees the USB-CAN latency) | {tmo * 1e3:.0f} ms | ≥ the watchdog | {ok(tmo >= t_wd)} |", "",
         "Not measured here: the Pi 5 (slower cores) and a real USB-CAN adapter. Re-run `python -m sw.loop_jitter` on the Pi before day 1; "
         "the bring-up report also logs the longest heartbeat gap of the real loop (`heartbeat_gap_max_ms`). If either passes half the timeout, raise "
         f"`watchdog_s` (up to {t_max * 1e3:.0f} ms the SW2 budget still holds on the robot bus) or run the loop SCHED_FIFO on an isolated core.", ""]
    return L


def bench_supply_lines(d=BASELINE):
    """Fable M2: the M1 bench supply against the arm's own currents (inline roll, servos on the elbow-node buck)."""
    ok = lambda b: "✅" if b else "❌"
    a = arm_currents(d, servos=True)
    a20 = arm_currents(d, D20, servos=True)
    g = act("GIM6010-8")
    s1_servo = 0.0                                                # Neon #2 finding 15: the STS3215s moved to Step 2 (no 12 V rail in Step 1)
    s1_rated = gim_bus_current(g["rated"], g["speed"]) + J4310["i_nom"] * 24 / V_MIN + s1_servo
    s1_peak = gim_bus_current(g["peak"], 0.0) + J4310["i_peak"] * 24 / V_MIN * 0.5 + s1_servo
    P, CC = BENCH_PSU, CC_PSU
    trip_lo, trip_hi = P["i_max"] * P["trip"][0], P["i_max"] * P["trip"][1]
    L = ["### Bench supply (Fable M2; overload behaviour corrected after Neon review #2)",
         f"The kit had an {CC['name']} and a 15 A fuse against the arm's own 11.4 A sustained / 33.3 A peak (then with four GIM6010s): in CC mode a peak "
         "folds the bus back on 7 mF in milliseconds (a brown-out), and the fuse could never blow. The arm's currents with the real motor set "
         "(inline GIM8108-36 roll; the two STS3215 on the elbow node's 12 V buck, which hangs on the arm lead on the bench):", "",
         "| Case (bus current at the 20 V minimum) | Default arm (3 × GIM6010-8 + GIM8108-36) | D20 (hold A) | Step 1 (one GIM6010-8 + DM-J4310; servos in Step 2) |",
         "|---|---|---|---|",
         f"| Sustained (big joints 50 % of rated run, wrist nominal, servos 30 %) | {a['cont']:.1f} A | {a20['cont']:.1f} A | – |",
         f"| Peak, drive limit = **rated** (bring-up default `limit: rated`): every joint at rated torque and speed at once, servos stalled | {a['peak_rated']:.1f} A | {a20['peak_rated']:.1f} A | {s1_rated:.1f} A |",
         f"| Peak, drive limit = peak: two joints stalled at peak + the rest at rated run + wrist peak + servos stalled | {a['peak']:.1f} A | {a20['peak']:.1f} A | {s1_peak:.1f} A |", "",
         f"**Supply: {P['name']}** (${P['price']:.2f}; {P['src']}), set to **24.0 V** (Fable #2 minor: at 25.2 V the clamp's lowest turn-off, "
         f"{CLAMP['v_on'] * (1 - CLAMP['v_tol']) - CLAMP['hyst']:.2f} V, is 0.24 V away against the supply's ± 1 % and 150 mV ripple, so a drift makes the clamp chop "
         "against the supply until TH1 trips; 24.0 V leaves ≈ 1 V). **Overload is a latched shutdown, not current limiting:** the SE-1000 spec gives "
         f"{P['trip'][0]:.0%}–{P['trip'][1]:.0%} of rated power ({trip_lo:.1f}–{trip_hi:.1f} A) with \"shut down o/p voltage, re-power on to recover\" (the SE-1000-12 test report "
         "trips at 116 %). Earlier text said constant-current limiting; that was wrong. Consequences: a peak over the trip collapses the bus (the drives brown out: a "
         "category-0 drop the catch cradle covers), the safety-board logic loses power and **must power up disarmed** (power-on reset on the latch, netlist below), and "
         f"the bench wiring only has to carry {trip_hi:.0f} A for the moment the supply needs to trip. "
         f"The {CC['name']} stays for the 1 A current-limited first power-up only (drives disabled).", "",
         "| Check | Value | Limit | |", "|---|---|---|---|",
         f"| Sustained, default arm | {a['cont']:.1f} A | ≤ {P['i_max']:.1f} A / 2 (continuous derating) | {ok(a['cont'] <= P['i_max'] / 2)} |",
         f"| Peak with the drive limits at rated (how bring-up runs) | {a['peak_rated']:.1f} A | ≤ {trip_lo:.1f} A, the lowest trip ({trip_lo / a['peak_rated']:.2f}×) | {ok(a['peak_rated'] <= trip_lo)} |",
         f"| Peak with the drive limits at peak (strength tests) | {a['peak']:.1f} A | ≤ {trip_lo:.1f} A ({trip_lo / a['peak']:.2f}×) | "
         f"{'✅' if a['peak'] <= trip_lo * 0.9 else '⚠️ no margin: peak-limit tests one joint at a time'} |",
         f"| Step 1 peak (one GIM at peak, wrist peak) | {s1_peak:.1f} A | ≤ {trip_lo:.1f} A | {ok(s1_peak <= trip_lo)} |",
         f"| Arm-lead fuse F3 (ATO, 14 AWG silicone) | {BENCH_FUSE} A | ≥ 1.25 × sustained {a['cont']:.1f} A | {ok(1.25 * a['cont'] <= BENCH_FUSE)} |",
         f"| Can any fuse clear a bench fault before the supply trips? | no: F3 at {trip_hi:.0f} A is {trip_hi / BENCH_FUSE:.1f}× (ATO opens in 0.15–5 s at 2×); the supply trips in ms | "
         "the supply is the bench over-current device; fuses protect the robot | ✅ (by design) |",
         f"| Supply → board wiring (10 AWG silicone, 5.3 mm²) | carries {trip_hi:.0f} A until the trip | ≥ {trip_hi:.0f} A short-time | ✅ |", "",
         "Rule for the bench: the drive torque limits stay at **rated** (bring-up's default) except in a strength test, which runs **one joint at a time**. "
         f"The bulk capacitance ({c_bus('M1') * 1e3:.1f} mF with the drivers') only rides through edges: 10 A over the supply rating drains it "
         f"{10 / c_bus('M1') / 1000:.1f} V per ms, so it is not a substitute for supply current. Regen into the supply is blocked by the ideal-diode stage and dumped by the clamp. "
         "On the robot the pack, its BMS and the software pack-current budget set the limit (*Pack and BMS* above).", ""]
    return L


BT_GPIO = "GPIO5"     # W27a: BT_OK (the board timers' power-up cross-check passed, no mismatch since) to the Pi (BCM 5, header pin 29)


def u20_rows(bt):
    """The D32 board timer pair as netlist rows (PIP_BASE_TIMER=board; rnd/kicad_board.py draws exactly these refs)."""
    A, W = BOARD_TIMER["A"], BOARD_TIMER["W"]
    return [
        ("U20", "**board OFF-delay timer pair** (D32; two independent timers, not a certified part): **timer A** U66a TLV3202 + R112 "
         f"{A['r'] / 1e6:.2f} MΩ · C66 {A['c'] * 1e6:.1f} µF film, Q12 2N7002 reset, BT_REF R113 / R114 ({bt['k']:.3f}·VDD); **timer B** U69 74HC4060 + Y1 "
         "32.768 kHz (÷ 1024 = 32 Hz), U72 clock gate, U70 74HC4040, U71 NAND decode of count 72; U64 / U67 SN74LVC1G11 (one OK term per timer), U65 / U68 "
         "SN74LVC1G32 (OR POR_T); switches Q13 / Q15 BSS84 (50 V P-MOSFET) driven by Q14 / Q16 MMBTA06; own supply U35 L78L33 (30 V input) → +3V3_T",
         "inputs BT_IN1 (+3V3_T ─ R109 ─ S1c ─ S2c, R107 pull-down), BT_IN2 (R110 ─ S1d ─ S2d, R108), LATCH; RST_A → Q12 → TA_C; RST_B → U70; "
         "EN_A, EN_B (high = still timing or reset); +24V_L → Q13 → BT_MID → Q15 → U21 EN",
         f"hardware SS1 ceiling: base power off {bt['eff'][0]:.2f}–{bt['eff'][1]:.2f} s after any e-stop or board STOP (A {bt['a'][0]:.2f}–{bt['a'][2]:.2f} s, "
         f"B {bt['b'][0]:.3f}–{bt['b'][2]:.3f} s; the first to expire opens its switch; set {BOARD_TIMER['t_set']:.2f} s ± {BOARD_TIMER['tol']:.0%}); "
         "both timers start on any opening of channel c, d or LATCH (each has its own AND), so a board STOP (LATCH) starts the delay as U27 did for the G9SA; "
         "their own rail keeps them timing when the logic rail dies (LATCH falls)"),
        ("U73–U81", "power-up cross-check (D32): U73 SN74LVC1G86 XOR + R117 · C69 window + D25 reset + U66b; U74 SN74LVC1G02 NOR; U75 / U76 SN74LVC1G74; "
         "U77 / U78 SN74LVC1G11, U79 SN74LVC1G08; POR R118 · C70 + D26 → U80 74LVC1G17 / U81 74LVC1G14",
         "XOR(EN_A, EN_B) > W → BT_MIS ↑ → U76: BT_FAULT (and BT_FAULT_N); NOR(EN_A, EN_B) ↑ → U75: BT_PROVEN; BT_PORn clears both, POR_T resets both timers; "
         f"U77: EN_A ∧ BT_PROVEN ∧ BT_FAULT_N → SW_A; U78: EN_B ∧ … → SW_B; U79 → BT_OK → {BT_GPIO}",
         f"cross-check at every power-up: both timers are held reset for {bt['por'][0]:.1f}–{bt['por'][1]:.1f} s (the crystal starts), then run together; "
         f"neither switch may close until both have expired (BT_PROVEN) within W = {bt['w'][0]:.2f}–{bt['w'][2]:.2f} s of each other (else BT_FAULT, "
         f"latched until the next power-up). The same XOR checks them at every stop. A stuck, dead or early timer is caught (an undetected drift leaves "
         f"base-off ≥ {bt['eff'][0]:.2f} s ≥ − 20 %); the Pi starts the base heartbeat only on BT_OK"),
    ]


def safety_board_lines():
    """Fable M2 + Neon review #2 finding 1: the mandatory bench safety board as a netlist + block diagram + state sequence
    (e-stop, contactor, pre-charge, clamp, watchdog, ideal diode). Part numbers are suggestions; values follow from the checks above."""
    t_wd = WATCHDOG["t_nom"]
    r_wd = t_wd / 100e-9                 # SN74LVC1G123: t_w ≈ K·R·C, K ≈ 1 (TI SLVA720), C = 100 nF C0G
    r_os = T_FORCE / 1e-6                # discharge one-shot: C = 1 µF C0G/film
    board = BASE_TIMER_KIND == "board"   # D32: U20 = the board timer pair (W27a); "omron" = the G9SA
    bt = board_timer_values()
    u20_art = ([
        "U21 EN ← +24V_L ─ Q13 BSS84 (timer A switch) ─ BT_MID ─ Q15 BSS84 (timer B switch)   (U20 = D32 board timer pair, own 3.3 V U35 L78L33 from +24V_L)",
        "Base timer inputs:          +3V3_T ─ R109 ─ S1c ─ S2c → BT_IN1;  +3V3_T ─ R110 ─ S1d ─ S2d → BT_IN2;  per timer OK = BT_IN1 ∧ BT_IN2 ∧ LATCH (U64 → U65 OR POR_T: RST_A; U67 → U68: RST_B)",
        f"Timer A (RC):               RST_A → Q12 2N7002 holds C66 at 0 V; else R112 1.00 MΩ · C66 2.2 µF film → U66a TLV3202 vs BT_REF {bt['k']:.3f}·VDD → EN_A ({bt['a'][0]:.2f}–{bt['a'][2]:.2f} s)",
        f"Timer B (crystal):          U69 74HC4060 + Y1 32.768 kHz (free-running) Q10 = 32 Hz ─ U72 AND (clock gate) → U70 74HC4040 (reset = RST_B); count 72 = Q6 ∧ Q3 → U71 NAND → EN_B ({bt['b'][0]:.3f}–{bt['b'][2]:.3f} s)",
        f"Cross-check (power-up):     U73 XOR(EN_A, EN_B) ─ R117·C69 (W {bt['w'][0]:.2f}–{bt['w'][2]:.2f} s) ─ U66b → BT_MIS ↑ → U76 FF: BT_FAULT; U74 NOR(EN_A, EN_B) ↑ → U75 FF: BT_PROVEN; "
        f"POR_T / BT_PORn (U80, U81, R118·C70, {bt['por'][0]:.1f}–{bt['por'][1]:.1f} s) resets both timers and clears both FFs",
        "Switch drive:               U77 AND3(EN_A, BT_PROVEN, ¬BT_FAULT) ─ Q14 MMBTA06 ─ Q13 gate;  U78 AND3(EN_B, BT_PROVEN, ¬BT_FAULT) ─ Q16 MMBTA06 ─ Q15 gate;  U79 → BT_OK → GPIO5",
    ] if board else [
        "U21 EN ← +24V_L ─ U20 delayed contact 1 ─ U20 delayed contact 2   (U20 G9SA-321-T075, OFF-delay 2.0 s; ch1 = S1c ─ S2c ─ U27 photoMOS (LATCH), ch2 = S1d ─ S2d; reset = SB1b)"])
    art = [
        "```",
        "PSU+ ─F1 60A MIDI─┬─[U1 LM74700 + Q6 IRFB7530: ideal diode]─ VIN ──┬───────────── K1 main (ALEV100) ─────────────┬─ VBUS ─ U19 ─F3 20A─► arm lead",
        "                  │                                               └─ K2 contact ─ R5 3.3Ω RH-50 (pre-charge) ───┤",
        "                  │                                                                                             ├─ C1 4.7mF 35V ┬ C2 10µF film ┬ D3 SMDJ33A (edge snubber)",
        "                  │                                                                                             ├─ R6 1kΩ 3W bleeder (permanent)",
        "                  │                                                                                             ├─ R1–R3 0.56Ω NH-50 ∥ D4–D6 VS-40CPQ060 ── Q1–Q3 IRFB7530 (R11–R13) ── GND",
        "                  │                                                                                             └─ divider + 2µs RC ─► U4 TLV3202: OV (on 26.0 / off 25.7V) ∨ U16 50µs min on-time; PRE_OK (VBUS ≥ VIN−3V)",
        "                  └─ (VIN) ─F2 1A─ U2 24→12V buck ─ U3 3.3V LDO (watchdog / logic only) + U32 5V LDO (U19 only);  (VIN) ─F5 2A─ +24V_L",
        "",
        "+24V_L (v5):                VIN ─ F5 2A ─ +24V_L: the S1a–S2a coil chain (K1 + K2 coils), the K1 aux loop (R59 → U12), " + ("the base timers' own 3.3 V (U35) and their two series switches → U21 EN" if board else "U20 supply and its delayed contacts → U21 EN"),
        "Coil loop (hardware only):  +24V_L ─ S1a NC ─ S2a NC ─ K1 coil (D1 + Z1 suppression) ─ Q4 drain;  Q4 gate = U9 OUTB (12 V) ← U8_OUT = LATCH ∧ WD_OK ∧ (PRE_OK ∨ AUX_DB)",
        "K_PRE:                      +24V_L ─ S1a/S2a (same chain) ─ K2 coil (D9 flyback) ─ Q5 MMBTA06 (80 V);  Q5 base = K2_DRIVE = LATCH ∧ ¬RUN ∧ ¬PRE_TIMEOUT   (v4: was LATCH ∧ ¬AUX)",
        "AUX debounce (v4):          K1 aux (NO) ─ U12 PC817 ─ U58 74LVC1G14 ─ AUX_RAW (TP8) ─ R20 100k ∥ (D20 BAT54 + R21 4.7k) ─ C20 47nF C0G ─ U29 74LVC1G17 → AUX_DB (TP12): rises after ≥ 2.1 ms closed, falls in ≤ 0.5 ms",
        "RUN latch (v4):             U28 SN74LVC1G74: D = 3V3, CLK = AUX_DB ↑, CLR̄ = LATCH → RUN (TP13) = K1 has closed in this arm cycle; only a new ARM can start a pre-charge again",
        "Clamp gate:                 U7 OR3( OV , U16 , FORCE ) → U9 UCC27524 OUTA → R11–R13 → Q1–Q3;   FORCE = U6 one-shot, Ā = AUX_DB ∧ ¬DISC (U52, falling edge), B = 3V3, CLR̄ = ¬K2_DRIVE (U15)",
        "Watchdog:                   GPIO17 heartbeat ─ U30 74LVC1G17 ─ U5 SN74LVC1G123 B (rising edge), Ā = GND, CLR̄ = 3V3 (R4·C3) → WD_OK",
        f"Monitored reset:            SB1 ARM (NO) ─ R62·C49 + U59 74LVC1G17 (1 ms debounce) → U10 SN74LVC1G74 D-FF, D = {U10_D}; CLR̄ = {U10_CLR}; POR = R9·C9 ∨ {BROWNOUT['ref']} brown-out",
        f"Discrepancy (v4):           U17 XOR(U8_OUT = the Q4 gate command, AUX_DB) > {DISC_WINDOW['t'] * 1e3:.0f} ms ± {DISC_WINDOW['tol']:.0%} → DISC → U6 trigger + U10 CLR̄ (was 30 ms on a raw AUX)",
        "Feedback to the Pi:         AUX_RAW → GPIO27 (AUX_OK, undebounced: the supervisor filters it);  S1b/S2b ch2 ─ U13 PC817 ─ GPIO22 (ESTOP_SENSE)",
        "",
        "Base channel (robot board, W15; not populated on the M1 bench):",
        f"VIN ─ R79 1.5mΩ ─ Q9 IRFB7530 (U21 LM5069-1: soft-start, 35 A breaker) ─ VBUS_B ─┬─ F4 20A ─► 4 wheel cartridges;  {_sol_short()} ({CASTER_SOL['refs']} + D8, gate {CASTER_GPIO} CASTER_REL, pull-down)",
        "                                                                    ├─ R7 0.56Ω NH-50 ∥ D7 VS-40CPQ060 ── Q10 IRFB7530 ── GND; C4 10µF film   (U23 TLV3202 on 26.0 / off 25.7 V + 2µs RC ∨ U24 50µs ∨ FORCE_B → U56 OR3 → U31 UCC27517)",
        "                                                                    └─ R8 1kΩ bleeder; divider → U26 DISC_B (VBUS_B up ∧ ¬EN for > 50 ms → GPIO24 + BMS discharge-off request)",
    ] + u20_art + [
        "Base watchdog:              GPIO23 base heartbeat ─ U22 SN74LVC1G123 (25 ms) → WD_B: STOP term on U10 CLR̄ and a term of U10 D (ARM)",
        "FORCE_B:                    U25 SN74LVC1G123 100 ms one-shot on U21 EN falling → Q10 gate",
        "```"]
    bs = base_switch_values()
    S = BASE_SW
    nets = [
        ("F1", MAIN_FUSE["name"], "PSU+ / pack+ → F1_OUT", "sized for the robot pack (≥ 1.25 × 37 A sustained, carries the 74 A peak, backs up the BMS short-circuit trip); "
                                                         "on the bench the SE-1000-24's latched shutdown (43.8–52 A) acts first"),
        ("U1, Q6", "LM74700-Q1 ideal-diode controller + IRFB7530 (60 V, 2 mΩ)", "F1_OUT → VIN", "blocks regen into the PSU (a PSU cannot sink)"),
        ("K1", "TE Kilovac ALEV100, 24 V coil, 100 A, 1 Form A aux", "VIN ↔ VBUS; coil COIL+ / COIL−; aux AUX_A / AUX_B", "main contactor (category-0 stop)"),
        ("D1, Z1", "1N4007 + 24 V Zener (e.g. 1N5359B) in series across the K1 coil", "COIL+ / COIL−", "coil suppression that keeps the release time short (diode alone slows it)"),
        ("Q4", "**100 V** N-MOSFET IRL540N (R_DS(on) specified at V_GS 10 V; was the 30 V IRLB8721: the D1 + Z1 suppression puts ≈ 52 V on the drain at every turn-off, "
               "safety_board_sim.md)", "COIL− → PGND, gate U9 OUTB (12 V) via R15 10 Ω, R16 10 kΩ pull-down; U9 INB = U8_OUT",
         "coil driver (v5, N10: 12 V gate drive from the UCC27524's second channel, not the 3.3 V logic): closes on LATCH ∧ WD_OK ∧ PRE_OK, then holds on AUX_DB "
         "(finding 1: PRE_OK alone in the hold term)"),
        ("U8, U57", "U8 SN74LVC1G11 3-input AND + U57 SN74LVC1G32 OR (PRE_OK ∨ AUX_DB)", "LATCH, WD_OK, PRE_OK, AUX_DB → U8_OUT (→ U9 INB → Q4 gate, and U17)",
         "close on a charged bus, hold on the aux contact"),
        ("S1, S2", "2 × two-channel latching mushroom, **4 NC blocks each** (v5, N13: a and b on every board; c and d to U20 on the robot)",
         "S1a/S2a: +24V_L → COIL+ (series); S1b/S2b: 3V3 → U10 / U13; " + ("S1c/S2c: U20 ch1 (BT_IN1); S1d/S2d: U20 ch2 (BT_IN2)" if board else "S1c/S2c: U20 ch1 (with U27); S1d/S2d: U20 ch2"),
         "ch1 (a) opens the coil loop directly; ch2 (b) tells the logic and the Pi; c, d start the base delay from the button itself, not from the logic"),
        ("SB1", "ARM / reset pushbutton, 1 NO (board timers: LATCH in their input is the reset; the omron U20 needs a 2 NO, b = its reset)" if board else
         "ARM / reset pushbutton, 2 NO (a: logic, b: U20 reset on the robot)",
         "3V3 → SB1a → ARM_RAW → U10 CLK (through the debounce below)" + ("" if board else "; SB1b: U20 T31–T32"),
         "monitored manual reset (never re-closes on its own)"),
        ("R62, R63, C49, U59", "R63 100 kΩ pull-down, R62 10 kΩ + C49 100 nF (τ 1 ms), U59 74LVC1G17 Schmitt (v5, N9)", "ARM_RAW → ARM_RC → U59 → ARM_CLK (U10 CLK)",
         "SB1 debounce: one clean clock edge per press (checklist 'SB1 is the clock, debounced')"),
        ("U10", "SN74LVC1G74 D flip-flop", f"D = {U10_D} (¬AUX_DB: a stuck AUX would bypass pre-charge), CLK = SB1, CLR̄ = {U10_CLR}",
         "LATCH: armed state; **any K1 opening clears it** (FORCE fires on every AUX_DB falling edge, cleanly since v4 because K2_DRIVE no longer follows AUX), and K2 cannot re-close because RUN holds K2_DRIVE low"),
        ("U40, U41, U60, U61", "glue (v5, N11): U40 SN74LVC1G11, U41 / U61 SN74LVC1G08, U60 SN74LVC1G04",
         "U40: S1b ∧ S2b (ESTOP_CH2) ∧ WD_OK ∧ TH1 → OK3; U41: OK3 ∧ WD_B → RUN_OK (= ¬STOP); U60: AUX_DB → AUX_DB_N; U61: RUN_OK ∧ AUX_DB_N → ARM_OK (U10 D)",
         "U10's D term and the STOP term"),
        ("U43, U44, U62, U63, D21", "glue (v5, N11): U43 / U44 SN74LVC1G332 3-input OR, U62 SN74LVC1G04, U63 SN74LVC1G08, D21 BAT54",
         "U43: FORCE ∨ PRE_TIMEOUT ∨ DISC → FAULT_A; U44: FAULT_A ∨ UV12 ∨ OC → FAULT; U62: → FAULT_N; U63: RUN_OK ∧ FAULT_N → CLR_CMD; D21: CLR_CMD wired-AND onto LATCH_CLRn (the R9·C9 POR node)",
         "U10's CLR̄ term: the gate output pulls the POR node low through D21, so either a fault or the POR clears LATCH"),
        ("U28", "SN74LVC1G74 D flip-flop (v4)", "D = 3V3, CLK = AUX_DB (rising), CLR̄ = LATCH → RUN", "RUN: K1 has closed in this arm cycle. K2_DRIVE = LATCH ∧ ¬RUN ∧ ¬PRE_TIMEOUT, so "
         "an opening of K1 that the logic did not command can neither re-close K2 nor race U6's CLR̄ (Fable #2 M2); cleared only with LATCH, set again only after a new ARM's pre-charge"),
        ("U29, R20, R21, D20, C20", f"74LVC1G17 Schmitt buffer; {AUX_DEBOUNCE['parts']} (R20 = R_c, R21 = R_d, D20 = the BAT54, C20 = C_db)", "AUX_RAW → AUX_DB (to U6, U8, U10, U11, U17, U28)",
         "AUX debounce (v4): asymmetric RC: AUX_DB rises only after the contact has stayed closed ≥ 2.1 ms (each bounce gap empties C_db through R_d), falls ≤ 0.5 ms after a real opening"),
        ("R9, C9", "100 kΩ + 1 µF (τ 0.1 s) on U10 CLR̄", "3V3 → CLR̄ (LATCH_CLRn)", "power-on reset: after a supply trip the board powers up disarmed"),
        (BROWNOUT["ref"], f"{BROWNOUT['part']}, trip ≈ {BROWNOUT['v_trip']:.1f} V (v5)", "+3V3 → open-drain RESET̄ on LATCH_CLRn (∥ R9·C9)",
         "brown-out: any dip of the 3.3 V rail below ≈ 3.0 V (so below 2.5 V too, as the G-SB checklist asks) clears LATCH before the TLV3202s leave their 2.7 V minimum supply"),
        ("K2, Q5, D9", "10 A / 30 VDC relay (24 V coil, Omron G5LE-1) + Q5 **MMBTA06** (80 V NPN, v5, N5: was the 30 V IRLML6344) + D9 1N4148W flyback across the coil",
         "VIN → K2_C → R5 → VBUS; Q5 base = K2_DRIVE via R17 1.5 kΩ (I_B ≈ 1.7 mA: forced β ≈ 10 at the ≈ 17 mA coil), R18 10 kΩ to PGND",
         "pre-charge, opens as soon as RUN is set; V_CEO 80 V ≥ 2 × the 28 V supply; drive specified at 3.3 V (V_BE(sat), not a MOSFET threshold); D9 holds the collector at COIL+ + 0.7 V"),
        ("R5", f"Vishay RH-50 {R_PRE} Ω (relay-switched: no fast edge, wirewound is fine; v5, N1: was ref R3, which the clamp's NH-50 R3 also used)", "K2_C → VBUS",
         f"pre-charge resistor (τ {R_PRE * c_bus('M1') * 1e3:.0f} ms on the M1 bus)"),
        ("U11", "U11 TLV3202: R64·C50 RC (1 s) + R65/R66 reference + D22 reset diode", "starts on K2X = LATCH ∧ ¬RUN ↑ (U47), output PRE_TIMEOUT (and PRE_TO_N) clears U10 if RUN is still low (K1 never closed)",
         "pre-charge timeout (latched fault)"),
        ("U46, U47", "glue (v5, N11): 2 × SN74LVC1G08", "U47: LATCH ∧ RUN_N → K2X (starts U11); U46: K2X ∧ PRE_TO_N → K2_DRIVE", "K2_DRIVE = LATCH ∧ ¬RUN ∧ ¬PRE_TIMEOUT"),
        ("U4", f"{COMP['name']} + U33 TL431B reference (R43 {TL431_DEC['r_bias']:.0f} Ω bias, C44 {TL431_DEC['c'] * 1e12:.0f} pF C0G)",
         f"VBUS divider (0.1 % resistors) + {CMP_FILTER * 1e6:.0f} µs RC → OV (on {CLAMP['v_on'] + CLAMP['hyst']:.1f} V, "
         f"off {CLAMP['v_on'] - CLAMP['hyst']:.1f} V by positive feedback; was 27.0 / 25.8 V) and PRE_OK (VBUS ≥ VIN − 3 V)",
         "clamp threshold; closes K1 only on a charged bus (was the 36 µs TLV3702)"),
        ("U16", f"SN74LVC1G123 one-shot, {T_ON_MIN * 1e6:.0f} µs (R52 · C46 C0G)", "B = OV (rising), output ORed into U7", "minimum clamp on-time: as drawn the 55 ns comparator rang at MHz on the "
               "clamp's own ESR step (safety_board_sim.md)"),
        ("U17, U51, D23", f"K1 discrepancy monitor: U17 SN74LVC1G86 XOR + R68·C52 RC ({DISC_WINDOW['t'] * 1e3:.0f} ms ± {DISC_WINDOW['tol']:.0%}) + D23 reset + U51 TLV3202 comparator",
         "XOR(U8_OUT, AUX_DB) → DISC (and DISC_N); U8_OUT is the logic-level Q4 gate command (v5, N10: the 12 V gate itself would overdrive the 5.5 V XOR)",
         f"coil command ≠ AUX_DB for > {DISC_WINDOW['t'] * 1e3:.0f} ms (welded K1, stuck AUX, K1 failed to close) → FORCE (U6 trigger) and LATCH cleared; with a welded K1 the clamp loads "
         "the bench supply until it latches off. A K1 that drops out by itself no longer waits for it (v4: the AUX_DB edge fires FORCE at once); the window grew from 30 ms "
         "so that operate + bounce + debounce cannot trip it at ARM"),
        ("U52", "glue (v5, N11): SN74LVC1G08", "AUX_DB ∧ DISC_N → U6_TRIG (U6 Ā)", "'DISC → U6 trigger': DISC pulls U6's falling-edge input low, an AUX_DB opening does the same"),
        ("U18", "12 V UVLO (TLV3012 comparator + 1.242 V reference, 10.5 V; R71 / R72, R73 pull-up)", "U2 output → UV12", "no gate-driver supply → STOP (a dead U2 otherwise leaves K1 closed with no clamp)"),
        ("U19, U53", "ACS724LLCTR-30AB Hall sensor (5 V, from U32) + R74/R75·C54 5 s RC + U53 TLV3202 comparator (16 A; R76/R77)", "VBUS → U19 → F3 branch; U19 output → OC",
         "arm-branch overload trip: the 20 A slow-blow leaves the in-arm 16 AWG unprotected at 18–35 A (Step 2 gate; safety_board_sim.md *Fuse coordination*)"),
        ("U6", f"SN74LVC1G123 one-shot, R67 {r_os / 1e3:.0f} kΩ, C51 1 µF", "**Ā = AUX_DB** ∧ ¬DISC (U6_TRIG, falling edge = K1 opened), B = 3V3, CLR̄ = ¬K2_DRIVE",
         f"FORCE: {T_FORCE * 1e3:.0f} ms forced discharge on the opening edge (B is the rising-edge input: finding 1), never while K2 is driven. The '123 also triggers on CLR̄ ↑ "
         "with Ā low and B high (TI function table): when a pre-charge is aborted (PRE_TIMEOUT, a stop during pre-charge) K2_DRIVE falls and FORCE empties the partly charged bus once (intended)"),
        ("U15", "SN74LVC1G04 inverter", "K2_DRIVE → U6 CLR̄", "the old netlist tied CLR̄ to K2_DRIVE itself, which held the one-shot cleared whenever K2 was off: FORCE could never fire"),
        ("U7, U9", "SN74LVC1G332 3-input OR (v5, N4: the 2-input '32 could not take three terms) + UCC27524 dual gate driver (12 V)",
         "OV ∨ U16 ∨ FORCE → U9 OUTA → R11–R13 → Q1–Q3 gates; U8_OUT → U9 OUTB → R15 → Q4 gate", "clamp gate and K1 coil gate"),
        ("R11–R13, R14", f"gate resistors 10 Ω 1206 (≈ 10–22 Ω, set on the scope for ≈ {T_SW * 1e6:.1f} µs edges)", "U9 OUTA → Q1–Q3 (R11–R13); U31 → Q10 (R14)",
         "limits di/dt: drain overshoot ≈ 5 V with the 30 nH loop"),
        ("Q1–Q3 / R1–R3", "3 × IRFB7530 / 3 × **Vishay NH-50 0.56 Ω** on an Al plate, 10 AWG leads", "VBUS → R → Q → GND", "regen clamp + bus discharge (0.19 Ω; robot peak regen 2.8 kW)"),
        ("D4–D6", FREEWHEEL["name"], "anode at Q drain, cathode at VBUS (across each resistor)", "freewheel path for the resistor + lead inductance at every turn-off (finding 1)"),
        ("TH1", "85 °C NC thermal switch on the resistor plate", "in series with U10 D (opens → STOP)", "clamp over-temperature latches a stop"),
        ("R6", f"{R_BLEED / 1000:.0f} kΩ 3 W", "VBUS → GND", "permanent bleeder (bus < 10 V within ≈ 7–11 s after any stop, M1 / robot)"),
        ("C1, C2, D3", "4.7 mF 35 V electrolytic + 10 µF film at Q1–Q3 + SMDJ33A TVS", "VBUS → GND", "bulk, switching overshoot, edge snubber only (not the clamp)"),
        ("U5, U30", f"U5 SN74LVC1G123, R4 {r_wd / 1e3:.0f} kΩ 1 %, C3 100 nF C0G; U30 74LVC1G17 input buffer (was 'U5a')", "B = heartbeat (rising edges; GPIO17 via U30), Ā = GND, Q = WD_OK",
         f"hardware watchdog, {t_wd * 1e3:.0f} ms (bringup.yaml watchdog_s): needs ≥ 1 rising edge per timeout (a 500 Hz toggle gives one every 4 ms)"),
        ("U2, U3", "24 → 12 V 1 A buck (RECOM R-78B12-2.0, 32 V input) + 3.3 V LDO (e.g. MCP1703A-3302)", "F2 (1 A) from VIN", "logic supply of its own (the watchdog must not share the Pi's rail); "
         "nothing else may hang on F2 but U32"),
        ("U32", "MCP1703A-5002 5 V LDO (v5, N3: the ACS724 is a 5 V part)", "+12V → +5V (U19 only)", "U19's supply; its output is halved into the 3.3 V comparator U53"),
        ("F5", "2 A slow-blow 1206 (v5, N2)", "VIN → +24V_L", "+24V_L had no source: the K1 / K2 coils, the aux loop and U20 (≈ 0.4 A ESTIMATE), fused apart from F2 so the logic supply stays alone"),
        ("U12, U13, U58", "2 × PC817 opto + U58 74LVC1G14 Schmitt inverter (v5, N12)", "K1 aux → U12 (R59 from +24V_L) → R60 pull-up → U58 → AUX_RAW push-pull (→ the debounce U29 → AUX_DB) and GPIO27 (AUX_OK); "
         "S1b/S2b → U13 → GPIO22 (ESTOP_SENSE)", "sw/bringup.py `--estop gpiod:gpiochip0:17:27`; 22 for the button sense. U58 makes AUX_RAW a stiff source, as the debounce model assumes "
         "(an opto emitter with a pull-down would add ≈ 10 kΩ to R_d)"),
        ("F3", f"{BENCH_FUSE} A ATO", "VBUS → arm lead (14 AWG)", "arm branch (sustained ≈ 15 A, Bench supply above)"),
    ] + (u20_rows(bt) if board else [
        ("U20", BASE_SS1["name"], "ch1: S1c/S2c + U27 photoMOS (LATCH); ch2: S1d/S2d; reset SB1b; 2 OFF-delay N/O in series → U21 EN",
         f"hardware SS1 ceiling: base power off {BASE_SS1['t_set']:.1f} s ± {BASE_SS1['tol']:.0%} (ESTIMATE until T17) after any e-stop or board STOP; a rated relay, not a capacitor hold-up. "
         "PIP_BASE_TIMER=omron; D32's default is the board timer pair (PIP_BASE_TIMER=board: same inputs, two series switches instead of the two contacts)"),
        ("U27", "photoMOS relay (AQV252G class, 60 V 2.5 A)", "in U20 ch1, LED driven by LATCH (R78)", "any board STOP (watchdog, WD_B, TH1, UV12, OC, DISC, POR) also starts the base delay")]) + [
        ("Q9, U21", BASE_SWITCH["name"], f"VIN → R79 → VBUS_B; EN through U20; R79 {S['r_s'] * 1e3:.1f} mΩ: limit {bs['i_lim'][1]:.1f} A ({bs['i_lim'][0]:.1f}–{bs['i_lim'][2]:.1f}), "
         f"breaker {bs['i_cb'][1]:.0f} A; R82 {S['r_pwr'] / 1e3:.1f} kΩ: P_FET {bs['p_fet'][1]:.0f} W; C56 {S['c_t'] * 1e9:.0f} nF: fault {bs['t_flt'][1] * 1e3:.1f} ms "
         f"({bs['t_flt'][0] * 1e3:.1f}–{bs['t_flt'][2] * 1e3:.1f}); C55 {S['c_dvdt'] * 1e9:.0f} nF + R81: ramp {bs['t_ramp'] * 1e3:.0f} ms; UVLO R83/R84 on at {bs['uv_on']:.1f} V of EN, "
         f"OVLO R85/R86 off at {bs['ov_off'][1]:.1f} V",
         f"base switch: soft-start {BASE_SWITCH['t_soft'] * 1e3:.0f} ms into the drives' 1.9 mF (the base pre-charge), "
         f"{BASE_SWITCH['i_limit']:.0f} A circuit breaker (latch-off); its body diode returns base regen to VIN after it opens"),
        ("U22", "SN74LVC1G123, 25 ms (as U5: R96, C62)", "B = GPIO23 base heartbeat (`base_heartbeat_ok()`), Q = WD_B", "base watchdog: WD_B low = STOP; ARM needs it"),
        ("Q10, R7, D7, C4, U23, U24, U56, U31", BASE_CLAMP_LEG["name"] + "; C4 10 µF film (v5, N7); U24 50 µs (R94 · C59); U56 SN74LVC1G332 OR3; U31 UCC27517 (was 'U22b')",
         "VBUS_B → R7 → Q10 → GND", "base clamp leg: holds VBUS_B ≤ 26.3 V when the pack cannot sink the ramp's regen (safety_board_sim.md §6); C4 closes its MOSFET–diode loop as C2 does the arm's"),
        ("U25", "SN74LVC1G123 one-shot, 100 ms (R95 100 kΩ, C60 1 µF)", "Ā = U21 EN (falling; through the R88/R89 divider BEN_L)", "FORCE_B: empties VBUS_B in ≈ 1.5 ms once the base switch opens"),
        ("U26, U54, U55", "U26 TLV3202 + R101·C63 RC (50 ms) + D24; glue (v5, N11): U54 SN74LVC1G04, U55 SN74LVC1G08", "VBUS_B divider ∧ ¬EN → DISC_B (GPIO24)",
         "shorted Q9: the Pi sends the BMS discharge-off request (the robot's second break, as for a welded K1)"),
        ("R8", "1 kΩ 3 W", "VBUS_B → GND", "base bus bleeder"),
        ("F4", "20 A ATO (v5, N6: was 'F 20A' with no ref)", "VBUS_B → BASE_OUT (the 4 wheel cartridges)", "base branch fuse"),
        (CASTER_SOL["refs"] + ", D8", f"{CASTER_SOL['n']} × logic-level MOSFET (IRLML2060, 60 V) + D8 1N4007 flyback diode (BOM line 'D18b solenoid driver')", f"VBUS_B → {CASTER_SOL['part']} "
         f"(≈ {CASTER_SOLENOID_A:.1f} A while released, ESTIMATE); gate from the Pi: {CASTER_GPIO} (CASTER_REL, v5, N8) via R105 100 Ω, R106 100 kΩ pull-down",
         f"caster release only while VBUS_B is up: U20 opening (≤ {BASE_SS1['t_hi']:.2f} s) or any power loss locks the casters"),
    ]
    seq = [
        ("OFF / STOPPED", "K1 open, K2 open, LATCH 0 (also after power-up: R9·C9)", "after any stop: FORCE fires once for 100 ms, then the bleeder holds VBUS near 0 V"),
        ("ARM pressed", "needs both mushrooms released (S1b, S2b), WD_OK (the Pi already toggles the heartbeat), TH1 closed", "LATCH ← 1; K2 closes; U11 timer starts"),
        ("PRE-CHARGE", f"VBUS rises through {R_PRE} Ω, τ ≈ {R_PRE * c_bus('M1') * 1e3:.0f} ms (M1)", "FORCE inhibited (no AUX_DB edge, and CLR̄ held low while K2 is driven); OV never trips "
         f"below {CLAMP['v_on'] * (1 - CLAMP['v_tol']) + CLAMP['hyst']:.2f} V; an aborted pre-charge (PRE_TIMEOUT or a stop) fires FORCE once as K2_DRIVE falls"),
        ("RUN", "PRE_OK → Q4 on → K1 closes; the aux bounces (≤ 3 ms ESTIMATE); AUX_DB rises once it has stayed closed ≥ 2.1 ms → RUN set → K2 drops out; Q4 now holds on AUX_DB",
         "drives powered; a bus sag cannot open K1 (PRE_OK has left the hold term), the bring-up enables the drives only after this"),
        ("STOP (any)", "mushroom, WD_OK low, TH1, PRE_TIMEOUT, the Pi (stops the heartbeat), or K1 dropping out for any other reason (coil open, coil dip, shock, AUX wire break)",
         "commanded: LATCH cleared → Q4 off → K1 opens (≤ 10 ms) → AUX_DB falls → FORCE 100 ms (bus < UVLO in ≈ 2 ms). Uncommanded: AUX_DB falls with LATCH high → FORCE at once "
         "(RUN keeps U6's CLR̄ high: no race) → LATCH cleared → K2 stays open (RUN, then LATCH, hold K2_DRIVE low); only SB1 re-arms"),
        ("BASE RAMP (robot)", "any STOP above, or WD_B low (the base loop died)", f"U20's input drops: the base keeps power while the supervisor (or the drives' "
         f"quick-stop) ramps it; " + (f"after {BASE_SS1['t_lo']:.2f}–{BASE_SS1['t_hi']:.2f} s the first of U20's two timers opens its switch in Q9's enable → FORCE_B → the casters lock; "
         "only SB1 re-arms (ARM sets LATCH, which closes the timers' input; after a power-up both timers must first have expired, within 0.35 s of each other)" if board else
         f"after {BASE_SS1['t_set']:.1f} s U20 opens Q9's enable → FORCE_B → the casters lock; only SB1 re-arms (U20 reset)")),
    ]
    L = ["### Safety board (Fable M2; Neon review #2 finding 1 fixes)",
         "Block diagram and netlist of the mandatory bench board. It is a design to be built and reviewed on perfboard / a 2-layer board, not a certified "
         "safety function; part numbers are suggestions with the ratings the checks above need. **Draw it in KiCad and simulate the clamp loop before ordering the board parts** "
         "(M1_READINESS Step 1 gate).", "",
         "**Neon review #2, finding 1, checked against this netlist:** (a) RH-50 is wirewound and there was no freewheel path: **confirmed** (NH-50 + Schottky, table above); "
         "(b) TLV3702 delay: **confirmed** (36 µs; now TLV3202, 55 ns max); the \"10 kHz banging\" is ordinary hysteretic chopping once the diodes are in; "
         "(c) chatter from PRE_OK on a bus sag: **not as described** (PRE_OK compares VBUS with VIN, and with K1 closed they are the same node, so a sag moves both), but the "
         "logic had a real hole: if K1 dropped out for any reason with LATCH still high, K2 re-closed and the board **re-armed itself** without the reset button: now K1 holds on "
         "AUX and any opening clears LATCH; (d) U6 on pin B: **confirmed** (B is rising-edge, Ā falling-edge, TI SCES586; now Ā), and U6's CLR̄ polarity was also inverted "
         "(U15); (e) the 40 A fuse: **confirmed** that it cannot clear 41.7 A, and the SE-1000-24 does not current-limit at all: it shuts down at 105–125 % (*Bench supply* above).", "",
         "**Fable review #2, M2: netlist v4.** (c)'s fix had a race: the clear went through the one-shot, and with K2_DRIVE = LATCH ∧ ¬AUX the same AUX edge that "
         "triggers U6 also pulls its CLR̄ low, so on a K1 drop-out the logic did not command, the board's own model gave no FORCE, a pre-charge re-close and FORCE only "
         "from the 30 ms discrepancy monitor (test T7 wants the far end < 10 V within 4 ms). v4: a **RUN latch** (U28, set when K1 has closed, cleared only with "
         "LATCH) makes K2_DRIVE = LATCH ∧ ¬RUN ∧ ¬PRE_TIMEOUT, so after K1 has closed only a new ARM can drive K2 and an AUX edge never moves U6's CLR̄: the falling "
         "edge fires FORCE, FORCE clears LATCH. The aux is **debounced** (U29) from the contactor's bounce, every logic input reads AUX_DB, and the discrepancy window "
         "becomes 40 ms so that operate + bounce + debounce cannot trip it at ARM. Numbers: *Debounce* below and safety_board_sim.md §5.", "",
         "**Netlist v5 (W22b): the KiCad drawing's issues N1–N13 fixed here, so the drawing no longer patches the netlist** ([safety_board_kicad.md](safety_board_kicad.md)). "
         "N1 the pre-charge resistor is **R5** (R3 is the third clamp NH-50); N2 **F5** 2 A feeds **+24V_L** from VIN; N3 **U32** 5 V LDO for the ACS724; N4 U7 is a "
         "**3-input OR** (SN74LVC1G332: OV ∨ U16 ∨ FORCE); N5 **Q5 MMBTA06** (80 V NPN, drive specified at 3.3 V) and **D9** across K2's coil; N6 refs for every part "
         "(F4, D8, R11–R14, R52/C46, R67/C51, R94/C59, R95/C60, R96/C62, U30, U31, U57, U51, U53); N7 **C4** film cap on the base clamp leg; N8 the caster release on "
         f"**{CASTER_GPIO}**; N9 **SB1 debounce** R62/R63/C49 + U59; N10 **Q4 gate from U9 OUTB at 12 V**, U17 reads the logic-level U8_OUT; N11 the boolean terms on "
         "named glue gates (U40, U41, U43, U44, U46, U47, U52, U54, U55, U56, U60–U63, D21); N12 **U58** Schmitt buffer makes AUX_RAW push-pull; N13 **4 NC blocks** per "
         f"mushroom. Also: a **brown-out supervisor {BROWNOUT['ref']}** on U10's CLR̄ node, the TL431 decoupling at {TL431_DEC['c'] * 1e12:.0f} pF (stable region), and the LM5069 "
         "support values below. Logic terms, thresholds and timers are unchanged, so safety_board_sim.md's rows are unchanged.", ""] + ([
         "**W27a: D32's board timer pair drawn (`PIP_BASE_TIMER=board`, the default; `omron` keeps the G9SA).** U20 is now two independent board-level OFF-delay "
         "timers on their own 3.3 V (U35 from +24V_L): **A**, an RC on a TLV3202 (1 MΩ · 2.2 µF film, reset by an NMOS, ratiometric reference), and **B**, a 32.768 kHz "
         "crystal counter (74HC4060 → 74HC4040, count 72 of 32 Hz). Each has its own input gate (S1c·S2c ∧ S1d·S2d ∧ LATCH, so U27's job, a board STOP starting the "
         "delay, is a gate input now) and its own P-MOSFET switch; the two switches are in series in Q9's enable, so the first timer to expire removes base power. "
         "**Cross-check:** at every power-up a POR window holds both timers reset while the crystal starts, then both run; neither switch may close until both have "
         "expired (BT_PROVEN), and an XOR window latches BT_FAULT if they disagree by more than W (also at every later stop). BT_OK goes to the Pi "
         f"({BT_GPIO}), which starts the base heartbeat only after it. U27, R78, the U20 harness J19 and SB1's second pole are not fitted in this variant. "
         "Not a certified safety function (D32).", "",
         "| Board timer pair (D32, W27a; ESTIMATE where marked in electrical.py `BOARD_TIMER`) | Value | Limit | |", "|---|---|---|---|"] + [
         f"| {a} | {v:.3f} | {lim:.3f} | {'✅' if g else '❌'} |" for a, v, lim, g in bt["checks"]] + [
         f"| A / B / window / POR (min … max) | {bt['a'][0]:.2f} … {bt['a'][2]:.2f} s / {bt['b'][0]:.3f} … {bt['b'][2]:.3f} s / {bt['w'][0]:.2f} … {bt['w'][2]:.2f} s / "
         f"{bt['por'][0]:.1f} … {bt['por'][1]:.1f} s | base-off {bt['eff'][0]:.2f} … {bt['eff'][1]:.2f} s (healthy pair, or a drift the cross-check cannot see); "
         f"{bt['eff_hi_one']:.2f} s with one timer dead (flagged) | |", ""] if board else []) + [
         "| LM5069-1 base switch (v5; TI SNVS452G, ESTIMATE until re-read from the PDF) | Value | Limit | |", "|---|---|---|---|"] + [
         f"| {a} | {v:.2f} | {lim:.2f} | {'✅' if g else '❌'} |" for a, v, lim, g in base_switch_values()["checks"]] + [
         f"| current limit / breaker / power limit / fault time / insertion delay (min … max) | {base_switch_values()['i_lim'][0]:.1f} … {base_switch_values()['i_lim'][2]:.1f} A / "
         f"{base_switch_values()['i_cb'][0]:.0f} … {base_switch_values()['i_cb'][2]:.0f} A / {base_switch_values()['p_fet'][0]:.0f} … {base_switch_values()['p_fet'][2]:.0f} W / "
         f"{base_switch_values()['t_flt'][0] * 1e3:.1f} … {base_switch_values()['t_flt'][2] * 1e3:.1f} ms / {base_switch_values()['t_ins'][0] * 1e3:.0f} … {base_switch_values()['t_ins'][2] * 1e3:.0f} ms | "
         f"R_S {BASE_SW['r_s'] * 1e3:.1f} mΩ, R_PWR {BASE_SW['r_pwr'] / 1e3:.1f} kΩ, C_T {BASE_SW['c_t'] * 1e9:.0f} nF; Q9 energy at a fault ≤ {base_switch_values()['e_fault_max']:.2f} J (SOA: reviewer) | |", "",
         "| AUX debounce (v4) | Value | Limit | |", "|---|---|---|---|"] + [
         f"| {a} | {v * 1e3:.2f} ms | {'≥' if v >= lim else '≤'} {lim * 1e3:.2f} ms | {'✅' if g else '❌'} |" for a, v, lim, g in aux_debounce()["checks"]] + [
         f"| AUX_DB rises / falls (fast … slow corner) | {aux_debounce()['t_stable'][0] * 1e3:.1f} … {aux_debounce()['t_stable'][1] * 1e3:.1f} ms / "
         f"{aux_debounce()['t_fall'][0] * 1e3:.2f} … {aux_debounce()['t_fall'][1] * 1e3:.2f} ms | {K1_BOUNCE['src']} | |", ""] + art + [
         "", "| Ref | Part | Nets | Function |", "|---|---|---|---|"] + [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in nets] + [
         "", "| State | Condition | Effect |", "|---|---|---|"] + [f"| {a} | {b} | {c} |" for a, b, c in seq] + [
         "", "Bench tests of the board before any motor (bring-up step 0): ARM refused with a mushroom pressed or without a heartbeat; pre-charge "
         "reaches VIN − 3 V and K1 closes; a 10 Ω RH-50 dummy load across VBUS holds it under VIN − 3 V and trips PRE_TIMEOUT; heartbeat stopped → K1 opens within "
         f"{t_wd * 1.2 * 1e3:.0f} ms; FORCE pulse seen on the scope at every opening and never during pre-charge; **K1 coil interrupted by hand while armed → LATCH clears and "
         "K2 stays open** (no self re-arm); supply switched off and on → board comes up disarmed; clamp at 26.0 V from a lab supply through 1 Ω with the drain voltage "
         "on the scope (≤ 48 V). **The full procedure with pass/fail numbers is [safety_board_tests.md](safety_board_tests.md)** (Step-1 gate).", ""] + base_channel_lines() + sim_lines()
    return L


def base_channel_lines():
    """W15: the base's own power channel for the category-1 base stop (docs/sw/base_stop.md), with the sequence numbers
    from rnd/safety_board_sim.py §6 (cached JSON)."""
    import json
    p = DOCS / "safety_board_sim.json"
    B = json.loads(p.read_text()).get("base") if p.exists() else None
    S, qs = BASE_SS1, DRIVE_QS
    L = ["### Base channel: category-1 base stop (W15; docs/sw/base_stop.md hardware items 1–6)",
         "The base used to hang after K1, so every e-stop cut it at once (and a drive that shorts its phases would then brake it hard enough to tip). "
         "Now (netlist above, *Base channel*):", "",
         "| base_stop.md item | Hardware / drive answer | |", "|---|---|---|",
         f"| 1. separate base power / enable channel | Q9 solid-state base switch from VIN ({BASE_SWITCH['name']}), not on K1; own watchdog WD_B on GPIO23 "
         "(`base_heartbeat_ok()`), a STOP and ARM term | ✅ |",
         (f"| 2. hardware-timed SS1 ceiling | Q9's enable only through U20's two series switches (`PIP_BASE_TIMER=board`, D32: {S['name']}); each timer's input is the mushrooms' "
          f"own NC blocks + LATCH, so any e-stop or board STOP removes base power {S['t_lo']:.2f}–{S['t_hi']:.2f} s later whatever the software does (set {S['t_set']:.2f} s ± "
          f"{S['tol']:.0%}; {S['src']}; board test T17 measures it) | ✅ (not a certified part) |" if S["kind"] == "board" else
          f"| 2. hardware-timed SS1 ceiling | Q9's enable only through U20's OFF-delay safety contacts ({S['name']}); its input is the mushrooms' own NC blocks + LATCH, "
          f"so any e-stop or board STOP removes base power {S['t_set']:.1f} s ± {S['tol']:.0%} later whatever the software does ({S['src']}) | ✅ |"),
         f"| 3. drive-side ramp when the software is gone | **drive configuration requirement:** quick-stop on CAN timeout ({qs['can_timeout'] * 1e3:.0f} ms) and on disable at "
         f"≤ {qs['a_default']} m/s² at the rim by default; the supervisor writes base_stop_decel() (≤ {qs['a_max']} m/s²) to the drives whenever it changes. "
         "A drive that can only disable or short its phases fails; verify at bench bring-up (sw.gim_discover) | ⚠️ unverified on the GIM |",
         "| 4. no phase-short braking | **drive configuration requirement:** phases float on disable, after the quick-stop and at UVLO (a short brakes ≈ 2.8 m/s² "
         "at 0.8 m/s: safety_board_sim.md §6) | ⚠️ unverified |",
         "| 5. regen on the base branch | the ramp returns ≈ 10 J at ≤ 13 W into VIN (the pack); with the BMS charge FET off a base clamp leg Q10 (same parts and window as "
         "the arm clamp) holds VBUS_B ≤ 26.3 V; never a diode into the arm clamp (FORCE would empty the base bus) | ✅ |",
         "| 6. odometry into the supervisor | software (sw/); the board only needs the base heartbeat | – |",
         "", f"**Cost (BOM owner):** D32 (2026-11-28) chose the board timer pair (≈ ${BOARD_TIMER['price']:.0f}, ± 20 %, not rated; drawn in W27a, `PIP_BASE_TIMER=board`) "
         f"over the Omron G9SA (${BASE_SS1_G9SA['price']:.0f}, 13-week lead), which stays the `omron` option (kits, formal certification). The caster release ({CASTER_SOL['part']}, ≈ {CASTER_SOLENOID_A:.1f} A while released, ESTIMATE) sits on VBUS_B; the base branch's fuse "
         "stays 20 A. Its duty rating at 24 V is not in the listing: if the JF-1264B is intermittent-rated, the Pi holds it with PWM after pull-in (check on arrival).", ""]
    if B:
        L += ["| E-stop sequence (safety_board_sim.md §6) | Arm torque off | Base stopped | Base power off | Speed left |", "|---|---|---|---|---|"]
        for q in B["seqs"]:
            if q["power_lost"]:
                continue
            L.append(f"| {q['name']} | {(q['t_k1_open'] + 0.0038) * 1e3:.0f} ms | {'%.2f s' % q['t_stopped'] if q['t_stopped'] is not None else 'coasts out'} | "
                     f"{q['t_base_off']:.2f} s | {q['v_at_base_off']:.2f} m/s |")
        sn = B["snag"]
        L += ["", f"**Caster lock (W14a open point):** engaging the D18b lock is harmless at any speed, but travelling locked at 0.8 m/s turns any floor step "
              f"into a floor-level snag: {max(r['frac'] for r in sn['rows'] if r['v'] == 0.8):.0%} of the tip energy with the lift up (it tips), ≈ "
              f"{max(r['F_max'] for r in sn['rows'] if r['v'] == 0.8) / 1e3:.1f} kN on a foot (rods ≈ {sn['F_rod']:.0f} N). SW-T2 (implemented in W16a, sw/safety.py): a forced lock "
              f"is deferred until the base is ≤ {sn['v_lock']} m/s (model limit {sn['v_allow']:.2f} m/s) and locked travel is capped by payload (SW-T8 `caster_locked_v_for`: {sn['v_locked_cap']:.2f} m/s unloaded"
              + (f", the basket {B['v_basket']:.2f} m/s" if B.get("v_basket") else "") + "); the hardware locks at "
              "U20's opening and at power loss anyway (safety_board_sim.md §6).", ""]
    return L


def sim_lines():
    """Summary of rnd/safety_board_sim.py (ngspice + logic model), read from its cached JSON (Astra review #3, critical 3)."""
    p = DOCS / "safety_board_sim.json"
    if not p.exists():
        return ["*Run `python -m rnd.safety_board_sim` for the board simulation.*", ""]
    import json
    R = json.loads(p.read_text())
    dm = {(d["which"], d["variant"], d["scale"], d["envelope"], d["corner"]): d for d in R["dumps"]}
    g = lambda w, v="fix", sc=1.0, e=True, c="high": dm.get((w, v, sc, e, c), {})
    coil = R["coil"]
    dis = {d["which"]: d for d in R["discharge"]}
    sc = R["stop_chain"]
    pre = [x for x in R["precharge"] if not x.get("timeout")]
    logic_bad = [x for x in R["logic"] if x["variant"] == "v3 as drawn" and not x["ok"]]
    fix_bad = [x for x in R["logic"] if x["variant"].startswith("v3 + fixes") and not x["ok"]]
    v4 = [x for x in R["logic"] if x["variant"].startswith("v4")]
    lab = lambda v: "v4" if v.startswith("v4") else "W13b fixes" if "fixes" in v else "v3 as drawn"
    unplug = {lab(x["variant"]): x for x in R["logic"] if x["case"].startswith("K1 coil unplugged")}
    fuse_bad = [f for f in R["fuses"] if not f["protected"]]
    L = ["### Safety board simulation (Astra review #3, critical 3)",
         f"`python -m rnd.safety_board_sim` ({R['method'].split(' /')[0]}; [safety_board_sim.md](safety_board_sim.md)): the clamp with the harness to every drive, "
         "pre-charge, the coil drop and the forced discharge as circuits; the logic as an event model of this netlist; fuses against the wires' heating. "
         "A model of an unbuilt board: it changed the netlist above and sets the bench numbers, it does not show that the built board works.", "",
         "| Check | Netlist v3 as drawn | With the changes | |", "|---|---|---|---|",
         f"| Clamp chopper (M1, 1.3 kW regen) | rings at {g('M1', 'v3').get('f_sw_mean', 0) / 1e6:.0f} MHz (simulation aborts): turn-on step ≈ 2 V > 1.2 V window | "
         f"{g('M1').get('f_sw_mean', 0) / 1e3:.1f} kHz with the {CMP_FILTER * 1e6:.0f} µs filter + {T_ON_MIN * 1e6:.0f} µs on-time | ✅ |",
         f"| Highest drive voltage, rated-limit stop (×0.45) M1 / robot | 27.0 V window (v3, with the filter): {g('M1', 'v3+ton').get('v_drive_max', float('nan')):.2f} V already at full regen | "
         f"{g('M1', sc=0.45).get('v_drive_max', float('nan')):.2f} / {g('robot', sc=0.45).get('v_drive_max', float('nan')):.2f} V (≤ 27.5) | ✅ |",
         f"| Highest drive voltage, every joint at peak torque at once M1 / robot | – | {g('M1').get('v_drive_max', float('nan')):.2f} / {g('robot').get('v_drive_max', float('nan')):.2f} V "
         f"(elbow, behind ≈ 0.1 Ω of harness) | ❌ → regen ≤ {R['regen_limit']['M1']['P_max']:.0f} W (M1) / {R['regen_limit']['robot']['P_max']:.0f} W (robot) |",
         f"| Resistor energy, full worst-case dump | – | {g('M1').get('e_res_each', 0):.0f} J (M1) / {g('robot').get('e_res_each', 0):.0f} J (robot, 323 J) per NH-50 ≤ 312 J | ✅ |",
         f"| MOSFET drain peak | – | {max(g('M1').get('v_drain_max', 0), g('robot').get('v_drain_max', 0)):.1f} V ≤ 48 V | ✅ |",
         f"| K1 coil driver drain at turn-off (D1 + Z1) | {coil[0]['v_drain_max']:.0f} V on a 30 V part (avalanche every stop) | {coil[1]['v_drain_max']:.0f} V on a 100 V part | ✅ |",
         f"| Pre-charge: PRE_OK / K1 making current M1, robot | " + " / ".join(f"{x['t_pre_ok'] * 1e3:.0f} ms, {x['i_make']:.0f} A" for x in pre[:2]) +
         " | robot idle draw must stay < ≈ 0.8 A (×1.5 of the ESTIMATE → PRE_TIMEOUT); robot making current vs the ALEV100 make rating | ⚠️ |",
         f"| K1 open → far drive < UVLO M1 / robot | {dis['M1']['t_uvlo_far'] * 1e3:.1f} / {dis['robot']['t_uvlo_far'] * 1e3:.1f} ms | – | ✅ |",
         f"| Heartbeat lost → no torque, worst tolerances (M1) | {sc['M1']['total_datasheet'] * 1e3:.1f} ms with the datasheet release ({sc['M1']['total'] * 1e3:.1f} coil model) | ≤ 50 | ✅ |",
         f"| Logic single faults | {len(logic_bad)} fail: " + "; ".join(x["case"] for x in logic_bad) + f" | W13b fixes: {len(fix_bad)} still fail (" +
         "; ".join(x["case"] for x in fix_bad) + f"); **v4: {sum(x['ok'] for x in v4)} / {len(v4)} pass** | {'✅' if all(x['ok'] for x in v4) else '❌'} |",
         f"| Uncommanded K1 drop (coil unplugged, T7: far end < 10 V ≤ 4 ms after AUX) | " +
         " / ".join(f"{k}: {'no FORCE' if x.get('t7') is None else '%.1f ms' % (1e3 * x['t7'])}{', K2 re-closes' if x.get('k2_reclose') else ''}" for k, x in unplug.items() if k != "v4") +
         f" | v4: {_ms(unplug.get('v4', {}).get('t7'))}, no re-close | {'✅' if unplug.get('v4', {}).get('ok') else '❌'} |",
         f"| Wire protection | " + "; ".join(f"{f['case'].split(':')[0]} unprotected at {min(f['gap']):.0f}–{max(f['gap']):.0f} A" for f in fuse_bad[:1]) +
         " | branch current monitor (U19) | ✅ |", "",
         "**Regen requirement (sw / planner):** the board clamps its own node; each drive sits above it by its regen current × harness resistance. A controlled "
         f"stop may return at most ≈ {R['regen_limit']['M1']['P_max']:.0f} W on the M1 bench arm ({R['regen_limit']['robot']['P_max']:.0f} W on the robot, both arms + lift): "
         "drive limits at rated (bring-up's default) meet it; a peak-limit strength test runs one joint at a time (already the bench rule); the planner's "
         "deceleration limit must keep the sum of τ·ω of the braking joints under it. Board test T12 scopes the bus **at the drive**.", ""]
    ip = ROOT / "docs" / "sw" / "integrated_stop.json"
    if ip.exists():
        I = json.loads(ip.read_text())
        f = {r["fault"]: r for r in I["faults"]}
        bs = f.get("bus silent", {})
        L += [f"**Integrated stop on the virtual bench** (sw/test_s2.py `test_integrated_stop`, docs/sw/integrated_stop.json; board model at monostable +20 % and a "
              f"{I['board']['release_ms']:.0f} ms release): a contact latches the collision fault only and the compliant hold keeps the heartbeat and K1; every hard fault "
              "then overrides it (ms to heartbeat drop / contactor open / no torque: " +
              "; ".join(f"{k} {r['hb_drop_ms']:.0f} / {r['contactor_open_ms']:.0f} / {r['torque_off_ms']:.0f}" for k, r in f.items()) +
              f"). **A silent bus or bus-off is the slow case:** the supervisor needs fb_max_age (20 ms) to call it, then the watchdog runs, so the contactor opens at "
              f"{bs.get('contactor_open_ms', float('nan')):.0f} ms and the hardware path alone ends at ≈ {bs.get('hw_no_torque_ms', float('nan')):.0f} ms, over the 50 ms budget; "
              f"torque is gone at {bs.get('torque_off_ms', float('nan')):.0f} ms only because the drive's own CAN timeout (30 ms) fires. That timeout is unverified on the GIM "
              "(Step 1, sw.gim_discover): without it the hardware path must lose ≈ 11 ms: fb_max_age ≤ 9 ms on the real adapter (it is 20 ms for the 0–9 ms pil9 bus), or watchdog_s ≤ 15 ms (sized at 25 ms on loop jitter).", ""]
    return L


def drop_catch(d=BASELINE, payload_hand=1.0, gap=0.05):
    """Category-0 drop on the bench: with drive torque gone the arm falls about the pitch axis. Energy from horizontal with
    no catch vs. an adjustable padded catch set ≤ gap under the forearm/hand in every powered pose."""
    a = d.arm
    m = lambda j: act(D20.get(j, a.joints[j])[0])["mass"]
    hand = act("STS3215-C018")["mass"] * 2 + a.gripper_mech_mass + a.wrist_cam_mass
    parts = [(a.roll_stage_mass + m("shoulder_roll"), 0.0), (a.yaw_stage_mass + m("upper_yaw"), a.yaw_drop),
             (a.bone_mass_upper + COVER_KG / 2, (a.yaw_drop + a.l_upper) / 2), (m("elbow"), a.l_upper),
             (a.bone_mass_fore + COVER_KG / 2, a.l_upper + a.l_fore / 2), (m("wrist_pitch"), a.l_upper + a.l_fore),
             (hand + payload_hand, a.l_upper + a.l_fore + a.l_hand)]
    M = sum(mm for mm, _ in parts)
    r_com = sum(mm * r for mm, r in parts) / M
    E_free = M * G * r_com - a.spring_k_nm              # horizontal → hanging, minus the balancer's work K·(1 − cos 90°)
    return dict(M=M, r_com=r_com, E_free=E_free, E_catch=M * G * gap, gap=gap, F_static=M * G, wll=10 * M * G)


def a5v2_section(d=BASELINE):
    rb = regen_budget(d)
    m1 = regen_budget(d, payload=2.0, arms=1, lift=False)
    cc = clamp_check(rb, m1)
    st, st1 = stop_timing("robot"), stop_timing("M1")
    pc = precharge("robot")
    dc_m1, dc_r = drop_catch(d, 1.0), drop_catch(d, PAYLOAD_20LB / 2)
    ok = lambda b: "✅" if b else "❌"
    names = {"shoulder_pitch": "shoulder pitch", "shoulder_roll": "shoulder roll", "upper_yaw": "upper-arm yaw", "elbow": "elbow"}
    L = ["## A5 v2 (Astra review #2b, findings 17 + 18)", "",
         "### Regen clamp sized by energy and pulse rating",
         f"Worst case: **both arms + the lift decelerating at once, at the drives' peak torque, from the highest speed each joint can reach**, "
         f"with the {PAYLOAD_20LB:.2f} kg (20 lb) payload split over the two hands and the D20 motors (GIM8108-8 at pitch and elbow, 3:1). "
         "A joint's top speed is the lower of its no-load speed at a full pack (25.2 V) and the speed it can reach within half its range at peak torque "
         "(it has to stop in the other half). Inertia: point masses from params with the arm stretched in each axis's worst direction, +15 %, "
         "plus the reflected rotor (J_rotor ESTIMATE). Friction ignored for the energy (conservative); copper loss at peak current subtracted from the peak power.", "",
         "| Joint (each arm) | Motor | I + rotor (kg·m²) | Top speed (rad/s) | Energy (J) | Peak bus power (W) | Stop time (s) |", "|---|---|---|---|---|---|---|"]
    L += [f"| {names[j]} | {n} | {I:.2f} | {w:.1f} | {E:.0f} | {P:.0f} | {t:.2f} |" for j, n, I, w, E, P, t in rb["rows"]]
    L += [f"| lift (moving {rb['M_lift']:.1f} kg; {rb['M_eq']:.1f} kg with the rotor) | {d.upper.lift_motor} | – | {rb['v_lift']:.2f} m/s | {rb['E_lift']:.0f} | {rb['P_lift']:.0f} | – |",
          f"| **Robot total (2 arms + lift)** | | | | **{rb['E']:.0f} J** | **{rb['P']:.0f} W** | |",
          f"| M1 bench (one arm, 2 kg in hand, D20 motors) | | | | {m1['E']:.0f} J | {m1['P']:.0f} W | |", "",
          f"Continuous regen: lowering the torso at full speed returns {rb['P_lower']:.0f} W, at the rated {act(d.upper.lift_motor)['speed'] * 0.0159:.2f} m/s {rb['P_lower_rated']:.0f} W. "
          f"The clamp's continuous rating is {cc['cont']:.0f} W ({CLAMP["n_res"]} NH-50 on their reference heatsink), so **lowering is capped at the rated speed whenever the pack is full or the "
          "supply is a bench PSU** (planner rule; the clamp's thermal switch latches a fault if it is ignored).", "",
          f"**Part (Neon review #2 finding 1):** {CLAMP['n_res']} × **Vishay Dale NH-50, {CLAMP['r_each']} Ω** (the RH-50's housing with a non-inductive Ayrton-Perry winding: "
          f"Vishay gives the NH the same ratings as the RH, 50 W on its heatsink, short-time overload {NH50['overload']:.0f} × rated for {NH50['t_overload']:.0f} s = "
          f"**{cc['e_rating']:.0f} J per resistor**) in parallel = {cc['R']:.2f} Ω, switched by {CLAMP['mosfet']}, **each resistor with a {FREEWHEEL['name']} across it** "
          f"(freewheel path), a {COMP['name']} with a TL431B reference (on {CLAMP['v_on'] + CLAMP['hyst']:.1f} V, off {CLAMP['v_on'] - CLAMP['hyst']:.1f} V, ± 1 %; {CMP_FILTER * 1e6:.0f} µs filter, {T_ON_MIN * 1e6:.0f} µs minimum on-time), a UCC27524 gate driver with gate resistors "
          f"that set ≈ {T_SW * 1e6:.1f} µs switching edges, 10 µF film capacitors at the MOSFETs, and an 85 °C NC thermal switch on the resistor plate. "
          "**Mandatory on the M1 bench** (a bench PSU cannot sink current). The 33 V TVS stays only as an edge snubber: a TVS that does not conduct at 25.2 V "
          "clamps far above 28 V at current, so it cannot enforce the drive limit (Astra 17). On the bench, an ideal-diode stage stops regen reaching the PSU.", "",
          "| Check | Value | Limit | |", "|---|---|---|---|",
          f"| Sink power at the lowest threshold ({cc['v_lo']:.2f} V² / {cc['R']:.2f} Ω) | {cc['P_cap']:.0f} W | ≥ worst-case peak {rb['P']:.0f} W | {ok(cc['ok_P'])} |",
          f"| Pulse energy per resistor ({rb['E']:.0f} J / {CLAMP['n_res']}) over the longest stop ({cc['t_pulse']:.2f} s; mean {cc['p_avg_each']:.0f} W = "
          f"{cc['p_avg_each'] / NH50['p_rated']:.1f} × rated) | {cc['e_each']:.0f} J | ≤ min(25 % of the 5 s rating, rating × √(t / 5 s)) = {cc['e_each_allow']:.0f} J (ESTIMATE; "
          f"{cc['e_each_allow'] / cc['e_each']:.1f}×) | {ok(cc['ok_E'])} |",
          f"| Highest bus voltage while clamping (+1 % tol. + hysteresis + comparator delay × dV/dt) | {cc['v_peak']:.2f} V | ≤ {V_DRIVE_MAX:.0f} V − 0.5 V | {ok(cc['ok_V'])} |",
          f"| Clamp off at a full pack (lowest threshold − hysteresis) | {cc['v_lo'] - CLAMP['hyst']:.2f} V (with the comparator delay {cc['v_off_min']:.2f} V) | > {V_FULL} V | {ok(cc['ok_off'] and cc['v_off_min'] > V_FULL)} |",
          f"| Peak current (MOSFETs, wiring) | {cc['I_pk']:.0f} A ({cc['I_each']:.0f} A per MOSFET) | 195 A package limit each | ✅ |",
          f"| MOSFET drain at turn-off, **RH-50 without a freewheel diode** (L ≈ {RH50['L'] * 1e6:.0f} µH × {cc['I_each']:.0f} A / {T_SW * 1e6:.1f} µs) | {cc['v_ds_rh']:.0f} V "
          f"(avalanche, {cc['e_avalanche'] * 1e3:.1f} mJ per edge, thousands of edges per second; an NH-50 alone, ≈ {NH50['L'] * 1e6:.0f} µH with leads, still {cc['v_ds_nh']:.0f} V) | ≤ {0.8 * IRFB7530_VDS:.0f} V (80 % of 60 V) | ❌ (the old design) |",
          f"| MOSFET drain at turn-off, NH-50 + freewheel Schottky (V_bus + V_F + {L_LOOP * 1e9:.0f} nH loop × di/dt) | {cc['v_ds_diode']:.1f} V | ≤ {0.8 * IRFB7530_VDS:.0f} V | {ok(cc['ok_ds'])} |",
          f"| **Alternate (Fable #2 minor): stock RH-50 0.56 Ω + the same freewheel Schottky** (the resistor's L is outside the MOSFET–diode loop; L/R ≈ "
          f"{RH50['L'] / CLAMP['r_each'] * 1e6:.0f} µs vs the {T_ON_MIN * 1e6:.0f} µs minimum on-time) | {cc['v_ds_diode']:.1f} V (ngspice: safety_board_sim.md §1, RH-50 rows) | "
          f"≤ {0.8 * IRFB7530_VDS:.0f} V; L/R ≤ ¼ of the min on-time | {ok(cc['ok_ds'] and RH50['L'] / CLAMP['r_each'] <= T_ON_MIN / 4)} |",
          f"| Freewheel pulse per diode | {cc['i_fw']:.0f} A decaying with L/R ≈ {cc['tau_fw'] * 1e6:.1f} µs (NH-50 L ESTIMATE) | IFSM {FREEWHEEL['ifsm']:.0f} A (5 µs); ≥ 10× | {ok(cc['ok_fw'])} |", "",
          "**Comparator speed and switching (finding 1, re-derived):** the clamp is a hysteretic brake chopper: it switches on at the upper threshold, "
          "discharges the bus by the hysteresis, switches off, and repeats while regen lasts; switching at kHz rates is normal for a chopper, the failure was the "
          "missing freewheel path. Worst-case frequency is at a regen current of half the clamp current: f = I_clamp / (4 · C · ΔV).", "",
          "| Bus | C | Worst regen current | Overshoot from the comparator delay (TLV3702 → TLV3202) | Undershoot after switch-off (TLV3702 → TLV3202) | f_sw max | MOSFET switching loss at f_max (each) |",
          "|---|---|---|---|---|---|---|"] + [
          f"| {w} | {x['C'] * 1e3:.1f} mF | {x['i_reg']:.0f} A | {x['over_old'] * 1e3:.0f} → {x['over_new'] * 1e3:.1f} mV | {x['under_old'] * 1e3:.0f} → {x['under_new'] * 1e3:.1f} mV | "
          f"{x['f_max'] / 1e3:.1f} kHz | {x['p_sw']:.1f} W |" for w, x in cc["sw"].items()] + ["",
          f"With the TLV3702's 36 µs the old thresholds (26.5 V, 0.4 V) would have dipped to {cc['v_off_min_old']:.2f} V, under a full pack (the clamp then drains the supply / pack), "
          f"and overshot by up to {max(x['over_old'] for x in cc['sw'].values()):.2f} V; with the TLV3202 both are negligible. 0.8 V of hysteresis (the review's suggestion) "
          "does not fit inside 25.2 … 27.5 V with a ± 1 % threshold. **Astra review #3 (rnd/safety_board_sim.py, ngspice):** the fast comparator alone rings at MHz, "
          "because the clamp's own turn-on step at the board node (≈ 146 A × C1's ESR plus the film capacitor's sag, ≈ 2 V) exceeds the window; a "
          f"{CMP_FILTER * 1e6:.0f} µs divider filter and a {T_ON_MIN * 1e6:.0f} µs minimum on-time (U16) bound the chopper to a few kHz, and the window moved "
          f"down to on {CLAMP['v_on'] + CLAMP['hyst']:.1f} / off {CLAMP['v_on'] - CLAMP['hyst']:.1f} V because the drives sit above the board by their regen current × harness "
          "resistance (*Safety board simulation* below).", "",
          "Check on the restrained rig (Astra 17): a dummy capacitive energy source first, then one axis; scope the bus **at the drive** and the **MOSFET drains** for a simultaneous stop, "
          "a PSU trip and a contactor opening. Confirm the NH-50 pulse capability for a ≈ 5× / 0.4 s pulse with Vishay (the 5 s rating and the √t scaling are not a pulse curve), "
          "and simulate the clamp loop (LTspice: bus C, NH-50 + lead L, diode, MOSFET, gate R) before ordering the board.", "",
          "### Pre-charge, switched (not in parallel), and the forced discharge as a one-shot",
          f"The loop-40 diagram drew 22 Ω permanently across the contactor: it would keep feeding ≈ 1 A into a stopped bus. Now a relay **K_PRE** (10 A / 30 VDC) in series "
          f"with a {R_PRE} Ω RH-50 closes only when both mushrooms are released, the watchdog is healthy and reset is pressed; the main contactor closes when the bus reaches "
          f"V_supply − 3 V; K_PRE then opens. Every stop opens K_PRE too (it hangs on the same safety chain), and it opens after {T_PRE_TIMEOUT:.0f} s if the bus never comes up (latched fault). "
          f"With {pc['C'] * 1e3:.1f} mF on the robot bus (4.7 mF + 15 drivers × 0.47 mF, ESTIMATE): τ = {pc['tau'] * 1e3:.0f} ms, 95 % in {pc['t95'] * 1e3:.0f} ms, inrush {pc['i_in']:.1f} A, "
          f"{pc['E']:.1f} J in the resistor; idle driver draw sags the bus only {pc['droop']:.1f} V. A shorted bus for the full timeout puts {pc['e_fault']:.0f} J in it (rating {pc['e_rating']:.0f} J). "
          "22 Ω would have left the bus ≈ 13 V short with the drivers' idle current.", "",
          f"**Fable M2 (pre-charge fought the clamp):** the earlier text forced the clamp on *while* the contactor was open, and pre-charge runs *while* it is open, so "
          f"{R_PRE} Ω would have fed {pc['R_clamp']:.2f} Ω and the bus would sit at {pc['v_fight']:.1f} V until K_PRE timed out. Now the forced discharge is a "
          f"**{T_FORCE * 1e3:.0f} ms one-shot on the contactor's opening edge** (second SN74LVC1G123, triggered by the aux contact opening), **ANDed with NOT K_PRE**; "
          f"the overvoltage comparator stays a level (it never fires below {CLAMP['v_on'] * (1 - CLAMP['v_tol']) + CLAMP['hyst']:.2f} V, so not during pre-charge). {T_FORCE * 1e3:.0f} ms is {pc['n_tau_force']:.0f} × the "
          f"{pc['tau_dis'] * 1e3:.1f} ms discharge time constant (bus < 0.1 V, {pc['E_dis']:.1f} J into the clamp). Anything that recharges the bus later "
          f"(a falling arm back-driving its motors) is held under {CLAMP['v_on'] * (1 + CLAMP['v_tol']) + CLAMP['hyst']:.1f} V by the comparator and bled by a permanent {R_BLEED / 1000:.0f} kΩ resistor "
          f"(≈ {pc['t_bleed']:.0f} s to 10 V; {pc['i_bleed'] * 1000:.0f} mA, {pc['droop_bleed']:.2f} V of pre-charge droop). Sequence and netlist: *Safety board* below.", "",
          "### Watchdog timing budget (SW2 < 50 ms)",
          f"The control loop runs at {WATCHDOG['loop_hz']:.0f} Hz and toggles the heartbeat line only after a complete healthy cycle. The watchdog is an SN74LVC1G123 "
          f"retriggerable monostable (t_w ≈ R·C, TI SLVA720) on its own 3.3 V LDO, set to **{WATCHDOG['t_nom'] * 1e3:.0f} ms** (±{WATCHDOG['tol']:.0%} with a C0G capacitor; "
          "sw/config/bringup.yaml `watchdog_s`, the one value the board, the virtual bench and the bring-up check use). "
          "Its output gates the MOSFET in series with the contactor coil, which also runs through both mushrooms' NC contacts. "
          "**The contactor alone isn't torque-off:** the drives keep running from the bus capacitors. The contactor's aux contact opening fires the discharge one-shot, "
          "so the bus is discharged through the clamp resistors.", ""] + watchdog_lines(st, st1) + [
          "| Step (robot, Pi hung) | Time (ms) |", "|---|---|"]
    L += [f"| {n} | {t * 1e3:.1f} |" for n, t in st["rows"]]
    L += [f"| **Total: heartbeat lost → no drive torque** | **{st['total'] * 1e3:.1f}** (M1 bench {st1['total'] * 1e3:.1f}; SW2 budget {SW2_BUDGET * 1e3:.0f}) "
          f"{ok(st['total'] <= SW2_BUDGET and st1['total'] <= SW2_BUDGET)} |", "",
          ("**One source (W18):** the steps are `stop_chain_rows()`, which rnd/safety_board_sim.py's `stop_chain` sums too, and the discharge step is the "
           f"board simulation's (netlist v4, far drive through the harness, aux lag included; the RC model at the board alone gives {st['t_rc'] * 1e3:.1f} / "
           f"{st1['t_rc'] * 1e3:.1f} ms). Board sim *total with the datasheet release* (safety_board_sim.md §3, what readiness uses): "
           f"{_f_ms(st['t_sim'])} / {_f_ms(st1['t_sim'])} ms {ok(st['sim_agrees'] and st1['sim_agrees'])}"
           + ("" if st["sim_agrees"] and st1["sim_agrees"] else ": **the sim JSON is stale, re-run `python -m rnd.safety_board_sim`**") + "."
           if st["source"] == "sim" else "**No board simulation JSON:** the discharge step is the RC model at the board; run `python -m rnd.safety_board_sim`."), "",
          f"Mushroom pressed: {st['t_button'] * 1e3:.0f} ms. Without the forced discharge, the drivers' idle draw alone would take ≈ {st['t_dis_passive'] * 1e3:.0f} ms to bring the bus to UVLO: "
          "the old design could not meet 50 ms. The software path is faster when the Pi is alive: the supervisor latches, sends DISABLE to every drive the next cycle "
          f"(≤ {st['t_sw'] * 1e3:.0f} ms) and stops the heartbeat. Day-1 checks: the drives' UVLO and CAN-timeout behaviour, the ALEV100 release time with its coil suppression; "
          "measure button → contacts → current → motion with a supported dummy load, including a hung Pi.", ""] + bench_supply_lines(d) + safety_board_lines() + [
          "### Category-0 drop protection (bench)",
          f"Category 0 removes torque, so the arm falls (Astra 18). From horizontal, the M1 arm (D20 motors, 1 kg in hand, {dc_m1['M']:.1f} kg outboard of pitch, COM {dc_m1['r_com'] * 1000:.0f} mm) "
          f"releases **{dc_m1['E_free']:.0f} J** after the balancer's share; with a 10 lb half-basket it is {dc_r['E_free']:.0f} J. Rules for every powered bench test:",
          f"- **Mechanical catch:** an adjustable padded cradle (EVA foam on a bolted aluminium bar) set ≤ {dc_m1['gap'] * 1000:.0f} mm under the forearm or hand in every pose under test, "
          f"or a Dyneema tether from the stand with ≤ {dc_m1['gap'] * 1000:.0f} mm slack: drop energy ≤ {dc_m1['E_catch']:.1f} J. Rated ≥ {dc_m1['wll']:.0f} N (10 × the arm's weight).",
          "- Payload tray under the gripper; belt guards on; the stand bolted to the bench; operator outside the whole fall envelope (remote button).",
          "- On the robot: the arms stay category 0 and the base is SS1 through its own channel (*Base channel* above); the lift pawl holds the torso.", ""]
    return L


def can_load(motors, node_frames, hz, bits=130, rate=1e6):
    """Bus utilisation: 2 frames per motor per cycle (command + reply) + node frames (A14)."""
    return (2 * motors + node_frames) * bits * hz / rate


def pack_check(cont, peak):
    """Neon review #2 finding 11: pack, BMS, main fuse and the software pack-current budget against the branch currents."""
    r_pack = 6 * PACK["dcir_cell"] / PACK["cells_p"] + R_PATH
    sw = SW_PACK
    return dict(r_pack=r_pack, sag=sw["i_peak"] * r_pack, v50=6 * PACK["ocv50"] - sw["i_peak"] * r_pack, v20=6 * 3.50 - sw["i_peak"] * r_pack,
                v_sag_peak=6 * PACK["ocv50"] - peak * r_pack, trim=1 - sw["i_peak"] / peak)


def pack_lines(cont, peak):
    ok = lambda b: "✅" if b else "❌"
    pc, P, B, sw, F = pack_check(cont, peak), PACK, BMS, SW_PACK, MAIN_FUSE
    return ["### Pack and BMS (Neon review #2 finding 11)",
            f"**Verified.** The BOM paired a {P['name']} (an FPV pack: no BMS, no cell fusing; {P['cont']:.0f} A continuous only with an 80 °C cut-off, "
            f"{P['cont_nocut']:.0f} A without, {P['burst']:.0f} A burst; {P['src']}) with a “40 A JK class” BMS (ESTIMATE). The branch table gives "
            f"{cont:.1f} A worst sustained and ≈ {peak:.0f} A peak: the 40 A BMS trips on the peak and the pack's own continuous rating is below the sustained figure. "
            "The review's alternatives do not fit this bus: a 24 V LiFePO4 pack is 8S (29.2 V full) and a 7S Li-ion pack is 29.4 V full, both over the drives' 28 V "
            "maximum (GIM6010 manual 12–28 V). So the pack stays 6S, gets a BMS with real headroom, and the software caps what it may draw:", "",
            "| Item | Choice | Rating | Load | |", "|---|---|---|---|---|",
            f"| BMS | {B['name']} (${B['price']:.0f}; {B['src']}) | {B['cont']:.0f} A cont. / {B['peak']:.0f} A peak | {peak:.0f} A peak | {ok(B['cont'] >= 2 * peak)} ({B['cont'] / peak:.1f}× on continuous) |",
            f"| Pack, peak | {P['name']} | {P['burst']:.0f} A burst | software cap **{sw['i_peak']:.0f} A** (the {peak:.0f} A diversity peak trimmed {pc['trim']:.0%}, arms first) | {ok(sw['i_peak'] <= 0.8 * P['burst'])} ({P['burst'] / sw['i_peak']:.2f}×) |",
            f"| Pack, sustained | same | {P['cont']:.0f} A with an 80 °C cut-off | software cap **{sw['i_avg']:.0f} A** over a {sw['t_avg']:.0f} s rolling mean; BMS NTCs on the cells, discharge cut at {sw['t_cell_max']:.0f} °C | {ok(sw['i_avg'] <= 0.8 * P['cont'])} |",
            f"| Main fuse (pack → contactor) | {F['name']} ({F['src']}) | {F['rating']} A | ≥ 1.25 × {cont:.1f} A = {1.25 * cont:.0f} A; the {sw['i_peak']:.0f} A cap is {sw['i_peak'] / F['rating']:.0%} for ≤ 1 s | {ok(F['rating'] >= 1.25 * cont)} |",
            f"| Pack connector | XT90 (Amass: 40 A cont. / 90 A burst) instead of the pack's XT60 (30 / 60 A) | 40 A | {sw['i_avg']:.0f} A mean, {sw['i_peak']:.0f} A peak | {ok(sw['i_avg'] <= 40 and sw['i_peak'] <= 90)} |",
            f"| Voltage at the {sw['i_peak']:.0f} A cap (6S2P, {P['dcir_cell'] * 1e3:.0f} mΩ/cell + {R_PATH * 1e3:.0f} mΩ path, ESTIMATE: {pc['r_pack'] * 1e3:.0f} mΩ) | – | drives 12–28 V | "
            f"{pc['v50']:.1f} V at 50 % SoC, {pc['v20']:.1f} V at 20 % | {ok(pc['v20'] >= 12)} (the review is right that it sags under 20 V; it trips nothing) |", "",
            "**Software budget (requirement for sw/, owner of the supervisor):** every cycle the supervisor sums the drives' estimated bus currents "
            f"(the gim_bus_current model above, at the measured bus voltage) and scales the arm torque limits so the sum stays ≤ {sw['i_peak']:.0f} A and the "
            f"{sw['t_avg']:.0f} s mean ≤ {sw['i_avg']:.0f} A; base and lift keep priority (they hold the robot up). The BMS reports current and cell temperatures on CAN A, so the "
            "budget is checked against a measurement, not only the model. Typical draw is far below either cap (next paragraph).", "",
            f"Packaging: the pack sits in a steel battery box in the base bay (ESTIMATE line in the BOM), the BMS's two NTCs taped to the cells; "
            "if the measured mean ever approaches the cap, the Lumenier NDAA variant of the same pack is listed at 60 A cont. / 120 A burst (GetFPV; price not found).", ""]


# ---- W27a: electrical follow-ups of the CAD harness (W24c, harness.md *Harness as built*) and the W25b wrist camera
# (gripper_rack.md: a USB UVC camera on the static side of the jaw, its lead through a 10 mm wrist-roll cassette).
AWG_OHM_M = {16: 13.17e-3, 18: 20.95e-3, 26: 133.9e-3, 28: 212.9e-3, 30: 338.6e-3}   # Ω/m at 20 °C (annealed Cu)
XT30_22 = dict(i_cont=15.0, i_burst=30.0, src="Amass XT30(2+2) listing: power pins 15 A cont. / 30 A burst (ESTIMATE until the datasheet is read)")
CONTACT_R = 0.5e-3                    # Ω per XT60 contact (ESTIMATE, Amass ≤ 0.6 mΩ)
PAWL_12V_A = 0.6                      # A, 12 V pawl release solenoid while held (ESTIMATE; ≤ 1 s per lift move, lift.md)
LIDAR = dict(name="RPLIDAR C1", baud=460800, v=5.0, i_run=0.30, i_start=0.6, src="Slamtec C1 listing: UART 3.3 V TTL 460800 bps, 5 V (current ESTIMATE)")
GIM_V_MIN_DRIVE = 12.0                # GIM6010 manual: 12–28 V
CAN_Z = (95.0, 140.0)                 # ISO 11898-2 cable impedance range
STUB_MAX_1M = 0.30                    # m, usual drop-stub limit at 1 Mbit/s
USB2 = dict(l_max=5.0, iso_max=24.576e6, v_min_dev=4.40, src="USB 2.0 spec: 5 m per segment (26 ns), high-bandwidth isochronous 3 × 1024 B per 125 µs, device ≥ 4.40 V")
WRIST_CAM = dict(name="USB UVC OV9281 global-shutter board (1280 × 800 mono)", i=0.25, modes=[("640 × 400 Y8 60 fps", 640 * 400 * 60), ("1280 × 800 Y8 30 fps", 1280 * 800 * 30),
                                                                                            ("1280 × 800 MJPEG 30 fps (≈ 10:1)", 1280 * 800 * 30 / 10)],
                 src="W25b gripper_rack.md (camera on the static jaw side; ESTIMATE board ≈ $45–60); current ESTIMATE")
# the arm's USB path from the tray hub, harness.md *Trunks* CAD lengths (cut lengths in brackets): pitch ribbon, shoulder ribbon,
# forearm ribbon, hand ribbon (camera pigtail), m
USB_PATH = dict(pitch=(1.11, 1.28), shoulder=(1.41, 1.61), forearm=(0.92, 1.07), hand=(1.62, 1.84), pigtail=(0.06, 0.13))
ROLL_CASSETTE_H = 10.0                # mm, W25b (hand.WR_CASS: 8 → 10 mm for the camera lead)
RIBBON_OLD_ROLL = 6.8                 # mm, the wrist-roll ribbon before the camera (STS lead + Qwiic, harness.md *Joint crossings*)
USB_FLAT_W = 4 * 0.65                 # mm, 4 cores side by side: D+ / D− 30 AWG, 5 V / GND 28 AWG, ETFE thin wall (OD ≈ 0.62–0.68 mm)


def harness_followups(d=BASELINE):
    """W27a: the electrical side of the W24c CAD harness and of W25b's wrist camera, each as a check row."""
    rows = []

    def add(item, value, limit, ok, note):
        rows.append((item, value, limit, ok, note))
    # 1. XT30(2+2) per motor
    for n in ("GIM6010-8", "GIM8108-36"):
        g = act(n)
        run, pk = gim_bus_current(g["rated"], g["speed"], n), gim_bus_current(g["peak"], 0.0, n)
        add(f"XT30(2+2) motor drop, {n}: rated run / peak stall bus current", f"{run:.1f} / {pk:.1f} A", f"{XT30_22['i_cont']:.0f} / {XT30_22['i_burst']:.0f} A",
            run <= XT30_22["i_cont"] and pk <= XT30_22["i_burst"], XT30_22["src"])
    wp = J4310["i_peak"] * 24 / V_MIN
    add("XT30(2+2) motor drop, DM-J4310 (peak at 24 V phase-side, as bus current at the 20 V pack)", f"{wp:.1f} A", f"{XT30_22['i_cont']:.0f} A", wp <= XT30_22["i_cont"],
        "the 2 signal pins carry CAN H/L only (mA); one plug per motor instead of a VH2 + GH4 pair")
    # 2. lift fed from the base, pawl from the torso 12 V
    br = {n: (c, p) for n, c, p, _ in branches(d)}
    lc, lp = br["Lift cartridge + pawl solenoid"]
    l_lift = 0.47 + 0.32                              # B-RNG cut + B-LFT pigtail cut (harness.md), m
    dv = lp * 2 * l_lift * AWG_OHM_M[16]
    add("lift feed from the base: its own 16 AWG pair in the base ring (F 10 A branch after K1), drop at the 9.3 A stall", f"{dv * 1e3:.0f} mV",
        "≤ 0.5 V", dv <= 0.5, "**not** a T-splice on VBUS_B: that would put the lift on the category-1 base channel (powered for the 2.25 s base delay after an e-stop); "
        "the lift stays category 0 on its F 10 A branch from VBUS, only its route moves into the base-ring trunk")
    add("lift pawl solenoid on the torso 12 V converter (12 V 10 A, after K1): head servos stalled + pawl", f"{2 * STS_STALL_A + PAWL_12V_A:.1f} A", "10 A",
        2 * STS_STALL_A + PAWL_12V_A <= 10.0, f"pawl ≈ {PAWL_12V_A} A ESTIMATE, ≤ 1 s per move; still category 0 (drops at K1: the pawl falls in); the branch table keeps its sustained figures")
    # 3. lidar on UART over the 14-pin coupling pogo
    l_uart = 0.39 + 0.47 + 0.23 + 1.47 + 0.10         # pigtail, base ring, B-PLG, umbilical, tray (cut, m)
    c_line = 100e-12 * l_uart                          # ≈ 100 pF/m single-ended in the flat ribbon (ESTIMATE)
    tr = 2.2 * 100.0 * c_line
    add(f"lidar UART ({LIDAR['name']}, {LIDAR['baud']} bit/s) over {l_uart:.1f} m: 10–90 % edge with a 100 Ω series resistor vs 5 % of a bit",
        f"{tr * 1e9:.0f} ns", f"{0.05e9 / LIDAR['baud']:.0f} ns", tr <= 0.05 / LIDAR["baud"],
        "2 new pogo pins (LIDAR_TX, LIDAR_RX; 12 → 14-pin block) to the Pi's UART0 (GPIO14 / 15); keep a GND core between the UART pair and the 24 V feeds in the umbilical")
    v_l = LIDAR["v"] - LIDAR["i_start"] * 2 * l_uart * AWG_OHM_M[26]
    add("(rejected option) lidar 5 V if it came down the umbilical on 26 AWG (start current)", f"{v_l:.2f} V", "≥ 4.8 V", v_l >= 4.8,
        "so the lidar's 5 V comes from the base side (the base sensor node's 24 → 5 V, ≥ 0.8 A, or a $2 buck there): only TX / RX + the existing GND pins cross the coupling")
    # 4. 28 AWG CAN pairs in the shoulder ribbon
    z28 = 120 / math.sqrt(1.9) * math.acosh(0.62 / 0.32)   # ≈ 28 AWG (Ø0.32) on 0.62 mm centres, ε_eff ≈ 1.9 (ETFE + air): ESTIMATE
    add("28 AWG twisted CAN pair (shoulder ribbon): impedance", f"≈ {z28:.0f} Ω", f"{CAN_Z[0]:.0f}–{CAN_Z[1]:.0f} Ω", CAN_Z[0] <= z28 <= CAN_Z[1],
        "ESTIMATE from the geometry (0.15 mm ETFE wall); 19/40 stranded high-flex for the clock springs")
    l_b1 = USB_PATH["pitch"][1] + USB_PATH["shoulder"][1]
    r_loop = 2 * USB_PATH["shoulder"][1] * AWG_OHM_M[28]
    add("B1 / C1 bus, 28 AWG part: loop resistance vs the 60 Ω terminated load (signal loss)", f"{r_loop:.2f} Ω ({r_loop / 60:.1%})", "≤ 5 %", r_loop / 60 <= 0.05,
        f"bus length ≈ {l_b1:.1f} m (≪ 40 m at 1 Mbit/s); drop stubs ≤ 0.2 m (T-splices) ≤ {STUB_MAX_1M} m")
    # 5. 16 AWG arm feeds in the umbilical
    a_pk = next(p for n, c, p in ((n, *br[n]) for n in br) if n.startswith("Left arm"))
    r_umb = 2 * 1.47 * AWG_OHM_M[16] + 4 * CONTACT_R            # cut length + and −, two XT60 pairs
    dv_umb = a_pk * r_umb
    v_cap = None
    for line in pack_lines(37.3, 74):
        if "Voltage at the 70 A cap" in line:
            v_cap = float(line.split("|")[4].split("V at 20")[0].split("V at 50 % SoC,")[-1].strip())
    v_far = (v_cap or 17.1) - dv_umb - 2.6
    add("umbilical arm feed (2 × 16 AWG ETFE per arm, 1.47 m cut, 2 XT60 pairs): drop at the 38 A arm peak", f"{dv_umb:.2f} V", "–", True,
        "harness.md W24c (14 AWG would be 0.94 V); sustained 13.7 A in 16 AWG is the in-arm ribbon's case too, covered by U19's 16 A / 5 s trip")
    add("farthest arm drive at the 70 A cap, 20 % SoC (pack sag − umbilical − the arm's own 2.6 V)", f"{v_far:.1f} V", f"≥ {GIM_V_MIN_DRIVE:.0f} V (GIM)",
        v_far >= GIM_V_MIN_DRIVE, "at a 20 V pack and the 38 A arm peak alone: ≥ 15.5 V (harness.md); the thin case is the full 70 A cap at a nearly empty pack")
    # 6. B2 / C2 termination, pitch encoder, torso node
    add("CAN B2 / C2 termination: adapter + DM-J4310 (120 Ω in its XT30(2+2) plug), elbow node mid-bus (terminator off)", "2 × 120 Ω", "2 per bus", True,
        "sw/config/can_map.yaml `termination: [adapter, wpitch]`; the elbow node's stub ≤ 0.2 m")
    add("pitch encoder (AS5048A, SPI) read by the torso node, 0.16 m pigtail at ≤ 1 MHz", "0.16 m", "≤ 0.3 m", True,
        "SPI does not cross the detach plug or the clock springs; the shoulder node keeps yaw (SPI) + roll (PWM on a 28 AWG core)")
    add("torso node (RP2040, hub tray): USB CDC to the hub, 2 × AS5048A (pitch L / R), TTL 3 (head), chest light, I²S speaker amp", "+1 node", "–", True,
        "on USB, not CAN: the pitch frames (500 Hz) do not load B1 / C1 (46 %), one node serves both arms; powered from the hub's 5 V")
    # 7. W25b wrist camera: USB UVC on the static jaw side
    l_cad = sum(v[0] for v in USB_PATH.values())
    l_cut = sum(v[1] for v in USB_PATH.values())
    add("(without a forearm hub) wrist camera USB from the tray hub to the jaw (pitch + shoulder + forearm + hand ribbons + pigtail)", f"{l_cad:.2f} m ({l_cut:.2f} m cut)",
        f"≤ {USB2['l_max']:.0f} m per USB 2.0 segment", l_cad <= USB2["l_max"],
        "over the limit: a USB 2.0 hub chip (FE1.1s class) on the forearm, in the old CSI-bridge pocket, re-times it")
    l_up = USB_PATH["pitch"][1] + USB_PATH["shoulder"][1] + USB_PATH["forearm"][1]
    l_dn = USB_PATH["hand"][1] + USB_PATH["pigtail"][1]
    add("with the forearm hub: tray hub → forearm hub / forearm hub → camera (cut)", f"{l_up:.2f} / {l_dn:.2f} m", f"≤ {USB2['l_max']:.0f} m each", max(l_up, l_dn) <= USB2["l_max"], USB2["src"])
    for nm, px in WRIST_CAM["modes"]:
        bps = px * 8 if "MJPEG" not in nm else px * 8
        ok = bps / 8 <= USB2["iso_max"]
        add(f"wrist camera bandwidth, {nm}", f"{bps / 1e6:.0f} Mbit/s ({bps / 8 / USB2['iso_max']:.0%} of a HS isochronous slot)", "≤ 196 Mbit/s", ok,
            "per arm on its own detach-plug pair and hub port; the head RGB-D uses the hub's USB 3 lanes" if ok else "too much for USB 2.0: run binned (640 × 400) or MJPEG")
    v_cam = 5.0 - WRIST_CAM["i"] * 2 * l_dn * AWG_OHM_M[28]
    add("camera 5 V at the jaw (forearm hub's 5 V, 28 AWG 5 V / GND cores over the hand ribbon)", f"{v_cam:.2f} V", f"≥ {USB2['v_min_dev']:.2f} V", v_cam >= USB2["v_min_dev"],
        f"camera ≈ {WRIST_CAM['i']} A ESTIMATE; the hub board makes 5 V from the arm's 24 V (≈ $2 buck)")
    w_new = RIBBON_OLD_ROLL + USB_FLAT_W
    add("wrist-roll ribbon width with the USB lead (STS lead + Qwiic + 4-core flat USB) in the 10 mm cassette", f"{w_new:.1f} mm", f"≤ {ROLL_CASSETTE_H - 0.5:.1f} mm",
        w_new <= ROLL_CASSETTE_H - 0.5, "D+ / D− adjacent with GND and 5 V either side; ≈ 110–130 Ω differential in a flat lay (90 Ω nominal): fine over 1.9 m, bench-test the stream "
        "at both roll ends; the wrist-pitch ribbon loses the 16 mm CSI FFC: 22.8 → ≈ 9.4 mm")
    return rows


def harness_followup_lines(d=BASELINE):
    rows = harness_followups(d)
    L = ["## Harness electrical follow-ups (W27a: the W24c CAD harness and the W25b wrist camera)", "",
         "harness.md *Harness as built* changed the wiring; these are its electrical checks. The branch table above keeps its rows (the lift's "
         "feed moves into the base-ring trunk but stays on its F 10 A branch after K1; the pawl's 12 V comes from the torso converter).", "",
         "| Item | Value | Limit | | Note |", "|---|---|---|---|---|"]
    L += [f"| {a} | {v} | {lim} | {'✅' if ok else '❌ (not used)'} | {n} |" for a, v, lim, ok, n in rows]
    L += ["", "**Wrist camera (W25b): the CSI module and the CSI → USB bridge are dropped.** The camera rides the wrist roll on the static jaw side, so its lead must "
          "cross the roll cassette, where a 16 mm CSI FFC cannot wind but a 4-core USB lead can (10 mm cassette). A UVC board (the bridge is on it) replaces the "
          "module + bridge. Its USB path from the tray hub is over USB 2.0's 5 m, so the old bridge pocket on the forearm gets a small USB 2.0 hub board "
          "(FE1.1s class + 12 MHz crystal + a 24 → 5 V buck, ESTIMATE ≈ $6 per arm). Run it at 640 × 400 Y8 60 fps or MJPEG: full 1280 × 800 Y8 at 30 fps does not fit a "
          "USB 2.0 isochronous slot. Each arm's camera has its own detach-plug pogo pair and hub port.", "",
          "**For the harness / sw owners (not changed here):** the lidar's 5 V from the base node (not the umbilical), its TX / RX on pogo pins 13–14 to the "
          "Pi's UART0; the lift pair in the base ring is its own pair from the F 10 A branch, never a VBUS_B T-splice; can_map B2 / C2 "
          "`termination: [adapter, wpitch]` (done in sw/config, W27a); the torso node on USB; the forearm hub board in the bridge pocket.", ""]
    return L


def report(d=BASELINE):
    rows = branches(d)
    cont = sum(r[1] for r in rows)
    peak = sum(r[2] for r in rows) * 0.6                          # not every branch peaks at once (diversity 0.6, ESTIMATE)
    L = ["# Electrical architecture (auto-generated by `python -m rnd.electrical`)", "",
         "## Power distribution (24 V class, 6S Li-ion)", "",
         "```",
         "6S2P 10 Ah pack ─ JK-B2A8S20P BMS (200 A) ─ XT90 ─ MAIN FUSE 60 A ─┬─ LOGIC branch (always on): 5 V 5 A DC-DC → Pi 5, cameras, lidar, CAN/TTL adapters",
         "                                                         ├─ BASE CHANNEL (W15, NOT on the contactor): Q9 base switch (LM5069-1 + IRFB7530, soft-start = base pre-charge) enabled through " + (f"U20's two board OFF-delay timers (D32, {BASE_SS1['t_lo']:.2f}–{BASE_SS1['t_hi']:.2f} s)" if BASE_TIMER_KIND == "board" else "U20's OFF-delay safety contacts (G9SA-321-T075, 2.0 s)"),
         "                                                         │    └─ VBUS_B ─┬─ base clamp leg Q10 (1 × NH-50, 26.0 / 25.7 V) + FORCE_B on the switch's opening edge",
         "                                                         │               ├─ F 20 A → base: 4 wheel cartridges (CAN bus A; stop category 1: ramp, then U20 removes power)",
         f"                                                         │               └─ {CASTER_SOL['part']} (released only while powered: U20 opening locks them)",
         "                                                         └─ E-STOP CONTACTOR (ALEV100, DC-rated; coil: mushroom NC ×2 in series → watchdog MOSFET; aux contact → feedback + discharge)",
         "                                                            └─ PRE-CHARGE branch around it: relay K_PRE (opens on every stop) + 3.3 Ω RH-50 (A5 v2: switched, never permanent)",
         "                                                              ├─ REGEN CLAMP / BUS DISCHARGE on the motor bus: TLV3202 comparator on 26.0 / off 25.7 V ± 1 %, 2 µs filter, 50 µs min on-time → 3 × IRFB7530 → 3 × 0.56 Ω NH-50, each with a freewheel Schottky (Neon #2 F1); forced on by a 100 ms one-shot on the contactor's opening edge (never while K_PRE is closed)",
         "                                                              ├─ 12 V 10 A DC-DC → STS3215 servos (A5: now downstream of the contactor)",
         "                                                              ├─ F 10 A → lift cartridge (on the deck: its own pair in the base-ring trunk; CAN bus A); pawl solenoid on the torso 12 V",
         "                                                              ├─ F 20 A → left arm via detach plug (CAN bus B, TTL bus 1)",
         "                                                              └─ F 20 A → right arm via detach plug (CAN bus C, TTL bus 2)",
         "LOGIC 24 V ─ F 1 A ─ D11 FACE SCREEN (ESP32-S3-Touch-LCD-4.3B, 7–36 V input; CAN A drop at the head; isolated DI senses the e-stop loop)",
         "DOCK PADS (skirt, 45°) ─ ideal-diode reverse-polarity guard ─ F 7.5 A ─ BMS charge port   (charger 25.2 V CC/CV, 5 A)",
         "```", "",
         "**Docking charge path (loop 27):**",
         "- The dock's output is off until the robot answers on the ID pad: the base sensor node pulls a coded load, the dock's ESP32-C3 checks it, then closes its MOSFET.",
         "- The robot may run while it charges (idle ≈ 33 W ≈ 1.4 A of the 5 A), so a stock charger could never see current fall to its end-of-charge level. The robot therefore tells the dock to stop at 4.15 V/cell over the ID line (from BMS telemetry).",
         "- The JK-B2A8S20P is a common-port BMS (charge and load on the same P−); confirm on arrival, the wiring above assumes it.", "",
         "| Branch | Worst sustained bus current (A), for fuse/wire sizing | Peak (A) | Fuse (A, slow-blow) |", "|---|---|---|---|"]
    L += [f"| {n} | {c:.1f} | {p:.1f} | {f} |" for n, c, p, f in rows]
    from .budget import power_budget
    _, _, avg_w, hours = power_budget(d)
    L += [f"| **Pack** | **{cont:.1f}** | **{peak:.0f}** (diversity 0.6) | main {MAIN_FUSE['rating']} |", "",
          f"Typical draw is far lower: the duty-cycle power budget averages **{avg_w:.0f} W ≈ {avg_w / V_NOM:.1f} A** (runtime {hours:.1f} h on 222 Wh).", "",
          ""] + pack_lines(cont, peak) + [
          "## E-stop behaviour (A5, loop 40: external review finding 6)",
          "- **Two-channel mushrooms (torso back, base rear).** Channel 1 opens the contactor coil loop directly (hardware, no software in the path). "
          "Channel 2 tells the Pi and the sensor nodes, which command a controlled stop. Motor power drops; logic stays up to log and report.",
          "- **Stop category:** loop 39 had a *safe stop 1* with a 0.5 s capacitor hold-up. A capacitor delay is not a dependable timer, so the **arms, lift and "
          "servos are category 0** (power cut at once). The arms go limp; the balancer and belt friction slow the fall (≈ 0.3 s to the stop at the hanging pose; a 1 kg payload "
          "is released by the gripper's own back-drive). **The base is category 1 (W15, docs/sw/base_stop.md):** a hard base stop tips the robot (tip.md), so the base has "
          + (f"its own switch behind two independent board-level OFF-delay timers (D32, `PIP_BASE_TIMER=board`: set {BASE_SS1['t_set']:.2f} s, base off "
             f"{BASE_SS1['t_lo']:.2f}–{BASE_SS1['t_hi']:.2f} s, cross-checked at every power-up; not a certified part; the Omron G9SA stays the `omron` option): "
             if BASE_TIMER_KIND == "board" else f"its own switch behind a rated OFF-delay safety relay ({BASE_SS1['name'].split(' AC')[0]}, {BASE_SS1['t_set']:.1f} s): ")
          + "the supervisor (or, with the Pi dead, the "
          "drives' own CAN-timeout quick-stop) ramps it down while it keeps power, then the timer removes base power whatever the software does "
          "(*Base channel* below; safety_board_sim.md §6).",
          "- **Everything that moves is downstream of the contactor, except the base:** loop 39 fed the 12 V servo converter from the logic branch, so the wrists, grippers and head "
          "kept power in an e-stop. It now sits after the contactor. The base sits after its own time-limited switch (stop category 1).",
          "- **Torso:** the lift pawl is spring-applied, so it drops in and the torso holds (A15 reviews the pawl itself).",
          "- Not a certified safety function. The bench arm runs inside a marked keep-out zone until SW2 is measured.",
          ""] + a5v2_section() + [
          "", "## Data buses",
          "| Bus | Members | Rate | Load at 500 Hz |", "|---|---|---|---|",
          f"| CAN A | 4 wheels + lift + base sensor node + D11 screen (≤ 50 Hz) | 1 Mbps, **250 Hz** | {can_load(5, 2, 250):.0%} |",
          f"| CAN B1 / C1 (one per arm) | shoulder pitch, roll, yaw + the encoder frame of the elbow node | 1 Mbps, 500 Hz | {can_load(3, 1, 500):.0%} |",
          f"| CAN B2 / C2 (one per arm) | elbow + DM-J4310 wrist pitch + the elbow node (tactile/ToF frame, TTL bridge for wrist roll + gripper, D14) | 1 Mbps, 500 Hz | {can_load(2, 3, 500):.0%} |",
          "| TTL 3 | head pan + tilt (torso node) | 1 Mbps half-duplex | light |",
          "| USB (torso node) | the torso node (W27a): both pitch encoders (500 Hz), TTL 3 bridge, chest light, speaker | USB 2.0 FS (CDC) | light |",
          f"| UART0 (Pi GPIO14 / 15) | lidar ({LIDAR['name']}, W24c: was USB) across the coupling's 14-pin pogo | {LIDAR['baud']} bit/s | – |",
          f"| *Loop 39 layout, for reference* | *one bus per arm: 5 motors + node at 500 Hz (with D14's bridge)* | | *{can_load(5, 4, 500):.0%}: too high (review finding 15)* |",
          "",
          "**A14 (loop 40):** each arm gets two CAN channels (≈ 45 % each, room for retries and jitter) and the base runs at 250 Hz. Five channels in all: "
          "five candleLight USB-CAN adapters (FYSETC UCAN class, gs_usb SocketCAN; loop 47 cost pass replaced the 2-channel SPI HAT). **M1 needs 2 channels** (one arm). "
          "Load model: 2 frames per motor per cycle (command + reply) and node frames, ≈ 130 bit per 8-byte frame with stuffing.",
          "| USB3 | head RGB-D (Gemini 2); USB 2.0: 2 wrist UVC cameras (W25b, each behind a forearm hub), mic, torso node | – | Pi 5 has 2 × USB3; use a powered USB3 hub |", "",
          "## Connectors",
          "| Interface | Power | Signal |", "|---|---|---|",
          "| Arm detach plug (blind-mate, floats in a printed mount beside the V-band) | **XT60** (Amass 30 A cont. / 60 A burst; was XT30, 15 A, under the 20 A fuse and the 38 A peak: Neon #2 F10) | "
          "**10-pin** 2 mm pogo block: CAN1 H/L, CAN2 H/L, **USB D+/D− (adjacent, GND pins either side)**, 3 × GND, ID strap (the old 6-pin block had no USB at all; rnd/harness.py) |",
          "| Upper ↔ base coupling (under the cam lever) | **3 × XT60**: left arm, right arm, lift + 12 V + logic (one XT60 at 30 A was under the upper's sustained load; rnd/harness.py *Lift umbilical*) | "
          "**14-pin** pogo (W24c: was 12): CAN A H/L, e-stop loop ×2 (torso mushroom), ESTOP_SENSE, heartbeat, AUX_OK, 5 V sense, GND ×2, always-on logic 24 V ×2 (≤ 4 A), "
          "LIDAR_TX, LIDAR_RX |",
          "| Battery slide-out | **XT90** (keyed; 40 A cont. / 90 A burst) | balance lead to the charger only |",
          f"| Dock contacts (skirt at 45°, flush brass pads) | + at {DOCK_PADS['+'][0]:.0f} mm, − at {DOCK_PADS['−'][0]:.0f} mm, {DOCK_PAD_W:.0f} × {DOCK_PADS['+'][1]:.0f} mm pads, 5 A (Neon #2 F12: were 60 × 12 mm at 60 / 100) | "
          f"ID pad at {DOCK_PADS['ID'][0]:.0f} mm ({DOCK_PAD_W:.0f} × {DOCK_PADS['ID'][1]:.0f}) → 1 kΩ + 5.6 V TVS → base sensor node (handshake, stop-charge command); dock_sim.md *Contacts and retention* |",
          "| Every GIM / DM motor (W24c) | **XT30(2+2)**: 24 V + CAN H/L in one plug (15 A), T-spliced onto the trunk | (in the same plug); the STS servos keep their 3-pin leads |", "",
          "**Cable routing (loop 32, rnd/harness.py):** torsion through the short shaft bores can't absorb the joint ranges (cable rated ~±360°/m). "
          "Every joint crossing uses a **clock-spring spiral** in an annular cavity around the joint axis. No slip rings. "
          "D12 kept the stiffest cable at Ø2.2 mm with a MIPI-CSI flat-flex and a USB bridge on the forearm; W25b moves the camera to the jaw (a USB UVC board, a 4-core "
          "USB lead through the 10 mm roll cassette, a USB 2.0 hub on the forearm: *Harness electrical follow-ups*). "
          "Loop 40: yaw back to ±150° with a real clock-spring cassette; **D14:** the elbow node makes 12 V and drives the TTL servo bus, so only 24 V, CAN (two pairs, A14) "
          "and USB cross the shoulder joints. Neon #2 F10: the 24 V pair is 16 AWG thin-wall fluoropolymer (was 20 AWG silicone), the USB crosses the detach plug on its own pogo pair "
          "to a hub in the torso e-tray, and the base → torso lift umbilical is now specified. See [harness.md](harness.md).", ""] + harness_followup_lines(d)
    return "\n".join(L), cont, peak


if __name__ == "__main__":
    md, c, p = report()
    (DOCS / "electrical.md").write_text(md)
    print(md)
