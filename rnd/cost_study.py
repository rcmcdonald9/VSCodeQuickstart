"""W34a cost-down study v2 (a study only: no design or BOM default changes).  python -m rnd.cost_study

Reads the live BOM lines (rnd.bom.items()) and writes docs/rnd/cost_down_v2.md + docs/rnd/cost_study.json: the pareto of
the top 25 lines with the need each serves, the idea table (saving / risk / re-check / status), three packages against
the owner's $5,500 limit, the price-risk register and the owner questions. Prices found by web search are dated
2026-11-29 (search snippets; several shop pages were not reachable from the session, so each is ESTIMATE until a cart
or a quote confirms it). Re-check results quoted here were run in a scratch copy of the tree (W34a_PROGRESS.md).
"""
from __future__ import annotations

import json
from pathlib import Path

from . import bom as B

DOCS = Path(__file__).resolve().parent.parent / "docs" / "rnd"
LIMIT, AIM = 5500.0, 4000.0
C = 1 + B.CONTINGENCY
SEARCH = "web search 2026-11-29"


def _committed_total():
    try:
        return json.loads((DOCS / "bom.json").read_text())["total"]
    except (OSError, KeyError, ValueError):
        return None


def _committed_d20(base):
    """Landed delta of D20 (GIM8108-8 at pitch + elbow) from bom.json; ≈ $267."""
    try:
        return json.loads((DOCS / "bom.json").read_text())["with_d20"] - base
    except (OSError, KeyError, ValueError, TypeError):
        return 267.0


# --- the need each of the top lines serves (requirement / decision / finding); matched on the item name prefix ----------
NEEDS = [
    ("GIM6010-8", "11 units: 6 arm belt joints (pitch, yaw, elbow × 2; D4, R2 whole-workspace 1.50× at the 1.5 target), 4 base wheels (D2, R4 threshold 1.5× at target, R6), the lift (D5, R1)"),
    ("GIM8108-36", "D24 inline shoulder roll (owner-approved 2026-11-27); D29: no belt roll"),
    ("DM-J4310", "D4 wrist pitch (the STS wrist was under-rated); D21 basket wrist loads"),
    ("D26 integral pinion", "D26 (couplings out) + Astra #3 m7: the keyed Ø12 was 0.68–1.19× in rotating-bending fatigue; 6 arm stages + lift"),
    ("Head RGB-D camera", "D8 head vantage; perception for SW-T1/T6/T7 (people near, basket carry); the AI stack later"),
    ("PETG", "R13 printed structure + D23 / R17 covers (print_plan 14.8 kg + 20 % spare)"),
    ("C1 joint, both arms (M1 kit line × 2): Steel crush", "Neon #2 F3 (printed clamps keep ≈ 30 % preload); pitch / yaw stall rows need QT steel (E355 1.07×, 4130 1.08×: D29)"),
    ("Harness from the CAD", "RND_PLAN §1 rule 7a(a): a CAD harness pre-wired per module (W24c)"),
    ("6S 10 Ah", "R7 runtime (3.4 h est.), D7 24 V bus; 90 A burst vs the 74 A peak"),
    ("E-stop", "R12 safety, A5 v2 (contactor with aux, pre-charge, watchdog); G-SB review (D30)"),
    ("6\" DuraOmni", "D2 4 × 6\" omni base (A10 tip margin vs kiwi)"),
    ("STS3215", "wrist roll + gripper × 2 arms (D4, D16, W25b rack1), head pan + tilt (D8)"),
    ("Wrist camera", "D9 / D12 global-shutter wrist cameras (W27a USB UVC swap pending)"),
    ("Thermal (Fable M7", "thermal: capless sleeve task day 102–103 °C > 100 limit (Fable M7)"),
    ("6S smart BMS", "Neon #2 F11 (a 40 A BMS tripped on the 74 A peak); A13 telemetry for the dock"),
    ("USB-CAN", "A14 five CAN channels (base + lift, two per arm)"),
    ("Regen clamp", "A5 v2 / Neon #2 F1: the bus's only over-voltage protection at 2.8 kW peak regen"),
    ("Joint-side absolute", "D9: hand error 4.3 → 0.9 mm (R2 positioning ≤ 2 mm fails without them)"),
    ("Inline roll output adapter", "D24: a printed adapter holds ≈ 85 N·m < 103 N·m stall (roll.py); W16c stop dogs"),
    ("Inline roll front stop", "R17 hard gate: the W16c roll hard stop (3.91× at stall)"),
    ("Carbon tubes", "D4d bones: R2 hand sag (2.0 mm at the 2 mm target)"),
    ("2D lidar", "D2b position estimate (R4 accurate position)"),
    ("C1 joint, both arms (M1 kit line × 2): Machined", "Astra #3 m9: sleeve foot on the spigot 0.75 → 1.43× (7075 over 6061)"),
    ("Fasteners (other)", "torso / head / misc. fasteners, epoxy, grease: an unsourced lump (W28a flag)"),
    ("IMU (BNO085)", "D2b position estimate (IMU + optical flow)"),
]


def need(n):
    return next((t for k, t in NEEDS if n.startswith(k)), "—")


def line(I, prefix):
    """(qty, unit, line $) of the first BOM line whose item starts with prefix."""
    for _, n, q, u, _ in I:
        if n.startswith(prefix):
            return q, u, q * u
    raise KeyError(prefix)


METAL = ("D26 integral pinion", "D26 tension ring", "D26 pitch exit-slot", "Chassis plate", "C1 joint", "Inline roll output adapter",
         "Inline roll front stop (W16c, both arms): R17", "Inline roll (W8c, both arms): Rear plate ring", "W21a wrist-roll spindle", "Inline roll hardware")


def metal_pool(I):
    return sum(q * u for _, n, q, u, _ in I if n.startswith(METAL))


# per-arm lines outside the two arm subsystems (sensors, nodes, electronics): (prefix, units per arm)
PER_ARM = [("Wrist camera", 1), ("Fingertip tactile", 2), ("Gripper ToF", 1), ("Joint-side absolute", 3), ("Inline-roll joint encoder", 1),
           ("Sensor nodes", 2), ("USB-CAN", 2), ("D14 elbow-node", 1), ("Arm-branch current", 1)]


def one_arm(I):
    sub = B.subsystems(I)
    arm = (sub["Arms ×2: actuators"] + sub["Arms ×2: drive, joints, bones"]) / 2
    extra = sum(line(I, p)[1] * k for p, k in PER_ARM)
    return arm, extra


def ideas(I):
    """Every idea: dict(id, kind, t, s ($ of lines saved), basis, gates, recheck, result, status, pkg)."""
    q_can, u_can, _ = line(I, "USB-CAN")
    _, _, fpc = line(I, "Head RGB-D USB 3.0")
    q_vb, u_vb, vb = line(I, "W21a V-band")
    _, _, lump = line(I, "Fasteners (other)")
    q_enc, u_enc, _ = line(I, "Joint-side absolute")
    q_tac, u_tac, _ = line(I, "Fingertip tactile")
    q_tof, u_tof, tof = line(I, "Gripper ToF")
    q_cam, u_cam, _ = line(I, "Wrist camera")
    _, _, wr_brg = line(I, "6804 full complement")
    _, _, wr_sp = line(I, "W21a wrist-roll spindle")
    dock = sum(q * u for c, n, q, u, _ in I if c == "Docking charger" and not n.startswith("6S Li-ion CC/CV"))
    _, _, head = line(I, "Head RGB-D camera")
    pool = metal_pool(I)
    arm, extra = one_arm(I)
    return [
        # --- 1. sourcing only (no design change, no gate touched) ---
        dict(id="S1", kind="sourcing", t="USB-CAN adapters (5) at the street price of the same FYSETC UCAN / STM32F072 candleLight board",
             s=q_can * (u_can - 12.0), basis=f"reach.dog UCAN V1.0 $9.95 (sale, list $14.95), MatterHackers $19, Newegg $19.03 ({SEARCH}); $12 ESTIMATE",
             gates="none", recheck="same board + firmware (gs_usb); arrival check", result="—", status="counted", pkg=1),
        dict(id="S2", kind="sourcing", t="M4 heat-set inserts: generic brass 100-packs instead of the Newark Heat-Sert listing (2 packs)",
             s=2 * (15.93 - 11.49), basis=f"Walmart 100 × M4 × 4 OD 6 knurled $11.49 vs Newark $15.93 ({SEARCH})",
             gates="none (pull-out rows assume a generic brass insert)", recheck="insert OD / length match the CAD bores (M4 × 4, OD 6: to confirm)",
             result="—", status="counted", pkg=1),
        dict(id="S3", kind="sourcing", t="One RFQ for all custom metal (pinions, C1 sleeves + rings + flange + crank, roll adapters + stop rings, tension rings, "
             "rear plate rings, spindles, chassis plate, straps) at robot qty + M1 spares", s=0.15 * pool,
             basis=f"−15 % of the ${pool:,.0f} pool is an ESTIMATE (no quote); the $7 turned sleeves and $35 hobbed pinions are themselves unquoted",
             gates="none", recheck="first-article inspection (pinion profile vs a stock belt, material certificates)",
             result="not counted (D29: count only once quoted); could also go UP (hobbed HTD teeth)", status="note", pkg=None),
        # --- 2. spec / policy changes ---
        dict(id="P1", kind="spec", t="Head USB 3.0 FPC → bench reserve: the Gemini 2 runs first on the harness's slim USB 2.0 lead (W24c's own 'bench USB 2 first')",
             s=fpc - 2.3 * 3.0, basis="harness.py usb3f $18 / m vs slim USB 2.0 $3 / m (2.3 m)", gates="none until the bench",
             recheck="bench: depth + colour streams on USB 2.0; buy the FPC only if they need USB 3", result="moved to the bench reserve (listed, not in the expected total)",
             status="counted", pkg=2),
        dict(id="P2", kind="spec", t="V-band disc-spring stacks → bench reserve with coupon C21 (keep only if C21 confirms the embedding loss)",
             s=vb, basis="BOM line (ESTIMATE); its own 'could wait: partly' note", gates="R3 detach clamp (service row 1.07× with the stack)",
             recheck="coupon C21 (bare clamp vs stack on printed ferrules)", result="moved to the bench reserve; the row stands until C21 says otherwise",
             status="counted", pkg=2),
        dict(id="P3", kind="spec", t="'Fasteners (other)' $60 lump → a priced list from the W26a fastener audit (torso / head / covers: 67 + 9 screws)",
             s=lump - 30.0, basis="fastener_audit.md: 76 torso / head / cover screws ≈ $6 + inserts ≈ $5 + threadlocker / grease ≈ $15 + spare ≈ $4 = $30 ESTIMATE; "
             "the epoxy is already its own line (structural epoxy $25)", gates="none", recheck="the §4 10(c) list replaces the lump (W28a flag)",
             result="ESTIMATE until the list is written", status="counted", pkg=2),
        dict(id="P4", kind="spec", t="Inline-roll 61806 outer race bonded with the structural epoxy already bought; drop the Loctite 660 tube (cost_down #8)",
             s=28.99, basis="Loctite 660 50 ml $28.99 (BOM source, 2026-11-27); EA 9466 / DP420 cartridge already in the BOM ($25)",
             gates="R2 roll-support row", recheck="done here (hand calc): the race seat is printed PETG (roll_arm_rear), so the bond is steel-to-PETG; "
             "anaerobics are a metal-to-metal product (on a plastic seat they need a primer such as 7649 and can stress-crack it; maker "
             "guidance, to confirm on the 660 TDS), a gap-filling epoxy suits a 0.3 mm gap; bond "
             "pressure on the projected seat (Ø42 × 7 = 294 mm²) 1.9 MPa service (548 N) / 6.8 MPa fault (1,986 N, joints.md) vs epoxy "
             "compressive strength ≫ 50 MPa; coupon still advised (COUPONS.md bonded race)", result="facts changed since D29 (the skip was file ownership, "
             "and the seat is printed): recommend", status="counted", pkg=2),
        dict(id="T1", kind="spec", t="Wrist cameras: the W25b / W27a USB UVC OV9281 board at the street price (the swap is already decided; the line still prices CSI + bridge)",
             s=q_cam * (u_cam - 26.0), basis=f"Waveshare OV9281 1MP USB Camera (A) $25.99 ({SEARCH}; page not reachable from the session: ESTIMATE); W25b guessed $45–60",
             gates="R2 whole workspace (1.50× at target; rack1 used ≈ 51 of the ≈ 57 g the gate allowed at the hand, params.py)", recheck="board fits the gripper's static side; mass ≤ wrist_cam_mass 50 g "
             "with the cable; harness re-run (W27a)", result="pending W27a", status="pending", pkg=2),
        dict(id="T2", kind="spec", t="PETG: a budget 10 kg bundle (Kingroon class) instead of Elegoo PETG Pro, after a layer-adhesion coupon",
             s=2 * (109.99 - 90.0), basis=f"Kingroon 10 kg $59.80–61 (AliExpress promos, Aug 2026), $89.99 (Amazon), $104 (eBay) ({SEARCH}); counted at $90 (−$40), up to −$100 at $60",
             gates="FEA printed parts (min margin 1.5× vs 12 MPa across layers: at the target)", recheck="across-layer tensile coupon from the budget spool ≥ 12 MPa "
             "(COUPONS.md), or budget PETG for covers only", result="pending coupon", status="pending", pkg=2),
        dict(id="R1", kind="spec", t="Flat laser-cut 3 mm rear caps (no fins) on the 4 yaw + elbow cartridges, machined finned caps on pitch only",
             s=4 * (15.0 - 6.0), basis="SendCutSend-class Ø90 × 3 disc ≈ $6 ESTIMATE vs the $15 finned cap", gates="thermal",
             recheck="run here (scratch copy, rnd.thermal with a 'flat' cap: fin 1.0 × disc, same 0.5 K/W pad): B0 worst 1 kg hold, band hi: yaw 94 → 137 °C, "
             "elbow 85 → 120 °C (limit 100)", result="FAIL: not adopted", status="rejected", pkg=None),
        dict(id="R2", kind="spec", t="GIM6010-8 ($70) at wrist pitch instead of the DM-J4310 ($125)", s=2 * (125.0 - 70.0),
             basis="BOM prices", gates="R2 whole workspace", recheck="by arithmetic: +88 g a hand (388 vs 300 g) vs the 1.50× gate, where rack1 already used ≈ 51 of the ≈ 57 g the gate allowed at the hand (params.py GRIPPERS note)",
             result="FAIL: not adopted", status="rejected", pkg=None),
        dict(id="R3", kind="spec", t="E355 stock tube for the 12 yaw C1 sleeves", s=12 * 7.0 - 10.0, basis="joints.py SLEEVE_STOCK", gates="R2 yaw stall row",
             recheck="already in the tree: 4.5 × 0.6 E355+SR ≈ 1.07× at the yaw stall", result="fails the project's margin: not re-proposed", status="rejected", pkg=None),
        # --- 3. owner scope questions ---
        dict(id="Q1", kind="owner", t="First build with ONE full arm (the M1 arm); the second arm bought after the bench", s=arm + extra,
             basis=f"½ of the two arm subsystems (${arm:,.0f}) + its sensors, nodes, CAN adapters, buck, branch trip (${extra:,.0f}); harness / PETG shares not counted",
             gates="R2 two-handed 4/4, R2c, R2d (both already fail on the default motors); A10 / R3 / twin with an asymmetric robot",
             recheck="A10 tip, R3 masses and the twin for a one-arm robot (no params switch today; not run)", result="owner", status="owner", pkg=3),
        dict(id="Q3a", kind="owner", t="D9: MT6701 encoders on the 7 shaft-end joints (PIP_JOINT_ENCODER=mt6701)", s=q_enc * (u_enc - 5.0),
             basis="BOM $12 vs MT6701 boards $2.80–8 (eBay, Walmart; " + SEARCH + "); AS5048A boards really cost $14–22, so the true gap is larger",
             gates="R2 positioning ≤ 2 mm", recheck="run here (run_all --quick, PIP_JOINT_ENCODER=mt6701): 0.9 → 1.1 mm (≤ 2 mm ✅); every other scorecard row unchanged",
             result="passes every gate; not D9's 0.9 mm", status="owner", pkg=3),
        dict(id="Q3b", kind="owner", t="D9: one tactile pad per gripper, as the CAD draws it (fixed finger)", s=(q_tac - 2) * u_tac,
             basis="BOM 4 × $10 vs CAD 1 per gripper (W28a flag)", gates="none", recheck="none (CAD and harness already have one)", result="owner (D9 wording)",
             status="owner", pkg=3),
        dict(id="Q3c", kind="owner", t="D9: drop the gripper ToF (VL53L4CD); pre-grasp alignment from the wrist camera", s=tof,
             basis="BOM line", gates="none", recheck="software only (sw grasp approach)", result="owner (D9 sensor set)", status="owner", pkg=3),
        dict(id="Q4", kind="owner", t="Fault-only wrist-roll hardware: caged 61804 + printed spindle (accept brinelling after a shoulder-roll stall fault)",
             s=wr_brg - 4 * 0.92 + wr_sp, basis="W22a lines: the service rows pass with the caged pair (s0 6.9) and PETG; only the stall-fault rows fail",
             gates="R2 fault rows (a project criterion, not an owner gate)", recheck="none; replace the $1 bearings after a stall fault", result="owner / lead",
             status="owner", pkg=3),
        dict(id="Q5", kind="owner", t="Dock later: charge by plugging in at first (the charger stays)", s=dock,
             basis="dock contacts, electronics, baseplate lines", gates="none (R7 unaffected); self-docking waits", recheck="none", result="owner",
             status="owner", pkg=3),
        dict(id="Q6", kind="owner", t="Head RGB-D bought in the AI phase, as D10 does for the Jetson", s=head,
             basis="store.orbbec.com $234 (" + SEARCH + "); RobotShop $269", gates="none in the hardware phase; SW-T1/T6/T7 default to 'not clear' (safe) without perception",
             recheck="none", result="a phase split, not a saving: shown, not in the package totals", status="owner-split", pkg=None),
    ]


# lines priced below today's market (found in this pass): (item, qty, BOM unit, market low, market high, source)
PRICE_RISK = [
    ("STS3215-C018", 6, 19.5, 21.99, 31.38, "Waveshare ST3215 $21.99; AIFitLab $26; RobotShop $31.38"),
    ("6\" DuraOmni omni wheel", 4, 33.0, 37.50, 40.00, "AndyMark am-3154 $37.50; RobotShop $40"),
    ("AS5048A encoder boards", 7, 12.0, 14.0, 21.99, "Tindie SmallRobots $14 (4+); eBay $15.56–17.66; iFlight $21.99"),
    ("TE LEV100A5ANG contactor (in the e-stop line)", 1, 92.0, 108.90, 133.91, "DigiKey $108.90–133.91 (findchips / DigiKey.it)"),
    ("RPLIDAR C1", 1, 69.0, 79.99, 79.99, "Waveshare $79.99 (Ozrobotics $52.20 is the outlier)"),
    ("VL53L1X cliff ToF", 4, 8.0, 9.95, 14.99, "Olimex €9.95, Adafruit $14.95, Waveshare $14.99"),
    ("VL53L4CD gripper ToF", 2, 8.0, 9.95, 14.99, "as the VL53L1X class (ESTIMATE)"),
    ("6804 full complement (Enduro MAX class)", 4, 10.0, 12.75, 19.95, "Northwest Bicycle $12.75 (sale); MTB Direct $18.95–19.95"),
    ("GIM6010-8 if the $70 backorder fails (D29 #2 fallback)", 11, 70.0, 70.0, 90.0, "Robotics Center $70 backordered; aifitlab $90"),
    ("DM-J4310 if the $125 backorder fails", 2, 125.0, 125.0, 150.0, "AIFit $125 backordered; Robotics Center $150 (M1)"),
]
CHECKED_OK = [
    ("Lumenier NAV 6S 10 Ah", "RaceDayQuads $149.99, in stock (BOM $150)"),
    ("JK-B2A8S20P-HC BMS", "nkon €83.95 (BOM $95); 18650batterystore $145 sold out; Fogstar £94.99 is the no-CAN variant"),
    ("Orbbec Gemini 2", "store.orbbec.com $234 (BOM $234); RobotShop $269; OAK-D Lite $269 (cost_down.md)"),
    ("GIM8108-36 with driver", "SteadyWin store $239.80 (BOM $240); $190 listings are the bare motor without the SDC303"),
    ("DM-J4310-2EC V1.1", "Foxtech $116–120 ships from China; OpenELAB $166.99; AIFit $125 (BOM) backordered"),
    ("Carbon tubes", "eBay 40 × 38 × 500 from ≈ $24–31; BOM $70 for both sizes: no saving"),
    ("Harness rows", "already AliExpress-class unit prices (Amass XT30 2+2 $1, JST-SM $0.20–0.35): no saving"),
]


# the share of each earlier idea's saving that sits in one arm's lines (for the one-arm package 3b)
ARM_SHARE = {"S1": 2 / 5, "S2": 1 / 2, "P2": 1 / 2, "P4": 1 / 2, "T1": 1 / 2, "Q3a": 3 / 7, "Q3b": 1 / 2, "Q3c": 1 / 2, "Q4": 1 / 2}


def packages(I, base):
    X = ideas(I)
    land = lambda s: s * C
    p = {1: [x for x in X if x["pkg"] == 1 and x["status"] == "counted"],
         2: [x for x in X if x["pkg"] == 2 and x["status"] == "counted"],
         "2t": [x for x in X if x["pkg"] == 2 and x["status"] == "pending"],
         3: [x for x in X if x["pkg"] == 3 and x["id"] != "Q1"],
         "3b": [x for x in X if x["id"] == "Q1"]}
    s = {k: land(sum(x["s"] for x in v)) for k, v in p.items()}
    # Q1 after the other packages: the removed arm's share of the savings already counted in its lines is not saved twice
    s["3b"] -= land(sum(x["s"] * ARM_SHARE[x["id"]] for x in X if x["id"] in ARM_SHARE))
    t1 = base - s[1]
    t2 = t1 - s[2]
    t2t = t2 - s["2t"]
    t3 = t2t - s[3]
    t3b = t3 - s["3b"]
    return X, s, dict(p1=t1, p2=t2, p2t=t2t, p3=t3, p3b=t3b)


def report():
    I = B.items()
    lines_total = sum(q * u for _, _, q, u, _ in I)
    live = B.landed(I)
    base = _committed_total() or live
    d20 = _committed_d20(base)
    X, s, T = packages(I, base)
    rows = sorted(I, key=lambda r: -r[2] * r[3])
    top = rows[:25]
    cum = 0.0
    risk_lo = sum(q * (lo - u) for _, q, u, lo, hi, _ in PRICE_RISK[:8])
    risk_hi = sum(q * (hi - u) for _, q, u, lo, hi, _ in PRICE_RISK[:8])
    risk_mot = sum(q * (hi - u) for _, q, u, lo, hi, _ in PRICE_RISK[8:])
    reserve = sum(x["s"] for x in X if x["id"] in ("P1", "P2"))
    f = lambda v: f"${v:,.0f}"
    g = lambda v: f"{'+' if v >= 0 else '−'}${abs(v):,.0f}"
    L = ["# Cost-down study v2 (W34a; generated by `python -m rnd.cost_study`)", "",
         "**A study, not a change:** no design file, params default or BOM line was edited. Owner and lead decide. Prices found in this pass "
         f"are from {SEARCH} (search snippets; several shop pages were not reachable from the session), so each is an ESTIMATE until a cart or "
         "a quote confirms it. Re-checks marked *run here* were run in a scratch copy of the tree with params / env overrides "
         "(`python -m rnd.run_all --quick`, `python -m rnd.thermal`); the committed defaults are untouched.", "",
         f"**Baseline: {f(base)} landed** (bom.json, committed; {f(lines_total)} of lines in the live tree + 15 % = {f(live)}, a few dollars of "
         f"harness drift since the last `python -m rnd.bom`). Limit {f(LIMIT)}: **{g(base - LIMIT)}**. The default config does not pass R2c / R2d "
         "(the 20 lb carries); with D20 the BOM is $7,123 (cost_down.md).", "",
         "## Bottom line", "",
         f"| Package | What is in it | Landed | Against $5,500 | With D20 (+{f(d20)}; R2d passes) |", "|---|---|---|---|---|",
         f"| 0. Today | committed BOM | {f(base)} | {g(base - LIMIT)} | {f(base + d20)} ({g(base + d20 - LIMIT)}) |",
         f"| **1. Sourcing only** | S1, S2 (same parts, cheaper listing) | **{f(T['p1'])}** | {g(T['p1'] - LIMIT)} | {f(T['p1'] + d20)} ({g(T['p1'] + d20 - LIMIT)}) |",
         f"| **2. + spec changes that pass every gate** | P1–P4 (two bench-reserve lines, the fastener lump, the roll bond) | **{f(T['p2'])}** | {g(T['p2'] - LIMIT)} | {f(T['p2'] + d20)} ({g(T['p2'] + d20 - LIMIT)}) |",
         f"| 2 + pending tracks | + T1 wrist camera, T2 PETG (each only if its re-check passes) | {f(T['p2t'])} | {g(T['p2t'] - LIMIT)} | {f(T['p2t'] + d20)} ({g(T['p2t'] + d20 - LIMIT)}) |",
         f"| **3. + owner scope questions, two arms** | + Q3a–c (D9 trims), Q4 (fault-only wrist parts), Q5 (dock later) | **{f(T['p3'])}** | {g(T['p3'] - LIMIT)} | {f(T['p3'] + d20)} ({g(T['p3'] + d20 - LIMIT)}) |",
         f"| **3b. + one arm for the first build** | + Q1 | **{f(T['p3b'])}** | {g(T['p3b'] - LIMIT)} | {f(T['p3b'] + d20 / 2)} ({g(T['p3b'] + d20 / 2 - LIMIT)}; one arm's share) |", "",
         f"- **Sourcing does not close the gap.** The BOM is already at or below street price on most big lines (the motors, camera, battery, BMS, carbon "
         f"tubes and harness were re-checked; PETG is cheaper only as another brand, T2). This pass found more lines priced *below* today's market than above it: {g(risk_lo)} to {g(risk_hi)} "
         f"of under-pricing on 8 lines, plus {g(risk_mot)} if the two backordered motor listings fail. That argues for keeping the 15 % contingency.",
         "- **No gate-neutral spec change is large.** The big lines each close a requirement that the gates still need (R2 whole workspace at "
         "1.50× and the R4 threshold at 1.5× leave no motor margin; the thermal re-check rejects cheaper caps; the hand has almost no mass left in the R2 gate).",
         f"- **Only scope closes it:** a one-arm first build ({g(-s['3b'])} landed) is the only single question that gets under $5,500. With two arms, "
         f"every idea here leaves {g(T['p3'] - LIMIT)}.",
         f"- **Bench reserve** (moved out of the expected total, bought only if a bench test fails): {f(reserve * C)} landed (P1, P2). "
         "If both are bought, add it back.", "",
         "## 1. Pareto: top 25 lines by landed cost", "",
         "| # | Line | Qty × unit | Landed | Cum. share | Need it serves |", "|---|---|---|---|---|---|"]
    for i, (c, n, q, u, _) in enumerate(top, 1):
        cum += q * u
        L.append(f"| {i} | {n[:90]}{'…' if len(n) > 90 else ''} | {q:g} × ${u:,.2f} | {f(q * u * C)} | {cum / lines_total:.0%} | {need(n)} |")
    L += ["", f"The top 25 lines are {cum / lines_total:.0%} of the lines; the remaining 90 lines average {f((lines_total - cum) / (len(rows) - 25) * C)} landed each. "
          "Contingency ($894) is the largest single item; it is not an idea here (see 'lower contingency' in the refusals table and section 3).", "",
          "## 2. Ideas (cheapest risk first)", "",
          "Status: **counted** = in its package total; **pending** = counted only in the '+ pending tracks' row, once its re-check passes; "
          "**rejected** = its re-check failed; **note** = not counted (D29 rule); **owner** = a scope question (section 4).", "",
          "| ID | Idea | Saving (lines / landed) | Basis (source, date) | Gates | Re-check | Result | Status |", "|---|---|---|---|---|---|---|---|"]
    for x in X:
        L.append(f"| {x['id']} | {x['t']} | {f(x['s'])} / {f(x['s'] * C)} | {x['basis']} | {x['gates']} | {x['recheck']} | {x['result']} | {x['status']} |")
    L += ["", "**Honoured refusals and earlier 'not adopted' rows (facts re-checked):**", "",
          "| Row | Earlier outcome | Facts now | This study |", "|---|---|---|---|",
          "| cost_down #1 belt roll | owner D29: \"I don't love more belts\" | unchanged | not proposed |",
          "| cost_down #3 4130 pitch sleeves | D29: 1.18 → 1.08× too thin for $118 | unchanged (yaw E355 is 1.07×, R3) | not proposed |",
          "| cost_down #5 stock heatsinks | thermal FAIL; $25.79 sourced vs $15 | unchanged; a flat cap is worse (R1) | not proposed |",
          "| cost_down #6 MT6701 | 0.9 → 1.1 mm, D9 claim not re-shown | re-run here: 1.1 mm, R2 ≤ 2 mm passes, nothing else moves; AS5048A boards cost $14–22, not $12 | owner question Q3a |",
          "| cost_down #8 roll race epoxy | skipped: file ownership | the seat is printed PETG (anaerobic 660 needs metal or a primer) | P4, counted |",
          "| cost_down #9 caster cable release | A10 real-state fail; one stuck plunger frees all four | unchanged | not proposed |",
          "| cost_down #4 batch metal | note until quoted | unchanged; pool now larger | S3, note |",
          "| 'one arm' (not recommended: fails R2c / R2d) | — | **changed:** the default BOM already fails R2c / R2d (0.72× / basket FAIL on GIM6010) | owner question Q1 |",
          "| lower contingency | not recommended (+40 % on single lines) | reinforced: 8 more under-priced lines found (section 3) | not proposed: the contingency is mostly real shipping + tax + the under-pricing above |",
          "| two clamp resistors, smaller BMS, DIY pack, cheaper contactor, one PETG bundle | not recommended (safety / plan) | unchanged | not proposed |", "",
          "## 3. Price-risk register (lines priced below today's market)", "",
          "| Line | Qty | BOM unit | Market found | Δ lines | Source |", "|---|---|---|---|---|---|"]
    for n, q, u, lo, hi, src in PRICE_RISK:
        L.append(f"| {n} | {q} | ${u:,.2f} | ${lo:,.2f}–{hi:,.2f} | {g(q * (lo - u))} to {g(q * (hi - u))} | {src} ({SEARCH}) |")
    L += ["", f"Net: {g(risk_lo)} to {g(risk_hi)} of lines on the first eight (≈ {g(risk_lo * C)} to {g(risk_hi * C)} landed), plus up to "
          f"{g(risk_mot * C)} landed if the motor backorders fail. The 15 % contingency ($894) covers it; the package totals above do not include it.", "",
          "Checked and already at the street price (no saving): " + "; ".join(f"**{n}**: {t}" for n, t in CHECKED_OK) + ".", "",
          "## 4. Owner questions", "",
          f"1. **R2c / R2d (the 20 lb carries): keep them?** The {f(base)} BOM does not pass them on the default GIM6010 motors (R2c 0.72×, R2d fails); "
          "D20 (GIM8108-8 at pitch + elbow, +$267) passes R2d, and R2c reaches 1.48× (just under 1.5). Keeping them makes the honest number "
          "$7,123 before any saving here; relaxing them to R2's 2.5 kg two-handed keeps the GIM6010 arm. This decides which baseline the $5,500 is measured against.",
          f"2. **One arm for the first build (Q1, {g(-s['3b'])} landed now)?** The bench (M1) arm becomes the robot's only arm; the second arm is "
          "bought after the bench shows the arm works. Two-handed tasks (R2 4/4, R2c, R2d) wait for arm 2. The program cost does not fall: "
          "it moves the second arm's spend behind the bench. Needs an A10 tip / R3 / twin re-check for an asymmetric robot (no switch today).",
          f"3. **D9 sensor trims (Q3a–c, {g(-sum(x['s'] for x in X if x['id'].startswith('Q3')) * C)} landed):** (a) MT6701 encoders (1.1 mm instead "
          "of 0.9 mm hand error; the ≤ 2 mm gate passes); (b) one tactile pad per gripper, as drawn; (c) no gripper ToF (the wrist camera aligns "
          "the grasp). D9 said sensors over savings; each can be answered separately.",
          f"4. **Fault-only wrist parts (Q4, {g(-[x for x in X if x['id'] == 'Q4'][0]['s'] * C)} landed):** the full-complement 6804s and the turned "
          "spindle close only the shoulder-roll stall-fault rows; normal use passes with the $1 caged bearings and the printed spindle. Accept "
          "replacing them after a stall fault?",
          f"5. **Dock later (Q5, {g(-[x for x in X if x['id'] == 'Q5'][0]['s'] * C)} landed)?** Charge by plugging in until the self-docking is wanted; "
          "the charger stays.",
          f"6. **Head RGB-D in the AI phase (Q6, {f([x for x in X if x['id'] == 'Q6'][0]['s'] * C)} landed out of this phase)?** Like the Jetson (D10). "
          "It is a phase split, not a saving, so it is not in any package total; the perception-gated safety rules default to 'not clear' without it.", "",
          "## 5. What would close the gap with two arms", "",
          f"With two arms and every idea above, the BOM is {f(T['p3'])} ({g(T['p3'] - LIMIT)}). The remaining options are owner trades already "
          "refused or not recommended (belt roll −$669, a lower contingency, the safety-chain cuts), or a new requirement trade: raise the limit, "
          "or a cheaper base drive (not costed: the R4 threshold motor margin is 1.5× at target). The lead's view: take packages 1 + 2 now, run "
          "the pending tracks (T1 with W27a, T2 with a coupon), and put questions 1 and 2 to the owner together, because they decide the baseline.", ""]
    out = dict(base=base, live=live, lines=lines_total, packages=T, savings_landed=s,
               ideas=[{k: v for k, v in x.items()} for x in X], price_risk=dict(lo=risk_lo, hi=risk_hi, motors=risk_mot), reserve_lines=reserve,
               pareto=[dict(item=n, qty=q, unit=u, landed=q * u * C, need=need(n)) for _, n, q, u, _ in top])
    return "\n".join(L) + "\n", out


def main():
    md, out = report()
    (DOCS / "cost_down_v2.md").write_text(md)
    (DOCS / "cost_study.json").write_text(json.dumps(out, indent=1, default=float))
    T = out["packages"]
    print(f"base ${out['base']:,.0f}; P1 ${T['p1']:,.0f}; P2 ${T['p2']:,.0f}; P2+tracks ${T['p2t']:,.0f}; P3 ${T['p3']:,.0f}; P3b (one arm) ${T['p3b']:,.0f}")


if __name__ == "__main__":
    main()
