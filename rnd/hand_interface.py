"""D36 swappable-hand interface and budget (W48a).  python -m rnd.hand_interface [--no-tip]

Owner D36 (2026-12-04): build the rack gripper now, keep the wrist able to take a later fingered hand without an arm
redesign: a 5–6 STS3215-class tendon hand, or a 12–16 small-servo LEAP-class hand, 0.4–0.8 kg. No hand is designed or
bought here. This module:
1. states the tool-change interface at the wrist-roll spindle's lower end face (the plane where the rack gripper already
   bolts on) and checks its joint (4 × M3 into the 6061 spindle) at the hand loads;
2. runs the arm load gates with a hand of 0.4 / 0.6 / 0.8 kg in place of the gripper (params.with_hand, the PIP_HAND
   switch; default "none" changes nothing): R2 (planar spec case, whole-workspace rated and peak), R2c hug, R2b hand
   deflection (the stiffness chain scaled to the new moments and levers), A10 tip (rnd/tip.py's 16 cases with the rules
   sw/safety.py enforces), wrist pitch (DM-J4310) and wrist roll (STS3215) torque and thermal; then the largest hand the
   current motors carry and the payload each hand mass leaves;
3. checks the cable room through the wrist roll (rnd/harness.py / rnd/parts/harness_cad.py) for power + one bus + a
   4-wire spare.
Writes docs/rnd/hand_interface.md and .json. Numbers without a source are ESTIMATEs (params.HAND_TOOL).
"""
from __future__ import annotations

import dataclasses
import json
import math
import sys
from pathlib import Path

from .params import BASELINE, G, HAND_TOOL, RACK_BELOW, act, with_hand

DOCS = Path(__file__).resolve().parent.parent / "docs" / "rnd"
MASSES = (0.4, 0.6, 0.8)
SF = 1.5                                  # the R2 rule: ≥ 1.5 × rated for a hold
STS = act("STS3215-C018")
J43 = act("DM-J4310-2EC_V1.1")
STS_HOLD_FRAC = 0.75                      # ESTIMATE: an STS3215 in its closed printed palm sleeve holds ≤ 75 % of rated torque
                                          # continuously (thermal.py's WORST derate; the servo has no published thermal data)
RACK_ROLL = dict(own=0.11, pay_off=0.030)  # rack1: own weight on the roll servo, jaw plane horizontal (gripper_rack.md §1), N·m;
                                          # payload at the fixed pad face x F = 30 mm (gripper_rack.R1, the twin's grasp site)
ROLL_ALPHA = 6.0                          # rad/s² (arm_sizing.ALPHA)
HAND_BOX = (0.09, 0.04)                   # m, a hand's width × depth about the roll axis for its inertia (ESTIMATE, LEAP-class palm)


COMPACT = 0.156 - HAND_TOOL["plane"]       # a compact hand that grasps where today's pads do (l_hand 0.156)


def design(kg, payload=1.0, grasp=None, wp4340=False):
    d = with_hand(BASELINE, kg, grasp)
    a = dataclasses.replace(d.arm, payload=payload)
    if wp4340:                            # what a wrist-pitch cartridge swap would give (an option for later, not proposed now)
        j = dict(a.joints)
        j["wrist_pitch"] = ("DM-J4340-2EC", 1.0)   # arm_sizing / twin book its actuators.yaml mass (+62 g at the wrist axis)
        a = dataclasses.replace(a, joints=j)
    return dataclasses.replace(d, arm=a)


# ------------------------------------------------------------------------------------------------------------ the gates
def r2(d):
    from . import spring
    from .arm_sizing import capacity, joint_loads
    loads = joint_loads(d, 0.45)
    planar = {j: capacity(d, j)[2] / loads[j]["static"] for j in ("shoulder_pitch", "shoulder_roll", "elbow", "wrist_pitch")}
    ws = spring.workspace_margins(d)
    jr = min(ws, key=lambda j: ws[j]["m_rated"])
    jp = min(ws, key=lambda j: ws[j]["m_peak"])
    return dict(planar=min(planar.values()), planar_j=min(planar, key=planar.get), ws_r=ws[jr]["m_rated"], ws_r_j=jr,
                ws_p=ws[jp]["m_peak"], ws_p_j=jp, ws=ws)


def r2c(d):
    from .arm_sizing import capacity
    from .payload_study import LB20, torques
    t = torques(d, 0.0, math.pi / 2, LB20 / 2, 0.25)
    m = {j: capacity(d, j)[2] / t[j] for j in ("shoulder_pitch", "elbow")}
    return dict(m=min(m.values()), j=min(m, key=m.get))


def wrist_pitch(d, ws):
    """DM-J4310: arm straight out with the payload (static / dynamic, arm_sizing) and the worst workspace hold (spring),
    plus the winding temperature of that hold held indefinitely in its sleeve (thermal.band, no cap)."""
    from . import thermal
    from .arm_sizing import capacity, joint_loads
    L = joint_loads(d)["wrist_pitch"]
    _, _, rated, peak, _ = capacity(d, "wrist_pitch")
    hold = ws["wrist_pitch"]["max"]
    b = thermal.band(d.arm.joints["wrist_pitch"][0], (hold / rated) ** 2, "sleeve", False)
    return dict(static=L["static"], dynamic=L["dynamic"], rated=rated, peak=peak, m_rated=rated / L["static"], m_peak=peak / L["dynamic"],
                hold=hold, T_nom=b["nom"], T_hot=b["hot"], t_lo=b["t_lo"], thermal_ok=b["nom"] <= thermal.T_LIMIT)


def wrist_roll(d):
    """STS3215 wrist roll, roll axis horizontal (hand flat, the worst case): own weight + payload off the axis; dynamic
    adds the hand's roll inertia at ROLL_ALPHA. Thermal: the hold against STS_HOLD_FRAC × rated."""
    a = d.arm
    P = a.payload
    if a.hand_mass > 0:
        e_c, e_p = HAND_TOOL["roll_com_off"], HAND_TOOL["roll_pay_off"]
        own = a.hand_mass * e_c * G
        w, t = HAND_BOX
        I = a.hand_mass * ((w * w + t * t) / 12 + e_c * e_c) + P * e_p * e_p
    else:
        e_p, own = RACK_ROLL["pay_off"], RACK_ROLL["own"]
        I = (RACK_BELOW["mech"] + RACK_BELOW["servo"] + RACK_BELOW["cam"]) * (0.19 ** 2 + 0.06 ** 2) / 12 + P * e_p * e_p   # rack1 ≈ 190 × 60 mm
    st = own + P * e_p * G
    dy = st + I * ROLL_ALPHA
    rated, stall = STS["rated"], STS["peak"]
    return dict(static=st, dynamic=dy, m_rated=rated / st, m_peak=stall / dy, x=st / rated, thermal_ok=st <= STS_HOLD_FRAC * rated, I=I)


def r2b(d):
    """rnd/stiffness.py's chain at this design: each FEA part's hand deflection scaled by (its load moment / the baseline's)
    × (its lever / the baseline's) (linear FEA), bearing play × the lever ratio, the carbon-tube term recomputed."""
    from . import stiffness
    from .arm_sizing import joint_loads, joint_loads_raw, point_masses
    S = json.loads((DOCS / "stiffness.json").read_text())
    d0, a0, a = BASELINE, BASELINE.arm, d.arm
    one = lambda dd: dataclasses.replace(dd, arm=dataclasses.replace(dd.arm, payload=1.0))
    d1, d01 = one(d), one(d0)
    mr, my = stiffness.static_moments(d1)
    mr0, my0 = stiffness.static_moments(d01)
    msh, msh0 = joint_loads_raw(point_masses(d1)[0]), joint_loads_raw(point_masses(d01)[0])
    mel, mel0 = joint_loads(d1)["elbow"]["static"], joint_loads(d01)["elbow"]["static"]
    R, R0 = a.l_upper + a.l_fore + a.l_hand, a0.l_upper + a0.l_fore + a0.l_hand
    F, F0 = a.l_fore + a.l_hand, a0.l_fore + a0.l_hand
    k = {"Upper bone": mel / mel0 * F / F0, "Shoulder pitch": msh / msh0 * R / R0, "Roll link": mr / mr0 * R / R0, "Clevis": my / my0 * R / R0}
    fea = sum(r["hand"] * next(v for kk, v in k.items() if r["part"].startswith(kk)) for r in S["rows"])
    brg = sum(h * (F / F0 if n.startswith("elbow") else R / R0) for n, _, h in S["bearings"])
    tube = stiffness.tube_term(d1)
    tot = fea + brg + tube
    return dict(total=tot, after=tot * (1 - stiffness.COMP), ok=tot <= 6 and tot * (1 - stiffness.COMP) <= 2, fea=fea, brg=brg, tube=tube)


def a10(d):
    """rnd/tip.py's 16 cases on the A10 v2 hardware with the rules sw/safety.py enforces (the scorecard gate), the hand in
    both arms (the twin's Body mirrors the left arm)."""
    from . import tip
    rules = tip.sw_rules()
    b = tip.design_after()
    d1 = dataclasses.replace(b, arm=d.arm)
    body = tip.Body(d1)
    P = tip.poses(d1, rules.box)
    cas = tip.casters(d1, "D18b")
    rows = tip.run_cases(d1, body, P, cas, tip.requested if (rules.person and rules.casters) else tip.today, rules)
    n = sum(r["reserve"] >= tip.NEED - 1e-9 for r in rows)
    return dict(n_ok=int(n), worst=min(r["reserve"] for r in rows), ok=n == 16)


def interface_joint(d):
    """The tool plane's 4 × M3 (PCD 14) into the 6061 spindle (Ø20 end face): bending at the plane from the hand and its
    payload (hand horizontal, × 2 for 1 g of acceleration, hand_study §2's SF), the bolt group tipping about the face edge."""
    a = d.arm
    if a.hand_mass > 0:
        M = G * (a.hand_mass * HAND_TOOL["com_below"] + a.payload * HAND_TOOL["grasp_below"])
    else:
        M = G * ((RACK_BELOW["mech"] + RACK_BELOW["servo"] + RACK_BELOW["cam"]) * 0.030 + a.payload * (a.l_hand - HAND_TOOL["plane"]))
    M *= 2.0
    r_edge, r_b = 0.010, 0.007 * math.sin(math.pi / 4)
    d1, d2 = r_edge + r_b, r_edge - r_b
    F1 = M * d1 / (2 * (d1 * d1 + d2 * d2))
    shear = STS["peak"] / (4 * 0.007)
    return dict(M=M, F_bolt=F1, shear=shear, preload=1.5e3, ok=F1 < 0.5 * 1.5e3)


def gates(kg, payload=1.0, tip_on=True, **kw):
    d = design(kg, payload, **kw)
    g = r2(d)
    out = dict(kg=kg, payload=payload, option=kw, l_hand=d.arm.l_hand, r2=g, r2c=r2c(d), wp=wrist_pitch(d, g["ws"]), wr=wrist_roll(d),
               r2b=r2b(d), joint=interface_joint(d))
    out["a10"] = a10(d) if tip_on else None
    out["r2"] = {k: v for k, v in g.items() if k != "ws"}
    return out


GATES = {  # the motor gates, each monotone in the hand mass
    "R2 planar": lambda d: r2(d)["planar"] >= SF,
    "R2 workspace rated": lambda d: r2(d)["ws_r"] >= SF,
    "R2 workspace peak": lambda d: r2(d)["ws_p"] >= SF,
    "R2c hug": lambda d: r2c(d)["m"] >= SF,
    "wrist pitch thermal": lambda d: wrist_pitch(d, r2(d)["ws"])["thermal_ok"],
    "wrist roll": lambda d: wrist_roll(d)["m_rated"] >= SF and wrist_roll(d)["thermal_ok"]}
SCEN = [("R2 target: 1.0 kg, grasp 90 mm below the plane", dict(payload=1.0)),
        ("R2 hard limit: 0.6 kg, grasp 90 mm", dict(payload=0.6)),
        ("1.0 kg, compact hand (grasp at today's 0.156 m)", dict(payload=1.0, grasp=COMPACT)),
        ("1.0 kg, grasp 90 mm, wrist pitch → DM-J4340 (option)", dict(payload=1.0, wp4340=True))]


def capacity_rows():
    """Largest hand per motor gate (0.05 … 1.2 kg) in each scenario, and the payload each hand mass leaves under every
    gate but R2c (the hug does not depend on the payload)."""
    lim = {name: {g: bisect(lambda kg, f=f, kw=kw: f(design(kg, **kw)), 0.05, 1.2) for g, f in GATES.items()} for name, kw in SCEN}
    pg = [f for k, f in GATES.items() if k != "R2c hug"]
    pay = {kg: bisect(lambda p, kg=kg: all(f(design(kg, p)) for f in pg), 0.0, 1.5) for kg in MASSES}
    return lim, pay


def bisect(f, lo, hi, n=12):
    """Largest x in [lo, hi] with f(x) true (f monotone: true below, false above); None if f(lo) is false."""
    if not f(lo):
        return None
    if f(hi):
        return hi
    for _ in range(n):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if f(mid) else (lo, mid)
    return lo


# --------------------------------------------------------------------------------------------------------- cable room
SEG_W = {"sts3": 3.6, "sh4": 4.0, "usb2": 2.2, "22e": 1.0, "26c": 0.9}   # mm across the ribbon (flat leads' width, singles' OD)
SEG_T = {"sts3": 1.2, "sh4": 0.8, "usb2": 2.2, "22e": 1.0, "26c": 0.9}
SEG_A = {"sts3": 3.6 * 1.2, "sh4": 4.0 * 0.8, "usb2": math.pi * 1.1 ** 2, "22e": math.pi * 0.5 ** 2, "26c": math.pi * 0.45 ** 2}
BORE_D = 8.0          # the dog's and the spindle's wire bore (hand.wrist_roll_parts)
LEN_M = 1.89          # the hand ribbon's cut length (harness.md L/R-RBH)
RIBBONS = {
    # name: (lanes: list of stacks, each a list of wire keys laid on each other), conductors, note
    "today (rack1): STS lead + Qwiic + USB": ([["sts3"], ["sh4"], ["usb2"]], 11, "harness_cad TRK-W as drawn"),
    "D36 hand-ready: 2 × 22 AWG power + TTL core, Qwiic, spare 4-core stacked on the Qwiic, USB":
        ([["22e", "22e"], ["26c"], ["sh4", "sh4"], ["usb2"]], 15, "the spare lies flat on the Qwiic (1.6 mm, under the USB's 2.2)"),
    "naive: today + a 4-core spare + a 22 AWG power pair side by side": ([["sts3"], ["sh4"], ["sh4"], ["22e"], ["22e"], ["usb2"]], 17, "every lead in its own lane"),
}


def ribbon_rows():
    from . import harness as H
    from .parts import harness_cad as HC
    from .parts.hand import WR_CASS
    need = 1.2 * 2 * BASELINE.arm.wrist_roll_range_deg
    ri, ro, h = WR_CASS["r_in"], WR_CASS["r_out"] - 0.5, WR_CASS["h"]
    rows = []
    for name, (lanes, nc, note) in RIBBONS.items():
        # a 22 AWG pair lies side by side in its lane (2 × OD wide, one OD thick); other stacks lie on each other
        w = sum((len(st) * SEG_W[st[0]] if st[0] == "22e" else max(SEG_W[k] for k in st)) for st in lanes)
        t = max((SEG_T[st[0]] if st[0] == "22e" else sum(SEG_T[k] for k in st)) for st in lanes)
        wires = {}
        for st in lanes:
            for k in st:
                wires[k] = wires.get(k, 0) + 1
        rt = HC._mk("X-TRK-W", wires, [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)], ribbon=True)     # harness_cad's route envelope + bend rules
        area = sum(SEG_A[k] * n for k, n in wires.items())
        cap = H.spiral_turns(350.0, ri, ro, (t + H.TAPE_T) / H.PACKING)[2]
        rows.append(dict(name=name, conductors=nc, width=w, t=t, fits_width=w <= h - 0.15, cad_r=rt.r, bend_flex=rt.bend_f,
                         fill=area / (math.pi * BORE_D ** 2 / 4), cap=cap, need=need, cap_ok=cap >= need, note=note))
    return rows


def power_rows():
    """The tool's 12 V rail through the hand ribbon: drop at the tool and the ribbon's rise in the cassettes (rnd/harness.py's
    edge-conduction model) at the currents of interest."""
    from . import harness as H
    G_rib = 2 * H.K_AIR * (2.2 + H.TAPE_T) / 1000 / H.GAP
    out = []
    for awg, lab in ((24, "today: the STS lead's 24 AWG pair"), (22, "hand-ready: 2 × 22 AWG ETFE")):
        r = H.OHM_PER_M[awg] * H.HOT
        for amps in (3.0, 5.0):
            q = 2 * r * amps ** 2
            out.append(dict(wire=lab, A=amps, drop=2 * LEN_M * r * amps, dT=q / G_rib, ok=q / G_rib <= H.T_MAX - H.T_AMB))
    return out


# ------------------------------------------------------------------------------------------------------------- report
INTERFACE = """## 1. The tool-change interface (D36)

**Where the hand separates: the wrist-roll spindle's lower end face** (hand frame z −100.4 mm, 100.4 mm below the wrist-pitch
axis; `gripper_rack._zb()`). Everything above it stays on the arm: the palm, the wrist-roll STS3215 in its sleeve, the clock-spring
cassette, the dog, the turned 6061 spindle on its two full-complement 6804s and the cap. Everything below is the tool: today the
rack gripper with its STS3215, ToF and tactile boards and the wrist camera (0.264 kg, `params.RACK_BELOW`), later a hand.
The rack gripper already bolts on here (D16, loop 43), so **no CAD change is needed** for a clean plane: it is flat, nothing
of the arm crosses it except the ribbon through the bore, and the gripper comes off as one piece.

| Item | Interface (today's part numbers; the hand copies the tool side) |
|---|---|
| Mounting face | spindle end face Ø20 (6061-T6), square to the roll axis |
| Fastening | **4 × M3 on PCD 14 at 45° / 135° / 225° / 315°**, tapped in the spindle, DIN 7984 M3 × 8 from below (Ø6.5 × 2.6 counterbores in the tool plate); no quick-release (a tool change is a service job, ≈ 5 min: a 2.5 mm key from below) |
| Axial retention (tool side, required) | the tool carries the **spacer boss Ø23 / Ø20.4 × 2.3 mm** on its top face. It clamps the lower 6804's inner race against the spindle shoulder, so the bolted tool closes the bearing stack. With no tool on, the spindle is held downward by its shoulder and can only lift 0.1–0.5 mm toward the servo: safe to leave bare, but a tool must not be run without the boss |
| Alignment | **radial: the boss bore Ø20.4 on the Ø20 spindle** (spigot, 0.2 mm a side; the 4 × Ø3.4 holes alone give ±0.2 mm); **clocking: the 4-hole square gives 4 positions, ±1.6° by hole clearance**. The roll servo is re-zeroed after a tool change (STS3215 offset write, `sw` calibration step); an asymmetric hand marks its 0° hole. The tool's top face sits on the boss, not on the cap (the boss turns inside the cap's Ø26 hole) |
| Envelope above the plane | the tool's boss and top face must stay clear of the static cap (Ø38, z −100.4 … −99.1 at r ≥ 13) and the cap's 3 lugs (r ≤ 25.5): R15's 2 mm over the roll |
| Wire pass | **Ø8 bore along the axis** (dog + spindle), chamfered 1.6 × 45° at the exit; the ribbon turns at R 12 into a groove in the tool's top face (as rack1's `HARNESS_R1` groove) |
| Electrical separation | **at the ribbon's end, inside the tool**: today the breakout bay's 3 sockets (STS 3-pin, 2 × Qwiic) and the camera's USB header. The ribbon is the arm's; its end lies in the tool's groove and is unplugged and lifted out when the tool comes off |
| Mass / COM budget | see §2: the motors carry the hand below; heavier needs a motor change or a lower payload |

**Connector and pin budget (through the wrist-roll cassette, past the wrist-roll servo's tap).** The 12 V rail is the elbow node's
12 V 6 A buck (D14), downstream of the contactor, so the e-stop removes tool power. It also feeds the wrist-roll servo, whose
worst case is its 2.7 A stall: **the tool may draw ≤ 3 A at 12 V (≈ 36 W) continuous** without changing the node (the STS3215
Molex 5264 plug is rated 3 A too). A LEAP-class hand at the LEAP default current limits (16 × ≈ 0.35 A at 5 V through its own
12 → 5 V buck) needs ≈ 2.6 A; a 6 × STS3215 tendon hand must cap its servos' torque so the hand stays under 3 A (≈ two fingers
loaded at once; full-hand stall is 16 A). More current is a node buck change (and the 22 AWG pair below), not an arm change.

| Pin | Today (rack gripper) | Hand | Wire (hand-ready ribbon) |
|---|---|---|---|
| 1 | +12 V servo (gripper STS3215) | +12 V tool power, ≤ 3 A (5 A wire) | 22 AWG ETFE (today: the STS lead's 24 AWG) |
| 2 | GND | GND (power and signal return) | 22 AWG ETFE |
| 3 | TTL half-duplex servo bus (Feetech, ids 1 = roll, 2 = gripper) | the same bus: an STS hand's servos are ids 3–8 on it; a LEAP hand's board takes it as its host link (or uses USB, pins 8–11) | 26 AWG |
| 4–7 | I²C (3V3, GND, SDA, SCL): ToF + tactile (Qwiic) | the hand's tactile / sensor I²C, or a hand board's SPI / UART | Qwiic flat 4-core |
| **S1–S4** | – (new, spare) | **4-wire spare**: e.g. RS-485 or CAN pair + 2 (a tactile array, a hand MCU's own bus), interlock / tool-ID | Qwiic flat 4-core, stacked on pins 4–7 |
| 8–11 | USB 2.0 (camera on the gripper) | USB 2.0: the hand's camera, or a LEAP hand's USB-serial board | slim shielded USB (Ø2.2) |

At the tool the ends are today's plugs (Molex 5264 3-pin, JST-SH 4-pin, the USB 1.25 mm header) plus one more JST-SH 4-pin for the
spare: unplug four, undo four screws.
"""


def report(res, pay, best, ribs, pw, base_tip):
    L = ["# Swappable hand: tool interface and budget (D36; generated by `python -m rnd.hand_interface`)", "",
         "Owner D36 (2026-12-04): *\"leave the option to build the swappable hands open in the current design\"*. The rack gripper is built now; "
         "a later 5–6 STS3215-class tendon hand or a 12–16 small-servo LEAP-class hand (0.4–0.8 kg) must fit the wrist without an arm redesign. "
         "No hand is designed or bought. The switch is `PIP_HAND=none|h04|h06|h08` (rnd/params.py, default none: the twin and every mass are "
         "unchanged) and `params.with_hand(d, kg)`. Numbers without a source are ESTIMATEs.", ""]
    r0, rows = res[0], res[1:]
    lim = best[1.0]
    L += ["## Summary", "",
          f"- **Interface:** the wrist-roll spindle's lower end face, 100.4 mm below the wrist-pitch axis: 4 × M3 on PCD 14 into the 6061 "
          "spindle, a Ø20.4 spigot boss on the tool that also clamps the lower roll bearing, 4-way clocking + a software re-zero, the Ø8 "
          "axial wire bore. The rack gripper already detaches there, so **no CAD change**.",
          "- **Pins:** 12 V ≤ 3 A (36 W) + GND, the TTL servo bus, the I²C 4-core, **a new 4-wire spare**, USB 2.0: 15 conductors.",
          f"- **Mass:** with the 1.0 kg R2 payload the current motors carry a hand of **≤ {lim:.2f} kg** (today's gripper side weighs "
          f"0.26 kg); **none of 0.4 / 0.6 / 0.8 kg passes R2 at 1.0 kg**: the binding gates are the wrist pitch (DM-J4310) "
          "whole-workspace margin and the upper-arm yaw. At the R2 hard limit (0.6 kg payload) the largest hand is "
          f"**{best[0.6]:.2f} kg**." if lim is not None and best[0.6] is not None else "- **Mass:** see §2.",
          "- **Payload left (all motor gates ≥ 1.5×):** " + ", ".join(f"{kg:.1f} kg hand → {pay[kg]:.2f} kg" if pay[kg] is not None else f"{kg:.1f} kg hand → none"
                                                                      for kg in MASSES) + ".",
          "- **Cable room:** the hand-ready ribbon (15 conductors) keeps today's 9.8 mm width and 2.2 mm thickness, so the 10 mm roll "
          "cassette, the Ø8 bore and harness_cad's envelope are unchanged; a naive side-by-side ribbon (16.8 mm) does not fit.", ""]
    L += [INTERFACE, ""]
    j = [r["joint"] for r in res]
    L += [f"**The interface joint** (hand horizontal, × 2 for 1 g, tipping about the Ø20 face's edge): moment at the plane "
          f"{', '.join(f'{r['kg']:.1f} kg {r['joint']['M']:.2f} N·m' for r in rows)} (rack today {r0['joint']['M']:.2f}); the worst bolt sees "
          f"{max(x['F_bolt'] for x in j):.0f} N against ≈ 1.5 kN M3 preload (ESTIMATE, 8.8 into 6061, ≥ 5 mm engagement), torque shear "
          f"{r0['joint']['shear']:.0f} N per bolt at the roll servo's stall: the joint is not the limit.", ""]
    # margin table
    yn = lambda ok: "✅" if ok else "❌"
    L += ["## 2. Load gates with a hand in place of the gripper (payload 1.0 kg at the hand's grasp point)", "",
          f"Hand model (params.HAND_TOOL, ESTIMATE): COM {HAND_TOOL['com_below'] * 1000:.0f} mm and grasp point {HAND_TOOL['grasp_below'] * 1000:.0f} mm below "
          f"the plane (l_hand {res[1]['l_hand']:.3f} m vs 0.156), COM {HAND_TOOL['roll_com_off'] * 1000:.0f} mm and the object "
          f"{HAND_TOOL['roll_pay_off'] * 1000:.0f} mm off the roll axis. The gripper's 0.264 kg (roll-up, STS3215, camera) leaves; "
          "the hand's mass is all-in.", "",
          "| Gate (rule) | Today: rack1 | " + " | ".join(f"hand {r['kg']:.1f} kg" for r in rows) + " |", "|---|---|" + "---|" * len(rows)]

    def row(label, f):
        L.append(f"| {label} | " + " | ".join(f(r) for r in res) + " |")
    row("R2 planar spec case, 0.45 m (≥ 1.5× rated)", lambda r: f"{r['r2']['planar']:.2f}× {yn(r['r2']['planar'] >= SF)}")
    row("R2 whole workspace, rated / p95 (≥ 1.5×)", lambda r: f"{r['r2']['ws_r']:.2f}× ({r['r2']['ws_r_j'].replace('_', ' ')}) {yn(r['r2']['ws_r'] >= SF)}")
    row("R2 whole workspace, peak / worst (≥ 1.5×)", lambda r: f"{r['r2']['ws_p']:.2f}× {yn(r['r2']['ws_p'] >= SF)}")
    row("R2c hug, 0.25 m (≥ 1.5× rated)", lambda r: f"{r['r2c']['m']:.2f}× {yn(r['r2c']['m'] >= SF)}")
    row("R2b hand deflection, raw / after gravity model (≤ 6 / ≤ 2 mm; scaled)", lambda r: f"{r['r2b']['total']:.1f} / {r['r2b']['after']:.1f} mm {yn(r['r2b']['ok'])}")
    row(f"A10 tip, 16 cases ≥ 30 mm, today's rules (tip.json: {base_tip})",
        lambda r: (f"{r['a10']['n_ok']}/16, worst {r['a10']['worst'] * 1000:.0f} mm {yn(r['a10']['ok'])}" if r["a10"] else "not run"))
    row("Wrist pitch DM-J4310, straight out: static / rated 3 N·m (≥ 1.5×)", lambda r: f"{r['wp']['static']:.2f} N·m, {r['wp']['m_rated']:.2f}× {yn(r['wp']['m_rated'] >= SF)}")
    row("Wrist pitch, dynamic / peak 7 N·m (≥ 1.5×)", lambda r: f"{r['wp']['m_peak']:.2f}× {yn(r['wp']['m_peak'] >= SF)}")
    row("Wrist pitch thermal: worst workspace hold, held (≤ 100 °C nominal; hot corner)",
        lambda r: f"{r['wp']['hold']:.2f} N·m → {r['wp']['T_nom']:.0f} °C ({r['wp']['T_hot']:.0f}) {yn(r['wp']['thermal_ok'])}")
    row("Wrist roll STS3215, hand flat: static / rated 0.98 N·m (≥ 1.5×)", lambda r: f"{r['wr']['static']:.2f} N·m, {r['wr']['m_rated']:.2f}× {yn(r['wr']['m_rated'] >= SF)}")
    row("Wrist roll, dynamic / stall 2.94 N·m (≥ 1.5×)", lambda r: f"{r['wr']['m_peak']:.2f}× {yn(r['wr']['m_peak'] >= SF)}")
    row(f"Wrist roll thermal: hold ≤ {STS_HOLD_FRAC:.0%} of rated (ESTIMATE)", lambda r: f"{r['wr']['x']:.0%} {yn(r['wr']['thermal_ok'])}")
    L += ["",
          "How each row is computed: R2 / R2c / wrist pitch from `arm_sizing.point_masses` (the hand at its COM) and the twin's "
          "whole-workspace sample (`spring.workspace_margins`, 6000 poses); R2b = `stiffness.json`'s four FEA parts scaled by their load "
          "moment and lever (linear FEA, no re-mesh), bearing play by the lever, the carbon tubes recomputed (`stiffness.tube_term`); A10 = "
          "`tip.run_cases` on the A10 v2 base with the hand in both arms; wrist-pitch thermal = `thermal.band` (sleeve, no cap) for the "
          "worst workspace hold; wrist roll = own weight and the object off the axis with the roll axis horizontal, + the hand's roll "
          f"inertia at {ROLL_ALPHA:.0f} rad/s².", ""]
    L += ["### What the current arm carries without motor changes", "",
          "Bisection over the motor gates (R2 planar and whole-workspace rated + peak, R2c, wrist-pitch thermal, wrist-roll torque and "
          "thermal; all ≥ 1.5× or in limit):", "",
          "| | Largest hand | Payload left at 0.4 / 0.6 / 0.8 kg |", "|---|---|---|",
          f"| R2 target, 1.0 kg at the hand | {best[1.0]:.2f} kg | " + " / ".join(f"{pay[k]:.2f} kg" if pay[k] is not None else "none" for k in MASSES) + " |"
          if best[1.0] is not None else "| R2 target, 1.0 kg | none | – |",
          f"| R2 hard limit, 0.6 kg at reach | {best[0.6]:.2f} kg | |" if best[0.6] is not None else "| R2 hard limit, 0.6 kg | none | |", "",
          "**Reading.** The DM-J4310 wrist pitch binds first: a hand's mass and its longer grasp lever (0.190 vs 0.156 m) both act on "
          "it, and in the whole-workspace sample it already sits at 1.64× today. The shoulder joints and the hug have room. So the arm "
          "takes a fingered hand by trading payload (the table), or by changing the wrist-pitch motor when the hand is chosen "
          "(a bolt-on cartridge swap in the same can: a DM-J4340-class motor, priced then, not now). Neither needs the arm redesigned. "
          "A lighter hand helps more than anything else: a 5–6 servo tendon hand with its servos in the forearm is not allowed by D36's "
          "no-redesign rule, so the servos ride in the hand.", ""]
    # cable room
    L += ["## 3. Cable room through the wrist roll (rnd/harness.py, rnd/parts/harness_cad.py)", "",
          f"Cassette r {12:.0f} … 24.5 × 10 mm under the roll servo (hand.WR_CASS), S 0.35 m, need {ribs[0]['need']:.0f}° (±120° × 1.2); "
          f"the Ø{BORE_D:.0f} bore through the dog and the spindle. harness_cad's route envelope (`_mk`, ribbon = its thickness + 0.5 mm a side) "
          "and bend rules for each ribbon:", "",
          "| Ribbon | Conductors | Width / cassette 10 mm | Thickness | harness_cad envelope r / flex bend r | Ø8 bore fill | Spiral capacity (packed) | |",
          "|---|---|---|---|---|---|---|---|"]
    for r in ribs:
        L.append(f"| {r['name']} | {r['conductors']} | {r['width']:.1f} mm {yn(r['fits_width'])} | {r['t']:.1f} mm | {r['cad_r']:.2f} / {r['bend_flex']:.0f} mm | "
                 f"{r['fill']:.0%} | {r['cap']:.0f}° / {r['need']:.0f}° {yn(r['cap_ok'])} | {r['note']} |")
    L += ["", "| 12 V tool rail (1.89 m ribbon, 60 °C conductors) | Current | Drop at the tool | Ribbon rise in a cassette (≤ 20 K) |", "|---|---|---|---|"]
    L += [f"| {p['wire']} | {p['A']:.0f} A | {p['drop']:.2f} V | {p['dT']:.1f} K {yn(p['ok'])} |" for p in pw]
    L += ["",
          "**Reading.** A 16-servo daisy chain needs only power + one bus, which the tool rail and the TTL line already are; the extra "
          "lines are the 4-wire spare and, above 3 A, a heavier pair. Laid in their own lanes they make the ribbon 16.8 mm wide: it does "
          "not fit the 10 mm cassette (growing it is +6 mm of palm height and l_hand, an arm change). Laid as the hand-ready ribbon "
          "(the stock 24 AWG STS lead replaced by a 22 AWG pair + a 26 AWG TTL core, the spare Qwiic flat on the Qwiic) it is 15 "
          "conductors in today's 9.8 × 2.2 mm section: same width, same thickness (the USB sets both the spiral capacity and "
          "harness_cad's envelope, so the route checks and the CAD sweep are unchanged), Ø8 bore fill 22 → 32 %. Its 22 AWG pair runs "
          "a 5 A rail at 13 K rise. **Recommendation: build the Step-2 hand ribbon hand-ready** (same wire classes, ≈ $0.5 more wire, "
          "one more JST-SH socket in the bay); harness_cad's TRK-W wire set stays as drawn until then (its envelope does not change).", "",
          "Open items carried, not D36's: the roll cassette's 10 mm is 0.2 mm over today's 9.8 mm ribbon (harness.py's rule elsewhere is "
          "≥ 1 mm), and the USB's 10 × OD flexing radius (22 mm) is larger than the cassette's r_in 12: both are W25b's camera-lead "
          "choice and are measured on coupon C11 whichever tool is fitted.", ""]
    L += ["## 4. What changed in the design", "",
          "- rnd/params.py: `PIP_HAND` (default none), `HAND_TOOL`, `RACK_BELOW`, `with_hand()`, Arm `hand_mass` / `hand_com` (0 by default).",
          "- rnd/arm_sizing.py and rnd/twin.py: book the hand at its COM when `hand_mass` > 0 (default: the twin XML and the point masses "
          "are bit-identical to before).",
          "- No CAD change, no BOM change. The interface is the existing spindle face; the hand-ready ribbon is a Step-2 harness build note.", ""]
    return "\n".join(L)


def main(argv):
    """--no-tip: skip A10 (MuJoCo IK poses, the slow part); --report: rewrite the .md from the .json only."""
    J = DOCS / "hand_interface.json"
    if "--report" in argv:
        a = json.loads(J.read_text())
        res, lim, pay, ribs, pw = a["gates"], a["largest_hand"], {float(k): v for k, v in a["payload_left"].items()}, a["ribbons"], a["power"]
    else:
        tip_on = "--no-tip" not in argv
        res = [gates(0.0, tip_on=tip_on)] + [gates(kg, tip_on=tip_on) for kg in MASSES]
        res += [gates(0.8, tip_on=False, wp4340=True)]          # the option row: wrist pitch → DM-J4340
        lim, pay = capacity_rows()
        ribs, pw = ribbon_rows(), power_rows()
        J.write_text(json.dumps(dict(gates=res, largest_hand=lim, payload_left={str(k): v for k, v in pay.items()}, ribbons=ribs, power=pw),
                                indent=1, default=float))
    t = json.loads((DOCS / "tip.json").read_text())
    base_tip = f"{t['n_ok_sw_today']}/16, worst {t['worst_sw_today'] * 1000:.0f} mm"
    (DOCS / "hand_interface.md").write_text(report(res, lim, pay, ribs, pw, base_tip))
    for r in res:
        print(f"{r['kg']:.1f} kg: R2 {r['r2']['planar']:.2f}/{r['r2']['ws_r']:.2f}/{r['r2']['ws_p']:.2f} R2c {r['r2c']['m']:.2f} "
              f"R2b {r['r2b']['total']:.1f}/{r['r2b']['after']:.1f} A10 {r['a10'] and (r['a10']['n_ok'], round(r['a10']['worst'] * 1000))} "
              f"WP {r['wp']['m_rated']:.2f}/{r['wp']['T_nom']:.0f}C WR {r['wr']['m_rated']:.2f}")
    print("payload left", pay)
    for k, v in lim.items():
        print(k, {g: (None if x is None else round(x, 3)) for g, x in v.items()})
    for r in ribs:
        print(r["name"][:30], round(r["width"], 1), r["t"], round(r["fill"], 2), round(r["cap"]), r["cap_ok"], r["fits_width"])
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
