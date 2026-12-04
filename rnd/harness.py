"""Cable routing and harness kit (queue item 1, loop 32).  python -m rnd.harness

The question: can the arm bundle cross every joint over its full range without a slip ring? Two methods are checked per
joint (all cable data ESTIMATE until the datasheets are in hand):

1. **Torsion through the hollow shaft.** The bundle runs along the axis and twists. A torsion-rated robot cable allows
   about ±360°/m (TORSION_DEG_PER_M), so the free axial length L must be ≥ (range / 2) / 360 m.
2. **Clock-spring spiral** (as in a car's steering-wheel clock spring). The bundle lies in a flat spiral in an annular
   cavity r_in … r_out around the axis. Rotation winds or unwinds it, so the cable bends but never twists. The capacity
   for a spiral of length S was taken as Δθ = S·(1/r_in − 1/r_out) rad; loop 47 replaces it with a packing model that
   counts the ribbon thickness (below). It needs
   r_in ≥ the bend radius of the stiffest cable (10 × OD for continuous flex) and a cavity of the bundle's height.

The joint ranges come from the twin (rnd/twin.py JR). The free lengths and the cavity sizes are read off the CAD
(module dimensions; ESTIMATE ± 10 mm).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

DOCS = Path(__file__).resolve().parent.parent / "docs" / "rnd"
TORSION_DEG_PER_M = 360.0          # torsion-rated robot cable class (ESTIMATE: check the datasheet)
BEND_K = 10.0                      # continuous-flex bend radius = 10 × OD (ESTIMATE)

# cable catalogue: (count, OD mm). D14 (loop 40): past the shoulder the arm bundle is 24 V + CAN + USB only; the elbow
# sensor node makes 12 V (buck) and drives the TTL servo bus locally, so 12 V/TTL no longer cross pitch, roll and yaw.
# Neon review #2 finding 10: the 24 V pair was 2 × 20 AWG silicone (OD 1.8); now 2 × 16 AWG high-flex with a thin
# fluoropolymer (ETFE/FEP) wall, OD ≤ 1.9 mm (ESTIMATE: M22759/16-16 class is ≈ 1.7 mm with 19 strands; the high-flex
# stranding adds ≈ 0.2 mm). ≤ 2.2 mm keeps the ribbon thickness (the USB sets it) and so every capacity below; width 10.0
# ≤ the 10.3 mm the 11.3 mm cassettes allow. Fluoropolymer also slides (μ ≈ 0.1 against the PTFE-taped cassette faces)
# where silicone sticks and slips.
CABLES = {"24 V power pair (2 × 16 AWG high-flex ETFE/FEP, OD 1.9 ESTIMATE; was 20 AWG silicone)": (2, 1.9), "2 CAN twisted pairs (26 AWG; A14: two channels per arm)": (4, 1.0),
          "USB 2.0 slim 4-core high-flex, shielded 90 Ω pair (OD 2.2; D12)": (1, 2.2)}
ELBOW_ON = {"12 V + GND + TTL (servos, 24 AWG)": (3, 1.2)}      # from the elbow node onward
STOCK_USB_OD = 3.8                  # the camera's stock USB cable (what loop 32 first checked)
# Loop 47 (Astra #2b finding 15): an annulus is not a clock spring. The ribbon has a radial thickness t (its thickest cable
# + the carrier tape), so wound tight on r_in it makes n_in turns and lying loose on r_out only n_out turns:
#   S = 2π·n_in·(r_in + n_in·t/2)   and   S = 2π·n_out·(r_out − n_out·t/2);   capacity Δθ = 360°·(n_in − n_out).
# The zero-thickness formula S(1/r_in − 1/r_out) lets all the cable sit on either radius and overstates the capacity.
TAPE_T = 0.1                        # PET/Kapton carrier tape (mm, ESTIMATE)
PACKING = 0.85                      # a real ribbon does not lie perfectly close-wound: t_eff = t / PACKING (ESTIMATE; measure on C11)


def spiral_turns(S_mm, ri, ro, t):
    """(n_in, n_out, capacity deg) for a ribbon of length S and radial thickness t (mm) in the annulus ri..ro."""
    n_in = (-ri + math.sqrt(ri * ri + t * S_mm / math.pi)) / t
    disc = ro * ro - t * S_mm / math.pi
    if disc < 0:
        return n_in, float("nan"), 0.0                      # does not fit even loose
    n_out = (ro - math.sqrt(disc)) / t
    return n_in, n_out, max(360.0 * (n_in - n_out), 0.0)


def best_length(ri, ro, t):
    """Ribbon length (mm) with the largest capacity for this annulus (≈ 50 % fill, the clock-spring optimum)."""
    return max((spiral_turns(S, ri, ro, t)[2], S) for S in range(50, 4000, 10))[::-1]


def ro_needed(ri, t, need_deg, ro0):
    """Smallest outer radius (0.5 mm steps) whose best ribbon length reaches need_deg."""
    ro = ro0
    while best_length(ri, ro, t)[1] < need_deg and ro < ro0 + 40:
        ro += 0.5
    return ro


def _roll_yaw():
    from .parts import roll
    return roll.ROLL_SPR, roll.YAW_SPR, roll.CAV_H


_RS, _YS, CAV_H = _roll_yaw()


def _pitch_wrist():
    from .params import BASELINE
    from .parts import shoulder
    from .parts.hand import WP_CASS, WR_CASS
    return shoulder.PITCH_SPR, round(2 * BASELINE.arm.wrist_roll_range_deg), WP_CASS, WR_CASS


_PS, WR_RANGE, _WP, _WR = _pitch_wrist()
# W49a: the hand ribbon (harness_cad TRK-W: forearm → wrist-pitch clock spring → wrist-roll clock spring → gripper) as it is
# laid up. A lane is a list of layers stacked radially; a layer is leads lying side by side. Lead: (width, thickness) mm. The
# flex bend rule (10 × OD) uses each lead's own thickness: stacked flat leads slide on each other and bend one by one; a FFC
# bends as ≥ 0.4 mm (bend_min). The spiral's radial thickness is the thickest lane.
LEAD = {"sts3": (3.6, 1.2), "sh4": (4.0, 0.8), "usb2": (2.2, 2.2), "22e": (1.0, 1.0), "26c": (0.9, 0.9), "usb2f": (3.5, 0.3)}
# W25b … W48a (round slim Ø2.2 USB: t 2.3, flex bend r 22 > the roll cassette's r_in 12): roll 0° (223° ignoring the bend rule),
# pitch 116° (best S 193°): both fail. Kept for the before/after columns.
R1_W25B = [[["sts3"]], [["sh4"]], [["usb2"]]]
HR_W48A = [[["22e", "22e"]], [["26c"]], [["sh4"], ["sh4"]], [["usb2"]]]
# W49a fix: from the forearm end of the hand ribbon to the tool the camera's USB is a 6-way 0.5 mm-pitch shielded FFC
# (G, D−, D+, G, G, G; 3.5 × 0.3 mm) laid on a flat lead, and VBUS a 26 AWG core (the FFC's thin ways would drop ≈ 0.6 V).
_R1 = [[["sts3"]], [["sh4"], ["usb2f"]], [["26c"]]]                               # 8.5 × 1.2 mm: the FFC lies on the Qwiic lead
_HR_ROLL = [[["22e", "22e", "26c", "26c"], ["usb2f"]], [["sh4"], ["sh4"]]]         # 7.8 × 1.6: FFC over the round cores, spare on the Qwiic
_HR_PITCH = [[["22e", "22e"]], [["26c"]], [["26c"]], [["sh4"]], [["sh4"]], [["usb2f"]]]   # 15.3 × 1.0: side by side in the 24 mm cassette
HAND_RIBBONS = {   # key: (name, conductors, {cassette: lanes})
    "rack1": ("today (rack1, W49a): STS lead + Qwiic with the USB FFC on it + VBUS core", 11, {"wrist pitch": _R1, "wrist roll": _R1}),
    "hand": ("D36 hand-ready (W49a): 22 AWG pair + TTL + VBUS cores under the USB FFC, Qwiic + spare stacked (side by side in the pitch cassette)",
             15, {"wrist pitch": _HR_PITCH, "wrist roll": _HR_ROLL}),
}
ROW_RIBBON = "rack1"          # the JOINTS rows check the ribbon that is built today; hand_interface checks the hand-ready one
WRIST_H = {"wrist pitch": _WP["y1"] - _WP["y0"], "wrist roll": _WR["h"]}         # cassette height = the ribbon width it takes


def layup(lanes):
    """(width, radial thickness, thickest single lead) of a ribbon laid up as lanes of stacked layers (mm)."""
    w = sum(max(sum(LEAD[k][0] for k in layer) for layer in lane) for lane in lanes)
    t = max(sum(max(LEAD[k][1] for k in layer) for layer in lane) for lane in lanes)
    od = max(max(LEAD[k][1], 0.4) if k.endswith("f") else LEAD[k][1] for lane in lanes for layer in lane for k in layer)
    return w, t, od


def ribbon_capacity(lanes, joint, S_m=None):
    """Packed clock-spring capacity of a hand ribbon (a HAND_RIBBONS key or lanes) in a wrist cassette:
    dict(w, t, od, ri_eff, cap, best_S, best_cap, need, ok)."""
    row = next(j for j in JOINTS if j[0] == joint)
    rng, (ri, ro), S = row[1], row[3], S_m or row[4]
    w, t, od = layup(HAND_RIBBONS[lanes][2][joint] if isinstance(lanes, str) else lanes)
    ri_eff = max(ri, BEND_K * od)
    te = (t + TAPE_T) / PACKING
    cap = spiral_turns(S * 1000, ri_eff, ro, te)[2] if ro > ri_eff else 0.0
    Sb, capb = best_length(ri_eff, ro, te) if ro > ri_eff + 1 else (0, 0.0)
    need = rng * 1.2
    return dict(w=w, t=t, od=od, ri_eff=ri_eff, cap=cap, best_S=Sb, best_cap=capb, need=need,
                fits_w=w <= WRIST_H[joint] - 0.15, ok=cap >= need and w <= WRIST_H[joint] - 0.15)
# per joint crossed by the arm bundle: range (deg, from twin JR), free axial length (m) for torsion, spiral cavity
# (r_in, r_out, mm), spiral length S (m), and where. Roll and yaw cavities are real CAD (rnd/parts/roll.py, loop 40).
JOINTS = [
    # pitch: bundle from the torso e-tray through the pitch shaft bore (Ø30) to the detach plug on the ferrule
    ("shoulder pitch", 260, 0.20, _PS, 0.80, "CAD (2026-11-27): clock spring outboard of the outer bracket wall, around the pitch hub (r 25) inside a static ring on the wall; inner end into the hub bore through a side window (the balancer crank closes the tube's inboard end)"),
    ("shoulder roll", 115, 0.10, _RS, 0.25, "CAD: clock-spring cassette on the +X end of the roll shaft, outboard of the clevis arm (roll_spring_hub / static ring on a bar to the roll-link boss)"),
    ("upper-arm yaw", 300, 0.0, _YS, 0.75, "CAD: clock-spring cassette between the 40T yaw pulley's hub and the bottom yaw plate (yaw ±150°, hard stops ±155°)"),
    ("elbow", 150, 0.13, (22, 50), 0.60, "elbow housing, +Y side, between cassette plate B (y 26) and the +Y wall (y 53)"),
    # W49a: the wrist rows are the CAD cassettes (hand.WP_CASS, hand.WR_CASS) and the real hand ribbon (HAND_RIBBONS), not the
    # loop-32 proposals (r 16 … 30 / 14 … 24) with the pre-W25b CSI bundle; wrist pitch range = twin JR wpitch ±110°
    ("wrist pitch", 220, 0.06, (_WP["r_in"], _WP["r_out"]), 1.10, "CAD: hand.WP_CASS r 31 … 46 × 24 round the DM-J4310 can's output end (W24c)"),
    ("wrist roll", WR_RANGE, 0.03, (_WR["r_in"], _WR["r_out"] - 0.5), 0.35, "CAD: hand.WR_CASS r 12 … 24.5 × 10 under the STS3215 roll servo, 0.5 mm off the wall (range ±120° since 2026-11-27: params.wrist_roll_range_deg)"),
]


def bundle(name):
    """Cables crossing a joint. Past the wrist the hand ribbon (HAND_RIBBONS[ROW_RIBBON]): 12 V/TTL (servos), I²C, the camera's USB."""
    if name.startswith("wrist"):        # W49a: was D12's CSI FFC set (pre-W25b); (count, thickness) per lead, for the area / stock-USB columns
        leads = [x for ln in HAND_RIBBONS[ROW_RIBBON][2][name] for ly in ln for x in ly]
        return {k: (leads.count(k), LEAD[k][1]) for k in dict.fromkeys(leads)}
    b = dict(CABLES)
    if name == "elbow":
        b.update(ELBOW_ON)
    return b


def analyse():
    rows = []
    for name, rng, L, (ri, ro), S, where in JOINTS:
        b = bundle(name)
        lay = layup(HAND_RIBBONS[ROW_RIBBON][2][name]) if name.startswith("wrist") else None
        od_max = lay[2] if lay else max(od for _, od in b.values())
        r_bend = BEND_K * od_max
        torsion_ok = L > 0 and (rng / 2) <= TORSION_DEG_PER_M * L
        ri_eff = max(ri, r_bend)
        cap_thin = math.degrees(S * (1 / (ri_eff / 1000) - 1 / (ro / 1000))) if ro > ri_eff else 0.0
        t = (lay[1] if lay else od_max) + TAPE_T
        n_in, n_out, cap_ideal = spiral_turns(S * 1000, ri_eff, ro, t)
        cap = spiral_turns(S * 1000, ri_eff, ro, t / PACKING)[2] if ro > ri_eff else 0.0
        width = sum(n * od for n, od in b.values()) if not lay else lay[0]
        build = S * 1000 * (t - TAPE_T) / (2 * math.pi * ri_eff)          # radial build when wound tight on r_in (mm)
        fits = build <= (ro - ri_eff) * 0.6 and (width is None or name not in ("shoulder roll", "upper-arm yaw") or width <= CAV_H - 1.0) \
            and (not lay or lay[0] <= WRIST_H[name] - 0.15)
        spiral_ok = cap >= rng * 1.2 and fits
        od_nousb = max(max(od for _, od in b.values()), STOCK_USB_OD)
        ri2 = max(ri, BEND_K * od_nousb)
        cap2 = spiral_turns(S * 1000, ri2, ro, (od_nousb + TAPE_T) / PACKING)[2] if ro > ri2 else 0.0
        rows.append(dict(t=t, n_in=n_in, n_out=n_out, cap_ideal=cap_ideal, cap_thin=cap_thin,
                         joint=name, range=rng, L=L, torsion_ok=torsion_ok, need_L=rng / 2 / TORSION_DEG_PER_M,
                         r_bend=r_bend, cavity=(ri, ro), S=S, spiral_cap=cap, spiral_ok=spiral_ok, build=build, width=width,
                         cap_nousb=cap2, ok_nousb=cap2 >= rng * 1.2, where=where,
                         area=sum(n * math.pi * od ** 2 / 4 for n, od in b.values())))
    return rows


def loop47(rows):
    """Clock-spring capacity with ribbon thickness (Astra #2b finding 15) for the two cassettes, and the fix as numbers."""
    L = ["**Loop 47: clock-spring capacity with the ribbon thickness (Astra #2b finding 15).** "
         f"The ribbon is as thick as its thickest cable plus the tape (Ø2.2 USB + {TAPE_T} mm = 2.3 mm); a real ribbon packs at ≈ {PACKING:.0%} (ESTIMATE), "
         "so the table's capacity uses t / 0.85. Astra's ideal close-wound check (400 mm, 2.2 mm, 22.5–40 mm) gives "
         f"{spiral_turns(400, 22.5, 40, 2.2)[2]:.0f}° for yaw; with the 2.3 mm ribbon {spiral_turns(400, 22.5, 40, 2.3)[2]:.0f}°, packed "
         f"{spiral_turns(400, 22.5, 40, 2.3 / PACKING)[2]:.0f}°: **yaw is short of the 360° it needs (±150° × 1.2).**", "",
         "| Cassette | Range × 1.2 | Now (S, packed) | Best S in this annulus | Fix A: longer ribbon only | Fix B: larger r_out (best S) | Fix C: thinner ribbon |", "|---|---|---|---|---|---|---|"]
    for r in rows:
        if r["joint"] not in ("shoulder roll", "upper-arm yaw") and r["spiral_cap"] >= r["range"] * 1.2:
            continue
        ri, ro = max(r["cavity"][0], r["r_bend"]), r["cavity"][1]
        need = r["range"] * 1.2
        te = r["t"] / PACKING
        S_best, cap_best = best_length(ri, ro, te)
        ro_req = ro_needed(ri, te, need * 1.1, ro)                           # 10 % reserve on top of the 1.2 factor
        S2, cap2 = best_length(ri, ro_req, te)
        # thinnest ribbon that reaches the need in the current annulus (a flat-flex USB, power pair on edge)
        t_req = next((t for t in [x / 10 for x in range(23, 4, -1)] if best_length(ri, ro, t / PACKING)[1] >= need * 1.1), None)
        L.append(f"| {r['joint']} | {need:.0f}° | {r['S']:.2f} m: {r['spiral_cap']:.0f}° {'✅' if r['spiral_cap'] >= need else '❌'} | "
                 f"{S_best / 1000:.2f} m: {cap_best:.0f}° {'✅' if cap_best >= need else '❌'} (≈ 50 % fill) | "
                 f"{'S = ' + f'{S_best / 1000:.2f} m' if cap_best >= need * 1.1 else 'not enough on its own'} | "
                 f"r_out {ro:.1f} → **{ro_req:.1f} mm**, S {S2 / 1000:.2f} m: {cap2:.0f}° | "
                 f"{'t ≤ ' + f'{t_req:.1f} mm' if t_req else '—'} (packed, current annulus, best S) |")
    w = rows[1]["width"]
    L += ["",
          f"- **Yaw fix (recommended): r_out 40 → {ro_needed(22.5, 2.3 / PACKING, 396, 40):.1f} mm with the ribbon lengthened to the best S** "
          "(Fix B); or keep r_out and go to a thinner ribbon (Fix C, needs a flat-flex USB: the 20 AWG pair alone is 1.8 mm). The ribbon length "
          "costs 24 V drop: 20 AWG ≈ 0.033 Ω/m per conductor (Astra 16), so each extra 0.4 m of loop is ≈ 0.3 V at 11 A.",
          f"- **Roll** has margin with the current 0.25 m (packed {rows[1]['spiral_cap']:.0f}° vs 138°), but its r_in 22 mm equals the USB's 10×OD bend radius: zero reserve (Astra 15). "
          "The D24 inline-roll redesign should keep r_in ≥ 24 mm.",
          f"- **Ribbon width (new):** A14 puts **two** CAN pairs through the shoulder, so the ribbon is {w:.1f} mm wide, not 7.8 mm; the cassettes are {CAV_H} mm high "
          f"(width ≤ {CAV_H - 1:.1f} mm). Fix: cavity height ≥ {w + 1.5:.1f} mm, or 28 AWG CAN pairs (OD 0.8 → {w - 0.8:.1f} mm wide, cavity ≥ {w - 0.8 + 1.5:.1f} mm).",
          f"- **Wrist roll:** ±180° needed 432°; the 12–24 mm palm annulus gives {rows[5]['spiral_cap']:.0f}° packed with today's {rows[5]['t']:.1f} mm ribbon (W49a). "
          f"**2026-11-27: wrist roll limited to ±{WR_RANGE // 2}° ({WR_RANGE * 1.2:.0f}° needed)** instead of r_out 24 → 27.5: the palm axis is taken by "
          "the servo horn, dog and spindle bearings, so a bigger cassette means an Ø74 ring around the bearing skirt or +17 mm of hand length; the "
          "parallel-jaw gripper is 180°-symmetric, so ±90° already covers every jaw orientation (params.wrist_roll_range_deg).",
          "- C11 (10k reversals) must measure the real packing factor and the capacity at both stops; these are ideal-geometry numbers.",
          *w49a_lines()]
    return L


def w49a_lines():
    """W49a: the hand ribbon through the two wrist cassettes, before (W25b round USB) and after (USB FFC + VBUS core)."""
    L = ["", "**W49a: the wrist cassettes with the W25b USB camera lead.** W25b moved the camera onto the gripper (it rides the roll) as a "
         "USB UVC board, so the round slim Ø2.2 USB crossed both wrist clock springs; these rows still used the pre-W25b CSI bundle in the "
         "loop-32 cavities. With the real ribbon in the CAD cassettes (packed capacity / need; the flex bend rule 10 × the thickest lead sets r_in):", "",
         "| Ribbon | Cassette | Width / height | Thickness, bend r | S now: capacity | Best S: capacity | Need | |", "|---|---|---|---|---|---|---|---|"]
    cases = [("today, W25b … W48a (round Ø2.2 USB)", {"wrist pitch": R1_W25B, "wrist roll": R1_W25B}),
             ("D36 hand-ready as W48a (round Ø2.2 USB)", {"wrist pitch": HR_W48A, "wrist roll": HR_W48A})] + \
            [(HAND_RIBBONS[k][0], HAND_RIBBONS[k][2]) for k in HAND_RIBBONS]
    for nm, lanes in cases:
        for j in ("wrist pitch", "wrist roll"):
            c = ribbon_capacity(lanes[j], j)
            L.append(f"| {nm} | {j} | {c['w']:.1f} / {WRIST_H[j]:.0f} mm | {c['t']:.1f} mm, {BEND_K * c['od']:.0f} mm (r_in → {c['ri_eff']:.0f}) | "
                     f"{next(x[4] for x in JOINTS if x[0] == j):.2f} m: {c['cap']:.0f}° | {c['best_S'] / 1000:.2f} m: {c['best_cap']:.0f}° | {c['need']:.0f}° | {'✅' if c['ok'] else '❌'} |")
    i = [x[0] for x in JOINTS].index("wrist roll")
    ri, ro = JOINTS[i][3]
    L += ["", f"- **Cause:** the round USB is 2.2 mm thick and needs a 22 mm flex bend radius; the roll cassette's r_in is {ri:.0f} mm, so it cannot wind "
          f"there at all (at r_in {ri:.0f} it would give {spiral_turns(350, ri, ro, 2.3 / PACKING)[2]:.0f}°, {best_length(ri, ro, 2.3 / PACKING)[1]:.0f}° at the best S, still short of 288°), "
          "and in the wrist-pitch cassette (r 31 … 46) the 2.3 mm ribbon packs too few turns (a finding W48a did not cover: the pitch row was stale too).",
          "- **Fix ($0 geometry + a ≈ $1 part change a hand): the USB as a flat-flex cable in the ribbon stack.** From the forearm end of the hand ribbon (the "
          "slim USB from the hub is soldered to the FFC there, in the old CSI-bridge pocket, under heat-shrink) to the tool: a 6-way 0.5 mm-pitch shielded FFC "
          "(G, D−, D+, G, G, G; 3.5 × 0.3 mm, D± flanked by grounds, the shield and the G ways tied to the ribbon's GND at both ends) and VBUS on a 26 AWG core "
          "(the FFC's ways are ≈ 1.6 Ω/m: VBUS on them would drop ≈ 0.6 V; on the core ≈ 0.2 V at 0.2 A, as the slim USB). At the tool the FFC ends on a "
          "6-pin 0.5 mm FFC adapter with the camera's 4-pin 1.25 mm header lead (the tool-side separation stays a plug, D36).",
          "- **Layup:** today's ribbon puts the FFC on the Qwiic lead (8.5 × 1.2 mm, thickest lead the STS lead's 1.2: bend 12 mm = r_in). The hand-ready ribbon "
          "lays the FFC over the 22 AWG pair + TTL + VBUS cores and keeps the spare on the Qwiic in the roll section (7.8 × 1.6 mm, inside W48a's 9.1 × 2.2 "
          "envelope), and lays every lead side by side in the 24 mm wrist-pitch cassette (15.3 × 1.0 mm): the leads are taped to the carrier, so the "
          "restack is made in the free run through the palm between the cassettes ($0, a build step). Stacked in the pitch cassette too (t 1.6) it "
          f"would give {ribbon_capacity(_HR_ROLL, 'wrist pitch')['cap']:.0f}° of 264°.",
          f"- **Clock spring length:** unchanged. Roll S 0.35 m is the hand-ready ribbon's optimum ({ribbon_capacity('hand', 'wrist roll')['best_S'] / 1000:.2f} m) and "
          f"gives today's ribbon {ribbon_capacity('rack1', 'wrist roll')['cap']:.0f}°; pitch S 1.10 m is within 5 % of the best for both. "
          "No cassette or JR change; ±120° roll and ±110° pitch are kept.",
          "- **Risk (ESTIMATE until the bench):** USB 2.0 HS over ≈ 1.9 m of FFC (0.5 mm G-S-S-G, shielded ≈ 90–100 Ω differential; loss ≈ 1–2 dB at "
          "240 MHz). C11 already streams the wrist camera at 60 fps through the cassettes and logs re-enumerations. Fallbacks, same layup rules: a 30 AWG "
          "ETFE twisted pair for D± (t ≈ 1.0, any length, ≈ 110–120 Ω: out of the 90 Ω ± 15 % spec but usually fine at this length) or the FFC only "
          "through each cassette with solder splices in the palm. 0.5 mm FFC over 1 m is usually a made-to-length item."]
    return L


# ---- Neon review #2 finding 10: 24 V drop and heating along the arm, USB length, the lift umbilical -----------------
OHM_PER_M = {24: 0.0842, 22: 0.0530, 20: 0.0333, 18: 0.0210, 16: 0.0132, 14: 0.00829, 12: 0.00521}   # copper at 20 °C (AWG tables)
HOT = 1 + 0.00393 * 40              # conductor at 60 °C
K_AIR, GAP = 0.026, 0.5e-3          # W/(m·K); air gap between the ribbon edges and each cassette face (m, ESTIMATE)
T_AMB, T_MAX = 40.0, 60.0           # °C inside the arm covers; ribbon limit (PETG cassette, Tg ≈ 80 °C, 20 K margin)
USB_MAX = 5.0                       # m per USB 2.0 cable segment (USB 2.0 spec: 26 ns cable delay ≈ 5 m)
R_XT60 = 0.0005                     # Ω per contact pair (ESTIMATE)


def _seg_lengths():
    S = {j[0]: j[4] for j in JOINTS}
    # (segment, one-way length m, loads downstream). The pitch motor is fed on the torso by its own lead; the elbow node
    # makes 12 V for the two STS3215 (D14), so their current is a 24 V load at the node.
    return [("torso e-tray → pitch spiral entry", 0.45, ("shoulder_roll", "upper_yaw", "elbow", "wrist", "servos")),
            ("pitch clock spring", S["shoulder pitch"], ("shoulder_roll", "upper_yaw", "elbow", "wrist", "servos")),
            ("detach plug (XT60) → roll motor", 0.10, ("shoulder_roll", "upper_yaw", "elbow", "wrist", "servos")),
            ("roll clock spring + roll link", S["shoulder roll"] + 0.10, ("upper_yaw", "elbow", "wrist", "servos")),
            ("yaw clock spring + upper arm → elbow motor / node", S["upper-arm yaw"] + 0.40, ("elbow", "wrist", "servos")),
            ("elbow clock spring + forearm → DM-J4310", S["elbow"] + 0.35, ("wrist",))]


def arm_power():
    """Per-segment 24 V current (sustained and worst peak for the drop: the two farthest GIMs stalled), voltage drop and
    ribbon heating for the old 20 AWG pair and the 16 AWG one."""
    from . import electrical as el
    a = el.arm_currents(servos=True)
    run = {r[0]: r[2] for r in a["rows"]}
    stall = {r[0]: r[3] for r in a["rows"]}
    sus = {j: 0.5 * run[j] for j in run} | {"wrist": 0.5 * el.J4310["i_nom"], "servos": 0.3 * a["servos"]}
    pk = dict(run) | {"upper_yaw": max(stall["upper_yaw"], run["upper_yaw"]), "elbow": max(stall["elbow"], run["elbow"]),
                      "wrist": el.J4310["i_peak"] * 24 / el.V_MIN * 0.5, "servos": a["servos"]}
    t_rib = max(od for _, od in CABLES.values()) + TAPE_T
    G = 2 * K_AIR * (t_rib / 1000) / GAP                              # W/(m·K) per metre of ribbon, edges to the two faces (ESTIMATE)
    segs, out = _seg_lengths(), {}
    for awg in (20, 16):
        r = OHM_PER_M[awg] * HOT
        rows, d_sus, d_pk = [], 0.0, 0.0
        for name, Lm, loads in segs:
            i_s, i_p = sum(sus[x] for x in loads), sum(pk[x] for x in loads)
            d_sus += 2 * r * Lm * i_s
            d_pk += 2 * r * Lm * i_p
            q = 2 * r * i_s ** 2                                      # W/m, both conductors, sustained
            rows.append(dict(seg=name, L=Lm, i_s=i_s, i_p=i_p, q=q, dT=q / G, spiral="clock spring" in name, d_pk=d_pk, d_sus=d_sus))
        d_pk += 2 * R_XT60 * rows[2]["i_p"]
        out[awg] = dict(rows=rows, d_sus=d_sus, d_pk=d_pk, r=r)
    usb = sum(Lm for _, Lm, _ in segs)                                # bridge at the wrist end of the forearm → hub in the torso e-tray
    return dict(out=out, G=G, t_rib=t_rib, usb=usb, total=sum(Lm for _, Lm, _ in segs))


# Lift umbilical (finding 10: missing). The torso rides 0.70 m on the mast (params.upper.lift_min/max) and the lift motor
# rides the carriage (omega belt, 2 clamps); the battery, contactor and branch fuses are in the base. A vertical drag chain
# fixed at mid-stroke: chain = stroke/2 + π·R; cable = chain + the fixed runs at both ends.
CHAIN = dict(R=0.050, inner=(15.0, 30.0), base_run=0.35, torso_run=0.30, fill_max=0.6)
UMB = [  # (circuit, conductors, AWG or None, OD mm ESTIMATE, sustained A, peak A, fuse A in the base)
    ("left arm 24 V (switched)", 2, 14, 3.4, None, None, 20),
    ("right arm 24 V (switched)", 2, 14, 3.4, None, None, 20),
    ("lift motor + pawl solenoid 24 V (switched; motor on the carriage)", 2, 18, 2.0, None, None, 10),
    ("12 V DC-DC input (head servos; switched)", 2, 18, 2.0, None, None, 7.5),
    ("logic 24 V (always on: Pi 5 DC-DC, screen, Jetson reserve)", 2, 18, 2.0, None, None, 5),
    ("CAN A twisted pair (base node, lift, D11 screen)", 2, None, 1.0, 0, 0, None),
    ("e-stop loop, torso mushroom: ch1 pair + ch2 pair", 4, None, 1.0, 0, 0, None),
    ("heartbeat, AUX_OK, ESTOP_SENSE + GND (safety board in the base, Pi in the torso)", 4, None, 0.8, 0, 0, None),
    ("USB 2.0 (RPLIDAR C1 in the base → torso hub), shielded", 1, None, 3.8, 0, 0, None),
]


def umbilical():
    from .params import BASELINE as B
    from . import electrical as el
    br = {n: (c, p) for n, c, p, _ in el.branches()}
    arm = next(v for k, v in br.items() if k.startswith("Left arm"))
    cur = [arm, arm, br["Lift cartridge + pawl solenoid"], next(v for k, v in br.items() if k.startswith("12 V")),
           (sum(v[0] for k, v in br.items() if k.startswith(("5 V", "Reserved"))), sum(v[1] for k, v in br.items() if k.startswith(("5 V", "Reserved"))))]
    stroke = B.upper.lift_max - B.upper.lift_min
    chain = stroke / 2 + math.pi * CHAIN["R"]
    Lc = chain + CHAIN["base_run"] + CHAIN["torso_run"]
    rows = []
    for k, (name, n, awg, od, _, _, fuse) in enumerate(UMB):
        i_s, i_p = cur[k] if k < len(cur) else (0.0, 0.0)
        r = OHM_PER_M[awg] * HOT if awg else None
        rows.append(dict(name=name, n=n, awg=awg, od=od, i_s=i_s, i_p=i_p, fuse=fuse,
                         drop=2 * r * Lc * i_p if r else 0.0, q=r * i_s ** 2 if r else 0.0))
    area = sum(r["n"] * math.pi * r["od"] ** 2 / 4 for r in rows)
    od_max = max(r["od"] for r in rows)
    up_s = sum(r["i_s"] for r in rows if r["awg"])
    return dict(rows=rows, stroke=stroke, chain=chain, L=Lc, area=area, fill=area / (CHAIN["inner"][0] * CHAIN["inner"][1]),
                od_max=od_max, ok_R=CHAIN["R"] * 1000 >= 10 * od_max, up_s=up_s)


def f10_lines():
    ok = lambda b: "✅" if b else "❌"
    ap, um = arm_power(), umbilical()
    o20, o16 = ap["out"][20], ap["out"][16]
    L = ["## Neon review #2 finding 10: arm power wire, USB, lift umbilical", "",
         f"**Arm 24 V pair, verified in part.** The review's 0.216 Ω (6.5 m of 20 AWG) at 20–30 A puts the whole arm current through the whole length. Per segment "
         f"(sustained = every big joint at 50 % of rated power; peak = the two farthest GIMs stalled + roll at rated + wrist peak + servos stalled; conductors at 60 °C) "
         f"the drop at the DM-J4310 is **{o20['d_pk']:.1f} V with 20 AWG** (the review's 4.3–6.5 V range is right) and {o16['d_pk']:.1f} V with 16 AWG. It does **not** trip "
         f"a drive: 20 V − {o20['d_pk']:.1f} V = {20 - o20['d_pk']:.1f} V against the GIM's 12 V minimum; it costs speed headroom. The heating claim is right for the "
         f"wound spiral: ribbon edges conduct to the two cassette faces across ≈ {GAP * 1e3:.1f} mm of air, G ≈ 2·k_air·t/gap = {ap['G']:.2f} W/(m·K) (ESTIMATE; C11 measures it).", "",
         "| Segment | Length (m) | Sustained / peak (A) | 20 AWG: W/m, ribbon ΔT | 16 AWG: W/m, ribbon ΔT | |", "|---|---|---|---|---|---|"]
    for a, b in zip(o20["rows"], o16["rows"]):
        lim = T_MAX - T_AMB
        L.append(f"| {a['seg']} | {a['L']:.2f} | {a['i_s']:.1f} / {a['i_p']:.1f} | {a['q']:.1f} W/m, {a['dT']:.0f} K | {b['q']:.1f} W/m, {b['dT']:.0f} K | "
                 f"{('in a cassette: ' + ok(b['dT'] <= lim)) if a['spiral'] else 'free run'} |")
    L += [f"| **Drop to the DM-J4310 (sustained / peak, incl. the XT60)** | {ap['total']:.2f} | | {o20['d_sus']:.2f} / **{o20['d_pk']:.2f} V** | {o16['d_sus']:.2f} / **{o16['d_pk']:.2f} V** | |", "",
          f"Limit: ribbon ≤ {T_MAX:.0f} °C at {T_AMB:.0f} °C inside the covers (ΔT ≤ {T_MAX - T_AMB:.0f} K). **Fix: 2 × 16 AWG high-flex ETFE/FEP (OD ≤ 1.9 mm)**; it keeps the "
          "ribbon thickness (the USB's 2.2 mm sets it), so the capacities above do not change. The sustained case is the fuse-sizing one; the duty-cycle "
          "budget (budget.md) puts the arms near 1 A each, so the cassettes normally run cool. C11 (10k reversals) runs **with 12 A on the pair and the wrist camera "
          "streaming 60 fps**, logging the ribbon temperature and USB re-enumerations.", "",
          f"**USB 2.0 HS, verified in part.** Bridge (forearm, wrist end) → hub in the torso e-tray: **{ap['usb']:.2f} m**, under the {USB_MAX:.0f} m segment limit "
          f"({USB_MAX - ap['usb']:.1f} m spare), so length is not the problem; the review is right that the detach plug had **no USB pins** (electrical.md's 6-pin pogo block) while "
          "the harness kit listed a USB-C there. Fix, without moving the camera off USB (CAN cannot carry video; Ethernet adds magnetics and a camera change):",
          "- a real shielded USB cable (90 Ω twisted data pair inside its own jacket) in the ribbon, never loose cores; on the ribbon edge away from the power pair, the CAN pairs between;",
          "- the detach plug becomes a 10-pin pogo block with D+ / D− on adjacent pins flanked by GND pins (≈ 5 mm of pin: short against the 480 Mbps edge), "
          "the shield on GND at the hub end only; the powered USB hub moves to the torso e-tray (so the arm run is one segment);",
          "- acceptance in C11 as above; fallback if it fails: a USB 2.0 redriver at the torso side of the plug (ESTIMATE ≈ $5), then a manual latching connector (M8 / GX12 class).", "",
          f"**Lift umbilical (missing before), verified (superseded by W24c's rolling ribbons, below; kept for the wire sizing).** The torso rides {um['stroke']:.2f} m on the mast; the battery, contactor and branch fuses are in the base, the Pi in the torso. "
          f"A vertical drag chain fixed at mid-stroke: chain {um['chain']:.2f} m (stroke / 2 + π × R {CHAIN['R'] * 1e3:.0f} mm), cable {um['L']:.2f} m one way with the fixed runs.", "",
          "| Circuit | Conductors | Wire | Sustained / peak (A) | Base fuse | Drop at peak (V) | W/m per conductor (sustained) |", "|---|---|---|---|---|---|---|"]
    L += [f"| {r['name']} | {r['n']} | {str(r['awg']) + ' AWG silicone' if r['awg'] else f'Ø{r['od']:.1f} signal'} | "
          f"{(f'{r['i_s']:.1f} / {r['i_p']:.1f}') if r['awg'] else '–'} | {r['fuse'] or '–'} | {f'{r['drop']:.2f}' if r['awg'] else '–'} | {f'{r['q']:.2f}' if r['awg'] else '–'} |"
          for r in um["rows"]]
    L += ["", f"- Chain: inner {CHAIN['inner'][0]:.0f} × {CHAIN['inner'][1]:.0f} mm, bend R {CHAIN['R'] * 1e3:.0f} mm ≥ 10 × the thickest cable (Ø{um['od_max']:.1f}) {ok(um['ok_R'])}; "
          f"fill {um['fill']:.0%} of the cross-section (≤ {CHAIN['fill_max']:.0%}) {ok(um['fill'] <= CHAIN['fill_max'])}. Chain-rated (torsion-free, fine-strand) cable; the two arm pairs and the lift pair are separate circuits "
          "so each branch fuse still protects its own wire.",
          f"- Coupling at the mast foot: the upper's sustained load is {um['up_s']:.1f} A, over one XT60 (30 A); now 3 × XT60 (left arm, right arm, lift + 12 V) with the "
          "always-on logic feed on two pogo pins (electrical.md *Connectors*).",
          "- Space claim for the CAD owner (rnd/parts/upper.py, base.py): the chain's moving loop needs ≈ 2R + chain height ≈ 120 mm beside the mast over the lower half of the stroke, "
          "fixed end at mast mid-height, moving end on the carriage.", ""]
    return L


# =====================================================================================================================
# W24c (2026-11-28, RND_PLAN §4 item 10b): the harness as built. Every powered module gets its pigtail (lead + labelled
# connector) when it is assembled; pre-made trunks then plug into them in the final hook-up. Geometry, lengths and the
# CAD checks: rnd/parts/harness_cad.py (docs/rnd/harness_cad.json); build sequence: docs/rnd/harness_build.md.
# Prices are ESTIMATE (2026-11 catalogue / marketplace levels, quantity ≈ 10–100), to be replaced by quotes.
# ---------------------------------------------------------------------------------------------------------------------
# wire key: (description, OD mm, kind, $ per m). kind sets the fixed-run bend rule: single 3 × OD, multi / shielded 5 × OD
# (IPC/WHMA-A-620 practice, ESTIMATE); every flexing run 10 × OD (R15, BEND_K). ETFE ODs: M22759/16 class + 0.2 mm for
# the high-flex stranding (as the 16 AWG above); silicone ODs: hobby-grade listings (ESTIMATE).
WIRES = {
    "10s": ("10 AWG silicone (pack ↔ power board)", 5.0, "single", 1.60),
    "14s": ("14 AWG silicone (base: power board ↔ plug arm feeds, base ring)", 3.4, "single", 0.70),
    "16s": ("16 AWG silicone (24 V motor drops in the base)", 2.6, "single", 0.50),
    "16e": ("16 AWG high-flex ETFE/FEP (arm 24 V, umbilical arm feeds)", 1.9, "single", 0.90),
    "18e": ("18 AWG high-flex ETFE (umbilical 12 V-input and logic pairs, head 12 V)", 1.5, "single", 0.60),
    "18s": ("18 AWG silicone (torso 12 V / 5 V runs, pawl, caster solenoid)", 2.0, "single", 0.35),
    "22e": ("22 AWG ETFE (head logic 24 V, e-stop loops)", 1.0, "single", 0.25),
    "26tp": ("26 AWG twisted pair, 120 Ω class (CAN), unjacketed", 1.8, "single", 0.30),
    "26c": ("26 AWG single core ETFE (signals: heartbeat, sense, UART, TTL data)", 0.9, "single", 0.12),
    "usb2": ("slim shielded USB 2.0 high-flex, 4-core (D12)", 2.2, "shielded", 3.00),
    "usb3f": ("USB 3.0 flat FPC cable, shielded (head RGB-D across the lift and the neck), 0.4 × 12 mm", 0.4, "ffc", 18.0),
    "csi": ("CSI-2 FFC 15-way 1.0 mm pitch, 0.3 × 16 mm (wrist camera)", 0.3, "ffc", 4.0),
    "usb2f": ("USB 2.0 FFC 6-way 0.5 mm pitch, shielded, G-D−-D+-G-G-G, 3.5 × 0.3 mm (W49a: wrist camera through the wrist cassettes)", 0.3, "ffc", 2.00),
    "sh4": ("JST-SH 4-core (Qwiic / STEMMA QT) 28 AWG flat, 4.0 × 0.8 mm", 0.8, "multi", 2.50),
    "sts3": ("STS3215 servo lead, 3-core 24 AWG flat (Molex 5264), 3.6 × 1.2 mm", 1.2, "multi", 1.50),
}
FLEX_K, SHIELD_K, SINGLE_K = 10.0, 5.0, 3.0


def bend_min(wires, flex):
    """Minimum bend radius (mm) of a bundle: the stiffest member's rule."""
    out = 0.0
    for k in wires:
        _, od, kind, _ = WIRES[k]
        f = FLEX_K if flex else (SINGLE_K if kind == "single" else SHIELD_K)
        out = max(out, f * (od if kind != "ffc" else max(od, 0.4)))
    return out


def bend_fan(wires):
    """Bend radius inside a connector's fan-out, where the cores leave the ribbon / jacket one by one: 3 × the thickest
    single core (a shielded cable's cores are ≈ 0.6 mm, a FFC folds at ≥ 1 mm)."""
    ods = [WIRES[k][1] for k in wires if WIRES[k][2] == "single"] + [0.6 for k in wires if WIRES[k][2] in ("shielded", "multi")]
    return SINGLE_K * max(ods) if ods else 1.0


def bundle_r(wires, ribbon=False):
    """Envelope radius (mm) for the CAD check: a round bundle packs at ≈ 0.75 of its cores' area (r = ½·√(Σ n·od²)/0.87);
    a flat ribbon is checked as a round tube of its thickness + 0.5 mm a side (its width lies in the slot planned for it)."""
    if ribbon:
        return max(WIRES[k][1] for k in wires) / 2 + 0.5
    s = sum(n * (WIRES[k][1] if WIRES[k][2] != "ffc" else 2.0) ** 2 for k, n in wires.items())
    return round(0.5 * math.sqrt(s) / 0.87, 2)


# connector key: (description, mated body L × W × H mm for the CAD, rating, $ per mated pair incl. crimps, where it is used)
CONNECTORS = {
    "XT90": ("Amass XT90 (pack, keyed)", (39.0, 21.5, 10.8), "40 A cont. / 90 A burst", 1.20, "battery ↔ power board"),
    "XT60": ("Amass XT60", (27.0, 15.7, 8.2), "30 A cont. / 60 A burst", 0.80, "arm feeds at the torso, coupling, arm detach"),
    "XT30-22": ("Amass XT30(2+2): 2 power pins + 2 signal pins in one housing", (22.0, 14.5, 6.8), "15 A power / 3 A signal (ESTIMATE)", 1.00,
                "every GIM / DM motor drop: 24 V + CAN H/L in one plug"),
    "SM2": ("JST-SM 2-pin wire-to-wire (latched)", (24.0, 8.0, 5.8), "3 A", 0.20, "solenoids, LED strips, small 24 V / 12 V feeds"),
    "SM3": ("JST-SM 3-pin wire-to-wire (latched)", (24.0, 10.5, 5.8), "3 A", 0.22, "TTL servo bus breaks, LED data"),
    "SM4": ("JST-SM 4-pin wire-to-wire (latched)", (24.0, 13.0, 5.8), "3 A", 0.25, "CAN + 24 V logic drops, e-stop channels, UART"),
    "SM6": ("JST-SM 6-pin wire-to-wire (latched)", (24.0, 18.0, 5.8), "3 A", 0.35, "e-stop + safety signals at the torso"),
    "GH4": ("JST-GH 4-pin (board side: drives, nodes, adapters)", (9.5, 7.0, 4.3), "1 A", 0.30, "CAN at a board header"),
    "XH2": ("JST-XH 2-pin (board side)", (12.0, 6.0, 7.5), "3 A", 0.08, "board power taps"),
    "XH4": ("JST-XH 4-pin (board side)", (12.0, 11.0, 7.5), "3 A", 0.10, "board signal headers"),
    "VH2": ("JST-VH 2-pin (board side)", (17.0, 9.8, 9.6), "10 A (16 AWG)", 0.15, "power board 24 V outputs ≤ 7.5 A"),
    "SH4": ("JST-SH 4-pin Qwiic (board side, both ends)", (6.0, 5.0, 3.0), "1 A", 0.00, "I²C sensors (cable priced as wire)"),
    "STS": ("Molex 5264 3-pin servo plug (stock STS3215 lead)", (8.0, 8.5, 4.5), "3 A", 0.00, "TTL servo bus (servo ports daisy-chain)"),
    "FFC": ("FFC/ZIF 15-way (camera, bridge)", (3.0, 17.0, 2.0), "–", 0.00, "CSI FFC ends"),
    "USB4": ("4-pin 1.25 mm USB 2.0 header plug (UVC camera board, its stock lead's end)", (6.0, 5.0, 3.0), "–", 0.00, "wrist camera USB (W25b / W33a)"),
    "USBA": ("USB-A plug (stock or over-moulded)", (30.0, 12.0, 4.5), "–", 0.00, "USB 2.0 into the hub"),
    "USBC": ("USB-C plug (stock FPC end)", (20.0, 8.3, 2.6), "–", 0.00, "head RGB-D USB 3.0"),
    "RING": ("M5 ring terminal (power-board studs)", (14.0, 9.0, 2.0), "–", 0.05, "power board"),
    "POGO10": ("10-pin 2 mm pogo block (arm detach)", (16.0, 22.0, 6.0), "2 A/pin", 0.00, "already in the BOM connector line"),
    "POGO12": ("12-pin 2 mm pogo block (upper ↔ base)", (16.0, 26.0, 6.0), "2 A/pin", 0.00, "already in the BOM connector line"),
    "POGO14": ("14-pin 2 mm pogo block (upper ↔ base; +2 pins for the lidar UART)", (16.0, 30.0, 6.0), "2 A/pin", 0.50, "replaces the 12-pin block"),
    "GH5": ("JST-GH 5-pin (board side)", (9.5, 8.25, 4.3), "1 A", 0.35, "cliff ToF (I²C + XSHUT)"),
    "GH6": ("JST-GH 6-pin (board side)", (9.5, 9.5, 4.3), "1 A", 0.40, "joint encoders (SPI)"),
    "XH6": ("JST-XH 6-pin (board side)", (12.0, 16.0, 7.5), "3 A", 0.12, "e-stop channels at the safety board"),
    "XT30": ("Amass XT30", (20.0, 10.2, 5.2), "15 A cont.", 0.50, "torso 12 V-converter and logic feeds"),
    "DETACH": ("arm detach plug half: XT60 + 10-pin pogo (2 × 5) stacked, floating in its printed mount", (14.0, 15.7, 15.2), "30 A + 2 A/pin", 0.00,
               "counted under XT60 / pogo"),
    "PLUGUP": ("mast-foot plug, upper half: 3 × XT60 + 14-pin pogo in one printed housing", (20.0, 40.0, 20.0), "–", 0.00, "counted under XT60 / pogo"),
}
SIDES = {"l": ("L", "left", "B"), "r": ("R", "right", "C")}      # label prefix, name, CAN letter (B1/B2 left, C1/C2 right)
def _arm_motor(j):                                                 # W40b: the motor the run's arm set puts on that joint (D20: GIM8108-8)
    from .params import BASELINE as _D
    return _D.arm.joints[j][0]


POCKETED = ("DETACH", "PLUGUP")      # plug halves seated in pockets the part owners cut for them (W24c / W26a)

# Guide steps (rnd/video/web_steps.json, read only): index → title; a pre-wire happens right after the sub-step named.
GUIDE = {0: "Wheel pods, belly and battery", 1: "Wheel motors and casters", 2: "Wheels, skirt and deck", 3: "Ballast, lidar and light ring",
         4: "Mast, lift drive and carriage", 5: "Shoulder pitch modules", 6: "Torso", 7: "Shoulder roll", 8: "Yaw stage and upper arm",
         9: "Roll clock spring and elbow cassette", 10: "Elbow motor cartridge", 11: "Forearm, wrist and hand", 12: "Head",
         13: "Wiring: base and lift", 14: "Wiring: torso, head and arms", 15: "Covers"}

# Label scheme: <zone>-<module>-<circuits>, the same text on both mating halves (white write-on heat-shrink, 30 mm from the
# connector) plus a coloured band for the bus: CAN A green, left arm (B1/B2) yellow, right arm (C1/C2) blue, TTL white,
# 24 V switched red, 24 V logic brown, 12 V orange, e-stop red/white, USB grey. Zones: B base, U umbilical, T torso, H head,
# L / R arm. Circuits: P power, C CAN, S signal (I²C, SPI, UART, LED), T TTL servo bus, U USB, E e-stop. Motors also carry
# their bus and CAN ID (sw/config/can_map.yaml), e.g. "L-ELB-PC B2:0x04".
# PIGTAILS: one row per module lead, fitted when the module is built. route = harness_cad route id ({S} = L / R for both
# arms); step / sub = the guide step and the sub-step it follows; conn = the connector on the pigtail; mate = what it
# plugs into at hook-up.
PIGTAILS = [
    # --- base ---
    dict(route="B-BAT", module="Battery pack + JK BMS (6S2P, base bay)", label="B-BAT-P", circ="pack + / −", conn="XT90", mate="power-board XT90 lead",
         park="XT90 pair flat on the battery tray's +y wall beside the pack's +y face, left un-mated (W38a; chassis half → F1 in the rear-left cell, J3)", trunk="power board", step=0, sub=3,
         test="pack voltage at the XT90 24.0–25.2 V; + on the keyed red side"),
    dict(route="B-BMS", module="JK BMS (CAN, NTCs)", label="B-BMS-C", circ="CAN A H/L, GND", conn="SM4", mate="base-ring drop SM4 (θ 70°)",
         park="tie tab at the battery front", trunk="base ring", step=0, sub=3, test="H, L, GND continuity to the drop"),
    *[dict(route=f"B-W{a:03d}", module=f"Wheel cartridge {a}° (GIM6010-8)", label=f"B-W{a:03d}-PC A", circ="VBUS_B 24 V + CAN A",
           conn="XT30-22", mate=f"base-ring drop XT30(2+2) (θ {a + 25}°)", park="temporary clip on its torque hanger; the ring's tie tab at hook-up",
           trunk="base ring", step=1, sub=1, test="+ / − not shorted (> 1 kΩ once the drive's bulk cap charges); H–L open (drive terminator OFF); + pin → drive VIN")
      for a in (0, 90, 180, 270)],
    dict(route="B-LIFT", module="Lift cartridge (GIM6010-8, on the deck)", label="B-LFT-PC A", circ="24 V (F 10 A) + CAN A", conn="XT30-22",
         mate="deck-top drop XT30(2+2) (comes up through the deck hole; W33b: plugged +x outboard of the can, in the lift cover's plug pocket)",
         park="none: plugged as it is laid (W33b)", trunk="base ring",
         step=4, sub=2, test="as the wheels; drop pins to the power board's F 10 A output"),
    dict(route="B-SOL", module="Caster-release solenoid (JF-1264B)", label="B-CST-P", circ="VBUS_B via Q11, ≈ 1.1 A", conn="VH2",
         mate="power-board Q11 header", park="tied to the battery-box top rail", trunk="power board", step=1, sub=3,
         test="coil ≈ 20 Ω (ESTIMATE) at the VH2"),
    dict(route="B-NODE", module="Base sensor node (RP2040, IMU, optical flow, dock ID)", label="B-BND-PC A", circ="logic 24 V + CAN A (bus end, 120 Ω on)",
         conn="SM4", mate="base-ring end SM4", park="on the node lid", trunk="base ring", step=1, sub=1, test="120 Ω across H–L at the SM4 (terminator on)"),
    *[dict(route=f"B-CLF{k}", module=f"Cliff ToF {k} (VL53L1X, belly window)", label=f"B-CLF{k}-S", circ="3V3, GND, SDA, SCL, XSHUT", conn="GH5",
           mate="base-node header", park="tied on the path to the node", trunk="base node", step=1 if k != 2 else 2, sub=1 if k != 2 else 3,
           test="I²C scan: 0x29 with only its XSHUT high")
      for k in (1, 2, 3, 4)],   # W38a: B-CLF2 runs over the logic board's L (z 125–128): laid after the board (guide hx 3), plugged at once
    dict(route="B-DOCK", module="Dock contacts (+, −, ID; skirt at 45°)", label="B-DCK-P", circ="charge + / − (5 A), ID", conn="VH2 + XH2",
         mate="supply input: F1's input stud on the power bracket (rear-left cell; W36c / W38a ESTIMATE of the charge path's entry); ID to the base node (XH2)", park="pad carrier", trunk="power board", step=2, sub=2,
         test="+ pad → charge input, − → GND, ID → node pin; ideal-diode orientation"),
    dict(route="B-LDR", module="Lidar (RPLIDAR C1, UART)", label="B-LDR-S", circ="5 V, GND, TX, RX", conn="SM4", mate="the plug housing's lidar tail (SM4, on its +x face; W27a: lidar UART on the pogo block)",
         park="under the lidar, on the deck", trunk="base ring → plug", step=3, sub=1, test="TX ↔ RX not swapped (loop-back at the torso adapter)"),
    dict(route="B-BLT", module="Bumper light ring (LED strip)", label="B-BLT-S", circ="5 V, GND, DIN", conn="SM3", mate="base-node header (SM3 lead)",
         park="W25d: fed lead-first through the skirt's Ø5 hole at 60° as the skirt goes on, SM3 plugged at the base hook-up; the ring taped to the "
              "skirt until it is clipped on (step 3)", trunk="base node", step=2, sub=2, test="LED test pattern from the node"),
    dict(route="B-ESB", module="Base e-stop mushroom (2 × NC + sense; not in the CAD)", label="B-ESB-E", circ="ch1 loop, ch2 loop, sense", conn="XH6",
         mate="safety-board e-stop header (W31a logic board J15)", park="lead up through its deck hole as the deck goes on", trunk="power board", step=2, sub=3,   # W38a: laid once the logic board is on (it ends over it)
         test="each NC loop < 1 Ω released, open when pressed"),
    # --- torso ---
    *[dict(route=f"{S}-PIT", module=f"{nm.capitalize()} shoulder-pitch cartridge ({_arm_motor("shoulder_pitch")}, {c}1 0x01)", label=f"{S}-PIT-PC {c}1:0x01",
           circ=f"24 V (arm branch) + CAN {c}1", conn="XT30-22", mate="pitch drop on the torso run of the pitch ribbon",
           park="clip on the bracket's inboard face, toward the hub tray", trunk=f"{S} pitch ribbon", step=6, sub=0,
           test="as the wheels") for s, (S, nm, c) in SIDES.items()],
    *[dict(route=f"{S}-PEN", module=f"{nm.capitalize()} pitch encoder (AS5048A, SPI)", label=f"{S}-PEN-S", circ="3V3, GND, CS, CLK, MOSI, MISO",
           conn="GH6", mate="torso node SPI header", park="tied to the bracket's inner wall", trunk="torso node", step=6, sub=0,
           test="angle reads and changes when the shaft turns (bench 3V3)") for s, (S, nm, c) in SIDES.items()],
    dict(route="T-EST", module="Torso e-stop mushroom", label="T-EST-E", circ="ch1 loop, ch2 loop, sense, GND", conn="SM6",
         mate="umbilical torso end SM6", park="tied under the torso top, to the hub tray", trunk="umbilical", step=6, sub=2,
         test="each loop < 1 Ω released, open pressed"),
    dict(route="T-CHL", module="Chest light (LED strip)", label="T-CHL-S", circ="5 V, GND, DIN", conn="SM3", mate="torso node header", park="tray edge",
         trunk="torso node", step=6, sub=2, test="LED test pattern"),
    dict(route="T-SPK", module="Speaker (3 W; not in the CAD)", label="T-SPK-S", circ="speaker + / −", conn="SM2", mate="I²S amplifier on the torso node",
         park="tray edge", trunk="torso node", step=6, sub=0, test="≈ 4 Ω across the SM2"),
    dict(route="T-MIC", module="Mic array (USB; not in the CAD)", label="T-MIC-U", circ="USB 2.0", conn="USBA", mate="powered hub", park="tray edge",
         trunk="hub", step=6, sub=0, test="enumerates on the hub"),
    dict(route="T-PWL", module="Lift pawl solenoid (12 V, on the carriage)", label="T-PWL-P", circ="12 V (switched) + return", conn="SM2",
         mate="12 V distribution on the hub tray", park="pawl box top", trunk="hub tray 12 V", step=6, sub=0, test="coil resistance; pawl lifts at 12 V (bench)"),
    # --- head ---
    dict(route="H-PAN", module="Head pan servo (STS3215, TTL 3 id 1)", label="H-PAN-T", circ="12 V, GND, TTL", conn="STS", mate="head-lead TTL break (SM3) at the mast-cap slot",
         park="beside the pan sleeve", trunk="head lead", step=12, sub=0, test="servo ping on TTL 3"),
    dict(route="H-TLT", module="Head tilt servo (STS3215, TTL 3 id 2)", label="H-TLT-T", circ="12 V, GND, TTL", conn="STS",
         mate="head-lead TTL branch on top of the cross-tube (y 40; W33b: out of its Ø8 hole, the stock lead's plug goes down onto it)",
         park="over the cross-tube, beside its hole", trunk="head lead", step=12, sub=2, test="servo ping on TTL 3"),
    dict(route="H-CAM", module="Head RGB-D camera (Gemini 2, USB 3.0)", label="H-CAM-U", circ="USB 3.0 (flat FPC)", conn="USBC",
         mate="the camera's USB-C on its back face (W33b; the FPC branches off the head lead past the −Y stub)",
         park="behind the camera", trunk="head lead", step=12, sub=4, test="enumerates as SuperSpeed at the Pi (lsusb -t: 5000M)"),
    # --- arms (per side) ---
    *[x for s, (S, nm, c) in SIDES.items() for x in (
        dict(route=f"{S}-ROL", module=f"{nm.capitalize()} shoulder-roll motor (GIM8108-36, {c}1 0x02)", label=f"{S}-ROL-PC {c}1:0x02", circ=f"24 V + CAN {c}1",
             conn="XT30-22", mate="the shoulder ribbon's roll drop (its XT30 socket on the motor's outboard top, in front of the link's bridge)",
             park="on the motor's outboard top, behind the drop's socket", trunk=f"{S} shoulder ribbon", step=7, sub=2, test="as the wheels"),
        dict(route=f"{S}-YAW", module=f"{nm.capitalize()} upper-arm yaw cartridge (GIM6010-8, {c}1 0x03)", label=f"{S}-YAW-PC {c}1:0x03", circ=f"24 V + CAN {c}1",
             conn="XT30-22", mate="shoulder-node XT30 socket (24 V + CAN B1 through the node board)", park="above the shoulder node in the yaw hood's rear bay",
             trunk=f"{S} shoulder node", step=8, sub=5, test="as the wheels"),
        dict(route=f"{S}-YEN", module=f"{nm.capitalize()} yaw encoder (AS5048A)", label=f"{S}-YEN-S", circ="SPI", conn="GH6", mate="shoulder-node header",
             park="above the shoulder node in the yaw hood's rear bay", trunk=f"{S} shoulder node", step=8, sub=3, test="angle reads"),
        dict(route=f"{S}-SND", module=f"{nm.capitalize()} shoulder node feed (B1 tap of the {S} shoulder ribbon to the node: RP2040, {c}1 end, 0x30)",
             label=f"{S}-SND-PC {c}1:0x30", circ=f"24 V + CAN {c}1 (bus end: 120 Ω on; the yaw cartridge's feed goes through the node board)",
             conn="XT30-22", mate="shoulder-node input XT30 (the node on the band's shelf in the yaw hood's rear bay)",
             park="above the shoulder node in the yaw hood's rear bay", trunk=f"{S} shoulder ribbon", step=8, sub=2,
             test="120 Ω across H–L (terminator on)"),
        dict(route=f"{S}-REN", module=f"{nm.capitalize()} roll encoder (AS5048A PWM)", label=f"{S}-REN-S", circ="PWM (3V3 from an LDO on the 24 V pair)", conn="solder",
             mate="one core of the shoulder ribbon (28 AWG) at the roll ring", park="groove on the ring's outer face", trunk=f"{S} shoulder ribbon", step=9, sub=0,
             test="PWM duty changes with roll (scope)"),
        dict(route=f"{S}-ELB", module=f"{nm.capitalize()} elbow cartridge ({_arm_motor("elbow")}, {c}2 0x04)", label=f"{S}-ELB-PC {c}2:0x04", circ=f"24 V + CAN {c}2",
             conn="XT30-22", mate="elbow-node XT30 socket (node on the housing's top edge, −Y side, in the bay cover's pod)", park="in the pod, short of the node board",
             trunk=f"{S} elbow node",
             step=10, sub=5, test="as the wheels"),
        dict(route=f"{S}-EEN", module=f"{nm.capitalize()} elbow encoder (AS5048A)", label=f"{S}-EEN-S", circ="SPI", conn="GH6", mate="elbow-node header (+X face)",
             park="in the pod, short of the node board", trunk=f"{S} elbow node", step=10, sub=5, test="angle reads"),
        dict(route=f"{S}-WRP", module=f"{nm.capitalize()} wrist-pitch motor (DM-J4310, {c}2 0x05, bus end)", label=f"{S}-WRP-PC {c}2:0x05", circ=f"24 V + CAN {c}2 (120 Ω in the plug)",
             conn="XT30-22", mate="forearm-ribbon tail socket beside the wrist can's +X side", park="above its socket beside the can, under the wrist cover",
             trunk=f"{S} forearm ribbon", step=11, sub=1,
             test="120 Ω across H–L at the plug"),
        # W33a (guide v5 harness sweep): the hand leads plug where a Ø20 finger reaches them. WRR: out of the palm's +Y wall into
        # the ribbon's TTL tail in front of the palm; GRP / TOF / TAC: plugged (or soldered) at their part on the bench, laid in
        # their own lanes and plugged down into the ribbon's breakout bay behind the palm; CAM: the ribbon's USB tail into the
        # camera's back (rnd/parts/gripper_rack.py HARNESS_R1, harness_cad.py rack1 routes).
        dict(route=f"{S}-WRR", module=f"{nm.capitalize()} wrist-roll servo (STS3215, TTL id 1)", label=f"{S}-WRR-T", circ="12 V, GND, TTL", conn="STS",
             mate="hand ribbon's TTL tail, in front of the palm's +Y face", park="service loop in front of the palm's +Y face",
             trunk=f"{S} hand ribbon", step=11, sub=2, test="servo ping"),
        dict(route=f"{S}-GRP", module=f"{nm.capitalize()} gripper servo (STS3215, TTL id 2)", label=f"{S}-GRP-T", circ="12 V, GND, TTL", conn="STS",
             mate="hand ribbon's breakout bay, STS socket (TTL daisy chain)", park="service loop over the breakout bay (the servo end plugged on the bench)",
             trunk=f"{S} hand ribbon", step=11, sub=3, test="servo ping"),
        dict(route=f"{S}-TOF", module=f"{nm.capitalize()} palm ToF (VL53L4CD)", label=f"{S}-TOF-S", circ="I²C (Qwiic)", conn="SH4", mate="hand ribbon's breakout bay, Qwiic socket 1",
             park="service loop over the breakout bay (the board end plugged on the bench)", trunk=f"{S} hand ribbon", step=11, sub=3, test="I²C scan 0x29"),
        dict(route=f"{S}-TAC", module=f"{nm.capitalize()} fingertip tactile pads (2 × MLX90393)", label=f"{S}-TAC-S", circ="I²C (Qwiic chain)", conn="SH4",
             mate="hand ribbon's breakout bay, Qwiic socket 2", park="service loop over the breakout bay (soldered to the pad board)", trunk=f"{S} hand ribbon",
             step=11, sub=3, test="I²C scan 0x0C / 0x0D"),
        dict(route=f"{S}-CAM", module=f"{nm.capitalize()} wrist camera (OV9281 USB UVC board, W25b)", label=f"{S}-CAM-U", circ="USB 2.0 (UVC)", conn="USB4",
             mate="camera board's USB header (the lead is the hand ribbon's USB tail)", park="over the camera's back", trunk=f"{S} hand ribbon",
             step=11, sub=3, test="camera enumerates as UVC; 60 fps stream"),
    )],
]


def route_paths():
    """W40b: the build guide's words for the lead paths W37a drew for the D20 pitch / elbow cans (GIM8108-8), keyed by route
    id. Each path gets its own pre-wire / lay sub-step in the guide (rnd/video/web_assembly.py), so the fitter sees where the
    lead must go, not only that it is routed. Empty when neither joint is on the D20 motor."""
    from .parts import arm, cartridge_m as cm, shoulder
    out = {}
    if shoulder.MOT is cm.MOTOR_8108:
        for S in ("L", "R"):
            out[f"{S}-PIT"] = ("The pitch lead leaves the D20 can's inboard face (the 8108 can stands 10 mm further in than the 6010) "
                               "and drops straight onto the hub board's outer row; keep it flat against the can face, clear of the board's other plugs.")
            out[f"{S}-PEN"] = ("The pitch encoder lead comes off the bracket top and down outside the can, 4 mm inboard of its face, "
                               "to the hub board's outer row.")
        gap = "the 3.6 mm gap between the carriage's side face and the {} D20 pitch can's rear face"
        out["U-UMB"] = (f"From the shoulder tie's window the umbilical drops flat into {gap.format('left')}, then turns in over "
                        "the hub board to its socket.")
        out["H-LIFT"] = (f"At the torso end the head lead leaves the hub board and drops flat into "
                         f"{gap.format('right')}, out through the shoulder tie's window.")
        out["T-PWL"] = (f"The pawl lead comes through the shoulder tie's window into {gap.format('left')} beside the umbilical, "
                        "at least 20 mm above it, then over the hub board's outer row to its socket.")
    if getattr(arm, "D20", False):
        for S in ("L", "R"):
            for rid in (f"{S}-ELB", f"{S}-EEN"):
                out[rid] = ("The elbow motor and encoder leads run up the 4 mm gap between the D20 can's rear face and the bay dome's end "
                            "wall, inside the dome's screw bosses, then turn out past the can's top into the pod; the motor lead is not "
                            "tied in the gap (no room for a tie), only at the turn out of it.")
            out[f"{S}-TRK-E"] = ("The elbow-node lead leaves the pod through the slot in the node fence, runs over the housing top on its "
                                 "centre line and goes into the neck tube at its bottom end.")
            out[f"{S}-TRK-A"] = ("Under the housing top the arm ribbon lies flat over cassette plates A and B, in the channel cut for it.")
    return out

# Trunks (pre-made, plugged at hook-up). route ids; where each end lands; the hook-up step / sub-step it happens at.
TRUNKS = [
    dict(routes=["B-RING"], name="Base ring trunk", label="B-RNG", ends="power board (W31a: J20 / J21 VBUS_B lugs in the strip, fitted from inboard under the w270 hanger; CAN A + logic) → drops: 4 × XT30(2+2) wheels, XT30(2+2) lift (up through the deck), "
         "SM4 BMS, SM4 lidar (up through the deck), SM4 base node (end)", step=2, sub=2, when="laid and plugged in the base hook-up, before the deck goes on (the base is closed after it)"),
    dict(routes=["B-PLUG"], name="Power board → mast-foot plug", label="B-PLG", ends="power board (2 × M5 rings arm feeds, VH2 12 V-input, VH2 logic, XH6 e-stop/safety) → "
         "plug housing: 3 × XT60 + 14-pin pogo", step=1, sub=1, when="laid from the power board once the wheel cartridges are in; its plug end is pushed up through the deck pass-through and seated in the plug housing at step 4 (coupling)"),
    dict(routes=["U-UMB"], name="Lift umbilical (flat ribbon, rolling loop on the duct's +Y face)", label="U-UMB",
         ends="mast-foot plug (upper half: 3 × XT60 + 14-pin pogo) → hub tray: 2 × XT60 (arm feeds), 2 × XT30 (12 V-converter input, logic 24 V), SM4 CAN A, SM6 e-stop + safety, SM4 lidar UART",
         step=4, sub=4, when="feed, fold former and fixed run taped on the belt duct when the duct is clipped on; torso end through the back-wall slot at step 6; both ends plugged in the hook-ups (13, 14)"),
    dict(routes=["H-LIFT", "H-NECK"], name="Head lead (flat ribbon, rolling loop on the duct's −Y face, pan loop, neck)", label="H-LED",
         ends="hub tray: SM4 (logic 24 V, CAN A), SM3 (12 V, GND, TTL 3), USB-A (FPC) → head: SM4 face screen (CAN A end, 120 Ω), USB-C camera, STS tilt + pan",
         step=12, sub=1, when="threaded through the neck bar and the −Y pivot stub with the yoke; fixed run taped on the duct; torso end plugged in hook-up 14"),
    *[dict(routes=[f"{S}-TRK-T", f"{S}-TRK-P"], name=f"{S} pitch ribbon (torso run + pitch clock spring + plug torso half)", label=f"{S}-RBP",
           ends=f"hub tray: XT60 (arm 24 V from the umbilical), 2 × GH4 (CAN {c}1, {c}2 adapters), USB-A (hub) → detach plug torso half (XT60 + 10-pin pogo); pitch drop XT30(2+2)",
           step=5, sub=2, when="spiral wound into the pitch ring with the outer wall, plug torso half seated in the hub at sub-step 3; torso run tied over the bracket top; torso end plugged in hook-up 14")
      for s, (S, nm, c) in SIDES.items()],
    *[dict(routes=[f"{S}-TRK-R", f"{S}-TRK-Y", f"{S}-TRK-A"], name=f"{S} shoulder ribbon (plug arm half → roll + yaw clock springs → elbow node)", label=f"{S}-RBS",
           ends=f"detach plug arm half → drops: roll XT30(2+2), yaw XT30(2+2), shoulder node SM4 (B1 end) → elbow node (24 V, CAN {c}2, USB through)", step=7, sub=0,
           when="arm half in the ferrule at step 7, yaw spiral at step 8, roll spiral at step 9; drops plugged as each motor goes in")
      for s, (S, nm, c) in SIDES.items()],
    *[dict(routes=[f"{S}-TRK-RD"], name=f"{S} shoulder ribbon, roll drop (the T in the link channel → the roll motor's socket)", label=f"{S}-RBS-R",
           ends="shoulder ribbon T in the roll-link channel → XT30(2+2) socket on the roll motor's outboard top", step=7, sub=2,
           when="fed up the link's bridge channel once the motor is in (W33c), the roll motor's pigtail plugs into it at once")
      for s, (S, nm, c) in SIDES.items()],
    *[dict(routes=[f"{S}-TRK-E"], name=f"{S} elbow-node lead (node in the bay cover's pod ↔ the arm ribbon in the neck)", label=f"{S}-RBE",
           ends=f"elbow node (24 V + CAN {c}2 in, 12 V / TTL + I²C out) ↔ the arm ribbon's tap at the neck tube's bottom", step=8, sub=4,
           when="laid with the shoulder ribbon (W33c: the node clips on the housing's top edge, −Y side)")
      for s, (S, nm, c) in SIDES.items()],
    *[dict(routes=[f"{S}-TRK-F"], name=f"{S} forearm ribbon (elbow node → elbow clock spring → CF tube → wrist)", label=f"{S}-RBF",
           ends="elbow node → drops: DM-J4310 XT30(2+2) (B2 end), CSI bridge (USB) → hand ribbon", step=9, sub=1, when="spiral wound into the elbow cassette; the tube run is threaded through the CF tube at step 11")
      for s, (S, nm, c) in SIDES.items()],
    *[dict(routes=[f"{S}-TRK-D"], name=f"{S} forearm ribbon, DM-J4310 drop (bridge tap → the wrist-pitch plug's socket)", label=f"{S}-RBF-D",
           ends="forearm ribbon tap at the CSI bridge → XT30(2+2) socket beside the wrist can's +X side", step=11, sub=1,
           when="dressed round the can once it is in (W33c), the wrist-pitch pigtail plugs into it at once")
      for s, (S, nm, c) in SIDES.items()],
    *[dict(routes=[f"{S}-TRK-W"], name=f"{S} hand ribbon (bridge → wrist clock springs → gripper)", label=f"{S}-RBH",
           ends="CSI bridge + elbow node's 12 V/TTL and I²C → wrist-roll servo, gripper servo, Qwiic chain (ToF, 2 tactile), camera FFC", step=11, sub=2,
           when="with the hand (step 11)") for s, (S, nm, c) in SIDES.items()],
]


TRUNK_CONN = [("{S}-TRK-P", "b", "DETACH", "{S}-DET torso half (XT60 + 10-pin pogo)"), ("{S}-TRK-R", "a", "DETACH", "{S}-DET arm half"),
              ("U-UMB", "a", "PLUGUP", "U-PLG upper half"), ("U-UMB", "b", "XT60", "U-UMB tray end (2 × XT60, 2 × XT30, SM4, SM6, SM4)"),
              ("H-LIFT", "a", "SM4", "H-LED tray end (SM4, SM3, USB)"), ("H-NECK", "b", "SM4", "H-LED screen end (CAN A end, 120 Ω)"),
              ("{S}-TRK-T", "a", "XT60", "{S}-RBP tray end (XT60, 2 × GH4, USB-A)"), ("B-RING", "a", "VH2", "B-RNG power-board end"),
              ("B-PLUG", "b", "PLUGUP", "B-PLG plug housing (base half)")]


def plug_at(pt):
    """When a pigtail is mated with its trunk: in the zone's hook-up, or at its own step where the next sub-step encloses
    the joint (the arm ribbon is already in place there)."""
    r = pt["route"]
    own = {"ROL": (7, "at once (the motor is in; the plug sits on its outboard top, open: the front collar slides on under it)"),
           "YAW": (8, "before sub-step 6 (the yaw hood)"), "YEN": (8, "at once (on the bench: the node is on the band's shelf, the hood's rear bay open)"),
           "SND": (8, "at once (on the bench: the node is on the band's shelf, the hood's rear bay open)"),
           "REN": (9, "soldered into the ribbon's spare core at once"), "WRR": (11, "at once (the palm closes)"), "WRP": (11, "at once (the forearm is open; the wrist covers close over it)"),
           "ELB": (10, "at once (the elbow bay is open; the bay cover's pod closes over the node)"), "EEN": (10, "at once (the elbow bay is open)"), "GRP": (11, "at once (the gripper closes)"),
           "TOF": (11, "at once"), "TAC": (11, "at once"), "CAM": (11, "at once"), "H-TLT": (12, "with the head shell halves (sub-step 3)"),
           "H-CAM": (12, "at sub-step 4 (face and camera)")}
    key = r if r.startswith("H-") else r.split("-", 1)[1] if r[:2] in ("L-", "R-") else ""
    if key in own:
        st, w = own[key]
        return dict(step=st, title=GUIDE[st], when=f"step {st}, {w}")
    if r == "B-LIFT":                  # W33b: its deck-top drop is up through the deck since the base hook-up; plugged as the lead is laid
        return dict(step=4, title=GUIDE[4], when="step 4, at once (the deck-top drop is already up through its hole; the lift cover's "
                                                 "plug pocket closes over the pair at the covers step)")
    if r == "B-LDR":
        return dict(step=13, title=GUIDE[13], when="hook-up 13 (lift, lidar, coupling, umbilical)")
    if r == "B-CLF2":                  # W38a: laid over the logic board once it is on
        return dict(step=2, title=GUIDE[2], when="step 2, at once (laid over the logic board once it is on; plugged into the base node as it is laid)")
    if r == "B-ESB":                   # W38a: J15 is on the W31a logic board: plugged once the board is on, before the chassis plate (hx 30)
        return dict(step=2, title=GUIDE[2], when="step 2, before sub-step 30 (the chassis plate: the logic board is on, its J15 header open)")
    if r.startswith("B-"):
        return dict(step=2, title=GUIDE[2], when="base hook-up, before the logic board (step 2, before sub-step 3)")
    return dict(step=14, title=GUIDE[14], when="hook-up 14 (torso, head and arms)")


def _expand(route):
    return [route.replace("{S}", S) for S in ("L", "R")] if "{S}" in route else [route]


def cad_results():
    p = DOCS / "harness_cad.json"
    return json.loads(p.read_text()) if p.exists() else None


SPIRAL_S = {"pitch": 0.80, "roll": 0.25, "yaw": 0.75, "elbow": 0.60, "wrist": 1.10, "wroll": 0.35}   # ribbon in each cassette (m), JOINTS / proposals
WASTE, TERM = 0.10, 0.03      # cut-length allowance, + per end for stripping / termination (m)


def guide_export(R, routes, hc):
    """Pigtails, trunks, connectors, ties and hook-up actions keyed to the build guide's steps (docs/rnd/harness_guide.json)."""
    import numpy as np
    byid = {rt.id: rt for rt in routes}
    out = dict(meta=dict(generated_by="python -m rnd.parts.harness_cad (rnd/harness.py guide_export)", guide="rnd/video/web_steps.json (step titles; sub = index of the sub-step the action follows)",
                         frame="robot coordinates (mm, z up) at lift 0.75 m and the guide's default arm poses (rnd/video/web_export_cad.py POSES)",
                         labels="<zone>-<module>-<circuits> (+ bus:CAN id on motors); same text on both halves; band colour by bus (rnd/harness.py)"),
               pigtails=[], trunks=[], connectors=[], ties=[], hookup=[], spirals=[])
    seen_conn = set()
    paths = route_paths()                                          # W40b: D20 lead paths, each its own guide sub-step

    def geom(rt, runs=False):
        """Centreline, labels and the guide's decimated points (the clock-spring crossings left out: the spiral is drawn).
        runs=True: the points as separate runs on either side of each crossing (v5: one polyline drew a straight chord across
        the cassette, through the parts round it)."""
        C, lab, radii = rt.centreline(R.F)
        keep = np.array([not l.startswith("x:spring") for l in lab])
        step = max(1, int(6.0 / hc.STEP))
        out = []
        i = 0
        while i < len(C):
            if not keep[i]:
                i += 1
                continue
            j = i
            while j + 1 < len(C) and keep[j + 1]:
                j += 1
            run = C[i:j + 1]
            dec = np.vstack([run[::step], run[-1:]]) if len(run) > 1 else run
            out.append([[round(float(v), 1) for v in p] for p in dec])
            i = j + 1
        if runs:
            return C, lab, out
        return C, lab, [p for r in out for p in r]

    def on_line(C, p):
        """A tie point on the drawn (filleted) centreline C nearest the route's corner p, and the lead's direction there: a
        tie at the polyline corner itself floats off the lead by up to r (1 / cos(θ/2) − 1) at a filleted bend."""
        k = int(np.argmin(np.linalg.norm(C - np.asarray(p, float), axis=1)))
        d = C[min(k + 1, len(C) - 1)] - C[max(k - 1, 0)]
        return C[k], d / (np.linalg.norm(d) + 1e-9)

    def conn(cid, rt, ctype, end="b", label=""):
        if (cid, end) in seen_conn or ctype not in CONNECTORS:
            return None
        seen_conn.add((cid, end))
        C, lab, radii = rt.centreline(R.F)
        p, q = (C[-1], C[-4]) if end == "b" else (C[0], C[3])
        if ctype in POCKETED:                  # W33b: a plug half in its pocket is coaxial with it (the route's end segment), not with the
            P = rt.polyline(R.F)               # filleted bend before it (the torso half sat 11° off the hub bore, into the tie nuts)
            q = P[-2] if end == "b" else P[1]
        ax = (p - q) / (np.linalg.norm(p - q) + 1e-9)
        dims = list(CONNECTORS[ctype][1])
        # v5 (guide harness check): a connector body ends AT its route's end (its front face there, the lead entering its rear),
        # so it sits on the checked route instead of past it, inside whatever the route ends against. The plug halves that sit
        # in pockets cut for them (DETACH in the ferrule / pitch hub, PLUGUP in the coupling) keep the pocket placement.
        c0 = p + ax * dims[0] / 2 if ctype in POCKETED else p - ax * dims[0] / 2
        item = dict(id=cid, type=ctype, label=label, dims=dims, pos=[round(float(v), 1) for v in c0], axis=[round(float(v), 4) for v in ax])
        out["connectors"].append(item)
        return item

    for pt in PIGTAILS:
        rt = byid.get(pt["route"])
        if rt is None:
            continue
        C, lab, pts = geom(rt)
        L = hc.length(C) / 1000
        cut = round(L * (1 + WASTE) + 2 * TERM, 3)
        c = conn(pt["route"], rt, pt["conn"].split(" ")[0], "b", pt["label"])
        out["pigtails"].append(dict(id=pt["route"], label=pt["label"], module=pt["module"], circuits=pt["circ"], wires=rt.cable,
                                    length_cad_m=round(L, 3), cut_length_m=cut, connector=pt["conn"], mates=pt["mate"], park=pt["park"],
                                    trunk=pt["trunk"], prewire=dict(step=pt["step"], title=GUIDE[pt["step"]], after_sub=pt["sub"]), plug=plug_at(pt),
                                    test=pt["test"], route=pts, radius=round(rt.r, 2), connector_body=c, skip=list(rt.skip),
                                    **({"path": paths[pt["route"]]} if pt["route"] in paths else {})))
        for i in range(1, len(rt.pts) - 1):
            if i - 1 in rt.flexset and i in rt.flexset:
                continue
            P = rt.polyline(R.F)
            a = P[i + 1] - P[i - 1]
            q, a = on_line(C, P[i])                              # v5: on the filleted lead, not the polyline corner
            out["ties"].append(dict(route=rt.id, pos=[round(float(v), 1) for v in q], axis=[round(float(v), 4) for v in a], r=round(rt.r + 0.3, 2)))
    for rid, end, ctype, lab in TRUNK_CONN:                        # trunk-end connector bodies
        for r_ in _expand(rid):
            if r_ in byid:
                conn(f"{r_}:{end}", byid[r_], ctype, end, lab.replace("{S}", r_[0]))
    for tr in TRUNKS:
        segs, Ltot = [], 0.0
        for rid in tr["routes"]:
            rt = byid[rid]
            C, lab, runs = geom(rt, runs=True)
            pts = [p for r in runs for p in r]
            Ltot += hc.length(C) / 1000 + sum(SPIRAL_S.get(x.split(":")[-1], 0.0) for x in set(rt.cross.values()) if x.startswith("spring"))
            segs.append(dict(route=rid, points=pts, radius=round(rt.r, 2), crossings=sorted(set(rt.cross.values())), wires=rt.cable, skip=list(rt.skip),
                             **({"path": paths[rid]} if rid in paths else {}),
                             runs=runs if len(runs) > 1 else None))
            P = rt.polyline(R.F)
            for i in range(1, len(rt.pts) - 1):
                if (i - 1 in rt.flexset and i in rt.flexset) or (i - 1) in rt.cross or i in rt.cross:
                    continue
                a = P[i + 1] - P[i - 1]
                q, a = on_line(C, P[i])
                out["ties"].append(dict(route=rid, pos=[round(float(v), 1) for v in q], axis=[round(float(v), 4) for v in a], r=round(rt.r + 0.3, 2)))
        out["trunks"].append(dict(id=tr["label"], name=tr["name"], length_m=round(Ltot, 3), cut_length_m=round(Ltot * (1 + WASTE) + 2 * TERM, 3), ends=tr["ends"],
                                  fitted=dict(step=tr["step"], title=GUIDE[tr["step"]], after_sub=tr["sub"], when=tr["when"]), segments=segs))
    for j in hc.SPRINGS:
        for s in ("l", "r"):
            fr, o, ax, ri, ro, c = hc.SPRINGS[j]
            sp = hc.spiral_points(R.F, j, s)[::4]
            out["spirals"].append(dict(joint=j, side=s, frame=f"{s}.{fr}", r_in=ri, r_out=ro, ribbon_m=SPIRAL_S[j], stl="rnd/out/web/harness/clock_springs.stl",
                                       t=2.3, points=[[round(float(v), 1) for v in p] for p in sp]))   # v5: the guide sweeps it
    out["hookup"] = HOOKUP
    return out


# Features the CAD harness needs that are not a route crossing (the crossings come from harness_cad.json): owner file,
# part, what, where, why.
MANUAL_FEATURES = [
    ("rnd/parts/base.py", "torque hangers (4)", "15 × 8 mm tab with 2 tie slots reaching r 60 mm at z 140 (the base ring's tie points)",
     "inboard face of each hanger's deck flange", "the base ring is laid and plugged before the deck closes the base"),
    ("rnd/parts/base.py", "coupling / plug", "14-pin pogo block instead of 12 (+ LIDAR_TX, LIDAR_RX) and a pocket for the plug's upper half in the coupling's front wall",
     "x −30 … −10, |y| ≤ 22, z 155 … 195", "the lidar's data had no path across the coupling (electrical.md pin list)"),
    ("rnd/parts/upper.py", "hub tray (new printed tray)", "≈ 58 × 96 × 70 mm tray: torso node, 5 USB-CAN adapters, powered USB 3 hub, 12 V 10 A DC-DC, the umbilical / ribbon "
     "terminations", "x −14 … 44, |y| ≤ 48, z lift − 35 … + 35 (between the pitch cans, in front of the carriage)", "the e-tray (60 × 150) is full with the Pi and the 5 V DC-DC"),
    ("rnd/parts/upper.py", "torso back wall", "2 × 12 × 30 mm ribbon slots at y ±(45 … 55), z lift − 40 … − 10", "x −100", "umbilical (+y) and head lead (−y) into the torso"),
    ("rnd/parts/covers.py", "spine pod", "side walls out from |y| 55 to 63; floor slots 32 × 6 at y ±(55 … 61); duct hole +4 mm on ±y; clips for the moving runs on the inner side walls",
     "x −153 … −98", "the rolling loops' moving runs ride the pod walls (R 19.4 / 23.4 mm)"),
    ("rnd/parts/covers.py", "belt duct", "fold former (r 6 half-round, printed) at z 660 on the +y face; tape lands on ±y faces", "x −148 … −121",
     "the umbilical's fixed run and the head lead's fixed run are taped to the duct (static)"),
    ("rnd/parts/arm.py", "elbow clock-spring cassette", "annulus r 35 … 52 × 17.5 mm on the +Y side of the elbow (not in the CAD; harness.py's r 22 … 50 overlaps the Ø66 elbow shaft)",
     "elbow axis, between the +Y seat cap and the forearm's elbow end", "the ribbon below the elbow node is 16 mm wide (12 V/TTL and the I²C pair join it)"),
    ("rnd/parts/hand.py", "wrist-pitch clock-spring cassette", "annulus r 31 … 46 × 24 mm round the DM-J4310 can at its output end, ribbon 1.1 m (harness.py's r 16 … 30 cannot "
     "exist: the J4310 is Ø57 with no through-bore); rotating face bonded to the palm boss", "wrist axis",
     "carries the CSI FFC (16 mm), 12 V/TTL and the Qwiic pair: 22.8 mm wide, 1.3 mm thick → 316° packed vs 264° needed"),
    ("rnd/parts/hand.py", "wrist-roll clock-spring cassette + wrist camera on the palm", "annulus r 12 … 24 × 8 mm under the servo round the dog; the camera moves to the palm "
     "(hand frame, before the roll)", "z −84 … −71 (hand frame)", "a 16 mm FFC cannot wind under the servo; with the camera on the palm only the gripper servo and the Qwiic pair (6.8 mm) cross the roll"),
    ("rnd/parts/arm.py / covers.py", "CSI bridge mount", "25 × 25 mm board pocket on the wrist can's rear (+Y) end and 3 mm relief in the wrist covers", "forearm frame (0, 96, −300)", "D12 bridge"),
    ("sw/config/can_map.yaml (sw owner)", "B2 / C2 termination", "termination: [adapter, wpitch] (was [adapter, elbow_node]): the DM-J4310 is the far end of the bus",
     "–", "the elbow node sits mid-bus in the neck tube"),
    ("sw/config/can_map.yaml (sw owner)", "pitch encoder", "pitch AS5048A read by the torso node (it is on the torso side of the detach plug); the shoulder node reads roll (PWM) + yaw",
     "–", "SPI cannot cross the detach plug or the shoulder clock springs"),
    ("docs/rnd/electrical.md (electrical owner)", "motor drops", "XT30(2+2) (24 V + CAN H/L in one plug, 15 A) instead of 2-pin VH + 4-pin GH: the GIM6010's 9.3 A stall is 1.07× a VH's 10 A",
     "–", "one connector per motor, cheaper"),
]

# Final hook-up (the guide's two wiring steps become these, plus the base hook-up before the deck closes the base)
HOOKUP = [
    # W38a: split round the W31a logic board (the guide's logic-board sub is this hook-up's anchor, hx 3): everything under the
    # logic board first (the J24–J27 solenoid header, the stud lugs J3, J5, J6, J7–J10, J11 / J12, J22, the strip's J2, J4, J20 / J21,
    # J23); the logic board's top-edge headers J13–J18 (B-ESB → J15, K1 coil → J13, TH1 → J17) and the ribbon's J31 after it
    dict(step=2, title=GUIDE[2], before_sub=3, name="Base hook-up (before the logic board)", actions=[
        "Lay the base ring trunk (B-RNG) on its 4 torque-hanger tabs at r 60 mm, z 140 mm; lug its power-board end onto J20 / J21 in the strip "
        "from inboard (under the w270 hanger); tie at each tab and at the power board",
        "Plug the 4 wheel pigtails (B-W000 … B-W270, XT30(2+2)), the BMS (B-BMS, SM4), the base node (B-BND, SM4, ring end), the solenoid (B-CST, VH2 on J24–J27 under the logic board's place)",
        "Pass the lift drop and the lidar drop up through their deck holes; leave them parked on the deck top",
        "Lay the plug bundle (B-PLG) from its J11 / J12 lugs to the deck pass-through; lug the 10 AWG chassis leads under the logic board's place "
        "(J3, J5, J6, J7–J10, J22) and on the strip (J2, J4, J23); the dock lead (B-DCK) onto F1's input stud; seat the pack's XT90 pair (B-BAT) "
        "on the battery tray's +y wall (its halves are mated last, after the tests)"],
     tests=["Continuity of every drop pin to its power-board header (DMM, pack un-mated)",
            "VBUS_B pair: no short (> 10 kΩ with the drives' caps discharged), + to every drop's + pin",
            "CAN A: H–L = 120 Ω at the plug end (node terminator on, the far end not yet connected)",
            "Mate the XT90 last; the e-stop pressed; check the BMS on CAN A with the bench adapter"]),
    dict(step=13, title=GUIDE[13], name="Hook-up: lift, lidar, coupling, umbilical", actions=[
        "Lidar (B-LDR, SM4) onto its drop (the lift pigtail B-LFT went onto its deck-top drop at step 4, as it was laid)",
        "Seat the umbilical's upper plug half in the coupling (3 × XT60 + 14-pin pogo, blind-mate under the cam lever)",
        "Dress the umbilical on the belt duct's +Y face (feed + fold former at z 660 + fixed run), its U below the spine pod"],
     tests=["Lift the torso through its full stroke by hand (pawl held): the U rolls without touching the lift cover or the pod",
            "At the hub tray end: each XT60 to its arm fuse, logic 24 V present with the e-stop pressed, CAN A H–L = 120 Ω (base end only)"]),
    dict(step=14, title=GUIDE[14], name="Hook-up: torso, head and arms", actions=[
        "Hub tray: umbilical torso end (2 × XT60 → the pitch ribbons, XT30 → 12 V converter, XT30 → 5 V converter, SM4 CAN A → adapter T, SM6 → e-stop + safety, SM4 → lidar adapter)",
        "Head lead: SM4 / SM3 / FPC at the tray; torso e-stop (T-EST), pawl (T-PWL), chest light, speaker, mic, pitch encoders (L/R-PEN → torso node)",
        "Each pitch ribbon: XT60 to its arm feed, GH4 × 2 to its two USB-CAN adapters, USB-A to the hub; pitch pigtail (L/R-PIT) onto its drop",
        "Close the arm's V-band: the detach plug mates (XT60 + 10-pin pogo)"],
     tests=["CAN termination with power off: A, B1, B2, C1, C2 each read 60 Ω H–L (two 120 Ω ends)",
            "Polarity: + at every XT30(2+2) drop before the motor is plugged (bench 24 V through a 1 A fuse)",
            "Power-up through the e-stop chain (sw/bringup.py): every CAN id answers, servos ping, cameras and the lidar enumerate"])]


# ---- W24c BOM: wire by gauge and length from the CAD routes, connectors by count, ties, sleeving, labels -----------------
CONN_COUNT = {"XT90": (1, "battery ↔ power board"), "XT60": (7, "3 coupling + 2 arm feeds at the hub tray + 2 arm detach plugs"),
              "XT30-22": (15, "one per GIM / DM motor: 4 wheels, lift, 2 × (pitch, roll, yaw, elbow, wrist pitch)"),
              "XT30": (2, "hub tray: 12 V-converter input, logic 24 V"), "SM2": (3, "speaker, pawl solenoid, spare"),
              "SM3": (4, "chest light, light ring, head TTL break, tilt branch"),
              "SM4": (11, "BMS, base node, lidar (2), umbilical CAN A, head lead (2), 2 shoulder nodes, 2 elbow nodes"),
              "SM6": (2, "torso e-stop ↔ umbilical, umbilical safety signals"), "VH2": (5, "power board: VBUS_B ring, 12 V-input, logic, solenoid, dock"),
              "XH2": (1, "dock ID at the base node"), "XH4": (1, "ring CAN A + logic at the power board"), "XH6": (2, "e-stop / safety at the safety board, base mushroom"),
              "GH4": (5, "USB-CAN adapters A, B1, B2, C1, C2"), "GH5": (4, "cliff ToF"), "GH6": (6, "pitch, yaw, elbow encoders × 2"),
              "RING": (4, "arm-feed studs on the power board"), "POGO14": (1, "12 → 14-pin coupling block (+ lidar UART)")}
SUNDRY = [  # (item, qty, unit $, need)
    ("Solder sleeves (T-splices for the trunk drops)", 56, 0.06, "base ring and arm-ribbon drops (24 V + CAN at each)"),
    ("120 Ω 0.25 W resistors (bus ends without an on-board terminator)", 3, 0.02, "B2 / C2 ends in the DM-J4310 plugs, head screen if it has none"),
    ("White write-on heat-shrink 6 mm, labels (2 m)", 1, 4.0, "label on both halves of every connector (≈ 140 labels)"),
    ("Coloured heat-shrink bands 6 mm assortment", 1, 3.0, "bus colour bands"),
    ("Braided PET sleeving Ø6 (m)", 1.2, 0.45, "base plug bundle, torso runs (abrasion at the bracket top)"),
    ("PET carrier + PTFE tape for the two lift ribbons (m)", 3.0, 1.0, "umbilical and head lead rolling loops (the arm cassettes' tape is in the ribbon-stock line)"),
    ("6-pin 0.5 mm FFC adapter board (ZIF), ESTIMATE", 2, 0.40, "W49a: the wrist camera's USB FFC at the tool (camera 4-pin 1.25 mm header lead), one a hand; "
     "the forearm end is a solder splice to the slim USB"),
]
EXISTING_LINES = {"Connectors (Neon #2 F10): XT90, 5 × XT60, pogo blocks, JST-GH/VH, wire": 62.0,
                  "Lift umbilical: drag chain 15 × 30 R 50 + wires": 30.0, "Clock-spring ribbon stock": 40.0}
POGO_IN_LINE = 24.0          # ESTIMATE: the 3 pogo blocks' share of the $62 connector line (kept: not re-bought here)


def harness_bom(cad, guide):
    tot = {}
    for rid, row in cad["routes"].items():
        L = row["length_mm"] / 1000 + sum(SPIRAL_S.get(x.split("|")[0].split(":")[-1], 0.0) for x in row["crossings"] if x.startswith("spring"))
        for k, n in row["wires"].items():
            tot[k] = tot.get(k, 0.0) + n * (L * (1 + WASTE) + 2 * TERM)
    rows = []
    for k, m in sorted(tot.items(), key=lambda kv: -kv[1]):
        d, od, kind, usd = WIRES[k]
        m = math.ceil(m * 10) / 10
        rows.append(("wire", d, f"{m:.1f} m", round(m * usd, 2), "routes in harness_cad.json × (1 + 10 %) + 30 mm per end"))
    for c, (n, need) in CONN_COUNT.items():
        rows.append(("connector", CONNECTORS[c][0], f"{n} pairs", round(n * CONNECTORS[c][3], 2), need))
    n_ties = math.ceil(len(guide["ties"]) * 1.3)
    rows.append(("ties", "Nylon cable ties 2.5 × 100 mm", f"{n_ties}", round(n_ties * 0.02, 2), "every tie point in harness_guide.json + 30 %"))
    rows.append(("ties", "Printed tie bars / clips / saddles / fold former", "≈ 40", 0.0, "PETG, printed with the parts ($0)"))
    for it, q, u, need in SUNDRY:
        rows.append(("sundry", it, f"{q}", round(q * u, 2), need))
    total = sum(r[3] for r in rows)
    return rows, total


def w24c_lines():
    cad = cad_results()
    L = ["", "## Harness as built (W24c, 2026-11-28)", "",
         "Every powered module gets its **pigtail** (lead + labelled connector) when it is assembled; **pre-made trunks** then plug into the "
         "parked connectors in the hook-up steps. Geometry and checks: `python -m rnd.parts.harness_cad` (swept tubes along the CAD, "
         "connector bodies, ties, clock-spring spirals; docs/rnd/harness_cad.json, rnd/out/web/harness/*.stl); build sequence: "
         "[harness_build.md](harness_build.md); guide export: docs/rnd/harness_guide.json.", ""]
    if not cad:
        return L + ["(run `python -m rnd.parts.harness_cad` first)"]
    guide = json.loads((DOCS / "harness_guide.json").read_text())
    s = cad["summary"]
    L += ["### Topology", "",
          "| Bus / feed | Physical order (ends terminated) | Route |", "|---|---|---|",
          "| CAN A (1 Mbps, 250 Hz) | **head screen (120 Ω)** – head lead – hub-tray T (adapter A, stub ≤ 0.2 m) – umbilical – coupling pogo – base ring: lift, wheels 180°, 270°, BMS, 0°, 90° … **base node (120 Ω)** | H-LED, U-UMB, B-RNG |",
          "| CAN B1 / C1 | **adapter (120 Ω)** – pitch drop (torso) – detach plug – roll drop – yaw drop – **shoulder node (120 Ω)** | L/R-RBP, -RBS |",
          "| CAN B2 / C2 | **adapter (120 Ω)** – (through the pitch, roll, yaw springs) – elbow node (mid-bus, terminator OFF) – elbow drop – elbow spring – **DM-J4310 (120 Ω in its plug)** | L/R-RBP, -RBS, -RBF |",
          "| TTL arm (D14) | elbow node – hand ribbon – wrist-roll servo (id 1) – gripper servo (id 2) | L/R-RBH |",
          "| TTL 3 (head) | torso node – head lead – pan servo (id 1) – pan loop – tilt servo (id 2) | H-LED |",
          "| 24 V arm feeds | power board F 20 A + U19 – plug bundle (14 AWG) – XT60 – umbilical (2 × 16 AWG each) – XT60 at the tray – pitch ribbon – detach XT60 – arm ribbon (16 AWG) with T-splices | B-PLG, U-UMB, -RBP, -RBS |",
          "| VBUS_B (base) | power board Q9 / F 20 A – base ring (14 AWG) – T-splices – 4 wheel drops; solenoid on Q11 | B-RNG |",
          "| USB | hub (tray) – pitch ribbon – detach pogo D+/D− – arm ribbons – CSI bridge (wrist); head RGB-D on the USB 3 FPC in the head lead; mic on the hub | |", "",
          "**Changes against electrical.md / harness.md (for their owners):**",
          "- **Lift motor is on the deck (lift v2)**, so its feed no longer crosses the lift: it is a base-ring drop. The pawl solenoid (12 V) rides the carriage and is fed from the torso's 12 V converter.",
          "- **Lift umbilical: two flat-ribbon rolling loops instead of the R 50 drag chain.** A static support for a chain's fixed end at mid-stroke would sit inside the torso's swept envelope "
          "(the torso rides the whole mast); the only static structure there is the belt duct. Umbilical on the duct's +Y face (fold former at z 660, U R 19.4 mm, 16 AWG ETFE ≤ 1.9 mm → 10 × OD = 19 mm), head lead on its −Y face "
          "(fixed end at z 1160, U R 23.4 mm), the moving runs on the spine pod's side walls. Both U's hang below the pod (lowest 254 mm at lift 0.35, 7 mm over the lift cover).",
          "- **Head lead from the torso** (it needs the Pi's USB 3 and TTL 3): USB 3.0 on a flat FPC (thin enough to roll at R 23); pan ±90° by a free 120 mm loop over the mast cap, tilt by torsion on the −Y pivot axis.",
          f"- **Arm feeds in the umbilical: 2 × 16 AWG ETFE per arm** (was 14 AWG silicone, OD 3.4: too stiff for a 19 mm roll). Drop over the "
          f"{cad['routes']['U-UMB']['length_mm'] / 1000:.2f} m loop at the 38 A arm peak: "
          f"{2 * OHM_PER_M[16] * HOT * cad['routes']['U-UMB']['length_mm'] / 1000 * 38:.2f} V (14 AWG: {2 * OHM_PER_M[14] * HOT * cad['routes']['U-UMB']['length_mm'] / 1000 * 38:.2f} V); "
          "with the arm's own 2.6 V the farthest drive still sees ≥ 15.5 V at a 20 V pack (GIM minimum 12 V). U19's 16 A trip protects the 16 AWG.",
          "- **Lidar on UART** (4 cores) instead of a Ø3.8 USB: it rolls in the umbilical, and crosses the coupling on 2 new pogo pins (14-pin block).",
          "- **One XT30(2+2) per motor** (24 V + CAN H/L) instead of a 2-pin VH + 4-pin GH pair; CAN T-splices in the trunk (drop stub ≤ 0.2 m, 1 Mbps).",
          "- **Shoulder ribbon: 28 AWG CAN pairs** (harness.md's own fix) so the roll encoder's PWM core fits: 2 × 1.9 + 4 × 0.8 + 2.2 + 0.8 = 10.0 mm ≤ 10.3 mm cassette height.",
          "- **Elbow ribbon is 16 mm wide**: below the elbow node it carries 12 V/TTL and the hand's I²C pair too (harness.py's elbow bundle had no I²C).",
          "- **W33c (guide v5 arm clusters):** (1) the **shoulder node** leaves the yaw band's +X end (5–6 mm round its three plugs) for a bay at the rear of the "
          "yaw hood, on a shelf the band carries (roll.NODE_SHELF; hood +30 mm rear, +4.5 mm top, covers.HOOD_BAY / HOOD_RAISE). It is the B1 end and the yaw "
          "cartridge's junction: its feed (L/R-SND, the shoulder ribbon's B1 + 24 V tap, now an XT30(2+2)) runs from the clevis arm through the yaw block's "
          "channels under the top plate (roll.SND_WAY); the yaw encoder lead runs along the can's +Y side through a 3 × 3.6 mm notch in the hood's front foot; "
          "the yaw pigtail lies on the can's cap under the raised hood top (the W26a closed duct on the hood top could not be lowered onto the lead). "
          "SND and YEN plug in on the bench, YAW before the hood, all from above. (2) the **elbow node** leaves the neck tube for the housing's top edge on "
          "the −Y side under a pod of the bay cover (covers.ELBOW_POD); ELB and EEN plug into its two faces along ±X with the bay open (guide 11.7), and its "
          "lead to the ribbon in the neck (L/R-TRK-E) uses the W26a elbow-lead channel. (3) the **DM-J4310** plug sits beside the wrist can's +X side on the "
          "forearm ribbon's tail (plugged at once, the forearm open). (4) the roll clock spring is drawn from r 25 (the hub goes in through the staged "
          "cassette). (5) the **roll motor's XT30** leaves the gap between the ferrule and the motor (inside the link) for the motor's outboard top in "
          "front of the link's bridge: the pigtail climbs out of the rear rim through a slot in the link's rear ring, the shoulder ribbon's roll drop "
          "(L/R-TRK-RD) comes up through the bridge from the ribbon's T (roll.ROL_WAY / ROL_DROP_WAY); plugged along +X once the motor is in, before the "
          "front collar slides on under it.", ""]
    L += ["### Module pigtails (fitted when the module is built)", "",
          "| Label | Module | Circuits | Wire | Length CAD / cut (m) | Connector → mates | Held by | Pre-wire at (guide step / after sub-step) |",
          "|---|---|---|---|---|---|---|---|"]
    for p in guide["pigtails"]:
        w = ", ".join(f"{n} × {WIRES[k][0].split(' (')[0]}" for k, n in p["wires"].items())
        L.append(f"| {p['label']} | {p['module']} | {p['circuits']} | {w} | {p['length_cad_m']:.2f} / {p['cut_length_m']:.2f} | {p['connector']} → {p['mates']} | "
                 f"{p['park']} | {p['prewire']['step']} {p['prewire']['title']} / {p['prewire']['after_sub']} |")
    L += ["", "### Trunks (pre-made; plugged at hook-up)", "", "| Label | Trunk | Length / cut (m, spirals incl.) | Ends | Fitted |", "|---|---|---|---|---|"]
    for t in guide["trunks"]:
        L.append(f"| {t['id']} | {t['name']} | {t['length_m']:.2f} / {t['cut_length_m']:.2f} | {t['ends']} | step {t['fitted']['step']} ({t['fitted']['title']}): {t['fitted']['when']} |")
    L += ["", "**Labels:** `<zone>-<module>-<circuits>` (+ `bus:CAN id` on motors), the same text on both halves on white write-on heat-shrink 30 mm from the connector, "
          "with a bus colour band (CAN A green, left arm yellow, right arm blue, TTL white, 24 V switched red, logic brown, 12 V orange, e-stop red/white, USB grey). "
          "Zones B base, U umbilical, T torso, H head, L/R arm; circuits P power, C CAN, S signal, T TTL, U USB, E e-stop.", ""]
    # crossings incl. the new cassette proposals
    L += ["### Joint crossings", "", "| Joint | How | Cassette r_in–r_out (mm) | Ribbon (t, width) | Capacity packed / need | |", "|---|---|---|---|---|---|"]
    prop = [("pitch", "clock spring (CAD)", 25.5, 45.0, 2.3, 10.0, 0.80, 312), ("roll", "clock spring (CAD)", 22.0, 38.0, 2.3, 10.0, 0.25, 138),
            ("yaw", "clock spring (CAD)", 22.5, 42.5, 2.3, 10.0, 0.75, 360), ("elbow", "clock spring (proposed: not in the CAD)", 35.0, 52.0, 2.3, 16.0, 0.60, 180),
            ("wrist pitch", "clock spring (CAD: hand.WP_CASS round the J4310 can)", 31.0, 46.0, layup(_R1)[1], layup(_R1)[0], 1.10, 264),
            ("wrist roll", "clock spring (CAD: hand.WR_CASS under the servo)", 12.0, 24.0, layup(_R1)[1], layup(_R1)[0], 0.35, 288)]   # W49a: today's ribbon
    for j, how, ri, ro, t, w, S, need in prop:
        rb = max(ri, BEND_K * (2.2 if t > 2 else 1.2))
        cap = spiral_turns(S * 1000, rb, ro, (t + TAPE_T) / PACKING)[2]
        Sb, capb = best_length(rb, ro, (t + TAPE_T) / PACKING)
        ok = cap >= need
        L.append(f"| {j} | {how} | {ri:.1f}–{ro:.1f} | {t} mm, {w:.1f} mm | {cap:.0f}° / {need}° (best S {Sb / 1000:.2f} m: {capb:.0f}°) | {'✅' if ok else '⚠️ use the best S'} |")
    L += ["| lift | 2 rolling loops on the belt duct | R 19.4 (umbilical), 23.4 (head) | 1.9 / 1.5 mm | stroke 0.70 m, L 1.28 / 1.25 m | ✅ CAD sweep |",
          "| head pan | free loop over the mast cap | – | 1.5 mm | ±90°, loop 0.36–0.42 m | ✅ CAD sweep |",
          "| head tilt | torsion on the −Y pivot axis | – | – | ±12.5° over 40 mm (≈ 310°/m) | ✅ ≤ 360°/m |", ""]
    # CAD results
    L += ["### CAD checks (`python -m rnd.parts.harness_cad`)", "",
          f"- **{s['routes']} routes** (base, torso, umbilical, head, both arms) as swept tubes; {len(guide['connectors'])} connector bodies; {len(guide['ties'])} tie points; 12 clock-spring spirals.",
          f"- **Through a solid part: {s['static_fail']}** (every crossing that remains is a declared feature the part's owner cuts: {s['features']} crossings, listed below).",
          f"- **Bend radius: {s['bend_fail']} below the minimum** (fixed runs 5 × OD shielded / multi-core, 3 × OD single wires; 10 × OD on every flexing run (R15); 3 × the thickest core inside a connector's fan-out).",
          f"- **Moving joints over their range** (twin JR, head limits, lift 0.35–1.05 m): **{s['sweep_hard']} pairs under 1 mm, {s['sweep_soft']} between 1 and 2 mm** (R15 moving ≥ 2 mm); "
          + ", ".join(f"{k}: bend ≥ {v['bend_ratio_min']:.2f} × the minimum, length {v['L_min'] / 1000:.2f}–{v['L_max'] / 1000:.2f} m" for k, v in cad["loops"].items()) + ".",
          f"- **Question for the lead (R15 reading):** R15 says 'cable bend radius ≥ 10 × OD'. Applied to flexing runs it passes; applied to every fixed bend too, "
          f"{s.get('corners_under_10xOD_everywhere', '?')} of {s.get('corners', '?')} corners fail (fold former, motor-lead exits, connector fan-outs). This harness reads R15 as the flexing rule.",
          "- Not checked here: the spirals inside their cassettes (capacity above; C11 coupon), the arm links in the lift sweep (they keep the guide pose, which meets the base at 0.35 m).",
          *[f"- Robot pose, not harness: {r['route']} × {r['part']} at {r['joint']} {r['at']:.0f}°: the link carrying the lead meets that part itself "
            "(one joint swept, the others at the guide pose); a planner limit, nothing for the harness to change."
            for r in cad["sweep"] if r["kind"].startswith("robot")], ""]
    # features
    L += ["### Mounting features the part owners add (from the CAD crossings + the harness's own needs)", "", "| Owner file | Part | Feature | Where (part frame, mm) | Routes |", "|---|---|---|---|---|"]
    agg = {}
    for f in cad["features"]:
        n = f["part"][2:] if f["part"][:2] in ("l_", "r_") else f["part"]
        k = (f["owner"], n, f["feature"])
        agg.setdefault(k, []).append(f)
    for (own, n, feat), fs in sorted(agg.items()):
        f0 = max(fs, key=lambda f: f["depth"])
        L.append(f"| {own} | {n} | {feat} | {tuple(f0['at_part_frame'])} ({f0['frame']}), {f0['depth']:.1f} mm deep | {', '.join(sorted({f['route'] for f in fs}))} |")
    for own, part, what, where, why in MANUAL_FEATURES:
        L.append(f"| {own} | {part} | {what} | {where} | {why} |")
    rows, total = harness_bom(cad, guide)
    old = sum(EXISTING_LINES.values())
    L += ["", "### Harness BOM (cost rule: cheapest adequate; ESTIMATE prices)", "", "| Kind | Item | Qty | $ | Need |", "|---|---|---|---|---|"]
    L += [f"| {k} | {it} | {q} | {c:.2f} | {need} |" for k, it, q, c, need in rows]
    L += [f"| | **Total** | | **{total:.0f}** | |", "",
          f"Replaces three BOM lines (${old:.0f}: connectors $62, drag-chain umbilical $30, ribbon stock $40); the pogo blocks (≈ ${POGO_IN_LINE:.0f} of the $62) are kept, so "
          f"**the harness costs ≈ ${total + POGO_IN_LINE:.0f} against ${old:.0f} budgeted: Δ ≈ ${total + POGO_IN_LINE - old:+.0f}** (no contingency). Every addition closes a "
          "missing path (lidar data across the coupling, the head's USB 3 across the lift, motor drops, labels); the drag chain goes. "
          "$0 alternatives taken first: printed tie bars / clips / fold former, T-splices instead of inline connectors on the trunks, stock servo leads, the motor's own XT30(2+2).", ""]
    return L


def build_doc():
    """docs/rnd/harness_build.md: the pre-wire sub-steps per guide step, then the hook-ups, with lengths, parts and tests."""
    cad = cad_results()
    if not cad:
        return
    guide = json.loads((DOCS / "harness_guide.json").read_text())
    L = ["# Harness build sequence (generated by `python -m rnd.harness` from rnd/harness.py + docs/rnd/harness_guide.json)", "",
         "Owner request (RND_PLAN §4 item 10b): each module gets its leads, connectors and tie-downs **as it is built**, with labelled plugs parked "
         "ready for the main harness; the final hook-up then plugs every connector into its trunk. Steps follow the web build guide "
         "(rnd/video/web_steps.json); each pre-wire happens right after the guide sub-step named. Lengths are from the CAD routes "
         "(rnd/parts/harness_cad.py) + 10 % + 30 mm per end; positions and connector bodies for the guide are in docs/rnd/harness_guide.json.", "",
         "**Tools:** temperature-controlled iron (XT solder cups, T-splices), JST crimper (SM/XH/VH: PA-09 class; GH pre-crimped leads), heat gun, DMM with "
         "continuity and Ω, bench supply 24 V with a 1 A fuse, USB-CAN adapter + `candump`, label pen.", "",
         "**Every pigtail, at its sub-step:** (1) fit the lead to the device (solder / plug), (2) route it along its path and tie it at each "
         "printed tie bar, (3) park the connector in its clip, (4) heat-shrink the label on, (5) run its test. **Never mate a pack, a motor drop and a "
         "trunk all at once:** each stage is tested un-powered first.", ""]
    by_step = {}
    for p in guide["pigtails"]:
        by_step.setdefault((p["prewire"]["step"], p["prewire"]["after_sub"]), []).append(p)
    trunks = {}
    for t in guide["trunks"]:
        trunks.setdefault((t["fitted"]["step"], t["fitted"]["after_sub"]), []).append(t)
    hook = {h["step"]: h for h in HOOKUP}
    steps = sorted({k[0] for k in by_step} | {k[0] for k in trunks} | set(hook))
    for st in steps:
        L += [f"## Step {st}: {GUIDE[st]}", ""]
        subs = sorted({k[1] for k in by_step if k[0] == st} | {k[1] for k in trunks if k[0] == st})
        for sb in subs:
            for p in by_step.get((st, sb), []):
                w = ", ".join(f"{n} × {WIRES[k][0].split(' (')[0]}" for k, n in p["wires"].items())
                L.append(f"- **after sub-step {sb} — pre-wire {p['label']}** ({p['module']}): {w}, cut {p['cut_length_m'] * 1000:.0f} mm; "
                         f"**{p['connector']}** parked at: {p['park']}. *Test:* {p['test']}. *Plugged:* {p['plug']['when']}.")
            for t in trunks.get((st, sb), []):
                L.append(f"- **after sub-step {sb} — trunk {t['id']}** ({t['name']}), {t['cut_length_m'] * 1000:.0f} mm: {t['fitted']['when']}. Ends: {t['ends']}.")
        if st in hook:
            h = hook[st]
            L += ["", f"### Hook-up: {h['name']}" + (f" (before sub-step {h['before_sub']})" if "before_sub" in h else ""), ""]
            L += [f"{i + 1}. {a}" for i, a in enumerate(h["actions"])]
            L += ["", "*Tests at this stage:*"] + [f"- {t}" for t in h["tests"]]
        L.append("")
    L += ["## Tests, summary", "",
          "| Stage | Continuity | CAN termination | Polarity |", "|---|---|---|---|",
          "| each pigtail (bench) | pin to pin, label matches the drawing | single drive: H–L open (its terminator OFF); bus-end devices 120 Ω | + pin → drive VIN; XT keyed |",
          "| base hook-up (before the deck) | every ring drop to the power-board header | A: 120 Ω at the plug (node end only) | VBUS_B pair not shorted; + at every drop |",
          "| lift / umbilical hook-up | plug XT60s to the arm fuses; pogo pins | A: still 120 Ω (head not yet on) | logic 24 V present with the e-stop pressed |",
          "| torso / head / arms hook-up | arm feeds to the detach plug; USB to the hub | A, B1, B2, C1, C2: **60 Ω** each, power off | + at every XT30(2+2) drop before its motor is plugged (bench 24 V, 1 A fuse) |",
          "| power-up (sw/bringup.py) | – | every CAN id answers; error counters 0 after 10 min | bus voltage at the farthest drive ≥ 20 V under the bring-up jog |", ""]
    (DOCS / "harness_build.md").write_text("\n".join(L))


def main():
    rows = analyse()
    n_ok = sum(r["torsion_ok"] or r["spiral_ok"] for r in rows)
    n_ok2 = sum(r["torsion_ok"] or r["ok_nousb"] for r in rows)        # with the stock USB cable
    L = ["# Cable routing across the joints (generated by `python -m rnd.harness`)", "", __doc__.split("\n\n", 1)[1].strip(), "",
         f"**Joints the arm bundle can cross: {n_ok}/{len(rows)} with D12 + W49a** (slim Ø2.2 USB to the forearm, the camera's USB as a flat-flex cable through both wrist cassettes); "
         f"{n_ok2}/{len(rows)} with the camera's stock Ø3.8 USB cable.", "",
         "| Joint | Range | Torsion: free length / needed | Spiral cavity r_in–r_out (mm) | Bend r (10×OD) | Ribbon t | Spiral S: turns tight / loose | Capacity: zero-thickness / close-wound / packed 85 % (need) | Ribbon build / width | Method | Stock USB |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        m = "torsion ✅" if r["torsion_ok"] else ("clock spring ✅" if r["spiral_ok"] else "❌")
        L.append(f"| {r['joint']} | {r['range']}° | {r['L'] * 1000:.0f} / {r['need_L'] * 1000:.0f} mm {'✅' if r['torsion_ok'] else '❌'} | "
                 f"{r['cavity'][0]}–{r['cavity'][1]} | {r['r_bend']:.0f} mm | {r['t']:.1f} mm | {r['S']:.2f} m: {r['n_in']:.2f} / {r['n_out']:.2f} | "
                 f"{r['cap_thin']:.0f}° / {r['cap_ideal']:.0f}° / **{r['spiral_cap']:.0f}°** ({r['range'] * 1.2:.0f}°) | "
                 f"{r['build']:.1f} mm / {'—' if r['width'] is None else f"{r['width']:.1f} mm"} | {m} | "
                 f"{'✅' if r['torsion_ok'] or r['ok_nousb'] else '❌'} {r['cap_nousb']:.0f}° |")
    L += [""] + loop47(rows)
    L += ["", "**Findings (loop 32):**",
          "- **No joint can rely on torsion through its bore.** The free axial lengths are 30–200 mm, and the ranges need 160–500 mm at ±360°/m. "
          "The old electrical note ('cables through the hollow shafts, no slip rings') needs **clock-spring spirals** at each joint.",
          "- **The camera's stock Ø3.8 USB cable** needs a 38 mm bend radius and fits through none of the wrist joints. **D12:**",
          "  - a MIPI-CSI camera on a thin FFC through both wrist joints",
          "  - a CSI→USB (UVC) bridge board on the forearm",
          "  - a slim 4-core high-flex USB cable (OD ≤ 2.2 mm) from there on",
          "- **Loop 40: roll and yaw cassettes are now real CAD** (external review finding 4). Yaw is back to **±150°** (loop 33 had cut it to ±70°, "
          "which cost side grasps 68 → 40 %):",
          "  - **yaw:** a 9.5 mm cavity between the split 40T pulley's hub (rotating inner wall, r 22.5) and the bottom yaw plate, static ring r 40 screwed to the plate; the ribbon's inner end enters the yaw-shaft bore and runs down the neck",
          "  - **roll:** a cassette on the +X end of the roll shaft, outboard of the clevis arm; the static ring hangs on a bar that runs inboard at z ≈ 0 (a direction the roll output never sweeps) to the roll-link boss",
          "  - **D14:** the elbow sensor node makes 12 V and drives the TTL servo bus, so only 24 V + CAN + USB (a 7.8 mm flat ribbon) cross pitch, roll and yaw",
          "- The ribbon: the round cables side by side on a PET/Kapton carrier tape, wound as in a car's clock spring (cable bends, never twists).",          "",
          "## Harness kit (pre-made, one per arm + torso + base)",
          "| Segment | Contents | Length (ESTIMATE) | Ends |", "|---|---|---|---|",
          "| Torso e-tray → shoulder detach plug | 24 V pair (2 × 16 AWG ETFE/FEP), 2 CAN pairs, shielded USB | 0.45 m + 0.80 m pitch spiral | XT60 + 10-pin pogo (CAN ×2, USB D+/D−, GND, ID) |",
          "| Detach plug → elbow sensor node | same | 0.10 m + roll 0.25 + link 0.10 + yaw 0.75 + upper arm 0.40 | daisy-chain JST-GH / VH at each cartridge |",
          "| Elbow node → hand | 24 V (DM-J4310), 12 V/TTL (servos), I²C, camera (FFC per option 1) | 0.60 m elbow spiral + 0.35 m + 2 × wrist spirals | JST-GH / FFC |",
          f"| Lift umbilical: base → torso | *superseded by W24c (below): a flat-ribbon rolling loop on the belt duct; the lift motor is on the deck now* | ~~{umbilical()['L']:.2f} m in a drag chain (R 50)~~ | mast-foot plug / hub tray |",
          "| Mast: torso → head | *W24c: head lead, a rolling loop on the duct's −Y face + a pan loop* | 1.62 m | hub tray / head |",
          "| Base ↔ upper coupling | 3 × XT60 + **14-pin** pogo (W24c: + lidar UART) | 0.3 m | blind-mate |"] + [""] + f10_lines() + w24c_lines()
    (DOCS / "harness.md").write_text("\n".join(L))
    cad = cad_results()
    (DOCS / "harness.json").write_text(json.dumps({"ok": n_ok, "n": len(rows), "ok_nousb": n_ok2,
                                                   "cad": cad["summary"] if cad else None}))
    build_doc()
    print("\n".join(L[4:15]))
    if cad:
        s = cad["summary"]
        print(f"W24c CAD harness: {s['routes']} routes, {s['static_fail']} through solids, {s['bend_fail']} under bend radius, "
              f"{s['sweep_hard']} moving pairs < 1 mm, {s['sweep_soft']} < 2 mm, {s['features']} feature crossings")


if __name__ == "__main__":
    main()
