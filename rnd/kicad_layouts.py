"""W31a: the two safety boards' layouts (data only; rnd/kicad_pcb.py builds, routes and checks them).

Both boards sit in the base's 315° sector (front right), the free volume rnd/kicad_fit.py measures in the current base CAD:
an L-shaped column, x 46–174 / y −46…−110 plus x 46–108 / y −110…−174, free from z 34 to 119, and a 26 mm strip
y −53…−79 that runs on to x −54 between the battery tray and the w270 cartridge (z 34–82).
- POWER board (bottom, on the belly): the L + the strip; 4 layers (In1 PGND plane, In2 VBUS / VBUS_B planes), 2 oz outer. Board coordinates X 0…228, Y 0…128 (mm, from the
  bounding box's top-left; world x = X − 54, y = −46 − Y).
- LOGIC board (on 4 spacers above the power board's L, z ≥ 82): the L only; board coordinates X 0…128, Y 0…128
  (world x = X + 46, y = −46 − Y), i.e. the power board's X − 100.
The four shared mounting stacks (belly post → power board → spacer → logic board) are at power (104.5, 60.7), (224.5, 30),
(158.5, 124.5), (103.5, 124.5) = logic (4.5, 60.7), (124.5, 30), (58.5, 124.5), (3.5, 124.5).

Fixed parts are given as ref: (x, y, rot) for the footprint origin (pad 1, or the hole centre), or (x, y, rot, "tl") for the
courtyard's top-left corner.
"""
from __future__ import annotations

L_OUT = [(0, 0), (128, 0), (128, 64), (62, 64), (62, 128), (0, 128)]          # the L, logic-board coordinates
STACKS_L = [(4.5, 60.7), (124.5, 30.0), (58.5, 124.5), (3.5, 124.5)]            # shared mounting stacks (logic coordinates)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# ====================================================================== LOGIC board
def logic():
    fixed = {
        # harness connectors along the top edge (cables leave upward / toward the board edge)
        "J13": (1.0, 1.0, 0, "tl"), "J14": (20.0, 0.8, 0, "tl"), "J15": (38.6, 0.8, 0, "tl"), "J16": (57.2, 0.8, 0, "tl"),
        "J17": (69.4, 1.0, 0, "tl"), "J18": (80.4, 1.0, 0, "tl"),
        # J31 along the leg's bottom edge, right above the power board's J30 (a 26-way ribbon folded down)
        "J31": (10.0, 116.5, 90, "tl"),
    }
    for i, (x, y) in zip((6, 7, 8, 9), STACKS_L):
        fixed[f"H{i}"] = (x, y, 0)
    return dict(
        name="logic", file="safety_logic", outline=L_OUT, layers=2, cu_oz=1.0, fixed=fixed,
        blocked=[(x - 4.0, y - 4.0, x + 4.0, y + 4.0) for x, y in STACKS_L],
        passes=[],
        rest_regions=[(1.0, 15.5, 127.0, 63.0), (1.0, 63.0, 61.0, 127.0)], rest_gap=float(__import__("os").environ.get("PIP_PCB_GAP_L", "2.6")),
        zones=lambda: [], anchors=[], stitch=[], keep_pins=set(), drop_pins=set(), row=None, ties=(),
        gnd_pours=[("B.Cu", L_OUT, 0, 0.5), ("F.Cu", L_OUT, 0, 0.5)],
        edge_band=0.9,
    )


# ====================================================================== POWER board
P_OUT = [(0, 7), (100, 7), (100, 0), (228, 0), (228, 64), (162, 64), (162, 128), (100, 128), (100, 33), (0, 33)]
ROW_A, ROW_S = 9.0, 16.0          # heatsink rows: band A's top edge (pins at Y 9) and the strip's top edge (Q6, pins at Y 16)
# arm / base clamp legs (Q drain, D anodes) on F.Cu + B.Cu islands; the D cathodes and Q sources go to the inner planes
ISL = {"DRN1": (143.0, 165.6), "DRN2": (170.6, 193.2), "DRN3": (198.2, 220.8)}
POCKET_P = (108.5, 11.6, 123.0, 30.4)       # LM5069 pocket beside R79 (Kelvin): U21 and every passive of it
VB_SPLIT_A, VB_SPLIT_B = 139.5, 126.0       # In2: VBUS_B left of these (band A, leg B), VBUS right of them


def power():
    S = [(x + 100.0, y) for x, y in STACKS_L]           # the shared stacks in power coordinates
    fixed = {
        # band A heatsink row (pins at Y 9, tabs to the top edge, one insulated Al bar): base switch Q9, base clamp leg
        # Q10 + D7, arm clamp legs Q1/D4, Q2/D5, Q3/D6 (each leg Q first: gate at the leg's outer end)
        "Q9": (103.3, ROW_A, 0), "Q10": (114.2, ROW_A, 0), "D7": (125.1, ROW_A, 0), "Q1": (141.8, ROW_A, 0), "D4": (152.7, ROW_A, 0),
        "Q2": (169.4, ROW_A, 0), "D5": (180.3, ROW_A, 0), "Q3": (197.0, ROW_A, 0), "D6": (207.9, ROW_A, 0),
        # strip: ideal diode Q6 on its own short bar at the strip's top edge; F1_OUT (Q6 source) left to J2 on B.Cu,
        # VIN (Q6 drain) right to J4 on F.Cu (the two 37 A paths cross only at Q6's pins)
        "Q6": (84.0, ROW_S, 0), "J2": (73.0, 26.0, 0), "J4": (94.4, 26.0, 0),
        # base switch: R79 under Q9's drain, NT3 on its pad 1 (Kelvin), as W27a
        "R79": (105.84, 18.0, 90), "NT3": (106.6, 19.9, 0), "U21": (113.0, 17.0, 0),   # U21 right beside R79 and NT3 (SENSE, VIN taps)
        "TP1": (174.5, 50.5, 0),
        # clamp-leg studs (10 AWG lugs) in their drain islands
        "J22": (131.4, 22.0, 0), "J7": (154.3, 24.0, 0), "TP3": (161.0, 27.6, 0), "J8": (181.9, 24.0, 0), "J9": (209.5, 24.0, 0),
        # pre-charge: K2 under the base leg (pin 1 = VIN at the top), J6 (K2_C, VBUS) over the VBUS plane
        "K2": (109.5, 36.0, 0), "J6": (136.0, 57.0, 0),
        # arm clamp loop and bulk: C2, R6, D3, C1, J10 (VBUS to the NH-50 common), NT2 (PGND / GND star) at C1-
        "C2": (140.5, 33.3, 0, "tl"), "R6": (145.0, 46.0, 0, "tl"), "D3": (145.0, 54.0, 0, "tl"), "C1": (178.5, 33.3, 0, "tl"),
        "J10": (215.8, 40.0, 0), "NT2": (213.5, 58.0, 0), "NT1": (166.0, 59.0, 0),   # NT1: VBUS_SNS Kelvin tie at the VBUS plane
        # leg B left: base clamp C4, bleeder R8, base fuse F4 → J20 (base +), J21 (base -)
        "C4": (101.0, 65.0, 90, "tl"),
        # strip: the base output (F4 → BASE_OUT → J20 base +, J21 base -) and the VBUS_B bleeder R8, all on the VBUS_B plane
        "F4": (30.0, 8.0, 0, "tl"), "J20": (50.0, 22.0, 0), "J21": (31.2, 24.0, 0), "R8": (0.8, 26.0, 0, "tl"),
        # leg B right: J5 (VBUS from K1), U19 → F3 → J11 (arm +), J12 (arm -), J3 (battery -)
        "J5": (132.0, 71.0, 0), "U19": (144.0, 68.0, 90), "F3": (148.5, 78.0, 270), "J11": (156.5, 96.0, 0), "J12": (156.5, 107.0, 0),
        "J3": (139.0, 104.0, 0),
        # K1 coil driver Q4 with its Z1 / D1 suppression beside J30's COIL± pins (leg B right, standing up)
        "Z1": (126.6, 80.0, 90, "tl"), "D1": (133.0, 80.0, 90, "tl"), "Q4": (137.0, 80.0, 90, "tl"),
        # R7's VBUS_B stud (its DRN_B stud J22 is in the base leg's island) over the VBUS_B plane in the strip
        "J23": (14.0, 20.5, 0),
        # the ideal-diode controller with its cathode (VIN) pin toward Q6's drain finger, its gate pin toward Q6's gate escape
        "U1": (80.6, 10.85, 0),
        # the four caster-solenoid connectors in one column in leg B (pin 1 VBUS_B on the In2 plane), their drivers just above
        "J24": (114.0, 76.0, 0, "tl"), "J25": (114.0, 86.0, 0, "tl"), "J26": (114.0, 96.0, 0, "tl"), "J27": (114.0, 106.0, 0, "tl"),
        # their flyback diodes beside them (cathode VBUS_B left, anode toward the connector)
        # test points of long logic nets next to their nets (run 9 had them packed in the strip's corner: G1, DISC_B open)
        "TP4": (140.0, 45.5, 0, "tl"), "TP18": (162.0, 53.5, 0, "tl"), "TP19": (219.5, 47.5, 0, "tl"), "TP20": (120.0, 59.5, 0, "tl"),
        "D8": (100.6, 98.1, 0, "tl"), "D27": (100.6, 102.6, 0, "tl"), "D28": (100.6, 107.1, 0, "tl"), "D29": (100.6, 111.6, 0, "tl"),
        # power ↔ logic header along the leg's bottom edge (the logic board's J31 sits right above it)
        "J30": (110.0, 116.6, 90, "tl"),
        # mounting: the four shared stacks + one in the strip
        "H1": (S[0][0], S[0][1], 0), "H2": (S[1][0], S[1][1], 0), "H3": (S[2][0], S[2][1], 0), "H4": (S[3][0], S[3][1], 0), "H5": (4.5, 20.0, 0),
    }

    def zones():
        Z = []
        add = lambda net, layer, pts, prio, clr=None: Z.append((net, layer, pts, prio) + ((clr,) if clr is not None else ()))   # noqa: E731
        # ---- inner planes: In1 = PGND (whole board), In2 = VBUS_B (strip, band A left, leg B left) | VBUS (the rest)
        add("PGND", "In1.Cu", P_OUT, 0, 0.3)
        add("VBUS_B", "In2.Cu", [(0, 7), (100, 7), (100, 0), (VB_SPLIT_A, 0), (VB_SPLIT_A, 64), (VB_SPLIT_B, 64), (VB_SPLIT_B, 128), (100, 128),
                                  (100, 33), (0, 33)], 0, 0.5)
        add("VBUS", "In2.Cu", [(VB_SPLIT_A, 0), (228, 0), (228, 64), (162, 64), (162, 128), (VB_SPLIT_B, 128), (VB_SPLIT_B, 64), (VB_SPLIT_A, 64)], 0, 0.5)
        # ---- supply: F1_OUT (J2 → Q6 source) on B.Cu (+ F.Cu round J2), VIN (Q6 drain → J4 → R79 / K2 / F2 / F5) on F.Cu + B.Cu
        add("F1_OUT", "B.Cu", rect(62.0, 11.3, 90.3, 32.6), 5)
        add("F1_OUT", "F.Cu", rect(62.0, 18.6, 82.6, 32.6), 5)
        add("VIN", "F.Cu", [(85.6, 13.4), (87.5, 13.4), (87.5, 18.6), (102.3, 18.6), (102.3, 20.9), (107.9, 20.9), (107.9, 30.6), (113.2, 30.6),
                            (113.2, 38.3), (100.6, 38.3), (100.6, 32.6), (85.6, 32.6)], 5)
        add("VIN", "F.Cu", rect(85.6, 13.4, 87.5, 18.6), 6, 0.5)                   # Q6 drain (middle pin) finger
        add("VIN", "B.Cu", [(91.3, 18.0), (107.6, 18.0), (107.6, 30.6), (114.3, 30.6), (114.3, 38.3), (100.6, 38.3), (100.6, 32.6), (91.3, 32.6)], 5)
        # (B.Cu under the LM5069 pocket, x 108–126 / y 14–30, and a corridor y 11–18 from the strip under Q6 into it are left free:
        # the strip's only other way out is the 4 mm band under Q6's bar)
        # ---- base switch: Q9_D finger (Q9 drain → R79 pad 2, the copper on its outer half only), as W27a
        add("Q9_D", "F.Cu", [(104.9, 7.5), (106.8, 7.5), (106.8, 14.2), (107.7, 14.2), (107.7, 15.4), (104.0, 15.4), (104.0, 14.2), (104.9, 14.2)], 6)
        # ---- clamp legs: drain islands (F.Cu + B.Cu for the arm legs, B.Cu for the base leg: the LM5069 pocket is on F.Cu over it)
        add("DRN_B", "B.Cu", [(115.6, 7.5), (138.0, 7.5), (138.0, 27.6), (126.2, 27.6), (126.2, 14.0), (115.6, 14.0)], 6)
        for net, (x0, x1) in ISL.items():
            add(net, "F.Cu", rect(x0, 7.5, x1, 31.0), 6)
            add(net, "B.Cu", rect(x0, 7.5, x1, 31.0), 6)
        # ---- pre-charge: K2 contact → J6 pin 1 (K2_C)
        add("K2_C", "F.Cu", [(114.3, 49.4), (116.8, 49.4), (116.8, 55.9), (137.2, 55.9), (137.2, 58.3), (114.3, 58.3)], 5)
        # ---- D3 (SMD TVS) pads: local VBUS / PGND copper with vias into the planes (STITCH)
        add("VBUS", "F.Cu", rect(139.6, 54.0, 148.6, 60.9), 6, 0.5)          # D3 pad 1 to J6 pin 2 (VBUS, on the plane)
        add("PGND", "F.Cu", rect(151.4, 54.0, 161.0, 60.9), 6, 0.5)          # D3 pad 2 + vias into In1
        # ---- leg B: BASE_OUT (F4 → J20), the arm branch: VBUS (J5 → U19 IP+), ARM_F (U19 IP- → F3), ARM_LEAD (F3 → J11)
        add("BASE_OUT", "F.Cu", rect(41.5, 7.6, 56.8, 32.4), 5)
        add("VBUS", "F.Cu", [(126.6, 64.6), (141.0, 64.6), (141.0, 69.9), (143.75, 69.9), (143.75, 74.0), (141.0, 74.0), (141.0, 79.0), (126.6, 79.0)], 5)
        add("ARM_F", "F.Cu", rect(144.25, 69.4, 152.6, 80.6), 5, 0.5)
        add("ARM_LEAD", "F.Cu", rect(144.0, 82.0, 161.5, 101.4), 5)
        # ---- battery - / arm - return on B.Cu next to their studs (plus the In1 plane)
        add("PGND", "B.Cu", rect(132.8, 101.8, 161.5, 113.0), 5, 0.5)
        return Z

    blocked = [  # power copper / keep-outs the packer leaves alone (top side)
        (61.5, 7.0, 100.0, 33.0), (100.0, 0.0, 228.0, 12.0), (100.0, 12.0, 108.0, 31.0), (115.0, 7.0, 139.0, 31.0), (142.5, 7.0, 221.5, 31.5),
        (100.0, 30.6, 114.0, 38.6), (114.0, 49.0, 137.5, 58.6), (126.0, 64.0, 144.2, 79.5), (143.8, 69.0, 153.0, 81.0), (143.5, 81.5, 162.0, 113.5),
        (41.0, 7.0, 57.3, 33.0),
        (139.0, 53.5, 161.5, 61.4)] + [(x - 4.2, y - 4.2, x + 4.2, y + 4.2) for x, y in S]
    blocked_b = [  # bottom side: B.Cu power copper
        (61.5, 7.0, 100.0, 33.0), (100.0, 0.0, 228.0, 12.0), (100.0, 17.5, 108.2, 31.0), (100.0, 30.0, 114.8, 38.8), (115.0, 7.0, 139.0, 14.5),
        (125.6, 7.0, 139.0, 28.2), (142.5, 7.0, 221.5, 31.5),
        (132.0, 101.0, 162.0, 113.5),
        # and under the top side's power pours (they are router keep-outs on F.Cu: a part under them could route on B.Cu only)
        (114.0, 49.0, 137.6, 58.7), (139.2, 53.6, 161.4, 61.3), (126.2, 64.2, 144.2, 79.4), (143.8, 69.0, 153.0, 81.0),
        (143.6, 81.6, 161.9, 101.8), (41.0, 7.0, 57.3, 33.0)] + [(x - 4.2, y - 4.2, x + 4.2, y + 4.2) for x, y in S]
    pocket = ["R80", "R81", "C55", "C56", "R82", "R83", "R84", "R85", "R86", "C133", "R88", "R89", "TP17", "TP16"]
    channel = ["U9", "C18", "C102", "R11", "R12", "R13", "R40", "R41", "R42", "U31", "C138", "R14", "R90", "R129"]
    caster = ["R105", "R106", "Q11", "Q17", "Q18", "Q19"]
    k2drv = ["D9", "Q5", "R17", "R18"]
    q4blk = ["R15", "R16", "TP6", "TP7", "TP29"]
    supply = ["C10"]
    regs = ["F2", "F5", "R50", "U2", "C12", "C13", "U3", "C14", "C15", "U32", "C16", "C17", "TP14", "TP15", "TP26"]
    passes = [
        (pocket, [POCKET_P], 0.4, False),
        (supply, [(74.2, 7.6, 81.0, 18.4)], 0.4, False),
        (k2drv, [(118.5, 31.6, 139.3, 48.8)], 0.6, True),
        (q4blk, [(126.2, 91.0, 143.6, 101.0), (122.0, 98.0, 132.6, 116.0), (100.5, 116.6, 109.5, 127.5)], 0.6, True),
        (caster, [(113.0, 64.4, 125.6, 116.0), (100.6, 97.6, 125.6, 116.0)], 0.8, True),
        (regs, [(118.5, 31.6, 139.3, 48.8), (100.6, 31.6, 227.4, 63.4), (126.2, 91.0, 143.6, 116.0)], 0.8, True),
        (channel, [(139.6, 31.6, 227.4, 63.4)], 1.6, True, "B"),
        (["D24"], [(100.6, 64.4, 125.6, 92.0)], 0.6, True, "B"),     # DISC_B detector diode by R101 / C63 (run 9: in band A, DISCB_X open)
        (["R91", "R92", "C58", "R99", "U23", "U26"], [(115.5, 31.6, 139.3, 48.8), (100.6, 64.4, 125.6, 116.0)], 0.8, True, "B"),   # VBUS_B taps over its plane
        ("*", [(100.6, 31.6, 227.4, 63.4), (100.6, 64.4, 161.4, 116.0)], 2.6, True, "B"),
    ]
    return dict(
        name="power", file="safety_power", outline=P_OUT, layers=4, cu_oz=2.0, fixed=fixed, blocked=blocked, blocked_b=blocked_b, bottom_side=True, stitch_pours=True,
        passes=passes, rest_regions=[(100.6, 31.6, 227.4, 63.4), (100.6, 64.4, 161.4, 116.0)], rest_gap=0.8,
        no_swap=set(pocket + channel + caster + k2drv + q4blk + supply + ["D24", "R91", "R92", "C58"]),
        zones=zones, planes={"PGND": "In1.Cu", "VBUS": "In2.Cu", "VBUS_B": "In2.Cu"},
        anchors=[], stitch=[("PGND", 157.6, 55.0, 160.1, 60.0, 2.5),
                            ("VBUS", 127.6, 66.0, 140.0, 78.0, 2.4)],
        keep_pins={"Q6-2", "Q6-3", "R79-2", "Q9-3"}, drop_pins={"NT3-1"},
        row=[ROW_A, ROW_S], ties=("NT1", "NT2", "NT3"),
        # the U21 Kelvin pair across R79, drawn by hand and locked (runs 9 / 10: VIN_SNS boxed in at NT3, open): VIN_SNS from NT3 pad 2's
        # outer half up past R79's body to U21 pin 2, Q9_D (SENSE) from U21 pin 1 to R79 pad 2's centre, side by side
        fixed_tracks=[("VIN_SNS", [(107.2, 19.9), (107.2, 16.5), (110.8, 16.5)]), ("Q9_D", [(110.8, 16.0), (106.8, 16.0), (105.84, 15.04)]),
                      # U1's two F1_OUT pins sit just off the F1_OUT copper (B.Cu from y 11.3): a via each into it (run 13 / 14: open)
                      ("F1_OUT", [(79.5, 11.8), (79.5, 13.4)]), ("F1_OUT", [(81.7, 9.9), (83.0, 8.6)]), ("F1_OUT", [(83.0, 8.6), (83.0, 12.6)], "B")],
        fixed_vias=[("F1_OUT", 79.5, 13.4), ("F1_OUT", 83.0, 8.6)],
        # W36b: the four connections run 14 (seed 27) left open, drawn by hand (rnd/kicad_pcb.py hand_routes: added after the
        # leftover router and locked; the unlocked tracks they cross are removed and their nets re-joined). (net, layer, polyline)
        # or (net, "via", (x, y)); class width / via (0.25 mm, 0.8 / 0.4 mm). Found with a raster router on the run-14 board, then
        # fixed here as coordinates, so the board reproduces from the run-14 session (applied only on an import of that session).
        hand_routes_ses="safety_power_run14s27.ses",
        hand_routes=[
            # C134 pad 1 (B.Cu, boxed in by the locked stop-path diagonals) up to the +3V3 track on F.Cu: 24.8 mm, 1 via
            ("+3V3", "B", [(147.8, 65.13), (148.1, 64.66), (157.5, 56.46), (162.6, 56.86), (164.0, 57.36), (166.1, 56.56), (168.5, 54.16)]),
            ("+3V3", "via", (168.5, 54.16)),
            # R50 pad 2 out across R50's thin VIN lead (re-joined by the leftover router) to the PRE_N copper at R51 / U4: 17.9 mm, 1 via
            ("PRE_N", "F", [(175.93, 38.36), (175.52, 37.98), (173.62, 37.08), (164.12, 38.28), (162.42, 39.98)]),
            ("PRE_N", "B", [(162.42, 39.98), (161.32, 40.78), (159.22, 41.18), (159.02, 41.38)]),
            ("PRE_N", "via", (162.42, 39.98)),
            # U7 pin 3 round U7's GND pin (its link to R49 crosses; GND re-joins through the pour), under U7's GND track and along the
            # band's lower edge to U16 pin 5: 37.2 mm, B.Cu only
            ("U16_Q", "B", [(202.51, 58.85), (201.35, 59.35), (200.75, 60.95), (201.95, 62.45), (202.65, 62.85), (224.35, 62.25), (225.25, 61.25),
                            (224.95, 58.35), (221.35, 54.85), (221.25, 54.95), (220.9, 55.1)]),
            # U9 pin 5 (B.Cu) down band A and leg B to R15 pad 1 (F.Cu), across the locked stop-path diagonals: 97.6 mm, 9 vias
            ("Q4_DRV", "B", [(163.27, 33.89), (160.88, 34.49), (160.58, 35.79)]),
            ("Q4_DRV", "F", [(160.58, 35.79), (159.38, 36.09), (151.98, 33.89), (151.48, 33.39)]),
            ("Q4_DRV", "B", [(151.48, 33.39), (150.68, 35.49)]),
            ("Q4_DRV", "F", [(150.68, 35.49), (156.78, 40.29), (162.98, 46.89)]),
            ("Q4_DRV", "B", [(162.98, 46.89), (159.68, 49.99)]),
            ("Q4_DRV", "F", [(159.68, 49.99), (160.78, 51.49)]),
            ("Q4_DRV", "B", [(160.78, 51.49), (156.58, 54.69), (150.38, 61.39)]),
            ("Q4_DRV", "F", [(150.38, 61.39), (156.28, 70.79)]),
            ("Q4_DRV", "B", [(156.28, 70.79), (152.88, 74.99), (150.48, 88.29), (149.28, 89.29), (142.38, 92.99)]),
            ("Q4_DRV", "F", [(142.38, 92.99), (138.78, 93.19), (137.88, 92.26)]),
            ("Q4_DRV", "via", (160.58, 35.79)), ("Q4_DRV", "via", (151.48, 33.39)), ("Q4_DRV", "via", (150.68, 35.49)),
            ("Q4_DRV", "via", (162.98, 46.89)), ("Q4_DRV", "via", (159.68, 49.99)), ("Q4_DRV", "via", (160.78, 51.49)),
            ("Q4_DRV", "via", (150.38, 61.39)), ("Q4_DRV", "via", (156.28, 70.79)), ("Q4_DRV", "via", (142.38, 92.99)),
            # +5V to C17: its B.Cu link is the one Q4_DRV's escape from U9 crosses (the only way out); re-drawn north of it
            ("+5V", "B", [(152.52, 33.04), (151.22, 32.44), (147.85, 34.4)]),
            # +12V: the B.Cu piece that re-drawn +5V link crosses, hopped over on F.Cu
            ("+12V", "F", [(153.72, 32.21), (149.62, 32.21)]),
            ("+12V", "B", [(149.62, 32.21), (148.62, 32.21)]),
            ("+12V", "via", (153.72, 32.21)), ("+12V", "via", (149.62, 32.21)),
        ],
        preroute=["VIN_SNS"],   # its R85 / C133 branch routed and locked with the stop path
        gnd_pours=[("F.Cu", P_OUT, 0, 0.5), ("B.Cu", P_OUT, 0, 0.5)],
        edge_band=0.9,
    )


LAYOUTS = {"logic": logic, "power": power}
