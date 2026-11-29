"""W31a: the two safety boards' layouts (data only; rnd/kicad_pcb.py builds, routes and checks them).

Both boards sit in the base's 315° sector (front right), the free volume rnd/kicad_fit.py measures in the current base CAD:
an L-shaped column, x 46–174 / y −46…−110 plus x 46–108 / y −110…−174, free from z 34 to 119, and a 26 mm strip
y −53…−79 that runs on to x −54 between the battery tray and the w270 cartridge (z 34–82).
- POWER board (bottom, on the belly): the L + the strip; 2 layers, 2 oz. Board coordinates X 0…228, Y 0…128 (mm, from the
  bounding box's top-left; world x = X − 54, y = −46 − Y).
- LOGIC board (on 4 spacers above the power board's L, z ≥ 82): the L only; board coordinates X 0…128, Y 0…128
  (world x = X + 46, y = −46 − Y), i.e. the power board's X − 100.
The four shared mounting stacks (belly post → power board → spacer → logic board) are at power (103.5, 30), (224.5, 30),
(158.5, 124.5), (103.5, 124.5) = logic (3.5, 30), (124.5, 30), (58.5, 124.5), (3.5, 124.5).

Fixed parts are given as ref: (x, y, rot) for the footprint origin (pad 1, or the hole centre), or (x, y, rot, "tl") for the
courtyard's top-left corner.
"""
from __future__ import annotations

L_OUT = [(0, 0), (128, 0), (128, 64), (62, 64), (62, 128), (0, 128)]          # the L, logic-board coordinates
STACKS_L = [(3.5, 30.0), (124.5, 30.0), (58.5, 124.5), (3.5, 124.5)]            # shared mounting stacks (logic coordinates)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# ====================================================================== LOGIC board
def logic():
    fixed = {
        # harness connectors along the top edge (cables leave upward / toward the board edge)
        "J13": (1.0, 1.0, 0, "tl"), "J14": (20.0, 0.8, 0, "tl"), "J15": (38.6, 0.8, 0, "tl"), "J16": (57.2, 0.8, 0, "tl"),
        "J17": (69.4, 1.0, 0, "tl"), "J18": (80.4, 1.0, 0, "tl"),
        # J31 on the leg's inner edge, right above the power board's J30 (ribbon straight down)
        "J31": (50.0, 72.0, 0, "tl"),
    }
    for i, (x, y) in zip((6, 7, 8, 9), STACKS_L):
        fixed[f"H{i}"] = (x, y, 0)
    return dict(
        name="logic", file="safety_logic", outline=L_OUT, layers=2, cu_oz=1.0, fixed=fixed,
        blocked=[(x - 4.0, y - 4.0, x + 4.0, y + 4.0) for x, y in STACKS_L],
        passes=[],
        rest_regions=[(1.0, 15.5, 127.0, 63.0), (1.0, 63.0, 61.0, 127.0)], rest_gap=float(__import__("os").environ.get("PIP_PCB_GAP_L", "2.0")),
        zones=lambda: [], anchors=[], stitch=[], keep_pins=set(), drop_pins=set(), row=None, ties=(),
        gnd_pours=[("B.Cu", L_OUT, 0, 0.5), ("F.Cu", L_OUT, 0, 0.5)],
        edge_band=0.9,
    )


LAYOUTS = {"logic": logic}
