"""D37: our own touch module for ORCA's fingertips (first pass, 2026-12-29). Frame: that of the ORCA finger part (joint axis Y
at the origin, finger along +Z, pad side −X).

ORCA's touch hand bolts a bought sensor module into an open bay in its last finger part (orca_v2/touch: M-IP-Touch for index /
middle / ring, T-DP-Touch for the thumb) with 4 × M1.4 screws from the back. This module goes in the same bay, so no ORCA part
changes. It is three parts: a printed carrier, a 10 × 14 mm board with one MLX90393 (3-axis magnetic sensor), and a silicone
pad with a Ø3 × 1 magnet cast in it. Force moves the magnet over the sensor; rnd/touch_tip.py has the numbers.

The outside follows ORCA's plain fingertip skin, so the fingers close as on the plain hand. All bay, skin and screw figures
were measured on ORCA's published meshes / STEP @ 0ce2646 (hardware CC BY 4.0, © ORCA Dexterity)."""
from __future__ import annotations

import math

from build123d import Align, Box, Cylinder, Part, Plane, Polygon, Pos, RectangleRounded, Rot, Vector, extrude, loft

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
CLR = 0.2                                              # carrier to ORCA part, mm
BOARD = dict(w=10.0, l=14.0, t=0.8, chip=(3.0, 3.0, 0.9))      # MLX90393 QFN-16
MAGNET = dict(d=3.0, t=1.0)
# depths below the pad face: magnet top, carrier front face, board front; chip's sensing point 0.45 above the board (ESTIMATE)
DEPTH = dict(mag=2.3, split=5.5, board=7.0, sense=6.55)
TIPS = {
    # skin: (z, pad-side x, back x, half width); back_c / back_o: first ORCA surface behind the bay for |y| < ys / > ys; screws:
    # (y, x, z on the bay wall, axis tilt deg); tilt: pad plane against Z; face: pad face along the pad normal; zc: board centre
    "finger": dict(skin=[(16.6, -5.5, 9.6, 8.4), (20, -5.4, 9.6, 8.1), (24, -7.0, 9.4, 7.9), (28, -9.9, 8.4, 7.9), (32, -11.9, 5.7, 8.0),
                         (36, -13.0, 1.8, 7.7), (40, -12.6, -2.1, 6.6), (42, -11.3, -4.8, 5.4), (44, -8.4, -5.9, 2.5)],
                   back_c=[(16.6, 7.3), (18, 7.2), (20, 6.5), (22, 5.8), (24, 5.0), (26, 4.3), (28, 3.6), (28.5, 0.8), (33, 0.8), (34, -0.2), (36, -1.6), (38, -2.8), (40, -3.9), (42, -4.8), (44, -5.8)],
                   back_o=[(16.6, 5.7), (18, 5.9), (20, 6.1), (24, 6.1), (26, 5.7), (28, 4.8), (30, 3.3), (32, 1.6), (34, -0.2), (36, -1.6), (38, -2.8), (40, -3.9), (42, -4.8), (44, -5.8)],
                   screws=[(4.3, 6.6, 18.7, 20.0), (3.4, -3.5, 40.1, 30.0)], tilt=26.0, face=-3.3, zc=29.0, ys=5.65),
    "thumb": dict(skin=[(12.6, -7.0, 9.2, 10.0), (16, -7.3, 8.3, 10.0), (20, -7.5, 6.9, 9.8), (24, -7.0, 5.1, 8.6), (26, -6.2, 3.3, 7.6), (28, -4.6, 3.0, 6.0), (29.6, -2.0, 3.0, 3.4)],
                  back_c=[(12.6, 1.9), (13.4, 1.9), (13.5, 3.7), (16, 3.6), (20, 3.2), (24, 2.9), (26, 2.7), (29.6, 2.7)],
                  back_o=[(12.6, 5.0), (14, 5.0), (16, 4.5), (18, 4.0), (20, 3.6), (22, 3.2), (24, 3.0), (29.6, 3.0)],
                  screws=[(4.9, 3.9, 14.2, 5.0), (3.4, 2.9, 25.3, 5.0)], tilt=4.0, face=6.2, zc=20.3, ys=6.35)}


def _plane(t, depth) -> Plane:
    """Plane parallel to the pad, `depth` mm under its face, at the board centre; its normal points out of the pad, its x axis along the finger."""
    a = math.radians(t["tilt"])
    n, u = Vector(-math.cos(a), 0, -math.sin(a)), Vector(-math.sin(a), 0, math.cos(a))
    s = t["face"] - depth
    k = (t["zc"] - s * n.Z) / u.Z
    return Plane(origin=n * s + u * k, x_dir=u, z_dir=n)


def envelope(t) -> Part:
    fs = []
    for z, x0, x1, hw in t["skin"]:
        r = 0.48 * min(x1 - x0, 2 * hw)
        fs.append(Pos((x0 + x1) / 2, 0, z) * RectangleRounded(x1 - x0, 2 * hw, r))
    return loft(fs, ruled=True)


def _bay(t) -> Part:
    """The free space in front of the ORCA part, CLR off it."""
    def slab(back, y0, y1):
        return _prism([(-20, back[0][0])] + [(x - CLR, z) for z, x in back] + [(-20, back[-1][0])], y0, y1)
    return slab(t["back_c"], -t["ys"] - 0.05, t["ys"] + 0.05) + slab(t["back_o"], t["ys"], 12) + slab(t["back_o"], -12, -t["ys"])


def _prism(pts, y0, y1) -> Part:
    p = extrude(Plane.XZ * Polygon(*pts, align=None), y1 - y0)          # Plane.XZ extrudes toward −Y
    return Pos(0, y1, 0) * p


def _front(t, depth) -> Part:
    return _plane(t, depth) * Box(100, 100, 60, align=MIN)


def body(name) -> Part:
    t = TIPS[name]
    return envelope(t) & _bay(t)


def anchors(t):
    """Four dovetail holes that lock the silicone to the carrier (board frame x, y): past the board's ends on the finger, beside
    it on the wider, shorter thumb."""
    if t["tilt"] < 10:
        return [(x, y) for x in (-4.5, 2.5) for y in (-7.3, 7.3)]
    e = BOARD["l"] / 2 + 2.2
    return [(-e, 3.6), (-e, -3.6), (e, 2.6), (e, -2.6)]


def carrier(name) -> Part:
    t, b = TIPS[name], BOARD
    p = body(name) - _front(t, DEPTH["split"])
    pl = _plane(t, DEPTH["split"])
    dz = DEPTH["board"] - DEPTH["split"] + b["t"]
    p -= pl * Pos(0, 0, -dz) * Box(b["l"] + 0.4, b["w"] + 0.4, dz + 1, align=MIN)                    # board pocket
    p -= pl * Pos(-b["l"] / 2 + 0.8, 0, -dz - 1.2) * Box(3.0, 6.0, 1.3, align=MIN)                   # room for the 4 solder joints
    p -= pl * Pos(-b["l"] / 2 - 6, 0, -dz - 1.2) * Box(14, 2.6, 1.8, align=MIN)                      # wires to the bay's inner end, over ORCA's cable slot
    for x, y in anchors(t):
        p -= pl * Pos(x, y, -1.4) * Cylinder(0.9, 2, align=MIN)
        p -= pl * Pos(x, y, -2.6) * Cylinder(1.4, 1.3, align=MIN)
    for y, x, z, a in t["screws"]:                                                                      # M1.4 self-tapping, Ø1.1 pilots
        for s in (-1, 1):
            p -= Pos(x, s * y, z) * Rot(0, -90 - a, 0) * Pos(0, 0, -1) * Cylinder(0.55, 5.0, align=MIN)
    return p


def pad(name) -> Part:
    t, m = TIPS[name], MAGNET
    p = body(name) & _front(t, DEPTH["split"])
    pl = _plane(t, DEPTH["split"])
    b = BOARD
    p += pl * Pos(0, 0, -(DEPTH["board"] - DEPTH["split"])) * Box(b["l"], b["w"], DEPTH["board"] - DEPTH["split"] + 0.01, align=MIN)  # silicone fills down to the board
    for x, y in anchors(t):
        p += pl * Pos(x, y, -1.4) * Cylinder(0.9, 1.5, align=MIN) + pl * Pos(x, y, -2.6) * Cylinder(1.4, 1.2, align=MIN)
    return p - magnet(name) - board(name)


def magnet(name) -> Part:
    return _plane(TIPS[name], DEPTH["mag"] + MAGNET["t"]) * Cylinder(MAGNET["d"] / 2, MAGNET["t"], align=MIN)


def board(name) -> Part:
    b, pl = BOARD, _plane(TIPS[name], DEPTH["board"])
    return pl * Pos(0, 0, -b["t"]) * Box(b["l"], b["w"], b["t"], align=MIN) + pl * Box(*b["chip"], align=MIN)


def mould(name) -> Part:
    """Open casting mould (PLA): the pad's outside, face down. Pour 2.3 mm, set the magnet, fill, press the carrier + board on."""
    t = TIPS[name]
    pl = _plane(t, DEPTH["split"])
    block = pl * Box(44, 26, 9.5, align=MIN)
    return block - (body(name) & _front(t, DEPTH["split"] + 0.01))


def assembly(name):
    return [("carrier", carrier(name), "dark"), ("board", board(name), "green"), ("magnet", magnet(name), "steel"), ("pad", pad(name), "white")]
