"""D37 test print 1 (2026-12-29): the bag hook on a hand grip, one ORCA touch finger with our sensor holder and a dummy sensor, a hole gauge.
python -m rnd.test_print <ORCA M-IP-Touch.stl>  →  docs/print/test1/*.stl and T1_test_print.3mf (all pieces laid out, print side down)."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from build123d import (Align, Box, Cylinder, FontStyle, Part, Plane, Polygon, Pos, Rot, Text, chamfer, extrude)

from .parts import forearm_orca as fo
from .parts import touch_paxini as px

OUT = Path(__file__).resolve().parent.parent / "docs/print/test1"
MIN = (Align.CENTER, Align.CENTER, Align.MIN)


def _label(t, plane, size, depth=0.6):
    return extrude(plane * Text(t, size, font_style=FontStyle.BOLD), -depth)


def hook_tester() -> Part:
    """The forearm's hook, same profile and width, with its stem carried on into a 105 mm hand grip. Lies on its side."""
    h = fo.HOOK
    (z0, z1), t = h["z"], h["t"]
    x0, xf = -h["drop"], -h["drop"] + t
    xl, zs, zl = xf + h["lip"], z0 + t, z1 - t
    prof = [(62, z0 - 4), (x0, z0 - 4), (x0, z1), (xl, z1), (xl, zl - h["turn"]), (xl - 5, zl - h["turn"]), (xl - 5, zl), (xf, zl), (xf, zs),
            (-36, zs), (-36, z1), (-30, z1), (-30, zs), (62, zs)]                  # the short wall at x −36…−30 stands in for the motor can: the 24 mm mouth
    p = extrude(Plane.XY * Polygon(*[(x, z) for x, z in prof], align=None), h["y"])
    if p.bounding_box().min.Z < -1:
        p = Pos(0, 0, h["y"]) * p
    e = [q for q in p.edges() if abs(q.center().Y - (z0 + z1) / 2) < 12 and abs(q.center().X - xf) < 0.01 and q.length > 15]
    p = chamfer(e, 3.0) if e else p
    g = [q for q in p.edges() if q.center().X > -20 and abs(abs(q.center().Z - h["y"] / 2) - h["y"] / 2) < 0.01 and q.length > 60]
    p = chamfer(g, 2.0) if g else p
    return p - _label("T1-1", Plane((15, z0 + 3, h["y"])), 8)


def dummy_sensor() -> Part:
    """Stand-in with the maker's catalogue size (20 × 15 × 10 mm, rounded tip) and its four screw holes. Our own shape, not the maker's."""
    s, d = px.S, [(0, 10.0), (8, 9.9), (14, 8.6), (17.5, 6.5), (19.4, 3.5), (20, 1.5)]
    d2 = [(0, -7.5), (9, -7.5), (14, -6.6), (17.5, -4.8), (19.4, -2.4), (20, 0), (19.4, 2.4), (17.5, 4.8), (14, 6.6), (9, 7.5), (0, 7.5)]
    d3 = [(-7.5, 0), (7.5, 0), (7.5, 4), (6.2, 7.6), (3.2, 9.7), (0, 10.1), (-3.2, 9.7), (-6.2, 7.6), (-7.5, 4)]
    p = extrude(Plane.XZ * Polygon((0, 0), (20, 0), *[(x, z) for x, z in reversed(d)], align=None), 7.5, both=True)
    p = p & extrude(Plane.XY * Polygon(*d2, align=None), 12, both=True) & extrude(Plane.YZ * Polygon(*d3, align=None), 21, both=True)
    for x, y in s["holes"]:
        for q in (-1, 1):
            p -= Pos(x, q * y, -0.01) * Cylinder(0.6, 2.6, align=MIN)
    return p - _label("T1-3", Plane((0, 0, 4.6), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)), 4.6)


def gauge() -> Part:
    """Holes from tight to loose, left to right: M1.4 self-tap pilots, M3 and M5 clearance. One notch marks the tight end."""
    p = Pos(0, -4, 0) * Box(66, 42, 4, align=MIN) - _label("T1-4", Plane((0, -19, 4)), 7)
    for i, d in enumerate((1.0, 1.1, 1.2, 1.3, 1.4)):
        p -= Pos(-24 + 12 * i, 11, -1) * Cylinder(d / 2, 6, align=MIN)
    for i, d in enumerate((3.0, 3.2, 3.4, 3.6, 3.8)):
        p -= Pos(-24 + 12 * i, 2, -1) * Cylinder(d / 2, 6, align=MIN)
    for i, d in enumerate((5.0, 5.2, 5.4, 5.6, 5.8)):
        p -= Pos(-24 + 12 * i, -9, -1) * Cylinder(d / 2, 6, align=MIN)
    return p - Pos(-33, 17, -1) * Cylinder(4, 6, align=MIN)


def holder_flat() -> Part:
    return px.seat("finger").location.inverse() * px.holder("finger")


def mesh(p):
    import trimesh
    v, f = p.tessellate(0.03, 0.15)
    m = trimesh.Trimesh([(q.X, q.Y, q.Z) for q in v], f)
    m.merge_vertices()
    return m


def main():
    import trimesh
    OUT.mkdir(parents=True, exist_ok=True)
    M = dict(hook_tester=mesh(hook_tester()), sensor_holder=mesh(Rot(180, 0, 0) * holder_flat()), dummy_sensor=mesh(dummy_sensor()), hole_gauge=mesh(gauge()),
             orca_finger_M_IP_Touch=trimesh.load(sys.argv[1]))
    at = dict(hook_tester=(0, 0), sensor_holder=(-60, 55), dummy_sensor=(-25, 55), hole_gauge=(35, 63), orca_finger_M_IP_Touch=(-92, 55))
    num = dict(hook_tester="T1-1", sensor_holder="T1-2", dummy_sensor="T1-3", hole_gauge="T1-4", orca_finger_M_IP_Touch="T1-5")
    sc = trimesh.Scene()
    for n, m in M.items():
        lo, hi = m.bounds
        m.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
        m.export(OUT / ("T1-4_hole_gauge.stl" if n == "hole_gauge" else f"{n}.stl"))
        q = m.copy(); q.apply_translation([128 + at[n][0], 110 + at[n][1], 0])
        sc.add_geometry(q, node_name=f"{num[n]}_{n}", geom_name=f"{num[n]}_{n}")
        print(n, np.round(m.extents, 1), "watertight", m.is_watertight, round(abs(m.volume) / 1000, 1), "cm3, on bed", np.round(q.bounds[:, :2], 0).tolist())
    sc.export(OUT / "T1_test_print.3mf")


if __name__ == "__main__":
    main()
