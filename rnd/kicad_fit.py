"""W31a: where can the safety board go in the base? Free-volume probe of the current base CAD (read only: rnd/parts/base.py,
covers.base_frame) for the board envelope that the base engineer has to provide.

The base's solids (base.module() without its power_board placeholder, plus the belly pan and wheel-well liners) are
voxelised on a 2 mm grid inside the skirt (r < 247, belly top … deck underside); for a horizontal board the free
footprint of a z band is the set of columns free over the whole band. The largest axis-aligned rectangle of free columns
(and the largest one rotated to each diagonal) is reported per sector and band. The harness routes (harness_cad) are not
obstacles: they follow the board.

    python -m rnd.kicad_fit            # → hardware/safety_board/out/fit.json + a table on stdout (≈ 2 min)
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "hardware" / "safety_board" / "out" / "fit.json"
PITCH = 2.0
R_IN = 247.0                      # skirt inner wall (base.R_SHELL − 2) less 1 mm
SKIP = {"power_board", "rim", "coupling", "cam_lever", "lidar", "bumper_light", "ballast_lid_l", "ballast_lid_r"}   # above the deck / outside the skirt
SKIP |= {"logic_board"}
SKIP_PREFIX = ("power_board",)    # W36c / W38a: the W31a stack itself (power_board*, logic_board) is what the fit probes for


def solids():
    from .parts import base, covers
    out = [(n, p) for n, p, _ in base.module() if n not in SKIP and not n.startswith(("skirt",) + SKIP_PREFIX)]
    out += [(n, p) for n, p, _ in covers.base_frame() if n.startswith(("liner", "belly"))]
    return out, base


def voxels(parts, base):
    """occupancy grid occ[ix, iy, iz] (True = solid or outside the skirt) over x, y ∈ ±250, z belly … deck top"""
    import trimesh
    z0, z1 = base.Z0, base.Z1
    xs = np.arange(-250 + PITCH / 2, 250, PITCH)
    zs = np.arange(z0 + PITCH / 2, z1, PITCH)
    occ = np.zeros((len(xs), len(xs), len(zs)), bool)
    X, Y = np.meshgrid(xs, xs, indexing="ij")
    occ |= (np.hypot(X, Y) > R_IN)[:, :, None]
    for name, p in parts:
        v, f = p.tessellate(0.5, 0.5)
        m = trimesh.Trimesh(np.array([(q.X, q.Y, q.Z) for q in v]), np.array(f), process=True)
        bb = m.bounds
        ix = np.where((xs >= bb[0][0] - PITCH) & (xs <= bb[1][0] + PITCH))[0]
        iy = np.where((xs >= bb[0][1] - PITCH) & (xs <= bb[1][1] + PITCH))[0]
        iz = np.where((zs >= bb[0][2] - PITCH) & (zs <= bb[1][2] + PITCH))[0]
        if not len(ix) or not len(iy) or not len(iz):
            continue
        # one vertical ray per column; the solid is between successive (entry, exit) crossings (parity)
        cx, cy = np.meshgrid(xs[ix], xs[iy], indexing="ij")
        org = np.stack([cx.ravel(), cy.ravel(), np.full(cx.size, bb[0][2] - 5.0)], -1)
        loc, ray, _ = m.ray.intersects_location(org, np.tile([0.0, 0.0, 1.0], (len(org), 1)), multiple_hits=True)
        sub = np.zeros((len(ix), len(iy), len(iz)), bool)
        zz = zs[iz]
        hits = {}
        for r, z in zip(ray, loc[:, 2]):
            hits.setdefault(int(r), []).append(z)
        for r, zl in hits.items():
            zl = np.unique(np.round(np.sort(zl), 4))
            a, b = divmod(r, len(iy))
            col = np.zeros(len(zz), bool)
            for k in range(0, len(zl) - 1, 2):
                col |= (zz >= zl[k] - PITCH / 2) & (zz <= zl[k + 1] + PITCH / 2)
            sub[a, b] = col
        occ[np.ix_(ix, iy, iz)] |= sub
        print(f"  {name}: {int(sub.sum())} cells", file=sys.stderr)
    return xs, zs, occ


def dilate(occ2):
    o = occ2.copy()
    o[1:, :] |= occ2[:-1, :]
    o[:-1, :] |= occ2[1:, :]
    o[:, 1:] |= occ2[:, :-1]
    o[:, :-1] |= occ2[:, 1:]
    return o


def max_rect(free):
    """largest all-True axis-aligned rectangle in a 2-D bool array: (area cells, i0, j0, i1, j1) (histogram method)"""
    n, m = free.shape
    h = np.zeros(m, int)
    best = (0, 0, 0, 0, 0)
    for i in range(n):
        h = np.where(free[i], h + 1, 0)
        st = []
        for j in range(m + 1):
            cur = h[j] if j < m else 0
            start = j
            while st and st[-1][1] >= cur:
                s, hh = st.pop()
                a = hh * (j - s)
                if a > best[0]:
                    best = (a, i - hh + 1, s, i, j - 1)
                start = s
            st.append((start, cur))
    return best


def rotate_free(free, xs, ang):
    """resample the free mask in a frame rotated by ang (deg): u along ang, v across"""
    a = math.radians(ang)
    ca, sa = math.cos(a), math.sin(a)
    U, Vv = np.meshgrid(xs, xs, indexing="ij")
    X, Y = U * ca - Vv * sa, U * sa + Vv * ca
    ix = np.clip(np.round((X - xs[0]) / PITCH).astype(int), 0, len(xs) - 1)
    iy = np.clip(np.round((Y - xs[0]) / PITCH).astype(int), 0, len(xs) - 1)
    inside = (np.abs(X) < 250) & (np.abs(Y) < 250)
    return free[ix, iy] & inside


SECTORS = {"315 (front right, today's power board)": (315.0, lambda X, Y: (X > 0) & (Y < 0)),
           "45 (front left, electronics tray)": (45.0, lambda X, Y: (X > 0) & (Y > 0)),
           "centre (over the battery, under the deck)": (0.0, lambda X, Y: (np.abs(X) < 110) & (np.abs(Y) < 110))}


def run():
    parts, base = solids()
    xs, zs, occ = voxels(parts, base)
    X, Y = np.meshgrid(xs, xs, indexing="ij")
    res = []
    bands = [(34.0, 79.0), (34.0, 99.0), (34.0, 119.0), (34.0, 149.0), (40.0, 85.0), (99.0, 135.0), (99.0, 129.0), (104.0, 137.0), (121.0, 149.0)]
    for name, (ang, sel) in SECTORS.items():
        for zlo, zhi in bands:
            k = (zs >= zlo) & (zs <= zhi)
            free = ~dilate(occ[:, :, k].any(axis=2)) & sel(X, Y)
            for rot in sorted({0.0, ang % 90.0, 45.0}):
                fr = rotate_free(free, xs, rot) if rot else free
                a, i0, j0, i1, j1 = max_rect(fr)
                w, h = (i1 - i0 + 1) * PITCH, (j1 - j0 + 1) * PITCH
                u0, v0 = xs[i0] - PITCH / 2, xs[j0] - PITCH / 2
                cu, cv = u0 + w / 2, v0 + h / 2
                cx, cy = (cu * math.cos(math.radians(rot)) - cv * math.sin(math.radians(rot)), cu * math.sin(math.radians(rot)) + cv * math.cos(math.radians(rot)))
                res.append(dict(sector=name, z=[zlo, zhi], rot_deg=rot, size_mm=[round(w), round(h)], area_mm2=round(w * h), centre=[round(cx, 1), round(cy, 1)],
                                u=[round(u0, 1), round(u0 + w, 1)], v=[round(v0, 1), round(v0 + h, 1)]))
                print(f"{name:45s} z {zlo:5.0f}–{zhi:5.0f}  rot {rot:4.0f}°  {w:5.0f} × {h:5.0f} mm  ({w * h:7.0f} mm²)  centre ({cx:6.1f}, {cy:6.1f})")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(dict(pitch_mm=PITCH, note="free rectangles for a horizontal board (2 mm skin); base CAD as of this commit", rects=res), indent=1) + "\n")
    np.savez_compressed(OUT.with_suffix(".npz"), xs=xs, zs=zs, occ=occ)
    return res


# W31a: the two boards (rnd/kicad_layouts.py outlines) as volumes in the base: (z0, z1, part)
# power: underside z 34 on 6 mm belly posts (bottom-side SMD + lead ends), tallest part C1 (4.7 mF snap-in, ≈ 45 mm
# ESTIMATE) → z 82 over the L; the strip's parts are ≤ 26 mm (Q6 + bar, the M5 studs with lugs) → z 62
# logic: on 4 spacers, underside z 85, tallest part the vertical JST-VH harness headers (≈ 17 mm) → z 104
BOARD_Z = {"power": [(34.0, 82.0, "L"), (34.0, 62.0, "strip")], "logic": [(85.0, 104.0, "L")]}


def world(name, pts):
    return [(x - 54.0, -46.0 - y) for x, y in pts] if name == "power" else [(x + 46.0, -46.0 - y) for x, y in pts]


def board_seats():
    """W39a: each board's own declared seats, {board: [(x, y, r, z_top)]}: the cells a board stands on are not obstacles to
    it. The power board sits on the 5 printed belly posts (base.PB_POSTS, Ø 2 × PB_POST_R, top z PB_Z = its underside); the
    logic board on the 4 M-F spacers, which solids() already leaves out with the power_board* stack (no seat cells)."""
    from .parts import base
    return {"power": [(x, y, base.PB_POST_R, base.PB_Z) for x, y in base.PB_POSTS], "logic": []}


def seat_mask(X, Y, zs, seats):
    """occupancy cells [ix, iy, iz] that are a declared seat: the columns whose centres are within r + 0.5 mm of a seat's
    axis (0.5 = the tessellation tolerance in voxels()), and only the cells up to its top (a cell is marked occupied up to
    PITCH / 2 past a surface: the first 2 mm cell over the top). Anything else in those columns still counts."""
    m = np.zeros(X.shape + (len(zs),), bool)
    for x, y, r, zt in seats:
        col = np.hypot(X - x, Y - y) <= r + 0.5
        m |= col[:, :, None] & (zs <= zt + PITCH / 2)[None, None, :]
    return m


def check_boards():
    """every 2 mm column inside each board outline (inset 2 mm) must be free over the board's z band in the saved occupancy
    (python -m rnd.kicad_fit first), less the board's own declared seat cells (board_seats); returns
    [(board, part, z band, free?, blocked columns, columns, seat columns excluded)]"""
    from matplotlib.path import Path as MPath
    from .kicad_layouts import LAYOUTS
    d = np.load(OUT.with_suffix(".npz"))
    xs, zs, occ = d["xs"], d["zs"], d["occ"]
    X, Y = np.meshgrid(xs, xs, indexing="ij")
    pts = np.stack([X.ravel(), Y.ravel()], -1)
    seats = board_seats()
    res = []
    for name, bands in BOARD_Z.items():
        outline = world(name, LAYOUTS[name]()["outline"])
        inside = MPath(outline).contains_points(pts, radius=-2.0).reshape(X.shape)
        if not inside.any():
            inside = MPath(outline).contains_points(pts, radius=2.0).reshape(X.shape)
        strip = X < 46.0
        own = seat_mask(X, Y, zs, seats.get(name, []))
        for z0, z1, part in bands:
            sel = inside & (strip if part == "strip" else ~strip)
            k = (zs >= z0) & (zs <= z1)
            band = occ[:, :, k]
            hit = sel & (band & ~own[:, :, k]).any(axis=2)
            seat = sel & (band & own[:, :, k]).any(axis=2)
            res.append((name, part, (z0, z1), not hit.any(), int(hit.sum()), int(sel.sum()), int(seat.sum())))
    return res


if __name__ == "__main__":
    import sys as _sys
    if "--check" in _sys.argv:
        for r in check_boards():
            print(f"{r[0]:6s} {r[1]:6s} z {r[2][0]:.0f}–{r[2][1]:.0f}: {'free' if r[3] else 'BLOCKED'} "
                  f"({r[4]} occupied of {r[5]} 2 mm columns inside the outline; {r[6]} own seat columns excluded)")
    else:
        run()
