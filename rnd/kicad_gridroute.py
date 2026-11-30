"""W36b: a raster router for one open connection of the power board (F.Cu / B.Cu + through vias), used to find the
`hand_routes` coordinates in rnd/kicad_layouts.py (it changes no board; the coordinates are then written into the layout).

    /usr/bin/python3 -m rnd.kicad_gridroute NET [--board file] [--frm REF.PIN] [--soft 30] [--rip GND --rippen 20]
                                                [--ripseg x0,y0,x1,y1;...] [--out route.json] [--png nopath.png]

Dijkstra on a 0.1 mm grid over both outer layers (through vias where both layers and the hole spacing allow) from the net's
smaller copper cluster (or the one holding --frm) to the rest. Obstacles: every other net's pads, tracks and vias at the class
clearance, every non-GND zone outline at its own clearance, keep-out areas, the board-edge band, the net-tie footprints; the GND
pours are not obstacles (they refill). --soft makes other signal nets' unlocked tracks passable at that extra cost per mm (the
crossed tracks are listed: hand_routes removes them and the leftover router re-joins their nets). The grid path is string-pulled
with an exact (shapely) clearance check and printed in board mm; KiCad's DRC on the result is the check that counts."""
import argparse
import json
import math
import sys

import numpy as np
import pcbnew
import scipy.sparse as sp
from PIL import Image, ImageDraw
from scipy.sparse import csgraph
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box
from shapely.strtree import STRtree

from rnd import kicad_pcb as K

ap = argparse.ArgumentParser()
ap.add_argument("net")
ap.add_argument("--board", default=None)
ap.add_argument("--res", type=float, default=0.1)
ap.add_argument("--pad", type=float, default=15.0)
ap.add_argument("--viacost", type=float, default=8.0)
ap.add_argument("--out", default=None)
ap.add_argument("--png", default=None, help="no path: where to write the reachability picture")
ap.add_argument("--margin", type=float, default=0.03)
ap.add_argument("--src", default=None, help="x,y,L: start at this point only")
ap.add_argument("--dst", default=None, help="x,y,L: end at this point only")
ap.add_argument("--rip", default="", help="comma list of nets whose unlocked tracks are not obstacles (reported if crossed)")
ap.add_argument("--frm", default=None, help="REF.PIN: route the cluster holding this pad to all the others")
ap.add_argument("--soft", type=float, default=0.0, help="unlocked signal tracks of other nets passable at this extra cost per mm")
ap.add_argument("--ripseg", default="", help="x0,y0,x1,y1;... these unlocked track segments are not obstacles")
ap.add_argument("--rippen", type=float, default=0.0)
ap.add_argument("--novia", default="", help="x0,y0,x1,y1;... no vias in these boxes")
a = ap.parse_args()
pro = json.loads(K.PRO.read_text())["net_settings"]
K._NETSET["v"] = pro
K.select("power")
b = pcbnew.LoadBoard(a.board or str(K.PCB))
OX, OY = K.OX, K.OY
NET = a.net
nc = {c["name"]: (c["clearance"], c["track_width"], c["via_diameter"], c["via_drill"]) for c in pro["classes"]}
pat = {p["pattern"]: p["netclass"] for p in (pro.get("netclass_patterns") or [])}
cls = lambda n: nc.get(pat.get(n, "Default"), nc["Default"])
CLR, W, VD, VDR = cls(NET)
M = a.margin
mm = lambda v: (pcbnew.ToMM(v.x) - OX, pcbnew.ToMM(v.y) - OY)
LAYS = {"F": pcbnew.F_Cu, "B": pcbnew.B_Cu}


def polyset_to_shapely(ps):
    out = []
    for i in range(ps.OutlineCount()):
        ol = ps.Outline(i)
        shell = [mm(ol.CPoint(k)) for k in range(ol.PointCount())]
        holes = []
        for h in range(ps.HoleCount(i)):
            hl = ps.Hole(i, h)
            holes.append([mm(hl.CPoint(k)) for k in range(hl.PointCount())])
        if len(shell) >= 3:
            out.append(Polygon(shell, [hh for hh in holes if len(hh) >= 3]).buffer(0))
    return out


def pad_geom(pd, lid):
    try:
        ps = pd.GetEffectivePolygon()
        g = polyset_to_shapely(ps)
        if g:
            return g[0] if len(g) == 1 else MultiPolygon(g).buffer(0)
    except Exception:
        pass
    bb = pd.GetBoundingBox()
    return box(pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY, pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY)


obst = {"F": [], "B": []}   # (geom, clearance)
ripc = {"F": [], "B": []}
RIP = set(x for x in a.rip.split(",") if x)
RIPSEG = [tuple(map(float, s.split(","))) for s in a.ripseg.split(";") if s]
own = []                     # (layers, geom)
holes = []                   # (xy, drill) of every hole
for fp in b.GetFootprints():
    for pd in fp.Pads():
        n = pd.GetNetname()
        if pd.GetDrillSize().x > 0:
            holes.append((mm(pd.GetPosition()), pcbnew.ToMM(pd.GetDrillSize().x)))
        pl = {L for L, lid in LAYS.items() if pd.IsOnLayer(lid)}
        if not pl:
            continue
        g = pad_geom(pd, None)
        if n == NET:
            own.append((pl, g, f"{fp.GetReference()}.{pd.GetNumber()}"))
        else:
            for L in pl:
                obst[L].append((g, max(CLR, cls(n)[0]) if n else CLR))
    if fp.GetReference() in K.NT_REFS:
        bb = fp.GetBoundingBox(False, False)
        g = box(pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY, pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY)
        for L in "FB":
            obst[L].append((g, 0.3))
for t in b.GetTracks():
    n = t.GetNetname()
    if t.GetClass() == "PCB_VIA":
        p = mm(t.GetPosition())
        holes.append((p, pcbnew.ToMM(t.GetDrillValue())))
        g = Point(p).buffer(pcbnew.ToMM(t.GetWidth()) / 2, 16)
        if n == NET:
            own.append(({"F", "B"}, g, "via"))
        else:
            for L in "FB":
                obst[L].append((g, max(CLR, cls(n)[0])))
    else:
        L = {pcbnew.F_Cu: "F", pcbnew.B_Cu: "B"}.get(t.GetLayer())
        if L is None:
            continue
        p0, p1 = mm(t.GetStart()), mm(t.GetEnd())
        g = LineString([p0, p1]).buffer(pcbnew.ToMM(t.GetWidth()) / 2, 8) if p0 != p1 else Point(p0).buffer(pcbnew.ToMM(t.GetWidth()) / 2)
        if n == NET:
            own.append(({L}, g, "trk"))
        elif (n in RIP or any(math.dist(p0, q[:2]) < 0.05 and math.dist(p1, q[2:]) < 0.05 or math.dist(p1, q[:2]) < 0.05 and math.dist(p0, q[2:]) < 0.05 for q in RIPSEG)) and not t.IsLocked():
            ripc[L].append((g, max(CLR, cls(n)[0]), n, p0, p1, 0.0))
        elif a.soft > 0 and n != "GND" and not t.IsLocked() and n not in K.PREROUTE + K.LAY.get("preroute", []) and (pat.get(n, "Default") != "POWER" or pcbnew.ToMM(t.GetWidth()) <= 0.3) and n not in K.LAY.get("planes", {}):
            ripc[L].append((g, max(CLR, cls(n)[0]), n, p0, p1, a.soft))
        else:
            obst[L].append((g, max(CLR, cls(n)[0])))
keep_t = {"F": [], "B": []}
keep_v = {"F": [], "B": []}
for z in b.Zones():
    for L, lid in LAYS.items():
        if not z.IsOnLayer(lid):
            continue
        gs = polyset_to_shapely(z.Outline())
        if z.GetIsRuleArea():
            if z.GetDoNotAllowTracks():
                keep_t[L] += gs
            if z.GetDoNotAllowVias():
                keep_v[L] += gs
            continue
        if z.GetNetname() in ("GND",):
            continue
        if z.GetNetname() == NET:
            continue
        c = max(CLR, pcbnew.ToMM(z.GetLocalClearance()))
        for g in gs:
            obst[L].append((g, c))
edge_band = K.LAY.get("edge_band", 0.6)
inside = K.outline_poly(edge_band)

# ---- clusters of own copper
par = list(range(len(own)))


def f(i):
    while par[i] != i:
        par[i] = par[par[i]]
        i = par[i]
    return i
for i in range(len(own)):
    for j in range(i + 1, len(own)):
        if own[i][0] & own[j][0] and own[i][1].intersects(own[j][1]):
            par[f(i)] = f(j)
cl = {}
for i in range(len(own)):
    cl.setdefault(f(i), []).append(i)
cls_list = sorted(cl.values(), key=len, reverse=True)
print(f"{NET}: {len(cls_list)} clusters:", [sorted({own[i][2] for i in c if own[i][2] not in ('trk', 'via')})[:6] + [len(c)] for c in cls_list])
if len(cls_list) < 2:
    sys.exit(0)
A, B_ = cls_list[1], cls_list[0]      # route the smaller one to the biggest
if a.frm:
    A = [c for c in cls_list if any(own[i][2] == a.frm for i in c)][0]
    B_ = [i for c in cls_list if c is not A for i in c]
if len(cls_list) > 2:
    print("more than 2 clusters: routing the 2nd biggest to the biggest")
ga = [(own[i][0], own[i][1]) for i in A]
gb = [(own[i][0], own[i][1]) for i in B_]
allg = [g for _, g in ga + gb]
xs = [c for g in allg for c in (g.bounds[0], g.bounds[2])]
ys = [c for g in allg for c in (g.bounds[1], g.bounds[3])]
x0, y0 = max(min(xs) - a.pad, -1), max(min(ys) - a.pad, -1)
x1, y1 = min(max(xs) + a.pad, K.BW + 1), min(max(ys) + a.pad, K.BH + 1)
R = a.res
nx, ny = int((x1 - x0) / R) + 1, int((y1 - y0) / R) + 1
print(f"window {x0:.1f},{y0:.1f} – {x1:.1f},{y1:.1f}: {nx} x {ny} cells")
win = box(x0, y0, x1, y1)


def raster(geoms, grow):
    img = Image.new("1", (nx, ny), 0)
    d = ImageDraw.Draw(img)
    for g, c in geoms:
        if not g.intersects(win.buffer(c + grow + 1)):
            continue
        gg = g.buffer(c + grow, 8)
        parts = gg.geoms if hasattr(gg, "geoms") else [gg]
        for p in parts:
            if p.is_empty:
                continue
            d.polygon([((x - x0) / R, (y - y0) / R) for x, y in p.exterior.coords], fill=1)
            if p.interiors:
                for h in p.interiors:
                    d.polygon([((x - x0) / R, (y - y0) / R) for x, y in h.coords], fill=0)
    return np.array(img, dtype=bool)


pm = R * 0.75 + M
blk_t = {L: raster(obst[L], W / 2 + pm) | raster([(g, 0) for g in keep_t[L]], W / 2 + pm) for L in "FB"}
blk_v = {L: raster(obst[L], VD / 2 + pm) | raster([(g, 0) for g in keep_v[L] + keep_t[L]], VD / 2 + pm) for L in "FB"}
img = Image.new("1", (nx, ny), 0)
dd = ImageDraw.Draw(img)
for p in ([inside.buffer(-(W / 2 + pm))] if inside.buffer(-(W / 2 + pm)).geom_type == "Polygon" else inside.buffer(-(W / 2 + pm)).geoms):
    dd.polygon([((x - x0) / R, (y - y0) / R) for x, y in p.exterior.coords], fill=1)
in_t = np.array(img, dtype=bool)
img = Image.new("1", (nx, ny), 0)
dd = ImageDraw.Draw(img)
for p in ([inside.buffer(-(VD / 2 + pm))] if inside.buffer(-(VD / 2 + pm)).geom_type == "Polygon" else inside.buffer(-(VD / 2 + pm)).geoms):
    dd.polygon([((x - x0) / R, (y - y0) / R) for x, y in p.exterior.coords], fill=1)
in_v = np.array(img, dtype=bool)
own_smd = [(g, CLR) for lays, g, nm in own if nm not in ("trk", "via") and len(lays) == 1]
hole_blk = raster(own_smd, VD / 2 + pm) | raster([(Point(p).buffer(0.01), (VDR + hd) / 2 + 0.3) for p, hd in holes], pm)
nob = [box(*map(float, s.split(","))) for s in a.novia.split(";") if s]
via_ok = in_v & ~blk_v["F"] & ~blk_v["B"] & ~hole_blk
if nob:
    via_ok &= ~raster([(g, 0) for g in nob], 0)
free = {L: in_t & ~blk_t[L] for L in "FB"}
soft_t = {L: a.soft * raster([(r[0], r[1]) for r in ripc[L] if r[5] > 0], W / 2 + pm) + a.rippen * raster([(r[0], r[1]) for r in ripc[L] if r[5] == 0], W / 2 + pm) for L in "FB"}
soft_v = a.soft * raster([(r[0], r[1]) for L in "FB" for r in ripc[L] if r[5] > 0], VD / 2 + pm) + a.rippen * raster([(r[0], r[1]) for L in "FB" for r in ripc[L] if r[5] == 0], VD / 2 + pm)


def own_cells(gl, L):
    img = Image.new("1", (nx, ny), 0)
    d = ImageDraw.Draw(img)
    for lays, g in gl:
        if L not in lays:
            continue
        gg = g.buffer(-0.05) if g.area > 0.3 else g
        parts = gg.geoms if hasattr(gg, "geoms") else [gg]
        for p in parts:
            if not p.is_empty:
                d.polygon([((x - x0) / R, (y - y0) / R) for x, y in p.exterior.coords], fill=1)
    return np.array(img, dtype=bool)


def pt_cells(s):
    x, y, L = s.split(",")
    m = np.zeros((ny, nx), bool)
    m[int(round((float(y) - y0) / R)), int(round((float(x) - x0) / R))] = True
    return {L: m, ("B" if L == "F" else "F"): np.zeros((ny, nx), bool)}


srcm = pt_cells(a.src) if a.src else {L: own_cells(ga, L) for L in "FB"}
dstm = pt_cells(a.dst) if a.dst else {L: own_cells(gb, L) for L in "FB"}
for L in "FB":
    free[L] |= srcm[L] | dstm[L]
N = nx * ny
idx = lambda L, j, i: ("FB".index(L)) * N + j * nx + i
rows, cols, wts = [], [], []
for L in "FB":
    fr = free[L]
    for dj, di, c in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.4142), (1, -1, 1.4142)):
        ci = max(0, -di)
        a_ = fr[0:ny - dj, ci:nx - max(0, di)]
        b2 = fr[dj:ny, ci + di:nx - max(0, di) + di]
        js, is_ = np.nonzero(a_ & b2)
        is_ = is_ + ci
        u = ("FB".index(L)) * N + js * nx + is_
        v = ("FB".index(L)) * N + (js + dj) * nx + (is_ + di)
        rows.append(u)
        cols.append(v)
        sm = soft_t[L]
        wts.append(c * R * (1 + np.maximum(sm[js, is_], sm[js + dj, is_ + di])))
vj, vi = np.nonzero(via_ok & free["F"] & free["B"])
rows.append(vj * nx + vi)
cols.append(N + vj * nx + vi)
wts.append(a.viacost + 2.0 * soft_v[vj, vi])
S, T = 2 * N, 2 * N + 1
for L in "FB":
    js, is_ = np.nonzero(srcm[L])
    rows.append(np.full(len(js), S))
    cols.append(("FB".index(L)) * N + js * nx + is_)
    wts.append(np.full(len(js), 1e-6))
    js, is_ = np.nonzero(dstm[L])
    rows.append(("FB".index(L)) * N + js * nx + is_)
    cols.append(np.full(len(js), T))
    wts.append(np.full(len(js), 1e-6))
r_ = np.concatenate(rows)
c_ = np.concatenate(cols)
w_ = np.concatenate(wts)
G = sp.csr_matrix((w_, (r_, c_)), shape=(2 * N + 2, 2 * N + 2))
dist, pred = csgraph.dijkstra(G, directed=False, indices=S, return_predecessors=True)
if not np.isfinite(dist[T]):
    print("NO PATH")
    d2, _ = csgraph.dijkstra(G, directed=False, indices=T, return_predecessors=True)
    rs, rt = np.isfinite(dist[:2 * N]), np.isfinite(d2[:2 * N])
    ims = []
    for li, L in enumerate("FB"):
        im = np.zeros((ny, nx, 3), np.uint8)
        im[free[L]] = (200, 200, 200)
        im[via_ok & free["F"] & free["B"]] = (150, 150, 255)
        im[rs[li * N:(li + 1) * N].reshape(ny, nx)] = (255, 120, 120)
        im[rt[li * N:(li + 1) * N].reshape(ny, nx)] = (120, 220, 120)
        im[srcm[L] | dstm[L]] = (0, 0, 0)
        ims.append(im)
    gap = np.full((ny, 8, 3), 255, np.uint8)
    if a.png:
        Image.fromarray(np.concatenate([ims[0], gap, ims[1]], 1)).resize(((2 * nx + 8) * 2, ny * 2)).save(a.png)
    print(f"reachable cells from A: {rs.sum()}, from B: {rt.sum()}; window origin {x0:.1f},{y0:.1f} res {R}")
    sys.exit(1)
k = pred[T]
path = []
while k != S and k >= 0:
    L = "FB"[k // N]
    r = k % N
    path.append(((float(x0 + (r % nx) * R), float(y0 + (r // nx) * R)), L))
    k = pred[k]
path.reverse()
print(f"path cost {dist[T]:.1f} mm, {len(path)} cells")

# exact check + string-pulling
st = {L: STRtree([g for g, _ in obst[L]]) for L in "FB"}


def ok_geom(L, g, half):
    for k_ in st[L].query(g.buffer(half + 2)):
        og, c = obst[L][int(k_)]
        if g.distance(og) < c + half + 0.03:
            return False
    if any(g.distance(kg) < half for kg in keep_t[L]):
        return False
    return inside.buffer(-half + 0.001).contains(g)


for end in (0, -1):                       # a path end on one of the net's pads: run on to the pad's centre
    pe, Le = path[end]
    for lays, g, nm in own:
        if nm not in ("trk", "via") and Le in lays and g.buffer(0.1).contains(Point(pe)):
            c_ = g.centroid
            if math.dist((c_.x, c_.y), pe) > 0.02:
                if end == 0:
                    path.insert(0, ((c_.x, c_.y), Le))
                else:
                    path.append(((c_.x, c_.y), Le))
            break
runs, vias = [], []
cur = [path[0]]
for p, L in path[1:]:
    if L != cur[-1][1]:
        vias.append(cur[-1][0])
        runs.append(cur)
        cur = [(cur[-1][0], L)]
    else:
        cur.append((p, L))
runs.append(cur)
segs = []
bad = 0
sst = {L: STRtree([r[0] for r in ripc[L]]) if ripc[L] else None for L in "FB"}


def soft_hits(L, g, half):
    if sst[L] is None:
        return set()
    return {int(k) for k in sst[L].query(g.buffer(half + 2)) if g.distance(ripc[L][int(k)][0]) < ripc[L][int(k)][1] + half}


for run in runs:
    L = run[0][1]
    pts = [p for p, _ in run]
    raw = [soft_hits(L, LineString([pts[i], pts[i + 1]]) if pts[i] != pts[i + 1] else Point(pts[i]), W / 2) for i in range(len(pts) - 1)]
    q, k_ = [pts[0]], 0
    while k_ < len(pts) - 1:
        nxt = k_ + 1
        for m in range(len(pts) - 1, k_ + 1, -1):
            g_ = LineString([pts[k_], pts[m]])
            if ok_geom(L, g_, W / 2) and soft_hits(L, g_, W / 2) <= set().union(*raw[k_:m]):
                nxt = m
                break
        q.append(pts[nxt])
        k_ = nxt
    for p, q_ in zip(q, q[1:]):
        if p != q_:
            okk = ok_geom(L, LineString([p, q_]), W / 2)
            bad += not okk
            segs.append((L, [round(p[0], 2), round(p[1], 2)], [round(q_[0], 2), round(q_[1], 2)], okk))
for v in vias:
    okv = ok_geom("F", Point(v), VD / 2) and ok_geom("B", Point(v), VD / 2) and not any(math.dist(v, hp) < (VDR + hd) / 2 + 0.3 for hp, hd in holes)
    bad += not okv
    print("via", [round(v[0], 2), round(v[1], 2)], "ok" if okv else "CONFLICT")
for s in segs:
    print("seg", s[0], s[1], s[2], "ok" if s[3] else "CONFLICT (near a pad: check)")
print("exact-check conflicts:", bad)
for s_ in segs:
    g_ = LineString([s_[1], s_[2]])
    for rg, rc, rn, q0, q1, _ in ripc[s_[0]]:
        if g_.distance(rg) < rc + W / 2:
            print("  crosses", rn, s_[0], [round(v, 2) for v in q0], [round(v, 2) for v in q1])
for v in vias:
    for L in "FB":
        for rg, rc, rn, q0, q1, _ in ripc[L]:
            if Point(v).distance(rg) < rc + VD / 2:
                print("  via hits", rn, L, [round(x, 2) for x in q0], [round(x, 2) for x in q1])
if a.out:
    json.dump(dict(net=NET, segs=[s[:3] for s in segs], vias=[[round(v[0], 2), round(v[1], 2)] for v in vias]), open(a.out, "w"))
