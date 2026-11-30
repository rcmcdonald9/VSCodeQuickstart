"""Safety board PCB: footprints from the generated netlist, power-stage placement, power copper as zones, the logic
autorouted with Freerouting, DRC and fabrication outputs. Needs KiCad's python module, so it runs under the system
interpreter:

    /usr/bin/python3 -m rnd.kicad_pcb            # place + route + fill + DRC + fab (python -m rnd.kicad_board --pcb calls it)
    /usr/bin/python3 -m rnd.kicad_pcb --no-route # placement and copper only (no Freerouting)
    /usr/bin/python3 -m rnd.kicad_pcb --dsn-only # write out/route/safety_board.dsn and print the Freerouting command
    /usr/bin/python3 -m rnd.kicad_pcb --ses hardware/safety_board/out/route/safety_board.ses   # import a finished route
    /usr/bin/python3 -m rnd.kicad_pcb --continue # DSN of the routed board (tracks kept as wiring) for a second router run

Layout (W22b; docs/rnd/safety_board_kicad.md *PCB*):
- One heatsink row along the top edge (pins at y = 9, tabs to the edge): Q6 (ideal diode), Q9 (base switch), D7 + Q10
  (base clamp leg), Q1/D4, Q2/D5, Q3/D6 (arm clamp legs). Each net that carries current has a zone, one net per layer
  where pins interleave: arm clamp = VBUS on F.Cu over a solid PGND plane on B.Cu (parallel plates: the film cap C2,
  the diode cathodes and the MOSFET sources close the commutation loop through them), the drain of each leg an F.Cu
  island with its stud, the second diode anode bridged on B.Cu. Base: VBUS_B on F.Cu over the DRN_B island on B.Cu.
  Supply: F1_OUT on B.Cu, VIN on F.Cu (and B.Cu at J4).
- Every gate leaves its pin upward into a copper-free top strip (the 'gate highway') and runs to the drivers in the
  channel (x 58-88). The LM5069 sits in a pocket next to its sense resistor R79 so SENSE and VIN are Kelvin taps.
- The logic below y = 62 (and in the channel) is routed by Freerouting 1.9.0 (Specctra DSN / SES round trip). The
  router sees the power copper as keepouts (each zone shrunk by KEEP_IN mm) and, for the power nets, only the pins it can
  reach plus anchor vias placed inside the zones' edges; the zones are filled after routing and flow around its tracks.
  Logic GND is a B.Cu (and F.Cu) pour over the logic area, joined to PGND only at NT2 (C1-).
Freerouting jar: $PIP_FREEROUTING_JAR, else ~/.cache/pip_freerouting/freerouting-1.9.0.jar (downloaded from the
GitHub release if missing); it needs a display, so it runs under xvfb-run (apt-get install -y xvfb default-jre).
"""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

import pcbnew

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rnd.kicad_sexp import find, find_all, parse  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "hardware" / "safety_board"
FAB = OUT / "fab"
PCB = OUT / "safety_board.kicad_pcb"
KFP = Path("/usr/share/kicad/footprints")
OX, OY = 28.0, 10.0             # board origin in KiCad coordinates (mm)
FR_VER = "1.9.0"
FR_URL = f"https://github.com/freerouting/freerouting/releases/download/v{FR_VER}/freerouting-{FR_VER}.jar"
KEEP_IN = 0.8                   # router keepout = zone shrunk by this much; anchors sit in that band

# W31a: two boards (rnd/kicad_layouts.py). select() sets the module state below for one of them; every function here works
# on the selected board.
LAY = {}
FANNED = set()                  # SMD pins joined to an inner plane by a generator via (route() leaves them out)
BW = BH = 0.0                   # bounding box of the outline (mm)
CU = 0.070                      # outer copper (mm): 2 oz power board, 1 oz logic board
WORK = PRO_B = None
ROW = None                      # heatsink row pin line (power board) or None
KEEP_PINS, DROP_PINS = set(), set()
ANCHORS, STITCH = [], []
NT_REFS = ()

MM = pcbnew.FromMM


def V(x, y):
    return pcbnew.VECTOR2I(MM(OX + x), MM(OY + y))


def select(name):
    """make `name` (power / logic) the board the functions below work on"""
    global LAY, BW, BH, CU, PCB, WORK, PRO_B, ROW, KEEP_PINS, DROP_PINS, ANCHORS, STITCH, NT_REFS
    from rnd.kicad_layouts import LAYOUTS
    LAY = LAYOUTS[name]()
    xs, ys = [p[0] for p in LAY["outline"]], [p[1] for p in LAY["outline"]]
    BW, BH = max(xs), max(ys)
    CU = 0.035 * LAY["cu_oz"]
    PCB = OUT / f"{LAY['file']}.kicad_pcb"
    PRO_B = OUT / f"{LAY['file']}.kicad_pro"
    WORK = OUT / "out" / "route" / name
    ROW = LAY["row"]
    KEEP_PINS, DROP_PINS = set(LAY["keep_pins"]), set(LAY["drop_pins"])
    ANCHORS, STITCH, NT_REFS = list(LAY["anchors"]), list(LAY["stitch"]), tuple(LAY["ties"])
    return LAY


def outline_poly(inset=0.0):
    """the board outline as a shapely polygon (board mm), optionally inset"""
    from shapely.geometry import Polygon
    g = Polygon(LAY["outline"])
    return g.buffer(-inset, join_style=2) if inset else g


def zone_specs():
    """[(net, layer, polygon [(x, y) board mm], priority, clearance mm)]: the selected board's power copper"""
    Z = []
    for z in LAY["zones"]():
        net, layer, pts, prio = z[:4]
        clr = z[4] if len(z) > 4 else (0.5 if net in ("PGND", "GND") or net.startswith("DRN") or net == "Q9_D" else 1.0)
        Z.append((net, layer, pts, prio + 1, clr))      # priority 0 is the logic GND pour
    return Z


# ------------------------------------------------------------------ netlist
def board_nets():
    root = parse((OUT / "safety_board.net").read_text())
    comps = {}
    for c in find_all(find(root, "components"), "comp"):
        ref = str(find(c, "ref")[1])
        sp = find(c, "sheetpath")
        tst = find(c, "tstamps")
        comps[ref] = dict(fp=str(find(c, "footprint")[1]), value=str(find(c, "value")[1]),
                          path=str(find(sp, "tstamps")[1]) + str(tst[1]))
    pads = {}
    for n in find_all(find(root, "nets"), "net"):
        name = str(find(n, "name")[1])
        for nd in find_all(n, "node"):
            pads[(str(find(nd, "ref")[1]), str(find(nd, "pin")[1]))] = name
    return comps, pads


def load_fp(fpid):
    lib, name = fpid.split(":")
    fp = pcbnew.FootprintLoad(str(KFP / f"{lib}.pretty"), name)
    if fp is None:
        raise SystemExit(f"footprint {fpid} not found")
    return fp


def bbox_mm(fp):
    cy = fp.GetCourtyard(pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd)
    b = cy.BBox() if cy.OutlineCount() else fp.GetBoundingBox(False, False)
    return (pcbnew.ToMM(b.GetX()), pcbnew.ToMM(b.GetY()), pcbnew.ToMM(b.GetRight()), pcbnew.ToMM(b.GetBottom()))


def tht_pads_mm(fp, m=0.8):
    """bounding boxes (+ m mm) of a footprint's drilled pads: what a through-hole part occupies on the far side"""
    out = []
    for pd in fp.Pads():
        if pd.GetDrillSize().x > 0:
            b = pd.GetBoundingBox()
            out.append((pcbnew.ToMM(b.GetX()) - m, pcbnew.ToMM(b.GetY()) - m, pcbnew.ToMM(b.GetRight()) + m, pcbnew.ToMM(b.GetBottom()) + m))
    return out


def seg(board, layer, a, b, w=0.1):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(V(*a))
    s.SetEnd(V(*b))
    s.SetLayer(layer)
    s.SetWidth(MM(w))
    board.Add(s)


def ipc2221_width(i, dt=20.0, t_mm=CU, external=True):
    """IPC-2221 trace width (mm) for current i (A) at a dt (K) rise: I = k·dT^0.44·A^0.725, A in mil²"""
    k = 0.048 if external else 0.024
    area = (i / (k * dt ** 0.44)) ** (1 / 0.725)
    return area / (t_mm / 0.0254) * 0.0254


def shrink(pts, d):
    """inset a simple orthogonal-ish polygon by d (via KiCad's polygon set)"""
    sp = pcbnew.SHAPE_POLY_SET()
    sp.NewOutline()
    for x, y in pts:
        sp.Append(MM(OX + x), MM(OY + y))
    try:
        sp.Deflate(MM(d), 8, pcbnew.SHAPE_POLY_SET.ALLOW_ACUTE_CORNERS)
    except (AttributeError, TypeError):
        sp.Deflate(MM(d), 8)
    return sp


def lid(layer):
    return {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu, "In1.Cu": pcbnew.In1_Cu, "In2.Cu": pcbnew.In2_Cu}[layer]


def add_zone(board, nets, net, layer, pts, prio, clr):
    z = pcbnew.ZONE(board)
    z.SetLayer(lid(layer))
    z.SetNet(nets[net])
    z.SetAssignedPriority(prio)
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    z.SetLocalClearance(MM(clr))
    z.SetMinThickness(MM(0.3))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    ol = z.Outline()
    ol.NewOutline()
    for (a, b) in pts:
        ol.Append(MM(OX + a), MM(OY + b))
    board.Add(z)
    return z


def add_keepout(board, layer, poly, vias=False):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    z.SetDoNotAllowTracks(True)
    z.SetDoNotAllowVias(not vias)
    z.SetDoNotAllowCopperPour(False)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    z.SetLayer(lid(layer))
    z.Outline().Append(poly)
    board.Add(z)
    return z


def add_track(board, nets, net, pts, w=0.25, layer=None):
    """a fixed polyline (board mm) of one net; returns the segments"""
    out = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        tr = pcbnew.PCB_TRACK(board)
        tr.SetStart(V(x0, y0))
        tr.SetEnd(V(x1, y1))
        tr.SetWidth(MM(w))
        tr.SetLayer(pcbnew.F_Cu if layer is None else layer)
        tr.SetNet(nets[net])
        board.Add(tr)
        out.append(tr)
    return out


def add_via(board, nets, net, x, y, d=1.0, drill=0.5):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(V(x, y))
    v.SetWidth(MM(d))
    v.SetDrill(MM(drill))
    v.SetNet(nets[net])
    board.Add(v)
    return v


# ------------------------------------------------------------------ build: footprints, placement
def place(model, comps, pads):
    """footprints of the selected board: the fixed ones (power stage, connectors, holes), then shelf-packed passes, then the
    rest, then the swap optimiser (W27a) on the packed small parts"""
    mparts = {p["ref"]: p for p in model["parts"]}
    mine = {r for r in comps if mparts.get(r, {}).get("pcb") == LAY["name"]}
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(LAY["layers"])
    ds = board.GetDesignSettings()
    ds.SetBoardThickness(MM(1.6))
    nets = {}
    for name in sorted({n for k, n in pads.items() if k[0] in mine}):
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        nets[name] = ni
    pts = LAY["outline"]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        seg(board, pcbnew.Edge_Cuts, a, b)
    deco = {}       # decoupling cap → its IC (placed right after it)
    for p in model["parts"]:
        m = re.match(r"added: decoupling for (\S+)", p["origin"])
        if m and p["ref"] in mine:
            deco[p["ref"]] = m.group(1)
    FIXED = LAY["fixed"]
    sheet_order = ["power", "clamp", "logic", "base", "conn"]
    rest = sorted((r for r in mine if r not in FIXED), key=lambda r: (sheet_order.index(mparts[r]["sheet"]), mparts[r]["group"], r))
    order, done = [], set()
    for r in rest:                     # each IC followed by its decoupling capacitor(s)
        if r in done or r in deco:
            continue
        order.append(r)
        done.add(r)
        for c, ic in deco.items():
            if ic == r and c in comps:
                order.append(c)
                done.add(c)
    order += [r for r in rest if r not in done]
    fps = {}
    for ref in [r for r in FIXED if r in mine] + order:
        if ref in fps:
            continue
        c = comps[ref]
        fp = load_fp(c["fp"])
        fp.SetReference(ref)
        fp.SetValue(c["value"])
        fp.SetFPID(pcbnew.LIB_ID(*c["fp"].split(":")))
        fp.SetPath(pcbnew.KIID_PATH(c["path"]))
        for pad in fp.Pads():
            n = pads.get((ref, pad.GetNumber()))
            if n:
                pad.SetNet(nets[n])
        board.Add(fp)
        fps[ref] = fp
    missing = [r for r in FIXED if r not in mine]
    if missing:
        raise SystemExit(f"{LAY['name']} board: fixed parts not on this board: {missing}")
    occupied, occ_b, occ_bs = [], [], []   # W31a: top side (and through-hole); bottom side (all); bottom-side SMD parts only
    for ref, spec in FIXED.items():
        x, y, rot = spec[:3]
        fp = fps[ref]
        fp.SetOrientationDegrees(rot)
        if len(spec) > 3 and spec[3] == "tl":       # courtyard top-left at (x, y)
            fp.SetPosition(V(0, 0))
            b0 = bbox_mm(fp)
            fp.SetPosition(V(x - (b0[0] - OX), y - (b0[1] - OY)))
        else:
            fp.SetPosition(V(x, y))
        occupied.append(bbox_mm(fp))
        occ_b.extend(tht_pads_mm(fp))                  # through-hole pads (and holes) take room on the bottom side too
    n_fixed = len(occupied)
    for x0, y0, x1, y1 in LAY["blocked"]:          # copper / keep-outs the packer must leave alone (board mm)
        occupied.append((OX + x0, OY + y0, OX + x1, OY + y1))
    for x0, y0, x1, y1 in LAY.get("blocked_b", []):
        occ_b.append((OX + x0, OY + y0, OX + x1, OY + y1))
    blocked_abs = occupied[n_fixed:]
    edge = outline_poly(0.6)
    from shapely.geometry import box as _box

    def pack(refs, regions, gap, use_blocked=True, side="F"):
        left = []
        for ref in refs:
            if ref not in fps:
                continue
            fp = fps[ref]
            tht = any(pd.GetDrillSize().x > 0 for pd in fp.Pads())
            bottom = side == "B" and not tht
            if bottom != fp.IsFlipped():               # W31a: also back to the top for a part a bottom-side pass left over
                fp.Flip(fp.GetPosition(), False)
            occ = occ_b if bottom else occupied
            fp.SetPosition(V(0, 0))
            b0 = bbox_mm(fp)
            w, h = b0[2] - b0[0], b0[3] - b0[1]
            ok = False
            for (rx0, ry0, rx1, ry1) in regions:
                y = ry0
                while y + h <= ry1 and not ok:
                    x = rx0
                    while x + w <= rx1:
                        fp.SetPosition(V(x - (b0[0] - OX), y - (b0[1] - OY)))
                        b = bbox_mm(fp)
                        if (edge.contains(_box(b[0] - OX, b[1] - OY, b[2] - OX, b[3] - OY))
                                and all(b[2] + gap <= o[0] or b[0] >= o[2] + gap or b[3] + gap <= o[1] or b[1] >= o[3] + gap for o in occ
                                        if use_blocked or not any(o is q for q in blocked_abs))
                                and (not tht or all(b[2] + gap <= o[0] or b[0] >= o[2] + gap or b[3] + gap <= o[1] or b[1] >= o[3] + gap
                                                    for o in (occ_bs if LAY.get("bottom_side") else occ_b)))):
                            occ.append(b)
                            if bottom:
                                occ_bs.append(b)
                            if tht:
                                occ_b.extend(tht_pads_mm(fp))
                            ok = True
                            break
                        x += 0.5
                    y += 0.5
                if ok:
                    break
            if not ok:
                left.append(ref)
        return left
    placed = set(FIXED)
    rem = []
    for ps in LAY["passes"]:
        refs, regions, gap, use_blocked = ps[:4]
        side = ps[4] if len(ps) > 4 else "F"
        if refs == "*":                                 # everything not placed yet
            refs = [r for r in order if r not in placed]
        sel = [r for r in rem + list(refs) if r in fps and r not in placed]
        sel += [c for c, ic in deco.items() if ic in refs and c not in sel and c not in placed]
        rem = pack(sel, regions, gap, use_blocked, side)
        placed |= set(sel) - set(rem)
    logic = rem + [r for r in order if r not in placed and r not in rem]
    rem = pack(logic, LAY["rest_regions"], LAY["rest_gap"], True, LAY.get("rest_side", "F"))
    if rem:
        raise SystemExit(f"{LAY['name']} board: no room for {rem}")
    swap_optimize(fps, [r for r in fps if r not in FIXED and r not in LAY.get("no_swap", ())], deco,
                  seed=int(os.environ.get("PIP_PCB_SWAPSEED", LAY.get("swap_seed", 27))))   # W31a: a layout may pick its seed
    return board, nets, fps


# W27a: the shelf packer places parts in sheet / group order with no regard for their connections, which left long logic
# runs that Freerouting could not finish (W22b: 53 open). This swaps equal-size footprints (0603 for 0603, SOT-23-5 for
# SOT-23-5, ...) to shorten the nets (half-perimeter wire length, simulated annealing, fixed seed): the slots stay where the
# packer put them, so nothing new can overlap. The clamp / stop-path nets count triple; each decoupling capacitor is tied to
# its IC by a virtual net, the rails (poured GND, routed +3V3 / +3V3_T / +12V / +5V) are left out of the length.
CRIT_NETS = {"CLAMP_CMD": 3.0, "BCLAMP_CMD": 3.0, "G_B": 3.0, "U8_OUT": 3.0, "FORCE": 3.0, "LATCH": 3.0, "FORCE_B": 2.0, "OV": 2.0, "OV_B": 2.0,
             "U16_Q": 2.0, "U24_Q": 2.0, "SW_A": 2.0, "SW_B": 2.0, "EN_A": 2.0, "EN_B": 2.0}
PREROUTE = ["CLAMP_CMD", "BCLAMP_CMD", "G_B", "U8_OUT", "FORCE", "LATCH"]   # the brief's clamp / stop-path nets (pre-routed, locked)
RAILS = {"GND", "PGND", "+3V3", "+3V3_T", "+12V", "+5V", "+24V_L", "VIN", "VBUS", "VBUS_B"}


def swap_optimize(fps, movable, deco, iters=None, seed=27):
    import math as _m
    import random
    rng = random.Random(seed)
    iters = iters or int(os.environ.get("PIP_PCB_SWAPS", "120000"))
    pos, pads, cls = {}, {}, {}
    for ref, fp in fps.items():
        p = fp.GetPosition()
        pos[ref] = (pcbnew.ToMM(p.x), pcbnew.ToMM(p.y))
        pads[ref] = [(pd.GetNetname(), pcbnew.ToMM(pd.GetPosition().x) - pos[ref][0], pcbnew.ToMM(pd.GetPosition().y) - pos[ref][1])
                     for pd in fp.Pads() if pd.GetNetname()]
    for ref in movable:
        b = bbox_mm(fps[ref])
        cls.setdefault((round(b[2] - b[0], 1), round(b[3] - b[1], 1), len(pads[ref]), fps[ref].IsFlipped()), []).append(ref)
    nets, w = {}, {}
    for ref, pl in pads.items():
        for n, dx, dy in pl:
            if n not in RAILS:
                nets.setdefault(n, []).append((ref, dx, dy))
    for c, ic in deco.items():                     # virtual net: a decoupling capacitor stays at its IC
        if c in pads and ic in pads:
            n = f"~dec~{c}"
            nets[n] = [(c, 0.0, 0.0), (ic, 0.0, 0.0)]
            w[n] = 1.5
    nets = {n: v for n, v in nets.items() if len({r for r, _, _ in v}) > 1}
    by_ref = {}
    for n, v in nets.items():
        for r, _, _ in v:
            by_ref.setdefault(r, set()).add(n)

    def hp(n):
        xs = [pos[r][0] + dx for r, dx, dy in nets[n]]
        ys = [pos[r][1] + dy for r, dx, dy in nets[n]]
        return (max(xs) - min(xs) + max(ys) - min(ys)) * w.get(n, CRIT_NETS.get(n, 1.0))
    cur = {n: hp(n) for n in nets}
    total0 = sum(cur.values())
    groups = [g for g in cls.values() if len(g) > 1]
    weights = [len(g) for g in groups]
    t0, t1 = 20.0, 0.05
    for k in range(iters):
        T = t0 * (t1 / t0) ** (k / iters)
        g = rng.choices(groups, weights)[0]
        a, b = rng.sample(g, 2)
        aff = by_ref.get(a, set()) | by_ref.get(b, set())
        old = sum(cur[n] for n in aff)
        pos[a], pos[b] = pos[b], pos[a]
        new_v = {n: hp(n) for n in aff}
        d = sum(new_v.values()) - old
        if d <= 0 or rng.random() < _m.exp(-d / T):
            cur.update(new_v)
        else:
            pos[a], pos[b] = pos[b], pos[a]
    for ref in movable:
        x, y = pos[ref]
        fps[ref].SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    print(f"placement swaps: weighted half-perimeter length {total0:.0f} → {sum(cur.values()):.0f} mm ({len(groups)} size classes, {iters} tries)")


def zones(board, nets):
    return [add_zone(board, nets, *z) for z in zone_specs()]


# ------------------------------------------------------------------ Freerouting round trip
def jar():
    p = Path(os.environ.get("PIP_FREEROUTING_JAR", Path.home() / ".cache" / "pip_freerouting" / f"freerouting-{FR_VER}.jar"))
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        print(f"downloading {FR_URL}")
        urllib.request.urlretrieve(FR_URL, p)
    return p


def route(board_path, nets_all, passes=30, ses_in=None, dsn_only=False):
    """DSN with keepouts for the power copper, power pins the zones already join left out, anchors kept; SES back."""
    WORK.mkdir(parents=True, exist_ok=True)
    b = pcbnew.LoadBoard(str(board_path))
    netclasses(b, margin=0.02)
    if os.environ.get("PIP_FR_UNLOCK") == "1":   # W27a: a continuation DSN with "fix" wiring made Freerouting 1.9 hang at load
        for tr in b.GetTracks():
            tr.SetLocked(False)
    clear_r = float(os.environ.get("PIP_FR_CLEAR", "0"))
    if clear_r > 0:                      # W31a (--continue): unlocked wiring within clear_r mm of each open connection's ends (the
        rpt = OUT / f"{LAY['file']}_drc.rpt"     # saved board's DRC report) is removed, so the next run has room to re-route the area
        from shapely.geometry import LineString as _l2, Point as _p2
        pts_o = []
        for blk in rpt.read_text().split("[unconnected_items]")[1:]:
            pts_o += [(float(x), float(y)) for x, y in re.findall(r"@\(([-\d.]+) mm, ([-\d.]+) mm\)", blk.split("\n[")[0])]
        n_cl = 0
        for tr in list(b.GetTracks()):
            if tr.IsLocked():
                continue
            if tr.GetClass() == "PCB_VIA":
                g = _p2(pcbnew.ToMM(tr.GetPosition().x), pcbnew.ToMM(tr.GetPosition().y))
            else:
                a = (pcbnew.ToMM(tr.GetStart().x), pcbnew.ToMM(tr.GetStart().y))
                e = (pcbnew.ToMM(tr.GetEnd().x), pcbnew.ToMM(tr.GetEnd().y))
                g = _l2([a, e]) if a != e else _p2(a)
            if any(g.distance(_p2(p)) < clear_r for p in pts_o):
                b.Delete(tr)
                n_cl += 1
        print(f"{LAY['name']}: unlocked wiring removed round {len(pts_o)} open-connection ends (r {clear_r} mm): {n_cl} items")
    for tr in list(b.GetTracks()):       # zero-length tracks (left by Freerouting's own SES) make Freerouting 1.9 hang on a reload
        if tr.GetClass() == "PCB_TRACK" and tr.GetStart() == tr.GetEnd():
            b.Delete(tr)
    for z in list(b.Zones()):            # a routed board (--continue): the router sees keepouts, not the filled copper
        b.Delete(z)
    edge = LAY.get("edge_band", 0.9)     # board-edge band the router must keep out of (DRC edge clearance 0.5 mm)
    inner = outline_poly(edge)
    from shapely.geometry import LineString as _ls, Point as _pt
    for tr in list(b.GetTracks()):       # earlier routes inside it are dropped and routed again (by the track's own shape)
        a = (pcbnew.ToMM(tr.GetStart().x) - OX, pcbnew.ToMM(tr.GetStart().y) - OY)
        e = (pcbnew.ToMM(tr.GetEnd().x) - OX, pcbnew.ToMM(tr.GetEnd().y) - OY)
        g = (_ls([a, e]) if a != e else _pt(a)).buffer(pcbnew.ToMM(tr.GetWidth()) / 2)
        if not inner.contains(g):
            b.Delete(tr)
    pts = LAY["outline"]
    for layer in ("F.Cu", "B.Cu"):       # W31a: a strip along every outline edge (the outlines are L / T shaped)
        for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]):
            a, c, d, e = min(x0, x1) - edge, min(y0, y1) - edge, max(x0, x1) + edge, max(y0, y1) + edge
            sp = pcbnew.SHAPE_POLY_SET()
            sp.NewOutline()
            for x, y in ((a, c), (d, c), (d, e), (a, e)):
                sp.Append(MM(OX + x), MM(OY + y))
            add_keepout(b, layer, sp)
    netmap = {n: b.FindNet(n) for n in nets_all}
    specs = zone_specs()
    full = []
    for net, layer, pts, prio, clr in specs:
        sp = pcbnew.SHAPE_POLY_SET()
        sp.NewOutline()
        for x, y in pts:
            sp.Append(MM(OX + x), MM(OY + y))
        full.append((net, layer, sp))
    # escapes: every pad in the heatsink row that a zone does not connect leaves upward into the top strip (gates)
    esc = pcbnew.SHAPE_POLY_SET()
    drop = set()
    for fp in b.GetFootprints():
        for pad in fp.Pads():
            net = pad.GetNetname()
            if not net:
                continue
            pos = pad.GetPosition()
            layers = [ly for ly in ("F.Cu", "B.Cu", "In1.Cu", "In2.Cu") if (LAY["layers"] == 4 or ly[0] != "I") and pad.IsOnLayer(lid(ly))]
            pin = f"{fp.GetReference()}-{pad.GetNumber()}"
            if ((any(k[0] == net and k[1] in layers and k[2].Contains(pos) for k in full) and pin not in KEEP_PINS) or pin in DROP_PINS
                    or pin in FANNED):
                drop.add(pin)            # the zone joins it: the router leaves it alone
            elif ROW is not None and any(abs(pcbnew.ToMM(pos.y) - OY - r) < 0.5 for r in ROW):
                x = pcbnew.ToMM(pos.x) - OX
                esc.NewOutline()
                r = next(r for r in ROW if abs(pcbnew.ToMM(pos.y) - OY - r) < 0.5)
                for (a, c) in ((x - 1.6, r - 9.0), (x + 1.6, r - 9.0), (x + 1.6, r + 1.8), (x - 1.6, r + 1.8)):
                    esc.Append(MM(OX + a), MM(OY + c))
    if LAY["layers"] == 4:              # W31a: the inner layers are planes: the router gets a 2-layer board (with keep-outs on
        b.SetCopperLayerCount(2)        # In1 / In2, Freerouting 1.9 placed no via at all); its through vias come back through
    for net, layer, pts, prio, clr in specs:
        if layer.startswith("In"):
            continue
        sp = shrink(pts, KEEP_IN)
        if esc.OutlineCount():
            sp.BooleanSubtract(esc, pcbnew.SHAPE_POLY_SET.PM_FAST)
        if sp.OutlineCount():
            add_keepout(b, layer, sp)
    for ref in NT_REFS:                  # no foreign track across the net-tie copper between the two pads
        fp = b.FindFootprintByReference(ref)
        pa = [pd.GetPosition() for pd in fp.Pads()]
        cx, cy = (pa[0].x + pa[1].x) // 2, (pa[0].y + pa[1].y) // 2
        horiz = abs(pa[0].x - pa[1].x) > abs(pa[0].y - pa[1].y)
        r_pad = fp.Pads()[0].GetSize().x / 2                     # W27a: sized to the tie (NT3 is the 0.5 mm one: its pads stay reachable)
        d_half = max(abs(pa[0].x - pa[1].x), abs(pa[0].y - pa[1].y)) / 2
        along, across = max(MM(0.05), int(d_half - r_pad)), int(r_pad + MM(0.3))
        hx, hy = (along, across) if horiz else (across, along)
        sp = pcbnew.SHAPE_POLY_SET()
        sp.NewOutline()
        for x, y in ((cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)):
            sp.Append(int(x), int(y))
        add_keepout(b, "F.Cu", sp)
    dsn, ses = WORK / f"{LAY['file']}.dsn", WORK / f"{LAY['file']}.ses"
    if ses_in:                       # W31a: importing a session: keep the DSN it was routed from (with its locked wiring)
        return Path(ses_in), len(drop)
    if not pcbnew.ExportSpecctraDSN(b, str(dsn)):
        raise SystemExit("DSN export failed")
    t = dsn.read_text()

    def fix_pins(m):
        pins = [p for p in m.group(2).split() if p.strip('"') not in drop]
        return m.group(1) + " ".join(pins) + ")"
    t = re.sub(r"(\(pins )([^)]*)\)", fix_pins, t)
    dsn.write_text(t)
    (WORK / "dropped_pins.txt").write_text("\n".join(sorted(drop)) + "\n")
    if ses_in:                       # a SES routed earlier from this same DSN (long runs go in the background)
        return Path(ses_in), len(drop)
    cmd = ["xvfb-run", "-a", "java", "-jar", str(jar()), "-de", str(dsn), "-do", str(ses), "-mp", str(passes), "-mt", "1", "-oit", "100"]
    if dsn_only:
        print("DSN written; route it with:", " ".join(cmd), f"(cwd {WORK}), then /usr/bin/python3 -m rnd.kicad_pcb --ses {ses}")
        raise SystemExit(0)
    if ses.exists():
        ses.unlink()
    print("freerouting:", " ".join(cmd[3:]))
    log = WORK / "freerouting.log"
    with open(log, "w") as fh:
        subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT, cwd=WORK, timeout=7200)
    if not ses.exists():
        raise SystemExit(f"Freerouting wrote no SES (see {log})")
    return ses, len(drop)


# ------------------------------------------------------------------ net classes
PRO = OUT / "safety_board.kicad_pro"
_NETSET = {}


def netclasses(board, margin=0.0):
    """Net classes from the project file rnd/kicad_board.py wrote (pcbnew's standalone LoadBoard does not apply them,
    and its Save rewrites the .kicad_pro without them: main() puts them back). margin adds to every clearance (router)."""
    ns_json = _NETSET.get("v")
    if ns_json is None:
        return
    ns = board.GetDesignSettings().m_NetSettings
    classes = {}
    for c in ns_json["classes"]:
        nc = ns.m_DefaultNetClass if c["name"] == "Default" else pcbnew.NETCLASS(c["name"])
        nc.SetClearance(MM(c["clearance"] + margin))
        nc.SetTrackWidth(MM(c["track_width"]))
        nc.SetViaDiameter(MM(c["via_diameter"]))
        nc.SetViaDrill(MM(c["via_drill"]))
        if c["name"] != "Default":
            ns.m_NetClasses[c["name"]] = nc
        classes[c["name"]] = nc
    pat = {a["pattern"]: a["netclass"] for a in (ns_json.get("netclass_patterns") or [])}
    for name, ni in board.GetNetsByName().items():
        ni.SetNetClass(classes.get(pat.get(str(name), "Default"), classes["Default"]))


def restore_pro():
    """pcbnew's Save rewrites the .kicad_pro without the net classes: put them back after every save"""
    if "v" in _NETSET and PRO_B is not None and PRO_B.exists():
        pro2 = json.loads(PRO_B.read_text())
        pro2["net_settings"] = _NETSET["v"]
        PRO_B.write_text(json.dumps(pro2, indent=2) + "\n")


# ------------------------------------------------------------------ main
def main(argv=None):
    """W31a: `--board power|logic` (default: both, one after the other); the other switches act on the selected board"""
    argv = sys.argv[1:] if argv is None else argv
    pro = json.loads(PRO.read_text())
    if len(pro.get("net_settings", {}).get("classes", [])) > 1:
        _NETSET["v"] = pro["net_settings"]
    else:
        raise SystemExit("safety_board.kicad_pro has no net classes: run python -m rnd.kicad_board first")
    if "--fab-index" in argv and "--board" not in argv:      # only fab/'s top level (schematic PDF, BOM CSV)
        fab_index()
        return
    names = argv[argv.index("--board") + 1].split(",") if "--board" in argv else ["power", "logic"]
    if "--patch" in argv:                # W31a: the leftover router (with rip-up) on the saved, routed board, then fill, DRC, fab
        for name in names:
            select(name)
            patch_only()
        return
    if "--ses" in argv and len(names) != 1:
        raise SystemExit("--ses needs --board power|logic")
    for name in names:
        select(name)
        if "--continue" in argv:         # DSN of the current routed board (its tracks as wiring): a second router run finishes it
            comps, pads = board_nets()
            route(PCB, sorted(set(pads.values())), passes=int(os.environ.get("PIP_FR_PASSES", "30")), dsn_only=True)
            continue
        build(argv)
    if len(names) == 2 or "--fab-index" in argv:
        fab_index()


def build(argv):
    model = json.loads((OUT / "out" / "model.json").read_text())
    comps, pads = board_nets()
    board, nets, fps = place(model, comps, pads)
    for net, x, y in ANCHORS:
        add_via(board, nets, net, x, y)
    padboxes = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            padboxes.append((pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY, pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY))
    for net, x0, y0, x1, y1, p in STITCH:
        x = x0
        while x <= x1 + 1e-6:
            y = y0
            while y <= y1 + 1e-6:
                if all(x < a - 1.6 or x > c + 1.6 or y < b_ - 1.6 or y > d + 1.6 for a, b_, c, d in padboxes):
                    add_via(board, nets, net, x, y)
                y += p
            x += p
    if LAY.get("planes") and "--ses" not in argv:     # with --ses the routed DSN's locked wiring is added back (import_dsn_fixed)
        netclasses(board)
        for ft in LAY.get("fixed_tracks", []):          # W31a: hand-placed tracks (power: the U21 Kelvin pair at R79, U1's F1_OUT pins)
            add_track(board, nets, ft[0], ft[1], layer=pcbnew.B_Cu if len(ft) > 2 and ft[2] == "B" else None)
        for net, x, y in LAY.get("fixed_vias", []):
            add_via(board, nets, net, x, y, d=0.8, drill=0.4)
        n_rl = row_links(board, nets)
        print(f"{LAY['name']}: same-net pins split by another pin joined under the part's body: {n_rl}")
        n_f, failed = fanout(board)
        for tr in board.GetTracks():
            tr.SetLocked(True)
        print(f"{LAY['name']}: SMD pads joined to their inner plane by a via: {n_f}; not fanned (left to the router): {failed}")
    board.Save(str(PCB))
    restore_pro()
    t = PCB.read_text()     # stackup: outer copper weight (text edit of the saved setup block; KiCad reads it back)
    stack = ('(stackup\n      (layer "F.SilkS" (type "Top Silk Screen"))\n      (layer "F.Paste" (type "Top Solder Paste"))\n'
             '      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))\n'
             f'      (layer "F.Cu" (type "copper") (thickness {CU}))\n'
             f'      (layer "dielectric 1" (type "core") (thickness {1.6 - 2 * CU - 0.02:.2f}) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))\n'
             f'      (layer "B.Cu" (type "copper") (thickness {CU}))\n'
             '      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))\n      (layer "B.Paste" (type "Bottom Solder Paste"))\n'
             '      (layer "B.SilkS" (type "Bottom Silk Screen"))\n      (copper_finish "ENIG")\n      (dielectric_constraints no)\n    )\n    ')
    if LAY["layers"] == 4:              # W31a: 4-layer 1.6 mm (JLC-class 7628 stack-up), 2 oz outer, 1 oz inner
        stack = ('(stackup\n      (layer "F.SilkS" (type "Top Silk Screen"))\n      (layer "F.Paste" (type "Top Solder Paste"))\n'
                 '      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))\n'
                 f'      (layer "F.Cu" (type "copper") (thickness {CU}))\n'
                 '      (layer "dielectric 1" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.4) (loss_tangent 0.02))\n'
                 '      (layer "In1.Cu" (type "copper") (thickness 0.035))\n'
                 '      (layer "dielectric 2" (type "core") (thickness 1.0) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))\n'
                 '      (layer "In2.Cu" (type "copper") (thickness 0.035))\n'
                 '      (layer "dielectric 3" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.4) (loss_tangent 0.02))\n'
                 f'      (layer "B.Cu" (type "copper") (thickness {CU}))\n'
                 '      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))\n      (layer "B.Paste" (type "Bottom Solder Paste"))\n'
                 '      (layer "B.SilkS" (type "Bottom Silk Screen"))\n      (copper_finish "ENIG")\n      (dielectric_constraints no)\n    )\n    ')
    if "(stackup" not in t:
        t = t.replace("(setup\n    ", "(setup\n    " + stack, 1)
    PCB.write_text(t)
    routed = dropped = None
    if "--no-route" not in argv:
        ses_in = argv[argv.index("--ses") + 1] if "--ses" in argv else None
        pre = [n for n in PREROUTE + LAY.get("preroute", []) if n in nets]     # + a layout's own (power: the VIN_SNS Kelvin tap)
        if not ses_in and pre and os.environ.get("PIP_PCB_PREROUTE", "1") != "0":
            # W27a: the clamp / stop-path nets first, short and direct, locked (Freerouting routes round them). W31a: Freerouting's
            # session carries only part of this locked ("fix") wiring, so an --ses import adds it back from the DSN that was
            # routed (import_dsn_fixed; W27a's import had lost some: its open list held LATCH, U8_OUT and G_B)
            board = pcbnew.LoadBoard(str(PCB))
            netclasses(board)
            n_pre, n_left = patch_open(board, only=pre)
            for tr in board.GetTracks():
                tr.SetLocked(True)
            board.Save(str(PCB))
            restore_pro()
            print(f"{LAY['name']}: pre-routed (locked) clamp / stop-path connections: {n_pre} ({n_left} left to Freerouting) on {', '.join(pre)}")
        ses, dropped = route(PCB, list(nets), passes=int(os.environ.get("PIP_FR_PASSES", "30")), ses_in=ses_in, dsn_only="--dsn-only" in argv)
        board = pcbnew.LoadBoard(str(PCB))
        if ses is not None:
            import_ses(board, ses)
            if ses_in:
                dsn_r = Path(ses_in).with_suffix(".dsn")       # the DSN that session was routed from (saved next to it)
                n_fx = import_dsn_fixed(board, dsn_r if dsn_r.exists() else WORK / f"{LAY['file']}.dsn")
                print(f"{LAY['name']}: locked wiring added back from the routed DSN (pre-route, fanout, stitching): {n_fx} items")
        prune_anchors(board)
        n_e = drop_edge(board)
        merge_close_vias(board)
        kelvin_link(board)
        n_t = tie_ends(board)
        print(f"{LAY['name']}: routed copper removed at the board edge: {n_e}; net-tie ends changed / removed: {n_t}")
        if os.environ.get("PIP_PCB_PATCH", "1") != "0":
            netclasses(board)
            n_fix, n_left = patch_open(board, rip_budget=int(os.environ.get("PIP_PCB_RIP", "30")))
            tie_ends(board)
            print(f"{LAY['name']}: open connections finished by the generator's own router: {n_fix} (left: {n_left})")
        if ses_in and LAY.get("hand_routes") and Path(ses_in).name == LAY.get("hand_routes_ses"):
            # W36b: what the routers left open on this session, drawn by hand (fixed coordinates, locked); the unlocked tracks
            # they cross are removed and their nets re-joined by the leftover router (GND re-joins through its pours after the fill)
            netclasses(board)
            n_h, vic = hand_routes(board, LAY["hand_routes"])
            vic = [v for v in vic if v != "GND"]
            n_j, n_l = patch_open(board, only=vic) if vic else (0, 0)
            print(f"{LAY['name']}: hand-routed items {n_h}; nets whose crossed tracks were removed and re-joined: {', '.join(vic) or '-'} "
                  f"({n_j} joins, {n_l} left)")
        board.Save(str(PCB))
        restore_pro()
        routed = True
    # power zones + logic ground pours, then fill
    board = pcbnew.LoadBoard(str(PCB))
    nets = {n: board.FindNet(n) for n in set(pads.values()) if board.FindNet(n)}
    zones(board, nets)
    for layer, pts, prio, clr in LAY["gnd_pours"]:
        add_zone(board, nets, "GND", layer, [(min(max(x, 0.5), BW - 0.5), min(max(y, 0.5), BH - 0.5)) for x, y in pts], prio, clr)
    for ref in NT_REFS:                 # net-tie copper: no pour of any other net over it
        fp = board.FindFootprintByReference(ref)
        if fp:
            bb = fp.GetBoundingBox(False, False)
            sp = pcbnew.SHAPE_POLY_SET()
            sp.NewOutline()
            m = MM(1.1)                 # W27a: ≥ the 1.0 mm power-zone clearance to the tie's own copper polygon
            for x, y in ((bb.GetX() - m, bb.GetY() - m), (bb.GetRight() + m, bb.GetY() - m), (bb.GetRight() + m, bb.GetBottom() + m), (bb.GetX() - m, bb.GetBottom() + m)):
                sp.Append(int(x), int(y))
            z = add_keepout(board, "F.Cu", sp)
            z.SetDoNotAllowTracks(False)
            z.SetDoNotAllowVias(False)
            z.SetDoNotAllowCopperPour(True)
    board.Save(str(PCB))
    restore_pro()
    board = pcbnew.LoadBoard(str(PCB))
    netclasses(board)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    if routed and os.environ.get("PIP_PCB_PATCH", "1") != "0":     # W27a: GND pads the pour could not reach, joined to it
        zn = sorted({z[0] for z in zone_specs()} | {"GND"})
        n_g, l_g = patch_open(board, only=zn, use_fill=True)
        print(f"{LAY['name']}: zone-net pads / islands joined after the fill (GND and the power copper): {n_g} (left: {l_g})")
        if tie_ends(board):
            pcbnew.ZONE_FILLER(board).Fill(board.Zones())
            patch_open(board, use_fill=True)
            tie_ends(board)
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
        if LAY.get("stitch_pours"):
            n_s = stitch_pours(board)
            pcbnew.ZONE_FILLER(board).Fill(board.Zones())
            print(f"{LAY['name']}: GND pour pieces stitched F.Cu ↔ B.Cu: {n_s} vias")
    board.Save(str(PCB))
    restore_pro()
    summary = drc(board)
    restore_pro()
    summary.update(routed=bool(routed), dropped_pins=dropped)
    (OUT / "out" / f"pcb_summary_{LAY['name']}.json").write_text(json.dumps(summary, indent=1) + "\n")
    fab()
    print(f"PCB {LAY['name']}: {BW:.0f} x {BH:.0f} mm bounding box ({summary['area_mm2']} mm²), {LAY['layers']} layers, {CU * 1000:.0f} µm copper, "
          f"{len(fps)} footprints; tracks {summary['tracks']} ({summary['track_m']:.2f} m), vias {summary['vias']}; DRC: {summary['drc']}; {summary['kinds']}")


def patch_only():
    board = pcbnew.LoadBoard(str(PCB))
    netclasses(board)
    n_fix, n_left = patch_open(board, rip_budget=int(os.environ.get("PIP_PCB_RIP", "60")))
    tie_ends(board)
    print(f"{LAY['name']}: open connections finished by the generator's own router: {n_fix} (left: {n_left})")
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    zn = sorted({z[0] for z in zone_specs()} | {"GND"})
    patch_open(board, only=zn, use_fill=True)
    tie_ends(board)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    if LAY.get("stitch_pours"):
        stitch_pours(board)
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(str(PCB))
    restore_pro()
    summary = drc(board)
    restore_pro()
    summary.update(routed=True, patched=True)
    (OUT / "out" / f"pcb_summary_{LAY['name']}.json").write_text(json.dumps(summary, indent=1) + "\n")
    fab()
    print(f"PCB {LAY['name']}: tracks {summary['tracks']} ({summary['track_m']:.2f} m), vias {summary['vias']}; DRC: {summary['drc']}; {summary['kinds']}")


def import_dsn_fixed(board, dsn):
    """W31a: the DSN's locked ("fix") wires and vias (the generator's stop-path pre-route, plane fanout and stitching) onto the
    board, unless the same copper is already there: Freerouting's session file carries only part of them. DSN units: µm, y up."""
    txt = Path(dsn).read_text()
    if "(wiring" not in txt:
        return 0
    txt = txt[txt.index("(wiring"):]           # (the DSN header's (string_quote ") defeats the s-expression reader: regexes)
    have_t = {(t.GetNetname(), t.GetLayer(), tuple(sorted(((t.GetStart().x // 1000, t.GetStart().y // 1000), (t.GetEnd().x // 1000, t.GetEnd().y // 1000)))))
              for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"}
    have_v = {(t.GetPosition().x // 1000, t.GetPosition().y // 1000) for t in board.GetTracks() if t.GetClass() == "PCB_VIA"}
    n = 0
    for m in re.finditer(r'\(wire \(path (\S+) ([\d.]+)\s+([-\d.\s]+)\)\(net "?([^")]+)"?\)\(type (\w+)\)\)', txt):
        lname, w, coords, net, typ = m.groups()
        ni = board.FindNet(net)
        if typ not in ("fix", "protect") or ni is None:
            continue
        layer = pcbnew.F_Cu if lname == "F.Cu" else pcbnew.B_Cu
        xy = [float(v) / 1000 for v in coords.split()]
        pts = [(xy[i], -xy[i + 1]) for i in range(0, len(xy) - 1, 2)]
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            a, b = pcbnew.VECTOR2I(MM(x0), MM(y0)), pcbnew.VECTOR2I(MM(x1), MM(y1))
            key = (ni.GetNetname(), layer, tuple(sorted(((a.x // 1000, a.y // 1000), (b.x // 1000, b.y // 1000)))))
            if key in have_t or a == b:
                continue
            tr = pcbnew.PCB_TRACK(board)
            tr.SetStart(a)
            tr.SetEnd(b)
            tr.SetWidth(MM(float(w) / 1000))
            tr.SetLayer(layer)
            tr.SetNet(ni)
            tr.SetLocked(True)
            board.Add(tr)
            have_t.add(key)
            n += 1
    for m in re.finditer(r'\(via "([^"]+)"\s+([-\d.]+) ([-\d.]+) \(net "?([^")]+)"?\)\(type (\w+)\)\)', txt):
        stack, x, y, net, typ = m.groups()
        ni = board.FindNet(net)
        if typ not in ("fix", "protect") or ni is None:
            continue
        mm_ = re.search(r"_(\d+):(\d+)_um", stack)
        d, drill = (int(mm_.group(1)) / 1000, int(mm_.group(2)) / 1000) if mm_ else (0.8, 0.4)
        p = pcbnew.VECTOR2I(MM(float(x) / 1000), MM(-float(y) / 1000))
        if (p.x // 1000, p.y // 1000) in have_v:
            continue
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(p)
        v.SetWidth(MM(d))
        v.SetDrill(MM(drill))
        v.SetNet(ni)
        v.SetLocked(True)
        board.Add(v)
        have_v.add((p.x // 1000, p.y // 1000))
        n += 1
    return n


def import_ses(board, ses):
    """Freerouting's session file → tracks and vias (pcbnew.ImportSpecctraSES needs the GUI's board in KiCad 7).
    SES coordinates: resolution units (um 10 → 0.1 µm), y up."""
    root = parse(Path(ses).read_text())
    routes = find(root, "routes")
    res = find(routes, "resolution")
    k = {"um": 1e-3, "mm": 1.0, "mil": 0.0254}[str(res[1])] / float(res[2])     # mm per unit
    stacks = {}
    for ps in find_all(find(routes, "library_out") or [], "padstack"):
        name = str(ps[1])
        m = re.search(r"_(\d+):(\d+)_um", name)
        stacks[name] = (int(m.group(1)) / 1000, int(m.group(2)) / 1000) if m else (0.8, 0.4)
    nets = {}
    for n in find_all(find(routes, "network_out"), "net"):
        name = str(n[1])
        ni = board.FindNet(name)
        if ni is None:
            raise SystemExit(f"SES net {name} not on the board")
        for w in find_all(n, "wire"):
            path = find(w, "path")
            layer = pcbnew.F_Cu if str(path[1]) == "F.Cu" else pcbnew.B_Cu
            width = float(path[2]) * k
            xy = [float(v) * k for v in path[3:] if not isinstance(v, list)]
            pts = [(xy[i], -xy[i + 1]) for i in range(0, len(xy) - 1, 2)]
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                tr = pcbnew.PCB_TRACK(board)
                tr.SetStart(pcbnew.VECTOR2I(MM(x0), MM(y0)))
                tr.SetEnd(pcbnew.VECTOR2I(MM(x1), MM(y1)))
                tr.SetWidth(MM(width))
                tr.SetLayer(layer)
                tr.SetNet(ni)
                board.Add(tr)
        for v in find_all(n, "via"):
            d, drill = stacks.get(str(v[1]), (0.8, 0.4))
            x, y = float(v[2]) * k, -float(v[3]) * k
            if any(abs(pcbnew.ToMM(o.GetPosition().x) - x) < 0.01 and abs(pcbnew.ToMM(o.GetPosition().y) - y) < 0.01
                   for o in board.GetTracks() if o.GetClass() == "PCB_VIA"):
                continue                         # an anchor / stitch via already on the board
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
            via.SetWidth(MM(d))
            via.SetDrill(MM(drill))
            via.SetNet(ni)
            board.Add(via)
        nets[name] = True
    return len(nets)


# ------------------------------------------------------------------ leftovers: the generator's own small router (W27a)
def patch_open(board, max_rounds=6, only=None, use_fill=False, rip_budget=0):
    """Connections Freerouting left open, finished here (W27a: the brief's 'hand-route any leftovers in the generator').
    Per net (GND excepted: the logic pour joins it), the copper of that net (pads, tracks, vias, and the power zones as
    drawn by zone_specs, which are filled later) is grouped into connected clusters; the two nearest clusters are joined
    by the first candidate path that keeps every other net's copper at its class clearance (+ 0.05 mm), stays out of
    the other nets' power-zone outlines (+ their clearance), the board-edge band and the net-tie areas: a straight run, an
    L on either layer, or an L with one via at the corner (also a Z through the midpoint). Tracks get the net's class width.
    With rip_budget > 0 a connection no clear path exists for may cross other nets' unlocked tracks / vias (cost 30 each):
    those are removed and their nets re-joined afterwards (rip-up and reroute, at most rip_budget rip-ups).
    Returns (connections made, clusters still apart)."""
    from shapely.geometry import LineString, Point, Polygon, box
    from shapely.strtree import STRtree
    lay = {pcbnew.F_Cu: "F", pcbnew.B_Cu: "B"}
    nc = {}
    for c in (_NETSET.get("v") or {}).get("classes", []):
        nc[c["name"]] = (c["clearance"], c["track_width"], c["via_diameter"], c["via_drill"])
    pat = {a["pattern"]: a["netclass"] for a in ((_NETSET.get("v") or {}).get("netclass_patterns") or [])}
    cls = lambda n: nc.get(pat.get(n, "Default"), (0.2, 0.25, 0.8, 0.4))   # noqa: E731
    items = []                                                             # (net, layer, geometry, anchors [(x, y)])

    def mm(v):
        return pcbnew.ToMM(v.x) - OX, pcbnew.ToMM(v.y) - OY
    for fp in board.GetFootprints():
        for pd in fp.Pads():
            n = pd.GetNetname()
            bb = pd.GetBoundingBox()
            g = box(pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY, pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY)
            for lid, L in lay.items():
                if pd.IsOnLayer(lid):
                    items.append((n, L, g, [mm(pd.GetPosition())], None))
    for t in board.GetTracks():
        n = t.GetNetname()
        if t.GetClass() == "PCB_VIA":
            p = mm(t.GetPosition())
            g = Point(p).buffer(pcbnew.ToMM(t.GetWidth()) / 2, 8)
            for L in "FB":
                items.append((n, L, g, [p], None if t.IsLocked() else t))
        else:
            a, b = mm(t.GetStart()), mm(t.GetEnd())
            g = LineString([a, b]).buffer(pcbnew.ToMM(t.GetWidth()) / 2, 4) if a != b else Point(a).buffer(pcbnew.ToMM(t.GetWidth()) / 2)
            items.append((n, lay.get(t.GetLayer(), "F"), g, [a, b], None if t.IsLocked() else t))
    if use_fill:                                     # after the fill: the filled copper of every zone (GND pours included)
        zones = []
        for z in board.Zones():
            if z.GetIsRuleArea():
                continue
            for lid, L in lay.items():
                if not z.IsOnLayer(lid):
                    continue
                ps = z.GetFilledPolysList(lid)
                for i in range(ps.OutlineCount()):
                    ol = ps.Outline(i)
                    shell = [mm(ol.CPoint(k)) for k in range(ol.PointCount())]
                    holes = []
                    for h in range(ps.HoleCount(i)):
                        hl = ps.Hole(i, h)
                        holes.append([mm(hl.CPoint(k)) for k in range(hl.PointCount())])
                    if len(shell) >= 3:
                        g = Polygon(shell, [hh for hh in holes if len(hh) >= 3]).buffer(0)
                        zones.append((z.GetNetname(), L, g, pcbnew.ToMM(z.GetLocalClearance())))
    else:
        zones = [(net, layer[0], Polygon(pts), clr) for net, layer, pts, prio, clr in zone_specs()]
    for net, L, g, clr in zones:
        items.append((net, L, g, [], None))
    blocked = {"F": [], "B": []}                                         # board edge band, net-tie areas
    edge = box(-5, -5, BW + 5, BH + 5).difference(outline_poly(0.6))
    for L in "FB":
        blocked[L].append(edge)
    for ref in NT_REFS:                                                 # the tie's bar between its pads (the pads stay reachable)
        fp = board.FindFootprintByReference(ref)
        if fp:
            pp = [mm(pd.GetPosition()) for pd in fp.Pads()]
            r_pad = pcbnew.ToMM(fp.Pads()[0].GetSize().x) / 2
            seg = LineString(pp)
            if seg.length > 2 * r_pad:
                inner = LineString([seg.interpolate(r_pad).coords[0], seg.interpolate(seg.length - r_pad).coords[0]])
                blocked["F"].append(inner.buffer(r_pad + 0.3, cap_style=2))

    def clusters(net):
        mine = [it for it in items if it[0] == net]
        parent = list(range(len(mine)))

        def f(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        st_m = STRtree([it[2] for it in mine])
        for i in range(len(mine)):
            for j in st_m.query(mine[i][2]):
                j = int(j)
                if j > i and mine[i][1] == mine[j][1] and mine[i][2].intersects(mine[j][2]):
                    parent[f(i)] = f(j)
        groups = {}
        for i, it in enumerate(mine):
            groups.setdefault(f(i), []).append(it)
        # items on different layers of one pad / via share an anchor: merge groups with a common anchor point
        gl = list(groups.values())
        owner = {}                                     # anchor point → group: groups sharing a point (a pad / via on both layers) merge
        par = list(range(len(gl)))

        def g(i):
            while par[i] != i:
                par[i] = par[par[i]]
                i = par[i]
            return i
        for gi, grp in enumerate(gl):
            for it in grp:
                for x, y in it[3]:
                    k = (round(x, 3), round(y, 3))
                    if k in owner:
                        par[g(gi)] = g(owner[k])
                    else:
                        owner[k] = gi
        out = {}
        for gi, grp in enumerate(gl):
            out.setdefault(g(gi), []).extend(grp)
        return list(out.values())

    zone_ids = {id(z[2]): z[3] for z in zones}
    protect = set()          # ids of objects a nested rip-up may not take (the path that ripped them)
    journal = []             # committed rip-ups: (victims removed from the board, their router items), undone with their transaction
    holes = [(mm(t.GetPosition()), pcbnew.ToMM(t.GetDrillValue())) for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]
    holes += [(mm(pd.GetPosition()), pcbnew.ToMM(pd.GetDrillSize().x)) for fp in board.GetFootprints() for pd in fp.Pads() if pd.GetDrillSize().x > 0]
    tree = {}

    def index(L):
        if L not in tree:
            sel = [it for it in items if it[1] == L]
            tree[L] = (STRtree([it[2] for it in sel]), sel)
        return tree[L]

    def clear(net, L, geom, w_half, rip=None):
        """True if geom (+ w_half) keeps every other net's copper at its clearance; with a set `rip`, rippable tracks / vias in
        the way are added to it instead (pads, zones, locked tracks, the edge and the ties still block)."""
        own = cls(net)[0]
        st, sel = index(L)
        for k in st.query(geom.buffer(w_half + 1.1)):
            it = sel[k]
            if it[0] == net:
                continue
            c = max(own, cls(it[0])[0], zone_ids.get(id(it[2]), 0.0)) + 0.05
            if geom.distance(it[2]) < c + w_half:
                if rip is not None and it[4] is not None and id(it[4]) not in protect and it[0] not in PREROUTE + LAY.get("preroute", []):
                    rip.add(it[4])
                    continue
                return False
        return not any(geom.distance(b) < w_half + 0.05 for b in blocked[L])

    inner_cache = {}

    def anchors(group, toward=()):
        out = []
        for it in group:
            for p in it[3]:
                out.append((p, it[1], it[2]))
            if not it[3] and toward:                  # a zone: a point just inside it nearest to each anchor of the other group
                if id(it[2]) not in inner_cache:
                    inner_cache[id(it[2])] = it[2].buffer(-0.35)
                inner = inner_cache[id(it[2])]
                if inner.is_empty:
                    continue
                for q, _, _ in toward[:12]:
                    from shapely.ops import nearest_points
                    p = nearest_points(inner, Point(q))[0]
                    out.append(((p.x, p.y), it[1], it[2]))
        return out

    def try_path(net, a, la, b, lb, step=0.4, pad=12.0, margin=0.2, rip=False):
        """A* maze route on a 0.4 mm grid, both layers, vias allowed (cost 8), inside the a-b box + 12 mm; every node keeps the
        net's class clearance (+ a 0.2 mm margin for the grid) from other copper; the simplified path is re-checked exactly."""
        import heapq
        clr, w, vd, vdr = cls(net)
        (ax, ay), (bx, by) = a, b
        x0, y0 = min(ax, bx) - pad, min(ay, by) - pad
        nx, ny = int((abs(ax - bx) + 2 * pad) / step) + 2, int((abs(ay - by) + 2 * pad) / step) + 2
        free = {}

        def xy(i, j):
            return x0 + i * step, y0 + j * step

        def ok(i, j, L, r):
            """0 = free, a number = extra cost (rip mode: 30 per track in the way), None = blocked"""
            k = (i, j, L, r)
            if k not in free:
                s = set() if rip else None
                free[k] = (len(s) * 30.0 if s else 0.0) if clear(net, L, Point(xy(i, j)), r, s) else None
            return free[k]
        si, sj = round((ax - x0) / step), round((ay - y0) / step)
        ti, tj = round((bx - x0) / step), round((by - y0) / step)
        rt, rv = w / 2 + margin, vd / 2 + margin
        start, goal = (si, sj, la), (ti, tj, lb)
        h = lambda i, j: math.hypot(i - ti, j - tj)   # noqa: E731
        openq = [(h(si, sj), 0.0, start)]
        came, cost = {start: None}, {start: 0.0}
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        n = 0
        found = None
        while openq and n < (2500000 if pad > 40 else 400000):
            f, g, cur = heapq.heappop(openq)
            n += 1
            if cur == goal:
                found = cur
                break
            i, j, L = cur
            nbrs = []
            for di, dj, c in moves:
                ii, jj = i + di, j + dj
                if 0 <= ii < nx and 0 <= jj < ny:
                    near = min(math.hypot(ii - si, jj - sj), math.hypot(ii - ti, jj - tj)) * step < 1.5
                    x_ = 0.0 if (ii, jj) in ((si, sj), (ti, tj)) else ok(ii, jj, L, w / 2 + 0.02 if near else rt)   # W31a: no grid
                    # margin within 1.5 mm of the ends (fine-pitch pads); the exact check below still holds every segment
                    if x_ is not None:
                        nbrs.append(((ii, jj, L), c + x_))
            OL = "B" if L == "F" else "F"
            if (i, j) not in ((si, sj), (ti, tj)):
                xf, xb = ok(i, j, "F", rv), ok(i, j, "B", rv)
                if xf is not None and xb is not None:
                    nbrs.append(((i, j, OL), 8.0 + xf + xb))
            for nb, c in nbrs:
                ng = g + c
                if ng < cost.get(nb, 1e18):
                    cost[nb], came[nb] = ng, cur
                    heapq.heappush(openq, (ng + h(nb[0], nb[1]), ng, nb))
        if found is None:
            return None
        path = []
        k = found
        while k is not None:
            path.append(k)
            k = came[k]
        path.reverse()
        pts = [(xy(i, j), L) for i, j, L in path]
        pts[0], pts[-1] = (a, la), (b, lb)
        segs, vias = [], []
        run = [pts[0]]
        for (p_, L_) in pts[1:]:
            if L_ != run[-1][1]:
                vias.append(run[-1][0])
                segs.append((run, run[-1][1]))
                run = [(run[-1][0], L_)]
            else:
                run.append((p_, L_))
        segs.append((run, run[-1][1]))
        out = []
        for run, L in segs:
            rp = [p_ for p_, _ in run]
            q, k_ = [rp[0]], 0                         # string-pull: jump to the farthest grid point still in clear sight
            while k_ < len(rp) - 1:
                nxt = k_ + 1
                for m in range(len(rp) - 1, k_ + 1, -1):
                    if clear(net, L, LineString([rp[k_], rp[m]]), w / 2):
                        nxt = m
                        break
                q.append(rp[nxt])
                k_ = nxt
            for p_, q_ in zip(q, q[1:]):
                if p_ != q_:
                    out.append((p_, q_, L))
        victims = set() if rip else None
        for p_, q_, L in out:
            if not clear(net, L, LineString([p_, q_]), w / 2, victims):
                return None
        for vp in vias:
            if not (clear(net, "F", Point(vp), vd / 2, victims) and clear(net, "B", Point(vp), vd / 2, victims)):
                return None
            if any(math.dist(vp, hp) < (vdr + hd) / 2 + 0.3 for hp, hd in holes):     # hole-to-hole, any net (same net too)
                return None
        return out, vias, w, vd, vdr, victims or set()

    def add_path(net, segs, vias, w, vd, vdr):
        ni = board.FindNet(net)
        objs = []
        for p, q, L in segs:
            tr = pcbnew.PCB_TRACK(board)
            tr.SetStart(V(*p))
            tr.SetEnd(V(*q))
            tr.SetWidth(MM(w))
            tr.SetLayer(pcbnew.F_Cu if L == "F" else pcbnew.B_Cu)
            tr.SetNet(ni)
            board.Add(tr)
            items.append((net, L, LineString([p, q]).buffer(w / 2, 4), [p, q], tr))
            objs.append(tr)
        for vp in vias:
            v = pcbnew.PCB_VIA(board)
            v.SetPosition(V(*vp))
            v.SetWidth(MM(vd))
            v.SetDrill(MM(vdr))
            v.SetNet(ni)
            board.Add(v)
            for L in "FB":
                items.append((net, L, Point(vp).buffer(vd / 2, 8), [vp], v))
            holes.append((vp, vdr))
            objs.append(v)
        tree.clear()
        return objs

    def hide(objs):
        ids = {id(o) for o in objs}
        saved = [it for it in items if it[4] is not None and id(it[4]) in ids]
        for it in saved:
            items.remove(it)
        tree.clear()
        return saved

    def drop(objs):
        hide(objs)
        for o in objs:
            board.Delete(o)

    def undo(mark):
        """put back the victims of the rip-ups committed since journal[mark] (their re-routes are dropped by the caller)"""
        while len(journal) > mark:
            objs, saved_items = journal.pop()
            for o in objs:
                board.Add(o)
            items.extend(saved_items)
        tree.clear()

    def join(net, allow_rip):
        """join the clusters of one net; returns (objects added, connections made, clusters left apart)"""
        added, n_made = [], 0
        for _ in range(40):
            gl = clusters(net)
            if len(gl) < 2:
                return added, n_made, 0
            pairs = []
            for i in range(len(gl)):
                for j in range(i + 1, len(gl)):
                    aj0, ai0 = anchors(gl[j]), anchors(gl[i])
                    for (pa, la, ga) in anchors(gl[i], aj0):
                        for (pb, lb, gb) in anchors(gl[j], ai0):
                            pairs.append((math.dist(pa, pb), pa, la, pb, lb))
            pairs.sort()
            tries = ([(x, 12.0, 0.4, 0.2, False) for x in pairs[:6]] + [(x, 6.0, 0.2, 0.05, False) for x in pairs[:4]]   # then a fine grid,
                     + [(x, 30.0, 0.4, 0.2, False) for x in pairs[:2]])                                        # then a wider box
            tries += [(x, 60.0, 0.5, 0.15, False) for x in pairs[:3]]      # W31a: a wide search (long runs)
            if allow_rip:
                tries += [(x, 12.0, 0.4, 0.2, True) for x in pairs[:3]] + [(x, 25.0, 0.4, 0.15, True) for x in pairs[:3]]   # then rip-up
                tries += [(x, 60.0, 0.5, 0.15, True) for x in pairs[:2]]                                                    # long runs
            done = False
            for (d, pa, la, pb, lb), box_pad, stp, mg, rp_ in tries:
                r = try_path(net, pa, la, pb, lb, pad=box_pad, step=stp, margin=mg, rip=rp_)
                if os.environ.get("PIP_PCB_DEBUG"):
                    print(f"  join {net}: {len(gl)} clusters, try {pa} {la} → {pb} {lb} (d {d:.1f}, box {box_pad}, rip {rp_}): {'ok' if r else 'no path'}")
                if not r:
                    continue
                segs, vias, w, vd, vdr, victims = r
                if not victims:
                    added += add_path(net, segs, vias, w, vd, vdr)
                    n_made += 1
                    done = True
                    break
                # rip-up as a transaction: the victims' nets must all re-join without ripping, else everything is undone.
                # W31a: depth 2 — if they cannot, they may in turn rip others (whose nets must re-join without ripping);
                # victims are only removed from the board (journal), so an outer failure puts every one of them back
                saved = hide(victims)
                new = add_path(net, segs, vias, w, vd, vdr)
                mark = len(journal)
                ok_all = False
                for depth in ((0, 1) if int(allow_rip) >= 2 else (0,)):
                    re_objs, ok_all = [], True
                    protect.update(id(o) for o in new)
                    for vn in sorted({o.GetNetname() for o in victims}):
                        a2, m2, l2 = join(vn, depth)
                        re_objs += a2
                        protect.update(id(o) for o in a2)      # this transaction's own copper is never a nested victim
                        if l2:
                            ok_all = False
                            break
                    protect.difference_update(id(o) for o in new + re_objs)
                    if ok_all:
                        break
                    drop(re_objs)
                    undo(mark)
                if ok_all:
                    for o in victims:
                        board.Remove(o)
                    journal.append((list(victims), saved))
                    rip_count[0] += len(victims)
                    added += new + re_objs
                    n_made += 1
                    done = True
                    break
                drop(new)
                items.extend(saved)
                tree.clear()
            if not done:
                return added, n_made, len(gl) - 1
        return added, n_made, len(clusters(net)) - 1

    rip_count = [0]
    made, left = 0, 0
    planes = set(LAY.get("planes") or ())         # W31a: nets with an inner plane are joined by it (and by fanout()), not here
    nets = sorted({it[0] for it in items if it[0] and (it[0] != "GND" or use_fill) and not it[0].startswith("unconnected") and (only is None or it[0] in only)
                   and it[0] not in planes})
    for net in sorted(nets, key=lambda n: (n not in PREROUTE, n)):        # the clamp / stop-path nets first
        _, m, l_ = join(net, int(os.environ.get("PIP_PCB_RIPDEPTH", "2")) if rip_count[0] < rip_budget else 0)
        made += m
        left += l_
    return made, left


def row_links(board, nets, margin=0.6):
    """W31a: two SMD pins of one net in one pin row with only other nets' pins between them (UCC27524 +12V 6 / 8 round OUTA,
    a TLV3202's +3V3 6 / 8 round an unused pin; not GND, which the pours join) are joined under the part's body: from each pin inward past the row's inner pad edge
    (+ margin) and along the row. Routed any other way the link walls the middle pin in, or the middle pin's track walls the
    link out (runs 9 / 13: U9 +12V and CLAMP_DRV open). Returns the links drawn (their tracks are locked with the rest)."""
    n = 0
    for fp in board.GetFootprints():
        ps = [pd for pd in fp.Pads() if pd.GetAttribute() == pcbnew.PAD_ATTRIB_SMD and pd.GetNetname()]
        if len(ps) < 4:
            continue
        rows = {}
        for pd in ps:
            rows.setdefault(round(pcbnew.ToMM(pd.GetPos0().x), 2), []).append(pd)
        cx, cy = pcbnew.ToMM(fp.GetPosition().x), pcbnew.ToMM(fp.GetPosition().y)
        for row in rows.values():
            row.sort(key=lambda pd: pcbnew.ToMM(pd.GetPos0().y))
            for i in range(len(row)):
                for j in range(i + 2, len(row)):
                    a, b = row[i], row[j]
                    if a.GetNetname() != b.GetNetname() or any(row[k].GetNetname() == a.GetNetname() for k in range(i + 1, j)) \
                            or a.GetNetname() == "GND":   # the GND pour reaches each pin; a link would wall the middle pins in (run 14)
                        continue
                    ax, ay = pcbnew.ToMM(a.GetPosition().x), pcbnew.ToMM(a.GetPosition().y)
                    bx, by = pcbnew.ToMM(b.GetPosition().x), pcbnew.ToMM(b.GetPosition().y)
                    dx, dy = bx - ax, by - ay
                    L = math.hypot(dx, dy)
                    ux, uy = dx / L, dy / L
                    nx_, ny_ = -uy, ux                                      # row normal, pointed toward the body centre
                    if (cx - ax) * nx_ + (cy - ay) * ny_ < 0:
                        nx_, ny_ = -nx_, -ny_
                    bb = a.GetBoundingBox()
                    ext = pcbnew.ToMM(bb.GetWidth() if abs(nx_) > abs(ny_) else bb.GetHeight()) / 2
                    reach = (cx - ax) * nx_ + (cy - ay) * ny_               # pin centre → body centre line
                    d = ext + margin
                    if d > reach - 0.3:                                     # no room before the body's centre line
                        continue
                    pa = (ax + nx_ * d, ay + ny_ * d)
                    pb = (bx + nx_ * d, by + ny_ * d)
                    lid = pcbnew.B_Cu if fp.IsFlipped() else pcbnew.F_Cu
                    add_track(board, nets, a.GetNetname(), [(x - OX, y - OY) for x, y in ((ax, ay), pa, pb, (bx, by))], layer=lid)
                    n += 1
    return n


def fanout(board):
    """W31a (4-layer power board): every SMD pad of a net that has an inner plane (LAY["planes"]) and no outer copper of its
    own net under it gets a short track and a via into its plane, at the first spot (1.2–3.4 mm away, 16 directions) that
    keeps every other net's copper at its class clearance + 0.05 mm on both outer layers and the via 0.3 mm (hole to hole)
    from every other hole. Those pins are then left out of the router's netlist (FANNED). Returns (fanned, failed pins)."""
    from shapely.geometry import LineString, Point, Polygon, box
    from shapely.strtree import STRtree
    FANNED.clear()
    planes = set(LAY.get("planes") or ())
    if not planes:
        return 0, []
    nc = {c["name"]: (c["clearance"], c["track_width"], c["via_diameter"], c["via_drill"]) for c in (_NETSET.get("v") or {}).get("classes", [])}
    pat = {a["pattern"]: a["netclass"] for a in ((_NETSET.get("v") or {}).get("netclass_patterns") or [])}
    cls = lambda n: nc.get(pat.get(n, "Default"), (0.2, 0.25, 0.8, 0.4))   # noqa: E731
    regions, outer = {}, {"F": [], "B": []}
    for net, layer, pts, prio, clr in zone_specs():
        g = Polygon(pts)
        if layer.startswith("In"):
            if net in planes:
                regions[net] = regions[net].union(g.buffer(-0.8)) if net in regions else g.buffer(-0.8)
        else:
            outer[layer[0]].append((net, g, clr))

    def mm(v):
        return pcbnew.ToMM(v.x) - OX, pcbnew.ToMM(v.y) - OY
    items = {"F": [], "B": []}
    holes = []
    for fp in board.GetFootprints():
        for pd in fp.Pads():
            bb = pd.GetBoundingBox()
            g = box(pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY, pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY)
            for L, layer in (("F", pcbnew.F_Cu), ("B", pcbnew.B_Cu)):
                if pd.IsOnLayer(layer):
                    items[L].append((pd.GetNetname(), g, 0.0))
            if pd.GetDrillSize().x > 0:
                holes.append((mm(pd.GetPosition()), pcbnew.ToMM(pd.GetDrillSize().x)))
    for tr in board.GetTracks():
        if tr.GetClass() == "PCB_VIA":
            g = Point(mm(tr.GetPosition())).buffer(pcbnew.ToMM(tr.GetWidth()) / 2)
            items["F"].append((tr.GetNetname(), g, 0.0))
            items["B"].append((tr.GetNetname(), g, 0.0))
            holes.append((mm(tr.GetPosition()), pcbnew.ToMM(tr.GetDrillValue())))
        else:
            L = "F" if tr.GetLayer() == pcbnew.F_Cu else "B"
            a, b = mm(tr.GetStart()), mm(tr.GetEnd())
            items[L].append((tr.GetNetname(), (LineString([a, b]) if a != b else Point(a)).buffer(pcbnew.ToMM(tr.GetWidth()) / 2), 0.0))
    for L in "FB":
        items[L] += outer[L]
    blocked = [outline_poly(0.6).exterior.buffer(0.6)]
    for ref in NT_REFS:                              # the tie's bar between its pads (its pads stay reachable)
        fp = board.FindFootprintByReference(ref)
        if fp:
            pp = [mm(pd.GetPosition()) for pd in fp.Pads()]
            r_pad = pcbnew.ToMM(fp.Pads()[0].GetSize().x) / 2
            sg = LineString(pp)
            if sg.length > 2 * r_pad:
                blocked.append(LineString([sg.interpolate(r_pad).coords[0], sg.interpolate(sg.length - r_pad).coords[0]]).buffer(r_pad + 0.3, cap_style=2))
    trees = {L: STRtree([it[1] for it in items[L]]) for L in "FB"}

    def clear(net, L, geom, half):
        own = cls(net)[0]
        for k in trees[L].query(geom.buffer(half + 1.2)):
            n2, g2, zc = items[L][int(k)]
            if n2 == net:
                continue
            if geom.distance(g2) < max(own, cls(n2)[0], zc) + 0.05 + half:
                return False
        return not any(geom.distance(b) < half + 0.05 for b in blocked)
    n_ok, failed, added = 0, [], []
    for fp in board.GetFootprints():
        for pd in fp.Pads():
            net = pd.GetNetname()
            if net not in regions or pd.GetDrillSize().x > 0:
                continue
            L = "F" if pd.IsOnLayer(pcbnew.F_Cu) else "B"
            c = mm(pd.GetPosition())
            if any(n == net and g.contains(Point(c)) for n, g, _ in outer[L]):
                continue                                  # an outer zone of its own net joins it
            clr, w, vd, vdr = cls(net)
            w = min(w, 0.4)
            done = False
            for d in (1.2, 1.5, 1.9, 2.4, 2.9, 3.4, 4.0, 4.7, 5.5):
                for k in range(16):
                    a = math.radians(22.5 * k)
                    vp = (c[0] + d * math.cos(a), c[1] + d * math.sin(a))
                    pv = Point(vp)
                    if not regions[net].contains(pv):
                        continue
                    if any(math.dist(vp, hp) < (vdr + hd) / 2 + 0.3 for hp, hd in holes):
                        continue
                    vg = pv.buffer(vd / 2)
                    seg = LineString([c, vp]).buffer(w / 2)
                    if not (clear(net, "F", vg, 0.0) and clear(net, "B", vg, 0.0) and clear(net, L, seg, 0.0)):
                        continue
                    tr = pcbnew.PCB_TRACK(board)
                    tr.SetStart(pd.GetPosition())
                    tr.SetEnd(V(*vp))
                    tr.SetWidth(MM(w))
                    tr.SetLayer(pcbnew.F_Cu if L == "F" else pcbnew.B_Cu)
                    tr.SetNet(pd.GetNet())
                    board.Add(tr)
                    v = pcbnew.PCB_VIA(board)
                    v.SetPosition(V(*vp))
                    v.SetWidth(MM(vd))
                    v.SetDrill(MM(vdr))
                    v.SetNet(pd.GetNet())
                    board.Add(v)
                    for LL in "FB":                   # later fanouts keep clear of this one
                        items[LL].append((net, vg, 0.0))
                    items[L].append((net, seg, 0.0))
                    trees.update({LL: STRtree([it[1] for it in items[LL]]) for LL in "FB"})
                    holes.append((vp, vdr))
                    FANNED.add(f"{fp.GetReference()}-{pd.GetNumber()}")
                    n_ok += 1
                    done = True
                    break
                if done:
                    break
            if not done:
                failed.append(f"{fp.GetReference()}-{pd.GetNumber()} ({net})")
    return n_ok, failed


def stitch_pours(board, net="GND", d=0.8, drill=0.4):
    """W31a: a via in every overlap of a filled <net> pour piece on F.Cu with one on B.Cu (at a point of the overlap shrunk by the
    via radius + 0.05 mm, so the via stays inside both fills, which already keep their clearance to foreign copper; 0.3 mm hole
    to hole from every other hole). Joins pour islands that tracks or power copper cut off on one layer. Returns the vias added."""
    from shapely.geometry import Point, Polygon
    ni = board.FindNet(net)
    if ni is None:
        return 0

    def mm(v):
        return pcbnew.ToMM(v.x), pcbnew.ToMM(v.y)
    pieces = {"F": [], "B": []}
    for z in board.Zones():
        if z.GetIsRuleArea() or z.GetNetname() != net:
            continue
        for L, lid_ in (("F", pcbnew.F_Cu), ("B", pcbnew.B_Cu)):
            if not z.IsOnLayer(lid_):
                continue
            ps = z.GetFilledPolysList(lid_)
            for i in range(ps.OutlineCount()):
                ol = ps.Outline(i)
                shell = [mm(ol.CPoint(k)) for k in range(ol.PointCount())]
                holes = [[mm(ps.Hole(i, h).CPoint(k)) for k in range(ps.Hole(i, h).PointCount())] for h in range(ps.HoleCount(i))]
                if len(shell) >= 3:
                    pieces[L].append(Polygon(shell, [hh for hh in holes if len(hh) >= 3]).buffer(0))
    holes = [(mm(t.GetPosition()), pcbnew.ToMM(t.GetDrillValue())) for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]
    holes += [(mm(pd.GetPosition()), pcbnew.ToMM(pd.GetDrillSize().x)) for fp in board.GetFootprints() for pd in fp.Pads() if pd.GetDrillSize().x > 0]
    n = 0
    for a in pieces["F"]:
        for b in pieces["B"]:
            if not a.intersects(b):
                continue
            core = a.intersection(b).buffer(-(d / 2 + 0.05))
            if core.is_empty:
                continue
            parts = list(core.geoms) if hasattr(core, "geoms") else [core]
            for g in parts:
                if g.is_empty or g.area < 0.01:
                    continue
                p = g.representative_point()
                if any(math.dist((p.x, p.y), hp) < (drill + hd) / 2 + 0.3 for hp, hd in holes):
                    continue
                v = pcbnew.PCB_VIA(board)
                v.SetPosition(pcbnew.VECTOR2I(MM(p.x), MM(p.y)))
                v.SetWidth(MM(d))
                v.SetDrill(MM(drill))
                v.SetNet(ni)
                board.Add(v)
                holes.append(((p.x, p.y), drill))
                n += 1
                break
    return n


def kelvin_link(board):
    """NT3's VIN pad sits on R79's pad 1 (the Kelvin point); KiCad joins pads only through copper items, so a 0.3 mm stub
    from NT3 pad 1 into R79 pad 1 makes the join explicit (W27a)"""
    nt, r79 = board.FindFootprintByReference("NT3"), board.FindFootprintByReference("R79")
    if not nt or not r79:
        return 0
    p1 = next(pd for pd in nt.Pads() if pd.GetNumber() == "1")
    q1 = next(pd for pd in r79.Pads() if pd.GetNumber() == "1")
    a, b = p1.GetPosition(), q1.GetPosition()
    tr = pcbnew.PCB_TRACK(board)
    tr.SetStart(a)
    tr.SetEnd(pcbnew.VECTOR2I(b.x, a.y + MM(0.4)))
    tr.SetWidth(MM(0.3))
    tr.SetLayer(pcbnew.F_Cu)
    tr.SetNet(p1.GetNet())
    board.Add(tr)
    # W31a: the sense side (NT3 pad 2 → U21 pin 2, VIN_SNS) is routed like any net (a fixed L stub assumed W27a's U21 position)
    return 1


def hand_routes(board, routes):
    """W36b: connections drawn by hand (a layout's `hand_routes`: (net, "F" | "B", [(x, y), ...]) polylines and (net, "via", (x, y))
    through vias, board mm, the net's class width / via), added after the leftover router and locked. Unlocked tracks / vias of
    other signal nets (GND included: its pours refill) closer than the class clearance are removed first; the stop path, the
    Kelvin taps, the plane nets, power copper wider than 0.3 mm and every locked item are never touched. Returns (items added, nets whose copper was
    removed: the caller re-joins them with the leftover router)."""
    from shapely.geometry import LineString, Point
    if not routes:
        return 0, []
    ns = _NETSET.get("v") or {}
    nc = {c["name"]: (c["clearance"], c["track_width"], c["via_diameter"], c["via_drill"]) for c in ns.get("classes", [])}
    pat = {a["pattern"]: a["netclass"] for a in (ns.get("netclass_patterns") or [])}
    cls = lambda n: nc.get(pat.get(n, "Default"), (0.2, 0.25, 0.8, 0.4))   # noqa: E731
    keep = set(PREROUTE + LAY.get("preroute", []) + list(LAY.get("planes") or ())) | {"VIN_SNS", "Q9_D"}
    nets = {r[0]: board.FindNet(r[0]) for r in routes}
    shapes = []                                   # (net, layer, geometry)
    for net, kind, geo in routes:
        clr, w, vd, _ = cls(net)
        if kind == "via":
            shapes += [(net, L, Point(geo).buffer(vd / 2, 16)) for L in "FB"]
        else:
            shapes.append((net, kind, LineString(geo).buffer(w / 2, 8)))

    def mm(v):
        return pcbnew.ToMM(v.x) - OX, pcbnew.ToMM(v.y) - OY
    victims, ends = set(), []
    for t in list(board.GetTracks()):
        n = t.GetNetname()
        if t.IsLocked() or n in keep or (pat.get(n, "Default") == "POWER" and pcbnew.ToMM(t.GetWidth()) > 0.3):
            continue                              # a power net's thin (sense) track may go: it is re-joined like the others
        if t.GetClass() == "PCB_VIA":
            g, lays = Point(mm(t.GetPosition())).buffer(pcbnew.ToMM(t.GetWidth()) / 2, 16), "FB"
        else:
            p0, p1 = mm(t.GetStart()), mm(t.GetEnd())
            g = LineString([p0, p1]).buffer(pcbnew.ToMM(t.GetWidth()) / 2, 8) if p0 != p1 else Point(p0).buffer(pcbnew.ToMM(t.GetWidth()) / 2)
            lays = {pcbnew.F_Cu: "F", pcbnew.B_Cu: "B"}.get(t.GetLayer(), "")
        if any(sn != n and L in lays and g.distance(s) < max(cls(n)[0], cls(sn)[0]) for sn, L, s in shapes):
            if t.GetClass() != "PCB_VIA":
                ends += [(n, p0), (n, p1)]
            board.Delete(t)
            victims.add(n)
    for v in [t for t in board.GetTracks() if t.GetClass() == "PCB_VIA" and not t.IsLocked() and t.GetNetname() in victims]:
        p, r = mm(v.GetPosition()), pcbnew.ToMM(v.GetWidth()) / 2       # a via a removed track ended on, now joined to no track: gone
        vn = v.GetNetname()
        if any(n == vn and math.dist(p, e) <= r for n, e in ends) and not any(
                t.GetClass() != "PCB_VIA" and t.GetNetname() == vn and min(math.dist(p, mm(t.GetStart())), math.dist(p, mm(t.GetEnd()))) <= r
                for t in board.GetTracks()):
            board.Delete(v)
    added = 0
    for net, kind, geo in routes:
        _, w, vd, vdr = cls(net)
        objs = [add_via(board, nets, net, geo[0], geo[1], d=vd, drill=vdr)] if kind == "via" else \
            add_track(board, nets, net, geo, w=w, layer=pcbnew.B_Cu if kind == "B" else pcbnew.F_Cu)
        for o in objs:
            o.SetLocked(True)
        added += len(objs)
    # the removed tracks' leftovers: a stub of a victim net without zones with a free end (no pad, via or track of its net there)
    # goes, then the next one, until none is left
    from shapely.geometry import Polygon
    zpoly = [(net, layer[0], Polygon(pts)) for net, layer, pts, prio, clr in zone_specs()]
    zpoly += [("GND", layer[0], Polygon(pts)) for layer, pts, prio, clr in LAY.get("gnd_pours", [])]
    pads = [(pd.GetNetname(), {L for L, li in (("F", pcbnew.F_Cu), ("B", pcbnew.B_Cu)) if pd.IsOnLayer(li)}, pd.GetBoundingBox())
            for fp in board.GetFootprints() for pd in fp.Pads() if pd.GetNetname() in victims]
    prune = victims - {zn for zn, _, _ in zpoly}        # a zone net's stub may be what joins its copper: kept
    changed = True
    while changed:
        changed = False
        trs = [t for t in board.GetTracks() if t.GetNetname() in prune]
        for t in trs:
            n = t.GetNetname()
            if t.IsLocked():
                continue
            if t.GetClass() == "PCB_VIA":
                p, r = mm(t.GetPosition()), pcbnew.ToMM(t.GetWidth()) / 2
                lays_on = {("F" if o.GetLayer() == pcbnew.F_Cu else "B") for o in trs if o is not t and o.GetClass() != "PCB_VIA" and o.GetNetname() == n
                           and LineString([mm(o.GetStart()), mm(o.GetEnd())]).distance(Point(p)) <= r}
                lays_on |= {L for pn, pl, bb in pads if pn == n and bb.Contains(V(*p)) for L in pl}
                if len(lays_on) < 2 and not any(zn == n for zn, L, zg in zpoly if zg.contains(Point(p))):
                    board.Delete(t)          # a via joined on one layer only (or none) and in none of its net's zones
                    changed = True
                    break
                continue
            L = "F" if t.GetLayer() == pcbnew.F_Cu else "B"
            w = pcbnew.ToMM(t.GetWidth()) / 2
            for e in (mm(t.GetStart()), mm(t.GetEnd())):
                pe = Point(e)
                joined = any(o is not t and o.GetNetname() == n and (
                    (o.GetClass() == "PCB_VIA" and math.dist(e, mm(o.GetPosition())) <= pcbnew.ToMM(o.GetWidth()) / 2 + w) or
                    (o.GetClass() != "PCB_VIA" and o.GetLayer() == t.GetLayer() and
                     LineString([mm(o.GetStart()), mm(o.GetEnd())]).distance(pe) <= pcbnew.ToMM(o.GetWidth()) / 2 + w)) for o in trs)
                joined = joined or any(pn == n and L in pl and bb.Contains(V(*e)) for pn, pl, bb in pads)
                joined = joined or any(zn == n and zl == L and zg.contains(pe) for zn, zl, zg in zpoly)
                if not joined:
                    board.Delete(t)
                    changed = True
                    break
            if changed:
                break
    return added, sorted(victims)


def tie_ends(board, ties=None):
    """a track that ends on a net-tie pad from the tie's inner side touches the tie's copper bar (a net-less footprint polygon:
    KiCad 7's DRC flags it): its end moves to the pad's outer edge, away from the bar, with an elbow if the straight run would
    still cross it (W27a). W31a: also for ends anywhere on the pad (not only its centre), and a moved track that would then
    come within its clearance of another net's copper is removed instead (the leftover router, which keeps off the bar, joins
    the pad again). Returns the tracks changed or removed."""
    from shapely.geometry import LineString, Point, box

    def mm(v):
        return pcbnew.ToMM(v.x), pcbnew.ToMM(v.y)

    def shape(t):
        a, e = mm(t.GetStart()), mm(t.GetEnd())
        return (LineString([a, e]) if a != e else Point(a)).buffer(pcbnew.ToMM(t.GetWidth()) / 2)

    def foreign_too_close(objs, net):
        g = None
        for o in objs:
            g = shape(o) if g is None else g.union(shape(o))
        if g is None:
            return False
        lay = objs[0].GetLayer()
        x0, y0, x1, y1 = g.bounds
        for fp in board.GetFootprints():
            for pd in fp.Pads():
                if pd.GetNetCode() == net or not pd.IsOnLayer(lay):
                    continue
                bb = pd.GetBoundingBox()
                pb = box(pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))
                if pb.bounds[0] > x1 + 1 or pb.bounds[2] < x0 - 1 or pb.bounds[1] > y1 + 1 or pb.bounds[3] < y0 - 1:
                    continue
                if g.distance(pb) < 0.2:
                    return True
        for o in board.GetTracks():
            if o.GetNetCode() == net:
                continue
            if o.GetClass() == "PCB_VIA":
                og = Point(mm(o.GetPosition())).buffer(pcbnew.ToMM(o.GetWidth()) / 2)
            elif o.GetLayer() == lay:
                og = shape(o)
            else:
                continue
            if og.bounds[0] > x1 + 1 or og.bounds[2] < x0 - 1 or og.bounds[1] > y1 + 1 or og.bounds[3] < y0 - 1:
                continue
            if g.distance(og) < 0.2:
                return True
        return False
    n = 0
    for ref in (NT_REFS if ties is None else ties):
        fp = board.FindFootprintByReference(ref)
        if not fp:
            continue
        pp = [(pcbnew.ToMM(pd.GetPosition().x), pcbnew.ToMM(pd.GetPosition().y), pcbnew.ToMM(pd.GetSize().x) / 2) for pd in fp.Pads()]
        if len(pp) != 2:
            continue
        bar = LineString([pp[0][:2], pp[1][:2]]).buffer(pp[0][2], cap_style=2)   # the tie's copper bar: pad centre to pad centre, pad-wide
        cx, cy = bar.centroid.x, bar.centroid.y
        for pd in fp.Pads():
            px, py = pcbnew.ToMM(pd.GetPosition().x), pcbnew.ToMM(pd.GetPosition().y)
            dx, dy = px - cx, py - cy
            L = math.hypot(dx, dy) or 1.0
            r = pcbnew.ToMM(pd.GetSize().x) / 2
            ox, oy = px + dx / L * 0.75 * r, py + dy / L * 0.75 * r
            hx, hy = pcbnew.ToMM(pd.GetSize().x) / 2, pcbnew.ToMM(pd.GetSize().y) / 2
            for t in list(board.GetTracks()):
                if t.GetClass() != "PCB_TRACK" or t.GetLayer() != pcbnew.F_Cu or t.GetNetCode() != pd.GetNetCode():
                    continue
                for end in ("Start", "End"):
                    p = getattr(t, "Get" + end)()
                    if abs(pcbnew.ToMM(p.x) - px) <= hx and abs(pcbnew.ToMM(p.y) - py) <= hy:
                        if shape(t).distance(bar) >= 0.21:
                            continue
                        old = (t.GetStart(), t.GetEnd())
                        getattr(t, "Set" + end)(pcbnew.VECTOR2I(pcbnew.FromMM(ox), pcbnew.FromMM(oy)))
                        n += 1
                        far = t.GetEnd() if end == "Start" else t.GetStart()
                        fx, fy = pcbnew.ToMM(far.x), pcbnew.ToMM(far.y)
                        w2 = pcbnew.ToMM(t.GetWidth()) / 2
                        new = [t]
                        if LineString([(fx, fy), (ox, oy)]).buffer(w2).distance(bar) < 0.21:
                            # still across the bar: an elbow, first along the far end's line, then onto the pad's outer edge
                            ex, ey = (ox, fy) if abs(dx) >= abs(dy) else (fx, oy)
                            getattr(t, "Set" + end)(pcbnew.VECTOR2I(pcbnew.FromMM(ex), pcbnew.FromMM(ey)))
                            t2 = pcbnew.PCB_TRACK(board)
                            t2.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ex), pcbnew.FromMM(ey)))
                            t2.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(ox), pcbnew.FromMM(oy)))
                            t2.SetWidth(t.GetWidth())
                            t2.SetLayer(t.GetLayer())
                            t2.SetNet(t.GetNet())
                            board.Add(t2)
                            new.append(t2)
                        if foreign_too_close(new, t.GetNetCode()):
                            for o in new:
                                board.Delete(o)
                        break
    return n


def merge_close_vias(board, gap=0.25):
    """two vias of one net closer than drill + 0.25 mm (hole-to-hole rule): the second is removed and the tracks that ended
    on it are moved to the first (W27a; Freerouting sometimes leaves such pairs)"""
    vias = [t for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]
    gone = set()
    n = 0
    for i, a in enumerate(vias):
        if id(a) in gone:
            continue
        for b in vias[i + 1:]:
            if id(b) in gone or a.GetNetCode() != b.GetNetCode():
                continue
            pa, pb = a.GetPosition(), b.GetPosition()
            d = pcbnew.ToMM(int(math.hypot(pa.x - pb.x, pa.y - pb.y)))
            if d < pcbnew.ToMM(max(a.GetDrillValue(), b.GetDrillValue())) + gap:
                for t in board.GetTracks():
                    if t.GetClass() == "PCB_TRACK" and t.GetNetCode() == b.GetNetCode():
                        if t.GetStart() == pb:
                            t.SetStart(pa)
                        if t.GetEnd() == pb:
                            t.SetEnd(pa)
                board.Delete(b)
                gone.add(id(b))
                n += 1
    pth = [pd for fp in board.GetFootprints() for pd in fp.Pads() if pd.GetDrillSize().x > 0 and pd.GetNetCode() > 0]
    for a in vias:                                   # a via whose hole crowds a same-net plated hole: its tracks go to that pad
        if id(a) in gone:
            continue
        pa = a.GetPosition()
        for pd in pth:
            if pd.GetNetCode() != a.GetNetCode():
                continue
            pp = pd.GetPosition()
            d = pcbnew.ToMM(int(math.hypot(pa.x - pp.x, pa.y - pp.y))) - pcbnew.ToMM(a.GetDrillValue() + pd.GetDrillSize().x) / 2
            if d < gap:
                for t in board.GetTracks():
                    if t.GetClass() == "PCB_TRACK" and t.GetNetCode() == a.GetNetCode():
                        if t.GetStart() == pa:
                            t.SetStart(pp)
                        if t.GetEnd() == pa:
                            t.SetEnd(pp)
                board.Delete(a)
                gone.add(id(a))
                n += 1
                break
    return n


def drop_edge(board, keep=0.5):
    """routed copper closer than `keep` mm to the board outline (KiCad's copper-to-edge rule; Freerouting only knows the
    outline) is removed: its connection is left open and listed with the others"""
    from shapely.geometry import LineString, Point
    n = 0
    inner = outline_poly(keep)
    for tr in list(board.GetTracks()):
        a = (pcbnew.ToMM(tr.GetStart().x) - OX, pcbnew.ToMM(tr.GetStart().y) - OY)
        e = (pcbnew.ToMM(tr.GetEnd().x) - OX, pcbnew.ToMM(tr.GetEnd().y) - OY)
        g = (LineString([a, e]) if a != e else Point(a)).buffer(pcbnew.ToMM(tr.GetWidth()) / 2)
        if not inner.contains(g):
            board.Delete(tr)
            n += 1
    return n


def prune_anchors(board):
    """anchor vias the router did not use are removed (stitching vias stay: the zones on both layers join them)"""
    ends = set()
    for tr in board.GetTracks():
        if tr.GetClass() == "PCB_TRACK":
            for p in (tr.GetStart(), tr.GetEnd()):
                ends.add((round(pcbnew.ToMM(p.x), 2), round(pcbnew.ToMM(p.y), 2)))
    anchors = {(round(OX + x, 2), round(OY + y, 2)) for _, x, y in ANCHORS}
    for tr in list(board.GetTracks()):
        if tr.GetClass() == "PCB_VIA":
            k = (round(pcbnew.ToMM(tr.GetPosition().x), 2), round(pcbnew.ToMM(tr.GetPosition().y), 2))
            if k in anchors and k not in ends:
                board.Remove(tr)


def drc(board):
    rpt = OUT / f"{LAY['file']}_drc.rpt"
    netclasses(board)              # W27a: Save drops the class assignment; without this the DRC ran every net as Default
    pcbnew.WriteDRCReport(board, str(rpt), pcbnew.EDA_UNITS_MILLIMETRES, True)
    t = rpt.read_text()
    t = re.sub(r"\*\* Created on .*", "** Created by rnd/kicad_pcb.py (pcbnew.WriteDRCReport, KiCad 7.0.11) **", t)
    t = t.replace(str(OUT) + "/", "")
    rpt.write_text(t)
    kinds = {}
    for m in re.finditer(r"^\[(\w+)\]", t, re.M):
        kinds[m.group(1)] = kinds.get(m.group(1), 0) + 1
    summ = re.findall(r"\*\* Found (\d+) (DRC violations|unconnected pads|Footprint errors)", t)
    tracks = [x for x in board.GetTracks() if x.GetClass() == "PCB_TRACK"]
    vias = [x for x in board.GetTracks() if x.GetClass() == "PCB_VIA"]
    widths = {n: ipc2221_width(i) for n, i in (("arm branch 20 A", 20.0), ("clamp leg 9.4 A rms", 9.4), ("supply 52 A (trip)", 52.0),
                                               ("supply 37.3 A (robot sustained)", 37.3), ("base 2.2 A sustained / 20 A fuse", 20.0))}
    return dict(board=LAY["name"], board_mm=[BW, BH], outline=LAY["outline"], area_mm2=round(outline_poly().area),
                layers=LAY["layers"], copper_um=CU * 1000, footprints=len(board.GetFootprints()), drc=summ, kinds=kinds,
                tracks=len(tracks), track_m=sum(pcbnew.ToMM(x.GetLength()) for x in tracks) / 1000, vias=len(vias),
                ipc2221_width_mm_20K_one_layer=widths)


def fab():
    """Gerbers, drill, PDFs of the selected board into hardware/safety_board/fab/<board>/ (kicad-cli 7)."""
    d = FAB / LAY["name"]
    d.mkdir(parents=True, exist_ok=True)
    for f in d.glob("*"):
        if f.is_file():
            f.unlink()
    pcb = str(PCB)
    cu = "F.Cu,B.Cu" if LAY["layers"] == 2 else "F.Cu,In1.Cu,In2.Cu,B.Cu"
    layers = cu + ",F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts"
    run = lambda *a: subprocess.run(["kicad-cli", *a], capture_output=True, text=True)   # noqa: E731
    run("pcb", "export", "gerbers", "--layers", layers, "--subtract-soldermask", "--use-drill-file-origin", "-o", str(d) + "/", pcb)
    run("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "--generate-map", "--map-format", "pdf", "-o", str(d) + "/", pcb)
    for name, ly in (("front", "F.Cu,F.SilkS,F.Mask,Edge.Cuts"), ("back", "B.Cu,B.SilkS,B.Mask,Edge.Cuts")):
        pdf = OUT / f"{LAY['file']}_pcb_{name}.pdf"
        run("pcb", "export", "pdf", "--layers", ly, "-o", str(pdf), pcb)
        shutil.copy(pdf, d / pdf.name)
    run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "-o", str(d / f"{LAY['file']}_pos.csv"), pcb)


def fab_index():
    """fab/: the two boards' folders, the schematic PDF and the BOM CSV (rnd/bom.py reads fab/safety_board_bom.csv)"""
    FAB.mkdir(parents=True, exist_ok=True)
    for f in FAB.glob("*"):
        if f.is_file():
            f.unlink()
    for f in ("safety_board_schematic.pdf", "safety_board_bom.csv"):
        if (OUT / f).exists():
            shutil.copy(OUT / f, FAB / f)


if __name__ == "__main__":
    main()
