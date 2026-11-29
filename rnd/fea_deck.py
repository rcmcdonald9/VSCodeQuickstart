"""W25d: FEA of the JOINED deck (the 4 printed quarters + their bolted splices), the check W24b left open.
python -m rnd.fea_deck [--h 6] [--order 2]  → docs/rnd/fea_deck.md / .json

Model (world mm, rnd/parts/base.py geometry as drawn):
- the four deck quarters (base.deck_quarter: plate, seam lugs, coupling bosses, hatches, wheel cut-outs) with the 0.15 mm
  seam gap widened to SEAM_GAP so the quarters touch NOWHERE except through the bolted joints;
- each bolted joint as a short bonded plug across the gap, the size of the clamped face: seam-lug M4 (Ø7, along the lug
  normal), mast coupling M5 (Ø10, coupling raised 1 mm off the deck top), caster guide M4 (Ø9, the top 20 mm of the guide
  block hung 1 mm under the deck). The plug's mean stress × its area is the external load that bolt carries (tension =
  the joint opening, shear = slip the bolt or friction must hold). A bonded plug carries compression too, where a real
  preloaded joint bears beside the bolt: the plug figures are the load the joint sees, to compare with the hand calcs.
- supports: the pod bolt patches (Ø14 round each base.POD_BOLTS hole on the deck underside), fixed;
- material: printed PETG E 1.8 GPa, ν 0.38, the 6 mm deck as a solid plate (its ribbed infill is not modelled; the
  wall + top/bottom skins carry most of the bending). Allowable 12 MPa across layers (rnd/fea.py).

Cases (base.LOADS, the W24b hand-calc inputs):
1. mast: the upper (22 kg) + the 9.07 kg basket on the coupling, the basket moment at the load-box face + a 1.0 m/s² stop
   at the upper's COM height (58 N·m, pitching forward), 31 N forward: the coupling's top face, all four pods fixed;
2. threshold bump: the worst wheel 2 × 0.455 × W = 372 N up + the 144 N radial edge force at the floor, as force + moment
   on that pod's bolt patches (w0: its quarter is held only by the seam lugs; w90: lugs + coupling), the other three pods
   fixed; the upper's weight and basket moment on the coupling;
3. caster snag: 440 N (the per-foot limit, tip.md W17) at the glide 10 mm off the floor, as force + moment on the guide
   block's bottom face, tangential (across the seam the guide straddles) at a rear (135°, no lugs) and a front (45°) caster.
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from build123d import Align, Cylinder, Plane, Pos, Rot, Box

from .fea import ALLOW, E, NU
from .parts import base

DOCS = Path(__file__).resolve().parent.parent / "docs" / "rnd"
MIN = (Align.CENTER, Align.CENTER, Align.MIN)
SEAM_GAP = 1.0                   # FEA seam gap (the CAD's 0.15 mm, widened so the mesh does not bridge it)
LIFT = 1.0                       # coupling / guide block stand-off: they touch the deck only through their bolt plugs
BLOCK_H = 20.0                   # top of the caster guide block kept in the model
CURV = (7, 1.5)                  # gmsh: elements per 2π on curved faces, minimum element size (mm)
POD_PATCH = 7.0                  # pod bolt patch radius (washer / insert face)
G = 9.81


def _cyl_between(p0, p1, r):
    v = np.subtract(p1, p0)
    L = float(np.linalg.norm(v))
    return Plane(origin=tuple(p0), z_dir=tuple(v / L)).location * Cylinder(r, L, align=MIN)


def joints():
    """[(name, group, centre (3,), axis (3,), r, half-length of the gap)] for every bolted splice in the model."""
    J = []
    S = base.deck_sites()
    for lab, (x, y, z), ax in S["seam"]:
        a = math.atan2(-ax[0], ax[1])                                    # the seam's radial direction u (ax = n)
        u = (math.cos(a), math.sin(a))
        r = x * u[0] + y * u[1]
        J.append((lab, "seam", np.array([u[0] * r, u[1] * r, z]), np.array(ax), 3.5, SEAM_GAP / 2))
    for lab, (x, y, z), ax in S["coupling"]:
        J.append((lab, "coupling", np.array([x, y, base.Z1 + LIFT / 2]), np.array([0.0, 0, 1]), 5.0, LIFT / 2))
    for lab, (x, y, z), ax in S["hanger"]:
        if z > base.Z1 + 1:                                               # w180: its pair passes the coupling
            J.append((lab, "coupling", np.array([x, y, base.Z1 + LIFT / 2]), np.array([0.0, 0, 1]), 5.0, LIFT / 2))
    zb = base.Z1 - base.DECK_T
    for lab, (x, y, z), ax in S["caster"]:
        J.append((lab, "caster", np.array([x, y, zb - LIFT / 2]), np.array([0.0, 0, 1]), 4.5, LIFT / 2))
    return J


def model():
    """One fused solid: quarters (seams opened to SEAM_GAP) + plugs + the raised coupling + the guide block tops."""
    zb = base.Z1 - base.DECK_T
    deck = None
    for q in range(4):
        p = base.deck_quarter(q)
        for a in (45.0, 135.0, 225.0, 315.0):                            # open the seam to SEAM_GAP
            p -= Rot(0, 0, a) * Pos(150.0, 0, zb - 40) * Box(320.0, SEAM_GAP, 60.0, align=MIN)
        deck = p if deck is None else deck + p
    c = Pos(-60, 0, base.Z1) * (Box(100, 100, 40, align=MIN) - Box(60.6, 60.6, 40, align=MIN))   # base.coupling() without its bolt holes (the bolts fill them)
    solid = deck + Pos(0, 0, LIFT) * c
    for az in base.CASTER_AZ:
        blk = base._at(az) * Pos(0, 0, zb - LIFT - BLOCK_H) * Cylinder(base.TUBE_RO, BLOCK_H, align=MIN)
        for s in (1, -1):
            blk -= base._at(az) * Pos(0, s * base.ROD_Y, zb - LIFT - BLOCK_H) * Cylinder(base.BORE_R, BLOCK_H, align=MIN)
        solid += blk
    for name, grp, c0, ax, r, hl in joints():
        e = hl + 0.4                                                     # 0.4 mm into each side
        solid += _cyl_between(c0 - e * ax, c0 + e * ax, r)
    return max(solid.solids(), key=lambda s: s.volume)   # (the fuse leaves a zero-volume sliver solid)


def mesh(part, h):
    """rnd.fea._mesh_part with curvature sizing (CURV: the Ø4.5–5.5 holes) and HXT, on the fused model."""
    import tempfile
    import gmsh
    import meshio
    from build123d import export_step
    from skfem import MeshTet
    with tempfile.TemporaryDirectory() as td:
        stp = Path(td) / "p.step"
        export_step(part, str(stp))
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.occ.importShapes(str(stp))
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.CharacteristicLengthMax", h)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMin", CURV[1])
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", CURV[0])
        gmsh.option.setNumber("Mesh.Algorithm3D", 10)
        gmsh.model.mesh.generate(3)
        msh = Path(td) / "p.msh"
        gmsh.write(str(msh))
        gmsh.finalize()
        m = meshio.read(str(msh))
    tets = np.vstack([c.data for c in m.cells if c.type == "tetra"])
    P = m.points
    vol = np.abs(np.einsum("ij,ij->i", P[tets[:, 1]] - P[tets[:, 0]], np.cross(P[tets[:, 2]] - P[tets[:, 0]], P[tets[:, 3]] - P[tets[:, 0]]))) / 6
    tets = tets[vol > 1e-6 * np.median(vol)]
    used = np.unique(tets)
    remap = -np.ones(len(P), int)
    remap[used] = np.arange(len(used))
    return MeshTet(P[used].T, remap[tets].T)


def _rigid_patch_traction(pts, area, F, M):
    """Traction t(x) = F / A + Ω × (x − c) on a facet set (points pts (3, n), areas (n,)) whose resultant is F and whose
    moment about the area centroid c is M (the bolt-group / rigid-patch distribution)."""
    c = (pts * area).sum(axis=1) / area.sum()
    d = pts - c[:, None]
    J = np.zeros((3, 3))
    for k in range(d.shape[1]):
        dk = d[:, k]
        J += area[k] * (dk @ dk * np.eye(3) - np.outer(dk, dk))
    Om = np.linalg.solve(J, np.asarray(M, float))
    return c, np.asarray(F, float) / area.sum(), Om


def assemble(mesh, order=1):
    """Basis, stiffness and boundary facets, built once per mesh; LU factors are cached per support set (ctx["lu"])."""
    from skfem import Basis, ElementTetP1, ElementTetP2, ElementVector, asm
    from skfem.models.elasticity import lame_parameters, linear_elasticity
    e = ElementVector(ElementTetP2() if order == 2 else ElementTetP1())
    ib = Basis(mesh, e)
    K = asm(linear_elasticity(*lame_parameters(E, NU)), ib).tocsr()
    bnd = mesh.boundary_facets()
    return dict(mesh=mesh, e=e, ib=ib, K=K, bnd=bnd, mids=mesh.p[:, mesh.facets[:, bnd]].mean(axis=1), lu={})


def solve(ctx, fixkey, fixed, loads, joints_=()):
    from scipy.sparse.linalg import splu
    from skfem import ElementTetP1, FacetBasis, LinearForm, asm
    from skfem.models.elasticity import lame_parameters
    mesh, e, ib, K, bnd, mids = (ctx[k] for k in ("mesh", "e", "ib", "K", "bnd", "mids"))
    f = np.zeros(K.shape[0])
    P1 = ElementTetP1()
    for sel, F, M in loads:
        facets = bnd[sel(mids)]
        if len(facets) == 0:
            raise ValueError("load selection is empty")
        fb1 = FacetBasis(mesh, P1, facets=facets)
        area = asm(LinearForm(lambda v, w: v), fb1)                     # nodal area weights (P1, sums to the area)
        nodes = np.nonzero(area)[0]
        c, t0, Om = _rigid_patch_traction(mesh.p[:, nodes], area[nodes], F, M)
        fb = FacetBasis(mesh, e, facets=facets)

        @LinearForm
        def trac(v, w, c=c, t0=t0, Om=Om):
            d = [w.x[i] - c[i] for i in range(3)]
            t = [t0[0] + Om[1] * d[2] - Om[2] * d[1], t0[1] + Om[2] * d[0] - Om[0] * d[2], t0[2] + Om[0] * d[1] - Om[1] * d[0]]
            return t[0] * v[0] + t[1] * v[1] + t[2] * v[2]
        f += asm(trac, fb)
    t0 = time.time()
    if fixkey not in ctx["lu"]:
        D = ib.get_dofs(facets=bnd[fixed(mids)]).all()
        I = np.setdiff1d(np.arange(K.shape[0]), D)
        ctx["lu"][fixkey] = (I, splu(K[I][:, I].tocsc(), permc_spec="MMD_AT_PLUS_A"))
    I, lu = ctx["lu"][fixkey]
    xs = lu.solve(f[I])
    how = "LU"
    u = np.zeros(K.shape[0])
    u[I] = xs
    lam, mu = lame_parameters(E, NU)
    Gd = ib.interpolate(u).grad                                         # (3, 3, nel, nqp)
    eps = 0.5 * (Gd + np.transpose(Gd, (1, 0, 2, 3)))
    tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
    sig = 2 * mu * eps
    for i in range(3):
        sig[i, i] = sig[i, i] + lam * tr
    dev = sig.copy()
    for i in range(3):
        dev[i, i] = dev[i, i] - (sig[0, 0] + sig[1, 1] + sig[2, 2]) / 3
    vm = np.sqrt(1.5 * np.sum(dev ** 2, axis=(0, 1))).max(axis=1)
    sig_el = sig.mean(axis=3)                                           # (3, 3, nel)
    cen = mesh.p[:, mesh.t].mean(axis=1)                                # (3, nel)
    vol = np.abs(np.linalg.det(np.stack([mesh.p[:, mesh.t[i]] - mesh.p[:, mesh.t[0]] for i in (1, 2, 3)], axis=1).transpose(2, 0, 1))) / 6
    un = np.vstack([u[ib.nodal_dofs[c]] for c in range(3)])
    jf = []
    for name, grp, c0, ax, r, hl in joints_:
        d = cen - c0[:, None]
        s = ax @ d
        rad = np.linalg.norm(d - np.outer(ax, s), axis=0)
        m = (np.abs(s) <= hl) & (rad <= r)
        if not m.any():
            jf.append(dict(name=name, group=grp, N=float("nan"), V=float("nan"), n_el=0))
            continue
        S = (sig_el[:, :, m] * vol[m]).sum(axis=2) / vol[m].sum()
        tvec = S @ ax * (math.pi * r * r)
        N = float(tvec @ ax)
        V = float(np.linalg.norm(tvec - N * ax))
        jf.append(dict(name=name, group=grp, N=N, V=V, n_el=int(m.sum())))
    return dict(vm=vm, cen=cen, vol=vol, dmax=float(np.sqrt((un ** 2).sum(axis=0)).max()), n=mesh.t.shape[1], ndof=int(K.shape[0]),
                how=how, t_solve=time.time() - t0, joints=jf)


def _pod_patch(ang, zb, r=POD_PATCH):
    pts = [np.array(base._rz(ang, base.HUB_R - sz, sy)) for sz, sy in base.POD_BOLTS]

    def sel(x):
        m = np.abs(x[2] - zb) < 0.3
        near = np.zeros(x.shape[1], bool)
        for p in pts:
            near |= np.hypot(x[0] - p[0], x[1] - p[1]) < r
        return m & near
    return sel


def cases():
    L = base.LOADS
    zb = base.Z1 - base.DECK_T
    W = (L["m_robot"] + L["m_basket"]) * G
    m_up = L["m_upper"] + L["m_basket"]
    Mc = L["m_basket"] * G * L["x_basket"] + m_up * L["a_mast"] * L["h_upper"]
    Mbasket = L["m_basket"] * G * L["x_basket"]
    ztop = base.Z1 + LIFT + 40.0
    top = lambda x: (np.abs(x[2] - ztop) < 0.3) & (x[0] < -9) & (x[0] > -111)
    pods = {a: _pod_patch(a, zb) for a in (0, 90, 180, 270)}
    fix_all = lambda x: pods[0](x) | pods[90](x) | pods[180](x) | pods[270](x)
    C = []
    C.append(("all pods", f"mast: upper + basket {m_up * G:.0f} N down, M {Mc:.0f} N·m forward (basket at the box face + {L['a_mast']} m/s² stop), {m_up * L['a_mast']:.0f} N forward",
              fix_all, [(top, (m_up * L["a_mast"], 0.0, -m_up * G), (0.0, Mc * 1000, 0.0))]))
    Fz, Ft = L["bump"] * L["wheel_share"] * W, L["tau"] / L["r_wheel"]
    for a in (0, 90):
        u = np.array([math.cos(math.radians(a)), math.sin(math.radians(a)), 0.0])
        F = Ft * u + np.array([0, 0, Fz])
        pts = np.array([list(base._rz(a, base.HUB_R - sz, sy)) + [zb] for sz, sy in base.POD_BOLTS])
        c = pts.mean(axis=0)
        contact = np.array([base.R_W * u[0], base.R_W * u[1], 0.0])
        M = np.cross(contact - c, F)
        others = [b for b in (0, 90, 180, 270) if b != a]
        C.append((f"pods but w{a}", f"bump w{a}: wheel {Fz:.0f} N up + {Ft:.0f} N radial at the floor (M {np.linalg.norm(M) / 1000:.1f} N·m on the pod), upper weight + basket moment on the coupling",
                  lambda x, o=others: pods[o[0]](x) | pods[o[1]](x) | pods[o[2]](x),
                  [(pods[a], tuple(F), tuple(M)), (top, (0.0, 0.0, -m_up * G), (0.0, Mbasket * 1000, 0.0))]))
    for az, kind in ((135.0, "rear seam, no lugs"), (45.0, "front seam, lugs")):
        cc = np.array(list((base._at(az) * Pos(0, 0, 0)).position)[:2])
        t = np.array([-math.sin(math.radians(az)), math.cos(math.radians(az)), 0.0])
        F = L["snag"] * t
        zf = zb - LIFT - BLOCK_H
        M = np.cross(np.array([0, 0, 10.0 - zf]), F)
        sel = lambda x, cc=cc, zf=zf: (np.abs(x[2] - zf) < 0.3) & (np.hypot(x[0] - cc[0], x[1] - cc[1]) < base.TUBE_RO + 0.5)
        C.append(("all pods", f"snag caster {az:.0f}° ({kind}): {L['snag']:.0f} N tangential at the glide (M {np.linalg.norm(M) / 1000:.0f} N·m at the deck underside: {L['snag'] * (zb - 10) / 1000:.0f})",
                  fix_all, [(sel, tuple(F), tuple(M))]))
    return C


def _deck_mask(cen):
    """Elements of the deck quarters (not the plugs, the coupling or the guide blocks)."""
    zb = base.Z1 - base.DECK_T
    out = (cen[2] >= base.SEAM["z"][0] - 0.5) & (cen[2] <= base.Z1 + 0.01)
    for name, grp, c0, ax, r, hl in joints():
        d = cen - c0[:, None]
        s = ax @ d
        rad = np.linalg.norm(d - np.outer(ax, s), axis=0)
        out &= ~((np.abs(s) <= hl + 0.01) & (rad <= r + 0.01))
    for az in base.CASTER_AZ:
        cc = (base._at(az) * Pos(0, 0, 0)).position
        out &= ~((np.hypot(cen[0] - cc.X, cen[1] - cc.Y) < base.TUBE_RO + 0.1) & (cen[2] < zb - 0.01))
    return out


def main(argv=()):
    argv = list(argv) or sys.argv[1:]
    h = float(argv[argv.index("--h") + 1]) if "--h" in argv else 6.0
    order = int(argv[argv.index("--order") + 1]) if "--order" in argv else 2
    t0 = time.time()
    solid = model()
    ns = len(solid.solids())
    msh = mesh(solid, h)
    print(f"model: {ns} solid(s), mesh {msh.t.shape[1]:,} tets ({time.time() - t0:.0f} s)", flush=True)
    J = joints()
    res = []
    ctx = assemble(msh, order)
    print(f"assembled {ctx['K'].shape[0]:,} dof ({time.time() - t0:.0f} s)", flush=True)
    for fixkey, name, fixed, loads in cases():
        r = solve(ctx, fixkey, fixed, loads, joints_=J)
        dm = _deck_mask(r["cen"])
        vmd = r["vm"][dm]
        k = np.argmax(np.where(dm, r["vm"], -1))
        pk = r["cen"][:, k]
        quarter = [q for q in range(4) if base._in_quarter(q, pk[0], pk[1])][0]
        band = {lo: float(r["vol"][dm & (r["vm"] >= lo)].sum() / r["vol"][dm].sum()) for lo in (0.5, 1.0, 2.0, 4.0)}
        row = dict(case=name, n=r["n"], ndof=r["ndof"], how=r["how"], t=round(r["t_solve"]), vm99=float(np.quantile(vmd, 0.995)), vmax=float(vmd.max()),
                   peak=[round(float(v), 1) for v in pk], peak_quarter=quarter, dmax=r["dmax"], band=band, joints=r["joints"])
        res.append(row)
        js = sorted(r["joints"], key=lambda j: -abs(j["N"]) if j["N"] == j["N"] else 0)
        print(f"{name}\n  vm99 {row['vm99']:.2f} MPa (max {row['vmax']:.2f} at {row['peak']}, deck{quarter}), dmax {row['dmax']:.2f} mm, {r['n']:,} tets / {r['ndof']:,} dof, {r['how']} {r['t_solve']:.0f} s", flush=True)
        for j in js[:6]:
            print(f"    {j['name']}: N {j['N']:+.0f} N, V {j['V']:.0f} N ({j['n_el']} el)", flush=True)
    write(res, h, order, ns)
    return res


def write(res, h, order, ns):
    from collections import defaultdict
    cap = dict(seam=base.CAP["comp"] * 26.5, coupling=base.CAP["ins"][5], caster=base.CAP["comp"] * 50.0)
    hand = {r["group"]: r["load"] for r in base.fastener_loads()}
    L = ["# Joined-deck FEA (W25d, generated by `python -m rnd.fea_deck`)", "",
         __doc__.split("\n\n", 1)[1].strip(), "",
         f"Mesh: {res[0]['n']:,} tets (P{order}, h {h} mm, {res[0]['ndof']:,} dof), {ns} fused solid(s). "
         "Stress: 99.5th percentile of the deck elements' von Mises (plugs, coupling and guide blocks excluded).", "",
         "| Case | Deck von Mises (99.5th pct) | Max (where) | Margin vs 12 MPa | Max displacement | Deck volume ≥ 1 / ≥ 2 MPa |",
         "|---|---|---|---|---|---|"]
    for r in res:
        L.append(f"| {r['case']} | {r['vm99']:.2f} MPa | {r['vmax']:.1f} MPa (deck{r['peak_quarter']}, {r['peak']}) | {ALLOW / r['vm99']:.1f}× {'✅' if ALLOW / r['vm99'] >= 2 else '❌'} | "
                 f"{r['dmax']:.2f} mm | {100 * r['band'][1.0]:.1f} % / {100 * r['band'][2.0]:.1f} % |")
    L += ["", "**Bolted splices** (worst case per joint over the cases above; N = the external tension the plug carries, + = opening; "
          "V = shear across the joint). Hand calc = base.fastener_loads() (W24b / W25d).", "",
          "| Joint | Worst tension N (case) | Worst shear V (case) | Hand-calc load | Capacity (hand-calc basis) | FEA margin |", "|---|---|---|---|---|---|"]
    worst = defaultdict(lambda: dict(N=-1e9, V=0.0, cN="", cV=""))
    for r in res:
        for j in r["joints"]:
            w = worst[j["name"]]
            w["group"] = j["group"]
            if j["N"] > w["N"]:
                w["N"], w["cN"] = j["N"], r["case"].split(":")[0]
            if j["V"] > w["V"]:
                w["V"], w["cV"] = j["V"], r["case"].split(":")[0]
    for name, w in sorted(worst.items(), key=lambda kv: (kv[1]["group"], kv[0])):
        g = w["group"]
        L.append(f"| {name} | {w['N']:+.0f} N ({w['cN']}) | {w['V']:.0f} N ({w['cV']}) | {hand.get(g, '–')} N | {cap[g]:.0f} N | "
                 f"{cap[g] / max(w['N'], 1):.1f}× |")
    (DOCS / "fea_deck.md").write_text("\n".join(L) + "\n")
    (DOCS / "fea_deck.json").write_text(json.dumps(dict(h=h, order=order, cases=res), indent=1))


if __name__ == "__main__":
    main()
