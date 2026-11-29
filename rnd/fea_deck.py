"""W25d: FEA of the JOINED deck (the 4 printed quarters + their bolted splices), the check W24b left open.
python -m rnd.fea_deck [--h 20] [--order 2]  → docs/rnd/fea_deck.md / .json   (≈ 1 h; --report rewrites the md from the json)

Model (world mm, rnd/parts/base.py geometry as drawn):
- the four deck quarters (base.deck_quarter: plate, seam lugs, coupling bosses, hatches, wheel cut-outs) with the 0.15 mm
  seam gap widened to SEAM_GAP so the quarters touch NOWHERE except through the bolted joints;
- each bolted joint as a short bonded plug across the gap, the size of the clamped face: seam-lug M4 (Ø7, along the lug
  normal), mast coupling M5 (Ø10, the coupling 1 mm off the deck top), caster guide M4 (Ø9, the guide block 1 mm under the
  deck); the coupling and guide blocks are drawn as 6 mm plates with E × STIFF (≈ rigid, as the 40 mm blocks are, while the
  model stays plate-like enough to solve: P2 tets, PCG with a two-level additive Schwarz preconditioner). The plug's mean stress × its area is the external load that bolt carries (tension =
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
BLOCK_H = 6.0                    # the caster guide block, drawn as a 6 mm plate (stiffened, below)
COUP_T = 6.0                     # the mast coupling block (40 mm walls), drawn as a 6 mm frame plate (stiffened, below)
STIFF = 300.0                    # E multiplier on those two: ≈ (40 / 6)³, so they act as the rigid blocks they are while the model stays
#                                  plate-like (3D P2 blocks made the factorisation run out of memory on this box)
SCHWARZ = (40.0, 8.0)            # Schwarz blocks: box size, overlap (mm)
CURV = (4, 3.0)                  # gmsh: elements per 2π on curved faces, minimum element size (mm)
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
    c = Pos(-60, 0, base.Z1) * (Box(100, 100, COUP_T, align=MIN) - Box(60.6, 60.6, COUP_T, align=MIN))   # base.coupling()'s footprint, no bolt holes
    pk = base.HARNESS["plug_pocket"]                                     # with the W24c plug pocket through its front wall
    c -= Pos(sum(pk["x"]) / 2, 0, base.Z1) * Box(pk["x"][1] - pk["x"][0] + 0.2, 2 * pk["y"], COUP_T, align=MIN)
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


def stiff_region(x):
    """The coupling and caster-guide plates (E × STIFF): above the deck top + the plug gap, or under a guide's plug gap."""
    zb = base.Z1 - base.DECK_T
    m = x[2] > base.Z1 + LIFT - 0.01
    for az in base.CASTER_AZ:
        c = (base._at(az) * Pos(0, 0, 0)).position
        m = m | ((x[2] < zb - LIFT + 0.01) & (np.hypot(x[0] - c.X, x[1] - c.Y) < base.TUBE_RO + 0.5))
    return m


def assemble(mesh, order=1):
    """Basis, stiffness and boundary facets, built once per mesh; LU factors are cached per support set (ctx["lu"])."""
    from skfem import Basis, BilinearForm, ElementTetP1, ElementTetP2, ElementVector, asm
    from skfem.helpers import ddot, sym_grad, trace
    from skfem.models.elasticity import lame_parameters
    e = ElementVector(ElementTetP2() if order == 2 else ElementTetP1())
    ib = Basis(mesh, e)
    lam, mu = lame_parameters(E, NU)

    @BilinearForm
    def elast(u, v, w):
        k = np.where(stiff_region(w.x), STIFF, 1.0)
        eu, ev = sym_grad(u), sym_grad(v)
        return k * (2 * mu * ddot(eu, ev) + lam * trace(eu) * trace(ev))
    K = asm(elast, ib).tocsr()
    bnd = mesh.boundary_facets()
    xy = np.zeros((3, K.shape[0]))
    comp = np.zeros(K.shape[0], int)
    for c in range(3):                                                  # every dof's node position (vertices; P2: + edge midpoints)
        xy[:, ib.nodal_dofs[c]] = mesh.p
        comp[ib.nodal_dofs[c]] = c
        if order == 2:
            xy[:, ib.edge_dofs[c]] = mesh.p[:, mesh.edges].mean(axis=1)
            comp[ib.edge_dofs[c]] = c
    return dict(mesh=mesh, e=e, ib=ib, K=K, bnd=bnd, mids=mesh.p[:, mesh.facets[:, bnd]].mean(axis=1), lu={}, dof_xy=xy, dof_c=comp)


def _rss():
    import resource
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6


def schwarz(A, xy, comp, box=SCHWARZ[0], ov=SCHWARZ[1]):
    """Two-level additive Schwarz preconditioner: overlapping x–y boxes (box mm, overlap ov mm), each block a principal
    submatrix of the SPD reduced stiffness (so every block is SPD, floating or not), factorised once (SuperLU, single
    precision), plus a coarse space of the 6 rigid-body modes of every (non-overlapping) box, solved densely."""
    import scipy.linalg as sl
    from scipy.sparse import csr_matrix
    from scipy.sparse.linalg import LinearOperator, splu
    blocks = []
    lo = xy[:2].min(axis=1)
    nx, ny = (int(np.ceil((xy[k].max() - lo[k]) / box)) for k in (0, 1))
    owner = (np.minimum(((xy[0] - lo[0]) // box).astype(int), nx - 1) * ny + np.minimum(((xy[1] - lo[1]) // box).astype(int), ny - 1))
    for i in range(nx):
        for j in range(ny):
            x0, y0 = lo[0] + i * box, lo[1] + j * box
            idx = np.nonzero((xy[0] >= x0 - ov) & (xy[0] < x0 + box + ov) & (xy[1] >= y0 - ov) & (xy[1] < y0 + box + ov))[0]
            if len(idx):
                blocks.append((idx, splu(A[idx][:, idx].tocsc().astype(np.float32))))   # single precision: half the memory
    # coarse space: rigid-body modes per owner box (rotations about the box centroid, scaled to mm / 100)
    ids, owner = np.unique(owner, return_inverse=True)
    cen = np.vstack([np.bincount(owner, weights=xy[k]) / np.bincount(owner) for k in range(3)])
    d = (xy - cen[:, owner]) / 100.0
    n = len(comp)
    rows, cols, vals = [np.arange(n)], [6 * owner + comp], [np.ones(n)]
    for a, (c1, c2, s1, s2) in enumerate(((1, 2, -d[2], d[1]), (0, 2, d[2], -d[0]), (0, 1, -d[1], d[0]))):   # ω_a × d
        for cc, sv in ((c1, s1), (c2, s2)):
            m = comp == cc
            rows.append(np.nonzero(m)[0]), cols.append(6 * owner[m] + 3 + a), vals.append(sv[m])
    Phi = csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, 6 * len(ids)))
    A0 = (Phi.T @ (A @ Phi)).toarray()
    A0 += np.eye(len(A0)) * 1e-9 * np.trace(A0) / len(A0)
    c0 = sl.cho_factor(A0)

    def apply(r):
        z = Phi @ sl.cho_solve(c0, Phi.T @ r)
        for idx, lu in blocks:
            z[idx] += lu.solve(r[idx].astype(np.float32))
        return z
    return A, LinearOperator(A.shape, matvec=apply), len(blocks)


def solve(ctx, fixkey, fixed, loads, joints_=()):
    from scipy.sparse.linalg import cg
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
        ctx["lu"].clear()                                               # one support set's factors in memory at a time
        import gc
        gc.collect()
        D = ib.get_dofs(facets=bnd[fixed(mids)]).all()
        I = np.setdiff1d(np.arange(K.shape[0]), D)
        KI = K[I]
        A = KI[:, I].tocsr()
        del KI
        gc.collect()
        print(f"    {fixkey}: reduced {A.shape[0]:,} dof, {A.nnz:,} nnz, peak RSS {_rss():.1f} GB", flush=True)
        ctx["lu"][fixkey] = (I, schwarz(A, ctx["dof_xy"][:, I], ctx["dof_c"][I]))
        del A
    I, (A, Mp, nb) = ctx["lu"][fixkey]
    print(f"    {fixkey}: {nb} Schwarz blocks ready ({time.time() - t0:.0f} s), peak RSS {_rss():.1f} GB", flush=True)
    it = [0]

    def cb(xk):
        it[0] += 1
        if it[0] % 100 == 0:
            print(f"      {it[0]} its ({time.time() - t0:.0f} s)", flush=True)
    xs, info = cg(A, f[I], rtol=1e-8, maxiter=4000, M=Mp, callback=cb)
    if info != 0:
        raise RuntimeError(f"PCG did not converge ({info})")
    how = f"PCG + additive Schwarz ({nb} blocks), {it[0]} its"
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
    ztop = base.Z1 + LIFT + COUP_T
    Mc = Mc + m_up * L["a_mast"] * (40.0 - COUP_T) / 1000                # the stop force acts 34 mm lower on the thin coupling plate
    top = lambda x: (np.abs(x[2] - ztop) < 0.3) & (x[0] < -9) & (x[0] > -111)
    pods = {a: _pod_patch(a, zb) for a in (0, 90, 180, 270)}
    fix_all = lambda x: pods[0](x) | pods[90](x) | pods[180](x) | pods[270](x)
    C = []
    C.append(("all pods", f"mast: upper + basket {m_up * G:.0f} N down, M {Mc:.0f} N·m forward (basket at the box face + {L['a_mast']} m/s² stop), {m_up * L['a_mast']:.0f} N forward",
              fix_all, [(top, (m_up * L["a_mast"], 0.0, -m_up * G), (0.0, Mc * 1000, 0.0))]))
    for az, kind in ((135.0, "rear seam, no lugs"), (45.0, "front seam, lugs")):
        cc = np.array(list((base._at(az) * Pos(0, 0, 0)).position)[:2])
        t = np.array([-math.sin(math.radians(az)), math.cos(math.radians(az)), 0.0])
        F = L["snag"] * t
        zf = zb - LIFT - BLOCK_H
        M = np.cross(np.array([0, 0, 10.0 - zf]), F)
        sel = lambda x, cc=cc, zf=zf: (np.abs(x[2] - zf) < 0.3) & (np.hypot(x[0] - cc[0], x[1] - cc[1]) < base.TUBE_RO + 0.5)
        C.append(("all pods", f"snag caster {az:.0f}° ({kind}): {L['snag']:.0f} N tangential at the glide (M {np.linalg.norm(M) / 1000:.0f} N·m at the deck underside: {L['snag'] * (zb - 10) / 1000:.0f})",
                  fix_all, [(sel, tuple(F), tuple(M))]))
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
    return C


def calib(h, order=1):
    """Bending-stress calibration of the mesh: a 6 mm thick strip (the deck's thickness), 4 h wide and 20 h long (elements shaped
    as in the deck), clamped at one end, 100 N at the other, meshed and solved exactly as the deck. Returns (FEA σ_x gradient
    through the thickness at mid-span / beam theory)."""
    from scipy.sparse.linalg import spsolve
    from skfem import condense
    t, b, L, F = base.DECK_T, 4 * h, 20 * h, 100.0
    strip = Pos(L / 2, 0, 0) * Box(L, b, t, align=MIN)
    m = mesh(strip, h)
    ctx = assemble(m, order)
    K, ib, bnd, mids = ctx["K"], ctx["ib"], ctx["bnd"], ctx["mids"]
    fz = np.zeros(K.shape[0])
    end = bnd[mids[0] > L - 0.01]
    from skfem import ElementTetP1, FacetBasis, LinearForm, asm
    fb = FacetBasis(m, ctx["e"], facets=end)
    area = b * t
    fz += asm(LinearForm(lambda v, w: -F / area * v[2]), fb)
    D = ib.get_dofs(facets=bnd[mids[0] < 0.01]).all()
    u = np.zeros(K.shape[0])
    A, bb, _, I = condense(K, fz, D=D)
    u[I] = spsolve(A.tocsc(), bb)
    from skfem.models.elasticity import lame_parameters
    lam, mu = lame_parameters(E, NU)
    Gd = ib.interpolate(u).grad
    exx = Gd[0, 0].mean(axis=1)
    eyy, ezz = Gd[1, 1].mean(axis=1), Gd[2, 2].mean(axis=1)
    sxx = 2 * mu * exx + lam * (exx + eyy + ezz)
    cen = m.p[:, m.t].mean(axis=1)
    sel = (np.abs(cen[0] - L / 2) < 2 * h)
    zc = cen[2][sel]
    k = np.polyfit(zc - t / 2, sxx[sel], 1)[0]                           # σ_x gradient through the thickness
    beam = F * (L / 2) / (b * t ** 3 / 12)                               # M / I (MPa per mm)
    return float(k / beam), m.t.shape[1]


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


READING = [
    "**Reading (W25d):**",
    "- **The bolts are not the weak link; the 6 mm flat deck plate is.** Mast case: the front coupling bolts push the deck down "
    "(≈ 0.5 kN each) ≈ 100 mm from the nearest pod bridge, so the mast moment goes through plate bending: the deck reads about "
    "2.4× over the 12 MPa allowable round the coupling and sags ≈ 8–9 mm. W24b's hand calcs checked the bolts and the washer "
    "bearing, never the plate. Seam bolts: ≈ 0.1 kN tension (hand calc 0.57 kN): the 4 left after D33 are ample.",
    "- **Caster snag (as W24b drew it, the guide hung from the deck only):** the 61 N·m snag moment bends the deck round the "
    "guide (≈ 5× over the allowable; ≈ 11–16 mm) and the guide bolts reach ≈ 1.4 kN (1.6× on the washer bearing, under the 2× "
    "target). W25d adds the $0 fix: a printed ring on the belly round each guide's tube foot (covers.CASTER_RING), so the guide "
    "is a post between the belly (in-plane, 505 N) and the deck (65 N); the deck moment drops to a fraction (not re-run: the belly "
    "is not in this model).",
    "- **Threshold bump (force-controlled: 372 N + 47 N·m on one pod, the other three fixed) is an upper bound, not a state the "
    "robot reaches:** the bumped quarter is held only by its seam bolts and caster guides, so the deck has almost no twist "
    "stiffness (w0: ≈ 146 mm at the full force): on a real 15 mm step the wheel unloads long before 372 N (≈ 15 / 146 of it). "
    "At the full force the front seam bolts read ≈ 0.6 kN (1.9× on the 1.19 kN lug-under-nut estimate); at the 15 mm step "
    "≈ 0.06 kN. The flexible deck also means the base will not share wheel load on uneven floor by deck stiffness (a mild "
    "suspension: good for traction, to watch for the lidar and coupling on the w0 / w90 quarters).",
    "- **Where material is needed:** a load path from the coupling to the pods. Under the deck the cans (top z 121), hangers and the "
    "W24c ring trunk (z 140) leave ≈ 4 mm for ribs between r 60 and 103, and a coupling-wide saddle cannot reach the w90 / w270 pod "
    "bolts within the 256 mm bed, so it needs a design pass (lead's queue): a deep printed frame round the battery bay tying the "
    "coupling bosses to the four pod bridges, or a 6061 flat bar under the deck pod-to-pod through the coupling bolts (≈ $8, cost "
    "rule 3). Until then the mast case is the base's open structural item; the margins in base_fasteners.md are bolt margins.",
    "- Model limits: solid 6 mm PETG (the printed deck with 25 % infill is softer); bonded plugs carry compression and in-plane "
    "shear that a real joint takes by bearing and friction; pods fixed at their bolt patches (their bridges would stiffen the deck "
    "a little); coupling and guide blocks as stiffened 6 mm plates.",
]


def main(argv=()):
    argv = list(argv) or sys.argv[1:]
    if "--report" in argv:                                              # rewrite the md from the saved json
        d = json.loads((DOCS / "fea_deck.json").read_text())
        for c in d["cases"]:
            c["band"] = {float(k): v for k, v in c["band"].items()}
        write(d["cases"], d["h"], d["order"], 1, tuple(d.get("cal") or ()) or calib(d["h"], d["order"]))
        return d["cases"]
    h = float(argv[argv.index("--h") + 1]) if "--h" in argv else 20.0
    order = int(argv[argv.index("--order") + 1]) if "--order" in argv else 2
    t0 = time.time()
    cal = calib(h, order)
    print(f"bending calibration (6 mm strip, h {h}, P{order}): FEA / beam theory = {cal[0]:.3f}", flush=True)
    solid = model()
    ns = len(solid.solids())
    msh = mesh(solid, h)
    print(f"model: {ns} solid(s), mesh {msh.t.shape[1]:,} tets ({time.time() - t0:.0f} s)", flush=True)
    J = joints()
    res = []
    ctx = assemble(msh, order)
    print(f"assembled {ctx['K'].shape[0]:,} dof, {ctx['K'].nnz:,} nnz ({time.time() - t0:.0f} s, peak RSS {_rss():.1f} GB)", flush=True)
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
        write(res, h, order, ns, cal)                                   # after every case (a long run keeps what it has)
    return res


def write(res, h, order, ns, cal=None):
    from collections import defaultdict
    cap = dict(seam=base.CAP["comp"] * 26.5, coupling=base.CAP["ins"][5], caster=base.CAP["comp"] * 50.0)
    hand = {r["group"]: r["load"] for r in base.fastener_loads()}
    L = ["# Joined-deck FEA (W25d, generated by `python -m rnd.fea_deck`)", "",
         __doc__.split("\n\n", 1)[1].strip(), "",
         f"Mesh: {res[0]['n']:,} tets (P{order}, h {h} mm, {res[0]['ndof']:,} dof), {ns} fused solid(s); {res[0]['how']} (two-level additive "
         "Schwarz: overlapping x–y boxes + their rigid-body modes; no sparse direct solve of the whole model fits this machine). "
         + (f"Bending check of the same mesh settings on a 6 × 30 × 150 mm cantilever strip: FEA / beam theory = **{cal[0]:.2f}** "
            "(P1 tets read 0.46 even at h 6, hence P2). " if cal else "")
         + "Stress: 99.5th percentile of the deck elements' von Mises (plugs, coupling and guide blocks excluded).", "",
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
    L += [""] + READING
    (DOCS / "fea_deck.md").write_text("\n".join(L) + "\n")
    (DOCS / "fea_deck.json").write_text(json.dumps(dict(h=h, order=order, cal=list(cal) if cal else None, cases=res), indent=1))


if __name__ == "__main__":
    main()
