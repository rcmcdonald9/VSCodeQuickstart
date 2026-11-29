"""W25d / W30a / W31b: FEA of the JOINED deck (the 4 printed quarters, their bolted splices and, since W30a, the A11 chassis plate).
python -m rnd.fea_deck [--h 20] [--order 2] [--only mast,snag135,…] [--posts] [--w25d]  → docs/rnd/fea_deck[_posts][_w30a].md / .json
(≈ 10–15 min a case on this shared box; --report rewrites the md from the json; --w25d runs W25d's deck: no plate, no tubes;
W31b: PIP_DECK_PLATE=full (default: the plate with the w0 arm) | w30a (W30a's plate) picks base.CHASSIS and the output name)

Model (world mm, rnd/parts/base.py geometry as drawn):
- the four deck quarters (base.deck_quarter: plate, seam lugs, hatches, wheel cut-outs, W30a's 3 mm underside pocket) with the
  0.15 mm seam gap widened to SEAM_GAP so the quarters touch NOWHERE except through the bolted joints and the chassis plate;
- **W30a: the chassis plate** (base.chassis_plate: 3 mm 6061-T6, E 69 GPa, ν 0.33; W31b: with or without the w0 arm, PIP_DECK_PLATE) in the pocket, meshed as its own volume
  (gmsh fragment: conformal, bonded to the pocket face; a clamped plate under ≥ 2 bolts a pod slips only past friction, ESTIMATE);
  it crosses all four seams;
- each bolted joint as a short bonded plug across the gap, the size of the clamped face: seam-lug M4 (Ø7, along the lug
  normal), mast coupling M5 (Ø10, the coupling 1 mm off the deck top; W30a: tapped into the plate under 3 mm of deck), caster
  guide M4 (Ø9, the guide block 1 mm under the deck); the coupling block is drawn as a 6 mm plate with E × STIFF (≈ rigid, as
  the 40 mm block is, while the model stays plate-like enough to solve: P2 tets, PCG with a two-level additive Schwarz
  preconditioner). The plug's mean stress × its area is the external load that bolt carries (tension = the joint opening,
  shear = slip the bolt or friction must hold). A bonded plug carries compression too, where a real preloaded joint bears
  beside the bolt: the plug figures are the load the joint sees, to compare with the hand calcs;
- **W30a: the caster guides as posts** (the W25d belly ring, covers.CASTER_RING): each guide's printed block (z 78 … 148, Ø68,
  the rod bores through) on its tube (z 28 … 78, drawn solid with E scaled to the 2 mm tube's bending stiffness, × TUBE_K;
  W31b: the block's hollow middle, z 85 … 127, × GUIDE_K, its wall + rod sleeves), the tube foot held sideways (x, y) by the
  belly ring, free vertically (the belly in-plane is far stiffer than the post);
- supports: the pod bolt patches (Ø14 round each base.POD_BOLTS hole on the deck / plate underside), fixed;
- material: printed PETG E 1.8 GPa, ν 0.38, the 6 mm deck as a solid plate (its ribbed infill is not modelled; the
  wall + top/bottom skins carry most of the bending). Allowables: PETG 12 MPa across layers (rnd/fea.py: layer adhesion × 0.5,
  then × 2 safety, so ≥ 1× passes, as rnd.fea); 6061-T6 sheet 241 MPa yield (ASTM B209 minimum) / 1.5 = 160 MPa.

Cases (base.LOADS, the W24b hand-calc inputs):
1. mast: the upper (22 kg) + the 9.07 kg basket on the coupling, the basket moment at the load-box face + a 1.0 m/s² stop
   at the upper's COM height (58 N·m, pitching forward), 31 N forward: the coupling's top face, all four pods fixed;
2. threshold bump: the worst wheel 2 × 0.455 × W = 372 N up + the 144 N radial edge force at the floor, as force + moment
   on that pod's bolt patches (w0 / w90), the other three pods fixed; the upper's weight and basket moment on the coupling;
3. caster snag: 440 N (the per-foot limit, tip.md W17) at the glide 10 mm off the floor, as force + moment on the guide's rod
   bores (the unit hangs on its two rods), tangential (across the seam the guide straddles) at a rear (135°, no lugs) and a
   front (45°) caster.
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
COUP_T = 6.0                     # the mast coupling block (40 mm walls), drawn as a 6 mm frame plate (stiffened, below)
STIFF = 300.0                    # E multiplier on it: ≈ (40 / 6)³, so it acts as the rigid block it is while the model stays plate-like
E_AL, NU_AL = 69000.0, 0.33      # 6061-T6
ALLOW_AL = 241.0 / 1.5           # 6061-T6 sheet yield (ASTM B209 min) / 1.5 (steel / metal target, RND_PLAN)
TUBE_K = (math.pi * 33.0 ** 3 * 2.0) / (math.pi * base.TUBE_RO ** 4 / 4)   # 2 mm tube (r 32 … 34) EI / solid Ø68 EI ≈ 0.21
_gc = base.GUIDE_CAVITY or {}
GUIDE_K = ((base.TUBE_RO ** 4 - _gc["r"] ** 4 + 2 * (_gc["sleeve"] ** 4 - base.BORE_R ** 4)) / base.TUBE_RO ** 4) if _gc else 1.0
#                                W31b: the hollow guide block (base.GUIDE_CAVITY, z 85 … 127): 3 mm wall + the two rod sleeves (about the axis
#                                through them, the weaker one; webs and pad not counted) EI / solid Ø68 EI ≈ 0.32
RING = (base.Z0 + base.BELLY_T, base.Z0 + base.BELLY_T + 4.0)            # covers.CASTER_RING: the belly ring's height on the tube foot
SCHWARZ = (40.0, 8.0)            # Schwarz blocks: box size, overlap (mm)
CURV = (4, 3.0)                  # gmsh: elements per 2π on curved faces, minimum element size (mm)
POD_PATCH = 7.0                  # pod bolt patch radius (washer / insert face)
G = 9.81
CFG = dict(plate=True, tubes=True, spec=None, posts=False)   # --w25d: plate False, tubes False (W25d's model); --posts: pods as posts
POST = dict(r=(128.0, 175.0), w=80.0, plates=(149.0, 175.0), seat=(66.0, 86.0), k=0.8)   # --posts: the pod drawn as a post under the deck:
#   its bridge (r 128 … 175, z 137 … 148, solid) on its two bearing plates (r 149 … 175 drawn solid, E × k ≈ the two 8 mm plates' bending
#   stiffness), z 28 … 137; the wheel's floor force enters at the bearing seats (z 66 … 86 on the plates' faces); the feet are held in
#   x, y by the belly (2 × M3 per pod + W30a's belly locating ribs), free vertically


def _post_local(x, a):
    """World points x (3, n) → (radial, tangential) in pod a's frame."""
    c, s_ = math.cos(math.radians(a)), math.sin(math.radians(a))
    return x[0] * c + x[1] * s_, -x[0] * s_ + x[1] * c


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
    if CFG["posts"]:                                                      # the pod bridge's 3 M5 (Ø14 clamped face) across the 1 mm gap
        for lab, (x, y, z), ax in S["pod"]:
            J.append((lab, "pod", np.array([x, y, zb - LIFT / 2]), np.array([0.0, 0, 1]), POD_PATCH, LIFT / 2))
    return J


def _guide_z0():
    return base.GUIDE_Z0 if CFG["tubes"] else base.Z1 - base.DECK_T - LIFT - 6.0


def model():
    """[PETG solid, plate solid or None]: quarters (seams opened to SEAM_GAP, the plate's pocket) + plugs + the raised
    coupling + the guides; the chassis plate on its own (meshed conformally with the deck by gmsh fragment)."""
    zb = base.Z1 - base.DECK_T
    deck = None
    for q in range(4):
        p = base.deck_quarter(q, plate=CFG["plate"], spec=CFG["spec"], pocket_grow=0.0)
        for a in (45.0, 135.0, 225.0, 315.0):                            # open the seam to SEAM_GAP
            p -= Rot(0, 0, a) * Pos(150.0, 0, zb - 40) * Box(320.0, SEAM_GAP, 60.0, align=MIN)
        deck = p if deck is None else deck + p
    c = Pos(-60, 0, base.Z1) * (Box(100, 100, COUP_T, align=MIN) - Box(60.6, 60.6, COUP_T, align=MIN))   # base.coupling()'s footprint, no bolt holes
    pk = base.HARNESS["plug_pocket"]                                     # with the W24c plug pocket through its front wall
    c -= Pos(sum(pk["x"]) / 2, 0, base.Z1) * Box(pk["x"][1] - pk["x"][0] + 0.2, 2 * pk["y"], COUP_T, align=MIN)
    solid = deck + Pos(0, 0, LIFT) * c
    z0 = _guide_z0() if not CFG["tubes"] else RING[0]
    for az in base.CASTER_AZ:                                            # the guide: block (+ W30a: its tube down to the belly ring)
        blk = base._at(az) * Pos(0, 0, z0) * Cylinder(base.TUBE_RO, zb - LIFT - z0, align=MIN)
        for s in (1, -1):
            blk -= base._at(az) * Pos(0, s * base.ROD_Y, _guide_z0()) * Cylinder(base.BORE_R, zb - LIFT - _guide_z0(), align=MIN)
        solid += blk
    if CFG["posts"]:
        (r0, r1), w, (p0, p1) = POST["r"], POST["w"], POST["plates"]
        zl = base.Z0 + base.BELLY_T
        for a in (0, 90, 180, 270):
            solid += Rot(0, 0, a) * (Pos((r0 + r1) / 2, 0, 137.0) * Box(r1 - r0, w, zb - LIFT - 137.0, align=MIN)
                                     + Pos((p0 + p1) / 2, 0, zl) * Box(p1 - p0, w, 137.0 - zl + 0.5, align=MIN))
    for name, grp, c0, ax, r, hl in joints():
        e = hl + 0.4                                                     # 0.4 mm into each side
        solid += _cyl_between(c0 - e * ax, c0 + e * ax, r)
    pet = max(solid.solids(), key=lambda s: s.volume)   # (the fuse leaves a zero-volume sliver solid)
    return [pet, base.chassis_plate(CFG["spec"]) if CFG["plate"] else None]


def mesh(parts, h):
    """gmsh (curvature sizing CURV for the Ø4–5.5 holes, HXT) of the parts, fragmented so they share their contact faces
    (bonded, conformal). Returns (MeshTet, mat): mat[k] = index of the part element k came from."""
    import tempfile
    import gmsh
    from build123d import export_step
    from skfem import MeshTet
    parts = [p for p in parts if p is not None]
    with tempfile.TemporaryDirectory() as td:
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        ins = []
        for i, p in enumerate(parts):
            stp = Path(td) / f"p{i}.step"
            export_step(p, str(stp))
            ins += [(i, t) for d, t in gmsh.model.occ.importShapes(str(stp)) if d == 3]
        if len(ins) > 1:
            _, omap = gmsh.model.occ.fragment([(3, ins[0][1])], [(3, t) for _, t in ins[1:]])
        else:
            omap = [[(3, ins[0][1])]]
        gmsh.model.occ.synchronize()
        vmat = {}
        for (i, _), new in zip(ins, omap):
            for d, t in new:
                if d == 3:
                    vmat[t] = max(vmat.get(t, -1), i)                    # (a shared volume would belong to the later part: none here)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMax", h)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMin", CURV[1])
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", CURV[0])
        gmsh.option.setNumber("Mesh.Algorithm3D", 10)
        gmsh.model.mesh.generate(3)
        ntags, xyz, _ = gmsh.model.mesh.getNodes()
        P = xyz.reshape(-1, 3)
        idx = -np.ones(int(ntags.max()) + 1, int)
        idx[ntags.astype(int)] = np.arange(len(ntags))
        T, M = [], []
        for d, t in gmsh.model.getEntities(3):
            ty, _, nt = gmsh.model.mesh.getElements(3, t)
            for k, tyk in enumerate(ty):
                if tyk == 4:
                    tt = idx[nt[k].astype(int)].reshape(-1, 4)
                    T.append(tt)
                    M.append(np.full(len(tt), vmat.get(t, 0)))
        gmsh.finalize()
    tets, mat = np.vstack(T), np.concatenate(M)
    vol = np.abs(np.einsum("ij,ij->i", P[tets[:, 1]] - P[tets[:, 0]], np.cross(P[tets[:, 2]] - P[tets[:, 0]], P[tets[:, 3]] - P[tets[:, 0]]))) / 6
    keep = vol > 1e-6 * np.median(vol)
    tets, mat = tets[keep], mat[keep]
    used = np.unique(tets)
    remap = -np.ones(len(P), int)
    remap[used] = np.arange(len(used))
    return MeshTet(P[used].T, remap[tets].T), mat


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


def kfac(x):
    """E multiplier of the PETG solid at points x: the coupling plate (× STIFF, above the deck top + the plug gap) and the
    guide tubes (× TUBE_K, below the guide block)."""
    k = np.where(x[2] > base.Z1 + LIFT - 0.01, STIFF, 1.0)
    if CFG["posts"]:
        for a in (0, 90, 180, 270):
            rr, tt = _post_local(x, a)
            k = np.where((x[2] < 137.0 - 0.01) & (rr > POST["plates"][0] - 0.5) & (rr < POST["plates"][1] + 0.5) & (np.abs(tt) < POST["w"] / 2 + 0.5), POST["k"], k)
    if CFG["tubes"]:
        for az in base.CASTER_AZ:
            c = (base._at(az) * Pos(0, 0, 0)).position
            k = np.where((x[2] < base.GUIDE_Z0 - 0.01) & (np.hypot(x[0] - c.X, x[1] - c.Y) < base.TUBE_RO + 0.5), TUBE_K, k)
            if _gc:
                k = np.where((x[2] > _gc["z"][0]) & (x[2] < _gc["z"][2]) & (np.hypot(x[0] - c.X, x[1] - c.Y) < base.TUBE_RO + 0.5), GUIDE_K, k)
    else:                                                                 # W25d: the guide block as a stiffened 6 mm plate
        zb = base.Z1 - base.DECK_T
        for az in base.CASTER_AZ:
            c = (base._at(az) * Pos(0, 0, 0)).position
            k = np.where((x[2] < zb - LIFT + 0.01) & (np.hypot(x[0] - c.X, x[1] - c.Y) < base.TUBE_RO + 0.5), STIFF, k)
    return k


def _lame(x, mat):
    """Lamé λ, μ at the quadrature points x (3, nel, nqp) for elements of material mat (nel,): 0 PETG (× kfac), 1 6061."""
    from skfem.models.elasticity import lame_parameters
    lp, mp = lame_parameters(E, NU)
    la, ma = lame_parameters(E_AL, NU_AL)
    k = kfac(x)
    al = (mat == 1)[:, None]
    return np.where(al, la, k * lp), np.where(al, ma, k * mp)


def assemble(mesh, mat, order=2):
    """Basis, stiffness and boundary facets, built once per mesh; Schwarz factors are cached per support set (ctx["lu"])."""
    from skfem import Basis, BilinearForm, ElementTetP1, ElementTetP2, ElementVector, asm
    from skfem.helpers import ddot, sym_grad, trace
    e = ElementVector(ElementTetP2() if order == 2 else ElementTetP1())
    ib = Basis(mesh, e)
    lam, mu = _lame(ib.global_coordinates().value, mat)

    @BilinearForm
    def elast(u, v, w):
        eu, ev = sym_grad(u), sym_grad(v)
        return 2 * w.mu * ddot(eu, ev) + w.lam * trace(eu) * trace(ev)
    K = asm(elast, ib, lam=lam, mu=mu).tocsr()
    bnd = mesh.boundary_facets()
    xy = np.zeros((3, K.shape[0]))
    comp = np.zeros(K.shape[0], int)
    for c in range(3):                                                  # every dof's node position (vertices; P2: + edge midpoints)
        xy[:, ib.nodal_dofs[c]] = mesh.p
        comp[ib.nodal_dofs[c]] = c
        if order == 2:
            xy[:, ib.edge_dofs[c]] = mesh.p[:, mesh.edges].mean(axis=1)
            comp[ib.edge_dofs[c]] = c
    return dict(mesh=mesh, mat=mat, e=e, ib=ib, K=K, bnd=bnd, mids=mesh.p[:, mesh.facets[:, bnd]].mean(axis=1), lu={}, dof_xy=xy, dof_c=comp,
                lam=lam, mu=mu)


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


def feet_sel(x):
    """--posts: the pods' plate feet on the belly (z 28), held in x, y."""
    m = np.zeros(x.shape[1], bool)
    if CFG["posts"]:
        for a in (0, 90, 180, 270):
            rr, tt = _post_local(x, a)
            m |= (np.abs(x[2] - RING[0]) < 0.3) & (rr > POST["plates"][0] - 0.5) & (rr < POST["plates"][1] + 0.5) & (np.abs(tt) < POST["w"] / 2 + 0.5)
    return m


def seat_sel(a):
    """--posts: pod a's bearing-seat faces (both plates' radial faces, z 66 … 86): the wheel's support / load."""
    def sel(x):
        rr, tt = _post_local(x, a)
        return ((x[2] > POST["seat"][0]) & (x[2] < POST["seat"][1]) & (np.abs(tt) < POST["w"] / 2 - 0.5)
                & ((np.abs(rr - POST["plates"][0]) < 0.3) | (np.abs(rr - POST["plates"][1]) < 0.3)))
    return sel


def ring_sel(x):
    """The guide tubes' feet inside the belly rings: the tube's bottom face (z 28, in the ring's 4 mm), held in x, y (facet
    midpoints: the h 20 facets of the tube's outer face are taller than the ring, so the foot face stands for it)."""
    m = np.zeros(x.shape[1], bool)
    for az in base.CASTER_AZ:
        c = (base._at(az) * Pos(0, 0, 0)).position
        m |= (np.abs(x[2] - RING[0]) < 0.3) & (np.hypot(x[0] - c.X, x[1] - c.Y) < base.TUBE_RO + 0.5)
    return m


def solve(ctx, fixkey, fixed, loads, joints_=()):
    from scipy.sparse.linalg import cg
    from skfem import ElementTetP1, FacetBasis, LinearForm, asm
    mesh, e, ib, K, bnd, mids = (ctx[k] for k in ("mesh", "e", "ib", "K", "bnd", "mids"))
    f = np.zeros(K.shape[0])
    P1 = ElementTetP1()
    load_nodes = None
    for sel, F, M in loads:
        facets = bnd[sel(mids)]
        if len(facets) == 0:
            raise ValueError("load selection is empty")
        if load_nodes is None:
            load_nodes = np.unique(mesh.facets[:, facets])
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
        if CFG["tubes"]:                                                 # W30a: the belly rings hold the guide tubes' feet in x, y
            Dr = ib.get_dofs(facets=bnd[ring_sel(mids) | feet_sel(mids)]).all()
            D = np.union1d(D, Dr[ctx["dof_c"][Dr] < 2])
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
        if it[0] % 200 == 0:
            print(f"      {it[0]} its ({time.time() - t0:.0f} s)", flush=True)
    xs, info = cg(A, f[I], rtol=1e-8, maxiter=8000, M=Mp, callback=cb)
    if info != 0:
        raise RuntimeError(f"PCG did not converge ({info})")
    how = f"PCG + additive Schwarz ({nb} blocks), {it[0]} its"
    u = np.zeros(K.shape[0])
    u[I] = xs
    lam, mu = ctx["lam"], ctx["mu"]                                     # (nel, nqp)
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
    # deck sag: the largest vertical displacement of the deck top (z = Z1) inside r 180, and at the coupling's front bolts
    top = (np.abs(mesh.p[2] - base.Z1) < 0.01) & (np.hypot(mesh.p[0], mesh.p[1]) < 180.0)
    ring_force = None
    if CFG["tubes"]:                                                     # the belly rings' reaction (x, y), per guide
        Kr = ctx["K"] @ u - f
        Dr = ib.get_dofs(facets=bnd[ring_sel(mids)]).all()
        Dr = Dr[ctx["dof_c"][Dr] < 2]
        ring_force = {}
        for az in base.CASTER_AZ:
            c = (base._at(az) * Pos(0, 0, 0)).position
            m = np.hypot(ctx["dof_xy"][0, Dr] - c.X, ctx["dof_xy"][1, Dr] - c.Y) < base.TUBE_RO + 1
            dd = Dr[m]
            ring_force[f"{az:.0f}"] = float(math.hypot(Kr[dd[ctx["dof_c"][dd] == 0]].sum(), Kr[dd[ctx["dof_c"][dd] == 1]].sum()))
    feet_force = None
    if CFG["posts"]:                                                     # W31b: the belly's reaction on each pod's plate feet (x, y), in the
        Kr = ctx["K"] @ u - f                                            # pod's frame: radial (+ out), tangential; sizes the pod foot → belly joint
        Df = ib.get_dofs(facets=bnd[feet_sel(mids)]).all()
        Df = Df[ctx["dof_c"][Df] < 2]
        feet_force = {}
        for a in (0, 90, 180, 270):
            rr, tt = _post_local(ctx["dof_xy"][:, Df], a)
            dd = Df[(rr > POST["plates"][0] - 1) & (rr < POST["plates"][1] + 1) & (np.abs(tt) < POST["w"] / 2 + 1)]
            fx, fy = Kr[dd[ctx["dof_c"][dd] == 0]].sum(), Kr[dd[ctx["dof_c"][dd] == 1]].sum()
            c, s_ = math.cos(math.radians(a)), math.sin(math.radians(a))
            feet_force[f"w{a}"] = [float(fx * c + fy * s_), float(-fx * s_ + fy * c)]
    return dict(vm=vm, cen=cen, vol=vol, dmax=float(np.sqrt((un ** 2).sum(axis=0)).max()), sag=float(-un[2, top].min()), load_uz=float(un[2, load_nodes].mean()),
                n=mesh.t.shape[1], ndof=int(K.shape[0]), how=how, t_solve=time.time() - t0, joints=jf, ring=ring_force, feet=feet_force)


def _pod_patch(ang, zb, r=POD_PATCH):
    pts = [np.array(base._rz(ang, base.HUB_R - sz, sy)) for sz, sy in base.POD_BOLTS]

    def sel(x):
        m = np.abs(x[2] - zb) < 0.3
        near = np.zeros(x.shape[1], bool)
        for p in pts:
            near |= np.hypot(x[0] - p[0], x[1] - p[1]) < r
        return m & near
    return sel


CASE_KEYS = ("mast", "snag135", "snag45", "bump0", "bump90")   # (+ "bump0i", "bump90i": the bump with the upper's inertia, on request)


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
    pods = {a: (seat_sel(a) if CFG["posts"] else _pod_patch(a, zb)) for a in (0, 90, 180, 270)}
    fix_all = lambda x: pods[0](x) | pods[90](x) | pods[180](x) | pods[270](x)
    C = []
    C.append(("mast", "all pods", f"mast: upper + basket {m_up * G:.0f} N down, M {Mc:.0f} N·m forward (basket at the box face + {L['a_mast']} m/s² stop), {m_up * L['a_mast']:.0f} N forward",
              fix_all, [(top, (m_up * L["a_mast"], 0.0, -m_up * G), (0.0, Mc * 1000, 0.0))]))
    for az, kind in ((135.0, "rear seam, no lugs"), (45.0, "front seam, lugs")):
        cc = np.array(list((base._at(az) * Pos(0, 0, 0)).position)[:2])
        t = np.array([-math.sin(math.radians(az)), math.cos(math.radians(az)), 0.0])
        F = L["snag"] * t
        g0, g1 = _guide_z0(), zb - LIFT
        if CFG["tubes"]:                                                  # W30a: on the rod bores (the unit hangs on its rods)
            rods = [np.array(list((base._at(az) * Pos(0, s * base.ROD_Y, 0)).position)[:2]) for s in (1, -1)]
            sel = lambda x, rods=rods, g0=g0, g1=g1: ((x[2] > g0 + 0.1) & (x[2] < g1 - 0.1)
                                                      & ((np.abs(np.hypot(x[0] - rods[0][0], x[1] - rods[0][1]) - base.BORE_R) < 0.5)
                                                         | (np.abs(np.hypot(x[0] - rods[1][0], x[1] - rods[1][1]) - base.BORE_R) < 0.5)))
            zc = (g0 + g1) / 2
        else:                                                             # W25d: on the guide block's bottom face
            sel = lambda x, cc=cc, zf=g0: (np.abs(x[2] - zf) < 0.3) & (np.hypot(x[0] - cc[0], x[1] - cc[1]) < base.TUBE_RO + 0.5)
            zc = g0
        M = np.cross(np.array([0, 0, 10.0 - zc]), F)
        C.append((f"snag{az:.0f}", "all pods", f"snag caster {az:.0f}° ({kind}): {L['snag']:.0f} N tangential at the glide (M {L['snag'] * (zb - 10) / 1000:.0f} N·m at the deck underside)",
                  fix_all, [(sel, tuple(F), tuple(M))]))
    Fz, Ft = L["bump"] * L["wheel_share"] * W, L["tau"] / L["r_wheel"]
    for a in (0, 90):
        u = np.array([math.cos(math.radians(a)), math.sin(math.radians(a)), 0.0])
        F = Ft * u + np.array([0, 0, Fz])
        pts = np.array([list(base._rz(a, base.HUB_R - sz, sy)) + [zb] for sz, sy in base.POD_BOLTS])
        c = pts.mean(axis=0)
        if CFG["posts"]:                                                  # the patch is the bearing seats: moment about their centroid
            c = np.array([*base._rz(a, sum(POST["plates"]) / 2, 0.0), sum(POST["seat"]) / 2])
        contact = np.array([base.R_W * u[0], base.R_W * u[1], 0.0])
        M = np.cross(contact - c, F)
        others = [b for b in (0, 90, 180, 270) if b != a]
        fix3 = lambda x, o=others: pods[o[0]](x) | pods[o[1]](x) | pods[o[2]](x)
        C.append((f"bump{a}", f"pods but w{a}", f"bump w{a}: wheel {Fz:.0f} N up + {Ft:.0f} N radial at the floor (M {np.linalg.norm(M) / 1000:.1f} N·m on the pod), upper weight + basket moment on the coupling",
                  fix3, [(pods[a], tuple(F), tuple(M)), (top, (0.0, 0.0, -m_up * G), (0.0, Mbasket * 1000, 0.0))]))
        # W30a: the same bump with the upper's inertia (inertia relief): the dynamic half of the wheel force (Fz / 2 over the static share)
        # accelerates the whole robot by a = (Fz / 2) / m, so the upper + basket press on the coupling with m_up (g + a); the three other
        # pods react the rest (≥ 0: W25d's force-controlled case needs them to hold the deck DOWN by Fz − m_up g)
        a_z = (Fz / 2) / (L["m_robot"] + L["m_basket"])
        C.append((f"bump{a}i", f"pods but w{a}", f"bump w{a}, upper inertia: as bump w{a}, the coupling loaded with the upper + basket × (g + {a_z:.1f} m/s²) = {m_up * (G + a_z):.0f} N",
                  fix3, [(pods[a], tuple(F), tuple(M)), (top, (0.0, 0.0, -m_up * (G + a_z)), (0.0, Mbasket * (1 + a_z / G) * 1000, 0.0))]))
    return C


def _solve_direct(m, mat, order, fixed_sel, load_sel, F, A_end):
    """Small models (the calibration strips): direct solve, F down spread over the end face (area A_end). Returns (ctx, u)."""
    from scipy.sparse.linalg import spsolve
    from skfem import FacetBasis, LinearForm, asm, condense
    ctx = assemble(m, mat, order)
    K, ib, bnd, mids = ctx["K"], ctx["ib"], ctx["bnd"], ctx["mids"]
    end = bnd[load_sel(mids)]
    fb = FacetBasis(m, ctx["e"], facets=end)
    fz = asm(LinearForm(lambda v, w: -F / A_end * v[2]), fb)
    D = ib.get_dofs(facets=bnd[fixed_sel(mids)]).all()
    u = np.zeros(K.shape[0])
    A, bb, _, I = condense(K, fz, D=D)
    u[I] = spsolve(A.tocsc(), bb)
    return ctx, u


def calib(h, order=2):
    """Bending calibration of the mesh settings: (1) W25d's 6 mm PETG strip, (2) W30a's 3 mm 6061 under 3 mm PETG (the plated
    deck, meshed as 2 fragmented volumes), each 4 h wide and 20 h long, clamped at one end, 100 N at the other. Returns
    (FEA / beam theory for the PETG strip's σ_x gradient, FEA / composite beam theory for the plated strip's tip deflection,
    tets of the PETG strip)."""
    t, b, L, F = base.DECK_T, 4 * h, 20 * h, 100.0
    strip = Pos(L / 2, 0, 0) * Box(L, b, t, align=MIN)
    m, mat = mesh([strip], h)
    ctx, u = _solve_direct(m, np.zeros_like(mat), order, lambda x: x[0] < 0.01, lambda x: x[0] > L - 0.01, F, b * t)
    from skfem.models.elasticity import lame_parameters
    lam, mu = lame_parameters(E, NU)
    Gd = ctx["ib"].interpolate(u).grad
    exx = Gd[0, 0].mean(axis=1)
    eyy, ezz = Gd[1, 1].mean(axis=1), Gd[2, 2].mean(axis=1)
    sxx = 2 * mu * exx + lam * (exx + eyy + ezz)
    cen = m.p[:, m.t].mean(axis=1)
    sel = (np.abs(cen[0] - L / 2) < 2 * h)
    k = np.polyfit(cen[2][sel] - t / 2, sxx[sel], 1)[0]
    r1 = float(k / (F * (L / 2) / (b * t ** 3 / 12)))
    # (2) the plated strip: 3 mm 6061 (z 0 … 3) under 3 mm PETG (z 3 … 6), bonded
    tp = base.CHASSIS["t"]
    al = Pos(L / 2, 0, 0) * Box(L, b, tp, align=MIN)
    pe = Pos(L / 2, 0, tp) * Box(L, b, t - tp, align=MIN)
    m2, mat2 = mesh([pe, al], h)
    ctx2, u2 = _solve_direct(m2, mat2, order, lambda x: x[0] < 0.01, lambda x: x[0] > L - 0.01, F, b * t)
    n = E_AL / E
    A1, A2 = tp * n, (t - tp)                                             # transformed section (PETG units, width 1)
    zna = (A1 * tp / 2 + A2 * (tp + (t - tp) / 2)) / (A1 + A2)
    I = n * tp ** 3 / 12 + A1 * (tp / 2 - zna) ** 2 + (t - tp) ** 3 / 12 + A2 * (tp + (t - tp) / 2 - zna) ** 2
    EI = E * I * b
    tipz = np.abs(m2.p[0] - L) < 0.01
    uz = u2[ctx2["ib"].nodal_dofs[2]][tipz].mean()
    r2 = float(-uz / (F * L ** 3 / (3 * EI)))
    return r1, r2, m.t.shape[1]


def _masks(cen, mat):
    """(deck PETG, chassis plate) element masks: the quarters' PETG (not the plugs, the coupling or the guides), the plate."""
    zb = base.Z1 - base.DECK_T
    out = (cen[2] >= base.SEAM["z"][0] - 0.5) & (cen[2] <= base.Z1 + 0.01) & (mat == 0)
    for name, grp, c0, ax, r, hl in joints():
        d = cen - c0[:, None]
        s = ax @ d
        rad = np.linalg.norm(d - np.outer(ax, s), axis=0)
        out &= ~((np.abs(s) <= hl + 0.01) & (rad <= r + 0.01))
    for az in base.CASTER_AZ:
        cc = (base._at(az) * Pos(0, 0, 0)).position
        out &= ~((np.hypot(cen[0] - cc.X, cen[1] - cc.Y) < base.TUBE_RO + 0.1) & (cen[2] < zb - 0.01))
    if CFG["posts"]:
        for a in (0, 90, 180, 270):
            rr, tt = _post_local(cen, a)
            out &= ~((cen[2] < zb - 0.01) & (rr > POST["r"][0] - 0.5) & (rr < POST["r"][1] + 0.5) & (np.abs(tt) < POST["w"] / 2 + 0.5))
    return out, mat == 1


def run_case(ctx, key, fixkey, name, fixed, loads, J):
    r = solve(ctx, fixkey, fixed, loads, joints_=J)
    dm, pm = _masks(r["cen"], ctx["mat"])
    vmd = r["vm"][dm]
    k = np.argmax(np.where(dm, r["vm"], -1))
    pk = r["cen"][:, k]
    quarter = [q for q in range(4) if base._in_quarter(q, pk[0], pk[1])][0]
    band = {lo: float(r["vol"][dm & (r["vm"] >= lo)].sum() / r["vol"][dm].sum()) for lo in (0.5, 1.0, 2.0, 4.0)}
    row = dict(key=key, case=name, n=r["n"], ndof=r["ndof"], how=r["how"], t=round(r["t_solve"]), vm99=float(np.quantile(vmd, 0.995)), vmax=float(vmd.max()),
               peak=[round(float(v), 1) for v in pk], peak_quarter=quarter, dmax=r["dmax"], sag=r["sag"], load_uz=r["load_uz"], band=band, joints=r["joints"], ring=r["ring"],
               feet=r["feet"])
    if pm.any():
        kp = np.argmax(np.where(pm, r["vm"], -1))
        row.update(al99=float(np.quantile(r["vm"][pm], 0.995)), almax=float(r["vm"][pm].max()), al_peak=[round(float(v), 1) for v in r["cen"][:, kp]])
        cx, cy = np.round(r["cen"][0, pm] / 10).astype(int), np.round(r["cen"][1, pm] / 10).astype(int)   # plate map: 10 mm cells, max vm
        cell = {}
        for a, b, v in zip(cx, cy, r["vm"][pm]):
            cell[(a, b)] = max(cell.get((a, b), 0.0), float(v))
        row["al_map"] = [[10 * int(a), 10 * int(b), round(v, 1)] for (a, b), v in sorted(cell.items())]
    # deck PETG map (10 mm cells, max vm), for the trims
    cx, cy = np.round(r["cen"][0, dm] / 10).astype(int), np.round(r["cen"][1, dm] / 10).astype(int)
    cell = {}
    for a, b, v in zip(cx, cy, r["vm"][dm]):
        cell[(a, b)] = max(cell.get((a, b), 0.0), float(v))
    row["pet_map"] = [[10 * int(a), 10 * int(b), round(v, 1)] for (a, b), v in sorted(cell.items())]
    js = sorted(r["joints"], key=lambda j: -abs(j["N"]) if j["N"] == j["N"] else 0)
    print(f"{name}\n  PETG vm99 {row['vm99']:.2f} MPa (max {row['vmax']:.2f} at {row['peak']}, deck{quarter}), "
          + (f"plate vm99 {row['al99']:.1f} MPa (max {row['almax']:.1f} at {row['al_peak']}), " if pm.any() else "")
          + f"dmax {row['dmax']:.2f} mm, deck-top sag {row['sag']:.2f} mm, {r['n']:,} tets / {r['ndof']:,} dof, {r['how']} {r['t_solve']:.0f} s"
          + (f", belly rings {r['ring']}" if r["ring"] else "")
          + (", pod feet (radial, tangential) " + ", ".join(f"{k} ({v[0]:+.0f}, {v[1]:+.0f}) N" for k, v in r["feet"].items()) if r["feet"] else ""), flush=True)
    for j in js[:6]:
        print(f"    {j['name']}: N {j['N']:+.0f} N, V {j['V']:.0f} N ({j['n_el']} el)", flush=True)
    return row


def _mesh_job(cfg, h):
    CFG.update(cfg)
    parts = model()
    m, mat = mesh(parts, h)
    return m.p, m.t, mat, (base.chassis_mass(CFG["spec"]) if CFG["plate"] else 0.0), len([p for p in parts if p is not None])


def main(argv=()):
    argv = list(argv) or sys.argv[1:]
    out = argv[argv.index("--out") + 1] if "--out" in argv else \
        "fea_deck" + ("_posts" if "--posts" in argv else "") + ("_w30a" if base.DECK_PLATE == "w30a" else "")   # W31b: PIP_DECK_PLATE
    if "--report" in argv:                                              # rewrite the md from the saved json
        d = json.loads(((Path(out) if "/" in out else DOCS / out).with_suffix(".json")).read_text())
        for c in d["cases"]:
            c["band"] = {float(k): v for k, v in c["band"].items()}
        CFG["posts"] = bool(d.get("posts"))
        write(d["cases"], d["h"], d["order"], d.get("ns", 2), tuple(d.get("cal") or ()), out, d.get("plate_kg"))
        return d["cases"]
    if "--w25d" in argv:
        CFG.update(plate=False, tubes=False)
    if "--posts" in argv:
        CFG.update(posts=True)
    if "--spec" in argv:                                                # a plate variant for design iterations (JSON of CHASSIS keys)
        CFG["spec"] = json.loads(Path(argv[argv.index("--spec") + 1]).read_text())
        for kk in ("keep", "cut"):
            if kk in CFG["spec"]:
                CFG["spec"][kk] = tuple(tuple(k) for k in CFG["spec"][kk])
    h = float(argv[argv.index("--h") + 1]) if "--h" in argv else 20.0
    order = int(argv[argv.index("--order") + 1]) if "--order" in argv else 2
    only = argv[argv.index("--only") + 1].split(",") if "--only" in argv else list(CASE_KEYS)
    t0 = time.time()
    cal = calib(h, order) if "--nocal" not in argv else ()
    if cal:
        print(f"bending calibration (h {h}, P{order}): 6 mm PETG strip FEA / beam = {cal[0]:.3f}; 3 mm 6061 + 3 mm PETG strip FEA / composite beam = {cal[1]:.3f}", flush=True)
    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor
    from skfem import MeshTet
    with ProcessPoolExecutor(1, mp_context=mp.get_context("spawn")) as ex:   # CAD + gmsh in a child: its memory goes back before the solve
        P, T, mat, plate_kg, ns = ex.submit(_mesh_job, dict(CFG), h).result()
    msh = MeshTet(P, T)
    print(f"model: {ns} volume(s) (plate {plate_kg:.3f} kg), mesh {msh.t.shape[1]:,} tets, {int((mat == 1).sum()):,} in the plate ({time.time() - t0:.0f} s)", flush=True)
    J = joints()
    res = []
    ctx = assemble(msh, mat, order)
    print(f"assembled {ctx['K'].shape[0]:,} dof, {ctx['K'].nnz:,} nnz ({time.time() - t0:.0f} s, peak RSS {_rss():.1f} GB)", flush=True)
    for key, fixkey, name, fixed, loads in cases():
        if key not in only:
            continue
        res.append(run_case(ctx, key, fixkey, name, fixed, loads, J))
        write(res, h, order, ns, cal, out, plate_kg)                     # after every case (a long run keeps what it has)
    return res


SAG_LIM = 2.0                    # mm, the brief's deck-sag limit (W30a)


def _sag_txt(r, cal, plated):
    """Deck-top sag; on the plated deck also × the plated strip's calibration (the mesh reads it cal[1] soft), judged on that."""
    sg = r.get("sag", float("nan"))
    if plated and cal and len(cal) > 1:
        sc = sg * cal[1]
        return f"{sg:.2f} mm ({sc:.2f} calibrated) {'✅' if sc <= SAG_LIM else '❌'}"
    return f"{sg:.2f} mm {'✅' if sg <= SAG_LIM else '❌'}"


def write(res, h, order, ns, cal=(), out="fea_deck", plate_kg=None):
    from collections import defaultdict
    cap = dict(seam=base.CAP["comp"] * 26.5, coupling=base.CAP["ins"][5], caster=base.CAP["comp"] * 50.0, pod=base.CAP["ins"][5])
    hand = {r["group"]: r["load"] for r in base.fastener_loads()}
    plated = any("al99" in r for r in res)
    w30a = base.DECK_PLATE == "w30a"
    L = ["# Joined-deck FEA (W25d; W30a: + the A11 chassis plate and the caster posts; W31b: + the w0 arm, PIP_DECK_PLATE; generated by "
         f"`{'PIP_DECK_PLATE=w30a ' if w30a else ''}python -m rnd.fea_deck`)"
         + (", PODS AS POSTS (`--posts`)" if CFG["posts"] else "") + (", W30a PLATE (no w0 arm)" if w30a else ", plate WITH THE w0 ARM (default)"), "",
         f"**Plate variant (W31b):** `PIP_DECK_PLATE={base.DECK_PLATE}`: "
         + ("W30a's plate (hub + band to the w90 / w270 pods); the default plate with the w0 arm is in [fea_deck.md](fea_deck.md) / "
            "[fea_deck_posts.md](fea_deck_posts.md)." if w30a else
            "the plate with the w0 arm (the default); W30a's plate without it is in [fea_deck_w30a.md](fea_deck_w30a.md) / "
            "[fea_deck_posts_w30a.md](fea_deck_posts_w30a.md)."), "",
         *([f"**This run (`{'PIP_DECK_PLATE=w30a ' if w30a else ''}python -m rnd.fea_deck --posts --only mast,bump0,bump90`): the pods drawn as posts on the belly** (fea_deck.POST): each pod's "
            "bridge on its two bearing plates (drawn solid, E × 0.8), bolted to the deck by 3 Ø14 plugs (its M5s), the plates' feet held in x, y by the "
            "belly (its 2 × M3 per pod and, W31b, the locating ribs between its plates), the wheel's floor force in at the bearing seats (z 66 … 86) and the 3 other pods supported there. Same deck, "
            f"plate, coupling and caster posts as the deck-only run ([fea_deck{'_w30a' if w30a else ''}.md](fea_deck{'_w30a' if w30a else ''}.md)) (pods fixed at their deck bolt patches, W25d's convention).", ""] if CFG["posts"] else []),
         __doc__.split("\n\n", 1)[1].strip(), "",
         f"Mesh: {res[0]['n']:,} tets (P{order}, h {h} mm, {res[0]['ndof']:,} dof), {ns} volume(s)"
         + (f" (the chassis plate {plate_kg:.3f} kg)" if plated else "") + f"; {res[0]['how']} (two-level additive "
         "Schwarz: overlapping x–y boxes + their rigid-body modes; no sparse direct solve of the whole model fits this machine). "
         + (f"Bending checks of the same mesh settings on cantilever strips (4 h wide, 20 h long): 6 mm PETG, FEA / beam theory = **{cal[0]:.2f}** "
            f"(P1 tets read 0.46 even at h 6, hence P2); 3 mm 6061 under 3 mm PETG, tip deflection FEA / composite beam theory = **{cal[1]:.2f}**. " if cal else "")
         + "Stress: 99.5th percentile of the elements' von Mises (deck PETG: plugs, coupling and guides excluded; the plate on its own). "
         "Sag: the largest downward displacement of the deck top inside r 180.", "",
         "| Case | Deck PETG von Mises (99.5th pct) | Max (where) | Margin vs 12 MPa | "
         + ("Plate 6061 (99.5th pct / max) | Margin vs 160 MPa | " if plated else "") + "Deck-top sag | Max displacement | Deck volume ≥ 1 / ≥ 2 MPa |",
         "|---|---|---|---|" + ("---|---|" if plated else "") + "---|---|---|"]
    for r in res:
        sf = ALLOW / r["vm99"]
        al = (f"{r['al99']:.0f} / {r['almax']:.0f} MPa | {ALLOW_AL / r['al99']:.1f}× {'✅' if ALLOW_AL / r['al99'] >= 1 else '❌'} | " if "al99" in r else ("– | – | " if plated else ""))
        L.append(f"| {r['case']} | {r['vm99']:.2f} MPa | {r['vmax']:.1f} MPa (deck{r['peak_quarter']}, {r['peak']}) | {sf:.1f}× {'✅' if sf >= 1 else '❌'} | {al}"
                 f"{_sag_txt(r, cal, plated)} | {r['dmax']:.2f} mm | {100 * r['band'][1.0]:.1f} % / {100 * r['band'][2.0]:.1f} % |")
    rings = [(r["case"].split(":")[0], r["ring"]) for r in res if r.get("ring")]
    if rings:
        L += ["", "**Belly rings** (the guide tubes' feet held in x, y; reaction per caster, N): "
              + "; ".join(f"{c}: " + ", ".join(f"{k}° {v:.0f}" for k, v in rg.items()) for c, rg in rings) + "."]
    feet = [(r["case"].split(":")[0], r["feet"]) for r in res if r.get("feet")]
    if feet:                                                             # W31b: sizes the pod foot → belly joint (base.POD_RIB, pod_belly)
        L += ["", "**Pod feet** (W31b: the belly's reaction on each pod's plate feet, radial (+ outward) / tangential, N; the radial goes to "
              "the locating ribs between the plates, base.POD_RIB): "
              + "; ".join(f"{c}: " + ", ".join(f"{k} ({v[0]:+.0f} / {v[1]:+.0f})" for k, v in ft.items()) for c, ft in feet) + "."]
    L += ["", "**Bolted splices** (worst case per joint over the cases above; N = the external tension the plug carries, + = opening; "
          "V = shear across the joint). Hand calc = base.fastener_loads() (W24b / W25d). W30a: the coupling's 4 bolts thread into the plate "
          "(M5 in 3 mm 6061-T6, ≈ 3.1 kN stripping (ESTIMATE: 3.75 threads, half the full-engagement figure) vs the 1.6 kN insert figure used here).", "",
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
    o = Path(out) if "/" in out else DOCS / out                        # (a path: design iterations outside docs/)
    if "/" not in out:                                                   # the 10 mm stress maps only in the iteration files
        res = [{k: v for k, v in r.items() if not k.endswith("_map")} for r in res]
    o.with_suffix(".md").write_text("\n".join(L) + "\n")
    o.with_suffix(".json").write_text(json.dumps(dict(h=h, order=order, ns=ns, cal=list(cal) if cal else None, plate_kg=plate_kg, posts=CFG["posts"], cases=res), indent=1))


READING = [
    "**Reading (W30a; W25d's deck without the plate: mast 29.2 MPa / 8.6 mm, snag 65–73 MPa, bump 75 MPa / 146–152 mm):**",
    "- **Mast case: the A11 chassis plate closes it.** 3 mm 6061-T6 (0.185 kg, base.chassis_plate) in a 3 mm pocket on the deck's underside: a hub "
    "under the mast coupling (its 4 bolts now tapped M5 in the plate) and a band from the coupling's front bolts to the w90 / w270 pods' inner bolts, "
    "clamped by bolts already there (2 pod, 4 hanger, 4 coupling; no fastener added). Deck PETG 29.2 → 10.5 MPa (1.1× on the 12 MPa allowable, which "
    "carries the ×2 safety of rnd/fea.py), plate 134 MPa (1.2× on 160 = the 241 MPa sheet yield / 1.5; its single-element peak 174 MPa sits at the "
    "w270 inner pod bolt), sag 8.6 → 2.03 mm. **Sag limit:** 2.0 mm is met within the model's calibration (the same mesh reads a plated strip 4 % "
    "soft, so ≈ 1.95 mm in beam terms); the case is the transient 1 m/s² stop on top of the full basket at the load-box face (the basket alone, 41 of the "
    "59 N·m, ≈ 1.4 mm). Plate iterations (mast case): v0 a 0.44 kg spider 9.8 MPa / 80 MPa / 1.14 mm; v2 + a w180 arm 0.23 kg 10.8 / 115 / 1.86; "
    "v6 0.20 kg 10.6 / 129 / 1.96; v7 + a w0 arm 0.27 kg 10.2 / 118 / 1.38 (over the 10 kg base, D33). The load goes front bolts → band → the w90 / "
    "w270 inner pod bolts; the w180 arm added little.",
    "- **Caster snag: closed by W25d's belly rings** (now in the model as posts: the guide block on its tube, the foot held by the ring): the ring takes "
    "499 / 502 N (W25d's hand calc 505 N), the deck < 1 MPa and the guide bolts ≈ 30 N.",
    "- **Threshold bump: W25d's formulation (pods fixed at their deck bolt patches, the 46.6 N·m pod moment all into the deck) still fails** (PETG 47–70 "
    "MPa; the plate 313 MPa at the hub / band corner in bump w90), and it is not a state the robot reaches: it needs the three other pods to hold the "
    "deck DOWN by 67 N (372 N up at one wheel against the upper's 305 N), and it has the pod hang from the deck alone. Inertia relief (the upper's "
    "g + 4.5 m/s² on the coupling, `--only bump0i,bump90i`) changes it < 2 %. **With the pods drawn as posts on the belly** "
    "([fea_deck_posts.md](fea_deck_posts.md): each pod's plates stand on the belly, which holds their feet sideways, as it holds the caster tubes) "
    "the pod's moment becomes a deck–belly couple: bump w90 PETG 10.8 MPa (1.1×), plate 109 MPa (1.5×); **bump w0 PETG 14.7 MPa (0.82×, under the "
    "allowable)**, plate 106 MPa, 5.9 mm: the w0 quarter is not on the plate, and its hot spots are the clamped faces at its inner pod bolts and the "
    "45° / 315° seam lugs (≈ 27–30 MPa, joint bearing, where the 30 MPa bearing figure applies). Options, for the lead: a w0 arm on the plate (v7: "
    "+≈ 0.07 kg, over D33's 10 kg base), or the threshold bench test (the deck at 14.7 MPa is FoS ≈ 1.6 on the 24 MPa across-layer figure before "
    "rnd/fea.py's ×2). Posts model, mast case: PETG 11.6 MPa, plate 128 MPa, 2.8 mm (the posts' own compression on top of the deck's sag).",
    "- **Bolts:** every joint ≥ 2.1× in the deck-only cases (worst: the 45° caster guide's (−24, −12) M4 at bump w0, 1077 N on the 2250 N washer "
    "bearing); coupling M5 ≤ 178 N tension in the mast case (they thread into the plate: 3.1 kN, ESTIMATE); seam M4 ≤ 235 N (5.1×).",
    "- Model limits: solid 6 mm PETG (the printed deck with 25 % infill is softer); the plate bonded to its pocket (a clamped plate slips only past "
    "friction; ESTIMATE); bonded plugs carry compression and in-plane shear that a real joint takes by bearing and friction; the belly is a lateral "
    "support (x, y) at the caster tubes' and (posts run) the pods' feet, not drawn; the skirt not drawn (a further shear web between deck and belly).",
]


if __name__ == "__main__":
    main()
