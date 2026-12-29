"""D37 touch module checks (rnd/parts/touch_tip.py).  python -m rnd.touch_tip [ORCA clone]
Magnet field at the sensor, silicone deflection per newton (FEA), force resolution / range, cross-talk between fingertips; with
a path to an orcahand_hardware clone also the fit against ORCA's own finger parts. Writes docs/rnd/touch_tip.json."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

from .parts import touch_tip as tt

BR = 1.30                       # T, N42 remanence
E_SIL, NU_SIL = 0.25, 0.45      # MPa: Dragon Skin 10 class silicone (ESTIMATE; 100 % modulus ≈ 0.15 MPa), nearly incompressible
NOISE_MT = 0.005                # MLX90393 noise per reading at a mid filter setting (ESTIMATE from the datasheet's µT range)
RANGE_MT = 50.0                 # MLX90393 full scale at low gain (datasheet 5 … 50 mT)
GAP = tt.DEPTH["sense"] - tt.DEPTH["mag"] - tt.MAGNET["t"]      # magnet's lower face to the sensing point


def field(dx, dy, dz):
    """B (mT) at the sensing point with the magnet moved by (dx, dy, dz) mm; dz > 0 away from the board. Two charged discs."""
    r = np.linspace(0, 1, 25)[:-1] + 1 / 48
    th = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    R, T = np.meshgrid(r * tt.MAGNET["d"] / 2, th)
    dA = R * (tt.MAGNET["d"] / 2 / 24) * (2 * np.pi / 48)
    B = np.zeros(3)
    for z, s in ((GAP + dz, -1), (GAP + dz + tt.MAGNET["t"], 1)):
        d = np.stack([-(dx + R * np.cos(T)), -(dy + R * np.sin(T)), -np.full_like(R, z)])
        B += s * (d / np.linalg.norm(d, axis=0) ** 3 * dA).sum(axis=(1, 2))
    return B * BR / (4 * np.pi) * 1000


def stiffness(name="finger"):
    """mm of magnet travel per newton: 1 N on a Ø8 patch of the pad face, normal and sideways."""
    from . import fea
    fea.E, fea.NU = E_SIL, NU_SIL
    t = tt.TIPS[name]
    pl = tt._plane(t, tt.DEPTH["split"])
    n, u, o = (np.array(tuple(v)) for v in (pl.z_dir, pl.x_dir, pl.origin))
    p = tt.body(name) & tt._front(t, tt.DEPTH["split"])        # without the anchors: the carrier's flat face holds it
    m = fea.mesh_part(p, 1.1)
    X = lambda x: np.asarray(x).T - o
    fixed = lambda x: np.abs(X(x) @ n) < 0.05
    face = lambda x: ((X(x) @ n) > 3.0) & (np.hypot(X(x) @ u, x[1]) < 4.0)
    out = {}
    for k, F in (("normal", -n), ("shear", u)):
        r = _solve_disp(m, fixed, face, F)
        c = np.abs(X(m.p) @ n - (tt.DEPTH["split"] - tt.DEPTH["mag"] - 0.5)) < 0.9
        c &= np.hypot(X(m.p) @ u, m.p[1]) < 1.8
        out[k] = float((r[:, c].mean(axis=1)) @ F)
    return out


def _solve_disp(mesh, fixed, sel, F):
    """fea.solve returns stresses only; the same linear solve, returning nodal displacement (3 × n). Quadratic elements: linear ones lock at ν 0.45."""
    from skfem import Basis, ElementTetP1, ElementTetP2, ElementVector, FacetBasis, LinearForm, asm, condense, solve
    from skfem.models.elasticity import lame_parameters, linear_elasticity
    e = ElementVector(ElementTetP2())
    ib = Basis(mesh, e)
    K = asm(linear_elasticity(*lame_parameters(E_SIL, NU_SIL)), ib)
    b = mesh.boundary_facets()
    mid = mesh.p[:, mesh.facets[:, b]].mean(axis=1)
    f1 = b[sel(mid)]
    area = asm(LinearForm(lambda v, w: v * 0 + 1.0 * v), FacetBasis(mesh, ElementTetP1(), facets=f1)).sum()
    t = np.asarray(F, float) / area
    f = asm(LinearForm(lambda v, w: t[0] * v[0] + t[1] * v[1] + t[2] * v[2]), FacetBasis(mesh, e, facets=f1))
    x = solve(*condense(K, f, D=ib.get_dofs(facets=b[fixed(mid)]).all()))
    return np.stack([x[ib.nodal_dofs[i]] for i in range(3)])


def fit(root):
    """Overlap with ORCA's part (mm³) and the thinnest carrier spot behind the board."""
    from build123d import import_step
    out = {}
    for n, f in (("finger", "M-IP-Touch"), ("thumb", "T-DP-Touch")):
        o = import_step(f"{root}/orca_v2/touch/01_Fingers/step_files/{f}.step")
        r = {}
        for k, p in (("carrier", tt.carrier(n)), ("pad", tt.pad(n))):
            c = p & o
            r[k] = float(sum(s.volume for s in c.solids())) if c is not None and hasattr(c, "solids") else 0.0
            r[k + "_gap"] = float(p.distance_to(o))
        out[n] = r
    return out


def main():
    B0, h = field(0, 0, 0), 0.05
    gz = (field(0, 0, h) - field(0, 0, -h))[2] / (2 * h)
    gx = (field(h, 0, 0) - field(-h, 0, 0))[0] / (2 * h)
    out = dict(gap=GAP, B0=float(B0[2]), gz=float(gz), gx=float(gx))
    for n in tt.TIPS:
        k = stiffness(n)
        mt = dict(normal=abs(gz) * k["normal"], shear=abs(gx) * k["shear"])
        out[n] = dict(mm_per_N=k, mT_per_N=mt, res_N={a: NOISE_MT / v for a, v in mt.items()}, bottom_N=1.2 / k["normal"])
    dip = lambda r: 2 * abs(B0[2]) * ((GAP + 0.5) / r) ** 3 / 2          # worst axis falls as 1/r³ from the near field (ESTIMATE)
    out["crosstalk_mT"] = {str(r): dip(r) for r in (13.0, 20.0, 30.0)}
    if len(sys.argv) > 1:
        out["fit"] = fit(sys.argv[1])
    print(json.dumps(out, indent=1, default=float))
    (Path(__file__).resolve().parent.parent / "docs/rnd/touch_tip.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
