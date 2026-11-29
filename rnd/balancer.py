"""Shoulder-pitch gravity balancer: zero-free-length spring via cable (Anglepoise / Herder / French & Widden principle).

Geometry: pulley A sits on the torso a metres *above* the pitch axis O. Anchor B is a pin on the pitch joint's
balancer disc, b metres from O **along the arm** (below O when the arm hangs). A cable runs B → over A → down into the
torso to a caged spring (A9: through a 2:1 tackle into a die spring). The cage is designed so the spring is at its free length when the cable length
A–B would be zero, so the spring force is k·|AB| ("zero free length").
Then the torque about O is k·a·b·sin(pitch) exactly, for any pitch: the same law the workspace study assumed.
K is adjusted by sliding pulley A along a slot (a changes), never by pre-tension (which would break the law).

Loop 47 (Astra review #2b finding 8):
- **Pin-B sign.** In rnd/parts/shoulder.py pin B is cut at local y = −30 on the disc and laid along +Y with Rot(−90, 0, 0),
  which puts it at **+30 mm Z: above the axis, opposite the arm.** With B opposite the arm the torque is −k·a·b·sin(pitch):
  it adds to gravity instead of cancelling it, and the hanging span is a − b = 20 mm instead of a + b. The model (B along
  the arm) is the intended law; the CAD must flip (exact change in the loop-47 report; shoulder.py is not edited here).
- **Exact spring.** The "≈ 12 N/mm, L0 115" green die spring does not exist: the catalogue ISO 10243 green Ø25/Ø12.5 ×
  115 is 18.7 N/mm ± 10 % (Berger Tools V25-115). With it the old geometry (a 50, b 30) gives K = 7.0 N·m, not 4.5, and
  at the 65 mm slot end the deflection is (65 + 30)/2 = 47.5 mm = 41 % of L0, over the 40 % ISO maximum.
  New geometry for the real spring: b = 20 mm, a = 40–60 mm (nominal 48): K = 3.7–5.6 N·m around 4.5.
"""
from __future__ import annotations

import math

import numpy as np
from build123d import Align

from .params import BASELINE, Design

A_RANGE = (0.043, 0.060)                 # m, pulley A height above O (axle slot, shoulder.FORK_SLOT). W33c: bottom 40 → 43 so the Ø28 tyre
                                         # clears pin B (r 24 + 3) at pitch 180° by ≥ 1 mm (TYRE_PIN_MIN); the old "|a − b| ≥ 15" rule
                                         # dated from the U604's Ø13 tyre and let the Ø28 one sit on the pin
B = 0.024                                # m, anchor pin radius (W33c: 20 → 24 for K 6.0 with a in the slot's middle; loop 47: 30 → 20 for the
                                         # real 18.7 N/mm spring; loop 7: 40 → 30). shoulder.PIN_B carries the same value
R_PULLEY = 0.012                         # m, cable-centre radius on pulley A. M8 (Fable review 2026-11-27): 608-2Z in a Ø28 POM U-groove tyre
TYRE_R, PIN_R, TYRE_PIN_MIN = 0.014, 0.003, 0.001   # m: pulley A's tyre (Ø28), pin B (Ø6), the clearance kept at pitch 180° (W33c)
                                         # (was a U604ZZ, r 5.5; A9 before that: an ungrooved Ø12 printed pulley)
# M8: pulley bearings vs the cable load. The moving tackle pulley carries 2 T (180° wrap) and pulley A up to 2 T, with
# T = spring force / 2: 634 N nominal, 748 N at the slot end. Static ratings C0 (kN, SKF catalogue, deep-groove -2Z):
# 604 0.28, 625 0.68, 626 0.95, 608 1.37; U604ZZ grooved listings ≈ 0.3–0.4 (seller data). Requirement s0 = C0/P0 ≥ 1.5
# (SKF guideline 1–2 for slowly oscillating bearings, ESTIMATE). Pin-and-bushing (iglidur G, 80 MPa static) was the other
# option: rating fine, but bushing friction (μ ≈ 0.15 on r 3 / r 5.5) is ≈ ±16 % of T per pulley, a hysteresis band in K.
PULLEY_BRG = {"U604ZZ (wave 2)": (0.28, 4, 13, 4), "625-2Z": (0.68, 5, 16, 5), "626-2Z": (0.95, 6, 19, 6), "608-2Z (M8 choice)": (1.37, 8, 22, 7)}
PULLEY_CHOICE, S0_MIN = "608-2Z (M8 choice)", 1.5
CABLE_BREAK_N = 2000.0                   # 2 mm Dyneema/UHMWPE braid (ESTIMATE; typical 150–250 daN)
SPRING_SAFE_STROKE = 0.105               # m, cage stroke available (kept for the score signature)
R_SHAFT = 0.020                          # m, pitch shaft OD/2 (the Ø40 tube that used to pass through the balancer plane)
CABLE_D = 0.002                          # m, cable diameter (2 mm UHMWPE braid)
# A9 (loop 40, external review finding 10): the loop-7 spring could not exist. Zero free length makes the spring deflect by
# the whole A–B span at k = 3 N/mm: a Ø25 compression spring that does that without overstress is ≈ 210 mm long. Fix: a 2:1
# tackle (the cable runs B → A → a moving pulley on the spring plate → anchored), so the spring sees half the travel at four
# times the rate, and a stock ISO 10243 die spring (rectangular wire, high energy density) fits the cage.
TACKLE = 2
CAGE_L = 0.135
CAGE_ID = 0.026                          # shoulder.py CAGE r_in 13 → Ø26 bore (2026-11-27 inboard cage; was Ø24.8)
# Exact part (loop 47): ISO 10243 green (light load), hole Ø25, rod Ø12.5, L0 115 mm, R = 18.7 N/mm ± 10 %.
# Berger Tools part V25-115 (berger-tools.co.uk, "V - Green Die Spring ISO10243 Light Load"); the same ISO size is sold by
# Accu (TJL25-115), Dayton/Lamina and Raymond. ISO 10243 green: travel 25 % L0 long life, 30 % medium life, 40 % = Fmax.
DIE = dict(name="ISO 10243 green (light load) die spring Ø25 hole / Ø12.5 rod × L0 115 mm, R 18.7 N/mm ± 10 % (Berger Tools V25-115; Accu TJL25-115)",
           L0=0.115, rate=18700.0, rate_tol=0.10, max_frac=0.40, medium_frac=0.30, long_frac=0.25, hole=0.025, price=12.0)
OLD = dict(a=0.050, a_max=0.065, b=0.030)  # loop-40 geometry (for the before/after)
W32A = dict(b=0.020, K=5.4, A_RANGE=(0.040, 0.060), a_drawn=0.048)   # before W33c: pin B r 20, K 5.4 (the report's rows used a = 48)


def a_for(K: float, b: float = B) -> float:
    """Pulley-A height (m) that gives the design K at the nominal spring rate: the real lever arm."""
    return K / (k_cable() * b)


def spring_rate(K: float, a: float | None = None, b: float = B) -> float:
    """Cable-side rate needed for a design K (N/m) at pulley height a (default: A_NOM)."""
    return K / ((A_NOM if a is None else a) * b)


def k_cable() -> float:
    """Cable-side rate that the real die spring gives behind the tackle (N/m)."""
    return DIE["rate"] / TACKLE ** 2


A_NOM = round(a_for(BASELINE.arm.spring_k_nm), 4)   # W33c: the real lever arm for params K (was a fixed 0.048 the K no longer used)


def life_rows(a: float, b: float) -> dict:
    """W33c: the die spring's deflection over the cycle at pulley height a (2:1 tackle, zero free length): arm hanging (a + b)/2
    (the largest, every cycle passes it), horizontal √(a² + b²)/2, arm up |a − b|/2; fractions of L0."""
    L0 = DIE["L0"]
    h, m, u = (a + b) / TACKLE, math.hypot(a, b) / TACKLE, abs(a - b) / TACKLE
    return dict(hang=h, horiz=m, up=u, f_hang=h / L0, f_horiz=m / L0, f_up=u / L0, medium=h <= DIE["medium_frac"] * L0 + 1e-6, iso=h <= DIE["max_frac"] * L0 + 1e-6)


def min_hang_frac(K: float, gap: float = TYRE_PIN_MIN) -> float:
    """W33c: the smallest arm-hanging deflection / L0 any (a, b) can give for this K with this spring and tackle, with the tyre
    clearing the pin at 180° (a ≥ b + tyre r + pin r + gap): a·b = K / k is fixed, so a + b is least at the smallest a − b."""
    ab = K / k_cable()
    dmin = TYRE_R + PIN_R + gap
    b = (-dmin + math.sqrt(dmin * dmin + 4 * ab)) / 2
    return (b + dmin + b) / TACKLE / DIE["L0"]


def torque(theta: float, k: float, a: float, b: float, rp: float = R_PULLEY) -> float:
    """Exact spring torque about O (N·m) with a finite pulley at A. theta = pitch from hanging (rad). B lies along the arm."""
    Bp = np.array([b * math.sin(theta), -b * math.cos(theta)])          # anchor (x forward, z up)
    Ap = np.array([0.0, a])
    d = Ap - Bp
    L = float(np.linalg.norm(d))
    l_t = math.sqrt(max(L * L - rp * rp, 1e-12))
    ang = math.atan2(d[1], d[0]) + math.asin(rp / L) * (1 if Bp[0] >= 0 else -1)
    u = np.array([math.cos(ang), math.sin(ang)])
    F = k * l_t                              # cage zeroed so F = k·(free span length)
    return float(Bp[0] * F * u[1] - Bp[1] * F * u[0]), F, l_t


def cad_pin_b():
    """Pin B in the shoulder-module frame, read from rnd/parts/shoulder.py (2026-11-27: on the inboard crank). The arm hangs
    along −Z in that frame (robot.py: the arm sits at −YAW_DROP below the pitch axis at pitch 0)."""
    from .parts import shoulder
    return tuple(float(v) + 0.0 for v in shoulder.PIN_B)


def cable_sweep(y: float, step: int = 4):
    """Solid swept by the straight B → A cable (Ø CABLE_D + 0.4 mm) in the plane y (mm, module frame: x forward, z up) over
    pitch −200…60° and the whole slot (a 40–60 mm): one thin box per pose, from pin B's surface to A's tangent point.
    Wave 5: the pitch sign is robot.build's (the arm turns by Rot(0, pitch, 0), so pin B is at x = −b·sin(pitch): forward
    for the negative pitches, twin.JR); this sweep had x = +b·sin(pitch), the mirror image. The cable leaves A over its
    top toward the cage (−X), so it always wraps A counter-clockwise in this view: it arrives on A's +X side (tangent
    with A on its left), wherever B is; the old rule switched sides with the sign of B's x."""
    from build123d import Box, Pos, Rot
    w = CABLE_D * 1000 + 0.4
    out = None
    for a in (A_RANGE[0], A_NOM, A_RANGE[1]):
        for t in range(-200, 61, step):
            th = math.radians(t)
            Bp = np.array([-B * math.sin(th), -B * math.cos(th)]) * 1000
            Ap = np.array([0.0, a * 1000])
            d = Ap - Bp
            L = float(np.linalg.norm(d))
            ang = math.atan2(d[1], d[0]) - math.asin(R_PULLEY * 1000 / L)
            u = np.array([math.cos(ang), math.sin(ang)])
            l_t = math.sqrt(L * L - (R_PULLEY * 1000) ** 2)
            s0 = Bp + u * 3.2                                   # from the pin's surface (Ø6 pin)
            s1 = Bp + u * l_t
            mid, ln = (s0 + s1) / 2, float(np.linalg.norm(s1 - s0))
            bx = Pos(mid[0], y, mid[1]) * Rot(0, -math.degrees(ang), 0) * Box(ln, w, w)
            out = bx if out is None else out + bx
    return out


def cad_plane_clear():
    """CAD check (2026-11-27): which solids the straight A–B cable meets. The swept cable (cable_sweep, pitch −200…60°
    covers both 0° and 180°, so it crosses the axis) is intersected with every shoulder-module part except pin B (the
    anchor) and pulley A. Returns (volume mm³ per part that intrudes, cable plane y, crank face → cable plane mm)."""
    from .parts import shoulder
    y = shoulder.Y_BAL
    zone = cable_sweep(y)
    hits = {}
    for n, p, _ in shoulder.module():
        if n == "pulleyA":
            continue
        if n == "pitch_hub_crank":
            from build123d import Cylinder, Pos, Rot
            p = p - Pos(shoulder.PIN_B[0], y + 10, shoulder.PIN_B[2]) * Rot(90, 0, 0) * Cylinder(3.0, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
        bb = p.bounding_box()
        if bb.max.Y < y - 2 or bb.min.Y > y + 2:
            continue
        v = (p & zone).volume
        if v > 1e-3:
            hits[n] = v
    near = min(abs(y - shoulder.Y_TUBE_IN + shoulder.CRANK_T), 99.0)
    return hits, y, near


def shaft_clear(a: float, b: float, r: float = R_SHAFT + 0.001):
    """The A–B cable runs in the balancer plane, which the Ø40 pitch shaft passes through. Pitch range (deg from hanging)
    where the straight cable would cut the shaft: distance from O to line AB = a·b·sin θ / |AB| < r."""
    bad = [t for t in range(0, 181) if a * b * math.sin(math.radians(t)) / math.hypot(b * math.sin(math.radians(t)), a + b * math.cos(math.radians(t))) < r]
    return (min(bad), max(bad)) if bad else None


def study(d: Design = BASELINE, a: float | None = None, b: float = B):
    K = d.arm.spring_k_nm
    k = k_cable()
    th = np.radians(np.linspace(-200, 60, 261))
    a = a if a is not None else A_NOM
    K_here = k * a * b
    ideal = K_here * np.sin(th)
    vals = [torque(t, k, a, b) for t in th]
    real = np.array([v[0] for v in vals])
    F = np.array([v[1] for v in vals])
    span = np.array([v[2] for v in vals])
    err = np.max(np.abs(real - ideal))
    adj = (k * A_RANGE[0] * b, k * A_RANGE[1] * b)
    defl = float(span.max()) / TACKLE
    defl_max = (A_RANGE[1] + b) / TACKLE                         # at the top of the slot, arm hanging
    fits = defl_max <= DIE["max_frac"] * DIE["L0"] and DIE["L0"] + 0.012 <= CAGE_L
    a_for_K = K / (k * b)
    return dict(K=K, K_here=K_here, k=k, a_for_K=a_for_K, err=err, Fmax=float(F.max()), stroke=float(span.max() - span.min()),
                span_max=float(span.max()), adj=adj,
                cable_sf=CABLE_BREAK_N / F.max(), ks=DIE["rate"], defl=defl, defl_max=defl_max, Fs=TACKLE * float(F.max()),
                Fs_max=DIE["rate"] * defl_max, F_iso=DIE["rate"] * DIE["max_frac"] * DIE["L0"],
                energy=0.5 * DIE["rate"] * defl ** 2, fits=fits, clear=shaft_clear(a, b), cage_ok=CAGE_ID >= DIE["hole"] + 0.0005,
                clear_ab=A_RANGE[0] - TYRE_R - (b + PIN_R) >= TYRE_PIN_MIN - 1e-9, tyre_pin=A_RANGE[0] - TYRE_R - (b + PIN_R),
                life=life_rows(a_for_K, b), life_end=life_rows(A_RANGE[1], b), a_rate=(K / (k * 1.1 * b), K / (k * 0.9 * b)))


def old_check():
    """The loop-40 numbers Astra checked, and what the real spring does to them."""
    o = OLD
    frac = (o["a_max"] + o["b"]) / TACKLE / DIE["L0"]
    return dict(frac=frac, K_real=k_cable() * o["a"] * o["b"], frac_nom=(o["a"] + o["b"]) / TACKLE / DIE["L0"])


def report(d: Design = BASELINE) -> str:
    s = study(d)
    o = old_check()
    pb = cad_pin_b()
    sign_ok = pb[2] < 0
    f = lambda x: f"{x:.0%}"
    rng = s["clear"]
    plane = cad_plane_clear()
    return "\n".join([
        "# Shoulder balancer (auto-generated by `python -m rnd.balancer`)", "",
        f"Zero-free-length cable-spring balancer. Pulley A sits {A_RANGE[0] * 1000:.0f}–{A_RANGE[1] * 1000:.0f} mm above the pitch axis in a slot; pin B sits on the "
        f"balancer disc {B * 1000:.0f} mm from the axis, **along the arm**. A cable runs B → A → (2:1 tackle) → a caged die spring in the torso, giving "
        "τ = k·a·b·sin(pitch) at every angle. Precedent: the Anglepoise lamp, Herder's spring balancers, French & Widden cable balancers.", "",
        "## Loop 47 (Astra #2b finding 8)", "",
        f"- **Pin-B sign: {'OK' if sign_ok else 'WRONG in the CAD'}.** shoulder.py puts pin B at ({pb[0]:.0f}, {pb[1]:.0f}, **{pb[2]:+.0f}**) mm in the module frame; "
        "the arm hangs along −Z. B must lie along the arm (−Z when hanging). Opposite the arm the torque is −k·a·b·sin(pitch): it doubles the gravity load "
        f"instead of cancelling it, and the hanging span is a − b = {(OLD['a'] - OLD['b']) * 1000:.0f} mm, not a + b = {(OLD['a'] + OLD['b']) * 1000:.0f} mm (Astra's 20 vs 80 mm).",
        f"- **The 41 %:** at the old 65 mm slot end the spring deflection is ({OLD['a_max'] * 1000:.0f} + {OLD['b'] * 1000:.0f})/2 = {(OLD['a_max'] + OLD['b']) / 2 * 1000:.1f} mm = "
        f"**{o['frac']:.1%} of L0** (ISO green maximum 40 %; {o['frac_nom']:.0%} at the nominal 50 mm, already over the 30 % medium-life line). Worse, the 12 N/mm "
        f"spring the model assumed is not a catalogue part: the real green Ø25 × 115 is 18.7 N/mm, which makes the old geometry K = {o['K_real']:.1f} N·m instead of {d.arm.spring_k_nm} N·m.",
        f"- **Fix (this file):** keep the spring and the 2:1 tackle, change the geometry for the real rate: b = {B * 1000:.0f} mm, slot a = {A_RANGE[0] * 1000:.0f}–{A_RANGE[1] * 1000:.0f} mm. "
        f"K = {d.arm.spring_k_nm} N·m needs a = {s['a_for_K'] * 1000:.1f} mm.",
        f"- **Cable vs shaft:** a straight A–B cable passes within the Ø{2 * R_SHAFT * 1000:.0f} shaft for pitch "
        + (f"0–{rng[1]}° from hanging (both directions) whenever the balancer plane holds the shaft (loop 47 finding)." if rng else "never."),
        (f"- **Fix (2026-11-27, CAD-checked): the balancer plane moved inboard of the shaft's inboard end** (y {plane[1]:.1f} mm in the module frame): "
         f"an aluminium crank on the tube's inboard end face carries pin B, {plane[2]:.1f} mm past the crank face; pulley A sits in a double-shear fork on the "
         "inner wall, the spring cage runs back in the same plane. Solids the cable sweep zone meets (pin B and pulley A excluded): "
         + (", ".join(f"{k} {v:.0f} mm³" for k, v in plane[0].items()) + " ❌" if plane[0] else "**none ✅**")
         + ". Outboard of the tube end the hub → ferrule load path and the harness would both have to cross the plane on the axis, "
           "which the cable sweeps at pitch 0° and 180°; so the harness now crosses pitch through a clock spring outboard of the outer wall "
           "(shoulder.PITCH_SPR) and enters the hub bore through a side window."), "",
        "## W33c: pin B r 20 → 24 mm (K 5.4 → 6.0 N·m, $0)", "",
        f"- W32a's K 5.4 left the pitch margin thin (8-seed band 1.46–1.51). Pin B moves out to r {B * 1000:.0f} on an ear of the crank (shoulder.CRANK_EAR); "
        f"K {d.arm.spring_k_nm:.1f} N·m then needs a = **{s['a_for_K'] * 1000:.1f} mm** at the nominal rate (was 57.8 at K 5.4, b 20), the middle of the slot, and "
        f"the ± 10 % rate tolerance is reached at a = {s['a_rate'][0] * 1000:.1f}–{s['a_rate'][1] * 1000:.1f} mm (slot {A_RANGE[0] * 1000:.0f}–{A_RANGE[1] * 1000:.0f}; "
        "K 5.4 at b 20 needed 52.5–64.2, past the slot end for a soft spring).",
        f"- **The deflection rows now use the real lever arm** (A_NOM = the a for params K); until W33c they used a fixed a = 48, the loop-47 nominal, so the "
        f"nominal row read {(W32A['a_drawn'] + W32A['b']) / TACKLE * 1000:.1f} mm = {(W32A['a_drawn'] + W32A['b']) / TACKLE / DIE['L0']:.1%} of L0 while the "
        f"K 5.4 spring really ran to {life_rows(a_for(W32A['K'], W32A['b']), W32A['b'])['hang'] * 1000:.1f} mm = "
        f"{life_rows(a_for(W32A['K'], W32A['b']), W32A['b'])['f_hang']:.1%} with the arm hanging.",
        f"- **Life:** arm hanging {s['defl'] * 1000:.1f} mm = **{s['defl'] / DIE['L0']:.1%}** of L0 (the cable path round pulley A; the zero-free-length "
        f"(a + b)/2 is {s['life']['hang'] * 1000:.1f} mm = {s['life']['f_hang']:.1%}, the basis of the rows below), horizontal {s['life']['f_horiz']:.1%}, arm up "
        f"{s['life']['f_up']:.1%}; at the slot end {s['life_end']['f_hang']:.1%} (ISO 40 % max ✅). The 30 % medium-life line is "
        f"{'met ✅' if s['life']['medium'] else '**not met ⚠️**'}: no (a, b) can meet it with this spring at this K. a·b = K/k is fixed, so a + b is least when a − b "
        f"is, and the tyre must clear the pin (a ≥ b + 18 mm) → at best {min_hang_frac(d.arm.spring_k_nm):.1%} (K 5.4: {min_hang_frac(W32A['K']):.1%}); a 3:1 tackle "
        "does not help (the deflection is ≈ 2·√(K/R) whatever the ratio). K 5.4 was already over it (above). Options: accept the medium-to-short life and cycle "
        f"coupon C-bal at the arm-hanging {s['life']['hang'] * 1000:.0f} mm (≥ 3 × 10⁵ cycles before the bulk buy; ISO green is commonly rated ≈ 3 × 10⁵ at 30–40 %, ESTIMATE), "
        "or the L0 127 green spring (cage +4 mm; ≈ 31 % at best): an owner / lead call, it costs no margin now.",
        f"- **Pin vs pulley A at pitch 180°:** the old rule |a − b| ≥ 15 mm dates from the Ø13 U604; with the Ø28 tyre a pin at r 24 would sit "
        f"{-(0.040 - TYRE_R - B - PIN_R) * 1000:.0f} mm into the tyre at the old slot bottom (a 40). The axle slot is now a = {A_RANGE[0] * 1000:.0f}–{A_RANGE[1] * 1000:.0f} mm "
        f"(closed below, shoulder.FORK_SLOT): {s['tyre_pin'] * 1000:.1f} mm at its lowest. The ear vs the pitch-encoder post at the −200° stop and the cheeks: shoulder.py (CRANK_EAR note).",
        "- R2 shoulder pitch (rnd/spring.py, scored seed 4): K 5.4 1.502 → K 6.0 1.537; 8-seed band (seeds 0–7) 1.503–1.544, mean 1.529 (K 5.4: 1.461–1.510).", "",
        "| Quantity | Value |", "|---|---|",
        f"| Spring (exact part) | {DIE['name']} |",
        f"| Cable-side rate behind the 2:1 tackle, k = R/4 | **{s['k'] / 1000:.2f} N/mm** |",
        f"| K at the nominal a = {A_NOM * 1000:.1f} mm (the a for the design K) | {s['K_here']:.2f} N·m (design {s['K']:.1f}) |",
        f"| K adjustment by sliding A ({A_RANGE[0] * 1000:.0f}–{A_RANGE[1] * 1000:.0f} mm) | {s['adj'][0]:.1f}–{s['adj'][1]:.1f} N·m; rate ± 10 % still reaches {s['K']:.1f} N·m: "
        f"a = {s['K'] / (s['k'] * 1.1 * B) * 1000:.0f}–{s['K'] / (s['k'] * 0.9 * B) * 1000:.0f} mm |",
        f"| Spring deflection, nominal a (arm hanging / horizontal / up) | {s['defl'] * 1000:.1f} / {s['life']['horiz'] * 1000:.1f} / {s['life']['up'] * 1000:.1f} mm = {s['defl'] / DIE['L0']:.1%} / {s['life']['f_horiz']:.1%} / {s['life']['f_up']:.1%} of L0 (medium life ≤ {f(DIE['medium_frac'])}) {'✅' if s['defl'] <= DIE['medium_frac'] * DIE['L0'] + 1e-4 else '⚠️'} |",
        f"| Spring deflection at the slot end a = {A_RANGE[1] * 1000:.0f} mm | {s['defl_max'] * 1000:.1f} mm = **{s['defl_max'] / DIE['L0']:.1%}** of L0 (ISO max {f(DIE['max_frac'])}) {'✅' if s['fits'] else '❌'} |",
        f"| Spring force, nominal / slot end / ISO Fmax | {s['Fs']:.0f} / {s['Fs_max']:.0f} / {s['F_iso']:.0f} N |",
        f"| Stored energy (nominal, hanging) | {s['energy']:.1f} J |",
        f"| Cage: L0 + 12 ≤ {CAGE_L * 1000:.0f} mm; bore Ø{CAGE_ID * 1000:.1f} vs Ø25 spring hole | {'✅' if DIE['L0'] + 0.012 <= CAGE_L else '❌'}; {'✅' if s['cage_ok'] else '❌ bore too small: open the cage to Ø25.5–26'} |",
        f"| Pin B (r {B * 1000:.0f} + {PIN_R * 1000:.0f}) clears pulley A's Ø{2 * TYRE_R * 1000:.0f} tyre at pitch 180° (≥ {TYRE_PIN_MIN * 1000:.0f} mm over the slot) | {'✅' if s['clear_ab'] else '❌'} ({s['tyre_pin'] * 1000:.1f} mm at the bottom of the slot) |",
        f"| Law error from the Ø{2 * R_PULLEY * 1000:.0f} mm pulley (max over −200…60°) | {s['err']:.2f} N·m ({s['err'] / s['K_here']:.0%} of K) |",
        f"| Cable safety (2 mm UHMWPE, ESTIMATE {CABLE_BREAK_N:.0f} N) | {s['cable_sf']:.0f}× |", "",
        "Life: ISO 10243 green allows 25 % of L0 for long life, 30 % for medium life and 40 % at Fmax. The spring works between |a − b|/2 (arm up) and (a + b)/2 "
        "(arm hanging); most cycles are pitch 0 ↔ 90°, i.e. (a + b)/2 ↔ √(a² + b²)/2. Coupon C-bal: 10⁵ cycles at the slot end before the bulk buy.",
        "Cable: B → pulley A (608-2Z in a Ø28 POM U-groove tyre, Ø8 axle in the fork) → moving tackle pulley (608-2Z in a 1 mm POM tyre, Ø24, in the Ø26 cage) "
        "→ anchor screw on the cage. D/d at the cable ≈ 12 (was 5.5 on the U604).", "",
        "**M8 (Fable review 2026-11-27): pulley bearings.** The tackle pulley carries 2 T (180° wrap), pulley A up to 2 T; T = half the spring force. "
        f"Worst load P0 = {pulley_load():.0f} N (slot end). Static ratings: SKF catalogue C0 (deep-groove -2Z); s0 = C0 / P0, need ≥ {S0_MIN} (SKF guideline 1–2 for slowly oscillating bearings, ESTIMATE).", "",
        "| Bearing (d × D × B mm) | C0 (kN) | s0 at the slot end | |", "|---|---|---|---|"]
        + [f"| {n} ({d} × {D} × {B}) | {c0:.2f} | {c0 * 1000 / pulley_load():.2f} | {'✅' if c0 * 1000 / pulley_load() >= S0_MIN else '❌'} |" for n, (c0, d, D, B) in PULLEY_BRG.items()]
        + ["", "Pin-and-bushing pulleys (iglidur G on a Ø6 pin, 80 MPa static) would carry it too, but the bushing friction (μ ≈ 0.15 on r 3 vs the r 5.5 sheave) "
           "is ≈ ±16 % of the cable tension per pulley, a hysteresis band in the balancer law; the 608s keep it near zero.",
        "**Detach hazard (A9):** with the arm off, the spring torque K·sin(pitch) is unopposed. Detach and attach only with the arm hanging (pitch 0, "
        "where the torque is zero), with the **park pin** in: a Ø6 pin through the bracket wall into a hole in the balancer disc at pitch 0. The pitch motor holds the "
        "shaft as well while powered.",
        "**Failure mode:** with the cable cut, the arm is simply unbalanced; the pitch motor still holds it (see the workspace margins without the spring in spring.md)."])


def score(d: Design = BASELINE):
    s = study(d)
    return s["err"] / s["K_here"], s["fits"]


def ok(d: Design = BASELINE) -> bool:
    """All balancer checks: deflection ≤ ISO max at the slot end, cage bore, B clears A, pin B along the arm, cable plane clear."""
    s = study(d)
    s0 = PULLEY_BRG[PULLEY_CHOICE][0] * 1000 / pulley_load(d)
    return bool(s["fits"] and s["cage_ok"] and s["clear_ab"] and cad_pin_b()[2] < 0 and not cad_plane_clear()[0] and s0 >= S0_MIN)


def pulley_load(d: Design = BASELINE) -> float:
    """M8: worst bearing load on a balancer pulley (N): the tackle pulley's 2 T = the spring force at the slot end."""
    return study(d)["Fs_max"]


if __name__ == "__main__":
    from pathlib import Path
    md = report()
    (Path(__file__).resolve().parent.parent / "docs" / "rnd" / "balancer.md").write_text(md + "\n\n![shoulder pitch module](img/shoulder_pitch_v0.png)\n")
    print(md)
    raise SystemExit(0 if ok() else 1)
