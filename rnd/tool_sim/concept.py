"""Pole-tool adapter: survey, robot-side interface spec, concept and quasi-static load calc (W25c, concept depth).

    python -m rnd.tool_sim.concept          # prints the load tables, writes the "concept" part of docs/rnd/pole_adapter.json

Frames and conventions follow rnd/hand_sim: hand frame origin on the wrist-pitch axis, fingers along −z, the jaw closes
along x, wrist pitch = moment about hand y. Gripper = (a′) of docs/rnd/hand_study.md §5 (one fixed finger, one rack
finger on an STS3215, root V-groove). Numbers without a source are ESTIMATE.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs" / "rnd" / "pole_adapter.json"
G = 9.81

# ---------------------------------------------------------------- 1. pole survey (web, 2026-11-29)
SURVEY = [
    dict(tool="Threaded broom handle (wood / steel / fibreglass)", dia="23.8 mm (15/16 in)", section="round",
         ends="ACME or standard thread tip", note="the de-facto standard for brooms, floor squeegees and many mops",
         src=["https://www.rubbermaidcommercial.com/cleaning/brooms/super-lock-broom-handle-1516-threaded-wood",
              "https://www.doitbest.com/product/635316/waddell-54-in-wood-threaded-broom-handle-635316/",
              "https://www.webstaurantstore.com/g/15026/carlisle-60-threaded-metal-broom-squeegee-handle"]),
    dict(tool="Mop handles (O-Cedar, Vileda, commercial)", dia="23.8 mm (0.937 in) wood; 25.4 mm (1 in) steel; 25 mm threaded aluminium",
         section="round", ends="threaded or clip-on head",
         note="spin-mop sticks are telescopic with a twist lock; diameter not published",
         src=["https://www.imperialdade.com/catalog/product-detail/o-cedar-mop-handle-broom-handle-0-937x60-in-wood-metal-threaded-1-each?id=77738",
              "https://www.imperialdade.com/catalog/product-detail/o-cedar-mop-handle-1x60-in-black-yellow-steel-plastic-side-release-swivel-hang-c?id=454988",
              "https://www.staples.ca/products/972153-en-vileda-54-handle-with-threaded-wood",
              "https://www.officenational.com.au/shop/en/CnG/cleanlink-aluminium-mop-handle-150cm-7043880i"]),
    dict(tool="Aluminium broom / squeegee handles", dia="25.4 mm (1 in); 30.2 mm (1 3/16 in, Vikan)", section="round",
         ends="threaded", note="floor squeegees use the same handles",
         src=["https://argo.webstaurantstore.com/g/14554/carlisle-sparta-48-threaded-aluminum-broom-squeegee-handle",
              "https://www.webstaurantstore.com/vikan-294115-57-1-8-white-aluminum-handle/691294115.html",
              "https://www.webstaurantstore.com/ettore-1628-54-wooden-pole-handle-for-aluminum-floor-squeegees/6221628.html"]),
    dict(tool="Heavy-duty push-broom handle", dia="28.7 mm (1.13 in)", section="round", ends="bolted / threaded",
         note="garage and deck brooms", src=["https://www.ontimesupplies.com/gjo60468-replacement-handle-for-heavy-duty-floor-sweep-60-length-113-diameter-oak-wood-1-each.html"]),
    dict(tool="Swiffer-type sweeper poles", dia="≈ 16 mm (3-piece tube; one third-party source)", section="round, tapered top section",
         ends="push-fit segments", note="P&G publishes no diameter; measure on the bench (ESTIMATE grade)",
         src=["https://www.thingiverse.com/thing:6548270", "https://www.muji.eu/products/cleaning-system-lightweight-short-pole-12108"]),
    dict(tool="Telescopic / extension poles (Unger, paint-roller)", dia="22 mm (Teleplus), 25 mm (Ergo Telepole, 4 ft pole), 38 mm (Connect & Clean)",
         section="round, steps at each lock collar", ends="3/4 in ACME (paint-roller) or locking cone",
         note="the adapter must sit on one section, clear of the flip clamps",
         src=["https://www.webstaurantstore.com/unger-ep18r-ergo-telepole-6-2-section-telescopic-pole/905EP18R.html",
              "https://www.acehardware.com/departments/home-and-decor/cleaning-and-disinfectants/extension-poles/1694124",
              "https://hdsupplysolutions.com/p/unger-teleplus-30-ft-extension-pole-w-5-sections-p325050",
              "https://www.doitbest.com/product/633493/unger-connect-clean-professional-6-ft-aluminum-telescopic-pole-with-locking-cone-and-quick-flip-clamps-633493/",
              "https://www.mcmaster.com/pole-handles"]),
    dict(tool="Stick-vacuum wands", dia="35 mm connection (Dyson V7–V11 family, aftermarket wand listing); others not published",
         section="round (Dyson); oval / D-section on several brands (ESTIMATE ≈ 30 × 38)", ends="click-in tool connectors",
         note="the pistol-grip handle is not a pole; the adapter goes on the wand tube",
         src=["https://www.manomano.co.uk/p/vhbw-hose-compatible-with-dyson-v8-fluffy-v8-origin-v8-motorhead-v8-parquet-v8-total-clean-vacuum-cleaner-35-mm-connection-725-cm-silver-96485376",
              "https://www.sharkninja.com/extension-wand/327F152AMZ.html"]),
    dict(tool="Long-handle scrub brush (tub & tile)", dia="not published (steel telescopic, 26–42 in; ESTIMATE Ø20–25 with a soft grip)",
         section="round with moulded grips", ends="fixed head", note="", src=["https://www.webstaurantstore.com/oxo-good-grips-12126100-tub-and-tile-scrubber-with-extendable-handle/29712126100.html"]),
]
# What the survey says: almost every household pole is a round tube Ø16–30 (the 23.8 / 25.4 mm broom standard dominates);
# Ø35–38 appears on vacuum wands and heavy extension poles; the non-round sections are vacuum wands and moulded grips.

SIZE_SET = dict(
    choice="one body, no inserts: a 90° V-saddle with a TPU liner and a hook-and-loop strap",
    range_mm=(16, 40),
    why="a 90° V centres any convex section (round or oval) from Ø16 to Ø40, so one print covers every row of the survey; "
        "the pole centre moves 1.41·Δr along the V (≤ 17 mm over the range), which stays inside the fingers' 28 mm groove band "
        "only for Ø16–32: Ø35–40 sits 6 mm deeper (still on the flats, outside the ridge band)",
    alternatives=["clamshell collar + 3 swappable TPU inserts (Ø16–20 / Ø22–26 / Ø28–36): tighter fit, 4 prints per size set, oval wands need a 4th insert",
                  "worm-drive hose clamp body: strongest, needs a screwdriver (not tool-free) and marks soft poles"],
)

# ---------------------------------------------------------------- 2. robot-side interface spec (concept)
FINGER = dict(width_y=22.0, root_thk=12.0, v_top=-122.0, v_mid=-136.0, v_bot=-150.0, v_depth=4.0, housing_z=-112.0,
              tip_z=-182.0, opening_max=110.0, grip_n=(25, 30), cap_nm=1.0)     # rnd/hand_sim/grippers.py (a′), hand_study §5
SPEC = dict(
    dock_block="two parallel flats the jaw closes on, W = 64.0 ± 0.3 mm apart (fixed-finger flat = datum A), ≥ 40 mm tall along the fingers, "
               "centred on the root V-groove band (hand z −116…−156)",
    ridge="a ridge on each flat matching the finger's root V-groove, 0.5 mm shy of its bottom: today 3.5 mm proud with 16° flanks "
          "over hand z −124…−148, 20 mm long (as simulated). It seats as the jaw closes and holds pull-out by wedging the jaw. Ask of the "
          "gripper if this goes ahead: flanks ≥ 30° from the face and no pad inside the groove (≈ 1.7× the pull-out capacity)",
    ears="two ears either side of the FIXED finger only, a 24.0 mm slot (finger 22 mm + 1 mm a side; 30 mm docks more reliably, "
         "see the sim) with 18 mm of straight wall at the bottom, flaring to ± 30 mm at the top (≈ 34° from the approach axis); "
         "they run from 32 mm outside the fixed flat (the 10 mm stand-off + 8 mm error + the 12 mm finger) to the moving flat and no "
         "further: the moving finger, 64 mm away, arrives ± 9 mm off in y at ± 8° yaw and must not have to enter a slot",
    z_stop="block top 1 mm under the gripper housing (hand z −113): the hand descends until it touches (current / force detection); a push "
           "toward the palm bears on the housing, not on friction",
    clearances="jaw open ≥ W + 10 mm fixed-finger stand-off + 8 mm pose error + 4 mm margin = 86 mm (≤ the 110 mm stroke); "
               "nothing of the adapter within 8 mm of the fingertip chamfer (z < −174) so the tips never bear",
    fiducial="AprilTag 36h11, 24 mm, on the block's top face, tilted 30° toward the wrist camera's side (static side of (a′)); "
             "a printed-paper tag under clear tape (ESTIMATE: ≥ 0.35 m detection at 640 × 480)",
    release="open the jaw ≥ 10 mm, move the hand 6 mm so the fixed finger leaves its flat (still inside the ear slot; the ridge "
            "clears the groove), withdraw along +z",
    park="Ø8 hang hole through the ear pair (wall hook), or lean the tool: the block stays at the same height so the robot finds it again",
    capture="x: touch-then-close (jaw sweeps ± 10 mm); y: the ear flare (± 8 mm plus 182 mm × tilt at the fingertip ≈ ± 21 mm); z: the "
            "housing stop; yaw: NOT passive. A fixed finger yawed > ≈ 3° jams in the slot (two-point contact, μ 0.6) and the 27.5 N jaw "
            "cannot square a stiff wrist, so the orientation must come from the AprilTag (± 3° yaw, ± 2° tilt) and the arm must "
            "go compliant (low-gain impedance) while the jaw closes",
    latch="option, not in the concept sim: a sprung printed catch on the ear that snaps behind the hook lip on the back of the fixed finger, "
          "so pull-out no longer depends on the jaw force or the groove's 16° wedge (the mop's pull couple, 70 N, exceeds both)",
)
W_BLOCK = 64.0


# ---------------------------------------------------------------- 3. tools and loads
TOOLS = dict(
    vacuum=dict(label="stick vacuum (2.5 kg)", theta=60.0, parts=[(0.6, 0.0), (0.25, 0.36), (1.4, 0.78), (0.25, 0.93)], head_m=0.6,
                hands=(0.38, 0.93), drag=25.0, e_twist=0.03, note="hand_sim's model: drag 25 N on the head (ESTIMATE), wand 60°"),
    mop=dict(label="flat / spin mop (0.9 kg)", theta=55.0, parts=[(0.5, 0.0), (0.4, 0.65)], head_m=0.5, hands=(0.70, 1.15),
             drag=35.0, e_twist=0.04, note="scrub 30–40 N (brief, ESTIMATE)"),
    broom=dict(label="broom (0.6 kg)", theta=50.0, parts=[(0.35, 0.0), (0.25, 0.65)], head_m=0.35, hands=(0.70, 1.15),
               drag=15.0, e_twist=0.05, note="15 N (brief, ESTIMATE)"),
    duster=dict(label="extension duster (0.3 kg, 1.6 m)", theta=70.0, parts=[(0.15, 0.0), (0.15, 0.8)], head_m=0.0, hands=(1.2, 1.6),
                drag=3.0, e_twist=0.02, free_head=True, note="head in the air, 3 N brushing (ESTIMATE); s measured from the head"),
)
L_TCP = 0.136          # m, wrist-pitch axis to the V-groove centre of (a′)
MU_PAD = 0.6           # silicone pad on a painted / anodised pole (ESTIMATE, hand_study §2)


def two_hand(t, push=True, mode="couple"):
    """Quasi-static two-hand hold of a pole in its vertical plane. Head on the floor (point contact, no moment) with drag D
    opposing the stroke; hands at s1 < s2 (from the head, along the pole). Unknowns: axial a1, a2 and across c1, c2 per
    hand and the floor normal Nf. 'couple': Nf = the head's weight (no press), the across forces form a couple; 'axial':
    the robot presses down to the Nf that minimises the largest across force (how a person pushes: along the pole).
    Axial is split equally (the two-hand split is statically indeterminate). Returns per-hand forces (N)."""
    th = math.radians(t["theta"])
    u = np.array([-math.cos(th), math.sin(th)])            # up the pole (x, z); the head is at +x of the hands
    n = np.array([math.sin(th), math.cos(th)])             # across, up-away from the robot
    s1, s2 = t["hands"]
    D = t["drag"] * (1 if push else -1)

    def solve(Nf):
        Fext = np.array([-D, Nf])                          # on the head: drag (or the duster's brushing force) + floor normal
        Mext = 0.0                                         # y-moment about the head: r_z F_x − r_x F_z
        for m, s in t["parts"]:
            Fext = Fext + np.array([0, -m * G])
            Mext += (s * u[0]) * (m * G)
        # hands: H = -Fext overall; across sum C and moment: c1 s1 + c2 s2 = -Mext (forces along n at s u give moment ±s·c)
        Hreq = -Fext
        A, C = Hreq @ u, Hreq @ n
        # moment of a force c·n at s·u about the head: (s u) × (c n) = s c (u_z n_x − u_x n_z) = s c · k
        k = u[1] * n[0] - u[0] * n[1]
        c2 = (-Mext / k - C * s1) / (s2 - s1)
        c1 = C - c2
        return A / 2, c1, A / 2, c2

    if t.get("free_head") or mode == "couple":
        Nf = 0.0 if t.get("free_head") else t["head_m"] * G
        a1, c1, a2, c2 = solve(Nf)
    else:
        best = None
        for Nf in np.linspace(t["head_m"] * G, 150, 600):
            r = solve(Nf)
            k = max(abs(r[1]), abs(r[3]))
            if best is None or k < best[0]:
                best = (k, Nf, r)
        _, Nf, (a1, c1, a2, c2) = best
    return dict(Nf=round(float(Nf), 1), lower=dict(axial=round(a1, 1), across=round(c1, 1)), upper=dict(axial=round(a2, 1), across=round(c2, 1)))


def wrist_and_grip(h, posture):
    """Per hand: wrist-pitch moment and what holds each force. side (φ = 0, hand_sim): the closing axis is the in-plane
    across direction n; under (φ = 90°): the fingers point along n, the closing axis is horizontal across the stroke."""
    a, c = h["axial"], h["across"]
    if posture == "side":
        pitch = abs(c) * L_TCP
        closing = abs(c)            # the in-plane across force pushes along the closing axis (one sign is the moving finger)
        finger_axis = 0.0
    else:
        pitch = 0.0                 # in-plane forces lie in the hand's y–z plane: no pitch moment (out-of-plane loads add some)
        closing = 0.0
        finger_axis = c             # + = into the palm (housing), − = pull-out of the fingers' mouth
    return dict(pitch_nm=round(pitch, 2), axial_n=round(abs(a), 1), closing_n=round(closing, 1), finger_axis_n=round(finger_axis, 1),
                tilt_nm=round(abs(a) * L_TCP, 2))


def friction_capacity(grip=27.5, r=0.012, mu=MU_PAD):
    """(a′) friction-only capacities per hand: along the pole 2μN; twist about the pole 2μN·r; pull-out of the mouth 2μN
    (the 4 mm × 16° root V adds a wedge, ignored); pushing the moving finger open: the grip itself."""
    return dict(axial_n=round(2 * mu * grip, 1), twist_nm=round(2 * mu * grip * r, 2), pullout_n=round(2 * mu * grip, 1), open_n=grip)


# ---------------------------------------------------------------- 4. adapter checks (2× task loads)
def strap_clip(T=40.0, mu=0.6, r_mm=12.0):
    """Hook-and-loop strap over a 90° V-saddle: the strap presses the pole into the V with P ≈ 2T, each flank sees P/√2,
    the strap itself bears ≈ P; axial capacity μ(√2 + 1)P, twist capacity that × r. T hand-tight ≈ 30–60 N (ESTIMATE)."""
    P = 2 * T
    Nsum = (math.sqrt(2) + 1) * P
    return dict(T_n=T, axial_n=round(mu * Nsum, 0), twist_nm=round(mu * Nsum * r_mm / 1000, 2))


def ear_check(F=50.0, b=45.0, t=5.0, L=13.0, sigma_allow=25.0):
    """An ear (45 mm tall, 5 mm thick) as a cantilever off the block face, loaded by the fixed finger 13 mm out (its outer edge;
    the whole axial load on one ear).
    PETG across layers ≈ 25 MPa (ESTIMATE; ≈ 45–50 MPa along layers)."""
    sig = 6 * F * L / (b * t * t)
    return dict(F_n=F, sigma_mpa=round(sig, 1), sf=round(sigma_allow / sig, 1))


def ridge_check(F=50.0, length=20.0, h=3.0, tau_allow=15.0):
    """Ridge root in shear under the pull-out load (both ridges share it; take one)."""
    tau = F / (length * h * 2)        # 90° ridge: root width 2h
    return dict(F_n=F, tau_mpa=round(tau, 2), sf=round(tau_allow / tau, 1))


PRINT = dict(envelope_mm=(64 + 32, 70, 58), orientation="on the saddle's back (V opening up), ears vertical; ridges at 45° need no support",
             mass_g=35, petg_g=31, tpu_g=4, time_h=2.0, bed_ok=True)
BOM = [
    dict(item="adapter body, PETG (printed, ≈ 31 g)", qty=1, cost=0.62, need="the dock block, V-saddle and ears", alt0="–"),
    dict(item="TPU 95A liner (printed into the V)", qty=1, cost=0.12, need="grip and no marring on the pole", alt0="bare PETG: μ ≈ 0.3, halves the clip capacity"),
    dict(item="25 mm hook-and-loop strap with buckle, 300 mm", qty=1, cost=0.80, need="tool-free clamp, Ø16–40 and oval",
         alt0="printed TPU ratchet strap ($0.15): untested fatigue; worm clamp: needs a screwdriver"),
    dict(item="AprilTag 36h11 24 mm, printed paper + clear tape", qty=1, cost=0.05, need="wrist-camera pose for docking", alt0="none (needed for a learned dock)"),
]


def run():
    loads = {}
    for k, t in TOOLS.items():
        loads[k] = {}
        for push in (True, False):
            for mode in (("couple",) if t.get("free_head") else ("couple", "axial")):
                r = two_hand(t, push, mode)
                key = f"{'push' if push else 'pull'}_{mode}"
                loads[k][key] = dict(forces=r, side={h: wrist_and_grip(r[h], "side") for h in ("lower", "upper")},
                                     under={h: wrist_and_grip(r[h], "under") for h in ("lower", "upper")})
        loads[k]["twist_nm"] = round(t["drag"] * t["e_twist"], 2)
    worst_axial = max(abs(loads[k][c]["forces"][h]["axial"]) for k in loads for c in loads[k] if c != "twist_nm" for h in ("lower", "upper"))
    out = dict(survey=SURVEY, size_set=SIZE_SET, finger=FINGER, spec=SPEC, w_block=W_BLOCK, tools=TOOLS, l_tcp=L_TCP, loads=loads,
               friction=dict(r12=friction_capacity(r=0.012), r16=friction_capacity(r=0.016), r8=friction_capacity(r=0.008)),
               clip=dict(t30_r8=strap_clip(30, r_mm=8), t40_r12=strap_clip(40, r_mm=12), t40_r17=strap_clip(40, r_mm=17.5)),
               ear=ear_check(2 * worst_axial), ridge=ridge_check(2 * 35.0), print=PRINT, bom=BOM,
               bom_total=round(sum(b["cost"] * b["qty"] for b in BOM), 2), worst_axial_n=worst_axial)
    return out


def main():
    c = run()
    prev = json.loads(OUT.read_text()) if OUT.exists() else {}
    prev["concept"] = c
    OUT.write_text(json.dumps(prev, indent=1, ensure_ascii=False))
    for k, d in c["loads"].items():
        for case, v in d.items():
            if case == "twist_nm":
                continue
            f = v["forces"]
            print(f"{k:7s} {case:12s} Nf {f['Nf']:6.1f}  lower a {f['lower']['axial']:6.1f} c {f['lower']['across']:6.1f}  "
                  f"upper a {f['upper']['axial']:6.1f} c {f['upper']['across']:6.1f}  pitch side {v['side']['lower']['pitch_nm']:.2f}/{v['side']['upper']['pitch_nm']:.2f}")
    print("friction", c["friction"], "\nclip", c["clip"], "\near", c["ear"], "ridge", c["ridge"], "bom", c["bom_total"])


if __name__ == "__main__":
    main()
