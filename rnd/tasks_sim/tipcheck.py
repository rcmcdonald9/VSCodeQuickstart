"""Tip re-check of the supervisor's task load-box modes (W25a; sw/safety.py LOAD_MODES): python -m rnd.tasks_sim.tipcheck

docs/rnd/tip.md's method, run read-only through rnd/tip.py (its Body mass model, its far-face IK poses, its reserve, e-stop
and snag functions), on the A10 v2 robot (ballast fitted, D18b casters locked, 1.0 mm take-up):
- **ZMP reserve** (quasi-static, braking and disturbance headings swept over 360°) with both hands on the far face of the
  mode's box (tip.poses at x = box x max, z from 0.20 m to the box top, every IK solution: the tip-critical one counts),
  the load COM pointed toward a wheel (0°) and between wheels (45°), braking at the load-mode cap
  base_accel_limit() = A_LOAD 0.3 m/s². **A10 hard gate: reserve ≥ 30 mm in every case.**
- floor-supported tool, the two physically consistent states: head on the floor (the declared hand share, 1.75 kg, plus
  the floor head's drag F_DRAG on the hands at hand height, ESTIMATE, added to the braking / starting shift on the same
  heading: starting a pull stroke toward the robot puts both toward the load) and head lifted (no drag: the whole tool,
  2.6 kg, and 15 % over it, at the hands). Also reported: all of it at once (3.0 kg + drag + braking), a bound only.
- **e-stop:** the deceleration at which the reserve falls to 30 mm (tip.estop_rows' method), against the ramp the
  supervisor would use in that mode (min(A_LOAD, BASE_STOP_DECEL(payload)) = 0.3 m/s²).
- **snag at the locked cap** (tip.md *Snag at the locked cap*, polygon pivot): energy ≤ 25 % of the tip energy and ≤ 440 N
  per foot at the payload's SW-T8 cap; for the basket also with the load hung 0.12 m under the handles with its own
  inertia (rnd/tip.py's basket convention).
- **SW-T6 transition:** time from the mode's worst pose to PERSON_WS (arms at the 1.5 rad/s slew, lift 0.20 m/s, base
  braked from the cap at A_LOAD) and the detection radius it needs, against PN_PREP_RADIUS (3.5 m).
- **W28b, the base-stopped set-down mode** ("basket_setdown", x ≤ 0.50 m, z ≤ 0.85 m, ≤ 10 kg; sw/safety.py 6c.): the
  supervisor refuses it while the base moves and holds the base at 0 m/s while it is in force, so its cases are the
  base-stopped ones (load toward a wheel and between wheels, the hands on the x = 0.50 face, every IK pose): no braking,
  e-stop or snag case exists in this mode. The braking reserve is still printed (why the base must stay stopped).
People-near rules are not changed: with a person approaching or near, the PERSON_WS box (x ≤ 0.35, z ≤ 0.60) and the
SW-T1 base caps still apply in every mode, so the 8 push cases of A10 are the ones tip.md already passes.
Writes docs/rnd/task_sim_tip.json (read by rnd/tasks_sim/report.py).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from .. import tip as T

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs" / "rnd" / "task_sim_tip.json"
F_DRAG = 15.0          # N: horizontal drag of a stick-vacuum floor head on carpet with the brush running, at the hands (ESTIMATE)
H_HAND = 0.80          # m: the drag acts at the hand height (the handle ≈ 0.77 m; box top 0.80)


def reserve_row(d, body, qs, cas, load, az, a, extra_push=0.0, h_push=H_HAND):
    """tip.case() with an extra horizontal force at hand height (drag) along the same heading as the braking."""
    M, c, p, q = T.worst_pose(body, qs, load, a / T.G + T.tilt(d, cas))
    u = np.array([math.cos(math.radians(az)), math.sin(math.radians(az))])
    cxy = np.linalg.norm(c[:2]) * u
    D = c[2] * a / T.G + extra_push * h_push / (M * T.G)
    r, at = T.reserve(d, cas, cxy, c[2], D)
    return dict(load=load, az=az, a=a, push=extra_push, M=float(M), h=float(c[2]), com=float(np.linalg.norm(c[:2])), hand_x=float(p[0]),
                reserve=float(r), at=float(at), ok=bool(r >= T.NEED - 1e-9))


def t_to_person_box(P, qs, v0, a):
    """SW-T6 transition from the poses qs to PERSON_WS (tip.transition's model) and the radius it needs."""
    from sw import safety as S
    ta = 0.0
    for qa in qs:
        ta = max(ta, min(max(float(np.max(np.abs(qb[1:] - qa[1:]))) / T.W_SLEW, abs(float(qb[0] - qa[0])) / T.V_LIFT) for qb in P["box_person"]))
    tb = max(v0 - S.PERSON_V, 0.0) / a
    t = max(ta, tb)
    return dict(t_arms=ta, t_brake=tb, t=t, R=T.R_REACH + T.V_WALK * (T.T_PERCEPT + t), R_set=S.PN_PREP_RADIUS)


def check_mode(name, box, loads, d, body, cas, P0, drag=None, basket=False, stopped=False):
    """loads: payloads (kg); drag: {kg: N} horizontal force at hand height for that payload's state (floor tool).
    stopped: a base-stopped mode (6c.): only the base-stopped reserve cases gate it (no braking, e-stop or snag case)."""
    from sw import safety as S
    from ..safety_board_sim import F_ROD, SNAG_FRAC
    P = T.poses(d, box)
    P["box_person"] = P0["box_person"]
    qs = P["box"]
    rows, info = [], []
    for load in loads:
        for az in T.AZS:
            for brake in ((False,) if stopped else (False, True)):
                rows.append(reserve_row(d, body, qs, cas, load, az, S.A_LOAD if brake else 0.0, (drag or {}).get(load, 0.0)))
            if stopped:                                               # printed only: why the base may not move in this mode
                info.append(dict(reserve_row(d, body, qs, cas, load, az, S.A_LOAD), what=f"(not allowed: base moving) {load:g} kg at {az:.0f}°, braking 0.3 m/s²"))
    est = []
    for load in loads:
        a30 = T.tip_decel(d, body, qs, load, cas, T.NEED)
        ramp = 0.0 if stopped else min(S.A_LOAD, S.Supervisor.base_stop_decel_for(load))
        est.append(dict(load=load, a0=T.tip_decel(d, body, qs, load, cas), a30=a30, ramp=ramp, ok=bool(a30 >= ramp - 1e-9)))
    snag = []
    for load in ([] if stopped else loads):
        v = S.Supervisor.caster_locked_v_for(load)
        sts = [T.snag_state(body, d, q, load, name=f"{load:g} kg at the hands") for q in qs]
        st = min(sts, key=lambda s_: T.snag_poly(s_)["v_allow"])
        r = T.snag_eval(st, v)
        snag.append(dict(load=load, conv="at the hands", v=v, frac=r["frac"], F=r["F"], v_allow=r["v_allow"], ok=r["ok"]))
        if basket:
            Bx = T.BASKET_BOX
            Ib = load / 12 * np.diag([Bx[1] ** 2 + Bx[2] ** 2, Bx[0] ** 2 + Bx[2] ** 2, Bx[0] ** 2 + Bx[1] ** 2])
            best = None
            for q in qs:
                st0 = T.snag_state(body, d, q, 0.0)
                st = T.snag_state(body, d, q, load, at=st0["hand"] - np.array([0, 0, T.BASKET_DROP]), I_load=Ib, name="basket hung")
                p = T.snag_poly(st)
                if best is None or p["v_allow"] < best[1]["v_allow"]:
                    best = (st, p)
            r = T.snag_eval(best[0], v)
            snag.append(dict(load=load, conv="basket hung 0.12 m under the handles", v=v, frac=r["frac"], F=r["F"], v_allow=r["v_allow"], ok=r["ok"]))
    if drag:                                                          # a bound only: every term at once
        kg = max(loads)
        info.append(dict(reserve_row(d, body, qs, cas, kg, 45.0, S.A_LOAD, max(drag.values())), what=f"bound: {kg:g} kg + {max(drag.values()):.0f} N drag + braking"))
    if basket and not stopped:                                        # SW-T1 question for the owner (rule unchanged): base stopped, a 30 N push
        for kg in loads[:1]:
            for qs_, what in ((qs, "basket mode box"), (P0["box"], "LOAD_WS (today)")):
                M, c, p, q = T.worst_pose(body, qs_, kg, T.tilt(d, cas))
                r, at = T.reserve(d, cas, c[:2], c[2], T.F_PUSH * T.H_PUSH / (M * T.G))
                info.append(dict(load=kg, reserve=float(r), at=float(at), ok=bool(r >= T.NEED), what=f"{kg:g} kg in the {what}, base stopped, 30 N push at 1.0 m (a person within reach)"))
    if basket and not stopped and "basket_setdown" not in S.LOAD_MODES:   # W25a's candidate rows (now its own mode, below)
        P5 = T.poses(d, (box[0], (0.50, box[1][1], box[1][2])))["box"]
        for kg in loads:
            for a_, what in ((0.0, "base stopped"), (S.A_LOAD, "braking 0.3 m/s²")):
                r = reserve_row(d, body, P5, cas, kg, 0.0, a_)
                info.append(dict(r, what=f"candidate set-down box x ≤ 0.50: {kg:g} kg toward a wheel, {what}"))
    tr = t_to_person_box(P, qs, S.Supervisor.caster_locked_v_for(max(loads)), S.A_LOAD)
    tr["ok"] = bool(basket or tr["R"] <= tr["R_set"] + 1e-9)          # the basket stops and is set down instead (SW-T1 / SW-T7)
    n_ok = sum(r["ok"] for r in rows)
    return dict(name=name, box=[list(box[0]), list(box[1])], loads=list(loads), drag=drag or {}, info=info, n_poses=len(qs), rows=rows, worst=min(r["reserve"] for r in rows),
                n_ok=n_ok, n=len(rows), estop=est, snag=snag, transition=tr, frac_lim=SNAG_FRAC, f_lim=0.5 * F_ROD,
                ok=bool(n_ok == len(rows) and all(e["ok"] for e in est) and all(s_["ok"] for s_ in snag) and tr["ok"]))


def run():
    from sw import safety as S
    d = T.design_after()
    body = T.Body(d)
    cas = T.casters(d, "D18b")
    P0 = T.poses(d, S.LOAD_WS)
    out = dict(method=__doc__.split("\n\n", 1)[1].strip(), need_mm=T.NEED * 1000, f_drag=F_DRAG, modes=[])
    out["modes"].append(check_mode("carry (LOAD_WS, today: reference)", S.LOAD_WS, (2.5, 9.07), d, body, cas, P0))
    m = S.LOAD_MODES
    out["modes"].append(check_mode("floor_tool (stick vacuum)", m["floor_tool"]["box"], (1.75, 2.5, 2.6, 3.0), d, body, cas, P0, drag={1.75: F_DRAG}))
    out["modes"].append(check_mode("basket (bed set-down)", m["basket"]["box"], (9.07, 10.0), d, body, cas, P0, basket=True))
    if "basket_setdown" in m:
        out["modes"].append(check_mode("basket_setdown (base stopped, W28b)", m["basket_setdown"]["box"], (9.07, 10.0), d, body, cas, P0,
                                       basket=True, stopped=True))
    OUT.write_text(json.dumps(out, indent=1, default=float))
    return out


def lines(out):
    L = []
    for md in out["modes"]:
        tr = md["transition"]
        L.append(f"{md['name']}: box x ≤ {md['box'][1][0]:.2f} z ≤ {md['box'][1][2]:.2f}; {md['n_poses']} far-face poses; ZMP reserve worst {md['worst'] * 1000:.0f} mm "
                 f"({md['n_ok']}/{md['n']} ≥ {out['need_mm']:.0f} mm); e-stop a30 " + ", ".join(f"{e['load']:g} kg {e['a30']:.2f} m/s² (ramp {e['ramp']:.2f})" for e in md["estop"])
                 + "; snag " + ", ".join(f"{s['load']:g} kg {s['conv'][:12]} {s['frac'] * 100:.0f} % / {s['F']:.0f} N at {s['v']:.2f} m/s (allowed {s['v_allow']:.2f})" for s in md["snag"])
                 + f"; SW-T6 transition {tr['t']:.2f} s → R {tr['R']:.1f} m (set {tr['R_set']}); {'PASS' if md['ok'] else 'FAIL'}")
        for r in md["info"]:
            L.append(f"    info: {r['what']}: reserve {r['reserve'] * 1000:.0f} mm")
        for r in md["rows"]:
            L.append(f"    {r['load']:5.2f} kg az {r['az']:4.0f} a {r['a']:.1f} drag {r['push']:4.0f} N: COM {r['com'] * 1000:4.0f} mm h {r['h']:.2f} hand x {r['hand_x']:.2f}: reserve {r['reserve'] * 1000:4.0f} mm {'ok' if r['ok'] else 'FAIL'}")
    return L


if __name__ == "__main__":
    print("\n".join(lines(run())))
