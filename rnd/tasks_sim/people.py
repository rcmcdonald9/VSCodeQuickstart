"""Task time lost to the people-near rules (W28b, RND_PLAN §4 item 12(e)): python -m rnd.tasks_sim.people

The rules are NOT changed here (they are the owner's call); this only measures what they cost, so the owner can weigh them.
Read from sw/safety.py: with a person within PN_PREP_RADIUS (3.5 m, SW-T6; released beyond PN_PREP_RELEASE 4.0 m) the hands
must be inside PERSON_WS (x ≤ 0.35, z ≤ 0.60 m) and the base ≤ PERSON_V (0.1 m/s); with more than PERSON_MAX_KG (2.5 kg) in
the hands the base does not move unless nobody is within BASKET_CLEAR_R (9.5 m, SW-T7).

Input: each task's nominal run as designed (docs/rnd/task_sim_people.json, written by
`python -m rnd.tasks_sim --var as,d20,b_floor --trials 0 --no-dexmap --json task_sim_people.json`): the intervals where a
hand is outside PERSON_WS, where the base moves faster than 0.1 m/s, and where more than 2.5 kg is carried while the base
moves. Model (a planner that pauses, not one that re-plans inside PERSON_WS): a person comes within 3.5 m as a Poisson
process and stays for an exponential dwell; while one is there, a phase that needs the hands outside PERSON_WS or the base
above 0.1 m/s pauses (+ T_IN to retract the arms into PERSON_WS when it starts, + T_OUT to come back), and a heavy carry
pauses while anyone is within 9.5 m (a second, slower process for the whole flat). Phases already inside PERSON_WS with the
base slow continue. Household scenarios are ESTIMATEs (no measured data): the owner's own household is the real input.
Writes docs/rnd/task_sim_people_cost.json (read by rnd/tasks_sim/report.py).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / "docs" / "rnd"
T_IN, T_OUT = 1.5, 1.5            # s: arms into PERSON_WS (SW-T6 transition ≤ 1.5 s, tipcheck 1.49–1.78) and back to the task
# (name, approaches within 3.5 m per hour, mean dwell within 4.0 m (s), fraction of time someone is within 9.5 m, mean
#  length of such an occupied spell (s)): ESTIMATEs
SCENARIOS = [("quiet: one adult, passing by", 6, 8.0, 0.30, 120.0),
             ("typical: two adults at home", 20, 15.0, 0.60, 300.0),
             ("busy: family evening / someone working in the same room", 60, 30.0, 0.90, 900.0)]
RUNS = {"basket": "basket/b_floor", "fetch": "fetch/as", "floor": "floor/as", "kitchen": "kitchen/as", "shelf": "shelf/as",
        "vacuum": "vacuum/as", "towel": "towel/as", "tshirt": "tshirt/as"}


def _mask(iv, t):
    m = np.zeros(len(t), bool)
    for a, b in iv:
        m |= (t >= a) & (t < b)
    return m


def _presence(rng, T, rate_h, dwell):
    """[(t0, t1)] a person is within the radius, over [0, T] s (Poisson arrivals, exponential dwell)."""
    out, t = [], 0.0
    lam = rate_h / 3600.0
    while lam > 0:
        t += rng.exponential(1 / lam)
        if t > T:
            break
        out.append((t, t + rng.exponential(dwell)))
    return out


def _occupied(rng, T, frac, spell):
    """[(t0, t1)] someone within 9.5 m: an alternating occupied / clear process (exponential spells) with the given
    occupied fraction, starting in its stationary state."""
    if frac <= 0:
        return []
    clear = spell * (1 - frac) / frac
    out, t = [], 0.0
    occ = rng.random() < frac
    while t < T:
        d = rng.exponential(spell if occ else clear)
        if occ:
            out.append((t, t + d))
        t += d
        occ = not occ
    return out


def lost_time(iv, cycle, scen, rng, dt=0.05):
    """Wall time to finish the task's timeline under one sampled household (s)."""
    _, rate, dwell, frac9, spell9 = scen
    tt = np.arange(0.0, cycle, dt)
    need = _mask(iv["out_pws"], tt) | _mask(iv["base_fast"], tt)          # a phase SW-T6 would stop
    heavy = _mask(iv.get("heavy_move", []), tt)                            # a carry SW-T7 would stop
    horizon = cycle * 40 + 3600
    near = _presence(rng, horizon, rate, dwell)
    occ9 = _occupied(rng, horizon, frac9, spell9) if heavy.any() else []
    wall, k, paused, extra = 0.0, 0, False, 0.0
    ni, oi = 0, 0
    while k < len(tt) and wall < horizon:
        while ni < len(near) and near[ni][1] < wall:
            ni += 1
        while oi < len(occ9) and occ9[oi][1] < wall:
            oi += 1
        person = ni < len(near) and near[ni][0] <= wall
        anyone = oi < len(occ9) and occ9[oi][0] <= wall
        if (person and need[k]) or (anyone and heavy[k]):
            if not paused:
                wall += T_IN
                paused = True
            wall += dt
            continue
        if paused:
            wall += T_OUT
            paused = False
        wall += dt
        k += 1
    return wall - cycle


def run(n=400):
    src = DOCS / "task_sim_people.json"
    runs = json.loads(src.read_text())["runs"]
    out = dict(method=__doc__.split("\n\n", 1)[1].strip(), t_in=T_IN, t_out=T_OUT,
               scenarios=[dict(name=s[0], approaches_per_h=s[1], dwell_s=s[2], frac_within_9m5=s[3], spell_9m5_s=s[4]) for s in SCENARIOS], tasks=[])
    for task, key in RUNS.items():
        r = runs.get(key)
        if not r:
            continue
        nm = r["nominal"]
        iv = dict(nm.get("people_iv", {}))
        # heavy and moving: heavy intervals ∩ base moving (the carry); base moving taken from the base-fast intervals or the
        # segment names would be finer; the carry segments move at the SW-T8 0.15 m/s cap > 0.1, so base_fast covers them
        hv = []
        for a, b in iv.get("heavy", []):
            for c, d in iv.get("base_fast", []):
                lo, hi = max(a, c), min(b, d)
                if hi > lo:
                    hv.append((lo, hi))
        iv["heavy_move"] = hv
        cyc = float(nm["cycle"])
        row = dict(task=task, run=key, ok=nm["ok"], cycle=cyc, out_pws_s=nm.get("out_pws_s"), base_fast_s=nm.get("base_fast_s"),
                   heavy_move_s=round(sum(b - a for a, b in hv), 1), scen=[])
        rng = np.random.default_rng(28)
        for sc in SCENARIOS:
            L = np.array([lost_time(iv, cyc, sc, rng) for _ in range(n)])
            row["scen"].append(dict(name=sc[0], mean=float(L.mean()), p90=float(np.percentile(L, 90)), p_any=float(np.mean(L > 0.5)),
                                    frac=float(L.mean() / cyc)))
        out["tasks"].append(row)
    (DOCS / "task_sim_people_cost.json").write_text(json.dumps(out, indent=1))
    return out


def lines(out):
    L = []
    for r in out["tasks"]:
        L.append(f"{r['task']:8s} cycle {r['cycle']:5.1f} s, hands outside PERSON_WS {r['out_pws_s']:.0f} s, base > 0.1 m/s {r['base_fast_s']:.0f} s, "
                 f"heavy carry {r['heavy_move_s']:.0f} s: " + "; ".join(f"{s['name'].split(':')[0]} +{s['mean']:.0f} s mean ({s['frac']:.0%}), p90 +{s['p90']:.0f} s"
                                                                           for s in r["scen"]))
    return L


if __name__ == "__main__":
    print("\n".join(lines(run())))
