"""D37 first pass: published hands on today's arm, and the same loads on a forearm hook.  python -m rnd.hand_shortlist
Hand masses are the makers' figures; COM / grasp offsets are params.HAND_TOOL (ESTIMATE for every hand)."""
import json, math
from .arm_sizing import capacity
from .hand_interface import DOCS, design, r2, r2c, wrist_pitch
from .payload_study import LB20, torques

HANDS = {"rack gripper (today)": 0.0, "Aero Hand Open": 0.389, "AmazingHand": 0.40, "Yeah Hand": 0.75, "CRAFT": 0.80, "ORCA v2.1 (whole, at the wrist)": 1.3}
SF = 1.5


def ok(d, hug=False):
    g = r2(d)
    return g["planar"] >= SF and g["ws_r"] >= SF and g["ws_p"] >= SF and wrist_pitch(d, g["ws"])["thermal_ok"]


def max_payload(kg, wp):
    if not ok(design(kg, 0.01, wp4340=wp)):
        return 0.0
    lo, hi = 0.01, 2.5
    for _ in range(9):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if ok(design(kg, m, wp4340=wp)) else (lo, m)
    return lo


def hook(kg, at, wp):
    """kg per arm (rated, SF 1.5) on a hook `at` m from the elbow, forearm level, upper arm hanging: the worst of elbow / pitch."""
    d = design(kg, 1.0, wp4340=wp)
    r = {}
    for j in ("shoulder_pitch", "elbow"):
        t0, t1 = (torques(d, 0.0, math.pi / 2, p, at)[j] for p in (0.0, 1.0))
        r[j] = (capacity(d, j)[2] / SF - t0) / (t1 - t0)
    return min(r.values())


rows = []
for n, kg in HANDS.items():
    for wp in (False, True):
        d = design(kg, 1.0, wp4340=wp)
        g = r2(d)
        rows.append(dict(hand=n, kg=kg, wp4340=wp, m_1kg=g["ws_r"], j=g["ws_r_j"], payload=max_payload(kg, wp), r2c=r2c(d)["m"],
                         hook={str(a): hook(kg, a, wp) for a in (0.10, 0.15, 0.20, 0.25)}))
        r = rows[-1]
        print(f"{n:32s} wp4340={wp!s:5} 1kg {r['m_1kg']:.2f}x {r['j']:12s} payload {r['payload']:.2f}  R2c {r['r2c']:.2f}  hook " + " ".join(f"{k}:{v:.1f}" for k, v in r["hook"].items()), flush=True)
(DOCS / "hand_shortlist.json").write_text(json.dumps(dict(rows=rows, need_per_arm=LB20 / 2), indent=1))
