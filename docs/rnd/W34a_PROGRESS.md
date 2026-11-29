# W34a: cost-down study v2 (study only; no design or BOM-default change)

Base commit 39440e5 ("Log W33b"). Files: docs/rnd/cost_down_v2.md + cost_study.json (generated), rnd/cost_study.py (new),
this file. Read-only: everything else (no params, bom.py, CAD or committed report touched).

## Status

| Step | State |
|---|---|
| Read RND_PLAN §1, D20–D35, BOM_v4, bom.py, cost_down.md, SCORECARD | done |
| Pareto (top 25 lines, need per line) | done (cost_down_v2.md §1) |
| Sourcing price checks (web, dated 2026-11-29) | done: 2 small savings, 8 under-priced lines, 7 lines at street price |
| Spec-change re-checks (scratch copies) | done: MT6701 quick run, flat-cap thermal run, wrist-motor and sleeve rows by arithmetic / tree data |
| Packages + owner questions, cost_down_v2.md | done (`python -m rnd.cost_study`) |

## Results

| Package | Landed | vs $5,500 |
|---|---|---|
| Today | $6,856 | +$1,356 |
| 1 Sourcing only | $6,806 | +$1,306 |
| 2 + spec changes that pass every gate | $6,685 | +$1,185 (pending tracks: $6,572) |
| 3 + owner questions, two arms | $6,366 | +$866 |
| 3b + one arm for the first build | $4,748 | −$752 |

## Re-checks run (scratch copies under the session scratchpad; nothing committed from them)

- Baseline `python -m rnd.run_all --quick` (1 min 56 s): scorecard unchanged vs committed except regenerated numbers.
- `PIP_JOINT_ENCODER=mt6701 python -m rnd.run_all --quick`: the only scorecard change is R2 hand error 0.9 → 1.1 mm (≤ 2 mm ✅).
- `rnd.thermal` with a scratch "flat" rear cap (fin 1.0 × disc, 0.5 K/W): B0 worst 1 kg hold band-hi yaw 94 → 137 °C, elbow 85 → 120 °C:
  FAIL (idea R1 rejected). The scratch copy needed two local edits (CAPS entry, params assert, a `worst.get`) that exist only there.
- By arithmetic / tree data: GIM6010 at wrist pitch (+88 g a hand vs the R2 gate: FAIL); E355 yaw sleeves 1.07× (joints.py: FAIL);
  roll 61806 epoxy bond pressure 1.9 / 6.8 MPa service / fault (pass; coupon advised).

## Notes

- Committed BOM: $6,856 landed ($5,962 lines + 15 %). The live tree's `rnd.bom.items()` reads $5,964.78 of lines ($6,860 landed): the
  harness line drifted 177.13 → 177.93 since the last `python -m rnd.bom`; the study anchors the packages on the committed $6,856.
- Several shop pages (waveshare.com) were not reachable from the session; prices from search snippets are marked ESTIMATE.
