# W34a: cost-down study v2 (study only; no design or BOM-default change)

Base commit 39440e5 ("Log W33b"). Files: docs/rnd/cost_down_v2.md, rnd/cost_study.py (new), this file. Read-only: everything else.

## Status

| Step | State |
|---|---|
| Read RND_PLAN §1, D20–D35, BOM_v4, bom.py, cost_down.md, SCORECARD | done |
| Pareto (top 25 lines, need per line) | in progress |
| Sourcing price checks (web, dated) | queued |
| Spec-change re-checks (params switches, scratch copy) | queued |
| Packages + owner questions, cost_down_v2.md | queued |

## Notes

- Committed BOM: $6,856 landed ($5,962 lines + 15 %). The live tree's `rnd.bom.items()` reads $5,964.78 of lines ($6,860 landed): the
  harness line drifted 177.13 → 177.93 and small rows since the last `python -m rnd.bom`; the study works on the live items() and says so.
