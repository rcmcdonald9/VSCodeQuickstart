# W46b progress: W46a next steps 3-5 (full task-sim run, findings, check)

Base: 0e416cc (W46a head, fast-forwarded on 1bee70b). Files: rnd/tasks_sim/* and the task-sim docs only.
W46a optional steps 1-2 skipped (lead decision).

- [x] 3. Full run `python -m rnd.tasks_sim --jobs 3` (background) + report. Nominal 7/21, MC 197/350 (W45a 183/400,
  171/350 like for like). MC: b_floor 33, vacuum 11, fetch 47, can 47, floor 35, kitchen 7, shelf 17. No "tipping (ZMP
  outside)" failure anywhere; no passing trial below 0 (worst passing oct/dia: b_floor 60/46 mm).
  New: vacuum/pushpull fails nominally (wpitch_l 48° tracking, lane 4 pull). It passes with motors gim6010 on the same tree,
  so the cause is fe4776e's BASELINE (D20) default, not rules 15-18. Not fixed (outside steps 3-5).
- [x] 4. Findings in rnd/tasks_sim/task_sim_findings.md ("W46a findings" section + remaining-failures rows: shelf D20 geometry,
  vacuum push-pull D20). Report regenerated; docs/rnd/task_sim.json/.md committed. rnd/out PNGs restored, not committed.
- [x] 5. `python -m rnd.check --since 1bee70b`: exit 0, one line: "no checks cover" the 13 changed files (all task-sim code
  and docs). No checker ran, nothing failed; the task-sim run above is the verification for these files.

Done. Head = this commit. Open item for the lead: vacuum/pushpull under the D20 default (findings §4).
