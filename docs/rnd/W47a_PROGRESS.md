# W47a progress: vacuum/pushpull nominal under the D20 default (W46a findings §4)

Base: fdd9733. Files: rnd/tasks_sim/* and the task-sim docs only. Goal: find why wpitch_l can't track 'lane 4: pull'
under D20 and fix it at $0 (pose / IK seed / speed profile / grip pose), or report a real actuator limit with numbers.

- [x] 1. Diagnose (nominal, D20 vs gim6010): wpitch_l ref/actual/torque vs rating, IK branch, wand contacts.
  - Same IK branch (identical q_ref, wpitch_l −66.5°). Lane 1 pushes identical on both sets (wpitch_l ≤ 4.7 N·m).
  - D20: in 'lane 1: pull' the wand slips ≈ 70 mm in the LEFT jaws (grip site in hand frame [13,−10,−9] → [−26,48,−53] mm);
    GIM6010 holds ([13,−9,−11]). After that the wrong lever saturates wpitch_l at its 7 N·m peak (rated 3) on every push
    (lanes 2–4), and lane 4 pull reads 48°. So the 48° is a consequence; the cause is the lane-1 pull slip (diag3 next).
  - Cause (findings §4 "W47a"): the push preload in the compliant arms springs back at the pull's reversal under D20
    (elbow_l 7.9° → 2.0° in 0.16 s), the wand pops out of the left jaws; not a wrist rating limit (4.7 N·m peak intact).
- [x] 2. Rule 19 `Vacuum.PULL_EASE` = 5 cm / 2 s ease-off before each pull (8b246cc). Nominal D20 pass 93 %, GIM6010 pass
  93 %; vacuum/under unchanged (nominal reach fail before strokes); other tasks' code path unchanged (drive T_min default 0).
  A slower whole pull (≥ 8 s) did not fix it (lane 2, 32°).
- [x] 3. MC (`--only vacuum --var as,pushpull --jobs 3`): pushpull 13/50 (W45a 12), as 11/50 (unchanged, same failures).
- [x] 4. Findings §4 + result paragraph + remaining-failures row; report.py note (the two vacuum rows' W46a cells = W47a);
  report regenerated. rnd/out PNGs restored, not committed.
- [x] 5. `python -m rnd.check --since fdd9733`: exit 0, "no checks cover" the 7 changed files (task-sim code and docs);
  the nominal + MC runs above are the verification.

Done. Head = this commit.
