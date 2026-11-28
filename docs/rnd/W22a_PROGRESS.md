# W22a progress (detach clamp fit + W21 queue + the reopened yaw stop-pin row)

Base commit: 8c8a816 (branch worktree-agent-ab632250346958965)

## Done
- params: `PIP_DETACH_FIT` = recess (default) | outboard (DETACH_FITS: plane_dy, pitch_dm, torso_dm), LOAD_CHAIN_DM
  (bone 59 g incl. the 9 g neck cup, hand 11 g, clamp stack 7 g on the pitch module), inline roll_offset_y 0.069 → 0.070.
- roll.py: clamp in module_inline() as part of "ferrule_m" (no new part: pinch sampling seeds stay; same nip locations),
  lever folded flat over the stack (DETACH["lever"/"fold"], hardware r 98 → 73), CLAMP_ROLL_DY = 1 (ROLL_Y 69 → 70, clamp
  sweep 2-D 1.48 → 2.36, 3-D 1.33 → 2.30), dome() uses the bare ferrule, _check_clamp().
- shoulder.py: Y_FER + DETACH_DY (outboard), PORT_SHROUD y1 10 → 9 (+ DETACH_DY): band ↔ shroud 1.17 → 2.17.
- upper.py: DETACH_RECESS (depth 6, r_floor 80) and DETACH_PLATE (flat annulus r 50–80 over the front corner, both fits).
- arm.py: neck_cup (yaw stop-pin row: the open bone-flange underside, not the bosses).
- joints.py: detach_fit per option, fit_gate, W22A_COMPARE table. Both fits 3.00 mm hardware ↔ torso.
- bom.py (+$101 lines / +$116 landed), coupons.py (C22), assembly_seq.py (bone-tie spanner 6/6).
- Recess full runs: pinch 5 rigid / 0 exposed (4 W21b rows + an elbow SHEAR_TOL-edge grid artifact), people near 3 (2
  soft-guarded), stow 554, spacing 10/0, swept 0, integration 0, R14 unchanged + 6/6, dexterity 35/78/76/66.
- Outboard (scratch copy scratchpad/w22a/ob): stow 558, pinch 5 / 0 (people near 1 soft-guarded only), spacing / swept /
  integration / R14 as recess.

- BOM lines carry need / cost / mass / $0 alternatives / bench-wait (owner cost rule).
- rnd.bom, rnd.coupons re-run; `rnd.check --since 8c8a816`: 14/14 pass (SCORECARD.md left to the lead).

## Next
- Nothing: reported to the lead (W22a done). Open: the elbow cover × seat-cap SHEAR_TOL-edge row (not my files).

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-ab632250346958965
git log --oneline 8c8a816..HEAD
python -m rnd.joints
python -m rnd.check --since 8c8a816
```
