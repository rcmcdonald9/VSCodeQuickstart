# W22a progress (detach clamp fit + W21 queue)

Base commit: 8c8a816 (branch worktree-agent-ab632250346958965)

## Done
- params: `PIP_DETACH_FIT` = recess (default) | outboard (DETACH_FITS), LOAD_CHAIN_DM (+68 g/arm: bone 50, hand 11, clamp
  stack 7 on the pitch module), inline roll_offset_y 0.069 → 0.070.
- roll.py: clamp in module_inline() ("detach_clamp"), CLAMP_ROLL_DY = 1 (ROLL_Y 69 → 70, clamp 2-D sweep 1.48 → 2.36), dome()
  excludes the clamp, _check_clamp().
- shoulder.py: Y_FER + DETACH_DY (outboard), PORT_SHROUD y1 10 → 9 (+ DETACH_DY): band ↔ shroud 1.17 → 2.17.
- upper.py: DETACH_RECESS (depth 6, r_floor 100, wall 2) through the TORSO_RECESS code path.
- spacing.py: MATE ("ferrule_m", "detach_clamp") (one line; not my file, flagged).
- joints.py: detach_fit per option (joints.json detach_fit.options), fit_gate, report text. Both options: hardware ↔ torso
  3.00, band 7.51, shroud 2.17, roll output 2.30 3-D / 2.36 2-D. Torso internal clearances unchanged (scratch check).
- bom.py: W21a lines, +$101 lines / +$116 landed ($6,543 → $6,659).
- coupons.py: C22 skirt-pin coupon (strip + plate STLs, COUPONS.md).
- assembly_seq.py: bone-tie spanner probe, 6/6.
- collision hulls regenerated (recess default).

## Done after the usage-limit stop (20:10 UTC)
- Yaw stop-pin row (lead's addition): NOT the bosses (yaw-only pinch with the column removed keeps 7.8/9.3). Cause: the
  bone flange's open underside sees the round yaw skirt edge (≈ 9.0, constant) and the stop pin through the flange (7.9 at
  one yaw) → 1.3 mm variation. Fix: arm.neck_cup (round 1.2 mm cup under the flange, r 45 → cone to r 31.5 at z −29.5),
  +9.4 g (LOAD_CHAIN_DM bone 0.059). Yaw-only pinch with it: 0 tier-1 fails (row back to 1.8/2.3 ✅). Spanner path below it.
- Full pinch with the clamp as its own part (recess): 10 rigid rows. New: clamp × torso (pitch, the r 98 lever nut
  crossing the torso's front corner), yaw_block/band/cover_yaw × clamp (same nips as the ferrule's), + seed-shift noise
  (collar_top × mast, yaw_block × roll_link). Changes: clamp merged into the "ferrule_m" part (no new part → no seed
  shift; same nip locations), spacing.py MATE reverted, lever folded flat over the stack (r_hw 98 → 73).
- Scratch diagnostics: scratchpad/w22a/ (cell_diag.py, variant.py, pinch_yaw_diag.py).

## Next
1. CAD checks on the recess default: spacing, swept, integration, assembly_check, assembly_seq, dexterity.
2. Full pinch (recess), stow (recess). Then outboard: hulls with PIP_DETACH_FIT=outboard, stow with stow.SH_Y0 = 0.206
   (monkeypatch, scratch), pinch (outboard) → compare; re-export recess hulls at the end.
3. joints.md comparison note, docs, `rnd.check --since 8c8a816`.

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-ab632250346958965
git log --oneline 8c8a816..HEAD
python -m rnd.joints            # report from joints.json (fits per option are stored)
PIP_DETACH_FIT=outboard python -m rnd.joints --fit; PIP_DETACH_FIT=recess python -m rnd.joints --fit
python -m rnd.spacing; python -m rnd.swept; python -m rnd.integration; python -m rnd.assembly_seq
python -m rnd.pinch; python -m rnd.stow
```
