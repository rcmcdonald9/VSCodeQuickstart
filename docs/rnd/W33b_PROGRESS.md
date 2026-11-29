# W33b: torso / lift / head harness interference groups (guide v5 follow-up)

Base commit 12790d8 ("Log guide v5 (516 harness-inclusive interferences)"). Files: rnd/parts/upper.py; covers.py (torso, lift,
mast, spine-pod, yaw-hood, head functions only); shoulder.py (tie-nut item only); the torso / head / lift / umbilical routes,
park points and step keys in rnd/parts/harness_cad.py and rnd/harness.py; docs. Not: arm.py, roll.py, hand.py,
gripper_rack.py, base.py, rnd/video/*, params.

## Groups (baseline: docs/video/assembly_check.md at 12790d8)

| Group | Rows | Sub-steps |
|---|---|---|
| Hub board finger room | 31 | 15.1 (4), 15.2 (15), 15.3 (12) |
| Lift-cover plug pocket + spine pod × belt / duct | 14 + 7.7 (1) | 14.1 B-LIFT finger (4), 16.1 (10) |
| Head | 9 | 13.7 (3), 13.8 (1), 13.9 (3), 13.10 (2) |
| Yaw-hood path (CAD) | 5 | 9.12 cover_yaw × yaw_block / yaw_can / yaw_band |
| Detach plug half × pitch tie nuts | 2 | 6.5 |

Baseline re-run here (fresh export + harness_cad at 12790d8, `--only 5,6,7,9.12,13,14,15,16`): 31 / 14 (+ 7.7 T-EST × shell 1)
/ 9 / 5 / 2, harness_cad 0 / 0 / 0.

## Fixes (as built)

1. **Hub board** (harness_cad.py HUB_SITE / HUB_Z, torso + arm torso-side routes): the board lies flat on the tray floor and
   every lead plugs DOWN on a 20 mm grid (x −4 / 16 / 36, y 0 / ±20 / ±40; (16, ±20) are the AI bay's posts). Finger columns go
   up into the open torso (bay ring walls start at z 794; the tallest column, the mic's USB-A, tops out at 794.0 at x 26 … 46,
   inside the ring). Lanes: back leads beside the carriage through the bracket window (UMB y 47, pawl y 53, head lead y −47),
   column −4; pitch drops straight off the cans; pitch ribbons / encoders off the bracket tops; speaker / chest light / mic from
   the front (mic down inside the bay ring); e-stop from the top. Nearest-to-edge site turns lowest. H-LIFT's loop indices
   fixed (they were one off). No part change (the board is not drawn; mates stand for its headers).
2. **Lift** (upper.py LIFT_LEAD / LIFT_PLUG / lift_cover, harness_cad B-LIFT, harness.py plug_at): the lead runs behind the
   can and outboard of its −Y lug to a plug pocket on the cover's −Y side; the XT30 plugs +x onto the drop's socket at z 174.5
   (finger column over the rim's top, under the lug). Plugged as it is laid (step 4: the drop is up since the base hook-up).
   The cover's lead duct is open below (a "curtain"), so the cover comes down over the lead; a notch lets the drop in from its
   deck hole. +4.3 cm³ (+5.4 g).
3. **Spine pod** (covers.py torso_frame): it slides on along +x over the static duct and the ribbons' moving runs, so its floor
   is open forward of the duct passage (POD_MOUTH y −15 … 9) and of each ribbon slot; the fold well's +x wall starts at y 9
   (was 2, in the duct's path); rear ribbon clips only; the pod stands on the back wall's face (it ran 2 mm into it).
   **Pinch caught the mouth** (rnd.check: 0 → 14 exposed parts, both pitch cans / motors / pulleys: probe up through the mouth,
   across the pod, through the back wall's 12 mm ribbon slots). Fix: the back plate (fitted right after the pod, along +y)
   carries a tongue that closes the mouth from below, 0.3 mm under the pod floor, and stops 0.3 under the floor itself (it ran
   2.2 mm into it as a "fused" part); covers.JOINTS: pod ↔ back plate "clip" (2 snap hooks, not drawn) instead of "fused".
   Targeted pinch (`--joints lift,roll`): 0 exposed. Pod −5.5 cm³ (−7.0 g), back plate +2.0 cm³ (+2.5 g).
4. **Lift cover × umbilical (2 rows)**: not fixable in geometry: the cover's chimney sleeves the duct's foot, and the duct's top is
   clamped in the mast cap, so the cover cannot come down over a fitted duct at all (the guide lowers it at 16.1, after the
   duct (5.5) and the umbilical). Sequence for the guide owner: fit the lift cover right after the lift cartridge's ear bolts
   (5.4), before the mast and duct (5.5). Tested on a scratch copy of web_steps.json (below).
5. **Head** (harness_cad HEAD_SITE, upper.TTL_HOLE): screen SM4 plugs +x into a header on the screen board's back near its top;
   camera USB-C on the camera's back, approach 15° down (a level column reached the neck saddle); tilt servo's stock lead from
   its bus socket (sleeve top window) over the +Y boss, plugging down onto the head lead's TTL branch out of a Ø8 hole in the
   cross-tube's top; pan servo lead plugs down onto the TTL break on the mast cap's top.
6. **Yaw hood** (covers.py YAW_BOSS_KEEPOUT): the W26a lead boss's lower end stood in the yaw block's raised +Y wall/rib (245 mm³
   seated) and touched the band; it now stops 0.6 mm over that zone swept over the hood's 8 mm slide. −0.4 cm³ per hood.
7. **Detach plug × tie nuts** (harness.py guide_export): a pocketed plug half (DETACH, PLUGUP) takes its pocket's axis (the
   route's end segment), not the filleted bend before it: the torso half sat 11° off the hub bore, into the tie nuts. No
   shoulder.py change needed.
8. **T-EST × shell (7.7)**: the torso e-stop gets its Ø22.3 panel hole in the shell top (upper.ESTOP).

## Log

- Baseline reproduced; fixes 1–8 written (commits fffb20a, efb2c74).
- Check 1: hub 31 → 2 (+2 in 7.2: the pitch-encoder lead over the pitch ribbon's parked XT60, 15.7 mm wide), head 9 → 0, yaw
  hood 5 → 0, detach 2 → 0, T-EST 1 → 0, lift / pod 14 → 5 (2 umbilical rows; pod × shell 0.5 from the pod's 2 mm embed in the
  back wall landing differently in the sampled seated allowance; pod × head lead's fixed leg 0.43). harness_cad first showed
  4 static rows (umbilical / head-lead fillet over the carriage's corner; pitch drop's end sphere in the tray floor): fixed.
- Fixes: encoder lead at y 50 past the ribbon's site; pod stands on the wall's face; pod mouth y −15 … 9.
- **Check 2 (fresh export, harness_cad 0 / 0 / 0; `--only 4,5,6,7,8,9.12,13,14,15,16`):** hub 0, head 0, yaw-hood CAD 0, detach 0,
  T-EST 0, lift / pod **2** (lift cover × U-UMB 1.30 and × its ties 1.18: sequence). Steps 4 and 8 and the other groups'
  rows are unchanged from the committed full report (4.3 B-LDR × BMS, 5.1 / 14.1 base finger, 8.x roll drop 18, 9.12 yaw
  leads 4, 15.4 75, 16.2 1, 16.3 8): no regressions from the pocketed-plug axis change.
- **Sequence test** (scratchpad seqpatch.py → a copy of web_steps.json, `--steps <copy> --only 5,16`): the lift cover as a new
  sub-step after 5.4 (ear bolts), and the belt duct at 5.5 sliding in over the chimney then dropping 8 mm into it: 5.x 0 new
  rows, 16.1 0. So the last 2 rows go with that guide edit (rnd/video owner).
- Masses (PETG 1.27): lift cover +4.3 cm³ (+5.4 g, Upper.lift_motor_mass, static), spine pod −5.5 cm³ (−7.0 g) and torso
  shell −0.3 cm³ (−0.4 g) (Upper.torso_struct_mass, on the lift), yoke −0.2 cm³ (−0.3 g, head), yaw hood −0.4 cm³ (−0.5 g per
  arm, yaw stage), back plate +2.0 cm³ (+2.5 g, torso: net on the lift −4.9 g). Harness +357 mm of lead, ≈ +$2 (harness.md
  was stale since W26a: $237 → $241 on the v5 data alone, $243 now).
- `rnd.check --since 12790d8`: harness, harness_cad, assembly_seq, spacing (10 under target / 0 hard, as base), integration,
  assembly_check, swept, fastener_audit ✅; **pinch ❌ 14 exposed** (the pod mouth, see fix 3). After the back-plate tongue:
  full pinch = base (6 joint-nip rows, W32a's; 0 exposed; 8 shaft warnings); fastener audit 0 track gaps, 17 not held (base /
  hand, as base); step 16 re-checked (only the 2 sequence rows); joints report unchanged. Stiffness not re-run (no part of the
  stiffness chain changed).

## Status (W33b done)

| Group | Before | After | How |
|---|---|---|---|
| Hub board finger room | 31 | 0 | flat board, plugs down, 20 mm grid, lanes |
| Lift-cover plug + spine pod × belt / duct | 14 (+ T-EST 1) | 2 (0 with the guide's sequence move) | plug pocket + open duct, plug at once; pod slides on; back-plate tongue |
| Head | 9 | 0 | screen / camera / tilt / pan plug sites |
| Yaw-hood path (CAD) | 5 | 0 | boss keep-out |
| Detach plug × tie nuts | 2 | 0 | pocketed halves coaxial with their pocket |

For the guide owner (rnd/video): move the lift cover from 16.1 to a sub-step after 5.4 and let the belt duct drop 8 mm into
the chimney after its slide (docs/rnd/w33b/seqpatch_lift_cover.py does exactly this to a copy of web_steps.json); then re-run the full sweep
and docs/video/assembly_check.md (not regenerated here: only partial runs).

## Resume

```bash
python -m rnd.video.web_export_cad
python -m rnd.parts.harness_cad
python rnd/video/web_assembly_check.py --only 5,6,7,13,14,15,16 --jobs 2 --json <scratchpad>/c.json --md <scratchpad>/c.md
python rnd/video/web_assembly_check.py --only 9.12 --jobs 2 --json <scratchpad>/c9.json --md <scratchpad>/c9.md
```
