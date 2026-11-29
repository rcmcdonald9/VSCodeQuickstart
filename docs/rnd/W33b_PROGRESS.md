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
   is open forward of the duct passage (POD_MOUTH y −13 … 9) and of each ribbon slot; the fold well's +x wall starts at y 9
   (was 2, in the duct's path); rear ribbon clips only. −3.9 cm³ (−4.9 g). **Pinch to re-check** (floor mouth 22 mm wide).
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

- Baseline reproduced; fixes 1–8 written (commits fffb20a, efb2c74); export + harness_cad + check running.

## Resume

```bash
python -m rnd.video.web_export_cad
python -m rnd.parts.harness_cad
python rnd/video/web_assembly_check.py --only 5,6,7,13,14,15,16 --jobs 2 --json <scratchpad>/c.json --md <scratchpad>/c.md
python rnd/video/web_assembly_check.py --only 9.12 --jobs 2 --json <scratchpad>/c9.json --md <scratchpad>/c9.md
```
