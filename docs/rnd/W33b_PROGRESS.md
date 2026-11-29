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

## Log

- (start) baseline export running.

## Resume

```bash
python -m rnd.video.web_export_cad
python -m rnd.parts.harness_cad
python rnd/video/web_assembly_check.py --only 5,6,7,13,14,15,16 --jobs 2 --json <scratchpad>/c.json --md <scratchpad>/c.md
python rnd/video/web_assembly_check.py --only 9.12 --jobs 2 --json <scratchpad>/c9.json --md <scratchpad>/c9.md
```
