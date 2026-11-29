# W33c: arm harness interferences → 0, robust shoulder R2 (balancer pin B r 24), pinch rear-plate row (progress)

Track files: rnd/parts/roll.py, arm.py, shoulder.py (not the pitch tie-nut area: W33b), rnd/balancer.py, rnd/pinch.py, the arm
routes / park points / step keys in rnd/parts/harness_cad.py and rnd/harness.py, docs; params.py masses only; the stale "40T"
texts in rnd/assembly_seq.py and rnd/run_all.py's belts caption. Base commit: f84588f.

## Groups (guide v5, docs/video/assembly_check.md at 85e2875)
| Group | Sub-steps | v5 rows | Fix | After |
|---|---|---|---|---|
| Yaw-stage shoulder node (YAW / YEN / SND) | 9.4–9.12 | 152 | | |
| Elbow node (ELB / EEN) | 11.7, 15.4, 16.2 | 78 | | |
| Wrist-pitch lead (WRP) | 12.5, 15.4, 16.3 | 32 | | |
| Roll motor lead (ROL, TRK-R_a) | 8.3–8.6 | 18 | | |
| Roll spring hub × spiral | 10.1 | 2 | | |

## Done
- (starting)

## Next
1. Fresh export, read the geometry round each group, pick the fix.

## Resume
```bash
python -m rnd.video.web_export_cad
python -m rnd.parts.harness_cad
python rnd/video/web_assembly_check.py --only 6,8,9,10,11,12 --jobs 2
```
