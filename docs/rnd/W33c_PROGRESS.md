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
- Stale "40T" texts: assembly_seq elbow-shaft row and run_all's belts caption read the elbow teeth (44T).
- Goal 2 (balancer): pin B r 20 → 24 on a 4.5 mm ear of the crank (shoulder.CRANK_EAR), params K 5.4 → 6.0, pulley A drawn at
  the real a 53.5 (balancer.A_NOM = the a for params K; the report's rows used a = 48). Slot a 43–60 (shoulder.FORK_SLOT,
  closed below; cheeks to z 34): the Ø28 tyre clears pin B (r 24 + 3) at pitch 180° by 2.0 mm (the old |a − b| ≥ 15 rule let
  it sit 1 mm on the pin at a 40). CAD sweep of the crank over pitch −200…60 (scratch crank_sweep.py): bracket 0.53 mm at the
  −200° stop (encoder post), enc_pcb 0.5 (the design running gap), pulley A 11 mm. Cable plane clear. R2 pitch 1.537 at the
  scored seed, 8-seed band 1.503–1.544 (mean 1.529). Spring life: arm hanging 38.3 mm = 33.3 % of L0 (> 30 % medium life ⚠️;
  K 5.4 was 33.8 %, hidden by a = 48); no (a, b) meets 30 % at K 6.0 with this spring (best 32.1 %); slot end 36.5 % ≤ 40 % ✅.
- Goal 3 (pinch, code): adaptive static-side sampling (REFINE 10 ×, pad 2 mm) in run_joint; report table sparse vs refined.

## Next
1. Fresh export, read the geometry round each group, pick the fix.

## Resume
```bash
python -m rnd.video.web_export_cad
python -m rnd.parts.harness_cad
python rnd/video/web_assembly_check.py --only 6,8,9,10,11,12 --jobs 2
```
