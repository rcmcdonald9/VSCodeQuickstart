# W33c: arm harness interferences → 0, robust shoulder R2 (balancer pin B r 24), pinch rear-plate row (progress)

Track files: rnd/parts/roll.py, arm.py, shoulder.py (not the pitch tie-nut area: W33b), rnd/balancer.py, rnd/pinch.py, the arm
routes / park points / step keys in rnd/parts/harness_cad.py and rnd/harness.py, docs; params.py masses only; the stale "40T"
texts in rnd/assembly_seq.py and rnd/run_all.py's belts caption. Base commit: f84588f.

## Groups (guide v5 rows on the merged tree ce38770: 279, all arm-side; after: this branch's export at the last commit)
| Group | Sub-steps | Rows before | Fix | After |
|---|---|---|---|---|
| Yaw-stage shoulder node (YAW / YEN / SND) | 9.4–9.12 | 152 | node → hood rear bay on a band shelf, plugs from above (SND + YEN on the bench, YAW before the hood); YEN under the hood foot | 0 |
| Elbow node (ELB / EEN) | 11.7, 15.4, 16.2 | 75 | node → housing top edge under the bay cover's pod (open on +Y, closes on a bone fence), plugged at once at 11.7 | 0 |
| Wrist-pitch lead (WRP) | 12.5, 15.4, 16.3 | 32 | plug beside the can's +X side on the forearm ribbon's drop (TRK-D), at once at 12.5; boot reliefs open along the slide | 0 |
| Roll motor lead (ROL, TRK-R_a) | 8.3–8.6 | 18 | plug on the motor's outboard top + the ribbon's roll drop (TRK-RD) up the bridge, at once after the motor; TRK-R straight out of the plug | 0 |
| Roll spring hub × spiral | 10.1 | 2 | guide sequence (patch: ring's last sideways approach 8 → 1.5 mm) | 2 (0 patched) |
| Crank ear × bracket (new, Goal 2) | 6.2 | 0 | guide sequence (patch: crank on from inboard after the shaft) | 2 (0 patched) |

Guide check on this branch (steps 1–17, fresh export): **4 interferences** with rnd/video/web_steps.json as it is, **0** with
docs/rnd/w33c/seqpatch_crank_ring.py applied (scratch chk4–chk6, chk4p). harness_cad 0/0/0, 0 feature crossings.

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

- Geometry tools (scratch w33c/): geo_core.py (clearance field from the exported meshes, frame-local), plugfit.py (one
  connector: body + mate vs final parts, Ø20 probe vs parts present at the plug, the checker's world-based connector frame,
  both arms), fieldsearch.py (grid search of plug sites/axes, BOXC keeps the body inside an envelope), slice.py.
- Findings: no XT30 + Ø20 probe fits inside the current yaw hood or the slab under the roll motor (best −1.2 / −2.0 mm with the
  body inside y ≤ 118); the W26a yaw-pigtail boss is a closed duct the hood cannot be lowered onto (9.12 rows); the elbow −Y
  bay dome can't bulge toward the torso (dome back is ≈ 3 mm off the torso plane at pitch/roll/yaw 0).
- Group A (yaw node): node → hood rear bay on a band shelf (roll.NODE_SHELF), hood +30 rear / +4.5 top, YEN notch; SND = the
  ribbon's B1 tap through node_lead + the +Y-wall channel run on under the plate (roll.SND_WAY), XT30; YAW over the cap; plugs
  from above: SND + YEN at once on the bench, YAW before the hood (harness_cad NODE_PLUGS).
- Group B (elbow node): node → housing top edge, −Y side, under a bay-cover pod (covers.ELBOW_POD); ELB +X / EEN −X into its
  faces at 11.7 (at once); TRK-E (node ↔ ribbon) in the W26a elb_lead channel.
- Group C (WRP): plug beside the can's +X side (WRP_PLUG), forearm ribbon tail to its socket, at once at 12.5.
- Group E: roll spiral drawn from r 25.
- Group D (ROL): not solved yet: no enclosed spot with Ø20 access at 8.4 (link shell 8–10 mm on the motor top, collar
  pinch-tuned, the yaw stage sweeps the rear). Proposal for the owner: a pod on the front collar's top in the static zone.

- Check #1 (scratch w33c/chk1.log, steps 6,8–12,15,16 on the export at 80614bf; W31b's deck cover needs a stand-in step,
  scratch steps_standin.py): 11.7 0 (was 20), 15.4 0 (was 75: ELB/EEN/WRP), 9.4/9.10/9.11 0 (were 2/30/88); left: 9.6/9.7
  YEN × SND (fixed in code), 9.9 can ears × SND (fixed), 9.12 hood × YEN ties (fixed: no ties in the hood gap), 12.5 WRP ×
  drop crossing (fixed: drop behind, 2nd relief), 16.2 bay cover × ELB/EEN (the pod slid its +Y wall through them: fixed, the
  pod is open on +Y and closes on a bone fence), 10.1 spiral × hub 0.95 (redrawn smaller; the hub moves in along the pitch
  frame's x through the spiral's space — staging), 6.2 crank ear × bracket 2.5 (the shaft + crank go in from +Y through the
  inner wall's bore in the guide; the r 22 crank could not pass the 61808's Ø40 bore either: the crank goes on from inboard
  after the shaft → web_steps change for the lead), 8.x ROL 18 (open).

- Check #3 (scratch chk3.log, export at 4597326): 27 rows left (main's merged tree read 279, all arm-side): 6.2 crank ear 2,
  8.3/8.4/8.6 ROL + TRK-R_a 18, 9.12 hood × YEN 4 (the hood comes down 8 mm behind its seat and its +Y wall-foot fillet,
  y 112.9–116.3 under z −43.5, met the lead's rise at x −110), 10.1 spiral × hub 2, 16.2 bay cover × an ELB tie 1.
- Group D (ROL) solved: plug on the motor's outboard top in front of the link's bridge (roll.ROL_WAY, end (52.5, 84, 59) +X):
  body 8.5 mm and Ø20 probe 2.9 mm clear (scratch rolfit.py, both arms), ≥ 154° round the roll axis from hanging (the yaw band
  reaches 149° at the +104° stop; harness_cad roll sweep 0 under 2 mm). The pigtail climbs out of the rear rim through a slot in
  the link's rear ring; the shoulder ribbon's roll drop L/R-TRK-RD (new trunk, label RBS-R) runs up the W26a channel's lower half
  and on through the bridge (roll.ROL_DROP_WAY; the W26a channel's upper half is retired). Plugged at once once the motor is in
  (the collar, r ≤ 46, slides on under the pair at r ≥ 52). TRK-R leaves the plug straight along +Y (the arm half sat 9° tilted
  in the Ø24 bore: 8.6 rows); roll.HX link_ribbon follows.
- 9.12: YEN stays under the fillet at z −49.8 to x −110 and turns in to y 111.6 before it rises (no ties under the hood).
  16.2: ELB loose up the bay between the can cap and the cover (4.8 mm; flex drops the two ties there).
- 6.2 and 10.1 are guide-sequence items (rnd/video is the lead's): docs/rnd/w33c/seqpatch_crank_ring.py writes a patched
  web_steps.json: 6.2 the crank on from inboard after the shaft (40 mm from −Y; it cannot pass the 61808's Ø40 bore with the
  shaft), 10.1 the roll ring's last sideways approach 8 → 1.5 mm (the spiral rides 1.85 mm off the hub's core). With it both
  read 0 (scratch steps_w33c.json, on the chk3 export).
- Masses (params.ARM_COVERS, FROM CAD): hood +16.36 cm³, node shelf 16.82, bay cover + pod +12.42, bone fence 5.30, boot +1.60
  → per arm roll +42.2 g, upper +22.5 g, fore +2.0 g (+60.7 g).

- Pinch (rnd.pinch in rnd.check, adaptive static sampling on): tier-1 gap fails 5 → 5, but the set changed. The rear-plate
  row (roll_cover_yaw × gim_housing_plate, 7.3–8.4) is gone: the hood's rear bay puts it at 3.5 mm ✅ (≤ 8). The refinement
  changes no verdict (5 → 5 full, 3 → 3 people near; largest corrections 0.75–2.46 mm). **Two regressions are still open, from the
  elbow pod (Group B):**
  (a) a new tier-1 row, pitch arm_cover_elbow_bay × torso_shell 17.9 mm at pitch 60 (the pod's top, z −78…−46, faces the torso).
  (b) **exposed drive parts 0 → 5**: l/r arm_e_can 663/691 mm², e_can_cap, e_motor (R17 needs 0). Suspect: the pod's inner cut
  (covers._elbow_dome, the box from z pz0 − 18 = −96 and y to −39.3) removes the dome's top over the can's rear end below the pod.
  The fence (arm.NODE_FENCE z −75…−48.5) does not close z −96…−75. Scratch expo.py prints where the Ø12 probe touches the can
  (pinch.accessible at rest). Fix candidates: keep the dome's top below z −78 and cut only lead slots for ELB/EEN that run along
  y (the cover slides on along +Y); or the fence down to z −85.5 (the can top is r 43.3 → z −87). Then re-check pinch and 16.2.

- rnd.check --since f84588f (def2d0b): 16/17 ✅. pinch ❌ (the two elbow-pod regressions above). Stiffness R2b 5.9 mm ≤ 6.
  R2 at spec load 1.78 → 1.91×, R2 over the whole workspace 1.50 → 1.53×, R2c 0.72× (unchanged ❌), R2d basket 0.63 → 0.64
  (unchanged FAIL). harness_cad 0/0/0.

## Next
1. Fix the elbow pod's pinch regressions (above), then re-export and run harness_cad, checker 11, 15 and 16, and rnd.pinch.
2. Lead: apply docs/rnd/w33c/seqpatch_crank_ring.py to the guide steps (6.2, 10.1).

## Resume
```bash
python -m rnd.video.web_export_cad
python -m rnd.parts.harness_cad
python rnd/video/web_assembly_check.py --only 6,8,9,10,11,12 --jobs 2
```
