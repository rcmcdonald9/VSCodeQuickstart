# W33a: hand harness grooves, lanes and finger room (progress, resume from here)

Owner feedback (guide v4/v5): the wiring collides during assembly and plugs end up inside closed panels. Guide v5's
checker (docs/video/assembly_check.md) sweeps the harness like CAD parts with a Ø20 mm finger probe on every plug;
the hand cluster is **167** of its 516 interferences.

Goal: the hand's harness-inclusive interferences → 0 (rnd/parts/hand.py, rnd/parts/gripper_rack.py, the hand leads
in rnd/parts/harness_cad.py and rnd/harness.py: L/R-TOF, TAC, CAM, GRP and the hand-ribbon end). R2 ≥ 1.5×, grooves
remove material; hand_sim 11/14, jaw sweep, tooth stress, FoS kept. Base commit 12790d8.

## Loop

```bash
python -m rnd.video.web_export_cad            # or the scratchpad hand-only exporter for iteration
python -m rnd.parts.harness_cad               # harness_guide.json; must stay 0 through solids / 0 bend / 0 sweep
python rnd/video/web_assembly_check.py --only 12 --jobs 2 --json <scratch>/c12.json
```

## Status

- [ ] baseline step 12 re-measured
