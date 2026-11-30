# W35a: D20 adopted (GIM8108-8 at shoulder pitch + elbow, both arms) + R2c hug close-out (progress)

Owner, 2026-11-30: "Ok upgrade". Track files: rnd/params.py (motor set, ratios, masses), rnd/parts/arm.py,
rnd/parts/shoulder.py (not balancer pin B: W33c), rnd/belts.py, rnd/arm_sizing.py, rnd/spring.py, rnd/payload_study.py,
rnd/basket.py, docs. Base commit: 115615e.

## Done
- Base (115615e, D20 behind the switch, 3:1 / 3:1, CAD masses): R2c hug at 0.25 m = 14.49 N·m at BOTH pitch and elbow
  (upper arm hanging: the pitch sees the same forearm + load moment as the elbow, and the balancer gives K·sin 0 = 0), vs
  21.375 N·m rated → 1.475× at both joints. An elbow-ratio fix alone cannot close R2c; the pitch needs the same 1.7 %.

## Next
1. params: D20 default; pitch 20T:63T, elbow 20T:62T; CAD masses.
2. CAD: shoulder.py pitch pulley teeth from the ratio; arm.py elbow housing for the 62T; belts.py stock-belt keys.
3. Knock-ons, then rnd.check --since 115615e.
