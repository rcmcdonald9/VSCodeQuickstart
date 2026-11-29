# W31a progress: safety board made to fit the base, and routed to 0 open / 0 DRC errors (for the G-SB review)

Owner (2026-11-28): "Fix the safety board first, then we'll review." Reviewers: owner + owner's father (D30). This branch
re-lays-out and routes the board; it does not review or sign it and does not touch the G-SB section of safety_board_tests.md,
rnd/parts/*, sw/* or bom.py.

Base commit: 92b20fd (W27a merged + logged; review revision then abac6de, 240 × 160 mm, 2 layers, 32 open).

## Done
- (in progress) free-volume probe of the current base CAD: rnd/kicad_fit.py → hardware/safety_board/out/fit.json

## Next
1. Choose the board option (4 layers / split / other placement) from the probe and the fab prices.
2. New layout, pre-route the stop path (locked), Freerouting in passes < 100 min, leftovers with the generator's router.
3. Fab outputs, ERC, cross-check, board sim; review hash + "what changed since abac6de" in safety_board_kicad.md.

## Resume commands
```
python -m rnd.kicad_fit                      # free volume in the base (≈ 3 min)
```
