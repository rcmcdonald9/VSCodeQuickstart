# W36c progress (base: the W31a two-board safety electronics + the chassis power parts in the base CAD)

Base commit: c720b24 (this worktree's branch)

Brief: replace the 90 × 56 × 45 `power_board` placeholder (PB_PADS / PB_SCREWS) with the W31a pair as specified in
docs/rnd/safety_board_kicad.md "Envelope for the base engineer": the 4-layer power board (L + strip) on belly posts, the
2-layer logic board on 49.4 mm M3 spacers, the J30 → J31 ribbon, the heatsink bars; place and mount the chassis power parts
(K1, F1, R1–R3, R5, R7, TH1) within ≈ 0.3 m of the studs; re-point the base harness routes; keep the battery service path,
the cartridges' radial slide-out and the deck plate / cover. Checks: kicad_fit --check, integration, spacing, assembly_check,
swept, harness_cad, fastener audit, the guide checker (steps 1–4), tip / threshold with a scratch mass override.

## Free volume (fit.npz occupancy, the two boards' volumes added; scratch tools w36c/boxfit.py, bandmap.py)
- Front-left (45° sector) at z 67–98: x 45–175 × y 41–112 is free above the electronics tray (tray top z 66) and beside the w0
  pod; z 99–126 the same but for the az 45 seam lug (from z ≈ 127).
- Left strip (the mirror of the power board's strip): x −56 … 76, y 56–82 (the battery tray's frame ring at y 49–55.5 is only
  3 mm high; the w90 can starts at y 82.3), z 32–98.
- Rear-right cell (225° side of w270): x −112 … −48, y −176 … −112, z 29–149 (64 × 64 × 120).
- Over the battery (z 99–135) is the largest volume but has no support that does not cross the battery's drop path or the board strip.

## Done
(in progress)
