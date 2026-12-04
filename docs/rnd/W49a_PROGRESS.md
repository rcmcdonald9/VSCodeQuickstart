# W49a progress: wrist clock springs vs the W25b USB camera lead

Base commit: 024c0e6. Goal: restore ±120° wrist roll at $0–few $, keeping W48a's hand-ready ribbon (15 conductors) compatible.

Step 1 (done): rnd/harness.py's wrist rows now model the real hand ribbon (HAND_RIBBONS / layup(): lanes of stacked layers)
in the CAD cassettes (hand.WP_CASS r 31–46 × 24, S 1.10 m; hand.WR_CASS r 12–24 (0.5 off the wall) × 10, S 0.35 m).
Before the fix (round slim Ø2.2 USB, t 2.3, flex bend 22 mm):
- wrist roll: 0° packed (r_in 12 < the USB's 22 mm flex bend radius; ignoring the bend rule 223°, best S 259°) vs 288° ❌
- **wrist pitch (new finding): 116° packed (best S 0.67 m: 193°) vs 264° (JR ±110° × 1.2) ❌.** The same USB crosses it.

Step 2 (done, b3cc536): the camera's USB through both wrist cassettes is a 6-way 0.5 mm shielded FFC (G D− D+ G G G,
3.5 × 0.3) + VBUS on a 26 AWG core; solder splice to the slim USB at the forearm end, 6-pin FFC adapter at the tool.
- today (rack1) 8.5 × 1.2 (FFC on the Qwiic): roll 440° / 288 ✅, pitch 339° / 264 ✅
- hand-ready 7.8 × 1.6 in the roll (FFC over the round cores), 15.3 × 1.0 side by side in the pitch: roll 350° ✅, pitch 385° ✅
- S unchanged (0.35 / 1.10 m); no cassette, CAD-part or JR change. harness_cad TRK-W wires: sts3 + sh4 + usb2f + 26c.
- hand_interface 5 A on the 22 AWG pair now rises ≈ 27 K in the flat pitch section (edge model) → the pin budget's 3 A stands.
Checks: `python -m rnd.check --since 024c0e6` running (log in scratchpad), then RND_LOG entry.
