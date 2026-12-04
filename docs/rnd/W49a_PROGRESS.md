# W49a progress: wrist clock springs vs the W25b USB camera lead

Base commit: 024c0e6. Goal: restore ±120° wrist roll at $0–few $, keeping W48a's hand-ready ribbon (15 conductors) compatible.

Step 1 (done): rnd/harness.py's wrist rows now model the real hand ribbon (HAND_RIBBONS / layup(): lanes of stacked layers)
in the CAD cassettes (hand.WP_CASS r 31–46 × 24, S 1.10 m; hand.WR_CASS r 12–24 (0.5 off the wall) × 10, S 0.35 m).
Before the fix (round slim Ø2.2 USB, t 2.3, flex bend 22 mm):
- wrist roll: 0° packed (r_in 12 < the USB's 22 mm flex bend radius; ignoring the bend rule 223°, best S 259°) vs 288° ❌
- **wrist pitch (new finding): 116° packed (best S 0.67 m: 193°) vs 264° (JR ±110° × 1.2) ❌.** The same USB crosses it.
