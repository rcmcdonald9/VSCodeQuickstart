# W29a progress: rack1 hook lip redesign for the basket carry (gripper CAD)

Base commit: 7a80e39 (branch worktree-agent-aedc53245bf8086b0). Brief: RND_PLAN §4 item 12 (W28b basket findings R2),
docs/rnd/task_sim.md "Basket, any carry" row. Files: rnd/parts/gripper_rack.py, rnd/parts/hand.py, rnd/params.py
(GRIPPERS dm only), docs/rnd/gripper_rack.md/json. tasks_sim / hand_sim are run read-only with a runtime patch
from the scratchpad (results not written to the repo).

## Done
- (start) read gripper_rack.md, W25b_PROGRESS, task_sim.md W28b, basket.md, RND_PLAN §1 / §4 item 12.
- Lip CAD (commit 9d888a8): HOOK seat 13.5 mm past the 4 mm plate (12 mm bar + 1.5), up-stand 2.5 × 2 at the end
  (proud 20 from the finger back, x 40 → 60), seat z −159 (3 under the grasp point), underside −166 rising to −162, pin
  at x 46.5; plate top −124 + two windows → hook 5.7 g (5.6), gripper 158.9 g (158.8): dm stays 0.051.
- Hand calcs: lip root SF 11, pin section 12, up-stand (20 N) 52, finger root 9, plate at the hub edge 3.5 (was 3.8),
  screws in tension 56. lip_capture() (MuJoCo, 67 N, 13.4 N side): new lip captured in every case but the μ 0.15
  slide along the bar (stays seated); W25b lip loses the bar outward at μ 0.15 and a round bar at any μ.
- Lip height sweep in tasks_sim (seat z −154 … −164, runtime patch, scratchpad): the raise clearance at the bed does
  not change (upper arm vs the basket's near face, side-on). b_floor MC old lip 30/50 (reproduces W28b), new 32/50
  (grasp 12 → 10: the other 10 are one hand stopping ≈ 40 mm high, same seeds with the old lip).
- Scratch drivers: <scratchpad>/lipsim.py (tasks_sim + lip patch), hsim.py (hand_sim + lip patch), dbg2.py.

- Full `python -m rnd.parts.gripper_rack` (commit e38e50c): sweep clean (root 0.42), pinch 0 fails, every fastener
  reachable, prints ≤ 256 (hook 42 × 22 × 20), camera 5/5 jaw points + 3/4 lip points; rack1 158.9 g, 205 mm long
  (lip to x 60); rack2 175 g → params rack2 dm 0.067 (comparison variant). R2 (rnd.spring.score) 1.505× unchanged.
- tasks_sim final lip: d20 / a_setdown / lift / lift_a fail at the raise with the same clearances as W28b.

- tasks_sim kitchen MC 14/50, floor MC 31/50 with the new lip (W28b: 14, 31; same failure mix): no regression.
- rnd.tip 16/16 worst 37 mm (tip.md unchanged); rnd.basket passes (basket.md's only diff was a pre-existing
  224–260 → 225–262 N snag drift from tip.json, not this change: restored to HEAD).

## Next
1. (running) hand_sim n 50 via <scratchpad>/hsim.py → hsim_new.json (11/14 ≥ 80 % expected).
2. rnd.check --since 7a80e39; final progress + report.
4. D9 tactile pad count (grep docs).
5. rnd.check --since 7a80e39.

## Resume
    git log --oneline 7a80e39..HEAD
    python -m rnd.parts.gripper_rack
