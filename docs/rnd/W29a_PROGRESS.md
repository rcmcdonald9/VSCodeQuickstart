# W29a progress: rack1 hook lip redesign for the basket carry (gripper CAD)

Base commit: 7a80e39 (branch worktree-agent-aedc53245bf8086b0). Brief: RND_PLAN §4 item 12 (W28b basket findings R2),
docs/rnd/task_sim.md "Basket, any carry" row. Files: rnd/parts/gripper_rack.py, rnd/parts/hand.py, rnd/params.py
(GRIPPERS dm only), docs/rnd/gripper_rack.md/json. tasks_sim / hand_sim are run read-only with a runtime patch
from the scratchpad (results not written to the repo).

## Done
- (start) read gripper_rack.md, W25b_PROGRESS, task_sim.md W28b, basket.md, RND_PLAN §1 / §4 item 12.

## Next
1. HOOK params + new lip (seat + up-stand) in gripper_rack.hook(); hand calcs (lip, finger root, plate) and a capture check.
2. Basket sim with the lip patched in at runtime (b floor-by-bed, bed set-down, lift +0.10), lip height variants.
3. gripper_rack full run (sweep, pinch, tools, prints, camera), rnd.spring R2, rnd.tip, rnd.basket, hand_sim n 50.
4. D9 tactile pad count (grep docs).
5. rnd.check --since 7a80e39.

## Resume
    git log --oneline 7a80e39..HEAD
    python -m rnd.parts.gripper_rack
