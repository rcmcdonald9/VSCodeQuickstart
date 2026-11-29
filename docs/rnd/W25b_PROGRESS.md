# W25b progress: gripper (a′) CAD, the parallel jaw behind PIP_GRIPPER

Base commit: cf8d33d (branch worktree-agent-a57ec54d5199792ea). Brief: RND_PLAN §4 item 11; hand_study.md §5–§7.

## Done
- Read hand_study.md (all), hand_sim/, RND_PLAN §1 + §4 items 11–13, hand.py, RND_LOG loop 16, harness.md "as built".
- Geometry finding (before CAD): with a fixed servo, ONE straight rack of stroke S sweeps 2·S + mesh (≈ 226 mm for
  110 mm), and a single-turn single rack needs Ø ≥ 35 (Ø18 × π = 56.5 mm/turn is only enough with two racks, (a)).
  Plan: rack1 (a′) = fixed rack, the STS3215 + a 36T m1 pinion ride the carriage with the moving finger;
  rack2 (a) = Robonine-style symmetric, fixed servo, 18T pinion; pivot = today's jaw.

## Next
- rnd/parts/gripper_rack.py CAD (both variants), switch in params, hand.py dispatch.
- Checks, sim matrix, docs, BOM lines.

## Resume
    git log --oneline cf8d33d..HEAD
