# W25c progress: pole-tool adapter, an honest evaluation

Base commit: cf8d33d (branch worktree-agent-aaab39a3231777c06)

Owner's idea (2026-11-29): a snap-on adapter that a person clips onto any household pole (mop, broom, stick vacuum,
duster) so the gripper docks into it with form closure. Owner's scope change, the same day: *"That could be a good idea
or a bad idea, don't automatically run with it."* So this is an **evaluation at concept depth** that ends in a go /
no-go / defer recommendation. No detailed CAD, no exporter, no fasteners.

Files (mine only): rnd/tool_sim/ (concept geometry, load calc, sim; imports rnd/hand_sim read-only),
docs/rnd/pole_adapter.md + .json + figures. rnd/parts/pole_adapter.py is **not** created unless the evaluation says go.

## Done
- Read hand_study.md (§4 vacuum, §5), task_sim.md (vacuum), RND_PLAN §1, rnd/hand_sim.

## Next
1. Pole-size survey (web, cited).
2. Concept: interface spec, adapter concept, quasi-static load calc (rnd/tool_sim/concept.py).
3. Sim (rnd/tool_sim/sim.py): vacuum / mop / broom: friction (a′) vs rigid hold vs adapter, posture variants, docking.
4. Report docs/rnd/pole_adapter.md with the recommendation.
5. `python -m rnd.check --since cf8d33d`.

## Resume
```
cd <worktree>; git log --oneline cf8d33d..HEAD
python -m rnd.tool_sim.concept          # load calc → docs/rnd/pole_adapter.json (concept section)
python -m rnd.tool_sim.sim --n 50       # sim (resumable log in rnd/out/tool_sim/)
python -m rnd.tool_sim.report           # docs/rnd/pole_adapter.md
```
