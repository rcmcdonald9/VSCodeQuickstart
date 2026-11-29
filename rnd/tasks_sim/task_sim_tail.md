## Reproduce

```
python -m rnd.tasks_sim                          # every task + variants + Monte Carlo + dexterity map (≈ 2 h, one core)
python -m rnd.tasks_sim --only basket --trials 10
python -m rnd.tasks_sim.report                   # this page from docs/rnd/task_sim.json
```

Code: `rnd/tasks_sim/robot.py` (model, IK, supervisor caps), `world.py` (furniture and objects), `runner.py` (execution,
logging), `tasks.py` (the scenarios), `dexmap.py`, `__main__.py`, `report.py`. Filmstrips: `rnd/out/tasks_sim/*.png`.
Nothing in `rnd/twin.py`, `rnd/sim.py`, params or the CAD was changed; W25a added the LOAD_MODES to `sw/safety.py` (tested in
`sw/test_s1.py` 12b) and the tip re-check `rnd/tasks_sim/tipcheck.py`. `python -m rnd.tasks_sim --jobs 3` runs the Monte
Carlo trials on 3 cores.
