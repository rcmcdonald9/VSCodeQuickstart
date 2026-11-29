## Reproduce

```
python -m rnd.tasks_sim --only fetch,floor,kitchen,shelf --var as,can66 --jobs 2 --json task_sim_batch_rigid.json
python -m rnd.tasks_sim --only basket,vacuum --jobs 2 --json task_sim_batch_bv.json
python -m rnd.tasks_sim --only towel,tshirt --json task_sim_batch_cloth.json
python -m rnd.tasks_sim --var as,d20,b_floor --trials 0 --no-dexmap --json task_sim_people.json && python -m rnd.tasks_sim.people
python -m rnd.tasks_sim.tipcheck                 # the load-box modes' tip re-check (docs/rnd/task_sim_tip.json)
python -m rnd.tasks_sim.report                   # this page from docs/rnd/task_sim.json (+ the batch files, merged)
python -m rnd.tasks_sim --only basket --var b_floor --trials 10    # one configuration, a short Monte Carlo
```

Code: `rnd/tasks_sim/robot.py` (model, the rack1 hand, IK, supervisor caps), `world.py` (furniture and objects), `runner.py`
(execution, logging), `tasks.py` (the scenarios), `people.py` (the people-near cost), `tipcheck.py`, `dexmap.py`,
`__main__.py`, `report.py`. Filmstrips: `rnd/out/tasks_sim/*.png`. Nothing in `rnd/twin.py`, `rnd/sim.py`, `rnd/hand_sim`
(imported read-only for its contact classes and prism helper), params or the CAD was changed. sw/safety.py: W25a added
the LOAD_MODES (6b.), W28b the base-stopped "basket_setdown" mode (6c.), tested in `sw/test_s1.py` test_load_modes. The
dexterity map is W23b's (dexmap.py and l_hand are unchanged; not re-run with the rack1 hand). W25a's results:
docs/rnd/task_sim_w25a.json; W23b's: docs/rnd/task_sim_w23b.json.
