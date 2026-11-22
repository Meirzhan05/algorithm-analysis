# MAPF-LNS with Lower-Bound Screening

CSCI 311 (Algorithms Analysis, Fall 2026) project by Meirzhan Saparov:
*Multi-Robot Pathfinding Under Congestion*.

MAPF-LNS improves a valid multi-robot plan by repeatedly replanning a group of
`k` robots with prioritized Space-Time A* while the other robots keep their
routes. Three variants share the same selection, repair and validation:

| Variant | Screening before repair |
|---|---|
| `BASE` | none |
| `DIST` | skip if the sum of obstacle-only BFS distances `L0 >= current group cost` |
| `RES`  | `DIST` + `CERTIFY`: bounded per-robot A* around outside reservations; reject only if no robot can get individually cheaper |

## Layout

- `mapf_lns/grid.py`: grid, Moving AI `.map`/`.scen` loading, BFS distances
- `mapf_lns/plan.py`: instance, path cost, independent validator
- `mapf_lns/search.py`: reservation tables, Space-Time A*
- `mapf_lns/lns.py`: CERTIFY, prioritized repair, the LNS loop, a prioritized initial plan
- `mapf_lns/initial.py`: initial plans (prioritized planning, with PIBT as the method for crowded maps)
- `mapf_lns/generators.py`: random and two-room bottleneck maps
- `tests/`: the Milestone 2 worked example, validator edge cases, brute-force oracle checks
- `scripts/pilot.py`: small diagnostic comparison of the three variants
- `mapf_lns/experiments.py`: map and instance construction shared by the runner and the viewer
- `scripts/run_experiments.py`: experiment runner (matched instances, plans, seeds and time budgets; one CSV row per run)
- `scripts/viewer.py` and `viewer/index.html`: local page that replays what each variant does
- `report/checkpoint.tex`: Algorithm Design and Complexity Checkpoint (`tectonic report/checkpoint.tex`)

## Run

```bash
python3 -m pytest -q
```

```bash
python3 scripts/pilot.py --time 1 --seeds 2 --csv results/pilot.csv
```

Experiment runner (see `--help` for all options):

```bash
python3 scripts/run_experiments.py --widths 1 2 3 --agents 8 16 --k 2 4 8 --certify-limit 500 2000 --time 5 --seeds 5 --out results/tuning.csv
```

Moving AI benchmark maps are not in git. Download the map and the random scenarios from
https://movingai.com/benchmarks/mapf/index.html and unpack them into `maps/`. `{i}` in
`--scen-file` gives every seed its own scenario file:

```bash
python3 scripts/run_experiments.py --map movingai --map-file maps/room-32-32-4.map --scen-file 'maps/room-32-32-4-random-{i}.scen' --agents 30 60 90 --k 2 4 --certify-limit 8000 --time 5 --seeds 20 --initial pibt --out results/bench/room-32-32-4.csv
```

Viewer (then open http://127.0.0.1:8765):

```bash
python3 scripts/viewer.py
```

Initial plans: prioritized planning gives short routes but fails on crowded maps (24 or more
robots on the default two-room map). PIBT works on crowded maps but gives longer routes. By
default the runner and the viewer try prioritized planning first and then PIBT. The CSV column
`initial_method` records which one was used. Use `--initial pibt` to build every initial plan
the same way when you compare robot counts.
