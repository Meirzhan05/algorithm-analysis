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
- `mapf_lns/generators.py`: random and two-room bottleneck maps
- `tests/`: the Milestone 2 worked example, validator edge cases, brute-force oracle checks
- `scripts/pilot.py`: small diagnostic comparison of the three variants
- `report/checkpoint.tex`: Algorithm Design and Complexity Checkpoint (`tectonic report/checkpoint.tex`)

## Run

```bash
python3 -m pytest -q
```

```bash
python3 scripts/pilot.py --time 1 --seeds 2 --csv results/pilot.csv
```
