# MAPF-LNS with Lower-Bound Screening

**Multi-Robot Pathfinding Under Congestion** · CSCI 311 Algorithms Analysis, Fall 2026 · Meirzhan Saparov

Large Neighborhood Search (MAPF-LNS) improves a multi-robot plan by replanning a small group of
robots at a time. Many of these replanning attempts cannot make the plan cheaper. This project
adds two cheap tests that detect such attempts *before* the expensive replanning runs, proves
that the tests never change the plan the search reaches, and measures whether they lower the
plan cost within a fixed time budget.

![The local viewer: two rooms joined by a one-cell corridor, the routes of 12 robots, and the attempts of the three variants side by side](docs/viewer.png)

## Contents

- [How it works](#how-it-works)
- [Results](#results)
- [Getting started](#getting-started)
- [Usage](#usage)
- [Project layout](#project-layout)
- [References](#references)

## How it works

Robots move on a 4-connected grid. In each time step a robot moves to a neighboring cell or
waits. Two robots may not be in the same cell at the same time or swap cells in one step. The
cost of a plan is the **sum of costs**: for each robot, the time after which it stays on its goal.

MAPF-LNS starts from any valid plan. Each attempt picks a random group of `k` robots, keeps
every other route fixed, and replans the group one robot at a time with **Space-Time A\***. The
new routes are kept only if the group's cost goes down. The three variants below differ only in
what happens before this repair:

| Variant | Test before the repair | Skips an attempt when |
|---|---|---|
| `BASE` | none | never |
| `DIST` | sum of shortest distances that ignore all other robots, `L0` | `L0` ≥ the current cost of the group |
| `RES` | `DIST`, then `CERTIFY` | a bounded A\* search around the fixed routes proves that no robot in the group can get cheaper on its own |

Both tests are **safe**: each one only skips attempts that could never be accepted, so with
the same sequence of groups every variant reaches the same plan. `CERTIFY` has an expansion
limit. When it hits the limit without an answer, the repair runs as usual.

The tests form a chain of lower bounds for the best cost a repair can reach:
`L0 ≤ L_R ≤ OPT_R ≤ current cost`, where `L_R` is the sum of the best individual costs around
the fixed routes and `OPT_R` is the best joint cost around them.

**First plans.** LNS needs a valid plan to start from. Prioritized planning gives short routes
but fails on crowded maps. PIBT [3] works on crowded maps but gives longer routes. By default
the tools try prioritized planning first and then PIBT.

## Results

All runs: 5 seconds per run, 20 seeds, PIBT first plans, `k` = 2 and 4, `CERTIFY` limit 8000.
**Removed** is the share of a run's attempts that screening skipped. **Ratio** is the number of
attempts of `RES` divided by that of `BASE` on the same instance. Both are averaged over runs.
**W–T–L** counts wins, ties and losses in final cost against `BASE` on the same instance and `k`.

| Map | Robots | Runs | `BASE` cost reduction | `DIST` removed · W–T–L | `RES` removed · ratio · W–T–L |
|---|---|---|---|---|---|
| two-room (widths 1–3) | 20–32 | 1,440 | 24.4% | 3.3% · 33–418–29 | 65.4% · 1.35 · 159–286–35 |
| random-32-32-20 | 40–80 | 342 | 12.4% | 33.5% · 68–44–2 | 93.8% · 2.21 · 83–31–0 |
| room-32-32-4 | 30–90 | 354 | 11.5% | 11.4% · 22–86–10 | 85.5% · 1.34 · 59–56–3 |
| maze-32-32-2 | 20–60 | 312 | 10.3% | 9.8% · 16–77–11 | 68.2% · 1.20 · 10–64–30 |
| warehouse-10-20-10-2-1 | 20–40 | 210 | 7.8% | 83.8% · 12–58–0 | 90.6% · – · 9–61–0 |

The warehouse instances were too easy: every robot soon reached a shortest route, after which
the screening variants skipped every group at once, so their attempts ratio there is not
meaningful.

Main findings:

- **Screening is safe in practice too.** Whenever `DIST` or `RES` made at least as many
  attempts as `BASE`, its final cost was never higher, on every map.
- **`RES` helps most on open maps with many robots.** On the random map its advantage over
  `BASE` grows with the robot count, with no losses in 114 paired comparisons.
- **`RES` can hurt on maps with long one-cell corridors.** On the maze with 40 or more robots,
  `CERTIFY` often hits its limit without an answer, and the time it spends is wasted.
- **On the two-room bottleneck maps the gain is small and shrinks with congestion.** `RES`
  made 48% more attempts than `BASE` with 20 robots but only 16% more with 32 robots, because
  the time spent in `CERTIFY` grew from 12% to 44% of the run.
- **Comparison with the best known costs.** Against the best published costs from the MAPF
  tracker [4], the final plans are about 1% above the best known cost with few robots and up
  to about 20% above it with many robots. Screening closes only a small part of this gap.

## Getting started

Requirements: **Python 3.10 or newer**. The algorithm, the experiment runner and the viewer use
only the standard library. `scripts/analyze.py` draws figures only if `matplotlib` is installed;
without it, it still writes all tables.

```bash
git clone https://github.com/Meirzhan05/algorithm-analysis.git
cd algorithm-analysis
python3 scripts/pilot.py --time 1 --seeds 2
```

## Usage

### Viewer

A local web page that runs all three variants on a map you choose and replays every attempt.

```bash
python3 scripts/viewer.py
```

Then open http://127.0.0.1:8765. Use `--port` to pick another port.

### Experiment runner

Runs `BASE`, `DIST` and `RES` on matched instances, first plans, seeds and time budgets, and
writes one CSV row per run. Use `--help` for all options.

```bash
# Two-room bottleneck maps with corridor widths 1, 2 and 3
python3 scripts/run_experiments.py --widths 1 2 3 --agents 20 24 28 32 --k 2 4 \
    --certify-limit 8000 --time 5 --seeds 20 --initial pibt --out results/main.csv
```

Use `--initial pibt` when you compare different robot counts, so every first plan is built the
same way. The CSV column `initial_method` records which method built each first plan.

### Moving AI benchmark maps

The benchmark maps are not in this repository. Download a map and its random scenarios from the
[Moving AI MAPF benchmarks](https://movingai.com/benchmarks/mapf/index.html) and unpack them
into `maps/`. In `--scen-file`, `{i}` gives every seed its own scenario file:

```bash
python3 scripts/run_experiments.py --map movingai --map-file maps/room-32-32-4.map \
    --scen-file 'maps/room-32-32-4-random-{i}.scen' --agents 30 60 90 --k 2 4 \
    --certify-limit 8000 --time 5 --seeds 20 --initial pibt --out results/bench/room-32-32-4.csv
```

### Analysis

```bash
# Paired comparisons, sign tests, bootstrap intervals, cost / lower bound, figures
python3 scripts/analyze.py results/bench/*.csv --out results/analysis

# Gap to the best known costs from the MAPF tracker (Moving AI results only)
python3 scripts/compare_tracker.py results/bench/*.csv
```

## Project layout

```
mapf_lns/
  grid.py          grid, Moving AI .map and .scen loading, BFS distances
  plan.py          instances, path costs, an independent plan validator
  search.py        reservation tables and Space-Time A*
  lns.py           CERTIFY, prioritized repair and the LNS loop
  initial.py       first plans: prioritized planning and PIBT
  generators.py    random maps and two-room bottleneck maps
  experiments.py   map and instance setup shared by the runner and the viewer
scripts/
  run_experiments.py   experiment runner (CSV output)
  analyze.py           statistics, tables and figures
  compare_tracker.py   gap to the best known benchmark costs
  pilot.py             small diagnostic comparison of the three variants
  viewer.py            local server for the viewer
viewer/index.html      the viewer page
data/tracker/          best known costs for the benchmark instances used here
```

Experiment results go to `results/` and benchmark maps to `maps/`. Git ignores both folders.

## References

1. Li, J., Chen, Z., Harabor, D., Stuckey, P. J., Koenig, S. (2021). Anytime Multi-Agent Path
   Finding via Large Neighborhood Search. *IJCAI*, 4127–4135.
2. Silver, D. (2005). Cooperative Pathfinding. *AIIDE*, 117–122.
3. Okumura, K., Machida, M., Défago, X., Tamura, Y. (2022). Priority inheritance with
   backtracking for iterative multi-agent path finding. *Artificial Intelligence*, 310, 103752.
4. Shen, B., et al. (2023). Tracking Progress in Multi-Agent Path Finding.
   [tracker.pathfinding.ai](https://tracker.pathfinding.ai)
