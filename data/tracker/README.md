# Best known results from the MAPF tracker

Source: https://tracker.pathfinding.ai (Shen et al., "Tracking Progress in Multi-Agent
Path Finding", 2023). Read from the website on 2026-11-22.

One file per map. The first line lists the robot counts. Every other line is

    <scenario number> <state>/<best lower bound>/<best solution cost> ...

with one group per robot count. The scenario is the benchmark's "random" scenario file
with that number; the instance is its first *n* robots. State `C` (closed) means the best
solution is proven optimal. State `S` (solved) means a solution is known but not proven
optimal. Costs are sum of costs, the same measure as this project.

`python3 scripts/compare_tracker.py results/bench/*.csv` compares experiment results with
these values.
