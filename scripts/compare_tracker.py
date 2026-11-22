#!/usr/bin/env python3
"""Compare final costs with the best known costs from the MAPF tracker.

Usage
-----
    python3 scripts/compare_tracker.py results/bench/*.csv

Reads result CSV files written by ``scripts/run_experiments.py`` for Moving AI maps and
the files in ``data/tracker`` (see the README there). For every run it computes

    gap = 100 * (cost - best known cost) / best known cost

for the first plan and for the final plan. The best known cost is the lowest cost that
any published solver has reported for exactly that instance, with no time limit. For
"closed" instances it is the proven optimum. A run uses scenario file ``seed + 1``.
"""

from __future__ import annotations

import csv
import statistics
import sys
from collections import defaultdict
from pathlib import Path

TRACKER = Path(__file__).resolve().parents[1] / "data" / "tracker"


def load_tracker(map_name: str) -> dict[tuple[int, int], tuple[str, float, float]]:
    """Return {(scenario number, n): (state, lower bound, best cost)} for one map."""
    lines = (TRACKER / f"{map_name}.txt").read_text().splitlines()
    ns = [int(x) for x in lines[0].split(":")[1].split()]
    table = {}
    for line in lines[1:]:
        parts = line.split()
        for n, cell in zip(ns, parts[1:]):
            state, bound, best = cell.split("/")
            table[(int(parts[0]), n)] = (state, float(bound), float(best))
    return table


def main(paths: list[str]) -> int:
    groups: dict[tuple, list[tuple]] = defaultdict(list)
    below = 0
    for path in paths:
        rows = list(csv.DictReader(open(path)))
        if not rows:
            continue
        try:
            tracker = load_tracker(rows[0]["map"])
        except FileNotFoundError:
            print(f"{path}: no tracker data for map {rows[0]['map']}, skipped")
            continue
        for r in rows:
            entry = tracker.get((int(r["seed"]) + 1, int(r["n"])))
            if entry is None:
                continue
            state, _, best = entry
            first, final = float(r["initial"]), float(r["final"])
            below += final < best
            groups[(r["map"], int(r["n"]), r["mode"])].append(
                (100 * (first - best) / best, 100 * (final - best) / best,
                 state == "C", final == best))
    if below:
        print(f"WARNING: {below} runs are below the best known cost. Check the instance "
              "definition before trusting this comparison.")
    print("Gap = % above the best known cost. 'optimal' = share of instances whose best "
          "known cost is proven optimal. 'matched' = runs that reached the best known cost.\n")
    print(f"{'map':24} {'n':>3} {'mode':>4} {'runs':>4} {'first plan':>10} {'final':>7} "
          f"{'worst':>7} {'optimal':>8} {'matched':>8}")
    for (map_, n, mode), v in sorted(groups.items()):
        print(f"{map_:24} {n:>3} {mode:>4} {len(v):>4} "
              f"{statistics.fmean(x[0] for x in v):>9.1f}% {statistics.fmean(x[1] for x in v):>6.1f}% "
              f"{max(x[1] for x in v):>6.1f}% {100 * sum(x[2] for x in v) / len(v):>7.0f}% "
              f"{sum(x[3] for x in v):>8}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
