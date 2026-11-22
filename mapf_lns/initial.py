"""Initial plans P0 for experiments.

Finding P0 is outside the algorithm's guarantees. Two helpers are available:

* ``prioritized_initial_plan`` (in ``lns.py``): plans robots one at a time
  with Space-Time A*. It gives short routes but fails on crowded maps, because
  a robot that has parked on its goal can block every later robot.
* ``pibt_initial_plan`` (here): PIBT, Priority Inheritance with Backtracking
  [Okumura et al. 2022, "Priority inheritance with backtracking for iterative
  multi-agent path finding", Artificial Intelligence 310]. All robots move one
  step at a time. A robot that wants an occupied cell pushes the occupant
  away, and a robot that sits on its goal has low priority, so it yields.
  It works on crowded maps but its routes are longer.

``initial_plan`` tries the first helper and falls back to the second.
"""

from __future__ import annotations

import random
import sys

from .lns import distance_tables, prioritized_initial_plan
from .grid import INF
from .plan import Instance, Path, is_valid, trim

METHODS = ("auto", "pp", "pibt")


def _pibt_once(instance: Instance, dist: list[list[float]], rng: random.Random) -> list[Path] | None:
    grid, goals, n = instance.grid, instance.goals, instance.num_agents
    pos = list(instance.starts)
    paths: list[Path] = [[s] for s in pos]
    tie = [rng.random() for _ in range(n)]   # fixed, distinct tie-breakers in [0, 1)
    waited = [0] * n                         # steps since the robot last stood on its goal

    for _ in range(instance.horizon):
        if all(pos[i] == goals[i] for i in range(n)):
            break
        for i in range(n):
            waited[i] = 0 if pos[i] == goals[i] else waited[i] + 1
        now = {pos[i]: i for i in range(n)}
        nxt: list[int | None] = [None] * n
        taken: dict[int, int] = {}

        def move(i: int, pusher: int | None) -> bool:
            """Give robot i a next cell; False if it has to stay where it is."""
            here = pos[i]
            options = [*grid.neighbors(here), here]
            # Closest to the goal first; prefer cells that are empty now.
            options.sort(key=lambda v: (dist[i][v], v in now and v != here, rng.random()))
            for v in options:
                if v in taken:
                    continue
                if pusher is not None and v == pos[pusher]:
                    continue                 # would swap places with the pusher
                taken[v] = i
                nxt[i] = v
                j = now.get(v)
                if j is not None and j != i and nxt[j] is None and not move(j, i):
                    continue                 # j could not get out of the way and now holds v
                return True
            taken[here] = i
            nxt[i] = here
            return False

        for i in sorted(range(n), key=lambda i: -(waited[i] + tie[i])):
            if nxt[i] is None:
                move(i, None)
        pos = nxt  # type: ignore[assignment]
        for i in range(n):
            paths[i].append(pos[i])

    if any(pos[i] != goals[i] for i in range(n)):
        return None
    return [trim(p, g) for p, g in zip(paths, goals)]


def pibt_initial_plan(instance: Instance, seed: int = 0, attempts: int = 10) -> list[Path] | None:
    """Build a valid P0 with PIBT; None if no attempt finishes within H.

    One timestep costs O(n log n) for the priority order plus O(1) work per
    examined cell, so one attempt takes O(H n log n) time on a grid.
    """
    instance.check_inputs()
    dist = distance_tables(instance)
    if any(dist[i][s] == INF for i, s in enumerate(instance.starts)):
        return None
    sys.setrecursionlimit(max(sys.getrecursionlimit(), 4 * instance.num_agents + 1000))
    for attempt in range(attempts):
        paths = _pibt_once(instance, dist, random.Random(f"pibt-{seed}-{attempt}"))
        if paths is not None and is_valid(instance, paths):
            return paths
    return None


def initial_plan(
    instance: Instance, seed: int = 0, method: str = "auto"
) -> tuple[list[Path], str] | None:
    """Return ``(P0, method used)`` or None.

    ``method`` is ``"pp"`` (prioritized planning only), ``"pibt"`` (PIBT only)
    or ``"auto"`` (prioritized planning, then PIBT if that fails).
    """
    if method not in METHODS:
        raise ValueError(f"unknown initial-plan method {method!r}")
    if method in ("auto", "pp"):
        paths = prioritized_initial_plan(instance, seed)
        if paths is not None:
            return paths, "pp"
    if method in ("auto", "pibt"):
        paths = pibt_initial_plan(instance, seed)
        if paths is not None:
            return paths, "pibt"
    return None
