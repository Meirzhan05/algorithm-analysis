"""Reservation tables and Space-Time A*.

Space-Time A* searches states (v, t) with 0 <= t <= H. The priority is
f = t + d(i, v), where d ignores robots. Because every successor raises t by
one and changes d by at most one, f never decreases along an edge: the
heuristic is consistent, so a state is final the first time it is popped and
is never expanded again.
"""

from __future__ import annotations

import heapq
import itertools
import time
from dataclasses import dataclass, field
from enum import Enum

from .grid import INF, Grid
from .plan import Path, position


class Reservations:
    """Hash tables of reserved (cell, t) and (from, to, t) moves.

    ``last_res[cell]`` is the latest reserved time at that cell, which makes
    the "goal stays safe through H" test O(1): a robot may finish at its goal
    at time t iff ``last_res[goal] < t``.
    """

    def __init__(self, horizon: int):
        self.horizon = horizon
        self.vertex: set[tuple[int, int]] = set()
        self.edge: set[tuple[int, int, int]] = set()
        self.last_res: dict[int, int] = {}

    def add_path(self, path: Path) -> None:
        """Reserve a path through H (a finished robot keeps its goal). O(H)."""
        H = self.horizon
        for t in range(H + 1):
            v = position(path, t)
            self.vertex.add((v, t))
            if t < H:
                u = position(path, t + 1)
                if u != v:
                    self.edge.add((v, u, t))
        last: dict[int, int] = {}
        for t, v in enumerate(path):
            last[v] = t
        last[path[-1]] = H
        for v, t in last.items():
            if t > self.last_res.get(v, -1):
                self.last_res[v] = t

    def copy(self) -> "Reservations":
        r = Reservations(self.horizon)
        r.vertex = set(self.vertex)
        r.edge = set(self.edge)
        r.last_res = dict(self.last_res)
        return r

    def can_move(self, u: int, v: int, t: int) -> bool:
        """May a robot go from u at time t to v at time t + 1?"""
        if (v, t + 1) in self.vertex:
            return False
        return u == v or (v, u, t) not in self.edge

    def goal_safe_from(self, goal: int, t: int) -> bool:
        return self.last_res.get(goal, -1) < t


def build_reservations(paths: list[Path], skip: set[int], horizon: int) -> Reservations:
    """R: reservations of every robot outside the selected group. O(nH)."""
    res = Reservations(horizon)
    for i, p in enumerate(paths):
        if i not in skip:
            res.add_path(p)
    return res


class Status(Enum):
    FOUND = "found"
    NONE = "none"    # all eligible states exhausted
    LIMIT = "limit"  # expansion limit or deadline reached


@dataclass
class SearchResult:
    status: Status
    path: Path | None = None
    expansions: int = 0


@dataclass
class SearchLimits:
    max_expansions: int | None = None  # B, per search
    deadline: float | None = None      # absolute time.perf_counter() value
    _check_every: int = field(default=256, repr=False)


def space_time_astar(
    grid: Grid,
    start: int,
    goal: int,
    dist: list[float],
    res: Reservations,
    horizon: int,
    bound: int | None = None,
    limits: SearchLimits | None = None,
) -> SearchResult:
    """Find a cheapest route for one robot that avoids ``res``.

    With ``bound`` set, only states with t + d(i, v) < bound are explored, so
    FOUND means a route costing less than ``bound`` exists and NONE proves
    that none does. Without ``bound``, states with t + d(i, v) > H are pruned
    because they cannot finish by H.

    Time O(T log T) and space O(T) for T = |V|(H + 1) states; each state has
    at most 5 successors and each reservation lookup is O(1) expected.
    """
    limits = limits or SearchLimits()
    H = horizon
    cap = H if bound is None else min(H, bound - 1)  # largest allowed f
    if dist[start] > cap or (start, 0) in res.vertex:
        return SearchResult(Status.NONE)

    tie = itertools.count()
    # Heap entries: (f, -t, tiebreak, v, t). Ties prefer deeper states.
    heap = [(dist[start], 0, next(tie), start, 0)]
    parent: dict[tuple[int, int], tuple[int, int] | None] = {(start, 0): None}
    closed: set[tuple[int, int]] = set()
    expansions = 0

    while heap:
        _, _, _, v, t = heapq.heappop(heap)
        if (v, t) in closed:
            continue
        closed.add((v, t))

        if v == goal and res.goal_safe_from(goal, t):
            path = [v]
            key = parent[(v, t)]
            while key is not None:
                path.append(key[0])
                key = parent[key]
            path.reverse()
            return SearchResult(Status.FOUND, path, expansions)

        if limits.max_expansions is not None and expansions >= limits.max_expansions:
            return SearchResult(Status.LIMIT, None, expansions)
        expansions += 1
        if (
            limits.deadline is not None
            and expansions % limits._check_every == 0
            and time.perf_counter() >= limits.deadline
        ):
            return SearchResult(Status.LIMIT, None, expansions)
        if t == H:
            continue

        nt = t + 1
        for u in (v, *grid.neighbors(v)):  # wait, then moves
            du = dist[u]
            if du == INF or nt + du > cap:
                continue
            if (u, nt) in closed or not res.can_move(v, u, t):
                continue
            key = (u, nt)
            if key not in parent:
                parent[key] = (v, t)
                heapq.heappush(heap, (nt + du, -nt, next(tie), u, nt))
            # With a consistent heuristic and unit costs, every parent of
            # (u, nt) has g = t, so the first recorded parent is optimal.

    return SearchResult(Status.NONE, None, expansions)
