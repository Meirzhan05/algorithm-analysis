"""MAPF-LNS with optional lower-bound screening (BASE, DIST, RES).

Each attempt selects k robots S and a priority order, keeps every other route
fixed, and replans S with prioritized Space-Time A*. A repair is accepted only
when it is complete, passes full validation, and strictly lowers the group's
cost. DIST skips a group when the obstacle-only bound L0 already reaches the
current group cost. RES additionally runs CERTIFY, which rejects a group only
when every robot provably has no individually cheaper route around R.
"""

from __future__ import annotations

import random
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum

from .plan import Instance, Path, is_valid, path_cost, total_cost, trim, validate
from .search import (
    Reservations,
    SearchLimits,
    Status,
    build_reservations,
    space_time_astar,
)


class Mode(str, Enum):
    BASE = "BASE"
    DIST = "DIST"
    RES = "RES"


class Certificate(Enum):
    POSSIBLE = "possible"
    UNKNOWN = "unknown"
    REJECT = "reject"


@dataclass
class Stats:
    attempts: int = 0
    dist_skips: int = 0
    certify_rejects: int = 0
    certify_unknown: int = 0
    repairs_run: int = 0
    repairs_failed: int = 0
    repairs_not_better: int = 0
    accepted: int = 0
    expansions_certify: int = 0
    expansions_repair: int = 0
    time_certify: float = 0.0
    time_repair: float = 0.0
    time_total: float = 0.0
    initial_cost: int = 0
    final_cost: int = 0
    cost_trace: list[tuple[float, int]] = field(default_factory=list)


def distance_tables(instance: Instance) -> list[list[float]]:
    """One BFS per robot from its goal: O(n|V|) time and space."""
    return [instance.grid.bfs_distances(g) for g in instance.goals]


def certify(
    instance: Instance,
    group: list[int],
    res: Reservations,
    costs: list[int],
    dist: list[list[float]],
    limits: SearchLimits,
    stats: Stats | None = None,
) -> Certificate:
    """Reservation-aware screen (Milestone 2, CERTIFY).

    For each robot, look for a route costing less than c(i) that avoids R but
    ignores the other robots in S. Robots already at their obstacle-only
    distance are skipped. Any CHEAPER or UNKNOWN answer lets repair proceed.
    """
    for i in group:
        start = instance.starts[i]
        if dist[i][start] == costs[i]:
            continue
        r = space_time_astar(
            instance.grid, start, instance.goals[i], dist[i], res,
            instance.horizon, bound=costs[i], limits=limits,
        )
        if stats is not None:
            stats.expansions_certify += r.expansions
        if r.status is Status.FOUND:      # CHEAPER
            return Certificate.POSSIBLE
        if r.status is Status.LIMIT:      # UNKNOWN
            return Certificate.UNKNOWN
        # Status.NONE: NO_SHORTER for this robot; keep checking.
    return Certificate.REJECT


def prioritized_repair(
    instance: Instance,
    order: list[int],
    res: Reservations,
    dist: list[list[float]],
    limits: SearchLimits,
    stats: Stats | None = None,
) -> dict[int, Path] | None:
    """Plan the group one robot at a time; None if any search fails."""
    res = res.copy()
    new_paths: dict[int, Path] = {}
    for i in order:
        r = space_time_astar(
            instance.grid, instance.starts[i], instance.goals[i], dist[i], res,
            instance.horizon, limits=limits,
        )
        if stats is not None:
            stats.expansions_repair += r.expansions
        if r.status is not Status.FOUND:
            return None
        new_paths[i] = r.path
        res.add_path(r.path)
    return new_paths


def run_lns(
    instance: Instance,
    initial_paths: list[Path],
    *,
    mode: Mode | str = Mode.BASE,
    group_size: int = 4,
    max_attempts: int = 1000,
    time_limit: float | None = None,
    search_expansion_limit: int | None = None,
    certify_expansion_limit: int | None = None,
    seed: int = 0,
    on_event: Callable[[dict], None] | None = None,
) -> tuple[list[Path], Stats]:
    """Improve ``initial_paths`` (P0); returns the final plan and statistics.

    If ``on_event`` is given, it is called once per attempt with a dict that
    describes the attempt: ``attempt``, ``time``, ``group`` (priority order),
    ``old_cost``, ``lower_bound`` (L0), ``outcome`` (``dist_skip``,
    ``certify_reject``, ``repair_failed``, ``not_better`` or ``accepted``),
    ``total_cost`` after the attempt, and for repairs ``new_cost`` and, when
    accepted, ``new_paths``. It is for tracing and visualisation only; timed
    experiments should leave it unset.
    """
    mode = Mode(mode)
    instance.check_inputs()
    errors = validate(instance, initial_paths)
    if errors:
        raise ValueError("initial plan P0 is invalid: " + "; ".join(errors[:3]))
    n = instance.num_agents
    if not 1 <= group_size <= n:
        raise ValueError("group size k must satisfy 1 <= k <= n")

    t0 = time.perf_counter()
    deadline = None if time_limit is None else t0 + time_limit
    rng = random.Random(seed)
    goals = instance.goals
    paths = [trim(list(p), g) for p, g in zip(initial_paths, goals)]
    costs = [path_cost(p, g) for p, g in zip(paths, goals)]
    dist = distance_tables(instance)
    repair_limits = SearchLimits(search_expansion_limit, deadline)
    certify_limits = SearchLimits(certify_expansion_limit, deadline)

    stats = Stats(initial_cost=sum(costs))
    stats.cost_trace.append((0.0, stats.initial_cost))

    def emit(outcome: str, group: list[int], old: int, lower: float, **extra) -> None:
        if on_event is not None:
            on_event({
                "attempt": stats.attempts, "time": time.perf_counter() - t0,
                "group": list(group), "old_cost": old, "lower_bound": lower,
                "outcome": outcome, "total_cost": sum(costs), **extra,
            })

    for _ in range(max_attempts):
        if deadline is not None and time.perf_counter() >= deadline:
            break
        stats.attempts += 1
        group = rng.sample(range(n), group_size)  # sample order = priority order
        old = sum(costs[i] for i in group)
        lower = sum(dist[i][instance.starts[i]] for i in group)  # L0(S)

        if mode is not Mode.BASE and lower >= old:
            stats.dist_skips += 1
            emit("dist_skip", group, old, lower)
            continue

        res = build_reservations(paths, set(group), instance.horizon)

        if mode is Mode.RES:
            tc = time.perf_counter()
            cert = certify(instance, group, res, costs, dist, certify_limits, stats)
            stats.time_certify += time.perf_counter() - tc
            if cert is Certificate.REJECT:
                stats.certify_rejects += 1
                emit("certify_reject", group, old, lower)
                continue
            if cert is Certificate.UNKNOWN:
                stats.certify_unknown += 1

        tr = time.perf_counter()
        stats.repairs_run += 1
        new_paths = prioritized_repair(instance, group, res, dist, repair_limits, stats)
        stats.time_repair += time.perf_counter() - tr
        if new_paths is None:
            stats.repairs_failed += 1
            emit("repair_failed", group, old, lower)
            continue

        new_cost = sum(path_cost(p, goals[i]) for i, p in new_paths.items())
        if new_cost >= old:
            stats.repairs_not_better += 1
            emit("not_better", group, old, lower, new_cost=new_cost)
            continue
        candidate = list(paths)
        for i, p in new_paths.items():
            candidate[i] = p
        if not is_valid(instance, candidate):
            # Should never happen; full validation guards the loop invariant.
            raise AssertionError("repair produced an invalid plan")
        paths = candidate
        for i, p in new_paths.items():
            costs[i] = path_cost(p, goals[i])
        stats.accepted += 1
        stats.cost_trace.append((time.perf_counter() - t0, sum(costs)))
        emit("accepted", group, old, lower, new_cost=new_cost, new_paths=new_paths)

    stats.time_total = time.perf_counter() - t0
    stats.final_cost = total_cost(paths, goals)
    return paths, stats


def prioritized_initial_plan(
    instance: Instance, seed: int = 0, attempts: int = 20
) -> list[Path] | None:
    """Build a valid P0 by one-shot prioritized planning in random orders.

    Finding P0 is outside the algorithm's guarantees; this is a helper for
    experiments. Returns None if no tried order succeeds.
    """
    rng = random.Random(seed)
    dist = distance_tables(instance)
    order = list(range(instance.num_agents))
    for _ in range(attempts):
        rng.shuffle(order)
        res = Reservations(instance.horizon)
        # Robots not yet planned still sit on their starts at t = 0.
        for j in order:
            res.vertex.add((instance.starts[j], 0))
        paths: list[Path | None] = [None] * instance.num_agents
        ok = True
        for i in order:
            res.vertex.discard((instance.starts[i], 0))
            r = space_time_astar(
                instance.grid, instance.starts[i], instance.goals[i], dist[i], res,
                instance.horizon,
            )
            if r.status is not Status.FOUND:
                ok = False
                break
            paths[i] = r.path
            res.add_path(r.path)
        if ok and is_valid(instance, paths):
            return paths
    return None
