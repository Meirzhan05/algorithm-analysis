"""Instances, path costs, and the independent plan validator.

A path is a list of cells ``path[t]`` for ``t = 0 .. len(path) - 1``. After
its last entry the robot stays at that cell, so ``position(path, t)`` repeats
the final cell for later timesteps. A robot's cost c(i) counts moves and waits
before it reaches its goal and stays there; waiting at the goal afterward is
free.

The validator below deliberately does not reuse the reservation tables used
by the planner, so it can catch planner bugs.
"""

from __future__ import annotations

from dataclasses import dataclass

from .grid import Grid

Path = list[int]


@dataclass(frozen=True)
class Instance:
    grid: Grid
    starts: tuple[int, ...]
    goals: tuple[int, ...]
    horizon: int  # H

    @property
    def num_agents(self) -> int:
        return len(self.starts)

    def check_inputs(self) -> None:
        """Reject malformed instances (preconditions from Milestone 2)."""
        n = self.num_agents
        if n < 1:
            raise ValueError("need at least one robot")
        if len(self.goals) != n:
            raise ValueError("starts and goals must have the same length")
        if len(set(self.starts)) != n or len(set(self.goals)) != n:
            raise ValueError("starts and goals must be distinct across robots")
        for v in (*self.starts, *self.goals):
            if not self.grid.is_free(v):
                raise ValueError(f"start/goal cell {v} is not traversable")
        if self.horizon < 0:
            raise ValueError("horizon must be non-negative")


def position(path: Path, t: int) -> int:
    return path[t] if t < len(path) else path[-1]


def path_cost(path: Path, goal: int) -> int:
    """c(i): first timestep after which the robot stays at its goal."""
    if path[-1] != goal:
        raise ValueError("path does not end at its goal")
    t = len(path) - 1
    while t > 0 and path[t - 1] == goal:
        t -= 1
    return t


def trim(path: Path, goal: int) -> Path:
    """Drop redundant trailing waits at the goal."""
    return path[: path_cost(path, goal) + 1]


def total_cost(paths: list[Path], goals) -> int:
    return sum(path_cost(p, g) for p, g in zip(paths, goals))


def validate(instance: Instance, paths: list[Path]) -> list[str]:
    """Return a list of violations (empty list means the plan is valid).

    Checks starts, goals, legal unit moves, completion by H, vertex
    collisions, opposite edge swaps, and goal occupancy through H.
    Time O(nH) expected (one hash map per timestep), space O(n).
    """
    errors: list[str] = []
    g, H = instance.grid, instance.horizon
    if len(paths) != instance.num_agents:
        return [f"expected {instance.num_agents} paths, got {len(paths)}"]
    for i, p in enumerate(paths):
        if not p:
            errors.append(f"robot {i}: empty path")
            continue
        if p[0] != instance.starts[i]:
            errors.append(f"robot {i}: does not start at its start")
        if p[-1] != instance.goals[i]:
            errors.append(f"robot {i}: does not end at its goal")
            continue
        if path_cost(p, instance.goals[i]) > H:
            errors.append(f"robot {i}: finishes after horizon H={H}")
        for t in range(len(p)):
            if not g.is_free(p[t]):
                errors.append(f"robot {i}: blocked cell at t={t}")
            if t > 0 and not g.adjacent_or_same(p[t - 1], p[t]):
                errors.append(f"robot {i}: illegal move at t={t}")
    if errors:
        return errors

    for t in range(H + 1):
        occupied: dict[int, int] = {}
        for i, p in enumerate(paths):
            v = position(p, t)
            if v in occupied:
                errors.append(f"vertex conflict: robots {occupied[v]} and {i} at cell {v}, t={t}")
            else:
                occupied[v] = i
        if t == H:
            break
        moves: dict[tuple[int, int], int] = {}
        for i, p in enumerate(paths):
            u, v = position(p, t), position(p, t + 1)
            if u != v:
                moves[(u, v)] = i
        for (u, v), i in moves.items():
            j = moves.get((v, u))
            if j is not None and i < j:
                errors.append(f"edge swap: robots {i} and {j} on ({u},{v}) at t={t}")
    return errors


def is_valid(instance: Instance, paths: list[Path]) -> bool:
    return not validate(instance, paths)
