"""Shared instance construction for the experiment runner and the viewer.

A map is described by a small dict ("spec") so that the same description can
come from command-line arguments or from the viewer's form:

    {"kind": "bottleneck", "room_w": 6, "room_h": 7, "corridor_len": 6, "corridor_width": 1}
    {"kind": "random", "width": 16, "height": 16, "obstacle_prob": 0.1, "map_seed": 0}
    {"kind": "movingai", "map_file": "maps/x.map", "scen_file": "maps/x.scen"}
"""

from __future__ import annotations

from .generators import (
    bottleneck_grid,
    largest_component,
    random_grid,
    random_starts_goals,
    side_to_side,
)
from .grid import Grid, load_movingai_scenario
from .plan import Instance


def make_grid(spec: dict) -> Grid:
    kind = spec.get("kind", "bottleneck")
    if kind == "bottleneck":
        return bottleneck_grid(
            int(spec.get("room_w", 6)), int(spec.get("room_h", 7)),
            int(spec.get("corridor_len", 6)), int(spec.get("corridor_width", 1)),
        )
    if kind == "random":
        return random_grid(
            int(spec.get("width", 16)), int(spec.get("height", 16)),
            float(spec.get("obstacle_prob", 0.1)), int(spec.get("map_seed", 0)),
        )
    if kind == "movingai":
        return Grid.from_movingai(spec["map_file"])
    raise ValueError(f"unknown map kind {kind!r}")


def grid_rows(grid: Grid) -> list[str]:
    """The grid as text rows ('.' free, '@' blocked)."""
    w = grid.width
    return [
        "".join("." if grid.free[y * w + x] else "@" for x in range(w))
        for y in range(grid.height)
    ]


def default_horizon(grid: Grid) -> int:
    return 4 * (grid.width + grid.height)


def make_instance(
    grid: Grid,
    n: int,
    seed: int = 0,
    *,
    placement: str = "sides",
    room_w: int | None = None,
    scen_file: str | None = None,
    horizon: int | None = None,
) -> Instance:
    """Place ``n`` robots on ``grid``.

    ``placement`` is ``"sides"`` (starts on the left, goals on the right),
    ``"random"`` (anywhere), or ``"scenario"`` (first ``n`` pairs of a Moving
    AI ``.scen`` file). The first two only use the largest connected part of
    the map, so every robot can reach its goal when robots are ignored.
    """
    if placement == "scenario":
        if not scen_file:
            raise ValueError("scenario placement needs a .scen file")
        starts, goals = load_movingai_scenario(scen_file, grid, n)
    else:
        cells = largest_component(grid)
        if placement == "sides":
            starts, goals = side_to_side(grid, n, seed, room_w=room_w, cells=cells)
        elif placement == "random":
            starts, goals = random_starts_goals(grid, n, seed, cells=cells)
        else:
            raise ValueError(f"unknown placement {placement!r}")
    inst = Instance(grid, tuple(starts), tuple(goals), horizon or default_horizon(grid))
    inst.check_inputs()
    return inst
