"""Small synthetic maps and instances for tests and pilot experiments."""

from __future__ import annotations

import random

from .grid import INF, Grid


def random_grid(width: int, height: int, obstacle_prob: float, seed: int = 0) -> Grid:
    rng = random.Random(seed)
    rows = [
        "".join("@" if rng.random() < obstacle_prob else "." for _ in range(width))
        for _ in range(height)
    ]
    return Grid(rows)


def bottleneck_grid(room_w: int, room_h: int, corridor_len: int, corridor_width: int) -> Grid:
    """Two open rooms joined by a horizontal corridor of the given width."""
    if not 1 <= corridor_width <= room_h:
        raise ValueError("corridor width must be between 1 and the room height")
    top = (room_h - corridor_width) // 2
    rows = []
    for y in range(room_h):
        in_corridor = top <= y < top + corridor_width
        mid = ("." if in_corridor else "@") * corridor_len
        rows.append("." * room_w + mid + "." * room_w)
    return Grid(rows)


def largest_component(grid: Grid) -> list[int]:
    seen = [False] * grid.num_cells
    best: list[int] = []
    for s in range(grid.num_cells):
        if grid.is_free(s) and not seen[s]:
            dist = grid.bfs_distances(s)
            comp = [v for v, d in enumerate(dist) if d != INF]
            for v in comp:
                seen[v] = True
            if len(comp) > len(best):
                best = comp
    return best


def random_starts_goals(grid: Grid, n: int, seed: int = 0, cells: list[int] | None = None):
    """Distinct starts and distinct goals inside one connected component."""
    rng = random.Random(seed)
    cells = cells if cells is not None else largest_component(grid)
    if len(cells) < n:
        raise ValueError("not enough free cells for that many robots")
    return tuple(rng.sample(cells, n)), tuple(rng.sample(cells, n))


def side_to_side(grid: Grid, n: int, seed: int = 0, room_w: int | None = None,
                 cells: list[int] | None = None):
    """Starts in the left part and goals in the right part (forces traffic).

    If ``cells`` is given, only those cells may be used (for example one
    connected component).
    """
    rng = random.Random(seed)
    room_w = room_w or grid.width // 3
    pool = cells if cells is not None else [v for v in range(grid.num_cells) if grid.is_free(v)]
    left = [v for v in pool if grid.xy(v)[0] < room_w]
    right = [v for v in pool if grid.xy(v)[0] >= grid.width - room_w]
    if len(left) < n or len(right) < n:
        raise ValueError("not enough free cells on each side for that many robots")
    return tuple(rng.sample(left, n)), tuple(rng.sample(right, n))
