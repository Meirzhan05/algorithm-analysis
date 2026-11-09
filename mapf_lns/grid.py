"""Grid graph, map loading, and BFS distance tables.

Cells are integer indices ``v = y * width + x``. A robot may move to a
horizontal or vertical neighbor or wait, each taking one timestep.
"""

from __future__ import annotations

from collections import deque
from pathlib import Path

INF = float("inf")

FREE_CHARS = set(".GS")
BLOCKED_CHARS = set("@OTW")


class Grid:
    """A finite, static 4-connected grid with blocked cells."""

    def __init__(self, rows: list[str]):
        if not rows:
            raise ValueError("grid must have at least one row")
        self.height = len(rows)
        self.width = len(rows[0])
        if any(len(r) != self.width for r in rows):
            raise ValueError("all grid rows must have the same width")
        self.free = [False] * (self.width * self.height)
        for y, row in enumerate(rows):
            for x, ch in enumerate(row):
                if ch in FREE_CHARS:
                    self.free[y * self.width + x] = True
                elif ch not in BLOCKED_CHARS:
                    raise ValueError(f"unknown map character {ch!r}")
        # Precomputed adjacency lists: each free cell has at most 4 neighbors,
        # so |E| <= 2|V| and BFS runs in O(|V|).
        self._nbrs: list[tuple[int, ...]] = [()] * len(self.free)
        for v, ok in enumerate(self.free):
            if ok:
                self._nbrs[v] = tuple(self._compute_neighbors(v))

    # ----- construction helpers -------------------------------------------
    @classmethod
    def from_string(cls, text: str) -> "Grid":
        return cls([line.strip() for line in text.strip().splitlines()])

    @classmethod
    def from_movingai(cls, path: str | Path) -> "Grid":
        """Load a Moving AI ``.map`` file (header, then ``map``, then rows)."""
        lines = Path(path).read_text().splitlines()
        try:
            start = next(i for i, ln in enumerate(lines) if ln.strip() == "map") + 1
        except StopIteration as exc:
            raise ValueError(f"{path}: missing 'map' line") from exc
        header = {}
        for ln in lines[: start - 1]:
            parts = ln.split()
            if len(parts) == 2:
                header[parts[0]] = parts[1]
        rows = [ln.rstrip("\n") for ln in lines[start:] if ln.strip()]
        h, w = int(header.get("height", len(rows))), int(header.get("width", len(rows[0])))
        if len(rows) != h or any(len(r) != w for r in rows):
            raise ValueError(f"{path}: map size does not match header")
        return cls(rows)

    # ----- basic queries ---------------------------------------------------
    @property
    def num_cells(self) -> int:
        return len(self.free)

    @property
    def num_free(self) -> int:
        return sum(self.free)

    def cell(self, x: int, y: int) -> int:
        return y * self.width + x

    def xy(self, v: int) -> tuple[int, int]:
        return v % self.width, v // self.width

    def is_free(self, v: int) -> bool:
        return 0 <= v < len(self.free) and self.free[v]

    def neighbors(self, v: int) -> tuple[int, ...]:
        return self._nbrs[v]

    def _compute_neighbors(self, v: int):
        x, y = self.xy(v)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < self.width and 0 <= ny < self.height:
                u = ny * self.width + nx
                if self.free[u]:
                    yield u

    def adjacent_or_same(self, u: int, v: int) -> bool:
        return u == v or v in self._nbrs[u]

    # ----- distances -------------------------------------------------------
    def bfs_distances(self, source: int) -> list[float]:
        """Shortest move counts from ``source`` to every cell, ignoring robots.

        Because the grid is undirected, the table built from a robot's goal
        gives d(i, v) = distance from v to goal(i). Unreachable cells get INF.
        Time and space O(|V|).
        """
        dist = [INF] * len(self.free)
        if not self.is_free(source):
            raise ValueError("BFS source must be a free cell")
        dist[source] = 0
        queue = deque([source])
        while queue:
            v = queue.popleft()
            dv = dist[v] + 1
            for u in self._nbrs[v]:
                if dist[u] == INF:
                    dist[u] = dv
                    queue.append(u)
        return dist


def load_movingai_scenario(path: str | Path, grid: Grid, num_agents: int):
    """Read the first ``num_agents`` start/goal pairs from a Moving AI ``.scen``."""
    starts, goals = [], []
    for ln in Path(path).read_text().splitlines()[1:]:
        parts = ln.split("\t") if "\t" in ln else ln.split()
        if len(parts) < 8:
            continue
        sx, sy, gx, gy = map(int, parts[4:8])
        starts.append(grid.cell(sx, sy))
        goals.append(grid.cell(gx, gy))
        if len(starts) == num_agents:
            break
    if len(starts) < num_agents:
        raise ValueError(f"{path}: only {len(starts)} agents available")
    return starts, goals
