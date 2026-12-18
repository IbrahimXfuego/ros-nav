"""Detect free/unknown boundaries and rank reachable exploration goals."""

from collections import deque
from collections.abc import Collection
from dataclasses import dataclass

from .grid import Cell, FREE, OccupancyGrid, UNKNOWN
from .planner import astar_to_any


@dataclass(frozen=True)
class FrontierGoal:
    cells: tuple[Cell, ...]
    goal: Cell
    path: tuple[Cell, ...]
    cost: int

    @property
    def size(self) -> int:
        return len(self.cells)

    @property
    def score(self) -> float:
        return self.size / (1 + self.cost)


def detect_frontiers(grid: OccupancyGrid) -> tuple[tuple[Cell, ...], ...]:
    """Return four-connected clusters of free cells adjacent to unknown cells."""
    remaining = {
        cell for cell in grid.free_cells()
        if any(grid.occupancy(neighbor) == UNKNOWN for neighbor in grid.neighbors(cell))
    }
    clusters = []
    for seed in sorted(remaining):
        if seed not in remaining:
            continue
        remaining.remove(seed)
        queue = [seed]
        cluster = []
        while queue:
            cell = queue.pop()
            cluster.append(cell)
            for neighbor in grid.neighbors(cell):
                if neighbor in remaining:
                    remaining.remove(neighbor)
                    queue.append(neighbor)
        clusters.append(tuple(sorted(cluster)))
    return tuple(clusters)


def _staging_cells(
    grid: OccupancyGrid,
    cluster: tuple[Cell, ...],
    traversable: frozenset[Cell],
    max_standoff_cells: int,
    excluded_goals: Collection[Cell],
) -> frozenset[Cell]:
    # Reach candidates through observed free cells without crossing an unknown gap.
    queue = deque((cell, 0) for cell in cluster)
    seen = set(cluster)
    candidates = set()
    while queue:
        cell, depth = queue.popleft()
        if cell in traversable and cell not in excluded_goals:
            candidates.add(cell)
        elif depth < max_standoff_cells:
            for neighbor in grid.neighbors(cell):
                if neighbor not in seen and grid.occupancy(neighbor) == FREE:
                    seen.add(neighbor)
                    queue.append((neighbor, depth + 1))
    return frozenset(candidates)


def rank_frontiers(
    grid: OccupancyGrid,
    start: Cell,
    *,
    clearance_m: float = 0.0,
    max_standoff_cells: int = 3,
    excluded_goals: Collection[Cell] = (),
) -> tuple[FrontierGoal, ...]:
    """Return one reachable goal per eligible cluster, ordered by size and travel cost."""
    if not isinstance(max_standoff_cells, int) or max_standoff_cells < 0:
        raise ValueError("Frontier standoff must be a nonnegative integer")
    traversable = grid.traversable(clearance_m)
    if not grid.contains(start) or start not in traversable:
        return ()

    ranked = []
    for cluster in detect_frontiers(grid):
        candidates = _staging_cells(grid, cluster, traversable, max_standoff_cells, excluded_goals)
        result = astar_to_any(grid, traversable, start, candidates)
        if result.cost is not None:
            ranked.append(FrontierGoal(cluster, result.path[-1], result.path, result.cost))
    return tuple(sorted(ranked, key=lambda item: (-item.score, item.cost, item.goal, item.cells)))
