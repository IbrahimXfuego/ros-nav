"""Four-connected A* with unit step costs and Manhattan distance."""

from dataclasses import dataclass
from heapq import heappop, heappush

from .grid import Cell, OccupancyGrid


@dataclass(frozen=True)
class PathResult:
    """The path includes both endpoints. An unreachable goal has no path or cost."""

    path: tuple[Cell, ...]
    cost: int | None


def astar(grid: OccupancyGrid, start: Cell, goal: Cell, *, clearance_m: float = 0.0) -> PathResult:
    """Plan through free cells with sufficient footprint clearance."""
    traversable = grid.traversable(clearance_m)
    if not grid.contains(start) or not grid.contains(goal):
        return PathResult((), None)
    return astar_to_any(grid, traversable, start, frozenset((goal,)))


def astar_to_any(
    grid: OccupancyGrid,
    traversable: frozenset[Cell],
    start: Cell,
    goals: frozenset[Cell],
) -> PathResult:
    """Find the shortest path to any of the admissible endpoints."""

    goals = goals & traversable
    if start not in traversable or not goals:
        return PathResult((), None)

    def heuristic(cell: Cell) -> int:
        x, y = cell
        return min(abs(x - gx) + abs(y - gy) for gx, gy in goals)

    queue = [(heuristic(start), 0, start)]
    costs = {start: 0}
    parents = {}
    while queue:
        _, cost, cell = heappop(queue)
        if cost != costs[cell]:
            continue
        if cell in goals:
            path = [cell]
            while path[-1] != start:
                path.append(parents[path[-1]])
            return PathResult(tuple(reversed(path)), cost)

        next_cost = cost + 1
        for neighbor in grid.neighbors(cell):
            if neighbor in traversable and (neighbor not in costs or next_cost < costs[neighbor]):
                costs[neighbor] = next_cost
                parents[neighbor] = cell
                heappush(queue, (next_cost + heuristic(neighbor), next_cost, neighbor))
    return PathResult((), None)
