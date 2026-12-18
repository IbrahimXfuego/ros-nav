"""Build per-robot executable candidates from shared frontier paths."""

from collections.abc import Iterable
import math

from multi_robot_exploration import rank_frontiers
from multi_robot_exploration.map_geometry import MapGeometry
from multi_robot_exploration.planner import astar_to_any

from .allocation import Candidate, Point
from .fusion import AlignedMap


def candidates_for(
    robot: str,
    shared: AlignedMap,
    local: AlignedMap,
    spawn: tuple[float, float, float],
    robot_point: Point,
    blocked: Iterable[Point],
) -> list[Candidate]:
    transform = MapGeometry(*spawn, 1.0)
    c, s = math.cos(transform.yaw), math.sin(transform.yaw)
    dx, dy = robot_point[0] - transform.x, robot_point[1] - transform.y
    local_start = local.geometry.to_cell(c * dx + s * dy, -s * dx + c * dy)
    start = shared.geometry.to_cell(*robot_point)
    blocked = tuple(blocked)
    excluded = set()
    for cell in shared.grid.free_cells():
        point = shared.geometry.to_map(cell)
        if math.dist(point, robot_point) < 0.30 or any(math.dist(point, prior) < 0.32 for prior in blocked):
            excluded.add(cell)

    local_traversable = local.grid.traversable(0.14)
    if local_start not in local_traversable:
        return []
    results = []
    for frontier in rank_frontiers(
        shared.grid, start, clearance_m=0.14, max_standoff_cells=5, excluded_goals=excluded,
    ):
        horizon = min(frontier.cost, round(1.0 / shared.geometry.resolution))
        # Select the farthest short step that is also reachable in this robot's own map.
        for index in range(horizon, 0, -1):
            cell = frontier.path[index]
            if cell in excluded:
                continue
            gx, gy = shared.geometry.to_map(cell)
            offset_x, offset_y = gx - transform.x, gy - transform.y
            local_cell = local.geometry.to_cell(c * offset_x + s * offset_y, -s * offset_x + c * offset_y)
            if local_cell not in local_traversable:
                continue
            local_result = astar_to_any(local.grid, local_traversable, local_start, frozenset((local_cell,)))
            if local_result.cost is None or local_result.cost * local.geometry.resolution > 1.6:
                continue
            fx, fy = shared.geometry.to_map(frontier.path[min(index + 2, frontier.cost)])
            if index == frontier.cost:
                fx, fy = min(
                    (shared.geometry.to_map(item) for item in frontier.cells),
                    key=lambda point: math.dist((gx, gy), point),
                )
            region_points = [shared.geometry.to_map(item) for item in frontier.cells]
            region = tuple(sum(axis) / len(region_points) for axis in zip(*region_points))
            results.append(Candidate(
                robot, region, (gx, gy), local.geometry.to_map(local_cell),
                math.atan2(fy - gy, fx - gx) - transform.yaw, frontier.cost, frontier.size,
            ))
            break
    return results
