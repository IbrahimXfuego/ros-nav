"""Fuse occupancy grids in a shared frame using fixed spawn alignment."""

from dataclasses import dataclass
import math

from multi_robot_exploration import OccupancyGrid
from multi_robot_exploration.map_geometry import MapGeometry


@dataclass(frozen=True)
class AlignedMap:
    grid: OccupancyGrid
    geometry: MapGeometry


def align_geometry(origin: MapGeometry, spawn: tuple[float, float, float]) -> MapGeometry:
    """Compose the map grid's origin with its robot's shared-frame spawn transform."""
    sx, sy, heading = spawn
    c, s = math.cos(heading), math.sin(heading)
    return MapGeometry(
        sx + c * origin.x - s * origin.y,
        sy + s * origin.x + c * origin.y,
        heading + origin.yaw,
        origin.resolution,
    )


def _corners(source: AlignedMap):
    geometry = source.geometry
    c, s = math.cos(geometry.yaw), math.sin(geometry.yaw)
    width = source.grid.width * geometry.resolution
    height = source.grid.height * geometry.resolution
    return [
        (geometry.x + c * x - s * y, geometry.y + s * x + c * y)
        for x, y in ((0, 0), (width, 0), (0, height), (width, height))
    ]


def fuse_maps(sources: list[AlignedMap], resolution: float = 0.1) -> AlignedMap:
    """Project known observations, with occupied cells taking priority over free."""
    if not sources or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Fusion requires source maps and a finite positive resolution")
    x_bounds, y_bounds = zip(*(point for source in sources for point in _corners(source)))
    x0, y0 = (math.floor(min(bounds) / resolution + 1e-9) for bounds in (x_bounds, y_bounds))
    x1, y1 = (math.ceil(max(bounds) / resolution - 1e-9) for bounds in (x_bounds, y_bounds))
    geometry = MapGeometry(x0 * resolution, y0 * resolution, 0.0, resolution)
    width, height = max(1, x1 - x0), max(1, y1 - y0)
    rows = [[-1] * width for _ in range(height)]

    for source in sources:
        # Sample target centres to cover coarse source cells.
        xs, ys = zip(*_corners(source))
        lower = geometry.to_cell(min(xs), min(ys))
        upper = geometry.to_cell(max(xs), max(ys))
        for y in range(max(0, lower[1]), min(height, upper[1] + 1)):
            for x in range(max(0, lower[0]), min(width, upper[0] + 1)):
                cell = source.geometry.to_cell(*geometry.to_map((x, y)))
                if source.grid.contains(cell):
                    rows[y][x] = max(rows[y][x], source.grid.occupancy(cell))

        # Forward-project source centres so a fine obstacle survives coarser resampling.
        for y, row in enumerate(source.grid.rows):
            for x, value in enumerate(row):
                if value < 0:
                    continue
                tx, ty = geometry.to_cell(*source.geometry.to_map((x, y)))
                if 0 <= tx < width and 0 <= ty < height:
                    rows[ty][tx] = max(rows[ty][tx], value)
    return AlignedMap(OccupancyGrid(rows, resolution), geometry)
