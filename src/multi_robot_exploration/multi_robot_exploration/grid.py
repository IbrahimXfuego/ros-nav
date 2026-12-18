"""Occupancy and clearance on a metric, axis-aligned cell lattice."""

from dataclasses import dataclass
import math
from numbers import Integral
from typing import Iterator, Sequence

Cell = tuple[int, int]
FREE = 0
UNKNOWN = -1


@dataclass(frozen=True)
class OccupancyGrid:
    """Rows ordered by y, with x increasing within each row."""

    rows: Sequence[Sequence[int]]
    resolution: float

    def __post_init__(self):
        rows = tuple(tuple(row) for row in self.rows)
        if not rows or not rows[0] or any(len(row) != len(rows[0]) for row in rows):
            raise ValueError("Occupancy grid must be nonempty and rectangular")
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("Resolution must be finite and positive")
        if any(not isinstance(value, Integral) or not UNKNOWN <= value <= 100
               for row in rows for value in row):
            raise ValueError("Occupancy values must be integers in [-1, 100]")
        object.__setattr__(self, "rows", rows)

    @property
    def width(self) -> int:
        return len(self.rows[0])

    @property
    def height(self) -> int:
        return len(self.rows)

    def contains(self, cell: Cell) -> bool:
        x, y = cell
        return (
            isinstance(x, Integral) and isinstance(y, Integral)
            and 0 <= x < self.width and 0 <= y < self.height
        )

    def occupancy(self, cell: Cell) -> int:
        if not self.contains(cell):
            raise IndexError(f"Cell outside occupancy grid: {cell}")
        x, y = cell
        return self.rows[y][x]

    def neighbors(self, cell: Cell) -> Iterator[Cell]:
        x, y = cell
        for neighbor in ((x - 1, y), (x, y - 1), (x, y + 1), (x + 1, y)):
            if self.contains(neighbor):
                yield neighbor

    def free_cells(self) -> Iterator[Cell]:
        for y, row in enumerate(self.rows):
            for x, value in enumerate(row):
                if value == FREE:
                    yield x, y

    def traversable(self, clearance_m: float) -> frozenset[Cell]:
        """Return free centres whose circular footprint misses all blocked squares."""
        if not math.isfinite(clearance_m) or clearance_m < 0:
            raise ValueError("Clearance must be finite and nonnegative")
        if clearance_m == 0:
            return frozenset(self.free_cells())

        # Treat contact as blocked even when the metric conversion rounds down.
        radius = clearance_m / self.resolution + 1e-12
        if radius >= min(self.width, self.height) / 2:
            return frozenset()
        # The distance to a blocked square is measured to its nearest edge or corner.
        reach = math.floor(radius + 0.5)
        offsets = [
            (dx, dy)
            for dy in range(-reach, reach + 1)
            for dx in range(-reach, reach + 1)
            if math.hypot(max(abs(dx) - 0.5, 0), max(abs(dy) - 0.5, 0)) <= radius
        ]
        return frozenset(
            (x, y) for x, y in self.free_cells()
            if radius < min(x + 0.5, y + 0.5, self.width - x - 0.5, self.height - y - 0.5)
            and all(self.rows[y + dy][x + dx] == FREE for dx, dy in offsets)
        )
