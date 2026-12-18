"""Convert between occupancy cells and metric positions in the map frame."""

from dataclasses import dataclass
import math

from .grid import Cell


@dataclass(frozen=True)
class MapGeometry:
    x: float
    y: float
    yaw: float
    resolution: float

    def to_cell(self, x: float, y: float) -> Cell:
        dx, dy = x - self.x, y - self.y
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        return (
            math.floor((cos_yaw * dx + sin_yaw * dy) / self.resolution),
            math.floor((-sin_yaw * dx + cos_yaw * dy) / self.resolution),
        )

    def to_map(self, cell: Cell) -> tuple[float, float]:
        x, y = ((index + 0.5) * self.resolution for index in cell)
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + cos_yaw * x - sin_yaw * y, self.y + sin_yaw * x + cos_yaw * y
