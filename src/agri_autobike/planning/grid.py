from dataclasses import dataclass
from math import ceil, floor

import numpy as np

from agri_autobike.field.config import FieldConfig


@dataclass(frozen=True, slots=True)
class RectObstacle:
    center_x_m: float
    center_y_m: float
    width_m: float
    height_m: float


@dataclass(frozen=True, slots=True)
class OccupancyGrid:
    occupied: np.ndarray
    resolution_m: float
    width_m: float
    height_m: float

    @property
    def width_cells(self) -> int:
        return self.occupied.shape[1]

    @property
    def height_cells(self) -> int:
        return self.occupied.shape[0]

    def world_to_cell(self, x_m: float, y_m: float) -> tuple[int, int]:
        return round(x_m / self.resolution_m), round(y_m / self.resolution_m)

    def cell_to_world(self, cell: tuple[int, int]) -> tuple[float, float]:
        return cell[0] * self.resolution_m, cell[1] * self.resolution_m

    def contains(self, cell: tuple[int, int]) -> bool:
        x, y = cell
        return 0 <= x < self.width_cells and 0 <= y < self.height_cells


def build_occupancy_grid(
    field: FieldConfig,
    obstacles: tuple[RectObstacle, ...] = (),
) -> OccupancyGrid:
    cols = ceil(field.width_m / field.resolution_m) + 1
    rows = ceil(field.height_m / field.resolution_m) + 1
    occupied = np.zeros((rows, cols), dtype=np.bool_)
    radius = (field.vehicle_length_m**2 + field.vehicle_width_m**2) ** 0.5 / 2
    inflation = radius + field.clearance_m
    border_cells = ceil(inflation / field.resolution_m)
    occupied[:border_cells, :] = True
    occupied[-border_cells:, :] = True
    occupied[:, :border_cells] = True
    occupied[:, -border_cells:] = True
    for obstacle in obstacles:
        x_min = max(0, floor((obstacle.center_x_m - obstacle.width_m / 2 - inflation) / field.resolution_m))
        x_max = min(cols - 1, ceil((obstacle.center_x_m + obstacle.width_m / 2 + inflation) / field.resolution_m))
        y_min = max(0, floor((obstacle.center_y_m - obstacle.height_m / 2 - inflation) / field.resolution_m))
        y_max = min(rows - 1, ceil((obstacle.center_y_m + obstacle.height_m / 2 + inflation) / field.resolution_m))
        if x_min <= x_max and y_min <= y_max:
            occupied[y_min : y_max + 1, x_min : x_max + 1] = True
    return OccupancyGrid(occupied, field.resolution_m, field.width_m, field.height_m)
