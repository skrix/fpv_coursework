import math
import random

import numpy as np

from .circle import Circle
from .grid import Grid, Point
from .inflation import Inflation
from .planner import Planner
from .polyline import Polyline


class ObstacleSpot:

    def __init__(self, planner: Planner, inflation: Inflation, radius_m: float,
                 wall_clearance_m: float, min_ahead_m: float, max_ahead_m: float,
                 step_m: float, rng: random.Random) -> None:
        if not 0.0 < min_ahead_m <= max_ahead_m:
            raise ValueError(f'expected 0 < min_ahead_m <= max_ahead_m, '
                             f'got {min_ahead_m}, {max_ahead_m}')
        if step_m <= 0.0:
            raise ValueError(f'step_m must be positive, got {step_m}')
        self._planner = planner
        self._inflation = inflation
        self._radius_m = radius_m
        self._wall_clearance_m = wall_clearance_m
        self._min_ahead_m = min_ahead_m
        self._max_ahead_m = max_ahead_m
        self._step_m = step_m
        self._rng = rng

    def pick(self, grid: Grid, path: Polyline, position: Point) -> Point | None:
        candidates = self._candidates(path, position)
        self._rng.shuffle(candidates)
        for spot in candidates:
            if self._clear_of_walls(grid, spot) and self._bypassable(grid, path, position, spot):
                return spot
        return None

    def _candidates(self, path: Polyline, position: Point) -> list[Point]:
        progress_m = path.progress(position)
        last_m = min(progress_m + self._max_ahead_m, path.length_m - self._wall_clearance_m)
        ahead = np.arange(progress_m + self._min_ahead_m, last_m, self._step_m)
        points = (path.point_at(float(distance_m)) for distance_m in ahead)
        return [point for point in points if math.dist(point, position) >= self._min_ahead_m]

    def _clear_of_walls(self, grid: Grid, spot: Point) -> bool:
        cells = self._cells_around(grid, spot, self._wall_clearance_m)
        return all(grid.in_bounds(cell) and not grid.is_blocked(cell) for cell in cells)

    def _bypassable(self, grid: Grid, path: Polyline, position: Point, spot: Point) -> bool:
        blocked = np.zeros_like(grid.blocked)
        for cell in self._cells_around(grid, spot, self._radius_m):
            if grid.in_bounds(cell):
                blocked[cell] = True
        changed = self._inflation.apply(grid.with_blocked(blocked))
        return self._planner.plan_route(changed, position, path.end) is not None

    @staticmethod
    def _cells_around(grid: Grid, spot: Point, radius_m: float) -> list[tuple[int, int]]:
        row, col = grid.world_to_cell(*spot)
        offsets = Circle(grid.cells_covering(radius_m)).offsets()
        return [(row + d_row, col + d_col) for d_row, d_col in offsets]
