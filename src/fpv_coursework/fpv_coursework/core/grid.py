import math
from typing import Sequence

import numpy as np

Cell = tuple[int, int]
Point = tuple[float, float]

OCCUPIED = 100
UNKNOWN = -1
OCCUPIED_THRESHOLD = 50
CELL_ROUNDING_DIGITS = 9


class Grid:

    def __init__(self, resolution: float, width: int, height: int,
                 origin_x: float, origin_y: float, data: Sequence[int] | np.ndarray,
                 occupied_threshold: int = OCCUPIED_THRESHOLD) -> None:
        if resolution <= 0:
            raise ValueError(f'resolution must be positive, got {resolution}')
        if width <= 0 or height <= 0:
            raise ValueError(f'size must be positive, got {width}x{height}')
        values = np.asarray(data, dtype=np.int16)
        if values.size != width * height:
            raise ValueError(f'expected {width * height} cells, got {values.size}')
        self.resolution = resolution
        self.width = width
        self.height = height
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = values.reshape(height, width).copy()
        self._occupied_threshold = occupied_threshold
        self.blocked = self.data >= occupied_threshold

    def world_to_cell(self, x: float, y: float) -> Cell:
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, cell: Cell) -> tuple[float, float]:
        row, col = cell
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, cell: Cell) -> bool:
        row, col = cell
        return 0 <= row < self.height and 0 <= col < self.width

    def is_free(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and not bool(self.blocked[cell])

    def is_blocked(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and bool(self.blocked[cell])

    def is_unknown(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and self.data[cell] == UNKNOWN

    def cells_covering(self, distance_m: float) -> int:
        return max(0, math.ceil(self._cells(distance_m)))

    def cells_within(self, distance_m: float) -> int:
        return max(0, math.floor(self._cells(distance_m)))

    def extended_to(self, points: Sequence[Point], margin_m: float) -> 'Grid':
        margin = self.cells_covering(margin_m)
        rows, cols = zip(*(self.world_to_cell(x, y) for x, y in points))
        left = self._padding(-min(cols), margin)
        right = self._padding(max(cols) - self.width + 1, margin)
        bottom = self._padding(-min(rows), margin)
        top = self._padding(max(rows) - self.height + 1, margin)
        if not any((left, right, bottom, top)):
            return self
        data = np.pad(self.data, ((bottom, top), (left, right)), constant_values=UNKNOWN)
        return Grid(resolution=self.resolution, width=self.width + left + right,
                    height=self.height + bottom + top,
                    origin_x=self.origin_x - left * self.resolution,
                    origin_y=self.origin_y - bottom * self.resolution, data=data,
                    occupied_threshold=self._occupied_threshold)

    def with_blocked(self, blocked: np.ndarray) -> 'Grid':
        data = self.data.copy()
        data[blocked & ~self.blocked] = OCCUPIED
        return Grid(resolution=self.resolution, width=self.width, height=self.height,
                    origin_x=self.origin_x, origin_y=self.origin_y, data=data,
                    occupied_threshold=self._occupied_threshold)

    @staticmethod
    def _padding(cells_outside: int, margin: int) -> int:
        return cells_outside + margin if cells_outside > 0 else 0

    def _cells(self, distance_m: float) -> float:
        return round(distance_m / self.resolution, CELL_ROUNDING_DIGITS)
