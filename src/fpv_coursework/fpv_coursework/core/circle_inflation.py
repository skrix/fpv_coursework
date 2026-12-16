import math

import numpy as np

from .grid import Cell, Grid
from .inflation import Inflation

CELL_ROUNDING_DIGITS = 9


class CircleInflation(Inflation):

    def __init__(self, radius_m: float) -> None:
        self._radius_m = radius_m

    def apply(self, grid: Grid) -> Grid:
        return grid.with_blocked(self._grow(grid.blocked, self._radius_cells(grid.resolution)))

    def _radius_cells(self, resolution: float) -> int:
        cells = round(self._radius_m / resolution, CELL_ROUNDING_DIGITS)
        return max(0, math.ceil(cells))

    @classmethod
    def _grow(cls, blocked: np.ndarray, radius_cells: int) -> np.ndarray:
        padded = np.pad(blocked, radius_cells)
        grown = np.zeros_like(blocked)
        for offset in cls._circle_offsets(radius_cells):
            grown |= cls._shifted(padded, offset, radius_cells, blocked.shape)
        return grown

    @staticmethod
    def _shifted(padded: np.ndarray, offset: Cell, radius_cells: int,
                 shape: tuple[int, int]) -> np.ndarray:
        d_row, d_col = offset
        height, width = shape
        row, col = radius_cells + d_row, radius_cells + d_col
        return padded[row:row + height, col:col + width]

    @staticmethod
    def _circle_offsets(radius_cells: int) -> list[Cell]:
        span = range(-radius_cells, radius_cells + 1)
        return [(d_row, d_col) for d_row in span for d_col in span
                if d_row * d_row + d_col * d_col <= radius_cells * radius_cells]
