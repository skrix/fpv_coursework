import numpy as np

from .circle import Circle
from .grid import Cell, Grid
from .inflation import Inflation


class CircleInflation(Inflation):

    def __init__(self, radius_m: float) -> None:
        self._radius_m = radius_m

    def apply(self, grid: Grid) -> Grid:
        return grid.with_blocked(self._grow(grid.blocked, grid.cells_covering(self._radius_m)))

    @classmethod
    def _grow(cls, blocked: np.ndarray, radius_cells: int) -> np.ndarray:
        padded = np.pad(blocked, radius_cells)
        grown = np.zeros_like(blocked)
        for offset in Circle(radius_cells).offsets():
            grown |= cls._shifted(padded, offset, radius_cells, blocked.shape)
        return grown

    @staticmethod
    def _shifted(padded: np.ndarray, offset: Cell, radius_cells: int,
                 shape: tuple[int, int]) -> np.ndarray:
        d_row, d_col = offset
        height, width = shape
        row, col = radius_cells + d_row, radius_cells + d_col
        return padded[row:row + height, col:col + width]
