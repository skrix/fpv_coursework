from .grid import Cell


class Circle:

    def __init__(self, radius_cells: int) -> None:
        self._radius_cells = radius_cells

    def offsets(self) -> list[Cell]:
        span = range(-self._radius_cells, self._radius_cells + 1)
        limit = self._radius_cells * self._radius_cells
        return [(d_row, d_col) for d_row in span for d_col in span
                if self._distance_squared((d_row, d_col)) <= limit]

    def offsets_by_distance(self) -> list[Cell]:
        return sorted(self.offsets(), key=lambda offset: (self._distance_squared(offset), offset))

    @staticmethod
    def _distance_squared(offset: Cell) -> int:
        d_row, d_col = offset
        return d_row * d_row + d_col * d_col
