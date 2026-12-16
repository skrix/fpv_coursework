from .circle import Circle
from .grid import Cell, Grid, Point
from .snap import Snap


class NearestFree(Snap):

    def __init__(self, max_radius_m: float) -> None:
        self._max_radius_m = max_radius_m

    def cell(self, grid: Grid, point: Point) -> Cell | None:
        row, col = grid.world_to_cell(*point)
        circle = Circle(grid.cells_within(self._max_radius_m))
        for d_row, d_col in circle.offsets_by_distance():
            candidate = (row + d_row, col + d_col)
            if grid.is_free(candidate):
                return candidate
        return None
