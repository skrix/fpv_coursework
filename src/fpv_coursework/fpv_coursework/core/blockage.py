from .grid import Grid, Point
from .line_of_sight import SAMPLES_PER_CELL
from .polyline import Polyline


class Blockage:

    @staticmethod
    def ahead(grid: Grid, points: list[Point], position: Point) -> bool:
        path = Polyline(points)
        step_m = grid.resolution / SAMPLES_PER_CELL
        progress_m = path.progress(position) + step_m
        while progress_m < path.length_m:
            if Blockage._blocked(grid, path.point_at(progress_m)):
                return True
            progress_m += step_m
        return Blockage._blocked(grid, path.end)

    @staticmethod
    def _blocked(grid: Grid, point: Point) -> bool:
        return not grid.is_free(grid.world_to_cell(*point))
