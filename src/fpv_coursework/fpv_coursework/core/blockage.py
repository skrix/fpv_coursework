import math

from .grid import Grid, Point


class Blockage:

    @staticmethod
    def ahead(grid: Grid, points: list[Point], position: Point) -> bool:
        remaining = points[Blockage._nearest(points, position) + 1:]
        return any(not grid.is_free(grid.world_to_cell(*point)) for point in remaining)

    @staticmethod
    def _nearest(points: list[Point], position: Point) -> int:
        return min(range(len(points)), key=lambda index: math.dist(points[index], position))
