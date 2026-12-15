from .algorithm import Algorithm
from .grid import Cell, Grid, Point


class Planner:

    def __init__(self, algorithm: Algorithm) -> None:
        self._algorithm = algorithm

    def plan(self, grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
        if not grid.is_free(start) or not grid.is_free(goal):
            return None
        return self._algorithm.search(grid, start, goal)

    def plan_route(self, grid: Grid, start: Point, target: Point) -> list[Point] | None:
        cells = self.plan(grid, grid.world_to_cell(*start), grid.world_to_cell(*target))
        if cells is None:
            return None
        middle = [grid.cell_to_world(cell) for cell in cells[1:-1]]
        return [start, *middle, target]
