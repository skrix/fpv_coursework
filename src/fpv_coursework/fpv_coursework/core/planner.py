from .algorithm import Algorithm
from .grid import Cell, Grid


class Planner:

    def __init__(self, algorithm: Algorithm) -> None:
        self._algorithm = algorithm

    def plan(self, grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
        if not grid.is_free(start) or not grid.is_free(goal):
            return None
        return self._algorithm.search(grid, start, goal)
