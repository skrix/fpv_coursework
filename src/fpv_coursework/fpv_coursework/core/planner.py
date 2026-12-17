from .algorithm import Algorithm
from .grid import Cell, Grid, Point
from .smoother import Smoother
from .snap import Snap


class Planner:

    def __init__(self, algorithm: Algorithm, start_snap: Snap, goal_snap: Snap,
                 smoother: Smoother, unknown_margin_m: float = 0.0) -> None:
        self._algorithm = algorithm
        self._start_snap = start_snap
        self._goal_snap = goal_snap
        self._smoother = smoother
        self._unknown_margin_m = unknown_margin_m
        self.expanded = 0
        self.searched: list[Cell] = []

    def plan(self, grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
        self.expanded = 0
        self.searched = []
        if not grid.is_free(start) or not grid.is_free(goal):
            return None
        cells = self._algorithm.search(grid, start, goal)
        self.expanded = self._algorithm.expanded
        self.searched = cells or []
        return cells

    def plan_route(self, grid: Grid, start: Point, target: Point) -> list[Point] | None:
        self.expanded = 0
        self.searched = []
        grid = grid.extended_to([start, target], self._unknown_margin_m)
        start_cell = self._start_snap.cell(grid, start)
        goal_cell = self._goal_snap.cell(grid, target)
        if start_cell is None or goal_cell is None:
            return None
        cells = self.plan(grid, start_cell, goal_cell)
        if cells is None:
            return None
        cells = self._smoother.smooth(grid, cells)
        middle = [grid.cell_to_world(cell) for cell in cells[1:-1]]
        return [start, *middle, self._route_end(grid, target, goal_cell)]

    @staticmethod
    def _route_end(grid: Grid, target: Point, goal_cell: Cell) -> Point:
        if goal_cell == grid.world_to_cell(*target):
            return target
        return grid.cell_to_world(goal_cell)
