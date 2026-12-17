from .algorithm import Algorithm
from .grid import Cell, Grid, Point
from .plan_failure import PlanFailure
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
        self.failure: PlanFailure | None = None

    def plan(self, grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
        self._reset()
        if not grid.is_free(start):
            return self._fail(PlanFailure.START_BLOCKED)
        if not grid.is_free(goal):
            return self._fail(PlanFailure.GOAL_BLOCKED)
        cells = self._algorithm.search(grid, start, goal)
        self.expanded = self._algorithm.expanded
        self.searched = cells or []
        if cells is None:
            return self._fail(PlanFailure.NO_ROUTE)
        return cells

    def plan_route(self, grid: Grid, start: Point, target: Point) -> list[Point] | None:
        self._reset()
        grid = grid.extended_to([start, target], self._unknown_margin_m)
        start_cell = self._start_snap.cell(grid, start)
        if start_cell is None:
            return self._fail(PlanFailure.START_BLOCKED)
        goal_cell = self._goal_snap.cell(grid, target)
        if goal_cell is None:
            return self._fail(PlanFailure.GOAL_BLOCKED)
        cells = self.plan(grid, start_cell, goal_cell)
        if cells is None:
            return None
        cells = self._smoother.smooth(grid, cells)
        middle = [grid.cell_to_world(cell) for cell in cells[1:-1]]
        return [start, *middle, self._route_end(grid, target, goal_cell)]

    def _reset(self) -> None:
        self.expanded = 0
        self.searched = []
        self.failure = None

    def _fail(self, failure: PlanFailure) -> None:
        self.failure = failure
        return None

    @staticmethod
    def _route_end(grid: Grid, target: Point, goal_cell: Cell) -> Point:
        if goal_cell == grid.world_to_cell(*target):
            return target
        return grid.cell_to_world(goal_cell)
