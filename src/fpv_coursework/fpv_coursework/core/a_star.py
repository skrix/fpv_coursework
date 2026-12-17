import heapq
import itertools
import math
from typing import Iterator

from .algorithm import Algorithm
from .grid import Cell, Grid

STRAIGHT_COST = 1.0
DIAGONAL_COST = math.sqrt(2.0)
# (d_row, d_col) = (dy, dx); the same layout in map directions:
#   -x -y     -y       +x -y
#   -x        cell     +x
#   -x +y     +y       +x +y
MOVES = (
    (-1, -1), (-1, 0), (-1, 1),
    (0, -1),           (0, 1),
    (1, -1),  (1, 0),  (1, 1),
)


class AStar(Algorithm):

    def __init__(self, weight: float = 1.0, unknown_cost: float = 1.0) -> None:
        if weight < 0.0:
            raise ValueError(f'weight must be non-negative, got {weight}')
        if unknown_cost < 1.0:
            raise ValueError(f'unknown_cost must be at least 1, got {unknown_cost}')
        self._weight = weight
        self._unknown_cost = unknown_cost
        self._goal: Cell = (0, 0)
        self._frontier: list[tuple[float, int, Cell]] = []
        self._best_cost: dict[Cell, float] = {}
        self._came_from: dict[Cell, Cell] = {}
        self._closed: set[Cell] = set()
        self._tie_breaker = itertools.count()

    def search(self, grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
        self._start_search(start, goal)
        while self._frontier:
            cell = heapq.heappop(self._frontier)[-1]
            if cell == goal:
                return self._trace_back()
            self._expand(grid, cell)
        return None

    @property
    def expanded(self) -> int:
        return len(self._closed)

    def _start_search(self, start: Cell, goal: Cell) -> None:
        self._goal = goal
        self._frontier = []
        self._best_cost = {start: 0.0}
        self._came_from = {}
        self._closed = set()
        self._push(start, 0.0)

    def _expand(self, grid: Grid, cell: Cell) -> None:
        if cell in self._closed:
            return
        self._closed.add(cell)
        for neighbour, step_cost in self._neighbours(grid, cell):
            self._relax(cell, neighbour, self._best_cost[cell] + step_cost)

    def _relax(self, cell: Cell, neighbour: Cell, cost: float) -> None:
        if cost < self._best_cost.get(neighbour, math.inf):
            self._best_cost[neighbour] = cost
            self._came_from[neighbour] = cell
            self._push(neighbour, cost)

    def _push(self, cell: Cell, cost: float) -> None:
        priority = cost + self._weight * self._octile_distance(cell, self._goal)
        heapq.heappush(self._frontier, (priority, next(self._tie_breaker), cell))

    def _neighbours(self, grid: Grid, cell: Cell) -> Iterator[tuple[Cell, float]]:
        row, col = cell
        for d_row, d_col in MOVES:
            neighbour = (row + d_row, col + d_col)
            if grid.is_free(neighbour) and self._corners_free(grid, cell, d_row, d_col):
                yield neighbour, self._step_cost(d_row, d_col) * self._cell_cost(grid, neighbour)

    @staticmethod
    def _corners_free(grid: Grid, cell: Cell, d_row: int, d_col: int) -> bool:
        if not (d_row and d_col):
            return True
        row, col = cell
        return grid.is_free((row + d_row, col)) and grid.is_free((row, col + d_col))

    def _cell_cost(self, grid: Grid, cell: Cell) -> float:
        return self._unknown_cost if grid.is_unknown(cell) else 1.0

    @staticmethod
    def _step_cost(d_row: int, d_col: int) -> float:
        return DIAGONAL_COST if d_row and d_col else STRAIGHT_COST

    @staticmethod
    def _octile_distance(cell: Cell, goal: Cell) -> float:
        d_row, d_col = abs(goal[0] - cell[0]), abs(goal[1] - cell[1])
        straight, diagonal = abs(d_row - d_col), min(d_row, d_col)
        return STRAIGHT_COST * straight + DIAGONAL_COST * diagonal

    def _trace_back(self) -> list[Cell]:
        cell = self._goal
        path = [cell]
        while cell in self._came_from:
            cell = self._came_from[cell]
            path.append(cell)
        path.reverse()
        return path
