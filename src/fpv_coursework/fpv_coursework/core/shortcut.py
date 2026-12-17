from .grid import Cell, Grid
from .line_of_sight import LineOfSight
from .smoother import Smoother


class Shortcut(Smoother):

    def __init__(self, max_passes: int) -> None:
        self._max_passes = max_passes

    def smooth(self, grid: Grid, cells: list[Cell]) -> list[Cell]:
        for _ in range(self._max_passes):
            shorter = self._pass(grid, cells)
            if shorter == cells:
                break
            cells = shorter
        return cells

    @staticmethod
    def _pass(grid: Grid, cells: list[Cell]) -> list[Cell]:
        if len(cells) < 3:
            return cells
        kept = [cells[0]]
        for index in range(1, len(cells) - 1):
            if not LineOfSight.clear(grid, kept[-1], cells[index + 1]):
                kept.append(cells[index])
        kept.append(cells[-1])
        return kept
