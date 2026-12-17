import math

from .grid import Cell, Grid

SAMPLES_PER_CELL = 4


class LineOfSight:

    @staticmethod
    def clear(grid: Grid, start: Cell, end: Cell) -> bool:
        x0, y0 = grid.cell_to_world(start)
        x1, y1 = grid.cell_to_world(end)
        samples = max(1, math.ceil(math.dist(start, end) * SAMPLES_PER_CELL))
        for index in range(samples + 1):
            fraction = index / samples
            x, y = x0 + fraction * (x1 - x0), y0 + fraction * (y1 - y0)
            if not grid.is_free(grid.world_to_cell(x, y)):
                return False
        return True
