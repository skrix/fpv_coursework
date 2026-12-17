import math
from typing import Sequence

from .grid import Cell, Point

MIN_TURN_RAD = math.radians(1.0)


class PathShape:

    @staticmethod
    def transitions(cells: Sequence[Cell]) -> tuple[int, int]:
        diagonal = sum(1 for (row_a, col_a), (row_b, col_b) in zip(cells, cells[1:])
                       if row_a != row_b and col_a != col_b)
        return max(0, len(cells) - 1) - diagonal, diagonal

    @staticmethod
    def turns(points: Sequence[Point]) -> int:
        headings_rad = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(points, points[1:])]
        return sum(1 for before, after in zip(headings_rad, headings_rad[1:])
                   if PathShape._turn_rad(before, after) > MIN_TURN_RAD)

    @staticmethod
    def _turn_rad(before_rad: float, after_rad: float) -> float:
        change_rad = after_rad - before_rad
        return abs(math.atan2(math.sin(change_rad), math.cos(change_rad)))
