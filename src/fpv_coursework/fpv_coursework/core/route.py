import math
from typing import Sequence

from .grid import Point


class Route:

    def __init__(self, targets: Sequence[Point]) -> None:
        if not targets:
            raise ValueError('route needs at least one target')
        self.targets = tuple(targets)
        self._index = 0

    @classmethod
    def from_offsets(cls, start: Point, offsets: Sequence[Point], sign: Point) -> 'Route':
        return cls([cls._target(start, offset, sign) for offset in offsets])

    @property
    def index(self) -> int:
        return self._index

    @property
    def current(self) -> Point:
        if self.done:
            raise IndexError('route is done')
        return self.targets[self._index]

    @property
    def done(self) -> bool:
        return self._index >= len(self.targets)

    def advance(self) -> None:
        self._index += 1

    def distance(self, position: Point) -> float:
        return math.dist(position, self.current)

    def reached(self, position: Point, tolerance_m: float) -> bool:
        return self.distance(position) <= tolerance_m

    @staticmethod
    def _target(start: Point, offset: Point, sign: Point) -> Point:
        x0, y0 = start
        dx, dy = offset
        sx, sy = sign
        return x0 + sx * dx, y0 + sy * dy
