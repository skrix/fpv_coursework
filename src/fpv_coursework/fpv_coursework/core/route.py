from typing import Sequence

from .grid import Point


class Route:

    def __init__(self, targets: Sequence[Point]) -> None:
        if not targets:
            raise ValueError('route needs at least one target')
        self.targets = tuple(targets)

    @classmethod
    def from_offsets(cls, start: Point, offsets: Sequence[Point], sign: Point) -> 'Route':
        return cls([cls._target(start, offset, sign) for offset in offsets])

    @staticmethod
    def _target(start: Point, offset: Point, sign: Point) -> Point:
        x0, y0 = start
        dx, dy = offset
        sx, sy = sign
        return x0 + sx * dx, y0 + sy * dy
