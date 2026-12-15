import math
from typing import Sequence

from .grid import Point


class Polyline:

    def __init__(self, points: Sequence[Point]) -> None:
        if not points:
            raise ValueError('polyline needs at least one point')
        self.points = tuple(points)
        self._segments = list(zip(self.points, self.points[1:]))
        self._lengths_m = [0.0]
        for start, end in self._segments:
            self._lengths_m.append(self._lengths_m[-1] + math.dist(start, end))

    @property
    def end(self) -> Point:
        return self.points[-1]

    @property
    def length_m(self) -> float:
        return self._lengths_m[-1]

    def point_at(self, progress_m: float) -> Point:
        progress_m = max(0.0, progress_m)
        for index, (start, end) in enumerate(self._segments):
            if progress_m <= self._lengths_m[index + 1]:
                return self._point_between(start, end, self._fraction(index, progress_m))
        return self.end

    def _fraction(self, index: int, progress_m: float) -> float:
        length_m = self._segment_length_m(index)
        return (progress_m - self._lengths_m[index]) / length_m if length_m else 0.0

    def _segment_length_m(self, index: int) -> float:
        return self._lengths_m[index + 1] - self._lengths_m[index]

    @staticmethod
    def _point_between(start: Point, end: Point, fraction: float) -> Point:
        x0, y0 = start
        x1, y1 = end
        return x0 + fraction * (x1 - x0), y0 + fraction * (y1 - y0)
