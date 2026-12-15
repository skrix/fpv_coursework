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

    def progress(self, position: Point) -> float:
        _, progress_m = self._closest(position)
        return progress_m

    def ahead_of(self, position: Point, distance_m: float) -> Point:
        return self.point_at(self.progress(position) + distance_m)

    def remaining_m(self, position: Point) -> float:
        gap_m, progress_m = self._closest(position)
        return gap_m + self.length_m - progress_m

    def _closest(self, position: Point) -> tuple[float, float]:
        candidates = (self._closest_on(index, position) for index in range(len(self._segments)))
        return min(candidates, default=(math.dist(position, self.end), 0.0))

    def _closest_on(self, index: int, position: Point) -> tuple[float, float]:
        start, end = self._segments[index]
        fraction = self._closest_fraction(position, start, end)
        gap_m = math.dist(position, self._point_between(start, end, fraction))
        return gap_m, self._lengths_m[index] + fraction * self._segment_length_m(index)

    def _fraction(self, index: int, progress_m: float) -> float:
        length_m = self._segment_length_m(index)
        return (progress_m - self._lengths_m[index]) / length_m if length_m else 0.0

    def _segment_length_m(self, index: int) -> float:
        return self._lengths_m[index + 1] - self._lengths_m[index]

    @staticmethod
    def _closest_fraction(position: Point, start: Point, end: Point) -> float:
        x, y = position
        x0, y0 = start
        x1, y1 = end
        dx, dy = x1 - x0, y1 - y0
        length_squared = dx * dx + dy * dy
        if length_squared == 0:
            return 0.0
        return min(1.0, max(0.0, ((x - x0) * dx + (y - y0) * dy) / length_squared))

    @staticmethod
    def _point_between(start: Point, end: Point, fraction: float) -> Point:
        x0, y0 = start
        x1, y1 = end
        return x0 + fraction * (x1 - x0), y0 + fraction * (y1 - y0)
