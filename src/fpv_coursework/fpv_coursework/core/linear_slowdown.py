from .grid import Point
from .polyline import Polyline
from .speed_profile import SpeedProfile


class LinearSlowdown(SpeedProfile):

    def __init__(self, max_speed_mps: float, gain_per_s: float) -> None:
        self._max_speed_mps = max_speed_mps
        self._gain_per_s = gain_per_s

    def speed(self, path: Polyline, position: Point) -> float:
        return min(self._max_speed_mps, self._gain_per_s * path.remaining_m(position))
