import math
from typing import Iterator

from .scan import Scan


class ScanCorridor:

    def __init__(self, half_width_m: float) -> None:
        self._half_width_m = half_width_m

    def nearest_m(self, scan: Scan, heading_rad: float) -> float:
        distances_m = (forward_m for forward_m, side_m in self._along(scan, heading_rad)
                       if forward_m > 0.0 and abs(side_m) <= self._half_width_m)
        return min(distances_m, default=math.inf)

    @staticmethod
    def _along(scan: Scan, heading_rad: float) -> Iterator[tuple[float, float]]:
        for angle_rad, range_m in scan.readings():
            offset_rad = angle_rad - heading_rad
            yield range_m * math.cos(offset_rad), range_m * math.sin(offset_rad)
