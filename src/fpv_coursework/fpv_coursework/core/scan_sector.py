import math

from .scan import Scan


class ScanSector:

    def __init__(self, half_width_rad: float) -> None:
        self._half_width_rad = half_width_rad

    def nearest_m(self, scan: Scan, heading_rad: float) -> float:
        ranges_m = (range_m for angle_rad, range_m in scan.readings()
                    if self._covers(angle_rad - heading_rad))
        return min(ranges_m, default=math.inf)

    def _covers(self, offset_rad: float) -> bool:
        wrapped_rad = math.atan2(math.sin(offset_rad), math.cos(offset_rad))
        return abs(wrapped_rad) <= self._half_width_rad
