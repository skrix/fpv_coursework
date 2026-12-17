import math

from .path_follower import STOP, Velocity
from .scan import Scan
from .scan_sector import ScanSector


class ObstacleCheck:

    def __init__(self, half_width_rad: float, critical_distance_m: float) -> None:
        self._sector = ScanSector(half_width_rad)
        self._critical_distance_m = critical_distance_m

    def ahead(self, scan: Scan, yaw_rad: float, velocity: Velocity) -> bool:
        if velocity == STOP:
            return False
        map_heading_rad = math.atan2(velocity[1], velocity[0])
        body_heading_rad = map_heading_rad - yaw_rad
        return self._sector.nearest_m(scan, body_heading_rad) < self._critical_distance_m
