import math
from typing import Iterator, NamedTuple, Sequence


class Scan(NamedTuple):
    ranges_m: Sequence[float]
    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float

    def readings(self) -> Iterator[tuple[float, float]]:
        for index, range_m in enumerate(self.ranges_m):
            if self.range_min_m <= range_m <= self.range_max_m:
                yield self.angle_min_rad + index * self.angle_increment_rad, range_m

    def nearest_m(self) -> float:
        return min((range_m for _, range_m in self.readings()), default=math.inf)
