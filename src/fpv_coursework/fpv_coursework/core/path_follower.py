import math
from typing import Sequence

from .grid import Point
from .guidance import Guidance
from .polyline import Polyline
from .speed_profile import SpeedProfile

Velocity = tuple[float, float]

STOP: Velocity = (0.0, 0.0)


class PathFollower:

    def __init__(self, guidance: Guidance, speed_profile: SpeedProfile) -> None:
        self._guidance = guidance
        self._speed_profile = speed_profile
        self._path: Polyline | None = None

    @property
    def has_path(self) -> bool:
        return self._path is not None

    def set_path(self, points: Sequence[Point]) -> None:
        self._path = Polyline(points) if points else None

    def clear(self) -> None:
        self._path = None

    def at_end(self, position: Point, tolerance_m: float) -> bool:
        return self._path is not None and math.dist(position, self._path.end) <= tolerance_m

    def command(self, position: Point) -> Velocity:
        if self._path is None:
            return STOP
        target = self._guidance.target(self._path, position)
        speed = self._speed_profile.speed(self._path, position)
        return self._towards(position, target, speed)

    @staticmethod
    def _towards(position: Point, target: Point, speed: float) -> Velocity:
        x, y = position
        target_x, target_y = target
        dx, dy = target_x - x, target_y - y
        distance = math.hypot(dx, dy)
        if distance == 0:
            return STOP
        return dx / distance * speed, dy / distance * speed
