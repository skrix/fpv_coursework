from typing import Sequence

from .grid import Point
from .guidance import Guidance
from .polyline import Polyline
from .speed_profile import SpeedProfile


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
