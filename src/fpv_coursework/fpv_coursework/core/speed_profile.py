from abc import ABC, abstractmethod

from .grid import Point
from .polyline import Polyline


class SpeedProfile(ABC):

    @abstractmethod
    def speed(self, path: Polyline, position: Point) -> float:
        ...
