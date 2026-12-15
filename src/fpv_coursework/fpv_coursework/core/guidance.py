from abc import ABC, abstractmethod

from .grid import Point
from .polyline import Polyline


class Guidance(ABC):

    @abstractmethod
    def target(self, path: Polyline, position: Point) -> Point:
        ...
