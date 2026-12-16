from abc import ABC, abstractmethod

from .grid import Cell, Grid, Point


class Snap(ABC):

    @abstractmethod
    def cell(self, grid: Grid, point: Point) -> Cell | None:
        ...
