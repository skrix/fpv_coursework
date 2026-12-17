from abc import ABC, abstractmethod

from .grid import Cell, Grid


class Smoother(ABC):

    @abstractmethod
    def smooth(self, grid: Grid, cells: list[Cell]) -> list[Cell]:
        ...
