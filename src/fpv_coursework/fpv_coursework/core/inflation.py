from abc import ABC, abstractmethod

from .grid import Grid


class Inflation(ABC):

    @abstractmethod
    def apply(self, grid: Grid) -> Grid:
        ...
