from abc import ABC, abstractmethod

from .grid import Cell, Grid


class Algorithm(ABC):

    @abstractmethod
    def search(self, grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
        ...
