from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class FlightStateHandler(ABC):

    @abstractmethod
    def handle(self, node: 'MissionNode') -> None:
        pass
