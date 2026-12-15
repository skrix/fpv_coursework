from .grid import Point
from .guidance import Guidance
from .polyline import Polyline


class Carrot(Guidance):

    def __init__(self, lookahead_m: float) -> None:
        self._lookahead_m = lookahead_m

    def target(self, path: Polyline, position: Point) -> Point:
        return path.ahead_of(position, self._lookahead_m)
