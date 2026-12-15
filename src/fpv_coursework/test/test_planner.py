from fpv_coursework.core.algorithm import Algorithm
from fpv_coursework.core.planner import Planner
import pytest


class RecordingAlgorithm(Algorithm):

    def __init__(self) -> None:
        self.calls = []

    def search(self, grid, start, goal):
        self.calls.append((grid, start, goal))
        return [start, goal]


def test_runs_algorithm_for_free_endpoints(grid_from_rows):
    grid = grid_from_rows(['....'])
    algorithm = RecordingAlgorithm()
    assert Planner(algorithm).plan(grid, (0, 0), (0, 3)) == [(0, 0), (0, 3)]
    assert algorithm.calls == [(grid, (0, 0), (0, 3))]


@pytest.mark.parametrize('start, goal', [
    ((0, 1), (0, 0)),
    ((0, 0), (0, 1)),
    ((0, 0), (0, 9)),
    ((-1, 0), (0, 0)),
])
def test_blocked_or_outside_endpoints_skip_search(grid_from_rows, start, goal):
    grid = grid_from_rows(['.#..'])
    algorithm = RecordingAlgorithm()
    assert Planner(algorithm).plan(grid, start, goal) is None
    assert algorithm.calls == []


def test_algorithm_interface_is_abstract():
    with pytest.raises(TypeError):
        Algorithm()
