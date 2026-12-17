from fpv_coursework.core.algorithm import Algorithm
from fpv_coursework.core.nearest_free import NearestFree
from fpv_coursework.core.plan_failure import PlanFailure
from fpv_coursework.core.planner import Planner
from fpv_coursework.core.shortcut import Shortcut
import pytest


class RecordingAlgorithm(Algorithm):
    expanded = 0

    def __init__(self, path=None) -> None:
        self.calls = []
        self.path = path

    def search(self, grid, start, goal):
        self.calls.append((grid, start, goal))
        return self.path or [start, goal]


def planner(algorithm, start_snap_m=0.0, goal_snap_m=0.0, passes=0):
    return Planner(algorithm, NearestFree(start_snap_m), NearestFree(goal_snap_m),
                   Shortcut(passes))


def test_runs_algorithm_for_free_endpoints(grid_from_rows):
    grid = grid_from_rows(['....'])
    algorithm = RecordingAlgorithm()
    assert planner(algorithm).plan(grid, (0, 0), (0, 3)) == [(0, 0), (0, 3)]
    assert algorithm.calls == [(grid, (0, 0), (0, 3))]


def test_records_expanded_cells_of_search(grid_from_rows):
    algorithm = RecordingAlgorithm()
    algorithm.expanded = 7
    path_planner = planner(algorithm)
    path_planner.plan(grid_from_rows(['....']), (0, 0), (0, 3))
    assert path_planner.expanded == 7


def test_skipped_search_expands_nothing(grid_from_rows):
    algorithm = RecordingAlgorithm()
    algorithm.expanded = 7
    path_planner = planner(algorithm)
    path_planner.plan(grid_from_rows(['.#..']), (0, 0), (0, 1))
    assert path_planner.expanded == 0


@pytest.mark.parametrize('start, goal', [
    ((0, 1), (0, 0)),
    ((0, 0), (0, 1)),
    ((0, 0), (0, 9)),
    ((-1, 0), (0, 0)),
])
def test_blocked_or_outside_endpoints_skip_search(grid_from_rows, start, goal):
    grid = grid_from_rows(['.#..'])
    algorithm = RecordingAlgorithm()
    assert planner(algorithm).plan(grid, start, goal) is None
    assert algorithm.calls == []


def test_route_keeps_exact_endpoints_between_cell_centres(grid_from_rows):
    grid = grid_from_rows(['....'])
    algorithm = RecordingAlgorithm(path=[(0, 0), (0, 1), (0, 2), (0, 3)])
    route = planner(algorithm).plan_route(grid, (0.2, 0.3), (3.7, 0.6))
    assert route == [(0.2, 0.3), (1.5, 0.5), (2.5, 0.5), (3.7, 0.6)]
    assert algorithm.calls == [(grid, (0, 0), (0, 3))]


def test_route_within_one_cell_is_start_and_target(grid_from_rows):
    grid = grid_from_rows(['..'])
    algorithm = RecordingAlgorithm(path=[(0, 0)])
    route = planner(algorithm).plan_route(grid, (0.2, 0.3), (0.8, 0.6))
    assert route == [(0.2, 0.3), (0.8, 0.6)]


def test_route_is_none_when_target_is_blocked(grid_from_rows):
    grid = grid_from_rows(['.#..'])
    assert planner(RecordingAlgorithm()).plan_route(grid, (0.5, 0.5), (1.5, 0.5)) is None


def test_blocked_start_is_snapped_but_route_starts_at_real_position(grid_from_rows):
    grid = grid_from_rows(['#...'])
    algorithm = RecordingAlgorithm()
    route = planner(algorithm, start_snap_m=1.0).plan_route(grid, (0.5, 0.5), (3.5, 0.5))
    assert algorithm.calls == [(grid, (0, 1), (0, 3))]
    assert route == [(0.5, 0.5), (3.5, 0.5)]


def test_snapped_goal_ends_route_at_snapped_cell(grid_from_rows):
    grid = grid_from_rows(['...#'])
    route = planner(RecordingAlgorithm(), goal_snap_m=1.0).plan_route(grid, (0.5, 0.5), (3.5, 0.5))
    assert route == [(0.5, 0.5), (2.5, 0.5)]


def test_route_is_none_when_snap_finds_no_cell(grid_from_rows):
    grid = grid_from_rows(['##..'])
    snapping = planner(RecordingAlgorithm(), start_snap_m=1.0)
    assert snapping.plan_route(grid, (0.5, 0.5), (3.5, 0.5)) is None


def test_algorithm_interface_is_abstract():
    with pytest.raises(TypeError):
        Algorithm()


@pytest.mark.parametrize('passes, points', [(0, 5), (1, 2)])
def test_route_is_smoothed(grid_from_rows, passes, points):
    grid = grid_from_rows(['.....'])
    algorithm = RecordingAlgorithm([(0, col) for col in range(5)])
    route = planner(algorithm, passes=passes).plan_route(grid, (0.5, 0.5), (4.5, 0.5))
    assert len(route) == points
    assert (route[0], route[-1]) == ((0.5, 0.5), (4.5, 0.5))


def test_route_reaches_target_outside_the_map(grid_from_rows):
    grid = grid_from_rows(['..'])
    route = planner(RecordingAlgorithm()).plan_route(grid, (0.5, 0.5), (4.5, 0.5))
    assert route == [(0.5, 0.5), (4.5, 0.5)]


def test_keeps_searched_cells_before_smoothing(grid_from_rows):
    grid = grid_from_rows(['.....'])
    cells = [(0, col) for col in range(5)]
    path_planner = planner(RecordingAlgorithm(cells), passes=1)
    path_planner.plan_route(grid, (0.5, 0.5), (4.5, 0.5))
    assert path_planner.searched == cells


def test_skipped_search_keeps_no_cells(grid_from_rows):
    path_planner = planner(RecordingAlgorithm())
    path_planner.plan(grid_from_rows(['.#..']), (0, 0), (0, 1))
    assert path_planner.searched == []


class FailingAlgorithm(Algorithm):
    expanded = 0

    def search(self, grid, start, goal):
        return None


@pytest.mark.parametrize('start, target, failure', [
    ((0.5, 0.5), (3.5, 0.5), PlanFailure.START_BLOCKED),
    ((3.5, 0.5), (0.5, 0.5), PlanFailure.GOAL_BLOCKED),
])
def test_route_names_the_endpoint_snap_could_not_free(grid_from_rows, start, target, failure):
    path_planner = planner(RecordingAlgorithm(), start_snap_m=1.0, goal_snap_m=1.0)
    assert path_planner.plan_route(grid_from_rows(['##..']), start, target) is None
    assert path_planner.failure is failure


@pytest.mark.parametrize('start, goal, failure', [
    ((0, 1), (0, 0), PlanFailure.START_BLOCKED),
    ((0, 0), (0, 1), PlanFailure.GOAL_BLOCKED),
])
def test_plan_names_the_blocked_endpoint(grid_from_rows, start, goal, failure):
    path_planner = planner(RecordingAlgorithm())
    path_planner.plan(grid_from_rows(['.#..']), start, goal)
    assert path_planner.failure is failure


def test_failed_search_is_no_route(grid_from_rows):
    path_planner = planner(FailingAlgorithm())
    assert path_planner.plan_route(grid_from_rows(['....']), (0.5, 0.5), (3.5, 0.5)) is None
    assert path_planner.failure is PlanFailure.NO_ROUTE


def test_found_route_clears_the_last_failure(grid_from_rows):
    grid = grid_from_rows(['.#..'])
    path_planner = planner(RecordingAlgorithm())
    path_planner.plan_route(grid, (0.5, 0.5), (1.5, 0.5))
    assert path_planner.plan_route(grid, (2.5, 0.5), (3.5, 0.5))
    assert path_planner.failure is None
