import math

from fpv_coursework.core.a_star import AStar
import pytest


def path_cost(path: list[tuple[int, int]]) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def assert_valid_path(grid, path, start, goal) -> None:
    assert path[0] == start
    assert path[-1] == goal
    for cell in path:
        assert grid.is_free(cell)
    for (row_a, col_a), (row_b, col_b) in zip(path, path[1:]):
        assert max(abs(row_a - row_b), abs(col_a - col_b)) == 1


def test_straight_path(grid_from_rows):
    grid = grid_from_rows(['......'])
    path = AStar().search(grid, (0, 0), (0, 5))
    assert path == [(0, col) for col in range(6)]
    assert path_cost(path) == pytest.approx(5.0)


def test_diagonal_path(grid_from_rows):
    grid = grid_from_rows(['......'] * 6)
    path = AStar().search(grid, (0, 0), (5, 5))
    assert path == [(i, i) for i in range(6)]
    assert path_cost(path) == pytest.approx(5 * math.sqrt(2.0))


def test_open_grid_path_is_optimal(grid_from_rows):
    grid = grid_from_rows(['........'] * 4)
    path = AStar().search(grid, (0, 0), (3, 7))
    assert_valid_path(grid, path, (0, 0), (3, 7))
    assert path_cost(path) == pytest.approx(4 + 3 * math.sqrt(2.0))


def test_path_goes_around_wall(grid_from_rows):
    grid = grid_from_rows(['..#..', '..#..', '..#..', '..#..', '.....'])
    path = AStar().search(grid, (0, 0), (0, 4))
    assert_valid_path(grid, path, (0, 0), (0, 4))
    assert (4, 2) in path


def test_no_diagonal_through_obstacle_corner(grid_from_rows):
    grid = grid_from_rows(['.#', '..'])
    assert AStar().search(grid, (0, 0), (1, 1)) == [(0, 0), (1, 0), (1, 1)]


def test_no_path_between_touching_corners(grid_from_rows):
    grid = grid_from_rows(['.#', '#.'])
    assert AStar().search(grid, (0, 0), (1, 1)) is None


def test_no_path_through_full_wall(grid_from_rows):
    grid = grid_from_rows(['..#..'] * 3)
    assert AStar().search(grid, (0, 0), (0, 4)) is None


def test_start_equals_goal(grid_from_rows):
    grid = grid_from_rows(['...'])
    assert AStar().search(grid, (0, 1), (0, 1)) == [(0, 1)]


MAZE = [
    '......#...',
    '.####.#.#.',
    '.#....#.#.',
    '.#.####.#.',
    '..........',
]


@pytest.mark.parametrize('weight', [0.0, 1.0])
def test_dijkstra_and_a_star_find_the_same_optimal_cost(grid_from_rows, weight):
    grid = grid_from_rows(MAZE)
    optimal = AStar().search(grid, (0, 0), (0, 9))
    path = AStar(weight).search(grid, (0, 0), (0, 9))
    assert path_cost(path) == pytest.approx(path_cost(optimal))


def test_weighted_path_is_within_weight_of_optimal(grid_from_rows):
    grid = grid_from_rows(MAZE)
    optimal = AStar().search(grid, (0, 0), (0, 9))
    path = AStar(1.5).search(grid, (0, 0), (0, 9))
    assert_valid_path(grid, path, (0, 0), (0, 9))
    assert path_cost(path) <= 1.5 * path_cost(optimal) + 1e-9


def test_negative_weight_is_rejected():
    with pytest.raises(ValueError):
        AStar(-1.0)


def test_expanded_counts_closed_cells_of_last_search(grid_from_rows):
    grid = grid_from_rows(['......'])
    algorithm = AStar()
    algorithm.search(grid, (0, 0), (0, 5))
    assert algorithm.expanded == 5


def test_no_search_has_nothing_expanded():
    assert AStar().expanded == 0


def test_unknown_cells_are_avoided_when_they_cost_more(grid_from_rows):
    grid = grid_from_rows(['.???.', '.....'])
    path = AStar(unknown_cost=2.0).search(grid, (0, 0), (0, 4))
    assert all(not grid.is_unknown(cell) for cell in path)


def test_unknown_cells_at_normal_cost_are_crossed(grid_from_rows):
    grid = grid_from_rows(['.???.', '.....'])
    assert AStar().search(grid, (0, 0), (0, 4)) == [(0, col) for col in range(5)]


def test_rejects_unknown_cost_below_one():
    with pytest.raises(ValueError):
        AStar(unknown_cost=0.5)
