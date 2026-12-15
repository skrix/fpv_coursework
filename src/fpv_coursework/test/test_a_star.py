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
