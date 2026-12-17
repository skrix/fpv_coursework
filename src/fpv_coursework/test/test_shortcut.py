import math

from fpv_coursework.core.a_star import AStar
from fpv_coursework.core.line_of_sight import LineOfSight
from fpv_coursework.core.shortcut import Shortcut
from fpv_coursework.core.smoother import Smoother
import pytest

MAZE = [
    '......#...',
    '.####.#.#.',
    '.#....#.#.',
    '.#.####.#.',
    '..........',
]


def length(cells):
    return sum(math.dist(a, b) for a, b in zip(cells, cells[1:]))


def maze_path(grid):
    return AStar().search(grid, (0, 0), (0, 9))


def test_straight_row_keeps_only_ends(grid_from_rows):
    grid = grid_from_rows(['.....'])
    cells = [(0, col) for col in range(5)]
    assert Shortcut(1).smooth(grid, cells) == [(0, 0), (0, 4)]


def test_corner_around_wall_is_kept(grid_from_rows):
    grid = grid_from_rows(['....', '.##.', '....'])
    cells = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 3), (2, 3)]
    assert Shortcut(1).smooth(grid, cells) == [(0, 0), (0, 3), (2, 3)]


def test_zero_passes_keeps_path(grid_from_rows):
    grid = grid_from_rows(MAZE)
    cells = maze_path(grid)
    assert Shortcut(0).smooth(grid, cells) == cells


def test_more_passes_never_lengthen_path(grid_from_rows):
    grid = grid_from_rows(MAZE)
    cells = maze_path(grid)
    once = Shortcut(1).smooth(grid, cells)
    stable = Shortcut(50).smooth(grid, cells)
    assert length(stable) <= length(once) <= length(cells)


def test_smoothed_path_never_crosses_obstacles(grid_from_rows):
    grid = grid_from_rows(MAZE)
    cells = Shortcut(50).smooth(grid, maze_path(grid))
    assert cells[0] == (0, 0)
    assert cells[-1] == (0, 9)
    assert all(LineOfSight.clear(grid, a, b) for a, b in zip(cells, cells[1:]))


def test_stable_path_does_not_change_again(grid_from_rows):
    grid = grid_from_rows(MAZE)
    stable = Shortcut(50).smooth(grid, maze_path(grid))
    assert Shortcut(1).smooth(grid, stable) == stable


@pytest.mark.parametrize('cells', [[(0, 0)], [(0, 0), (0, 1)]])
def test_short_paths_are_kept(grid_from_rows, cells):
    assert Shortcut(1).smooth(grid_from_rows(['..']), cells) == cells


def test_smoother_interface_is_abstract():
    with pytest.raises(TypeError):
        Smoother()
