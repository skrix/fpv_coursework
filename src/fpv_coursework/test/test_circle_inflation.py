from fpv_coursework.core.circle_inflation import CircleInflation
from fpv_coursework.core.inflation import Inflation
import numpy as np
import pytest

SINGLE_OBSTACLE = ['.....', '.....', '..#..', '.....', '.....']


@pytest.mark.parametrize('radius_m, blocked_cells', [(1.0, 5), (1.5, 13)])
def test_grows_obstacle_by_radius(grid_from_rows, radius_m, blocked_cells):
    grid = grid_from_rows(SINGLE_OBSTACLE)
    assert int(CircleInflation(radius_m).apply(grid).blocked.sum()) == blocked_cells
    assert int(grid.blocked.sum()) == 1


@pytest.mark.parametrize('radius_m', [0.0, -0.5])
def test_non_positive_radius_copies_grid(grid_from_rows, radius_m):
    grid = grid_from_rows(SINGLE_OBSTACLE)
    inflated = CircleInflation(radius_m).apply(grid)
    assert inflated is not grid
    assert np.array_equal(inflated.data, grid.data)


def test_radius_survives_float_error(grid_from_rows):
    grid = grid_from_rows(['#' + '.' * 29], resolution=0.1)
    assert int(CircleInflation(1.1).apply(grid).blocked.sum()) == 12


def test_inflation_interface_is_abstract():
    with pytest.raises(TypeError):
        Inflation()
