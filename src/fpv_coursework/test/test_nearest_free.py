import math

from fpv_coursework.core.nearest_free import NearestFree
from fpv_coursework.core.snap import Snap
import pytest


def test_free_cell_is_kept(grid_from_rows):
    grid = grid_from_rows(['...'])
    assert NearestFree(0.0).cell(grid, (1.5, 0.5)) == (0, 1)


def test_blocked_cell_without_radius_has_no_cell(grid_from_rows):
    grid = grid_from_rows(['#..'])
    assert NearestFree(0.0).cell(grid, (0.5, 0.5)) is None


@pytest.mark.parametrize('radius_m, cell', [(2.0, (0, 2)), (1.0, None)])
def test_blocked_cell_moves_within_radius(grid_from_rows, radius_m, cell):
    grid = grid_from_rows(['##.'])
    assert NearestFree(radius_m).cell(grid, (0.5, 0.5)) == cell


def test_closest_free_cell_wins(grid_from_rows):
    grid = grid_from_rows(['#..', '...'])
    row, col = NearestFree(1.5).cell(grid, (0.5, 0.5))
    assert math.hypot(row, col) == pytest.approx(1.0)


def test_snap_interface_is_abstract():
    with pytest.raises(TypeError):
        Snap()
