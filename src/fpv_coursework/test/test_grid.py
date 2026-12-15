from fpv_coursework.core.grid import Grid
import pytest

CELL_VALUES = {'.': 0, '#': 100, '?': -1}


def make_grid(rows: list[str], resolution: float = 1.0,
              origin: tuple[float, float] = (0.0, 0.0)) -> Grid:
    data = [CELL_VALUES[symbol] for row in rows for symbol in row]
    return Grid(resolution, len(rows[0]), len(rows), origin[0], origin[1], data)


def test_rejects_wrong_data_length():
    with pytest.raises(ValueError):
        Grid(1.0, 2, 2, 0.0, 0.0, [0, 0, 0])


@pytest.mark.parametrize('resolution', [0.0, -0.1])
def test_rejects_non_positive_resolution(resolution):
    with pytest.raises(ValueError):
        Grid(resolution, 1, 1, 0.0, 0.0, [0])


def test_world_to_cell_floors_negative_coordinates():
    grid = make_grid(['....'] * 4, resolution=0.5, origin=(-1.0, -1.0))
    assert grid.world_to_cell(-0.9, -0.1) == (1, 0)
    assert grid.world_to_cell(-1.2, -1.2) == (-1, -1)
    assert not grid.in_bounds((-1, -1))


def test_cell_to_world_returns_cell_centre():
    grid = make_grid(['....'] * 4, resolution=0.5, origin=(-1.0, -1.0))
    assert grid.cell_to_world((1, 0)) == pytest.approx((-0.75, -0.25))


def test_cell_world_round_trip():
    grid = make_grid(['....'] * 3, resolution=0.05, origin=(-2.3, 1.7))
    for row in range(grid.height):
        for col in range(grid.width):
            assert grid.world_to_cell(*grid.cell_to_world((row, col))) == (row, col)


def test_free_cells():
    grid = make_grid(['.#?'])
    assert grid.is_free((0, 0))
    assert not grid.is_free((0, 1))
    assert grid.is_free((0, 2))


@pytest.mark.parametrize('cell', [(0, 3), (1, 0), (-1, 0), (0, -1)])
def test_out_of_bounds_cell(cell):
    grid = make_grid(['.#?'])
    assert not grid.in_bounds(cell)
    assert not grid.is_free(cell)
