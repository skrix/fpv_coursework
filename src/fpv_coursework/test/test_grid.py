from fpv_coursework.core.grid import Grid
import numpy as np
import pytest


def test_rejects_wrong_data_length():
    with pytest.raises(ValueError):
        Grid(1.0, 2, 2, 0.0, 0.0, [0, 0, 0])


@pytest.mark.parametrize('resolution', [0.0, -0.1])
def test_rejects_non_positive_resolution(resolution):
    with pytest.raises(ValueError):
        Grid(resolution, 1, 1, 0.0, 0.0, [0])


@pytest.mark.parametrize('width, height', [(0, 1), (1, 0), (-1, 2)])
def test_rejects_non_positive_size(width, height):
    with pytest.raises(ValueError):
        Grid(1.0, width, height, 0.0, 0.0, [])


def test_world_to_cell_floors_negative_coordinates(grid_from_rows):
    grid = grid_from_rows(['....'] * 4, resolution=0.5, origin=(-1.0, -1.0))
    assert grid.world_to_cell(-0.9, -0.1) == (1, 0)
    assert grid.world_to_cell(-1.2, -1.2) == (-1, -1)
    assert not grid.in_bounds((-1, -1))


def test_cell_to_world_returns_cell_centre(grid_from_rows):
    grid = grid_from_rows(['....'] * 4, resolution=0.5, origin=(-1.0, -1.0))
    assert grid.cell_to_world((1, 0)) == pytest.approx((-0.75, -0.25))


def test_cell_world_round_trip(grid_from_rows):
    grid = grid_from_rows(['....'] * 3, resolution=0.05, origin=(-2.3, 1.7))
    for row in range(grid.height):
        for col in range(grid.width):
            assert grid.world_to_cell(*grid.cell_to_world((row, col))) == (row, col)


def test_free_cells(grid_from_rows):
    grid = grid_from_rows(['.#?'])
    assert grid.is_free((0, 0))
    assert not grid.is_free((0, 1))
    assert grid.is_free((0, 2))


@pytest.mark.parametrize('cell', [(0, 3), (1, 0), (-1, 0), (0, -1)])
def test_out_of_bounds_cell(grid_from_rows, cell):
    grid = grid_from_rows(['.#?'])
    assert not grid.in_bounds(cell)
    assert not grid.is_free(cell)


def test_with_blocked_marks_extra_cells_occupied(grid_from_rows):
    grid = grid_from_rows(['.?#.'])
    blocked = grid.with_blocked(np.array([[True, True, False, False]]))
    assert blocked.data.tolist() == [[100, 100, 100, 0]]
    assert grid.data.tolist() == [[0, -1, 100, 0]]


@pytest.mark.parametrize('distance_m, covering, within', [
    (1.1, 11, 11),
    (0.25, 3, 2),
    (-0.5, 0, 0),
])
def test_distance_to_cell_count(grid_from_rows, distance_m, covering, within):
    grid = grid_from_rows(['.'], resolution=0.1)
    assert grid.cells_covering(distance_m) == covering
    assert grid.cells_within(distance_m) == within


def test_extending_to_points_inside_keeps_the_grid(grid_from_rows):
    grid = grid_from_rows(['..', '..'])
    assert grid.extended_to([(0.5, 0.5), (1.5, 1.5)], margin_m=1.0) is grid


def test_extending_right_adds_unknown_cells_past_the_point(grid_from_rows):
    grid = grid_from_rows(['.#'])
    extended = grid.extended_to([(4.5, 0.5)], margin_m=1.0)
    assert (extended.width, extended.height) == (6, 1)
    assert (extended.origin_x, extended.origin_y) == (0.0, 0.0)
    assert extended.is_free((0, 5))
    assert not extended.is_free((0, 1))


def test_extending_left_and_down_moves_the_origin(grid_from_rows):
    grid = grid_from_rows(['.#'])
    extended = grid.extended_to([(-1.5, -0.5)], margin_m=1.0)
    assert (extended.width, extended.height) == (5, 3)
    assert (extended.origin_x, extended.origin_y) == (-3.0, -2.0)
    assert not extended.is_free(extended.world_to_cell(1.5, 0.5))
    assert extended.is_free(extended.world_to_cell(-2.5, -1.5))


def test_blocked_cells(grid_from_rows):
    grid = grid_from_rows(['.#?'])
    assert grid.is_blocked((0, 1))
    assert not grid.is_blocked((0, 0))
    assert not grid.is_blocked((0, 2))
    assert not grid.is_blocked((0, 3))


def test_unknown_cells(grid_from_rows):
    grid = grid_from_rows(['.#?'])
    assert grid.is_unknown((0, 2))
    assert not grid.is_unknown((0, 0))
    assert not grid.is_unknown((0, 1))
    assert not grid.is_unknown((0, 3))
