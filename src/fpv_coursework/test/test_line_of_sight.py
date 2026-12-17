from fpv_coursework.core.line_of_sight import LineOfSight


def test_free_row_is_clear(grid_from_rows):
    grid = grid_from_rows(['.....'])
    assert LineOfSight.clear(grid, (0, 0), (0, 4))


def test_wall_between_cells_blocks(grid_from_rows):
    grid = grid_from_rows(['..#..'])
    assert not LineOfSight.clear(grid, (0, 0), (0, 4))


def test_diagonal_through_blocked_cell_is_not_clear(grid_from_rows):
    grid = grid_from_rows(['...', '.#.', '...'])
    assert not LineOfSight.clear(grid, (0, 0), (2, 2))


def test_line_past_obstacle_is_clear(grid_from_rows):
    grid = grid_from_rows(['....', '....', '##..'])
    assert LineOfSight.clear(grid, (0, 0), (2, 3))


def test_same_cell_is_clear_when_free(grid_from_rows):
    grid = grid_from_rows(['.'])
    assert LineOfSight.clear(grid, (0, 0), (0, 0))
