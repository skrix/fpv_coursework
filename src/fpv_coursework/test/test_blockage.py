from fpv_coursework.core.blockage import Blockage

PATH = [(0.5, 0.5), (1.5, 0.5), (2.5, 0.5), (3.5, 0.5)]


def test_clear_path_is_not_blocked(grid_from_rows):
    grid = grid_from_rows(['....'])
    assert not Blockage.ahead(grid, PATH, (0.5, 0.5))


def test_obstacle_ahead_blocks(grid_from_rows):
    grid = grid_from_rows(['..#.'])
    assert Blockage.ahead(grid, PATH, (0.6, 0.5))


def test_obstacle_behind_is_ignored(grid_from_rows):
    grid = grid_from_rows(['#...'])
    assert not Blockage.ahead(grid, PATH, (2.4, 0.5))


def test_obstacle_on_a_long_segment_blocks(grid_from_rows):
    grid = grid_from_rows(['..#.'])
    assert Blockage.ahead(grid, [(0.5, 0.5), (3.5, 0.5)], (0.5, 0.5))


def test_path_leaving_the_map_is_not_blocked(grid_from_rows):
    grid = grid_from_rows(['..'])
    assert not Blockage.ahead(grid, PATH, (0.5, 0.5))
