import math
import random

from fpv_coursework.core.a_star import AStar
from fpv_coursework.core.circle_inflation import CircleInflation
from fpv_coursework.core.nearest_free import NearestFree
from fpv_coursework.core.obstacle_spot import ObstacleSpot
from fpv_coursework.core.planner import Planner
from fpv_coursework.core.polyline import Polyline
from fpv_coursework.core.shortcut import Shortcut
import pytest

RESOLUTION = 0.1
OPEN_ROOM = ['.' * 60] * 30
NARROW_CORRIDOR = ['#' * 60] + ['.' * 60] * 16 + ['#' * 60]


def spot_picker(min_ahead_m=1.0, max_ahead_m=3.0, seed=1):
    planner = Planner(AStar(1.5), NearestFree(0.5), NearestFree(0.5), Shortcut(0))
    return ObstacleSpot(planner, CircleInflation(0.3), radius_m=0.2, wall_clearance_m=0.5,
                        min_ahead_m=min_ahead_m, max_ahead_m=max_ahead_m, step_m=0.25,
                        rng=random.Random(seed))


def test_picks_spot_on_path_within_ahead_range(grid_from_rows):
    grid = grid_from_rows(OPEN_ROOM, RESOLUTION)
    path = Polyline([(0.5, 1.5), (5.5, 1.5)])
    spot = spot_picker().pick(grid, path, (0.5, 1.5))
    assert spot is not None
    assert spot[1] == pytest.approx(1.5)
    assert 1.0 <= math.dist(spot, (0.5, 1.5)) <= 3.0


def test_measures_ahead_from_drone_progress(grid_from_rows):
    grid = grid_from_rows(OPEN_ROOM, RESOLUTION)
    path = Polyline([(0.5, 1.5), (5.5, 1.5)])
    spot = spot_picker(min_ahead_m=1.0, max_ahead_m=1.5).pick(grid, path, (2.0, 1.5))
    assert 3.0 <= spot[0] <= 3.5


def test_same_seed_picks_same_spot(grid_from_rows):
    grid = grid_from_rows(OPEN_ROOM, RESOLUTION)
    path = Polyline([(0.5, 1.5), (5.5, 1.5)])
    assert spot_picker(seed=3).pick(grid, path, (0.5, 1.5)) == \
        spot_picker(seed=3).pick(grid, path, (0.5, 1.5))


def test_rejects_spots_near_walls(grid_from_rows):
    rows = ['.' * 60] * 30
    rows[18] = '#' * 60
    grid = grid_from_rows(rows, RESOLUTION)
    near_wall = Polyline([(0.5, 1.5), (5.5, 1.5)])
    clear = Polyline([(0.5, 1.0), (5.5, 1.0)])
    assert spot_picker().pick(grid, near_wall, (0.5, 1.5)) is None
    assert spot_picker().pick(grid, clear, (0.5, 1.0)) is not None


def test_rejects_spot_that_blocks_the_only_way(grid_from_rows):
    grid = grid_from_rows(NARROW_CORRIDOR, RESOLUTION)
    path = Polyline([(0.5, 0.9), (5.5, 0.9)])
    assert spot_picker().pick(grid, path, (0.5, 0.9)) is None


def test_returns_none_when_path_too_short(grid_from_rows):
    grid = grid_from_rows(OPEN_ROOM, RESOLUTION)
    path = Polyline([(0.5, 1.5), (1.0, 1.5)])
    assert spot_picker().pick(grid, path, (0.5, 1.5)) is None


def test_rejects_bad_ahead_range():
    with pytest.raises(ValueError):
        spot_picker(min_ahead_m=2.0, max_ahead_m=1.0)
    with pytest.raises(ValueError):
        spot_picker(min_ahead_m=0.0)
