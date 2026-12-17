import math

from fpv_coursework.core.scan import Scan
from fpv_coursework.core.scan_corridor import ScanCorridor
import pytest

CORRIDOR = ScanCorridor(half_width_m=0.4)


def eight_way(ahead_m=5.0, ahead_left_m=5.0, left_m=5.0, right_m=5.0, behind_m=5.0):
    ranges_m = [behind_m, 5.0, right_m, 5.0, ahead_m, ahead_left_m, left_m, 5.0]
    return Scan(ranges_m, -math.pi, math.pi / 4, 0.1, 10.0)


def test_return_straight_ahead_is_its_distance():
    assert CORRIDOR.nearest_m(eight_way(ahead_m=0.8), 0.0) == pytest.approx(0.8)


def test_wall_beside_the_lane_is_ignored():
    assert CORRIDOR.nearest_m(eight_way(left_m=0.7, right_m=0.7), 0.0) == pytest.approx(5.0)


def test_diagonal_return_inside_the_lane_counts_its_forward_distance():
    distance_m = CORRIDOR.nearest_m(eight_way(ahead_left_m=0.5), 0.0)
    assert distance_m == pytest.approx(0.5 * math.cos(math.pi / 4))


def test_diagonal_return_outside_the_lane_is_ignored():
    assert CORRIDOR.nearest_m(eight_way(ahead_left_m=0.8), 0.0) == pytest.approx(5.0)


def test_returns_behind_are_ignored():
    assert CORRIDOR.nearest_m(eight_way(behind_m=0.3), 0.0) == pytest.approx(5.0)


def test_corridor_follows_the_heading():
    assert CORRIDOR.nearest_m(eight_way(left_m=0.6), math.pi / 2) == pytest.approx(0.6)


def test_scan_without_returns_is_infinitely_far():
    assert CORRIDOR.nearest_m(Scan([], -math.pi, 0.1, 0.1, 10.0), 0.0) == math.inf
