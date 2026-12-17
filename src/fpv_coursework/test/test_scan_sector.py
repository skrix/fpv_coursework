import math

from fpv_coursework.core.scan import Scan
from fpv_coursework.core.scan_sector import ScanSector
import pytest


def scan(ranges_m):
    step_rad = 2 * math.pi / len(ranges_m)
    return Scan(ranges_m, -math.pi, step_rad, 0.1, 10.0)


def eight_way(ahead_m=5.0, left_m=5.0, behind_m=5.0, right_m=5.0):
    return scan([behind_m, 5.0, right_m, 5.0, ahead_m, 5.0, left_m, 5.0])


SECTOR = ScanSector(math.radians(60))


def test_nearest_return_straight_ahead():
    assert SECTOR.nearest_m(eight_way(ahead_m=0.4), 0.0) == pytest.approx(0.4)


def test_returns_outside_the_sector_are_ignored():
    assert SECTOR.nearest_m(eight_way(right_m=0.3, behind_m=0.2), 0.0) == pytest.approx(5.0)


def test_sector_follows_the_heading():
    assert SECTOR.nearest_m(eight_way(left_m=0.3), math.pi / 2) == pytest.approx(0.3)


def test_sector_wraps_around_the_back():
    assert SECTOR.nearest_m(eight_way(behind_m=0.3), math.pi) == pytest.approx(0.3)


@pytest.mark.parametrize('bad_m', [0.05, 20.0, math.inf, math.nan])
def test_invalid_returns_are_ignored(bad_m):
    assert SECTOR.nearest_m(eight_way(ahead_m=bad_m), 0.0) == pytest.approx(5.0)


def test_empty_sector_is_infinitely_far():
    assert SECTOR.nearest_m(Scan([], -math.pi, 0.1, 0.1, 10.0), 0.0) == math.inf
