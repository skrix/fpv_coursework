import math

from fpv_coursework.core.scan import Scan


def scan(ranges_m):
    return Scan(ranges_m, -math.pi, math.pi / 2, 0.1, 10.0)


def test_nearest_skips_invalid_returns():
    assert scan([0.05, 3.0, math.nan, 1.2]).nearest_m() == 1.2


def test_scan_without_valid_returns_is_infinitely_far():
    assert scan([math.inf, 20.0]).nearest_m() == math.inf
