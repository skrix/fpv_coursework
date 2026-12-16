import math

from fpv_coursework.core.circle import Circle
import pytest


@pytest.mark.parametrize('radius_cells, count', [(0, 1), (1, 5), (2, 13)])
def test_offsets_fill_the_circle(radius_cells, count):
    offsets = Circle(radius_cells).offsets()
    assert len(offsets) == count
    assert all(math.hypot(*offset) <= radius_cells for offset in offsets)


def test_offsets_by_distance_start_at_centre_and_grow():
    offsets = Circle(2).offsets_by_distance()
    distances = [math.hypot(*offset) for offset in offsets]
    assert offsets[0] == (0, 0)
    assert distances == sorted(distances)
