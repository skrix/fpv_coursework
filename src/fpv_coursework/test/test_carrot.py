from fpv_coursework.core.carrot import Carrot
from fpv_coursework.core.guidance import Guidance
from fpv_coursework.core.polyline import Polyline
import pytest

STRAIGHT = Polyline([(0.0, 0.0), (10.0, 0.0)])


@pytest.mark.parametrize('position, target', [
    ((0.0, 0.0), (0.5, 0.0)),
    ((5.0, 1.0), (5.5, 0.0)),
    ((9.8, 0.0), (10.0, 0.0)),
])
def test_aims_lookahead_past_closest_point(position, target):
    assert Carrot(0.5).target(STRAIGHT, position) == pytest.approx(target)


def test_guidance_interface_is_abstract():
    with pytest.raises(TypeError):
        Guidance()
