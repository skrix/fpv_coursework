from fpv_coursework.core.linear_slowdown import LinearSlowdown
from fpv_coursework.core.polyline import Polyline
from fpv_coursework.core.speed_profile import SpeedProfile
import pytest

MAX_SPEED_MPS = 0.8
STRAIGHT = Polyline([(0.0, 0.0), (10.0, 0.0)])


@pytest.mark.parametrize('position, speed', [
    ((0.0, 0.0), MAX_SPEED_MPS),
    ((9.8, 0.0), 0.2),
    ((10.0, 0.0), 0.0),
    ((10.0, 1.0), MAX_SPEED_MPS),
])
def test_speed_falls_with_distance_left(position, speed):
    profile = LinearSlowdown(MAX_SPEED_MPS, gain_per_s=1.0)
    assert profile.speed(STRAIGHT, position) == pytest.approx(speed)


def test_gain_scales_slowdown():
    profile = LinearSlowdown(MAX_SPEED_MPS, gain_per_s=2.0)
    assert profile.speed(STRAIGHT, (9.7, 0.0)) == pytest.approx(0.6)


def test_speed_profile_interface_is_abstract():
    with pytest.raises(TypeError):
        SpeedProfile()
