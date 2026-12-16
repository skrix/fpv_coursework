import math

from fpv_coursework.core.carrot import Carrot
from fpv_coursework.core.guidance import Guidance
from fpv_coursework.core.linear_slowdown import LinearSlowdown
from fpv_coursework.core.path_follower import PathFollower, STOP
from fpv_coursework.core.speed_profile import SpeedProfile
import pytest

PATH = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]


class FixedGuidance(Guidance):

    def __init__(self, target) -> None:
        self.fixed_target = target
        self.paths = []

    def target(self, path, position):
        self.paths.append(path)
        return self.fixed_target


class FixedSpeed(SpeedProfile):

    def __init__(self, speed) -> None:
        self.fixed_speed = speed

    def speed(self, path, position):
        return self.fixed_speed


def follower(target=(3.0, 4.0), speed=0.5, points=PATH):
    path_follower = PathFollower(FixedGuidance(target), FixedSpeed(speed))
    path_follower.set_path(points)
    return path_follower


def test_without_path_command_is_stop():
    guidance = FixedGuidance((1.0, 0.0))
    path_follower = PathFollower(guidance, FixedSpeed(0.5))
    assert not path_follower.has_path
    assert path_follower.command((0.0, 0.0)) == STOP
    assert guidance.paths == []


def test_empty_path_means_no_path():
    assert not follower(points=[]).has_path


def test_clear_drops_the_path():
    path_follower = follower()
    path_follower.clear()
    assert not path_follower.has_path
    assert path_follower.command((0.0, 0.0)) == STOP


def test_flies_towards_guidance_target_at_profile_speed():
    assert follower().command((0.0, 0.0)) == pytest.approx((0.3, 0.4))


def test_stops_when_already_at_target():
    assert follower(target=(1.0, 1.0)).command((1.0, 1.0)) == STOP


def test_guidance_gets_the_path_being_followed():
    guidance = FixedGuidance((1.0, 0.0))
    path_follower = PathFollower(guidance, FixedSpeed(0.5))
    path_follower.set_path(PATH)
    path_follower.command((0.0, 0.0))
    assert guidance.paths[0].points == tuple(PATH)


@pytest.mark.parametrize('position, at_end', [((2.0, 1.9), True), ((2.0, 1.7), False)])
def test_at_end_within_tolerance_of_last_point(position, at_end):
    assert follower().at_end(position, 0.2) is at_end


def test_without_path_is_never_at_end():
    path_follower = PathFollower(FixedGuidance((0.0, 0.0)), FixedSpeed(0.5))
    assert not path_follower.at_end((0.0, 0.0), 0.2)


@pytest.mark.parametrize('position', [
    (0.0, 0.0), (1.0, 3.0), (2.5, -1.0), (1.9, 0.0), (-4.0, 0.5), (2.0, 1.0),
])
def test_carrot_with_slowdown_stays_under_speed_limit(position):
    path_follower = PathFollower(Carrot(0.5), LinearSlowdown(0.8, gain_per_s=1.0))
    path_follower.set_path(PATH)
    vx, vy = path_follower.command(position)
    assert math.hypot(vx, vy) <= 0.8 + 1e-9
