import math

from fpv_coursework.core.obstacle_check import ObstacleCheck
from fpv_coursework.core.path_follower import STOP
from fpv_coursework.core.scan import Scan

CHECK = ObstacleCheck(math.radians(60), critical_distance_m=0.45)
FACING_Y_RAD = math.pi / 2


def eight_way(ahead_m=5.0, right_m=5.0):
    ranges_m = [5.0, 5.0, right_m, 5.0, ahead_m, 5.0, 5.0, 5.0]
    return Scan(ranges_m, -math.pi, math.pi / 4, 0.1, 10.0)


def test_obstacle_in_flight_direction_stops_a_yawed_drone():
    assert CHECK.ahead(eight_way(ahead_m=0.3), FACING_Y_RAD, (0.0, 0.5))


def test_obstacle_beside_flight_direction_is_ignored():
    assert not CHECK.ahead(eight_way(ahead_m=0.3), FACING_Y_RAD, (0.5, 0.0))


def test_flying_towards_the_body_right_side_sees_it():
    assert CHECK.ahead(eight_way(right_m=0.3), FACING_Y_RAD, (0.5, 0.0))


def test_obstacle_beyond_critical_distance_is_ignored():
    assert not CHECK.ahead(eight_way(ahead_m=0.5), FACING_Y_RAD, (0.0, 0.5))


def test_hovering_drone_is_never_stopped():
    assert not CHECK.ahead(eight_way(ahead_m=0.1), FACING_Y_RAD, STOP)
