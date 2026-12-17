from types import SimpleNamespace

from fpv_coursework.core.path_follower import STOP
from fpv_coursework.flight_state import FlightState
from fpv_coursework.handlers.following_path import FollowingPathHandler
from fpv_coursework.handlers.obstacle_hold import ObstacleHoldHandler
from fpv_coursework.handlers.request_path import RequestPathHandler

NEW_PATH = [(0.0, 0.0), (1.0, 0.0)]


class Logger:

    def __init__(self) -> None:
        self.lines = []

    def info(self, text):
        self.lines.append(text)

    warn = info


class Follower:

    def __init__(self) -> None:
        self.path = [(0.0, 0.0), (0.0, 5.0)]

    def clear(self):
        self.path = None

    def set_path(self, path):
        self.path = path


class FakeNode:

    def __init__(self) -> None:
        self.state = FlightState.FOLLOWING_PATH
        self.status = SimpleNamespace(armed=True)
        self.goal = object()
        self.planned_path = list(NEW_PATH)
        self.follower = Follower()
        self.velocities = []
        self.requests = []
        self.held_s = 0.0
        self.obstacle_hold_s = 2.0
        self._logger = Logger()

    def get_logger(self):
        return self._logger

    def has_new_path(self):
        return self.planned_path is not None

    def take_path(self):
        path, self.planned_path = self.planned_path, None
        return path

    def request_path(self, target):
        self.requests.append(target)

    def publish_velocity(self, velocity):
        self.velocities.append(velocity)

    def time_in_state_s(self):
        return self.held_s

    def hold_for_new_path(self):
        self.publish_velocity(STOP)
        self.follower.clear()
        self.state = FlightState.OBSTACLE_HOLD


def test_new_path_mid_leg_stops_and_holds():
    node = FakeNode()
    FollowingPathHandler().handle(node)
    assert node.state == FlightState.OBSTACLE_HOLD
    assert node.velocities == [STOP]
    assert node.follower.path is None
    assert node.planned_path == NEW_PATH


def test_hold_keeps_stopping_until_time_is_up():
    node = FakeNode()
    node.state = FlightState.OBSTACLE_HOLD
    node.held_s = 1.0
    ObstacleHoldHandler().handle(node)
    assert node.state == FlightState.OBSTACLE_HOLD
    assert node.velocities == [STOP]


def test_after_hold_follows_the_new_path_without_new_request():
    node = FakeNode()
    node.state = FlightState.OBSTACLE_HOLD
    node.held_s = 2.0
    ObstacleHoldHandler().handle(node)
    assert node.state == FlightState.REQUEST_PATH
    RequestPathHandler().handle(node)
    assert node.state == FlightState.FOLLOWING_PATH
    assert node.follower.path == NEW_PATH
    assert node.requests == []
