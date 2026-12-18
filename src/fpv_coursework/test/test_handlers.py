from types import SimpleNamespace

from fpv_coursework.core.path_follower import STOP
from fpv_coursework.flight_state import FlightState
from fpv_coursework.handlers.arming import ArmingHandler
from fpv_coursework.handlers.following_path import FollowingPathHandler
from fpv_coursework.handlers.landing import LandingHandler
from fpv_coursework.handlers.obstacle_hold import ObstacleHoldHandler
from fpv_coursework.handlers.prearm_check import PrearmCheckHandler
from fpv_coursework.handlers.request_path import RequestPathHandler
from fpv_coursework.handlers.setting_guided import SettingGuidedHandler
from fpv_coursework.handlers.taking_off import TakingOffHandler
from fpv_coursework.handlers.waiting_for_landing import WaitingForLandingHandler
from fpv_coursework.handlers.waiting_for_system import WaitingForSystemHandler
import pytest


START = (1.0, 2.0)
TARGET = (4.0, 2.0)
VELOCITY = (0.8, 0.0)


class Logger:

    def __init__(self) -> None:
        self.lines = []

    def info(self, text):
        self.lines.append(text)

    warn = info


class Future:

    def __init__(self, response=None, error=None) -> None:
        self._response = response
        self._error = error
        self.callbacks = []

    def result(self):
        if self._error is not None:
            raise self._error
        return self._response

    def add_done_callback(self, callback):
        self.callbacks.append(callback)


class Client:

    def __init__(self) -> None:
        self.requests = []
        self.future = Future()

    def call_async(self, request):
        self.requests.append(request)
        return self.future


class Pose:

    def __init__(self, position=START, available=True) -> None:
        self._position = position
        self._available = available

    def available(self):
        return self._available

    def position(self):
        return self._position


class Route:

    def __init__(self, done=False, reached=True) -> None:
        self.current = TARGET
        self.index = 0
        self.done = done
        self._reached = reached

    def distance(self, position):
        return 0.05

    def reached(self, position, tolerance_m):
        return self._reached


class Follower:

    def __init__(self, at_end=False) -> None:
        self.path = None
        self._at_end = at_end

    def set_path(self, path):
        self.path = path

    def at_end(self, position, tolerance_m):
        return self._at_end

    def command(self, position):
        return VELOCITY


class FakeNode:

    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self, state=FlightState.WAITING_FOR_SYSTEM) -> None:
        self.state = state
        self.status = SimpleNamespace(armed=True, flying=True)
        self.request_in_progress = False
        self.prearm_client = Client()
        self.arm_client = Client()
        self.takeoff_client = Client()
        self.ready = True
        self.map_received = True
        self.scan = object()
        self.pose = Pose()
        self.odometry = None
        self.takeoff_altitude_m = 2.0
        self.takeoff_accepted = False
        self.waypoint_tolerance_m = 0.2
        self.route = Route()
        self.follower = Follower()
        self.goal = None
        self.planned_path = None
        self.obstacle = False
        self.held_s = 0.0
        self.obstacle_hold_s = 2.0
        self.failure_reason = None
        self.failures = []
        self.events = []
        self.mode_requests = []
        self.velocities = []
        self.targets = []
        self.routes = []
        self.holds = []
        self.advanced = 0
        self._logger = Logger()

    def get_logger(self):
        return self._logger

    def services_ready(self):
        return self.ready

    def start_route(self, start):
        self.routes.append(start)

    def fail(self, reason):
        self.failures.append(reason)

    def report(self, event, **data):
        self.events.append((event, data))

    def call_mode_switch(self, mode, callback):
        self.request_in_progress = True
        self.mode_requests.append((mode, callback))

    def request_path(self, target):
        self.targets.append(target)
        self.goal = target

    def has_new_path(self):
        return self.planned_path is not None

    def take_path(self):
        path, self.planned_path = self.planned_path, None
        return path

    def obstacle_ahead(self, velocity):
        return self.obstacle

    def hold_for_obstacle(self):
        self.holds.append('obstacle')
        self.state = FlightState.OBSTACLE_HOLD

    def hold_for_new_path(self):
        self.holds.append('path')
        self.state = FlightState.OBSTACLE_HOLD

    def next_waypoint(self):
        self.advanced += 1

    def publish_velocity(self, velocity):
        self.velocities.append(velocity)

    def time_in_state_s(self):
        return self.held_s


def odometry(z_m):
    return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(z=z_m))))


@pytest.mark.parametrize('change', [
    {'status': None},
    {'ready': False},
    {'map_received': False},
    {'scan': None},
    {'pose': Pose(available=False)},
    {'pose': Pose(position=None)},
])
def test_waiting_for_system_waits_for_every_input(change):
    node = FakeNode()
    vars(node).update(change)
    WaitingForSystemHandler().handle(node)
    assert node.state == FlightState.WAITING_FOR_SYSTEM
    assert node.routes == []


def test_waiting_for_system_starts_route_when_ready():
    node = FakeNode()
    WaitingForSystemHandler().handle(node)
    assert node.routes == [START]
    assert node.state == FlightState.PREARM_CHECK


def test_prearm_check_calls_service_once():
    node = FakeNode(FlightState.PREARM_CHECK)
    handler = PrearmCheckHandler()
    handler.handle(node)
    handler.handle(node)
    assert len(node.prearm_client.requests) == 1
    assert len(node.prearm_client.future.callbacks) == 1


@pytest.mark.parametrize('future, failure', [
    (Future(error=RuntimeError('down')), 'Pre-arm service failed: down'),
    (Future(SimpleNamespace(success=False, message='GPS')), 'Vehicle is not armable: GPS'),
])
def test_prearm_check_fails(future, failure):
    node = FakeNode(FlightState.PREARM_CHECK)
    PrearmCheckHandler().prearm_callback(node, future)
    assert node.failures == [failure]
    assert node.state == FlightState.PREARM_CHECK


def test_prearm_check_passes():
    node = FakeNode(FlightState.PREARM_CHECK)
    PrearmCheckHandler().prearm_callback(node, Future(SimpleNamespace(success=True,
                                                                      message='ok')))
    assert node.state == FlightState.SETTING_GUIDED


@pytest.mark.parametrize('handler, state, mode', [
    (SettingGuidedHandler(), FlightState.SETTING_GUIDED, FakeNode.GUIDED_MODE),
    (LandingHandler(), FlightState.LANDING, FakeNode.LAND_MODE),
])
def test_mode_handlers_request_mode_once(handler, state, mode):
    node = FakeNode(state)
    handler.handle(node)
    handler.handle(node)
    assert [requested for requested, _ in node.mode_requests] == [mode]


@pytest.mark.parametrize('callback, mode, failure', [
    (SettingGuidedHandler().guided_mode_callback, FakeNode.GUIDED_MODE, 'GUIDED'),
    (LandingHandler().land_mode_callback, FakeNode.LAND_MODE, 'LAND'),
])
def test_mode_handlers_fail(callback, mode, failure):
    node = FakeNode()
    callback(node, Future(error=RuntimeError('down')))
    callback(node, Future(SimpleNamespace(status=True, curr_mode=0)))
    callback(node, Future(SimpleNamespace(status=False, curr_mode=mode)))
    assert node.failures == [
        f'{failure} mode request failed: down',
        f'Could not enable {failure} mode, current mode: 0',
        f'Could not enable {failure} mode, current mode: {mode}',
    ]


@pytest.mark.parametrize('callback, mode, state', [
    (SettingGuidedHandler().guided_mode_callback, FakeNode.GUIDED_MODE, FlightState.ARMING),
    (LandingHandler().land_mode_callback, FakeNode.LAND_MODE,
     FlightState.WAITING_FOR_LANDING),
])
def test_mode_handlers_switch_state(callback, mode, state):
    node = FakeNode()
    node.request_in_progress = True
    callback(node, Future(SimpleNamespace(status=True, curr_mode=mode)))
    assert node.state == state
    assert not node.request_in_progress


def test_arming_calls_service_once():
    node = FakeNode(FlightState.ARMING)
    handler = ArmingHandler()
    handler.handle(node)
    handler.handle(node)
    assert len(node.arm_client.requests) == 1
    assert node.arm_client.requests[0].arm is True


@pytest.mark.parametrize('future, failure', [
    (Future(error=RuntimeError('down')), 'Arming service failed: down'),
    (Future(SimpleNamespace(result=False)), 'ArduPilot rejected the arming request'),
])
def test_arming_fails(future, failure):
    node = FakeNode(FlightState.ARMING)
    ArmingHandler().arm_callback(node, future)
    assert node.failures == [failure]


def test_arming_moves_to_takeoff():
    node = FakeNode(FlightState.ARMING)
    ArmingHandler().arm_callback(node, Future(SimpleNamespace(result=True)))
    assert node.state == FlightState.TAKING_OFF


def test_takeoff_calls_service_once():
    node = FakeNode(FlightState.TAKING_OFF)
    handler = TakingOffHandler()
    handler.handle(node)
    handler.handle(node)
    assert len(node.takeoff_client.requests) == 1
    assert node.takeoff_client.requests[0].alt == 2.0


@pytest.mark.parametrize('future, failure', [
    (Future(error=RuntimeError('down')), 'Takeoff service failed: down'),
    (Future(SimpleNamespace(status=False)), 'ArduPilot rejected the takeoff request'),
])
def test_takeoff_fails(future, failure):
    node = FakeNode(FlightState.TAKING_OFF)
    TakingOffHandler().takeoff_callback(node, future)
    assert node.failures == [failure]
    assert not node.takeoff_accepted


def test_takeoff_accepted_reports_tolerance():
    node = FakeNode(FlightState.TAKING_OFF)
    TakingOffHandler().takeoff_callback(node, Future(SimpleNamespace(status=True)))
    assert node.takeoff_accepted
    assert node.events == [('takeoff', {'waypoint_tolerance_m': 0.2})]


@pytest.mark.parametrize('z_m, state', [
    (None, FlightState.TAKING_OFF),
    (1.7, FlightState.TAKING_OFF),
    (1.8, FlightState.REQUEST_PATH),
])
def test_takeoff_waits_for_altitude(z_m, state):
    node = FakeNode(FlightState.TAKING_OFF)
    node.takeoff_accepted = True
    node.odometry = None if z_m is None else odometry(z_m)
    TakingOffHandler().handle(node)
    assert node.state == state
    assert node.takeoff_client.requests == []


def test_request_path_asks_for_current_target():
    node = FakeNode(FlightState.REQUEST_PATH)
    RequestPathHandler().handle(node)
    assert node.targets == [TARGET]
    assert node.state == FlightState.REQUEST_PATH


def test_request_path_waits_for_answer():
    node = FakeNode(FlightState.REQUEST_PATH)
    node.goal = TARGET
    RequestPathHandler().handle(node)
    assert node.state == FlightState.REQUEST_PATH
    assert node.targets == []


def test_request_path_keeps_waiting_on_empty_path():
    node = FakeNode(FlightState.REQUEST_PATH)
    node.goal = TARGET
    node.planned_path = []
    RequestPathHandler().handle(node)
    assert node.state == FlightState.REQUEST_PATH
    assert 'No path to waypoint 1 yet' in node.get_logger().lines[0]


def test_request_path_follows_path():
    node = FakeNode(FlightState.REQUEST_PATH)
    node.goal = TARGET
    node.planned_path = [START, TARGET]
    RequestPathHandler().handle(node)
    assert node.follower.path == [START, TARGET]
    assert node.state == FlightState.FOLLOWING_PATH


@pytest.mark.parametrize('status', [None, SimpleNamespace(armed=False)])
def test_following_fails_when_disarmed(status):
    node = FakeNode(FlightState.FOLLOWING_PATH)
    node.status = status
    FollowingPathHandler().handle(node)
    assert node.failures == ['Drone disarmed unexpectedly during flight']


def test_following_waits_for_position():
    node = FakeNode(FlightState.FOLLOWING_PATH)
    node.pose = Pose(position=None)
    FollowingPathHandler().handle(node)
    assert node.velocities == []
    assert node.state == FlightState.FOLLOWING_PATH


def test_following_publishes_velocity():
    node = FakeNode(FlightState.FOLLOWING_PATH)
    FollowingPathHandler().handle(node)
    assert node.velocities == [VELOCITY]


def test_following_holds_for_obstacle():
    node = FakeNode(FlightState.FOLLOWING_PATH)
    node.obstacle = True
    FollowingPathHandler().handle(node)
    assert node.holds == ['obstacle']
    assert node.velocities == []


@pytest.mark.parametrize('done, state', [
    (False, FlightState.REQUEST_PATH),
    (True, FlightState.LANDING),
])
def test_following_finishes_waypoint(done, state):
    node = FakeNode(FlightState.FOLLOWING_PATH)
    node.follower = Follower(at_end=True)
    node.route = Route(done=done)
    FollowingPathHandler().handle(node)
    assert node.velocities == [STOP]
    assert node.events == [('waypoint', {'index': 1, 'error_m': 0.05})]
    assert node.advanced == 1
    assert node.state == state


def test_following_warns_when_waypoint_is_in_margin():
    node = FakeNode(FlightState.FOLLOWING_PATH)
    node.follower = Follower(at_end=True)
    node.route = Route(reached=False)
    FollowingPathHandler().handle(node)
    assert 'inside the safety margin' in node.get_logger().lines[-1]


def test_hold_asks_for_path_around_obstacle():
    node = FakeNode(FlightState.OBSTACLE_HOLD)
    node.held_s = 2.0
    ObstacleHoldHandler().handle(node)
    assert node.state == FlightState.REQUEST_PATH
    assert node.get_logger().lines == ['Asking for a path around the obstacle']


@pytest.mark.parametrize('status', [None, SimpleNamespace(flying=True)])
def test_waiting_for_landing_waits(status):
    node = FakeNode(FlightState.WAITING_FOR_LANDING)
    node.status = status
    WaitingForLandingHandler().handle(node)
    assert node.state == FlightState.WAITING_FOR_LANDING


@pytest.mark.parametrize('z_m', [None, 0.05])
def test_waiting_for_landing_finishes(z_m):
    node = FakeNode(FlightState.WAITING_FOR_LANDING)
    node.status = SimpleNamespace(flying=False)
    node.odometry = None if z_m is None else odometry(z_m)
    WaitingForLandingHandler().handle(node)
    assert node.state == FlightState.FINISHED
    assert node.events == [('finished', {'failure': None})]


def test_waiting_for_landing_fails_after_emergency():
    node = FakeNode(FlightState.WAITING_FOR_LANDING)
    node.status = SimpleNamespace(flying=False)
    node.failure_reason = 'REQUEST_PATH timed out after 15 s'
    WaitingForLandingHandler().handle(node)
    assert node.failures == ['Mission failed: REQUEST_PATH timed out after 15 s']
    assert node.events == []
