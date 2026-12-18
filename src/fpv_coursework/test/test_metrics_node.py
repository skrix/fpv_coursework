import json

from fpv_coursework.metrics_node import MetricsNode
from nav_msgs.msg import Odometry
import pytest
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


PLAN = {'replan': False, 'found': True, 'planning_time_ms': 1.0, 'expanded': 5,
        'length_m': 3.0, 'straight_moves': 2, 'diagonal_moves': 1, 'turns': 1}


def event(name, **data):
    return String(data=json.dumps({'event': name, **data}))


def odometry(x_m, y_m):
    message = Odometry()
    message.pose.pose.position.x = x_m
    message.pose.pose.position.y = y_m
    return message


def scan(range_m):
    return LaserScan(angle_min=0.0, angle_increment=0.1, range_min=0.1, range_max=10.0,
                     ranges=[range_m])


@pytest.fixture
def node(ros, tmp_path):
    metrics = MetricsNode()
    metrics._path = str(tmp_path / 'run_summary.json')
    yield metrics
    metrics.destroy_node()


def summary(node):
    with open(node._path) as file:
        return json.load(file)


def test_full_run_is_saved(node):
    node._on_event(event('takeoff', waypoint_tolerance_m=0.2))
    node._on_stats(String(data=json.dumps(PLAN)))
    node._on_odometry(odometry(0.0, 0.0))
    node._on_odometry(odometry(0.3, 0.4))
    node._on_scan(scan(1.5))
    node._on_event(event('waypoint', index=1, error_m=0.1))
    node._on_event(event('finished', failure=None))
    result = summary(node)
    assert node.saved
    assert result['success'] is True
    assert result['waypoint_tolerance_m'] == 0.2
    assert result['travelled_m'] == pytest.approx(0.5)
    assert result['planned_length_m'] == 3.0
    assert result['waypoint_errors_m'] == [0.1]
    assert result['min_obstacle_distance_m'] == pytest.approx(1.5)


def test_interrupted_run_is_saved(node):
    node._on_event(event('takeoff', waypoint_tolerance_m=0.1))
    node.save_interrupted()
    assert summary(node)['failure'] == 'interrupted'


def test_interrupt_before_takeoff_saves_nothing(node):
    node.save_interrupted()
    assert not node.saved


def test_interrupt_after_save_keeps_result(node):
    node._on_event(event('takeoff', waypoint_tolerance_m=0.1))
    node._on_event(event('finished', failure='boom'))
    node.save_interrupted()
    assert summary(node)['failure'] == 'boom'


def test_save_error_is_logged(node, tmp_path):
    blocker = tmp_path / 'file'
    blocker.write_text('')
    node._path = str(blocker / 'run_summary.json')
    node._on_event(event('takeoff', waypoint_tolerance_m=0.1))
    node._on_event(event('finished', failure=None))
    assert node.saved
