import json

from fpv_coursework.planner_node import PlannerNode
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import pytest


SIZE = 40
RESOLUTION_M = 0.1
START = (0.5, 2.0)
TARGET = (3.5, 2.0)


class Pose:

    def __init__(self, position) -> None:
        self.point = position

    def position(self):
        return self.point


def occupancy(wall=False, gap_rows=5):
    message = OccupancyGrid()
    message.info.resolution = RESOLUTION_M
    message.info.width = SIZE
    message.info.height = SIZE
    data = [0] * SIZE * SIZE
    if wall:
        for row in range(gap_rows, SIZE):
            data[row * SIZE + SIZE // 2] = 100
    message.data = data
    return message


def goal(target=TARGET, frame='map'):
    message = PoseStamped()
    message.header.frame_id = frame
    message.pose.position.x, message.pose.position.y = target
    return message


@pytest.fixture
def node(ros, recorder):
    planner = PlannerNode()
    planner._pose = Pose(START)
    planner._path_publisher = recorder()
    planner._stats_publisher = recorder()
    yield planner
    planner.destroy_node()


def stats(node):
    return [json.loads(message.data) for message in node._stats_publisher.messages]


def test_goal_without_map_is_ignored(node):
    node._on_goal(goal())
    assert node._path_publisher.messages == []


def test_goal_in_other_frame_is_ignored(node):
    node._on_map(occupancy())
    node._on_goal(goal(frame='odom'))
    assert node._path_publisher.messages == []


def test_goal_is_planned_and_reported(node):
    node._on_map(occupancy())
    node._on_goal(goal())
    path = node._path_publisher.messages[-1]
    assert path.header.frame_id == 'map'
    assert path.poses[-1].pose.position.x == pytest.approx(TARGET[0])
    assert stats(node)[-1]['found'] is True
    assert stats(node)[-1]['replan'] is False


def test_goal_waits_for_pose(node):
    node._pose = Pose(None)
    node._on_map(occupancy())
    node._on_goal(goal())
    assert node._path_publisher.messages == []
    node._pose = Pose(START)
    node._on_map(occupancy())
    assert len(node._path_publisher.messages) == 1


def test_unreachable_goal_publishes_empty_path(node):
    node._on_map(occupancy(wall=True, gap_rows=0))
    node._on_goal(goal())
    assert node._path_publisher.messages[-1].poses == []
    assert stats(node)[-1]['found'] is False


def test_free_map_update_keeps_path(node):
    node._on_map(occupancy())
    node._on_goal(goal())
    node._on_map(occupancy())
    assert len(node._path_publisher.messages) == 1


def test_lost_pose_skips_blockage_check(node):
    node._on_map(occupancy())
    node._on_goal(goal())
    node._pose = Pose(None)
    node._on_map(occupancy(wall=True))
    assert len(node._path_publisher.messages) == 1


def test_blocked_path_is_replanned(node):
    node._on_map(occupancy())
    node._on_goal(goal())
    node._on_map(occupancy(wall=True))
    assert len(node._path_publisher.messages) == 2
    assert stats(node)[-1]['replan'] is True
