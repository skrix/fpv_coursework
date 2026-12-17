import json
import math

from fpv_coursework.messages import Messages
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import pytest
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header


def test_to_grid_reads_map_layout_and_cells():
    message = OccupancyGrid()
    message.info.resolution = 0.5
    message.info.width = 3
    message.info.height = 2
    message.info.origin.position.x = -1.0
    message.info.origin.position.y = 2.0
    message.data = [0, 100, 0, 0, 0, 0]
    grid = Messages.to_grid(message)
    assert (grid.resolution, grid.width, grid.height) == (0.5, 3, 2)
    assert (grid.origin_x, grid.origin_y) == (-1.0, 2.0)
    assert grid.is_free((0, 0))
    assert not grid.is_free((0, 1))


def test_position_is_pose_x_and_y():
    pose = Pose()
    pose.position.x = 1.5
    pose.position.y = -2.0
    pose.position.z = 3.0
    assert Messages.position(pose) == (1.5, -2.0)


def test_to_path_keeps_goal_header_and_altitude():
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.header.stamp.sec = 7
    goal.pose.position.z = 2.0
    path = Messages.to_path(goal, [(0.0, 1.0), (2.0, 3.0)])
    assert path.header == goal.header
    assert all(pose.header == goal.header for pose in path.poses)
    positions = [pose.pose.position for pose in path.poses]
    assert [(p.x, p.y, p.z) for p in positions] == [(0.0, 1.0, 2.0), (2.0, 3.0, 2.0)]


def test_to_path_without_waypoints_is_empty():
    assert Messages.to_path(PoseStamped(), []).poses == []


def test_to_goal_places_target_at_altitude():
    header = Header(frame_id='map')
    goal = Messages.to_goal(header, (1.5, -2.0), 2.0)
    assert goal.header == header
    position = goal.pose.position
    assert (position.x, position.y, position.z) == (1.5, -2.0, 2.0)


def test_to_route_puts_every_point_at_altitude():
    header = Header(frame_id='map')
    route = Messages.to_route(header, [(0.0, 0.0), (5.2, -1.4)], 2.0)
    assert route.header == header
    assert Messages.to_points(route) == [(0.0, 0.0), (5.2, -1.4)]
    assert {pose.pose.position.z for pose in route.poses} == {2.0}


def test_to_points_reads_path_positions():
    path = Messages.to_path(PoseStamped(), [(0.0, 1.0), (2.0, 3.0)])
    assert Messages.to_points(path) == [(0.0, 1.0), (2.0, 3.0)]


def test_to_points_of_empty_path_is_empty():
    assert Messages.to_points(Path()) == []


def test_to_twist_sets_horizontal_velocity_only():
    header = Header(frame_id='map')
    twist = Messages.to_twist(header, (0.3, -0.4))
    assert twist.header == header
    linear = twist.twist.linear
    assert (linear.x, linear.y, linear.z) == (0.3, -0.4, 0.0)


def test_stamp_s_combines_seconds_and_nanoseconds():
    header = Header()
    header.stamp.sec, header.stamp.nanosec = 12, 500_000_000
    assert Messages.stamp_s(header) == pytest.approx(12.5)


def test_to_json_wraps_data_in_string():
    message = Messages.to_json({'found': True, 'expanded': 3})
    assert json.loads(message.data) == {'found': True, 'expanded': 3}


def test_to_scan_keeps_ranges_and_geometry():
    message = LaserScan(angle_min=-1.0, angle_increment=0.5, range_min=0.1, range_max=8.0)
    message.ranges = [1.0, 2.0]
    scan = Messages.to_scan(message)
    assert list(scan.ranges_m) == pytest.approx([1.0, 2.0])
    assert (scan.angle_min_rad, scan.angle_increment_rad) == (-1.0, 0.5)
    assert (scan.range_min_m, scan.range_max_m) == pytest.approx((0.1, 8.0))


@pytest.mark.parametrize('yaw_rad', [0.0, 0.7, -2.5])
def test_yaw_reads_rotation_about_z(yaw_rad):
    pose = Pose()
    pose.orientation.z = math.sin(yaw_rad / 2)
    pose.orientation.w = math.cos(yaw_rad / 2)
    assert Messages.yaw(pose) == pytest.approx(yaw_rad)
