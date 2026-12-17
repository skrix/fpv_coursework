import json
import math

from geometry_msgs.msg import Point as PointMessage, Pose, PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header, String

from .core.grid import Grid, Point
from .core.path_follower import Velocity
from .core.scan import Scan

SECONDS_PER_NANOSECOND = 1e-9


class Messages:

    @staticmethod
    def to_grid(message: OccupancyGrid) -> Grid:
        info = message.info
        return Grid(
            resolution=info.resolution,
            width=info.width,
            height=info.height,
            origin_x=info.origin.position.x,
            origin_y=info.origin.position.y,
            data=message.data,
        )

    @staticmethod
    def position(pose: Pose) -> Point:
        return pose.position.x, pose.position.y

    @staticmethod
    def to_path(goal: PoseStamped, waypoints: list[Point]) -> Path:
        poses = [Messages._pose_at(goal, x, y) for x, y in waypoints]
        return Path(header=goal.header, poses=poses)

    @staticmethod
    def to_goal(header: Header, target: Point, altitude_m: float) -> PoseStamped:
        x, y = target
        position = PointMessage(x=x, y=y, z=altitude_m)
        return PoseStamped(header=header, pose=Pose(position=position))

    @staticmethod
    def to_route(header: Header, points: list[Point], altitude_m: float) -> Path:
        poses = [Messages.to_goal(header, point, altitude_m) for point in points]
        return Path(header=header, poses=poses)

    @staticmethod
    def to_points(path: Path) -> list[Point]:
        return [Messages.position(pose.pose) for pose in path.poses]

    @staticmethod
    def to_twist(header: Header, velocity: Velocity) -> TwistStamped:
        twist = TwistStamped(header=header)
        twist.twist.linear.x, twist.twist.linear.y = velocity
        return twist

    @staticmethod
    def to_scan(message: LaserScan) -> Scan:
        return Scan(list(message.ranges), message.angle_min, message.angle_increment,
                    message.range_min, message.range_max)

    @staticmethod
    def yaw(pose: Pose) -> float:
        q = pose.orientation
        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(sin_yaw, cos_yaw)

    @staticmethod
    def stamp_s(header: Header) -> float:
        return header.stamp.sec + header.stamp.nanosec * SECONDS_PER_NANOSECOND

    @staticmethod
    def to_json(data: dict) -> String:
        return String(data=json.dumps(data))

    @staticmethod
    def _pose_at(goal: PoseStamped, x: float, y: float) -> PoseStamped:
        position = PointMessage(x=x, y=y, z=goal.pose.position.z)
        return PoseStamped(header=goal.header, pose=Pose(position=position))
