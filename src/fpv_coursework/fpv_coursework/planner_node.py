from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .core.a_star import AStar
from .core.grid import Grid, Point
from .core.planner import Planner
from .messages import Messages
from .tf_pose import TfPose

MAP_TOPIC = '/map'
GOAL_TOPIC = '/mission/goal'
PATH_TOPIC = '/planner/path'
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
QUEUE_SIZE = 10


class PlannerNode(Node):

    def __init__(self) -> None:
        super().__init__('planner_node')
        self._map_frame = self.declare_parameter('map_frame', 'map').value
        base_frame = self.declare_parameter('base_frame', 'base_link').value

        self._grid: Grid | None = None
        self._planner = Planner(AStar())
        self._pose = TfPose(self, self._map_frame, base_frame)

        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._on_map, MAP_QOS)
        self.create_subscription(PoseStamped, GOAL_TOPIC, self._on_goal, QUEUE_SIZE)
        self._path_publisher = self.create_publisher(Path, PATH_TOPIC, QUEUE_SIZE)

    def _on_map(self, message: OccupancyGrid) -> None:
        self._grid = Messages.to_grid(message)

    def _on_goal(self, goal: PoseStamped) -> None:
        if not self._has_map() or not self._in_map_frame(goal):
            return
        start = self._pose.position()
        if start is None:
            return
        waypoints = self._plan(self._grid, start, Messages.position(goal.pose))
        self._path_publisher.publish(Messages.to_path(goal, waypoints))

    def _has_map(self) -> bool:
        if self._grid is None:
            self.get_logger().warn('No map yet, ignoring goal')
            return False
        return True

    def _in_map_frame(self, goal: PoseStamped) -> bool:
        if goal.header.frame_id != self._map_frame:
            self.get_logger().warn(
                f'Goal must be in {self._map_frame}, got {goal.header.frame_id}')
            return False
        return True

    def _plan(self, grid: Grid, start: Point, target: Point) -> list[Point]:
        waypoints = self._planner.plan_route(grid, start, target)
        if waypoints is None:
            self.get_logger().warn(f'No path from {start} to {target}')
            return []
        return waypoints


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
