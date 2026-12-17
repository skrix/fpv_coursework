import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .core.a_star import AStar
from .core.blockage import Blockage
from .core.circle_inflation import CircleInflation
from .core.config import Config
from .core.grid import Grid, Point
from .core.nearest_free import NearestFree
from .core.path_shape import PathShape
from .core.plan_failure import PlanFailure
from .core.planner import Planner
from .core.polyline import Polyline
from .core.shortcut import Shortcut
from .messages import Messages
from .package_files import PackageFiles
from .tf_pose import TfPose

MAP_TOPIC = '/map'
GOAL_TOPIC = '/mission/goal'
PATH_TOPIC = '/planner/path'
STATS_TOPIC = '/planner/stats'
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
QUEUE_SIZE = 10
MS_PER_S = 1000.0
SMOOTHING_PASSES = {'off': 0, 'once': 1, 'until_stable': 50}
FAILURE_REASONS = {
    PlanFailure.START_BLOCKED: 'the start is inside the safety margin of an obstacle',
    PlanFailure.GOAL_BLOCKED: 'the goal is inside the safety margin of an obstacle',
    PlanFailure.NO_ROUTE: 'no route connects them',
}


class PlannerNode(Node):

    def __init__(self) -> None:
        super().__init__('planner_node')

        settings_file = self.declare_parameter('settings_file', PackageFiles.settings()).value
        config = Config.from_file(settings_file)
        self._map_frame = self.declare_parameter('map_frame', 'map').value
        base_frame = self.declare_parameter('base_frame', 'base_link').value
        start_snap_m = self.declare_parameter('start_snap_m', 1.0).value
        goal_snap_m = self.declare_parameter('goal_snap_m', 0.5).value
        blockage_margin_m = self.declare_parameter('blockage_margin_m', 0.5).value
        unknown_cost = self.declare_parameter('unknown_cost', 2.0).value
        unknown_margin_m = self.declare_parameter('unknown_margin_m', 3.0).value

        self._grid: Grid | None = None
        self._goal: PoseStamped | None = None
        self._path: list[Point] = []
        self._inflation = CircleInflation(config.safety_margin_m)
        self._blockage_inflation = CircleInflation(blockage_margin_m)
        self._planner = Planner(
            AStar(config.planner_weight, unknown_cost),
            NearestFree(start_snap_m),
            NearestFree(goal_snap_m),
            Shortcut(SMOOTHING_PASSES[config.smoothing]),
            unknown_margin_m,
        )
        self._pose = TfPose(self, self._map_frame, base_frame)

        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._on_map, MAP_QOS)
        self.create_subscription(PoseStamped, GOAL_TOPIC, self._on_goal, QUEUE_SIZE)
        self._path_publisher = self.create_publisher(Path, PATH_TOPIC, QUEUE_SIZE)
        self._stats_publisher = self.create_publisher(String, STATS_TOPIC, QUEUE_SIZE)

    def _on_map(self, message: OccupancyGrid) -> None:
        grid = Messages.to_grid(message)
        self._grid = self._inflation.apply(grid)
        if self._waiting_for_path():
            self._plan_to_goal()
        else:
            self._replan_if_blocked(grid)

    def _on_goal(self, goal: PoseStamped) -> None:
        if not self._has_map() or not self._in_map_frame(goal):
            return
        self._goal = goal
        self._plan_to_goal()

    def _plan_to_goal(self, replan: bool = False) -> None:
        start = self._pose.position()
        if start is None:
            return
        started_s = time.perf_counter()
        self._path = self._plan(self._grid, start, Messages.position(self._goal.pose))
        planning_time_ms = (time.perf_counter() - started_s) * MS_PER_S
        self._path_publisher.publish(Messages.to_path(self._goal, self._path))
        self._publish_stats(replan, planning_time_ms)

    def _publish_stats(self, replan: bool, planning_time_ms: float) -> None:
        straight_moves, diagonal_moves = PathShape.transitions(self._planner.searched)
        stats = {
            'goal_stamp_s': Messages.stamp_s(self._goal.header),
            'replan': replan,
            'found': bool(self._path),
            'planning_time_ms': planning_time_ms,
            'expanded': self._planner.expanded,
            'length_m': Polyline(self._path).length_m if self._path else 0.0,
            'straight_moves': straight_moves,
            'diagonal_moves': diagonal_moves,
            'turns': PathShape.turns(self._path),
        }
        self._stats_publisher.publish(Messages.to_json(stats))

    def _waiting_for_path(self) -> bool:
        return self._goal is not None and not self._path

    def _replan_if_blocked(self, grid: Grid) -> None:
        if self._path_blocked(grid):
            self.get_logger().warn('Path blocked by a map update, replanning')
            self._plan_to_goal(replan=True)

    def _path_blocked(self, grid: Grid) -> bool:
        if not self._path:
            return False
        position = self._pose.position()
        if position is None:
            return False
        return Blockage.ahead(self._blockage_inflation.apply(grid), self._path, position)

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
            self._warn_no_path(grid, start, target)
            return []
        return waypoints

    def _warn_no_path(self, grid: Grid, start: Point, target: Point) -> None:
        x_max = grid.origin_x + grid.width * grid.resolution
        y_max = grid.origin_y + grid.height * grid.resolution
        self.get_logger().warn(
            f'No path from ({start[0]:.2f}, {start[1]:.2f}) '
            f'to ({target[0]:.2f}, {target[1]:.2f}): '
            f'{FAILURE_REASONS[self._planner.failure]}; '
            f'map x {grid.origin_x:.1f}..{x_max:.1f}, y {grid.origin_y:.1f}..{y_max:.1f}')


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
