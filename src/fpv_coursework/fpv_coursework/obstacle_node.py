import math
import os
import random
import subprocess

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .core.a_star import AStar
from .core.circle_inflation import CircleInflation
from .core.config import Config
from .core.grid import Grid, Point
from .core.nearest_free import NearestFree
from .core.obstacle_spot import ObstacleSpot
from .core.planner import Planner
from .core.polyline import Polyline
from .core.shortcut import Shortcut
from .messages import Messages
from .package_files import PACKAGE_NAME, PackageFiles
from .tf_pose import TfPose

MAP_TOPIC = '/map'
PATH_TOPIC = '/planner/path'
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
QUEUE_SIZE = 10
NO_SMOOTHING = 0
RANDOM_SEED = -1
ANY_NUMBER = ParameterDescriptor(dynamic_typing=True)
SPAWN_COMMAND = ['ros2', 'run', 'ros_gz_sim', 'create']


class ObstacleNode(Node):

    def __init__(self) -> None:
        super().__init__('obstacle_node')

        settings_file = self.declare_parameter('settings_file', PackageFiles.settings()).value
        config = Config.from_file(settings_file)
        map_frame = self.declare_parameter('map_frame', 'map').value
        base_frame = self.declare_parameter('base_frame', 'base_link').value
        self._name = self.declare_parameter('name', 'obstacle').value
        self._x_m = float(self.declare_parameter('x', math.nan, ANY_NUMBER).value)
        self._y_m = float(self.declare_parameter('y', math.nan, ANY_NUMBER).value)
        self._z_m = self.declare_parameter('z', 1.5).value
        model_file = self.declare_parameter('model_file', 'obstacle.sdf').value
        radius_m = self.declare_parameter('radius_m', 0.22).value
        wall_clearance_m = self.declare_parameter('wall_clearance_m', 0.5).value
        min_ahead_m = self.declare_parameter('min_ahead_m', 2.0).value
        max_ahead_m = self.declare_parameter('max_ahead_m', 4.0).value
        step_m = self.declare_parameter('step_m', 0.25).value
        seed = self.declare_parameter('seed', RANDOM_SEED).value
        start_snap_m = self.declare_parameter('start_snap_m', 1.0).value
        goal_snap_m = self.declare_parameter('goal_snap_m', 0.5).value
        unknown_cost = self.declare_parameter('unknown_cost', 2.0).value
        unknown_margin_m = self.declare_parameter('unknown_margin_m', 3.0).value

        self._model_path = os.path.join(
            get_package_share_directory(PACKAGE_NAME), 'config', model_file)
        planner = Planner(
            AStar(config.planner_weight, unknown_cost),
            NearestFree(start_snap_m),
            NearestFree(goal_snap_m),
            Shortcut(NO_SMOOTHING),
            unknown_margin_m,
        )
        self._spot = ObstacleSpot(
            planner, CircleInflation(config.safety_margin_m), radius_m, wall_clearance_m,
            min_ahead_m, max_ahead_m, step_m, random.Random(None if seed == RANDOM_SEED else seed))
        self._pose = TfPose(self, map_frame, base_frame)
        self._grid: Grid | None = None
        self.done = False

        if self._has_position():
            self._spawn((self._x_m, self._y_m))
            return
        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._on_map, MAP_QOS)
        self.create_subscription(Path, PATH_TOPIC, self._on_path, QUEUE_SIZE)
        self.get_logger().info('Waiting for the next planned path')

    def _has_position(self) -> bool:
        return not (math.isnan(self._x_m) or math.isnan(self._y_m))

    def _on_map(self, message: OccupancyGrid) -> None:
        self._grid = Messages.to_grid(message)

    def _on_path(self, message: Path) -> None:
        points = Messages.to_points(message)
        position = self._pose.position()
        if self.done or self._grid is None or not points or position is None:
            return
        spot = self._spot.pick(self._grid, Polyline(points), position)
        if spot is None:
            self.get_logger().warn('No spot on this path keeps a way around, waiting')
            return
        self._spawn(spot)

    def _spawn(self, spot: Point) -> None:
        x_m, y_m = spot
        command = SPAWN_COMMAND + [
            '-name', self._name, '-x', f'{x_m:.2f}', '-y', f'{y_m:.2f}', '-z', f'{self._z_m:.2f}',
            '-file', self._model_path]
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        if result.returncode == 0:
            self.get_logger().info(f'Spawned {self._name} at ({x_m:.2f}, {y_m:.2f})')
        else:
            self.get_logger().error(f'Spawn of {self._name} failed: {result.stderr.strip()}')
        self.done = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
