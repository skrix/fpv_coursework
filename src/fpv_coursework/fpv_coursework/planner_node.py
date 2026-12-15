from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .core.grid import Grid
from .messages import Messages

MAP_TOPIC = '/map'
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PlannerNode(Node):

    def __init__(self) -> None:
        super().__init__('planner_node')

        self._grid: Grid | None = None

        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._on_map, MAP_QOS)

    def _on_map(self, message: OccupancyGrid) -> None:
        self._grid = Messages.to_grid(message)
