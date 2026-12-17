import json
import os
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .core.config import Config
from .core.metrics import Metrics
from .messages import Messages
from .package_files import PackageFiles

EVENTS_TOPIC = '/mission/events'
STATS_TOPIC = '/planner/stats'
ODOMETRY_TOPIC = '/odometry'
SCAN_TOPIC = '/scan'
QUEUE_SIZE = 10
RUN_TAG_FORMAT = '%Y%m%d_%H%M%S'
SECONDS_PER_NANOSECOND = 1e-9
INTERRUPTED = 'interrupted'


class MetricsNode(Node):

    def __init__(self) -> None:
        super().__init__('metrics_node')

        settings_file = self.declare_parameter('settings_file', PackageFiles.settings()).value
        config = Config.from_file(settings_file)
        run_tag = self.declare_parameter('run_tag', '').value or time.strftime(RUN_TAG_FORMAT)
        results_dir = os.path.expanduser(self.declare_parameter('results_dir', '~/fpv_runs').value)

        self._path = os.path.join(results_dir, f'{run_tag}_summary.json')
        self._metrics = Metrics({
            'run_tag': run_tag,
            'planner_weight': config.planner_weight,
        })
        self.saved = False

        self.create_subscription(String, EVENTS_TOPIC, self._on_event, QUEUE_SIZE)
        self.create_subscription(String, STATS_TOPIC, self._on_stats, QUEUE_SIZE)
        self.create_subscription(Odometry, ODOMETRY_TOPIC, self._on_odometry, QUEUE_SIZE)
        self.create_subscription(LaserScan, SCAN_TOPIC, self._on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'Recording run to {self._path}')

    def _on_event(self, message: String) -> None:
        event = json.loads(message.data)
        name = event['event']
        if name == 'takeoff':
            self._metrics.start(self._now_s(), waypoint_tolerance_m=event['waypoint_tolerance_m'])
        elif name == 'waypoint':
            self._metrics.waypoint(event['error_m'])
        elif name == 'finished':
            self._metrics.finish(self._now_s(), event['failure'])
            self._save()

    def _on_stats(self, message: String) -> None:
        self._metrics.plan(json.loads(message.data))

    def _on_odometry(self, message: Odometry) -> None:
        position = message.pose.pose.position
        self._metrics.position((position.x, position.y))

    def _on_scan(self, message: LaserScan) -> None:
        self._metrics.obstacle(Messages.to_scan(message).nearest_m())

    def _save(self) -> None:
        try:
            self._metrics.save(self._path)
        except OSError as error:
            self.get_logger().error(f'Could not save run metrics: {error}')
        else:
            self.get_logger().info(f'Saved run metrics to {self._path}')
        self.saved = True

    def save_interrupted(self) -> None:
        if self.saved or not self._metrics.running:
            return
        self._metrics.finish(self._now_s(), INTERRUPTED)
        self._save()

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * SECONDS_PER_NANOSECOND


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MetricsNode()
    try:
        while rclpy.ok() and not node.saved:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_interrupted()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
