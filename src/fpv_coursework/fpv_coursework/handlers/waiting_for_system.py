from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class WaitingForSystemHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        if node.status is None:
            return

        if not node.services_ready():
            return

        if not node.map_received or node.scan is None:
            return

        if not node.pose.available():
            return

        start = node.pose.position()
        if start is None:
            return

        node.start_route(start)

        node.get_logger().info('ArduPilot, services, map, LiDAR and TF are available')
        node.state = FlightState.PREARM_CHECK
