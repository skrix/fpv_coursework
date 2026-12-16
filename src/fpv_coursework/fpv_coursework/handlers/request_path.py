from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class RequestPathHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        if node.goal is None:
            node.request_path(node.route.current)
            return

        if node.planned_path is None:
            return

        if not node.planned_path:
            node.emergency(f'No path to waypoint {node.route.index + 1}')
            return

        node.follower.set_path(node.planned_path)
        node.get_logger().info(f'Following path with {len(node.planned_path)} points')
        node.state = FlightState.FOLLOWING_PATH
