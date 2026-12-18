from typing import TYPE_CHECKING

from .handler import FlightStateHandler
from ..flight_state import FlightState

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class RequestPathHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        if node.goal is None:
            node.request_path(node.route.current)
            return

        path = node.take_path()
        if path is None:
            return

        if not path:
            node.get_logger().warn(
                f'No path to waypoint {node.route.index + 1} yet, waiting for a map update')
            return

        node.follower.set_path(path)
        node.get_logger().info(f'Following path with {len(path)} points')
        node.state = FlightState.FOLLOWING_PATH
