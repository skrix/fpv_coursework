from typing import TYPE_CHECKING

from .handler import FlightStateHandler
from ..core.path_follower import STOP
from ..flight_state import FlightState

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class ObstacleHoldHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        node.publish_velocity(STOP)
        if node.time_in_state_s() < node.obstacle_hold_s:
            return

        if node.has_new_path():
            node.get_logger().info('Following the new path')
        else:
            node.get_logger().info('Asking for a path around the obstacle')
        node.state = FlightState.REQUEST_PATH
