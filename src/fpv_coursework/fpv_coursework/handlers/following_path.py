from typing import TYPE_CHECKING

from ..core.grid import Point
from ..core.path_follower import STOP
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class FollowingPathHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        if node.status is None or not node.status.armed:
            node.fail('Drone disarmed unexpectedly during flight')
            return

        position = node.pose.position()
        if position is None:
            return

        if node.route.reached(position, node.config.waypoint_tolerance_m):
            self.finish_waypoint(node, position)
            return

        node.publish_velocity(node.follower.command(position))

    def finish_waypoint(self, node: 'MissionNode', position: Point) -> None:
        node.publish_velocity(STOP)
        error_m = node.route.distance(position)
        node.get_logger().info(
            f'Reached waypoint {node.route.index + 1} with error {error_m:.2f} m')

        node.route.advance()
        node.follower.clear()
        node.goal = None
        node.state = FlightState.LANDING if node.route.done else FlightState.REQUEST_PATH
