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

        if node.has_new_path():
            node.get_logger().info('Planner sent a new path')
            node.state = FlightState.REQUEST_PATH
            return

        position = node.pose.position()
        if position is None:
            return

        if node.follower.at_end(position, node.waypoint_tolerance_m):
            self.finish_waypoint(node, position)
            return

        velocity = node.follower.command(position)
        if node.obstacle_ahead(velocity):
            node.get_logger().warn('Obstacle ahead, stopping')
            node.hold_for_obstacle()
            return

        node.publish_velocity(velocity)

    def finish_waypoint(self, node: 'MissionNode', position: Point) -> None:
        node.publish_velocity(STOP)
        self.report_waypoint(node, position)
        node.next_waypoint()
        node.state = FlightState.LANDING if node.route.done else FlightState.REQUEST_PATH

    def report_waypoint(self, node: 'MissionNode', position: Point) -> None:
        tolerance_m = node.waypoint_tolerance_m
        error_m = node.route.distance(position)
        node.report('waypoint', index=node.route.index + 1, error_m=error_m)
        node.get_logger().info(
            f'Reached waypoint {node.route.index + 1} with error {error_m:.2f} m')

        stopped_short = not node.route.reached(position, tolerance_m)
        if stopped_short:
            node.get_logger().warn(
                'Waypoint is inside the safety margin, stopped at the nearest free point')
