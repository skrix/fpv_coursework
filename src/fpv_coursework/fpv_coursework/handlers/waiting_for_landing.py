from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class WaitingForLandingHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        if node.status is None:
            return

        if node.status.flying:
            return

        node.get_logger().info('Landing completed')

        if node.odometry is not None:
            altitude = node.odometry.pose.pose.position.z
            node.get_logger().info(
                f'Final Gazebo altitude: {altitude:.2f} m'
            )

        node.state = FlightState.FINISHED
        node.get_logger().info('Mission completed successfully')
