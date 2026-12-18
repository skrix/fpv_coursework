from typing import TYPE_CHECKING

from .handler import FlightStateHandler
from ..flight_state import FlightState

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

        if node.failure_reason is not None:
            node.fail(f'Mission failed: {node.failure_reason}')
            return

        node.report('finished', failure=None)
        node.state = FlightState.FINISHED
        node.get_logger().info('Mission completed successfully')
