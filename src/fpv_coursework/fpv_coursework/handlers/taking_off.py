import time
from functools import partial
from typing import TYPE_CHECKING

from ardupilot_msgs.srv import Takeoff

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode

REACHED_ALTITUDE_RATIO = 0.9


class TakingOffHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        if node.takeoff_accepted:
            self.wait_for_altitude(node)
        elif not node.request_in_progress:
            self.call_takeoff(node)

    def call_takeoff(self, node: 'MissionNode') -> None:
        node.request_in_progress = True

        request = Takeoff.Request()
        request.alt = float(node.takeoff_altitude_m)

        future = node.takeoff_client.call_async(request)
        future.add_done_callback(partial(self.takeoff_callback, node))

        node.get_logger().info(
            f'Requesting takeoff to {node.takeoff_altitude_m:.1f} m'
        )

    def takeoff_callback(self, node: 'MissionNode', future) -> None:
        node.request_in_progress = False

        try:
            response = future.result()
        except Exception as error:
            node.fail(f'Takeoff service failed: {error}')
            return

        if not response.status:
            node.fail('ArduPilot rejected the takeoff request')
            return

        node.get_logger().info('Takeoff command accepted')
        node.takeoff_accepted = True

    def wait_for_altitude(self, node: 'MissionNode') -> None:
        if node.odometry is None:
            return

        altitude = node.odometry.pose.pose.position.z
        if altitude < REACHED_ALTITUDE_RATIO * node.takeoff_altitude_m:
            return

        node.get_logger().info(f'Reached take-off altitude: {altitude:.2f} m')
        node.get_logger().info(f'Hovering for {node.HOVER_DURATION:.1f} seconds')
        node.hover_started_at = time.monotonic()
        node.state = FlightState.HOVERING
