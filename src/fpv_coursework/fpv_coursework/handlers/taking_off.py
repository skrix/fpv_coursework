import time
from functools import partial
from typing import TYPE_CHECKING

from ardupilot_msgs.srv import Takeoff

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class TakingOffHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        if not node.request_in_progress:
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
        node.get_logger().info(
            f'Hovering for {node.HOVER_DURATION:.1f} seconds'
        )

        node.hover_started_at = time.monotonic()
        node.state = FlightState.HOVERING
