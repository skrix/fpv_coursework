import time
import math
from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

from geometry_msgs.msg import TwistStamped

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class FlyingHandler(FlightStateHandler):

    DELTA_X = 5.2
    DELTA_Y = -0.4
        
    def __init__(self):
        super().__init__()

        self.publisher = None
        self.start_x = None
        self.start_y = None
        self.target_x = None
        self.target_y = None

    def handle(self, node: "FlightTestNode") -> None:
        if self.publisher is None:
            self.publisher = node.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
    
        if node.status is None or not node.status.armed:
            node.fail("Drone disarmed unexpectedly during flight")
            return
        
        if node.odometry is not None:
            self.calc_target(node)
            
            pos_x = node.odometry.pose.pose.position.x
            pos_y = node.odometry.pose.pose.position.y

            dx = self.target_x - pos_x        
            dy = self.target_y - pos_y        
            distance = math.sqrt(dx**2 + dy**2)

            node.get_logger().info(
                f"Gazebo position: ({pos_x:.2f}; {pos_y:.2f})"
            )
            node.get_logger().info(
                f"(dx; dy; distance): ({dx:.2f}; {dy:.2f}; {distance:.2f})"
            )

        target_reached = (self.calc_delta(pos_x, pos_y, self.target_x, self.target_y) < 0.1)

        if target_reached:
            node.get_logger().info("Flight completed, starting landing")
            node.state = FlightState.LANDING

        msg = TwistStamped()
        msg.header.frame_id = "map"
        msg.twist.linear.x = 0.5 * dx / distance
        msg.twist.linear.y = 0.5 * dy / distance
        self.publisher.publish(msg)

    def calc_delta(self, cur_x, cur_y, tar_x, tar_y):
        return math.sqrt((cur_x - tar_x)**2 + (cur_y - tar_y)**2)

    def calc_target(self, node):
        if node.odometry is not None:
            if self.start_x is None:
                self.start_x = node.odometry.pose.pose.position.x
            
            if self.start_y is None:
                self.start_y = node.odometry.pose.pose.position.y
            
            if self.target_x is None:
                self.target_x = self.start_x - self.DELTA_X
            
            if self.target_y is None:
                self.target_y = self.start_y - self.DELTA_Y
