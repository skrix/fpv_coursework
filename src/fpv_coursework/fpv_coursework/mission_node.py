from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from .core.carrot import Carrot
from .core.config import Config
from .core.grid import Point
from .core.linear_slowdown import LinearSlowdown
from .core.path_follower import PathFollower, Velocity
from .core.route import Route
from .flight_state import FlightState
from .handlers import HANDLERS
from .messages import Messages
from .package_files import PackageFiles
from .tf_pose import TfPose

PARAMETER_DEFAULTS = {
    'takeoff_altitude_m': 2.0,
    'map_frame': 'map',
    'base_frame': 'base_link',
    'lookahead_m': 0.5,
    'slowdown_gain': 0.8,
    'control_rate_hz': 10.0,
}

LANDING_STATES = (
    FlightState.LANDING,
    FlightState.EMERGENCY_LANDING,
    FlightState.WAITING_FOR_LANDING,
)


class MissionNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self):
        super().__init__('mission_node')

        settings_file = self.declare_parameter('settings_file', PackageFiles.settings()).value
        self.config = Config.from_file(settings_file)
        self.takeoff_altitude_m = self._declare('takeoff_altitude_m')
        self.map_frame = self._declare('map_frame')
        base_frame = self._declare('base_frame')
        lookahead_m = self._declare('lookahead_m')
        slowdown_gain = self._declare('slowdown_gain')
        control_rate_hz = self._declare('control_rate_hz')

        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.takeoff_accepted = False
        self.failure_reason: str | None = None

        self.status = None
        self.odometry = None
        self.route: Route | None = None
        self.pose = TfPose(self, self.map_frame, base_frame)
        self.goal: PoseStamped | None = None
        self.planned_path: list[Point] | None = None
        self.follower = PathFollower(
            Carrot(lookahead_m),
            LinearSlowdown(self.config.max_speed_mps, slowdown_gain),
        )

        self._handlers = HANDLERS

        self.status_subscription = self.create_subscription(
            Status,
            '/ap/v1/status',
            self.status_callback,
            10,
        )

        self.odometry_subscription = self.create_subscription(
            Odometry,
            '/odometry',
            self.odometry_callback,
            10,
        )

        self.goal_publisher = self.create_publisher(PoseStamped, '/mission/goal', 10)
        self.velocity_publisher = self.create_publisher(TwistStamped, '/ap/v1/cmd_vel', 10)

        self.path_subscription = self.create_subscription(
            Path,
            '/planner/path',
            self.path_callback,
            10,
        )

        self.prearm_client = self.create_client(
            Trigger,
            '/ap/v1/prearm_check',
        )

        self.mode_client = self.create_client(
            ModeSwitch,
            '/ap/v1/mode_switch',
        )

        self.arm_client = self.create_client(
            ArmMotors,
            '/ap/v1/arm_motors',
        )

        self.takeoff_client = self.create_client(
            Takeoff,
            '/ap/v1/experimental/takeoff',
        )

        self.timer = self.create_timer(1.0 / control_rate_hz, self.control_loop)

        self.get_logger().info('Mission node started')
        self.get_logger().info('Waiting for ArduPilot and ROS services...')

    def _declare(self, name: str):
        return self.declare_parameter(name, PARAMETER_DEFAULTS[name]).value

    def status_callback(self, message):
        self.status = message

    def odometry_callback(self, message):
        self.odometry = message

    def path_callback(self, message: Path) -> None:
        if self.goal is not None and message.header.stamp == self.goal.header.stamp:
            self.planned_path = Messages.to_points(message)

    def services_ready(self):
        return (
            self.prearm_client.service_is_ready()
            and self.mode_client.service_is_ready()
            and self.arm_client.service_is_ready()
            and self.takeoff_client.service_is_ready()
        )

    def start_route(self, start: Point) -> None:
        config = self.config
        self.route = Route.from_offsets(start, config.route_waypoints, config.route_offset_sign)
        targets = ', '.join(f'({x:.2f}, {y:.2f})' for x, y in self.route.targets)
        self.get_logger().info(f'Route from ({start[0]:.2f}, {start[1]:.2f}): {targets}')

    def request_path(self, target: Point) -> None:
        self.goal = Messages.to_goal(self.header(), target, self.takeoff_altitude_m)
        self.planned_path = None
        self.goal_publisher.publish(self.goal)
        self.get_logger().info(f'Requesting path to ({target[0]:.2f}, {target[1]:.2f})')

    def next_waypoint(self) -> None:
        self.route.advance()
        self.follower.clear()
        self.goal = None

    def publish_velocity(self, velocity: Velocity) -> None:
        self.velocity_publisher.publish(Messages.to_twist(self.header(), velocity))

    def header(self) -> Header:
        return Header(frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())

    def control_loop(self):
        handler = self._handlers.get(self.state)
        if handler is not None:
            handler.handle(self)

    def call_mode_switch(self, mode, callback):
        self.request_in_progress = True

        request = ModeSwitch.Request()
        request.mode = mode

        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)

        self.get_logger().info(f'Requesting flight mode {mode}')

    def fail(self, reason: str) -> None:
        if self._airborne():
            self.get_logger().error(f'Emergency landing: {reason}')
            self.failure_reason = reason
            self.state = FlightState.EMERGENCY_LANDING
        else:
            self.get_logger().error(reason)
            self.state = FlightState.ERROR

    def _airborne(self) -> bool:
        flying = self.status is not None and self.status.flying
        return flying and self.state not in LANDING_STATES
