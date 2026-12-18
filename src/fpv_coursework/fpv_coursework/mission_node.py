import math

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger

from .core.carrot import Carrot
from .core.config import Config
from .core.grid import Point
from .core.linear_slowdown import LinearSlowdown
from .core.obstacle_check import ObstacleCheck
from .core.path_follower import PathFollower, STOP, Velocity
from .core.route import Route
from .core.scan import Scan
from .core.state_timer import StateTimer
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
    'obstacle_hold_s': 2.0,
    'critical_distance_m': 0.7,
    'corridor_half_width_m': 0.4,
}

TIMEOUT_DEFAULTS_S = {
    'timeout_system_s': 120.0,
    'timeout_prearm_s': 120.0,
    'timeout_takeoff_s': 40.0,
    'timeout_no_path_s': 15.0,
    'timeout_segment_s': 120.0,
    'timeout_landing_s': 60.0,
    'timeout_mission_s': 900.0,
    'timeout_data_s': 2.0,
}

NANOSECONDS_PER_SECOND = 1e9

FLIGHT_STATES = (
    FlightState.TAKING_OFF,
    FlightState.REQUEST_PATH,
    FlightState.FOLLOWING_PATH,
    FlightState.OBSTACLE_HOLD,
)

LANDING_STATES = (
    FlightState.LANDING,
    FlightState.EMERGENCY_LANDING,
    FlightState.WAITING_FOR_LANDING,
)

LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MissionNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self):
        super().__init__('mission_node')

        settings_file = self.declare_parameter('settings_file', PackageFiles.settings()).value
        self.config = Config.from_file(settings_file)
        self.waypoint_tolerance_m = self.declare_parameter(
            'waypoint_tolerance_m', self.config.waypoint_tolerance_m).value
        self.takeoff_altitude_m = self._declare('takeoff_altitude_m')
        self.map_frame = self._declare('map_frame')
        base_frame = self._declare('base_frame')
        lookahead_m = self._declare('lookahead_m')
        slowdown_gain = self._declare('slowdown_gain')
        control_rate_hz = self._declare('control_rate_hz')
        self.obstacle_hold_s = self._declare('obstacle_hold_s')
        self._obstacles = ObstacleCheck(
            self._declare('corridor_half_width_m'),
            self._declare('critical_distance_m'),
        )
        self._declare_timeouts()

        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.takeoff_accepted = False
        self.failure_reason: str | None = None
        self._state_timer = StateTimer()
        self._takeoff_s: float | None = None
        self._received_s: dict[str, float] = {}

        self.status = None
        self.odometry = None
        self.scan: Scan | None = None
        self.map_received = False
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

        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data,
        )

        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            LATCHED_QOS,
        )

        self.goal_publisher = self.create_publisher(PoseStamped, '/mission/goal', 10)
        self.route_publisher = self.create_publisher(Path, '/mission/waypoints', LATCHED_QOS)
        self.velocity_publisher = self.create_publisher(TwistStamped, '/ap/v1/cmd_vel', 10)
        self.events_publisher = self.create_publisher(String, '/mission/events', 10)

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

    def _declare_timeouts(self) -> None:
        timeouts_s = {
            name: self.declare_parameter(name, default).value
            for name, default in TIMEOUT_DEFAULTS_S.items()
        }
        self._state_limits_s = {
            FlightState.WAITING_FOR_SYSTEM: timeouts_s['timeout_system_s'],
            FlightState.PREARM_CHECK: timeouts_s['timeout_prearm_s'],
            FlightState.TAKING_OFF: timeouts_s['timeout_takeoff_s'],
            FlightState.REQUEST_PATH: timeouts_s['timeout_no_path_s'],
            FlightState.FOLLOWING_PATH: timeouts_s['timeout_segment_s'],
            **dict.fromkeys(LANDING_STATES, timeouts_s['timeout_landing_s']),
        }
        self._mission_limit_s = timeouts_s['timeout_mission_s']
        self._data_limit_s = timeouts_s['timeout_data_s']

    def status_callback(self, message):
        self.status = message
        self._received_s['status'] = self._now_s()

    def odometry_callback(self, message):
        self.odometry = message
        self._received_s['odometry'] = self._now_s()

    def scan_callback(self, message: LaserScan) -> None:
        self.scan = Messages.to_scan(message)
        self._received_s['scan'] = self._now_s()

    def map_callback(self, message: OccupancyGrid) -> None:
        self.map_received = True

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
        points = [start, *self.route.targets]
        route = Messages.to_route(self.header(), points, self.takeoff_altitude_m)
        self.route_publisher.publish(route)

    def request_path(self, target: Point) -> None:
        self.goal = Messages.to_goal(self.header(), target, self.takeoff_altitude_m)
        self.planned_path = None
        self.goal_publisher.publish(self.goal)
        self.get_logger().info(f'Requesting path to ({target[0]:.2f}, {target[1]:.2f})')

    def has_new_path(self) -> bool:
        return self.planned_path is not None

    def take_path(self) -> list[Point] | None:
        path = self.planned_path
        self.planned_path = None
        return path

    def next_waypoint(self) -> None:
        self.route.advance()
        self.follower.clear()
        self.goal = None

    def report(self, event: str, **data) -> None:
        self.events_publisher.publish(Messages.to_json({'event': event, **data}))

    def obstacle_ahead(self, velocity: Velocity) -> bool:
        if self.scan is None or self.odometry is None:
            return False
        return self._obstacles.ahead(self.scan, Messages.yaw(self.odometry.pose.pose), velocity)

    def hold_for_obstacle(self) -> None:
        self.publish_velocity(STOP)
        self.follower.clear()
        self.goal = None
        self.state = FlightState.OBSTACLE_HOLD

    def hold_for_new_path(self) -> None:
        self.publish_velocity(STOP)
        self.follower.clear()
        self.state = FlightState.OBSTACLE_HOLD

    def time_in_state_s(self) -> float:
        return self._state_timer.elapsed_s(self._now_s())

    def publish_velocity(self, velocity: Velocity) -> None:
        self.velocity_publisher.publish(Messages.to_twist(self.header(), velocity))

    def header(self) -> Header:
        return Header(frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())

    def control_loop(self):
        now_s = self._now_s()
        reason = self._timeout_reason(now_s) or self._stale_data_reason(now_s)
        if reason is not None:
            self.fail(reason)
            return

        handler = self._handlers.get(self.state)
        if handler is not None:
            handler.handle(self)

    def _timeout_reason(self, now_s: float) -> str | None:
        self._state_timer.update(self.state, now_s)
        if self.state == FlightState.TAKING_OFF and self._takeoff_s is None:
            self._takeoff_s = now_s

        state_s = self._state_timer.elapsed_s(now_s)
        if state_s > self._state_limits_s.get(self.state, math.inf):
            return f'{self.state.name} timed out after {state_s:.0f} s'

        if self.state in FLIGHT_STATES and self._takeoff_s is not None:
            mission_s = now_s - self._takeoff_s
            if mission_s > self._mission_limit_s:
                return f'Mission timed out after {mission_s:.0f} s'
        return None

    def _stale_data_reason(self, now_s: float) -> str | None:
        if self.state not in FLIGHT_STATES:
            return None

        for topic, received_s in self._received_s.items():
            age_s = now_s - received_s
            if age_s > self._data_limit_s:
                return f'No {topic} for {age_s:.1f} s'
        return None

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / NANOSECONDS_PER_SECOND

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
            self.report('finished', failure=reason)

    def _airborne(self) -> bool:
        flying = self.status is not None and self.status.flying
        return flying and self.state not in LANDING_STATES
