from .arming import ArmingHandler
from .following_path import FollowingPathHandler
from .handler import FlightStateHandler
from .landing import LandingHandler
from .obstacle_hold import ObstacleHoldHandler
from .prearm_check import PrearmCheckHandler
from .request_path import RequestPathHandler
from .setting_guided import SettingGuidedHandler
from .taking_off import TakingOffHandler
from .waiting_for_landing import WaitingForLandingHandler
from .waiting_for_system import WaitingForSystemHandler
from ..flight_state import FlightState

HANDLERS: dict[FlightState, FlightStateHandler] = {
    FlightState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
    FlightState.PREARM_CHECK: PrearmCheckHandler(),
    FlightState.SETTING_GUIDED: SettingGuidedHandler(),
    FlightState.ARMING: ArmingHandler(),
    FlightState.TAKING_OFF: TakingOffHandler(),
    FlightState.REQUEST_PATH: RequestPathHandler(),
    FlightState.FOLLOWING_PATH: FollowingPathHandler(),
    FlightState.OBSTACLE_HOLD: ObstacleHoldHandler(),
    FlightState.LANDING: LandingHandler(),
    FlightState.EMERGENCY_LANDING: LandingHandler(),
    FlightState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
}
