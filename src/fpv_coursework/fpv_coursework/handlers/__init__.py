from ..flight_state import FlightState
from .arming import ArmingHandler
from .flying import FlyingHandler
from .following_path import FollowingPathHandler
from .handler import FlightStateHandler
from .hovering import HoveringHandler
from .landing import LandingHandler
from .prearm_check import PrearmCheckHandler
from .request_path import RequestPathHandler
from .setting_guided import SettingGuidedHandler
from .taking_off import TakingOffHandler
from .waiting_for_landing import WaitingForLandingHandler
from .waiting_for_system import WaitingForSystemHandler

HANDLERS: dict[FlightState, FlightStateHandler] = {
    FlightState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
    FlightState.PREARM_CHECK: PrearmCheckHandler(),
    FlightState.SETTING_GUIDED: SettingGuidedHandler(),
    FlightState.ARMING: ArmingHandler(),
    FlightState.TAKING_OFF: TakingOffHandler(),
    FlightState.REQUEST_PATH: RequestPathHandler(),
    FlightState.FOLLOWING_PATH: FollowingPathHandler(),
    FlightState.HOVERING: HoveringHandler(),
    FlightState.FLYING: FlyingHandler(),
    FlightState.LANDING: LandingHandler(),
    FlightState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
}
