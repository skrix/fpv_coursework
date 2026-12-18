from enum import auto, Enum


class FlightState(Enum):
    WAITING_FOR_SYSTEM = auto()
    PREARM_CHECK = auto()
    SETTING_GUIDED = auto()
    ARMING = auto()
    TAKING_OFF = auto()
    REQUEST_PATH = auto()
    FOLLOWING_PATH = auto()
    OBSTACLE_HOLD = auto()
    LANDING = auto()
    EMERGENCY_LANDING = auto()
    WAITING_FOR_LANDING = auto()
    FINISHED = auto()
    ERROR = auto()
