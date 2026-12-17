from enum import Enum, auto


class PlanFailure(Enum):
    START_BLOCKED = auto()
    GOAL_BLOCKED = auto()
    NO_ROUTE = auto()
