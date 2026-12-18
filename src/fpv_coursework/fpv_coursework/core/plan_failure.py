from enum import auto, Enum


class PlanFailure(Enum):
    START_BLOCKED = auto()
    GOAL_BLOCKED = auto()
    NO_ROUTE = auto()
