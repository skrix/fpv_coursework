import json
import math
import os
from statistics import mean

from .grid import Point

JUMP_LIMIT_M = 1.0


class Metrics:

    def __init__(self, parameters: dict) -> None:
        self._parameters = parameters
        self._started_s: float | None = None
        self._finished_s: float | None = None
        self._failure: str | None = None
        self._last_position: Point | None = None
        self._travelled_m = 0.0
        self._plans: list[dict] = []
        self._errors_m: list[float] = []
        self._nearest_obstacle_m = math.inf

    @property
    def running(self) -> bool:
        return self._started_s is not None and self._finished_s is None

    def start(self, now_s: float, **settings) -> None:
        self._started_s = now_s
        self._parameters.update(settings)

    def finish(self, now_s: float, failure: str | None) -> None:
        self._finished_s = now_s
        self._failure = failure

    def position(self, point: Point) -> None:
        if not self.running:
            return
        if self._last_position is not None:
            step_m = math.dist(self._last_position, point)
            if step_m <= JUMP_LIMIT_M:
                self._travelled_m += step_m
        self._last_position = point

    def plan(self, stats: dict) -> None:
        self._plans.append(stats)

    def waypoint(self, error_m: float) -> None:
        self._errors_m.append(error_m)

    def obstacle(self, distance_m: float) -> None:
        if self.running:
            self._nearest_obstacle_m = min(self._nearest_obstacle_m, distance_m)

    def summary(self) -> dict:
        found = [stats for stats in self._plans if stats['found']]
        initial = [stats for stats in found if not stats['replan']]
        return {
            **self._parameters,
            'success': self._finished_s is not None and self._failure is None,
            'failure': self._failure,
            'mission_time_s': self._mission_time_s(),
            'travelled_m': self._travelled_m,
            'planned_length_m': sum(stats['length_m'] for stats in initial),
            'straight_moves': sum(stats['straight_moves'] for stats in initial),
            'diagonal_moves': sum(stats['diagonal_moves'] for stats in initial),
            'turns': sum(stats['turns'] for stats in initial),
            'planning_time_ms': sum(stats['planning_time_ms'] for stats in self._plans),
            'expanded': sum(stats['expanded'] for stats in self._plans),
            'replans': sum(1 for stats in found if stats['replan']),
            'waypoint_errors_m': self._errors_m,
            'mean_error_m': mean(self._errors_m) if self._errors_m else None,
            'max_error_m': max(self._errors_m, default=None),
            'min_obstacle_distance_m': self._min_obstacle_m(),
        }

    def save(self, path: str) -> None:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as file:
            json.dump(self.summary(), file, indent=2)

    def _mission_time_s(self) -> float | None:
        if self._started_s is None or self._finished_s is None:
            return None
        return self._finished_s - self._started_s

    def _min_obstacle_m(self) -> float | None:
        return None if math.isinf(self._nearest_obstacle_m) else self._nearest_obstacle_m
