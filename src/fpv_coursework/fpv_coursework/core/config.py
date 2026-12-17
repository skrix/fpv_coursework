from dataclasses import dataclass
import json
from pathlib import Path

from .grid import Point

MIN_WAYPOINTS = 4
MIN_SAFETY_MARGIN_M = 0.3
MAX_SPEED_RANGE_MPS = (0.3, 1.0)
IMPLEMENTED_PLANNER = {
    'planner_algorithm': 'weighted_astar',
    'planner_heuristic': 'octile',
    'planner_connectivity': 8,
}


@dataclass(frozen=True)
class Config:
    route_waypoints: tuple[Point, ...]
    route_offset_sign: Point
    planner_algorithm: str
    planner_heuristic: str
    planner_connectivity: int
    planner_weight: float
    safety_margin_m: float
    max_speed_mps: float
    waypoint_tolerance_m: float
    smoothing: str

    def __post_init__(self) -> None:
        self._check_waypoints()
        self._check_safety_margin()
        self._check_max_speed()
        self._check_planner()

    @classmethod
    def from_file(cls, path: str | Path) -> 'Config':
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        route = data['route']
        planner = data['planner']
        return cls(
            route_waypoints=tuple(cls._point(item) for item in route['waypoints']),
            route_offset_sign=cls._sign(route['offset_sign']),
            planner_algorithm=planner['algorithm'],
            planner_heuristic=planner['heuristic'],
            planner_connectivity=int(planner['connectivity']),
            planner_weight=float(planner['weight']),
            safety_margin_m=float(data['safety_margin_m']),
            max_speed_mps=float(data['max_speed_mps']),
            waypoint_tolerance_m=float(data['waypoint_tolerance_m']),
            smoothing=data['smoothing'],
        )

    @staticmethod
    def _point(item: dict) -> Point:
        return float(item['dx']), float(item['dy'])

    @staticmethod
    def _sign(item: dict) -> Point:
        return float(item['x']), float(item['y'])

    def _check_waypoints(self) -> None:
        if len(self.route_waypoints) < MIN_WAYPOINTS:
            raise ValueError(
                f'route needs at least {MIN_WAYPOINTS} waypoints, '
                f'got {len(self.route_waypoints)}')

    def _check_safety_margin(self) -> None:
        if self.safety_margin_m < MIN_SAFETY_MARGIN_M:
            raise ValueError(
                f'safety_margin_m must be >= {MIN_SAFETY_MARGIN_M}, got {self.safety_margin_m}')

    def _check_max_speed(self) -> None:
        low, high = MAX_SPEED_RANGE_MPS
        if not low <= self.max_speed_mps <= high:
            raise ValueError(
                f'max_speed_mps must be within {low}..{high}, got {self.max_speed_mps}')

    def _check_planner(self) -> None:
        for name, implemented in IMPLEMENTED_PLANNER.items():
            value = getattr(self, name)
            if value != implemented:
                raise ValueError(f'{name} must be {implemented!r} (implemented), got {value!r}')
