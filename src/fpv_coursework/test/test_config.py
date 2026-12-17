import dataclasses
from pathlib import Path

from fpv_coursework.core.config import Config
import pytest


def test_loads_variant_settings(config):
    assert config.route_waypoints == (
        (5.2, 1.4), (7.8, 0.2), (8.2, -1.1), (5.8, -0.1), (4.8, 0.8))
    assert config.route_offset_sign == (-1.0, -1.0)
    assert config.planner_algorithm == 'weighted_astar'
    assert config.planner_heuristic == 'octile'
    assert config.planner_connectivity == 8
    assert config.planner_weight == pytest.approx(1.5)
    assert config.safety_margin_m == pytest.approx(0.7)
    assert config.max_speed_mps == pytest.approx(0.8)
    assert config.waypoint_tolerance_m == pytest.approx(0.20)
    assert config.smoothing == 'until_stable'


def test_accepts_pathlib_path(config, settings_path):
    assert Config.from_file(Path(settings_path)) == config


def test_tolerance_override_keeps_other_fields(config):
    overridden = dataclasses.replace(config, waypoint_tolerance_m=0.4)
    assert overridden.waypoint_tolerance_m == pytest.approx(0.4)
    assert overridden.route_waypoints == config.route_waypoints


def test_rejects_fewer_than_four_waypoints(config):
    with pytest.raises(ValueError, match='waypoints'):
        dataclasses.replace(config, route_waypoints=config.route_waypoints[:3])


@pytest.mark.parametrize('margin', [0.29, 0.0, -0.7])
def test_rejects_small_safety_margin(config, margin):
    with pytest.raises(ValueError, match='safety_margin_m'):
        dataclasses.replace(config, safety_margin_m=margin)


@pytest.mark.parametrize('speed', [0.29, 1.01, 0.0])
def test_rejects_speed_out_of_range(config, speed):
    with pytest.raises(ValueError, match='max_speed_mps'):
        dataclasses.replace(config, max_speed_mps=speed)


@pytest.mark.parametrize(('name', 'value'), [
    ('planner_algorithm', 'dijkstra'),
    ('planner_heuristic', 'manhattan'),
    ('planner_connectivity', 4),
])
def test_rejects_planner_settings_not_implemented(config, name, value):
    with pytest.raises(ValueError, match=name):
        dataclasses.replace(config, **{name: value})


@pytest.mark.parametrize('changes', [
    {'route_waypoints': ((0.0, 0.0),) * 4},
    {'safety_margin_m': 0.3},
    {'max_speed_mps': 0.3},
    {'max_speed_mps': 1.0},
])
def test_accepts_boundary_values(config, changes):
    updated = dataclasses.replace(config, **changes)
    for name, value in changes.items():
        assert getattr(updated, name) == value


def test_missing_key_raises_key_error(tmp_path):
    path = tmp_path / 'settings.json'
    path.write_text('{"route": {}}', encoding='utf-8')
    with pytest.raises(KeyError):
        Config.from_file(path)
