import json

from fpv_coursework.core.metrics import Metrics
import pytest


def stats(replan=False, found=True, time_ms=2.0, expanded=10, length_m=5.0,
          moves=(4, 2), turns=1):
    return {
        'replan': replan,
        'found': found,
        'planning_time_ms': time_ms,
        'expanded': expanded,
        'length_m': length_m,
        'straight_moves': moves[0],
        'diagonal_moves': moves[1],
        'turns': turns,
    }


def running():
    metrics = Metrics({})
    metrics.start(0.0)
    return metrics


def test_summary_carries_parameters():
    assert Metrics({'planner_weight': 1.5}).summary()['planner_weight'] == 1.5


def test_mission_time_from_start_to_finish():
    metrics = Metrics({})
    metrics.start(10.0)
    metrics.finish(70.5, None)
    summary = metrics.summary()
    assert summary['mission_time_s'] == pytest.approx(60.5)
    assert summary['success']


def test_failure_is_not_success():
    metrics = running()
    metrics.finish(1.0, 'No path')
    summary = metrics.summary()
    assert not summary['success']
    assert summary['failure'] == 'No path'


def test_travelled_distance_skips_jumps():
    metrics = running()
    for point in [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (5.0, 0.0), (5.5, 0.0)]:
        metrics.position(point)
    assert metrics.summary()['travelled_m'] == pytest.approx(1.5)


def test_positions_outside_the_run_are_ignored():
    metrics = Metrics({})
    metrics.position((0.0, 0.0))
    metrics.position((0.5, 0.0))
    assert metrics.summary()['travelled_m'] == 0.0


def test_plans_are_summed_and_replans_counted():
    metrics = running()
    metrics.plan(stats(length_m=5.0, expanded=10))
    metrics.plan(stats(length_m=3.0, expanded=20))
    metrics.plan(stats(replan=True, expanded=30))
    metrics.plan(stats(replan=True, found=False, expanded=40))
    summary = metrics.summary()
    assert summary['planned_length_m'] == pytest.approx(8.0)
    assert summary['planning_time_ms'] == pytest.approx(8.0)
    assert summary['expanded'] == 100
    assert summary['replans'] == 1


def test_waypoint_errors_mean_and_max():
    metrics = running()
    metrics.waypoint(0.1)
    metrics.waypoint(0.3)
    summary = metrics.summary()
    assert summary['mean_error_m'] == pytest.approx(0.2)
    assert summary['max_error_m'] == pytest.approx(0.3)


def test_no_waypoints_have_no_error_values():
    summary = Metrics({}).summary()
    assert summary['mean_error_m'] is None
    assert summary['max_error_m'] is None


def test_save_writes_summary_file(tmp_path):
    metrics = running()
    path = str(tmp_path / 'runs' / 'run7_summary.json')
    metrics.save(path)
    with open(path) as file:
        assert json.load(file) == metrics.summary()


def test_start_settings_join_the_parameters():
    metrics = Metrics({'planner_weight': 1.5})
    metrics.start(0.0, waypoint_tolerance_m=0.4)
    summary = metrics.summary()
    assert summary['planner_weight'] == 1.5
    assert summary['waypoint_tolerance_m'] == 0.4


def test_route_shape_counts_only_initial_plans():
    metrics = running()
    metrics.plan(stats(moves=(4, 2), turns=1))
    metrics.plan(stats(moves=(6, 1), turns=3))
    metrics.plan(stats(replan=True, moves=(9, 9), turns=9))
    metrics.plan(stats(found=False, moves=(9, 9), turns=9))
    summary = metrics.summary()
    assert (summary['straight_moves'], summary['diagonal_moves']) == (10, 3)
    assert summary['turns'] == 4


def test_nearest_obstacle_is_the_smallest_reading_while_running():
    metrics = Metrics({})
    metrics.obstacle(0.1)
    metrics.start(0.0)
    metrics.obstacle(1.5)
    metrics.obstacle(0.8)
    metrics.finish(10.0, None)
    metrics.obstacle(0.2)
    assert metrics.summary()['min_obstacle_distance_m'] == pytest.approx(0.8)


def test_no_obstacle_readings_have_no_distance():
    assert running().summary()['min_obstacle_distance_m'] is None
