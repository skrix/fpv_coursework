from fpv_coursework.core.route import Route
import pytest


@pytest.mark.parametrize('sign, expected', [
    ((1.0, -1.0), (6.2, 0.6)),
    ((-1.0, -1.0), (-4.2, 0.6)),
])
def test_targets_apply_offset_sign_from_start(sign, expected):
    route = Route.from_offsets((1.0, 2.0), [(5.2, 1.4)], sign)
    assert route.targets[0] == pytest.approx(expected)


def test_variant_route_has_five_targets(config):
    route = Route.from_offsets((0.0, 0.0), config.route_waypoints, config.route_offset_sign)
    assert len(route.targets) == 5
    assert route.targets[0] == pytest.approx((-5.2, -1.4))
    assert route.targets[-1] == pytest.approx((-4.9, -0.8))


def test_empty_route_is_rejected():
    with pytest.raises(ValueError):
        Route.from_offsets((0.0, 0.0), [], (1.0, 1.0))


def test_advance_moves_through_targets_until_done():
    route = Route([(1.0, 0.0), (2.0, 0.0)])
    assert (route.index, route.current) == (0, (1.0, 0.0))
    route.advance()
    assert (route.index, route.current) == (1, (2.0, 0.0))
    assert not route.done
    route.advance()
    assert route.done


def test_current_after_last_target_is_an_error():
    route = Route([(1.0, 0.0)])
    route.advance()
    with pytest.raises(IndexError, match='route is done'):
        route.current


def test_distance_is_to_current_target():
    route = Route([(3.0, 4.0)])
    assert route.distance((0.0, 0.0)) == pytest.approx(5.0)


@pytest.mark.parametrize('tolerance_m, reached', [(0.25, True), (0.24, False)])
def test_reach_check_includes_tolerance_boundary(tolerance_m, reached):
    route = Route([(0.25, 0.0)])
    assert route.reached((0.0, 0.0), tolerance_m) is reached
