from fpv_coursework.core.polyline import Polyline
import pytest

BENT = [(0.0, 0.0), (3.0, 4.0), (3.0, 6.0)]


def test_empty_polyline_is_rejected():
    with pytest.raises(ValueError):
        Polyline([])


def test_length_and_end():
    line = Polyline(BENT)
    assert line.length_m == pytest.approx(7.0)
    assert line.end == (3.0, 6.0)


@pytest.mark.parametrize('progress_m, point', [
    (-1.0, (0.0, 0.0)),
    (0.0, (0.0, 0.0)),
    (2.5, (1.5, 2.0)),
    (6.0, (3.0, 5.0)),
    (10.0, (3.0, 6.0)),
])
def test_point_at_walks_along_segments(progress_m, point):
    assert Polyline(BENT).point_at(progress_m) == pytest.approx(point)


@pytest.mark.parametrize('position, progress_m', [
    ((1.5, 2.0), 2.5),
    ((5.0, 5.0), 6.0),
    ((-1.0, 0.0), 0.0),
    ((3.0, 9.0), 7.0),
])
def test_progress_is_measured_at_closest_point(position, progress_m):
    assert Polyline(BENT).progress(position) == pytest.approx(progress_m)


@pytest.mark.parametrize('distance_m, point', [(1.0, (2.1, 2.8)), (20.0, (3.0, 6.0))])
def test_ahead_of_walks_from_closest_point(distance_m, point):
    assert Polyline(BENT).ahead_of((1.5, 2.0), distance_m) == pytest.approx(point)


@pytest.mark.parametrize('position, remaining_m', [
    ((1.5, 2.0), 4.5),
    ((4.0, 6.0), 1.0),
    ((3.0, 6.0), 0.0),
])
def test_remaining_includes_gap_to_path(position, remaining_m):
    assert Polyline(BENT).remaining_m(position) == pytest.approx(remaining_m)


def test_single_point_polyline():
    line = Polyline([(1.0, 2.0)])
    assert line.progress((5.0, 5.0)) == 0.0
    assert line.point_at(3.0) == (1.0, 2.0)
    assert line.remaining_m((4.0, 6.0)) == pytest.approx(5.0)


def test_zero_length_segment_is_skipped():
    line = Polyline([(0.0, 0.0), (0.0, 0.0), (1.0, 0.0)])
    assert line.point_at(0.5) == pytest.approx((0.5, 0.0))
    assert line.progress((0.5, 1.0)) == pytest.approx(0.5)
