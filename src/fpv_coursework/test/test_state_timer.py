from fpv_coursework.core.state_timer import StateTimer
import pytest


def test_elapsed_counts_from_entering_the_state():
    timer = StateTimer()
    timer.update('takeoff', 10.0)
    assert timer.elapsed_s(12.5) == pytest.approx(2.5)


def test_same_state_keeps_entry_time():
    timer = StateTimer()
    timer.update('takeoff', 10.0)
    timer.update('takeoff', 11.0)
    assert timer.elapsed_s(13.0) == pytest.approx(3.0)


def test_new_state_restarts_timer():
    timer = StateTimer()
    timer.update('takeoff', 10.0)
    timer.update('follow', 20.0)
    assert timer.elapsed_s(21.0) == pytest.approx(1.0)
