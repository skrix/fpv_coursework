from fpv_coursework.core.path_shape import PathShape


def test_counts_straight_and_diagonal_moves():
    cells = [(0, 0), (0, 1), (1, 2), (2, 3), (2, 4)]
    assert PathShape.transitions(cells) == (2, 2)


def test_short_paths_have_no_moves():
    assert PathShape.transitions([]) == (0, 0)
    assert PathShape.transitions([(3, 3)]) == (0, 0)


def test_counts_direction_changes():
    points = [(0.0, 0.0), (1.0, 0.0), (2.0, 1.0), (2.0, 3.0)]
    assert PathShape.turns(points) == 2


def test_straight_line_has_no_turns():
    assert PathShape.turns([(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)]) == 0
    assert PathShape.turns([(0.0, 0.0), (1.0, 0.0)]) == 0
