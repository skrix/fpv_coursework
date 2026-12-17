from fpv_coursework import obstacle
import pytest


class RecordedRun:

    def __init__(self, returncode=0) -> None:
        self.commands = []
        self.returncode = returncode

    def __call__(self, command, check):
        self.commands.append(command)
        return self


@pytest.fixture
def run(monkeypatch):
    recorded = RecordedRun()
    monkeypatch.setattr(obstacle.subprocess, 'run', recorded)
    monkeypatch.setattr(obstacle, 'get_package_share_directory', lambda name: f'/share/{name}')
    return recorded


def test_spawns_model_from_package_at_position(run):
    assert obstacle.main(['box1', '-3.2', '0.5']) == 0
    assert run.commands == [[
        'ros2', 'run', 'ros_gz_sim', 'create', '-name', 'box1', '-x', '-3.2', '-y', '0.5',
        '-z', '1.5', '-file', '/share/fpv_coursework/config/obstacle.sdf']]


def test_takes_height_option(run):
    obstacle.main(['box1', '1', '2', '--z', '0.8'])
    assert run.commands[0][10:12] == ['-z', '0.8']


def test_returns_spawn_exit_code(run):
    run.returncode = 1
    assert obstacle.main(['box1', '1', '2']) == 1


@pytest.mark.parametrize('args', [[], ['box1', '1'], ['box1', 'left', '2']])
def test_rejects_bad_arguments(run, args):
    with pytest.raises(SystemExit):
        obstacle.main(args)
    assert run.commands == []
