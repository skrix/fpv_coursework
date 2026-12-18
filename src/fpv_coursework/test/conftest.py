import importlib.util
import os
import sys
import types

import pytest

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

if PACKAGE_ROOT not in sys.path:
    sys.path.insert(0, PACKAGE_ROOT)

ARDUPILOT_TYPES = {'msg': ['Status'], 'srv': ['ArmMotors', 'ModeSwitch', 'Takeoff']}


def _ardupilot_type(name: str) -> type:
    return type(name, (), {'Request': type('Request', (), {})})


def _stub_ardupilot_msgs() -> None:
    if importlib.util.find_spec('ardupilot_msgs') is not None:
        return
    package = types.ModuleType('ardupilot_msgs')
    sys.modules['ardupilot_msgs'] = package
    for kind, names in ARDUPILOT_TYPES.items():
        module = types.ModuleType(f'ardupilot_msgs.{kind}')
        for name in names:
            setattr(module, name, _ardupilot_type(name))
        setattr(package, kind, module)
        sys.modules[module.__name__] = module


_stub_ardupilot_msgs()

SETTINGS_PATH = os.path.join(PACKAGE_ROOT, 'config', 'settings.json')

CELL_VALUES = {'.': 0, '#': 100, '?': -1}


@pytest.fixture
def grid_from_rows():
    from fpv_coursework.core.grid import Grid

    def build(rows: list[str], resolution: float = 1.0,
              origin: tuple[float, float] = (0.0, 0.0)) -> Grid:
        data = [CELL_VALUES[symbol] for row in rows for symbol in row]
        return Grid(resolution, len(rows[0]), len(rows), origin[0], origin[1], data)

    return build


@pytest.fixture
def settings_path() -> str:
    return SETTINGS_PATH


@pytest.fixture
def config(settings_path):
    from fpv_coursework.core.config import Config

    return Config.from_file(settings_path)


@pytest.fixture
def ros(monkeypatch, settings_path):
    import rclpy

    from fpv_coursework.package_files import PackageFiles

    monkeypatch.setattr(PackageFiles, 'settings', staticmethod(lambda: settings_path))
    rclpy.init()
    yield
    rclpy.shutdown()


class Recorder:

    def __init__(self) -> None:
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


@pytest.fixture
def recorder():
    return Recorder
