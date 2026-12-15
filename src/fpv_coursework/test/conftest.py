import os
import sys

import pytest

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

if PACKAGE_ROOT not in sys.path:
    sys.path.insert(0, PACKAGE_ROOT)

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
