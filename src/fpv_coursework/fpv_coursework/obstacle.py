import argparse
import os
import subprocess

from ament_index_python.packages import get_package_share_directory

from .package_files import PACKAGE_NAME

MODEL_FILE = 'obstacle.sdf'
SPAWN_HEIGHT_M = 1.5
SPAWN_COMMAND = ['ros2', 'run', 'ros_gz_sim', 'create']


class Obstacle:

    @staticmethod
    def spawn(name: str, x_m: float, y_m: float, z_m: float = SPAWN_HEIGHT_M) -> int:
        model = os.path.join(get_package_share_directory(PACKAGE_NAME), 'config', MODEL_FILE)
        command = SPAWN_COMMAND + ['-name', name, '-x', str(x_m), '-y', str(y_m),
                                   '-z', str(z_m), '-file', model]
        return subprocess.run(command, check=False).returncode


def main(args=None) -> int:
    parser = argparse.ArgumentParser(description='Spawn an obstacle column in Gazebo.')
    parser.add_argument('name')
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('--z', type=float, default=SPAWN_HEIGHT_M)
    options = parser.parse_args(args)
    return Obstacle.spawn(options.name, options.x, options.y, options.z)
