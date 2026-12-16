import os

from ament_index_python.packages import get_package_share_directory

PACKAGE_NAME = 'fpv_coursework'


class PackageFiles:

    @staticmethod
    def settings() -> str:
        return os.path.join(get_package_share_directory(PACKAGE_NAME), 'config', 'settings.json')
