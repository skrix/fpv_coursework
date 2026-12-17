from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'fpv_coursework'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.json') + glob('config/*.yaml') + glob('config/*.rviz')
            + glob('config/*.sdf')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='skrix',
    maintainer_email='sawhikes@gmail.com',
    description='FPV Coursework: 52 - Weighted A*',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mission_node = fpv_coursework.main:main',
            'planner_node = fpv_coursework.planner_node:main',
            'metrics_node = fpv_coursework.metrics_node:main',
            'obstacle_node = fpv_coursework.obstacle_node:main',
        ],
    },
)
