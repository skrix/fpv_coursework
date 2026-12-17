import os

from ament_index_python.packages import get_package_share_directory
from fpv_coursework.core.config import Config
from fpv_coursework.package_files import PackageFiles
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'fpv_coursework'
MISSION_DELAY_S = 20.0
SIM_TIME = {'use_sim_time': True}
VARIANT = Config.from_file(PackageFiles.settings())

ARGUMENTS = [
    DeclareLaunchArgument('sim', default_value='true',
                          description='start Gazebo, ArduPilot SITL and the ROS bridge'),
    DeclareLaunchArgument('rviz', default_value='true',
                          description='start RViz with the coursework view'),
    DeclareLaunchArgument('mission', default_value='true',
                          description='start the mission after the simulation has settled'),
    DeclareLaunchArgument('tolerance', default_value=str(VARIANT.waypoint_tolerance_m),
                          description='waypoint tolerance in m'),
    DeclareLaunchArgument('run_tag', default_value='',
                          description='name of the metrics run; empty uses the start time'),
]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        *ARGUMENTS,
        simulation(),
        rviz(),
        slam(),
        planner(),
        metrics(),
        mission_after_delay(),
    ])


def simulation() -> GroupAction:
    bringup = share_file('ardupilot_gz_bringup', 'launch', 'iris_maze.launch.py')
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup),
        launch_arguments={'rviz': 'false'}.items(),
    )
    return GroupAction([include], scoped=True, condition=IfCondition(argument('sim')))


def rviz() -> Node:
    config = share_file(PACKAGE, 'config', 'coursework.rviz')
    return Node(package='rviz2', executable='rviz2', arguments=['-d', config],
                parameters=[SIM_TIME], condition=IfCondition(argument('rviz')))


def slam() -> Node:
    config = share_file(PACKAGE, 'config', 'slam_toolbox.yaml')
    return Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                parameters=[config, SIM_TIME])


def planner() -> Node:
    return Node(package=PACKAGE, executable='planner_node', parameters=[SIM_TIME])


def metrics() -> Node:
    run_tag = {'run_tag': argument('run_tag')}
    return Node(package=PACKAGE, executable='metrics_node', parameters=[SIM_TIME, run_tag])


def mission_after_delay() -> TimerAction:
    tolerance = {'waypoint_tolerance_m': ParameterValue(argument('tolerance'), value_type=float)}
    mission = Node(package=PACKAGE, executable='mission_node', parameters=[SIM_TIME, tolerance])
    return TimerAction(period=MISSION_DELAY_S, actions=[mission],
                       condition=IfCondition(argument('mission')))


def share_file(package: str, *parts: str) -> str:
    return os.path.join(get_package_share_directory(package), *parts)


def argument(name: str) -> LaunchConfiguration:
    return LaunchConfiguration(name)
