#!/usr/bin/env python3
"""Modified TurtleBot3 House Gazebo launch for end_of_term."""

import os

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    os.environ.setdefault('TURTLEBOT3_MODEL', 'waffle')

    pkg_end_of_term = get_package_share_directory('end_of_term')
    pkg_end_of_term_prefix = get_package_prefix('end_of_term')
    pkg_tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # Ensure Gazebo can resolve both end_of_term custom models/plugins and turtlebot3 models
    extra_model_paths = os.pathsep.join([
        os.path.join(pkg_end_of_term, 'models'),
        os.path.join(pkg_tb3_gazebo, 'models'),
    ])
    extra_plugin_path = os.path.join(pkg_end_of_term_prefix, 'lib')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    if extra_model_paths not in existing_model_path:
        os.environ['GAZEBO_MODEL_PATH'] = (
            extra_model_paths + os.pathsep + existing_model_path
            if existing_model_path else extra_model_paths
        )
    existing_plugin_path = os.environ.get('GAZEBO_PLUGIN_PATH', '')
    if extra_plugin_path not in existing_plugin_path:
        os.environ['GAZEBO_PLUGIN_PATH'] = (
            extra_plugin_path + os.pathsep + existing_plugin_path
            if existing_plugin_path else extra_plugin_path
        )

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='-3.0')
    y_pose = LaunchConfiguration('y_pose', default='1.0')
    headless = LaunchConfiguration('headless', default='false')

    world = os.path.join(pkg_end_of_term, 'worlds', 'end_of_term_house.world')
    tb3_launch_dir = os.path.join(pkg_tb3_gazebo, 'launch')

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items(),
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        ),
        condition=UnlessCondition(headless),
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'x_pose', default_value='-3.0',
            description='Initial X position of TurtleBot3 Leader'),
        DeclareLaunchArgument(
            'y_pose', default_value='1.0',
            description='Initial Y position of TurtleBot3 Leader'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run Gazebo without GUI client when true'),
        AppendEnvironmentVariable(
            name='GAZEBO_MODEL_PATH',
            value=extra_model_paths),
        AppendEnvironmentVariable(
            name='GAZEBO_PLUGIN_PATH',
            value=extra_plugin_path),
        gzserver_cmd,
        gzclient_cmd,
        robot_state_publisher_cmd,
        spawn_turtlebot_cmd,
    ])
