#!/usr/bin/env python3
"""Spawn the end_of_term UAV Quadcopter Drone into Gazebo + Robot State Publisher for RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import PushRosNamespace


def generate_launch_description():
    pkg_end_of_term = get_package_share_directory('end_of_term')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    drone_x = LaunchConfiguration('drone_x_pose', default='-3.60')
    drone_y = LaunchConfiguration('drone_y_pose', default='3.80')
    drone_z = LaunchConfiguration('drone_z_pose', default='1.10')
    drone_yaw = LaunchConfiguration('drone_yaw', default='1.5708')

    drone_sdf = os.path.join(
        pkg_end_of_term, 'models', 'end_of_term_drone', 'model.sdf'
    )
    drone_urdf = os.path.join(
        pkg_end_of_term, 'models', 'end_of_term_drone', 'drone.urdf'
    )
    with open(drone_urdf, 'r', encoding='utf-8') as infp:
        drone_desc = infp.read()

    spawn_drone = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_drone',
        arguments=[
            '-entity', 'end_of_term_drone',
            '-file', drone_sdf,
            '-x', drone_x,
            '-y', drone_y,
            '-z', drone_z,
            '-Y', drone_yaw,
        ],
        output='screen',
    )

    drone_rsp = GroupAction([
        PushRosNamespace('drone'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': drone_desc,
                'frame_prefix': 'drone/',
            }],
            output='screen',
        ),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('drone_x_pose', default_value='-3.60'),
        DeclareLaunchArgument('drone_y_pose', default_value='3.80'),
        DeclareLaunchArgument('drone_z_pose', default_value='1.10'),
        DeclareLaunchArgument('drone_yaw', default_value='1.5708'),
        spawn_drone,
        drone_rsp,
    ])
