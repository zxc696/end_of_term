#!/usr/bin/env python3
"""Web-based HMI Dashboard launch (rosbridge_websocket + HTTP server) for end_of_term."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_end_of_term = get_package_share_directory('end_of_term')
    web_dir = os.path.join(pkg_end_of_term, 'web')

    http_port = LaunchConfiguration('http_port', default='8088')
    ws_port = LaunchConfiguration('ws_port', default='9090')
    video_port = LaunchConfiguration('video_port', default='8089')
    enable_video_server = LaunchConfiguration('enable_video_server', default='true')
    bind_addr = LaunchConfiguration('bind_addr', default='0.0.0.0')

    web_server_node = Node(
        package='end_of_term',
        executable='end_of_term_web_server.py',
        name='end_of_term_web_server',
        arguments=[
            '--port', http_port,
            '--bind', bind_addr,
            '--dir', web_dir,
        ],
        output='screen',
    )

    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        parameters=[{
            'port': ParameterValue(ws_port, value_type=int),
            'address': '',
            'delay_between_messages': 0.0,
            'max_message_size': 10000000,
        }],
        output='screen',
    )

    rosapi_node = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        output='screen',
    )

    video_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        name='end_of_term_video_server',
        parameters=[{
            'port': ParameterValue(video_port, value_type=int),
            'address': bind_addr,
            'server_threads': 2,
            'ros_threads': 2,
        }],
        condition=IfCondition(enable_video_server),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('http_port', default_value='8088'),
        DeclareLaunchArgument('ws_port', default_value='9090'),
        DeclareLaunchArgument('video_port', default_value='8089'),
        DeclareLaunchArgument('enable_video_server', default_value='true'),
        DeclareLaunchArgument('bind_addr', default_value='0.0.0.0'),
        web_server_node,
        rosbridge_node,
        rosapi_node,
        video_server_node,
    ])
