#!/usr/bin/env python3
"""Nav2 + AMCL + Map Server launch for end_of_term.

Loads BOTH DWB and Regulated Pure Pursuit controllers plus BOTH A* and Dijkstra planners
simultaneously via a dynamic Behavior Tree so algorithms can be switched live without restart.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _launch_nav2(context, *_args, **_kwargs):
    pkg_end_of_term = get_package_share_directory('end_of_term')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    map_file = LaunchConfiguration('map').perform(context)
    params_override = LaunchConfiguration('params_file').perform(context).strip()
    open_rviz = LaunchConfiguration('open_rviz')

    base_params = (
        params_override
        if params_override
        else os.path.join(pkg_end_of_term, 'param', 'end_of_term_waffle.yaml')
    )
    bt_xml_path = os.path.join(
        pkg_end_of_term, 'behavior_trees', 'end_of_term_nav_to_pose.xml'
    )

    configured_params = RewrittenYaml(
        source_file=base_params,
        param_rewrites={
            'use_sim_time': use_sim_time,
            'default_nav_to_pose_bt_xml': bt_xml_path,
        },
        convert_types=True,
    )

    rviz_config = os.path.join(pkg_end_of_term, 'rviz', 'end_of_term_nav.rviz')

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'autostart': 'true',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time.lower() == 'true'}],
        condition=IfCondition(open_rviz),
        output='screen',
    )

    return [nav2_bringup, rviz_node]


def generate_launch_description():
    pkg_end_of_term = get_package_share_directory('end_of_term')
    default_map = os.path.join(pkg_end_of_term, 'map', 'end_of_term_house.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Full path to occupancy grid map yaml file'),
        DeclareLaunchArgument(
            'params_file',
            default_value='',
            description='Optional explicit override path for Nav2 params yaml'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock if true'),
        DeclareLaunchArgument(
            'open_rviz',
            default_value='true',
            description='Launch RViz2 visualization if true'),
        OpaqueFunction(function=_launch_nav2),
    ])
