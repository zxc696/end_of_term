#!/usr/bin/env python3
"""Master integrated launch file for the end_of_term ROS2 final project.

Launches:
  1. Modified TurtleBot3 House in Gazebo + Leader Robot (Robot 1)
  2. Unified Nav2 Stack (AMCL + Map Server + A*/Dijkstra Planners + DWB/PurePursuit Controllers)
  3. Room, Mode & Algorithm Controller Node (end_of_term_navigation)
  4. Multi-Robot Follower (Robot 2 cyan/orange Waffle + TF2 Leader-Follower node)
  5. Autonomous Patrol Robot (Robot 3 emerald-green Waffle for bidirectional meeting / 雙向交會)
  6. Web-based HMI Dashboard (rosbridge_websocket :9090 + HTTP Server :8088 + Chinese Voice)
  7. Self-Built Local LLM AI Agent (end_of_term_agent using Ollama gemma3:4b)
  8. Interactive Keyboard Teleop Terminal (optional, auto-enabled on desktop) + RViz2
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.actions import PushRosNamespace


def generate_launch_description():
    os.environ.setdefault('TURTLEBOT3_MODEL', 'waffle')

    pkg_end_of_term = get_package_share_directory('end_of_term')
    pkg_tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    headless = LaunchConfiguration('headless', default='false')
    open_rviz = LaunchConfiguration('open_rviz', default='true')
    open_teleop_terminal = LaunchConfiguration('open_teleop_terminal', default='true')
    controller = LaunchConfiguration('controller', default='dwb')
    enable_robot_2 = LaunchConfiguration('enable_robot_2', default='true')
    enable_robot_3 = LaunchConfiguration('enable_robot_3', default='true')
    enable_drone = LaunchConfiguration('enable_drone', default='true')
    enable_web = LaunchConfiguration('enable_web', default='true')
    http_port = LaunchConfiguration('http_port', default='8088')
    video_port = LaunchConfiguration('video_port', default='8089')
    enable_navigation_node = LaunchConfiguration('enable_navigation_node', default='true')
    enable_agent = LaunchConfiguration('enable_agent', default='true')
    llm_provider = LaunchConfiguration('llm_provider', default='ollama')
    llm_url = LaunchConfiguration('llm_url', default='http://127.0.0.1:11434')
    llm_model = LaunchConfiguration('llm_model', default='gemma3:4b')
    warmup_agent = LaunchConfiguration('warmup_agent', default='true')

    x_pose = LaunchConfiguration('x_pose', default='-3.0')
    y_pose = LaunchConfiguration('y_pose', default='1.0')
    r2_x_pose = LaunchConfiguration('r2_x_pose', default='-4.0')
    r2_y_pose = LaunchConfiguration('r2_y_pose', default='1.0')
    r3_x_pose = LaunchConfiguration('r3_x_pose', default='2.90')
    r3_y_pose = LaunchConfiguration('r3_y_pose', default='0.40')
    r3_yaw = LaunchConfiguration('r3_yaw', default='3.14159')
    drone_x_pose = LaunchConfiguration('drone_x_pose', default='-3.60')
    drone_y_pose = LaunchConfiguration('drone_y_pose', default='3.80')
    drone_z_pose = LaunchConfiguration('drone_z_pose', default='1.10')
    drone_yaw = LaunchConfiguration('drone_yaw', default='1.5708')

    default_map = os.path.join(pkg_end_of_term, 'map', 'end_of_term_house.yaml')
    map_file = LaunchConfiguration('map', default=default_map)

    follower_sdf = os.path.join(
        pkg_end_of_term, 'models', 'end_of_term_follower', 'model.sdf'
    )
    patrol_sdf = os.path.join(
        pkg_end_of_term, 'models', 'end_of_term_patrol', 'model.sdf'
    )
    urdf_path = os.path.join(pkg_tb3_gazebo, 'urdf', 'turtlebot3_waffle.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as infp:
        robot_desc = infp.read()

    # 1. Modified Gazebo House + Leader Robot (Robot 1)
    house_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_end_of_term, 'launch', 'end_of_term_house.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'headless': headless,
            'x_pose': x_pose,
            'y_pose': y_pose,
        }.items(),
    )

    # 2. Unified Nav2 Stack (A*/Dijkstra + DWB/PurePursuit) + AMCL + Map Server + RViz2
    nav2_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_end_of_term, 'launch', 'end_of_term_nav2.launch.py')
                ),
                launch_arguments={
                    'map': map_file,
                    'use_sim_time': use_sim_time,
                    'open_rviz': open_rviz,
                }.items(),
            )
        ],
    )

    # 3. Room, Mode & Algorithm Navigation Control Node
    nav_controller_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='end_of_term',
                executable='end_of_term_navigation',
                name='end_of_term_navigation',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'enable_keyboard': True,
                    'default_controller': controller,
                }],
                condition=IfCondition(enable_navigation_node),
                output='screen',
            )
        ],
    )

    # 4. Multi-Robot Follower (Robot 2) under namespace /robot_2
    robot_2_group = TimerAction(
        period=4.0,
        actions=[
            GroupAction(
                condition=IfCondition(enable_robot_2),
                actions=[
                    Node(
                        package='tf2_ros',
                        executable='static_transform_publisher',
                        name='map_to_robot2_odom_tf',
                        arguments=[
                            '--x', '0', '--y', '0', '--z', '0',
                            '--roll', '0', '--pitch', '0', '--yaw', '0',
                            '--frame-id', 'map',
                            '--child-frame-id', 'robot_2/odom',
                        ],
                    ),
                    Node(
                        package='gazebo_ros',
                        executable='spawn_entity.py',
                        name='spawn_robot_2',
                        arguments=[
                            '-entity', 'robot_2',
                            '-file', follower_sdf,
                            '-x', r2_x_pose,
                            '-y', r2_y_pose,
                            '-z', '0.01',
                        ],
                        output='screen',
                    ),
                    GroupAction([
                        PushRosNamespace('robot_2'),
                        Node(
                            package='robot_state_publisher',
                            executable='robot_state_publisher',
                            name='robot_state_publisher',
                            parameters=[{
                                'use_sim_time': use_sim_time,
                                'robot_description': robot_desc,
                                'frame_prefix': 'robot_2/',
                            }],
                            output='screen',
                        ),
                        Node(
                            package='end_of_term',
                            executable='end_of_term_follower',
                            name='end_of_term_follower',
                            parameters=[{
                                'use_sim_time': use_sim_time,
                                'my_frame': 'robot_2/base_footprint',
                                'leader_frame': 'base_footprint',
                                'scan_topic': 'scan',
                                'cmd_vel_topic': 'cmd_vel',
                                'follow_distance': 0.75,
                                'safety_distance': 0.42,
                                'max_linear_vel': 0.44,
                                'max_angular_vel': 1.80,
                                'kp_linear': 0.85,
                                'kp_angular': 1.90,
                            }],
                            output='screen',
                        ),
                    ]),
                ],
            )
        ],
    )

    # 5. Autonomous Patrol Robot (Robot 3) under namespace /robot_3 for Bidirectional Meeting (雙向交會)
    robot_3_group = TimerAction(
        period=5.0,
        actions=[
            GroupAction(
                condition=IfCondition(enable_robot_3),
                actions=[
                    Node(
                        package='tf2_ros',
                        executable='static_transform_publisher',
                        name='map_to_robot3_odom_tf',
                        arguments=[
                            '--x', '0', '--y', '0', '--z', '0',
                            '--roll', '0', '--pitch', '0', '--yaw', '0',
                            '--frame-id', 'map',
                            '--child-frame-id', 'robot_3/odom',
                        ],
                    ),
                    Node(
                        package='gazebo_ros',
                        executable='spawn_entity.py',
                        name='spawn_robot_3',
                        arguments=[
                            '-entity', 'robot_3',
                            '-file', patrol_sdf,
                            '-x', r3_x_pose,
                            '-y', r3_y_pose,
                            '-z', '0.01',
                            '-Y', r3_yaw,
                        ],
                        output='screen',
                    ),
                    GroupAction([
                        PushRosNamespace('robot_3'),
                        Node(
                            package='robot_state_publisher',
                            executable='robot_state_publisher',
                            name='robot_state_publisher',
                            parameters=[{
                                'use_sim_time': use_sim_time,
                                'robot_description': robot_desc,
                                'frame_prefix': 'robot_3/',
                            }],
                            output='screen',
                        ),
                        Node(
                            package='end_of_term',
                            executable='end_of_term_patrol',
                            name='end_of_term_patrol',
                            parameters=[{
                                'use_sim_time': use_sim_time,
                                'my_frame': 'robot_3/base_footprint',
                                'cruise_speed': 0.36,
                                'max_angular_vel': 1.50,
                                'meeting_detect_dist': 1.25,
                                'yield_dist': 0.52,
                                'obstacle_dist': 0.45,
                            }],
                            output='screen',
                        ),
                    ]),
                ],
            )
        ],
    )

    # 5b. Quadcopter UAV Drone (/drone) — Wall-collision physics, window pass-through, 2.50m ceiling
    drone_launch = TimerAction(
        period=5.5,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_end_of_term, 'launch', 'end_of_term_drone.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'drone_x_pose': drone_x_pose,
                    'drone_y_pose': drone_y_pose,
                    'drone_z_pose': drone_z_pose,
                    'drone_yaw': drone_yaw,
                }.items(),
                condition=IfCondition(enable_drone),
            )
        ],
    )

    # 6. Web-based HMI Dashboard (HTTP :8088 + rosbridge :9090 + Drone Console /drone.html + FPV :8089)
    web_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_end_of_term, 'launch', 'end_of_term_web.launch.py')
        ),
        launch_arguments={
            'http_port': http_port,
            'video_port': video_port,
        }.items(),
        condition=IfCondition(enable_web),
    )

    # 7. Self-Built Local LLM AI Agent (Ollama gemma3:4b)
    agent_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_end_of_term, 'launch', 'end_of_term_agent.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'llm_provider': llm_provider,
                    'llm_url': llm_url,
                    'llm_model': llm_model,
                    'warmup_on_start': warmup_agent,
                }.items(),
                condition=IfCondition(enable_agent),
            )
        ],
    )

    # 8. Interactive Keyboard Teleop Window (only when desktop GUI is active)
    teleop_terminal = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'gnome-terminal',
                    '--wait',
                    '--title=end_of_term Keyboard Teleop (WASD / Arrows / 1-9)',
                    '--',
                    'ros2', 'run', 'end_of_term', 'end_of_term_teleop.py',
                ],
                condition=IfCondition(PythonExpression([
                    "'", open_teleop_terminal, "'.lower() == 'true' and '",
                    headless, "'.lower() != 'true'"
                ])),
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('open_rviz', default_value='true'),
        DeclareLaunchArgument(
            'open_teleop_terminal', default_value='true',
            description='Open dedicated gnome-terminal window for WASD/Arrow keyboard teleop'),
        DeclareLaunchArgument(
            'controller', default_value='dwb',
            description='Initial Nav2 controller: dwb or rpp (can also be switched live on Web HMI)'),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('x_pose', default_value='-3.0'),
        DeclareLaunchArgument('y_pose', default_value='1.0'),
        DeclareLaunchArgument('r2_x_pose', default_value='-4.0'),
        DeclareLaunchArgument('r2_y_pose', default_value='1.0'),
        DeclareLaunchArgument('r3_x_pose', default_value='2.90'),
        DeclareLaunchArgument('r3_y_pose', default_value='0.40'),
        DeclareLaunchArgument('r3_yaw', default_value='3.14159'),
        DeclareLaunchArgument('drone_x_pose', default_value='-3.60'),
        DeclareLaunchArgument('drone_y_pose', default_value='3.80'),
        DeclareLaunchArgument('drone_z_pose', default_value='1.10'),
        DeclareLaunchArgument('drone_yaw', default_value='1.5708'),
        DeclareLaunchArgument('enable_robot_2', default_value='true'),
        DeclareLaunchArgument('enable_robot_3', default_value='true'),
        DeclareLaunchArgument('enable_drone', default_value='true'),
        DeclareLaunchArgument('enable_web', default_value='true'),
        DeclareLaunchArgument('http_port', default_value='8088'),
        DeclareLaunchArgument('video_port', default_value='8089'),
        DeclareLaunchArgument('enable_navigation_node', default_value='true'),
        DeclareLaunchArgument('enable_agent', default_value='true'),
        DeclareLaunchArgument('llm_provider', default_value='ollama'),
        DeclareLaunchArgument('llm_url', default_value='http://127.0.0.1:11434'),
        DeclareLaunchArgument('llm_model', default_value='gemma3:4b'),
        DeclareLaunchArgument('warmup_agent', default_value='true'),
        house_launch,
        nav2_launch,
        nav_controller_node,
        robot_2_group,
        robot_3_group,
        drone_launch,
        web_launch,
        agent_launch,
        teleop_terminal,
    ])
