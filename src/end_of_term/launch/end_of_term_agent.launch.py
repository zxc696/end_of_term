#!/usr/bin/env python3
"""Standalone launch file for the end_of_term Self-Built Local LLM AI Agent."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    llm_provider = LaunchConfiguration('llm_provider', default='ollama')
    llm_url = LaunchConfiguration('llm_url', default='http://127.0.0.1:11434')
    llm_model = LaunchConfiguration('llm_model', default='gemma3:4b')
    llm_temperature = LaunchConfiguration('llm_temperature', default='0.1')
    max_steps = LaunchConfiguration('max_steps', default='10')
    nav_timeout_sec = LaunchConfiguration('nav_timeout_sec', default='90.0')
    warmup_on_start = LaunchConfiguration('warmup_on_start', default='true')

    agent_node = Node(
        package='end_of_term',
        executable='end_of_term_agent_node.py',
        name='end_of_term_agent',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'llm_provider': llm_provider,
            'llm_url': llm_url,
            'llm_model': llm_model,
            'llm_temperature': ParameterValue(llm_temperature, value_type=float),
            'max_steps': ParameterValue(max_steps, value_type=int),
            'nav_timeout_sec': ParameterValue(nav_timeout_sec, value_type=float),
            'warmup_on_start': ParameterValue(warmup_on_start, value_type=bool),
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'llm_provider', default_value='ollama',
            description='Local LLM backend: ollama or openai_compat'),
        DeclareLaunchArgument(
            'llm_url', default_value='http://127.0.0.1:11434',
            description='Base URL of Ollama or OpenAI-compatible local LLM server'),
        DeclareLaunchArgument(
            'llm_model', default_value='gemma3:4b',
            description='Local LLM model name (default: gemma3:4b)'),
        DeclareLaunchArgument('llm_temperature', default_value='0.1'),
        DeclareLaunchArgument('max_steps', default_value='10'),
        DeclareLaunchArgument('nav_timeout_sec', default_value='90.0'),
        DeclareLaunchArgument(
            'warmup_on_start', default_value='true',
            description='Pre-load local LLM into RAM at startup to eliminate first-query delay'),
        agent_node,
    ])
