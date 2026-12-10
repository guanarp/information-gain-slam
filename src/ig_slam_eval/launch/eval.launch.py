#!/usr/bin/env python3
"""Launch the evaluation data logger with centralized experiment config."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ig_slam_bringup.experiment_config import default_experiment_config_path


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'experiment_config',
            default_value=default_experiment_config_path(),
            description='Path to shared experiment YAML configuration.',
        ),
        DeclareLaunchArgument(
            'output_dir',
            default_value='runs',
            description='Root directory where trial subdirectories are created.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='',
            description='World name override for run metadata (empty = use experiment_config).',
        ),
        DeclareLaunchArgument(
            'policy',
            default_value='',
            description='Policy name override for run metadata (empty = use experiment_config).',
        ),
        DeclareLaunchArgument(
            'policy_seed',
            default_value='-1',
            description='Policy RNG seed override for run metadata (-1 = use experiment_config).',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock.',
        ),
        Node(
            package='ig_slam_eval',
            executable='eval_logger_node',
            name='eval_logger_node',
            parameters=[
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool
                    ),
                    'experiment_config': LaunchConfiguration('experiment_config'),
                    'output_dir': LaunchConfiguration('output_dir'),
                    'world': LaunchConfiguration('world'),
                    'policy': LaunchConfiguration('policy'),
                    'policy_seed': ParameterValue(
                        LaunchConfiguration('policy_seed'), value_type=int
                    ),
                }
            ],
            output='screen',
        ),
    ])
