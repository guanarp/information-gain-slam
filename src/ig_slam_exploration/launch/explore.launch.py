#!/usr/bin/env python3
"""Launch the shared autonomous exploration node with centralized experiment config."""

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
            'policy',
            default_value='',
            description='Exploration policy override (empty = use experiment_config).',
        ),
        DeclareLaunchArgument(
            'policy_seed',
            default_value='-1',
            description='Policy RNG seed override (-1 = use experiment_config).',
        ),
        DeclareLaunchArgument(
            'experiment_duration_sec',
            default_value='-1.0',
            description='Experiment duration budget override in seconds (-1 = use experiment_config).',
        ),
        DeclareLaunchArgument(
            'goal_timeout_sec',
            default_value='-1.0',
            description='Per-goal navigation timeout override in seconds (-1 = use experiment_config).',
        ),
        DeclareLaunchArgument(
            'frontier_diagnostics',
            default_value='false',
            description='Log frontier generation, reachability and selected goal geometry.',
        ),
        DeclareLaunchArgument(
            'max_goals',
            default_value='0',
            description='Optional max succeeded goals limit (0 = unlimited).',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock.',
        ),
        Node(
            package='ig_slam_exploration',
            executable='explorer_node',
            name='explorer_node',
            parameters=[
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool
                    ),
                    'experiment_config': LaunchConfiguration('experiment_config'),
                    'policy': LaunchConfiguration('policy'),
                    'policy_seed': ParameterValue(
                        LaunchConfiguration('policy_seed'), value_type=int
                    ),
                    'experiment_duration_sec': ParameterValue(
                        LaunchConfiguration('experiment_duration_sec'), value_type=float
                    ),
                    'goal_timeout_sec': ParameterValue(
                        LaunchConfiguration('goal_timeout_sec'), value_type=float
                    ),
                    'frontier_diagnostics': ParameterValue(
                        LaunchConfiguration('frontier_diagnostics'), value_type=bool
                    ),
                    'max_goals': ParameterValue(
                        LaunchConfiguration('max_goals'), value_type=int
                    ),
                }
            ],
            output='screen',
        ),
    ])
