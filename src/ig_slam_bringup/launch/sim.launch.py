#!/usr/bin/env python3
"""Launch Gazebo Harmonic simulation with TurtleBot3, ros_gz_bridge, and ground-truth pose."""

import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ig_slam_bringup.experiment_config import (
    default_experiment_config_path,
    load_experiment_config,
)


def _gazebo_exit(event, context):
    # Jazzy ros_gz_sim uses ExecuteProcess(name='gazebo') for server and GUI.
    # Launch appends a numeric instance ID. Ignore unrelated exits (e.g. spawn).
    if context.is_shutdown or not re.fullmatch(r'gazebo-\d+', event.process_name):
        return
    # LaunchService converts handler exceptions to a failed launch and a
    # coordinated shutdown, even when a required process unexpectedly exits 0.
    raise RuntimeError(
        f'Required Gazebo process {event.process_name} exited unexpectedly '
        f'(status {event.returncode})'
    )


def _launch_setup(context, *args, **kwargs):
    pkg_bringup = get_package_share_directory('ig_slam_bringup')
    pkg_tb3_gz = get_package_share_directory('turtlebot3_gazebo')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    tb3_model = 'waffle_pi'
    os.environ['TURTLEBOT3_MODEL'] = tb3_model

    exp_cfg_path = LaunchConfiguration('experiment_config').perform(context)
    exp_cfg = load_experiment_config(exp_cfg_path)
    init_pose = exp_cfg.get('initial_pose', {})

    world_arg = LaunchConfiguration('world').perform(context) or str(exp_cfg['world'])
    world_presets = {
        'house': os.path.join(pkg_bringup, 'worlds', 'turtlebot3_house.world'),
        'world': os.path.join(pkg_bringup, 'worlds', 'turtlebot3_world.world'),
    }
    world_path = world_presets.get(world_arg, world_arg)

    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose').perform(context) or str(init_pose.get('x', -2.0))
    y_pose = LaunchConfiguration('y_pose').perform(context) or str(init_pose.get('y', -0.5))
    yaw = LaunchConfiguration('yaw').perform(context) or str(init_pose.get('yaw', 0.0))

    model_sdf_path = os.path.join(pkg_tb3_gz, 'models', 'turtlebot3_waffle_pi', 'model.sdf')
    bridge_config_path = os.path.join(pkg_bringup, 'config', 'bridge_waffle_pi.yaml')

    set_gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(pkg_tb3_gz, 'models'),
    )

    headless_flag = LaunchConfiguration('headless').perform(context).lower() == 'true'
    gzserver_args = (
        f'-r -s --headless-rendering -v2 {world_path}'
        if headless_flag
        else f'-r -s -v2 {world_path}'
    )

    # Replace the wrapper's unconditional Shutdown() with one shared guard.
    gazebo_guard = RegisterEventHandler(OnProcessExit(on_exit=_gazebo_exit))
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': gzserver_args,
            'on_exit_shutdown': 'false',
        }.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')
        ),
        condition=UnlessCondition(headless),
        launch_arguments={
            'gz_args': '-g -v2',
            'on_exit_shutdown': 'false',
        }.items(),
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb3_gz, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', tb3_model,
            '-file', model_sdf_path,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-Y', yaw,
        ],
        output='screen',
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p', f'config_file:={bridge_config_path}',
        ],
        output='screen',
    )

    ground_truth_node = Node(
        package='ig_slam_bringup',
        executable='ground_truth_pose_node',
        name='ground_truth_pose_node',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'robot_name': tb3_model,
                'input_topic': '/gazebo/dynamic_poses',
            }
        ],
        output='screen',
    )

    image_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/camera/image_raw'],
        output='screen',
    )

    return [
        set_gz_resource_path,
        gazebo_guard,
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
        image_bridge,
        ground_truth_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'experiment_config',
            default_value=default_experiment_config_path(),
            description='Path to shared experiment YAML configuration.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='',
            description='Simulation world preset ("house", "world") or .world path; defaults to experiment_config.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server without GUI client when true.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use Gazebo simulation clock.',
        ),
        DeclareLaunchArgument(
            'x_pose',
            default_value='',
            description='Initial robot X position in Gazebo world frame; defaults to experiment_config.',
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='',
            description='Initial robot Y position in Gazebo world frame; defaults to experiment_config.',
        ),
        DeclareLaunchArgument(
            'yaw',
            default_value='',
            description='Initial robot yaw orientation (radians) in Gazebo world frame; defaults to experiment_config.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
