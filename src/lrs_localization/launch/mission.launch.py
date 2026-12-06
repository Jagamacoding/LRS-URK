# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('lrs_localization'), 'config', 'filter.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('speed', default_value='0.5'),
        DeclareLaunchArgument('tolerance', default_value='0.25'),
        Node(package='lrs_localization', executable='estimator', parameters=[LaunchConfiguration('params_file')], output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}),
        Node(package='lrs_assignment1', executable='mission_node', output='screen',
             parameters=[{'use_sim_time': True, 'mission_type': 'localization',
                          'navigation_speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
                          'hard_tolerance': ParameterValue(LaunchConfiguration('tolerance'), value_type=float)}]),
    ])
