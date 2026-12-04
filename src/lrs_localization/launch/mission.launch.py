import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('lrs_localization'), 'config', 'filter.yaml')
    return LaunchDescription([
        Node(package='lrs_localization', executable='estimator', parameters=[config], output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}),
        Node(package='lrs_assignment1', executable='mission_node', output='screen',
             parameters=[{'use_sim_time': True, 'mission_type': 'localization'}]),
    ])
