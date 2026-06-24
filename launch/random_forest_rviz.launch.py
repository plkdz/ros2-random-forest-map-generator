import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import launch_ros.actions


def generate_launch_description():
    random_forest_node = launch_ros.actions.Node(
        package='map_generator',
        executable='random_forest',
        name='random_forest',
        output='screen',
        parameters=[{
            'obstacle/min_cylinder_center_distance': 1.0,
            'obstacle/min_ring_center_distance': 1.0,
            'obstacle/min_cross_type_center_distance': 1.0,
            'obstacle/max_position_sample_attempt_count': 1000,
        }],
    )

    rviz_config_path = os.path.join(
        get_package_share_directory('map_generator'),
        'config',
        'random_forest.rviz',
    )
    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['--display-config', rviz_config_path],
    )

    return LaunchDescription([
        random_forest_node,
        rviz_node,
    ])
