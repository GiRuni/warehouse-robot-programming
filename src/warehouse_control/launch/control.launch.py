import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('warehouse_control')
    params = os.path.join(share, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='warehouse_control', executable='go_to_point_server',
            parameters=[params], output='screen',
        ),
        Node(
            package='warehouse_control', executable='battery_simulator',
            parameters=[params], output='screen',
        ),
        Node(
            package='warehouse_control', executable='order_manager',
            parameters=[params], output='screen',
        ),
        Node(
            package='warehouse_control', executable='rviz_markers',
            parameters=[params], output='screen',
        ),
    ])
