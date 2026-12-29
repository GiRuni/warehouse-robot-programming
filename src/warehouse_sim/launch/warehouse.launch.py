import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('warehouse_sim')
    share = get_package_share_directory('warehouse_sim')

    world = PathJoinSubstitution([pkg, 'worlds', 'warehouse_world.sdf'])
    model = PathJoinSubstitution([pkg, 'models', 'warehouse_robot', 'model.sdf'])
    bridge_cfg = PathJoinSubstitution([pkg, 'config', 'bridge.yaml'])
    rviz_cfg = os.path.join(share, 'rviz', 'warehouse.rviz')

    with open(os.path.join(share, 'urdf', 'warehouse_robot.urdf')) as f:
        urdf = f.read()

    # Gazebo, running from the start (-r). With headless:=true only the server
    # runs (-s): no Gazebo window, much lighter on a slow machine.
    gz_flags = PythonExpression(
        ["'-r -s ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': [gz_flags, world]}.items(),
    )

    # The robot is spawned on the charger, at the origin and facing +x
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-name', 'warehouse_robot', '-file', model,
                   '-x', '0', '-y', '0', '-z', '0.05', '-Y', '0'],
        output='screen',
    )

    # Topics that cross between Gazebo and ROS 2
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg}],
        output='screen',
    )

    # URDF and joint states give the wheel frames
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}],
        output='screen',
    )

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    # Navigator, battery, order manager and RViz markers
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('warehouse_control'), 'launch',
                                  'control.launch.py'])),
        condition=IfCondition(LaunchConfiguration('control')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('control', default_value='true',
                              description='Start the control nodes'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its window'),
        gz_sim,
        spawn,
        bridge,
        rsp,
        rviz,
        control,
    ])
