"""Bring up the Helios 32 driver, the map accumulator, and (optionally) RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('room_mapper')
    config_path = PathJoinSubstitution([pkg_share, 'config', 'helios32.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'mapping.rviz'])

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('leaf_size', default_value='0.02',
                              description='Map voxel size in meters'),
        DeclareLaunchArgument('max_range', default_value='30.0',
                              description='Ignore points beyond this range (m)'),

        Node(
            package='rslidar_sdk',
            executable='rslidar_sdk_node',
            name='rslidar_sdk_node',
            output='screen',
            parameters=[{'config_path': config_path}],
        ),

        Node(
            package='room_mapper',
            executable='cloud_accumulator',
            name='cloud_accumulator',
            output='screen',
            parameters=[{
                'leaf_size': LaunchConfiguration('leaf_size'),
                'max_range': LaunchConfiguration('max_range'),
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])
