from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('pcd_to_occupancy_map'))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('pcd_file', description='先验 PCD 地图绝对路径'),
        DeclareLaunchArgument('terrain_params', default_value=str(
            share / 'config' / 'pcd_to_occupancy_map.yaml')),
        DeclareLaunchArgument('save_prefix', default_value='',
                              description='非空时输出同名前缀的 PGM 和 YAML'),
        Node(
            package='pcd_to_occupancy_map', executable='pcd_to_occupancy_map',
            name='pcd_to_occupancy_map', output='screen',
            parameters=[LaunchConfiguration('terrain_params'), {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'pcd_file': ParameterValue(LaunchConfiguration('pcd_file'), value_type=str),
                'save_prefix': ParameterValue(LaunchConfiguration('save_prefix'), value_type=str),
            }],
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', str(share / 'rviz' / 'static_terrain.rviz')],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ])
