"""复用安装中的分割参数。独立启动只发布调试数据。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('dynamic_obstacles'))
    return LaunchDescription([
        DeclareLaunchArgument('map_pcd'),
        DeclareLaunchArgument('variant', default_value='compare', choices=['direct', 'linefit', 'compare']),
        DeclareLaunchArgument('planning_output', default_value='false'),
        DeclareLaunchArgument('metrics', default_value=''),
        DeclareLaunchArgument('difference_rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='dynamic_obstacles', executable='difference_node', output='screen',
             parameters=[str(share / 'config/obstacles.yaml'), {
                 'mount_config': ParameterValue(LaunchConfiguration(
                     'replay_mount', default=str(Path(get_package_share_directory('fast_lio')) /
                                                 'config/mapping/mid360.yaml')), value_type=str),
                 'pcd_file': ParameterValue(LaunchConfiguration('map_pcd'), value_type=str),
                 'variant': LaunchConfiguration('variant'),
                 'planning_output': ParameterValue(LaunchConfiguration('planning_output'), value_type=bool),
                 'metrics': ParameterValue(LaunchConfiguration('metrics'), value_type=str),
                 'use_sim_time': LaunchConfiguration('use_sim_time')}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/difference.rviz')],
             condition=IfCondition(LaunchConfiguration('difference_rviz'))),
    ])
