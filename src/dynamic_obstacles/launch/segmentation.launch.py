"""原始点云障碍观测，定位和建图按数据源选择一种消息类型。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    package = 'dynamic_obstacles'
    params = Path(get_package_share_directory(package)) / 'config/obstacles.yaml'
    reloc = LaunchConfiguration('mode').perform(context) == 'reloc'
    sim = IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context)
    inputs = {'use_sim_time': sim, 'restamp_output': not reloc}
    if sim and 'replay_mount' in context.launch_configurations:
        inputs['mount_config'] = LaunchConfiguration('replay_mount').perform(context)
    if reloc or sim:
        inputs['custom_topic'] = '/livox/lidar'
    return [Node(package=package, executable='ground_segmentation_node',
                 output='screen', parameters=[str(params), inputs])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'reloc']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start),
    ])
