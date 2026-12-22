"""MID-360 mapping, localization with live obstacles, or offline terrain inspection."""
import os
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
)
from launch.conditions import IfCondition, LaunchConfigurationNotEquals, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def check_replay(context):
    if not {'replay_bag', 'replay_mount'}.intersection(context.launch_configurations):
        return
    if (LaunchConfiguration('mode').perform(context) == 'static' or
            not IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context)):
        raise ValueError('录包及其安装参数仅用于仿真时钟下的定位或建图')
    if 'replay_mount' in context.launch_configurations:
        mount = Path(LaunchConfiguration('replay_mount').perform(context))
        if not mount.is_file():
            raise FileNotFoundError(f'缺少本地录包外参 {mount}')
    if 'replay_bag' in context.launch_configurations:
        bag = Path(LaunchConfiguration('replay_bag').perform(context))
        info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
        topics = {item['topic_metadata']['name']: item['topic_metadata']['type']
                  for item in info['topics_with_message_count'] if item['message_count']}
        if (topics.get('/livox/lidar') != 'livox_ros_driver2/msg/CustomMsg' or
                topics.get('/livox/imu') != 'sensor_msgs/msg/Imu'):
            raise ValueError(f'{bag} 需要包含 MID-360 的 /livox/lidar 和 /livox/imu 数据')


def playback_finished(event, context):
    if context.is_shutdown:
        return
    if event.returncode:
        raise RuntimeError(f'录包播放失败，退出码 {event.returncode}')
    return [LogInfo(msg='录包播放完成，按 Ctrl+C 结束。建图模式将在退出时保存地图。')]


def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    sim = LaunchConfiguration('use_sim_time')
    pcd = Path(LaunchConfiguration('map_pcd').perform(context)).expanduser().resolve()

    def launch_file(package, name):
        return str(Path(get_package_share_directory(package)) / 'launch' / name)

    if mode == 'static':
        # The offline scene uses the PCD's map frame as its world origin.
        return [
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='offline_map_origin',
                 arguments=['--frame-id', 'world', '--child-frame-id', 'map'],
                 condition=IfCondition(LaunchConfiguration('use_rviz'))),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file(
                    'pcd_to_occupancy_map', 'pcd_to_occupancy_map.launch.py')),
                launch_arguments={'pcd_file': str(pcd)}.items()),
        ]

    if mode == 'reloc' and os.environ.get('DIFF_OBSTACLES', '1') == '1':
        obstacles = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file('dynamic_obstacles', 'difference.launch.py')),
            launch_arguments={'map_pcd': str(pcd), 'variant': 'linefit',
                              'planning_output': 'true', 'use_sim_time': sim}.items())
    else:
        obstacles = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file(
                'dynamic_obstacles', 'segmentation.launch.py')),
            launch_arguments={'mode': mode, 'use_sim_time': sim}.items())
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file('livox_ros_driver2', 'msg_MID360_launch.py')),
            condition=UnlessCondition(sim)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file('fast_lio', f'{mode}_mid360.launch.py')),
            launch_arguments={'map_pcd': str(pcd)}.items()),
        obstacles,
    ]
    if 'replay_bag' in context.launch_configurations:
        player = Path(__file__).resolve().with_name('play_bag.py')
        actions.append(ExecuteProcess(
            cmd=[sys.executable, str(player), LaunchConfiguration('replay_bag'), mode],
            output='screen', on_exit=playback_finished))
    return actions


def generate_launch_description():
    src = Path(__file__).resolve().parent / 'src'
    maps = src / 'fast_lio/PCD'
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='reloc', choices=['mapping', 'reloc', 'static']),
        DeclareLaunchArgument('map_pcd', default_value=str(maps / 'scans.pcd')),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock and skip the hardware driver'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        OpaqueFunction(function=check_replay),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(src / 'pcd_map_cleaner/launch/prepare_map.launch.py')),
            launch_arguments={'map_dir': str(maps)}.items(),
            condition=LaunchConfigurationNotEquals('mode', 'mapping')),
        OpaqueFunction(function=start),
    ])
