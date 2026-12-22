from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def flatten_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}

    result = {}

    def visit(value, prefix=""):
        for key, child in value.items():
            name = f"{prefix}/{key}" if prefix else key
            if isinstance(child, dict):
                visit(child, name)
            else:
                result[name] = child

    visit(data)
    return result


def generate_launch_description():
    package_dir = Path(get_package_share_directory("fast_lio"))
    params = flatten_yaml(package_dir / "config" / "mapping" / "mid360.yaml")

    params["pcd_save/output_dir"] = ParameterValue(
        LaunchConfiguration("pcd_output_dir"), value_type=str)
    use_sim_time = LaunchConfiguration("use_sim_time")

    def start_lio(context):
        selected = params.copy()
        mount = LaunchConfiguration("replay_mount", default="").perform(context)
        if mount:
            if not IfCondition(use_sim_time).evaluate(context):
                raise ValueError("回放安装参数仅适用于 use_sim_time=true")
            recorded = flatten_yaml(Path(mount))
            for key in ("robot_extrinsic/lidar_to_robot_R", "robot_extrinsic/lidar_to_robot_T",
                        "self_filter/enable", "self_filter/box_min", "self_filter/box_max"):
                selected[key] = recorded[key]
        return [Node(package="fast_lio", executable="fastlio_mapping", name="fast_lio",
                     output="screen", parameters=[selected, {"use_sim_time": use_sim_time}])]

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("pcd_output_dir", default_value="",
                              description="PCD 输出目录，默认使用包源码的 PCD 目录"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        # TF 全部由 fastlio_mapping 按 YAML 外参发布：
        #   odom -> base_link / base_link_hf，base_link -> livox_frame -> imu_link
        # frames.lidar=livox_frame 与 Livox 驱动消息的 frame_id 一致，所以这里不再需要
        # robot_state_publisher / URDF。
        OpaqueFunction(function=start_lio),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", str(package_dir / "rviz_cfg" / "mapping_mid360.rviz")],
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
