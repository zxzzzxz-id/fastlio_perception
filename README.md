# FAST-LIO 定位建图与环境感知

ROS 2 Humble 工作空间，面向 Livox MID-360。建图模式生成三维点云，定位模式用已有 PCD 做 ICP/GICP 重定位并发布静态占据栅格。两种模式都输出地面点云、障碍点云和随当前帧更新的局部栅格。离线模式直接从 PCD 展示栅格。规划与运动控制由外部 BR 系统负责。

## 编译

需要 ROS 2 Humble、Livox SDK2、PCL、Eigen、OpenCV 和 colcon。首次编译从 BR 根目录进入本工作空间，使用只加载基础 ROS 环境的终端。

```bash
cd dependencies.repos/fastlio_perception_ws
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 ./build.sh --parallel-workers 2
source install/setup.bash
```

本机安装了两套 PCL。构建脚本为驱动、里程计和动态障碍包优先选择系统 PCL，两个独立 PCD 工具沿用 CMake 默认查找顺序。地图、录包、清理结果和编译目录不纳入版本控制。

在 BR 根目录运行 `./br lidar`、`./br map` 或 `./br rviz` 时，默认使用本工作空间。定位和 RViz 分别在两个终端启动，建图使用自带的建图视图。

## 雷达安装外参与自车滤波

调整 MID-360 安装位置或朝向时，只改 [mid360.yaml](src/fast_lio/config/mapping/mid360.yaml) 的 `robot_extrinsic`。旋转矩阵按行排列，平移为雷达原点在 `base_link` 中的 XYZ 坐标（米）。本车以地面为零高度。重启当前感知进程后，定位、建图、地面分割和地图差分使用同一份安装参数。带录包清图时请核对该配置与采集时的安装姿态一致。

同一份 [mid360.yaml](src/fast_lio/config/mapping/mid360.yaml) 中的 `self_filter` 统一控制 FAST-LIO、动态障碍包的两路观测和带录包的离线清图。`enable` 控制开关，`box_min`、`box_max` 是 `base_link` 系的 XYZ 下界与上界（米），边界点也会被过滤。调整后重启当前感知进程。显示轮廓和规划包络独立配置。

## 实车启动

在工作空间根目录执行。两个入口均在当前终端运行，默认启用驱动和 RViz，按 Ctrl+C 结束。每次只运行其中一个。启动前核对 [MID-360 网络参数](src/livox_ros_driver2/config/MID360_config.json)、[雷达外参](src/fast_lio/config/mapping/mid360.yaml) 和 [障碍观测参数](src/dynamic_obstacles/config/obstacles.yaml)。

### 定位与感知

```bash
./launch_perception.sh
```

默认实扫输入为 `src/fast_lio/PCD/scans.pcd`。用 `MAP_PCD=/绝对路径/场地.pcd ./launch_perception.sh` 可切换输入。定位、回放和离线看图共用 [map.yaml](src/pcd_map_cleaner/config/map.yaml) 的 `use_cleaned_map`。默认 `false` 直接加载原图，设为 `true` 后每次按[场地模型配置](src/pcd_map_cleaner/README.md)重新生成并加载 `src/fast_lio/PCD/scans_cleaned.pcd`。建图直接保存实扫点云。

启动后在接近先验图起点的位置保持静止，直至[重定位](src/fast_lio/README.md#重定位参数)完成。节点在初值周围搜索位置与航向，经 ICP 和 GICP 验收后发布静态 `map → odom`，通过 `/reloc/cloud_align` 校正里程计。定位退出时保留先验图。

在[栅格配置](src/pcd_to_occupancy_map/config/pcd_to_occupancy_map.yaml)中设置 `terrain_mode`。普通平地默认用 `flat`，有平台、坡道和楼梯的比赛场地用 `competition`。修改后重启 `./br lidar`，RViz 命令不变。

### RViz 视图

定位和规划默认启用地图差分。白色球点、红色占据格与规划输入来自同一批新增点。关闭差分时，在定位终端设置 `DIFF_OBSTACLES=0`，并将控制器 YAML 中的 `use_obstacles` 设为 `false`。详见[地图差分与离线对照](src/dynamic_obstacles/README.md)。

定位使用 `map` 坐标系和 Orbit 斜俯视角。平地为浅灰色，静态障碍为黑色。比赛模式另用浅蓝、深蓝区分两级平台，绿色为坡道，橙色为楼梯，虚拟障碍为黑色，箭头和文字标明通道和区域。白色球点为当前障碍回波，青色方框为随 `base_link` 更新的底盘轮廓。

在 Displays 中勾选 **FAST-LIO** 可查看蓝色实测轨迹 `/path`、配准点云和里程计。**Combined map** 将静态占据、彩色地形和实时局部栅格画在同一平面。局部障碍格显示纯红色，其他位置保留底图。**Ground** 和 **Local obstacle grid** 可单独查看原始地面点和局部栅格。建图默认使用 `odom` 坐标系，显示累计点云、当前帧和轨迹，可按需勾选 **Live obstacles**。

### 在定位视图中点选 BR 导航目标

在 BR 根目录分别运行 `./br lidar` 和 `./br rviz`。粉色线 `/plan` 显示外部 BR 控制器发布的路径。

1. 确认主控的 `mission_node` 和 `controller_node` 已运行，控制器收到 `/map`、`/reloc/cloud_align` 及匹配后的 `/OdometryHighFreq`。控制器晚于首次匹配启动时，停车后从 BR 根目录执行 `./br align`。
2. 按主控的使能流程选择入口 4（MoveToRvizGoal）。看到“等待目标”后，用 **2D Goal Pose** 在可通行区域按下鼠标，拖出目标朝向。**实车松开鼠标即提交导航请求，车辆可能随即运动。** 入口 2 仅核对目标坐标。
3. RViz 在 `/debug/move_to_goal` 发布 `geometry_msgs/PoseStamped`。主控经 `/chassis/move_to` 请求规划，结果通过 `/plan`（`nav_msgs/Path`，Reliable、Transient Local）返回。新目标或重规划时清除旧线。

只运行定位与 RViz 时没有规划执行端。障碍显示与控制器是否启用 `use_obstacles` 相互独立。建图视图只用于扫描和保存地图。

### 建图与感知

```bash
./launch_mapping.sh pcd_output_dir:="$PWD/src/fast_lio/PCD/run_$(date +%Y%m%d_%H%M%S)"
```

按 Ctrl+C 后等待保存完毕。上面的命令为本次扫描单独建目录。**省略 pcd_output_dir 时，默认配置会覆盖已有的 src/fast_lio/PCD/scans.pcd。** 建图模式不加载先验图。要查看新地图，把生成的 scans.pcd 传给定位入口或下面的栅格节点。

## 离线查看地形

在感知工作空间根目录运行。此模式仅加载先验地图及可视化，默认使用本机 ROS 域 187。图形界面使用与地图原点重合的 world 坐标系，场景中没有模拟车辆。

```bash
./launch_perception.sh --static
```

用 `MAP_PCD` 切换先验图，`STATIC_ROS_DOMAIN_ID` 指定离线域。定位和离线模式均支持 `terrain_params:=/绝对路径/地形参数.yaml`。离线模式可追加 `save_prefix:="$PWD/src/fast_lio/PCD/grid"` 导出栅格，`USE_RVIZ=false` 可关闭窗口。

### 从已有 PCD 导出静态栅格

```bash
source install/setup.bash
ros2 launch pcd_to_occupancy_map pcd_to_occupancy_map.launch.py \
  pcd_file:="$PWD/src/fast_lio/PCD/scans.pcd" \
  save_prefix:="$PWD/src/fast_lio/PCD/grid"
```

生成 grid.pgm、grid.yaml 并持续发布 /map。省略 save_prefix 只发布，不写文件。换场地时核对地形模式和表面高度搜索范围，详见[地形及占据栅格](src/pcd_to_occupancy_map/README.md)。

## 录包验证

在 BR 根目录执行 `./br lidar --bag test1` 自动启动定位回放、RViz 与同层规划预览，或执行 `./br map --bag test1` 自动播放建图。将 `test1` 替换为本工作区 `rosbag_home/` 中的目录名。播放器等待相关节点订阅后发布时钟及雷达、IMU 数据。两种模式均优先读取同名 YAML，`test1` 必须配套提供，其他包默认使用实车参数。建图时等播放完成后按 Ctrl+C，覆盖 `src/fast_lio/PCD/scans.pcd`。

### 手动播放

回放 `test1` 时，在本工作区使用 `./launch_perception.sh --replay-test1`，或从 BR 根目录使用 `./br lidar --replay-test1`。两个入口都使用仿真时钟并跳过雷达驱动。FAST-LIO、LineFit、地图差分和可选录包辅助清图读取本地 `rosbag_home/test1.yaml`，其中保存录制时的 `robot_extrinsic` 和 `self_filter`。该文件与 `rosbag_home/test1/` 一起保存在本机，Git 忽略整个录包目录。

回放使用实车安装参数的其他录包时，按以下命令使用 [mid360.yaml](src/fast_lio/config/mapping/mid360.yaml)。

在两个终端分别进入工作空间根目录。终端一执行以下命令，使用仿真时间时自动跳过硬件驱动。无图形环境可加 `USE_RVIZ=false`。

```bash
ROS_DOMAIN_ID=184 ROS_LOCALHOST_ONLY=1 USE_SIM_TIME=1 ./launch_perception.sh
```

终端二将 `BAG_DIR` 设为匹配的录包目录，使用相同的 ROS 域与本机通信设置。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=184 ROS_LOCALHOST_ONLY=1 ros2 bag play "$BAG_DIR" --clock
```

也可单独执行下面的自动检查，使用本机域 184。它在首次重定位成功并收到地图、地形、里程计、底盘轮廓与分割共十路有效数据后停止，不评估整段轨迹精度。

```bash
source install/setup.bash
python3 src/pcd_map_cleaner/test/check_consumers.py \
  "$PWD/src/fast_lio/PCD/scans.pcd" "$BAG_DIR" "$PWD/log/check_$(date +%s)"
```

## 输出

| 话题 | 说明 |
| --- | --- |
| `/Odometry`、`/OdometryHighFreq`、`/path` | 机器人里程计、高频里程计、已经走过的轨迹 |
| `/cloud_registered`、`/cloud_registered_body` | 配准点云和机体系点云 |
| `/map`、`/terrain/*` | 先验图生成的静态占据栅格及地形语义，默认 0.03 m/格 |
| `/perception/obstacles` | 定位差分模式的 map 系规划点云，扫描结束时间，空帧清除上一帧 |
| `/segmentation/ground`、`/segmentation/obstacle` | 原始雷达系地面点和障碍点，定位视图默认用白色显示障碍 |
| `/chassis_outline` | Marker，随分割帧发布，默认长宽均为 0.60 m，显示有效期 1 秒 |
| `/segmentation/obstacle_grid` | base_link 系局部观测，默认 0.05 m/格，定位 RViz 默认合入 Combined map |

局部栅格每帧重建。障碍点按车体系 XY 坐标直接投影，命中格为 100，其余格为 -1（未知）。输入中断时停止发布，消费者需要检查时间戳。该层包含静止和移动物体，不区分运动状态，不输出目标 ID、速度或预测轨迹，也不修改静态地图。

## 模块

- [FAST-LIO 与先验重定位](src/fast_lio/README.md) 使用 [Livox 驱动](src/livox_ros_driver2) 的点云和 IMU。
- [动态障碍观测](src/dynamic_obstacles/README.md) 负责 LineFit 地面分割、原始点云筛选、地图差分、局部栅格、规划障碍和车体轮廓，两路观测共用[参数](src/dynamic_obstacles/config/obstacles.yaml)。
- [地图清理](src/pcd_map_cleaner/README.md) 负责启动时选择先验图，也可单独生成离线分析结果。
