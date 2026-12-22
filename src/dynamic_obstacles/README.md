# 动态障碍观测

`dynamic_obstacles` 将当前扫描转换为障碍点、地面点、局部占据栅格和车体轮廓。定位默认用 [difference.launch.py](launch/difference.launch.py) 启动 `map_difference`，由 [LineFit](src/ground_segmentation/ground_segmentation.cc) 分离地面后与先验 PCD 匹配。建图或关闭差分时用 [segmentation.launch.py](launch/segmentation.launch.py) 启动 `ground_segmentation`，按车体系高度筛选原始雷达点。每次只运行一路。

两路共用包内的 LineFit 静态库、安装参数、自车过滤和观测发布器。差分结果包括静止的新物体，表示相对先验新增的观测，不估计目标速度或运动类别。

## 接入 BR

感知工作区运行 `source /opt/ros/humble/setup.bash` 和 `./build.sh --packages-up-to dynamic_obstacles`。首次安装整个感知工作区时按[工作区说明](../../README.md)构建。控制器沿用主工程已有安装。

从 BR 根目录分别启动。以下命令用于隔离回放，所有终端包括播放器使用一致的 ROS 域。启动时在每个终端设置 `export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=186`。

| 终端 | 命令 |
| --- | --- |
| 规划预览 | `USE_SIM_TIME=1 ./br debug` |
| 感知 | `./br lidar --replay-test1` |
| 显示 | `./br rviz` |
| 手动回放 | 在已加载感知工作区环境的终端运行 `ros2 bag play dependencies.repos/fastlio_perception_ws/rosbag_home/test1 --clock` |

等差分节点打印 `waiting_for_alignment` 再播放。收到 `valid` 后在播放期间点选 **2D Goal Pose**。预览收到第一条路径后取消跟踪，每次点选使用当时的障碍快照。控制器的原有停车、重规划和跟踪逻辑保持不变。实车和回放都默认启用地图差分，实车须使用同步的采样与 ROS 时钟。当前只完成离线验证。

在定位终端设置 `DIFF_OBSTACLES=0` 可关闭差分发布，建图和离线静态栅格不受影响。若控制器继续启用 `use_obstacles`，缺少有效点云会使规划失败；关闭差分时应同时在控制器 YAML 中设置 `use_obstacles: false`。模式仅在启动时读取。晚启动错过一次性重定位事件时，停车后按原流程重新匹配。

## 输入与输出

| 模式 | 输入 | 输出时间戳 |
| --- | --- | --- |
| `DIFF_OBSTACLES=0 ./br lidar` 实车或回放 | `/livox/lidar`，CustomMsg | 雷达采样时刻 |
| `./br map` 实车、独立启动 | `/livox/lidar/pointcloud`，PointCloud2 | 当前 ROS 时间 |
| 建图回放 | `/livox/lidar`，CustomMsg | 当前 ROS 时间 |
| 默认定位（地图差分） | `/cloud_registered`，PointCloud2 | 扫描结束时刻 |

原始点云按采样时刻查询雷达到 `base_link` 的安装 TF。先剔除无效点，按自车滤波开关处理车体回波，再以雷达为原点、车体为轴向做径向分箱和直线拟合。缺少 TF 时跳过该帧。车体系障碍高度带内的点优先归为障碍，低于下限且拟合为地面的点单独发布为地面点云。

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/perception/obstacles` | PointCloud2 | 定位差分模式的 map 系规划障碍，扫描结束时间，有效空帧清空上一帧 |
| `/segmentation/ground` | PointCloud2 | 雷达系地面点 |
| `/segmentation/obstacle` | PointCloud2 | 雷达系障碍点 |
| `/segmentation/obstacle_grid` | OccupancyGrid | 车体系逐帧投影障碍点，命中格为 100，其余格为 -1（未知） |
| `/chassis_outline` | Marker | 车体系轮廓，高 0.16 m，寿命 1 秒 |

## LineFit 地面分割

包内的 `linefit_core` 静态库接收以雷达为原点、轴向与 `base_link` 一致的 PCL XYZ 点云（米）。算法按方位角分段、沿径向分箱，取各箱最低点拟合地面线，再按点到地面线的距离判定标签。

[GroundSegmentation::segment](src/ground_segmentation/ground_segmentation.cc) 按输入顺序返回标签。1 表示地面，0 包含非地面、超出处理范围和无效点。每个实例复用单帧缓存，调用方串行提交扫描。两个节点分别使用各自的拟合容差。

## 参数

启动参数 `mount_config` 默认为[实车配置](../fast_lio/config/mapping/mid360.yaml)，`--replay-test1` 选择感知工作区本地 `rosbag_home/test1.yaml`。从所选文件的 `robot_extrinsic.lidar_to_robot_T[2]` 读取离地高度（米）。同一文件的 `self_filter` 控制车体回波过滤，包围盒为 `base_link` 系的 XYZ 范围（米），包含边界。分割与地图差分节点均可查询只读参数 `sensor_height`、`self_filter.enable`、`self_filter.box_min` 和 `self_filter.box_max`。旋转和平移通过 FAST-LIO 发布的静态 TF 获取。

在 [obstacles.yaml](config/obstacles.yaml) 调整距离和尺寸，单位为米。

| 范围 | 参数 | 用途 |
| --- | --- | --- |
| 共用 | `r_max` | 雷达水平处理半径 |
| 共用 | `obstacle_max_height` | 车体系障碍高度上限 |
| 共用 | `grid_resolution`、`chassis_size` | 栅格分辨率、显示轮廓长宽 |
| `ground_segmentation` | `obstacle_min_height`、`max_dist_to_line` | 障碍高度下限 0.15，地面线容差 0.10 |
| `map_difference` | `max_dist_to_line` | 差分前的地面线容差 0.04 |

分箱、线程数、斜率和拟合误差等内部默认值集中在 [GroundSegmentationParams](include/ground_segmentation/ground_segmentation.h)。输出话题可通过 ROS 2 remap 调整。

## 地图差分

- 两组对照都使用 FAST-LIO 在扫描结束时发布的 `/cloud_registered`（odom 系 XYZ）。收到 `/reloc/cloud_align` 后，节点核对校正时刻或之后的 `/Odometry` 与目标位姿，确认后只处理复位里程计之后的扫描。按采样时刻查询 map、odom、base_link、livox_frame 间的 TF。
- 过滤非有限点和配置指定的车体回波，保留雷达水平距离小于 11 m、车体系高度在 −0.15 至 1.5 m 的点。A 组直接差分。B 组以雷达为原点、以 base_link 为轴向运行 LineFit，将非地面点送入差分。两组共用一次 odom 到 map 的坐标变换。
- [差分参数](config/obstacles.yaml)指定 0.08 m 匹配距离。全量有限先验点只建立一次 PCL 搜索树，使用 `getPointCloudDifference` 和平方距离。独立测试 `check_difference` 与 `SegmentDifferences` 逐点比对。欧式聚类只在生成统计时运行，保留未成簇的小目标。
- 默认定位使用 B 组，通过 `/perception/obstacles` 发布 map 系、扫描原时间的 float32 XYZ 点，SensorDataQoS 深度 1。共用发布器将同一批点转回 livox_frame 发布白色球点，并在 base_link 生成红色占据投影。规划使用底盘障碍层做合并、范围检查和几何处理。两种场地模式共用这条接口。节点不发布 TF，也不改写静态地图。
- 有效扫描没有候选时发布空云。TF 缺失、输入超时或重定位时停止规划输出，控制器的 0.5 s 过期检查继续有效。相邻位姿跳变超过 0.50 m 或 0.60 rad 后等待重新定位。感知超时为 0.25 s，局部地图显示沿用原有 0.5 s 恢复机制。

## 独立 A/B 回放

在感知工作区加载 `source install/setup.bash`，在同一个隔离 ROS 域单独启动以下节点。默认只发布调试话题。使用已包含 `/cloud_registered`、`/Odometry`、`/tf`、`/tf_static` 和 `/reloc/cloud_align` 的录包时，无需再起定位。原始 Livox 包需用同一个 PCD 单独启动 FAST-LIO 定位，待差分节点就绪再播放。

```bash
run_dir=$(mktemp -d /tmp/fastlio-compare.XXXXXX)
echo "$run_dir"
ros2 launch dynamic_obstacles difference.launch.py \
    map_pcd:="$PWD/src/fast_lio/PCD/scans.pcd" \
    variant:=compare use_sim_time:=true difference_rviz:=true metrics:="$run_dir/frames.csv"
```

回放结束后停止差分节点，运行 `python3 src/dynamic_obstacles/test/summarize.py "$run_dir/frames.csv"`。CSV 路径须为新文件。A、B 用同一时间戳和过滤点集，统计耗时包括公共转换、各自查询和聚类。B 还包含分割。整体耗时 `wall_ms` 含两路处理和发布调用，排队时间 `wait_ms` 单列。切换 `variant:=direct` 或 `variant:=linefit` 可单跑一组，未运行的组在 CSV 中记零。

| 调试话题 | 内容 |
| --- | --- |
| `/perception_debug/background` | 灰色先验地图，5 cm 体素仅用于显示，可靠且持久化到节点退出 |
| `/perception_debug/ground` | 绿色地面，direct 模式不发布 |
| `/perception_debug/direct` | compare 模式的 A 组结果，橙色图层默认隐藏 |
| `/perception_debug/obstacle_candidates` | 红色未聚类候选，compare 显示 B，单组模式显示所选组 |
| `/perception_debug/status` | 持久化的 String 状态，只有 valid 表示数据有效 |

勾选 **Registered scan** 可核对墙角与静态背景的对齐。独立测试不启动控制器，不发布规划输入与原分割话题。验收边界见[离线记录](validation.md)。

## 离线测试

在感知工作区加载 ROS 2 环境后执行

```bash
./build.sh --packages-up-to dynamic_obstacles --parallel-workers 2
source install/setup.bash
ctest --test-dir build/dynamic_obstacles --output-on-failure
```

`test_linefit` 验证分段、线程分配和无效点处理。观测回归覆盖正装与倒装、TF 缺失、时间戳、无效点、自滤框、配置中的障碍高度范围和遮挡恢复。
