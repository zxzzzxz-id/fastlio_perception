# ROBOCON 2027｜FAST-LIO 场地感知与跨层通道

建造机器人从地面前往二级台时，先走绿色坡道，再走橙色短楼梯。返回地面时，一级台的出口在另一侧的长楼梯。**L0 和 L1 之间，上行和下行走不同的通道。**

<img src="docs/figures/passages.svg" width="100%" alt="L0 经单向坡道上 L1，L1 经单向长楼梯下 L0，L1 与 L2 之间的短楼梯双向通行">

[跨层路线](#跨层路线) · [技术路线](#技术路线) · [比赛场地](#比赛场地) · [编译与启动](#编译与启动) · [回放与点选](#回放与点选) · [障碍与规划](#障碍与规划) · [现场排查](#现场排查)

## 跨层路线

两图在 RViz 中重放 BR 对 `test1` 不同帧给出的规划结果。沿粉色 `/plan` 从 **S** 读到 **G**，经过绿坡或橙梯时对照黑色箭头。浅灰、浅蓝和深蓝分别代表 L0、L1 和 L2。

| **上行  ·  L0 → L1 → L2** | **下行  ·  L1 → L0** |
| :--- | :--- |
| [![从地面经单向坡道和双向短楼梯到达二级台](docs/figures/rviz-ascent.png)](docs/figures/rviz-ascent.png) | [![从一级台经单向长楼梯下行至地面](docs/figures/rviz-descent.png)](docs/figures/rviz-descent.png) |
| 从右侧地面出发，沿绿色坡道向左上到 L1，再转入中央的短楼梯，到达深蓝色 L2。 | 从浅蓝色 L1 出发，沿平台边缘接近左侧长楼梯，顺箭头下到灰色 L0。 |

**如何判断通行方向**　`/terrain/direction` 表示坡梯的上升朝向。判断能否沿该方向行驶，要看 `/terrain/topology` 中对应通道的 `allow_up` 和 `allow_down`。图中的 `L0←L1` 表示只允许从 L1 下到 L0。

> **规划边界**　这两条路线与感知端发布的通道方向一致。回放中另一个目标曾让 BR 规划出逆向上长楼梯的路线。当前控制器没有保证每次搜索都遵守单向约束，跨层示例用于离线核对，未验证实车爬坡或上下楼梯。

<details>
<summary>查看两次规划的起终点和方向核验方法</summary>

使用 `competition` 模式、实扫 `scans.pcd` 和录包配套外参。坐标为 `map` 系下的 (x, y)，单位为米。两图分别发起规划，起点由录包位姿决定。

| 预览 | 起点 S | 目标 G | 经过的通道 | 平面路径长度 |
| --- | --- | --- | --- | ---: |
| 上行 | (9.66, -4.35) | (4.30, -5.95) | 坡道上行 → 短楼梯上行 | 11.95 m |
| 下行 | (2.66, -5.37) | (0.28, -4.88) | 长楼梯下行 | 8.83 m |

沿 BR 返回的 `/plan` 折线按不超过 5 mm 的间隔采样，按地图原点和分辨率查找通道编号，再将进出通道的方向与低端、高端坐标及通行标志比对。长度为相邻路径点的 XY 距离之和。为便于对照，临时 RViz 视图统一了相机位置，简化了平台标签，并标出路径首尾 S、G。两条线保留了原始规划的全部 XY 采样点。

</details>

## 技术路线

<img src="docs/figures/pipeline.svg" width="100%" alt="从 MID-360 采集、FAST-LIO 建图到重定位、占据栅格和地图差分，三路感知数据在外部 BR 控制器汇合">

本工作空间基于 ROS 2 Humble 和 Livox MID-360，向 BR 控制器提供静态占据栅格、校正后的里程计和实时障碍点云。地形节点另外发布平台层级、坡梯类型和有向通道，供核对跨层路线。

**赛前建图**　[Livox 驱动](src/livox_ros_driver2) 提供点云和 IMU。[FAST-LIO](src/fast_lio/README.md) 对点云去畸变，估计里程计，退出建图时保存 `scans.pcd`。如果扫描时场上有行人或临时堆放物，可用[地图清理工具](src/pcd_map_cleaner/README.md)准备先验图。

**开局定位**　让车停在接近建图起点的位置，朝向也尽量一致。节点累积静止帧，先用 ICP 粗配准，再用 GICP 精配准。通过验收后发布 `/reloc/cloud_align`，校正里程计并建立 `map → odom` 变换。差分节点确认里程计复位后才发布规划障碍。

**场上运行**　静态地图描述场地边界和可通行表面，实时点云补充先验图中没有的物体。BR 控制器接收地图、位姿和障碍点云，计算并发布 `/plan`。在 RViz 中勾选 **FAST-LIO** 可用蓝色 `/path` 对照机器人已经走过的路线。

## 比赛场地

在 [pcd_to_occupancy_map.yaml](src/pcd_to_occupancy_map/config/pcd_to_occupancy_map.yaml) 中选择场地。比赛场地使用 **`terrain_mode: competition`**，普通单层场地使用 `terrain_mode: flat`。保留 `auto_terrain: true`，修改后重启定位或静态看图，启动命令相同。

<img src="docs/figures/terrain.svg" width="100%" alt="仓库比赛配置中的三层平台与有向通道，地面经坡道上一级台，一级台经长楼梯下地面，短楼梯双向连接两级平台">

示意图中的高度和方向取自[地形配置](src/pcd_to_occupancy_map/config/pcd_to_occupancy_map.yaml)与[自动识别逻辑](src/pcd_to_occupancy_map/src/terrain.cpp)。箭头表示感知端识别的通道关系。具体位置、宽度和连通性以本次 PCD 的识别结果为准。

| 检查项 | 比赛配置与 RViz 判读 |
| --- | --- |
| 平台 | L0、L1、L2 的标称高度为 0、0.60、0.90 m，容差 ±0.08 m。每个 XY 格只选一个行驶面，适用于俯视不重叠的台面。 |
| 坡道与楼梯 | 坡面拟合范围 5°–35°。楼梯按级高 0.15 m、进深 0.30 m、名义宽度 1.00 m 搜索，还要检查两端落脚区域。 |
| 边缘与障碍 | 按局部行驶面计算相对高度。实体障碍、无通道的落差边缘和通道侧边的虚拟障碍均显示为黑色。未观测格默认保留为未知。 |
| 方向 | `/terrain/direction` 编码上升方向角，`/terrain/topology` 中的 `allow_up`、`allow_down` 表示允许的方向。用 `/terrain/markers` 核对箭头和区域。 |

换场后先离线核对平台颜色、通道两端和落差封边。通道识别有误时，按[场地校正说明](src/pcd_to_occupancy_map/README.md)设置 `passage_overrides`。导出的 PGM/YAML 只保存占据状态，重新生成地形还需要原始 PCD 和配置。

## 编译与启动

以下命令从**感知工作空间根目录**执行。嵌入 27BR 时，先从主工程进入 `dependencies.repos/fastlio_perception_ws`。需要 ROS 2 Humble、colcon、Livox SDK2、PCL、Eigen3、OpenCV 和 OpenMP。

```bash
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 ./build.sh --parallel-workers 2
source install/setup.bash
```

首次运行按任务准备文件。PCD、场地模型和录包保存在本机，克隆仓库后需要自行提供。

| 文件 | 何时需要 |
| --- | --- |
| [MID360_config.json](src/livox_ros_driver2/config/MID360_config.json) | 接实车时核对雷达和主机网络地址。 |
| [mid360.yaml](src/fast_lio/config/mapping/mid360.yaml) | 换装雷达时统一修改 `robot_extrinsic` 与 `self_filter`。旋转矩阵按行填写，平移是雷达原点在 `base_link` 下的 XYZ 坐标，滤波框上下界也用车体系，单位均为米。 |
| `src/fast_lio/PCD/scans.pcd` | 定位和静态看图的默认实扫图。可用环境变量 `MAP_PCD` 指定其他绝对路径。 |
| [map.yaml](src/pcd_map_cleaner/config/map.yaml) | `use_cleaned_map: false` 直接加载实扫图。设为 `true` 时，每次启动定位或静态看图前用场地模型重新生成并校验 `scans_cleaned.pcd`。默认模型为 `model.pcd` 和 `model.STL`，只有先验点云时将 `mesh` 设为 `""`。 |

### 独立运行感知

每次选一个入口。静态看图只加载地图，默认使用本机 ROS 域 187。定位和建图默认启动驱动与 RViz，设置 `USE_RVIZ=false` 可关闭窗口。

```bash
# 离线查看场地
./launch_perception.sh --static

# 实车定位与障碍观测
./launch_perception.sh

# 单独存放本次建图结果，退出时等待保存完成
./launch_mapping.sh pcd_output_dir:="$PWD/src/fast_lio/PCD/run_$(date +%Y%m%d_%H%M%S)"
```

离线导出栅格时使用下列命令，得到 `grid.pgm` 和 `grid.yaml`。可追加 `terrain_params:=/绝对路径/场地.yaml` 临时切换地形参数。

```bash
./launch_perception.sh --static save_prefix:="$PWD/src/fast_lio/PCD/grid"
```

### 接入 27BR

以下 `./br` 命令均在 **27BR 根目录**执行。独立克隆感知仓库时，可将主工程的 `FASTLIO_WS` 环境变量指向本工作空间的绝对路径。

| 任务 | 命令 | 结果 |
| --- | --- | --- |
| 实车定位 | `./br lidar` | 启动驱动、定位、地图和障碍观测。保持静止直到重定位完成。 |
| 显示 | `./br rviz` | 另开终端查看 [定位视图](src/fast_lio/rviz_cfg/reloc_mid360.rviz)。 |
| 重新匹配 | `./br align` | 停车后请求重定位，也用于控制器错过首次校正的情况。 |
| 实车建图 | `./br map` | 先结束定位，再启动建图。按 Ctrl+C 后等待写盘。 |
| 录包建图 | `./br map --bag test1` | 自动播放，结束后按 Ctrl+C 保存。 |

**地图覆盖**　两个 `./br map` 入口和未指定 `pcd_output_dir` 的独立建图都会覆盖默认的 `scans.pcd`。需要保留旧图时，先备份或使用上面的独立目录建图命令。

## 回放与点选

在 27BR 根目录完成主控编译（`./br build`）和感知工作空间编译后，将录包放入感知工作空间的 `rosbag_home/test1/`，并配好同级的 `rosbag_home/test1.yaml`。准备与录包匹配的实扫图后执行：

```bash
./br lidar --bag test1
```

1. 入口自动启动定位、感知、RViz、规划预览和播放器，默认使用本机 ROS 域 186。播放器等订阅就绪后发布 `/clock`、`/livox/lidar`（CustomMsg）和 `/livox/imu`（Imu）。
2. 等待“已收到 PCD 重定位结果”和差分状态 `valid`。播放期间，在 RViz 用 **2D Goal Pose** 在目标平台的空闲区按下并拖出目标朝向。复现上行图时，等车辆到达坡道右侧的 L0 区域再选 L2 目标。复现下行图时，等车辆到达短楼梯左侧的 L1 区域再选 L0 目标。
3. RViz 将目标发到 `/debug/move_to_goal`。预览节点向 `/replay/move_to` 提交请求，收到粉色路径后取消跟踪。速度输出隔离，录包暂停或结束后需等里程计恢复再点选。

将 `test1` 换成其他录包目录名即可。播放器优先使用同名 YAML 中的安装外参与自车滤波框。`test1` 必须提供该文件，其他录包缺省使用实车参数。

<details>
<summary>手动播放、独立回放与自动检查</summary>

手动联调时，每个终端先执行 `export ROS_DOMAIN_ID=186 ROS_LOCALHOST_ONLY=1`，再按表格顺序从 27BR 根目录启动各进程。

| 终端 | 命令 |
| --- | --- |
| 1 · 规划预览 | `USE_SIM_TIME=1 ./br debug` |
| 2 · 定位 | `./br lidar --replay-test1`。采用实车外参的录包用 `USE_SIM_TIME=1 ./br lidar`。 |
| 3 · 显示 | `./br rviz` |
| 4 · 播放 | 进入感知工作空间，执行 `source install/setup.bash`，再执行 `ros2 bag play rosbag_home/test1 --clock`。 |

只检查感知时，在感知根目录用 `./launch_perception.sh --replay-test1`，或用 `USE_SIM_TIME=1 ./launch_perception.sh` 加载实车参数。另开同域终端手动播放。等差分节点进入 `waiting_for_alignment` 再播放。

在感知根目录运行下列检查。脚本使用本机 ROS 域 184，识别本地 `test1` 的安装配置。它在首次重定位成功并收到十路有效数据后退出，只检查消息链路。

```bash
source install/setup.bash
BAG_DIR="$PWD/rosbag_home/test1"
python3 src/pcd_map_cleaner/test/check_consumers.py \
  "$PWD/src/fast_lio/PCD/scans.pcd" "$BAG_DIR" "$PWD/log/check_$(date +%s)"
```

</details>

**实车点选仅限已确认安全的同层区域。** 仅运行定位与 RViz 时没有规划执行端。实车需按主控使能流程启动 `mission_node`、`controller_node`，选择入口 4（MoveToRvizGoal）并等待目标。**松开鼠标即提交 `/chassis/move_to` 请求，车辆可能立即运动。** 仅核对目标坐标时用入口 2。

## 障碍与规划

![去地后的点云与先验 PCD 做差分，BR 直接接收新增点云，RViz 显示白色球点并在合成地图中叠加红格](docs/figures/obstacles.png)

默认定位启用 `DIFF_OBSTACLES=1`。节点从 `/cloud_registered` 取去畸变点云，过滤车身回波，再用 LineFit 分离地面。非地面点变换到 `map` 系后，与先验 PCD 做最近邻匹配。默认匹配距离为 **0.08 m**。新放下的静止物体也可能被保留，系统不估计目标速度或未来轨迹。

| 数据 | 坐标系与分辨率 | 用途 |
| --- | --- | --- |
| `/map` | `map` · 3 cm/格 | 静态占据，0 空闲、100 占据、−1 未知。 |
| `/segmentation/obstacle` | `livox_frame` | RViz 白色球点，显示当前障碍回波。 |
| `/segmentation/obstacle_grid` | `base_link` · 5 cm/格 | 每帧将点直接投影到 XY，命中为 100，其余为 −1。 |
| `/terrain/map_view` | `map` · 3 cm/格 | **Combined map** 将实时占据格叠为红色，静态 `/map` 保持不变。 |
| `/perception/obstacles` | `map` · PointCloud2 | BR 直接订阅的障碍点云。有效空帧清掉上一帧占用。 |

建图或设置 `DIFF_OBSTACLES=0` 时，系统改用原始点云分割，仍能显示障碍，但停止提供差分规划点云。关闭差分进行对照时，也要将 BR 的 `src/chassis/config/controller.yaml` 中的 `use_obstacles` 设为 `false`。详见[障碍观测与对照实验](src/dynamic_obstacles/README.md)。

## 现场排查

| 现象 | 优先检查 |
| --- | --- |
| 只看见灰色平面 | 核对选中的 PCD、`terrain_mode: competition` 和 **Combined map**。离线看图可先确认地形识别结果。 |
| 有底图，没有白球或红格 | 检查 `/perception_debug/status`。等待配准时保持静止，进入 `valid` 后再看点云是否为空。没有新增点时底图保留原色。 |
| 红格消失，规划也收不到障碍 | 核对录包时钟、TF 和扫描时间。输入停更超过 0.25 s 时差分失效并停发。显示层超过 0.5 s 无可用观测时恢复底图。BR 默认也在 0.5 s 后判定障碍输入过期。 |
| 点选后没有粉色路径 | 确认规划端已启动、目标落在已观测的空闲格、`/OdometryHighFreq` 持续更新，启用障碍时检查 `/perception/obstacles` 是否有效。 |
| 换装雷达后车体周围出现一圈残点 | 核对录制与当前安装参数，以及 `self_filter.box_min`、`box_max`。青色 `/chassis_outline` 只供显示，规划包络由 BR 单独配置。 |

参数入口　[重定位验收](src/fast_lio/config/reloc/relocalization.yaml) · [地形与栅格](src/pcd_to_occupancy_map/config/pcd_to_occupancy_map.yaml) · [障碍观测](src/dynamic_obstacles/config/obstacles.yaml) · [先验图选择](src/pcd_map_cleaner/config/map.yaml)
