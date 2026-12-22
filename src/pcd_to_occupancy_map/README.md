# 平地与比赛场地先验地图

节点读取 PCD，在 map 坐标系中为每个 XY 栅格选择一个行驶表面。在[场地参数](config/pcd_to_occupancy_map.yaml)中修改 `terrain_mode` 后重启地图节点。保留 `auto_terrain: true` 以发布 RViz 合成地图和地形话题。

- `flat`（默认）适合地面占已观测区域大多数的单层场地。根据各格表面高度的中位数筛选地面并拟合平面，按相对高度检测实体障碍。可通行格归为第 0 层，虚拟障碍图全零，无平台、坡道和楼梯标注。
- `competition` 适合地面、一级台和二级台在俯视图中互不重叠的比赛场地，启用平台高度、坡道、楼梯、通道校正和虚拟障碍规则。

## 生成与查看

在工作空间根目录运行 `./launch_perception.sh --static` 可直接查看占据栅格、彩色地形和通道标注。单独启动栅格包时默认只发布数据，加 `use_rviz:=true` 可打开同一视图。

```bash
source install/setup.bash
ros2 launch pcd_to_occupancy_map pcd_to_occupancy_map.launch.py pcd_file:="$PWD/src/fast_lio/PCD/scans.pcd"
```

默认只在内存中生成，追加 `save_prefix:="$PWD/src/fast_lio/PCD/grid"` 可另存 PGM 和 YAML。这两个文件只含占据状态，地形语义可用原 PCD 和地形配置重新生成。

## 比赛模式下从点云到有向图

1. 默认分辨率为 0.03 m。将每格高度排序，筛出有点数支持的高度簇，使用中值与邻域观测抑制离群点。对 3×3 邻域内仍缺失的格子，仅当扩大到 5×5 后四周有原始观测支撑且高度一致时补值。以实测米制高度识别名义高度为 0、0.60、0.90 m 的平台，默认容差为 0.08 m。
2. 对连续坡面拟合平面和长轴。按标称级高、进深对楼梯搜索踏步方向，按分辨率换算纵向约 0.10 m、横向 0.15 m 的搜索半径，检查多条纵向剖面和两端落脚区域。两级楼梯只需要一块中间踏面。0.72 m 的地面接近段、0.10 m 的中层出口段和短楼梯两端 0.35 m 的接近段计入通道。
3. 平台之间未获通道证据的落差、非平台表面及通道侧边用虚拟障碍封闭。局部跳变阈值为 0.10 m。传感器未观测到的区域保持未知。通道中仍检查高于预期坡面或踏面的障碍点簇。
4. 用四连通区域编号区分同高但隔离的平台。连接成立需要两个有效区域和连通的通道栅格。图只描述地形连接。

| 话题 | 内容 |
| --- | --- |
| `/map` | OccupancyGrid，空闲 0、实际或虚拟障碍 100、未知 -1 |
| `/terrain/elevation` | Image，32FC1 米制高程，缺失为 NaN，行序与 /map 相同 |
| `/terrain/level` | OccupancyGrid，平台 0、1、2，其他 -1 |
| `/terrain/type` | OccupancyGrid，平地 0、障碍 1、坡道 2、楼梯 3，未知以 /map 为准 |
| `/terrain/direction` | OccupancyGrid，上升方向角按一周 100 编码，非通道 -1 |
| `/terrain/virtual_obstacles` | OccupancyGrid，虚拟障碍 100，其他 0 |
| `/terrain/topology` | pcd_to_occupancy_map/msg/Topology，区域、通道编号、表面置信度、各区域层级及有向通道列表 |
| `/terrain/colored` | PointCloud2，浅灰、浅蓝、深蓝依次表示三层，绿为坡道，橙为楼梯，黑色为静态实体和虚拟障碍 |
| `/terrain/markers` | MarkerArray，区域、高度、通道方向及连接的层级 |
| `/terrain/map_view` | PointCloud2，定位 RViz 的 Combined map，按静态图分辨率在 map 的 z=0 平面绘制 |

显示层按 `/segmentation/obstacle_grid` 的采样时刻查询 TF，每个底图格心只绘制一次。每 100 毫秒刷新一次，优先显示本周期内有占据格且 TF 可用的最新帧，否则使用最新可用帧。实时占据格显示纯红色（`#FF0000`），其他格保留底图原色。超过 0.5 秒没有可用观测时恢复底图。规划使用的 `/map` 保持静态。

所有静态话题均使用 Reliable 和 Transient Local。数组按 `y * width + x` 索引。编号 0 表示不属于任何区域或通道，通道编号从 1 开始，对应 `passages[id-1]`。置信度为高度簇支持度，邻域补值为 0.25，踏步补值为 0.4。编号只在一次地图生成内有效。

## 比赛模式的人工校正

复制 [场地参数](config/pcd_to_occupancy_map.yaml)，通过 `terrain_params:=/绝对路径/文件.yaml` 传给静态启动文件。保留 `auto_terrain: true`。修改后重启地图节点。

`passage_overrides` 每组 9 个浮点数，按低端 XY、高端 XY、宽度、类型、方向、低层、高层填写。端点使用实际坡面或楼梯的边界，不含接近段。类型 2 为坡道，3 为楼梯。方向 0 禁用，1 仅上行，2 仅下行，3 双向。校正记录替换中心距离小于半宽的自动候选。端点落在错误平台、穿越无观测区域或被障碍完全截断的通道不会自动开放。

例如可在测试配置中禁用地面楼梯，检查 /terrain/topology 中的通道是否已关闭。

```yaml
    passage_overrides: [2.3, -2.15, 3.2, -2.15, 1.0, 3.0, 0.0, 0.0, 1.0]
```
