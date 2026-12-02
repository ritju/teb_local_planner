# 车辆点云轮廓外扩与可视化

## 当前实现

当 `enable_vehicle_scan_grid=true` 时，`/vehicle_scan_points` 的新鲜点云写入机器人周围滚动栅格。车辆栅格只叠加车辆点云观测，不再接受 converter 多边形填充或续期；占据格按最后观测时间与 `vehicle_scan_cache_time_s` 过期。栅格中的八邻域连通分量生成车辆障碍物；一个或两个占据格生成圆形障碍物，更多占据格生成凸包多边形。多边形用 32 个方向近似半径为 `vehicle_hull_margin_m` 的圆盘外扩；圆形障碍物直接增加相同半径。生成的障碍物带有车辆来源标记，使用有符号实体距离建边，并在轨迹输出前执行独立的车辆轮廓硬检查。`min_obstacle_dist` 继续用于优化目标。

`vehicle_hull_margin_m` 是长度，不是按中心缩放的比例。旧参数 `vehicle_scan_hull_inflation` 已移除，已有部署 YAML 应改用新名称；未配置时默认 0.5 m。`vehicle_hull_scale` 未引入。外扩只影响点云栅格生成的 TEB 障碍物，不改变 `/vehicle_poses_around` 的贴边门控，也不改变 costmap converter 原始障碍物。

`src/nav2_bringup/params/nav2_params.yaml` 已使用 `vehicle_hull_margin_m: 0.5` 与 `publish_vehicle_hull_debug: true`，不再提供旧的 `vehicle_scan_hull_inflation`。该部署 YAML 中也移除了 `new_vehicle_distance_threshold` 和 `erase_vehicle_distance_threshold`：目前位姿回调使用 `TebLocalPlannerROS` 构造时的 5 m、10 m 成员值，读取到配置结构中的同名参数并未用于回调。`close_vehicle_distance_threshold` 仍用于没有有效墙段时的车辆近距门控。滚动栅格分辨率和宽高继续使用；`vehicle_scan_polygon_fill_threshold` 与 `vehicle_scan_max_stale_cycles` 已从代码和两个 YAML 中移除，改用 `vehicle_scan_cache_time_s: 0.5`。修改 YAML 需要重新加载控制器；秒级缓存参数也支持动态设置。

## 参数与接口

| 参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `enable_vehicle_scan_grid` | `false` | 启用现有点云滚动栅格和车辆轮廓障碍物 |
| `vehicle_scan_cache_time_s` | `0.5` s | 占据格从最后观测时间起的缓存寿命；必须有限且 >0 |
| `vehicle_hull_margin_m` | `0.5` m | 车辆轮廓向外扩张距离；负值运行时按 0 处理 |
| `publish_vehicle_hull_debug` | `true` | 在轮廓生成时发布原始和外扩轮廓 |
| `vehicle_obstacle_debug_log_interval` | `1.0` s | 车辆建边、残差、穿透及可行性日志间隔；<=0 只关闭日志 |
| `feas_contour_margin` | `0.0` m；部署为 `0.05` m | 已有参数；车辆硬检查要求有符号距离严格大于该值，负配置按 0 处理 |

上述配置参数由配置加载和动态参数回调读取；更改后后续规划周期使用新值。话题 `teb_vehicle_hull_markers` 为 `visualization_msgs/MarkerArray`，坐标系为配置中的 `map_frame`。青色 `vehicle_hull_raw` 是栅格连通分量的原始轮廓，橙色 `vehicle_hull_margin` 是实际送入 TEB 的轮廓。每周期先发布 `DELETEALL`，marker 有 0.5 s 生命周期；没有新观测时车辆格到期清除，后续规划周期清除对应轮廓。

## 诊断与边界

在 RViz 中加入 `MarkerArray`，订阅 `/teb_vehicle_hull_markers`（相对话题名按节点 namespace 解析，以实际 ROS 话题为准）。确认橙色轮廓包围青色轮廓，并结合 `/teb_vehicle_scan_grid` 区分栅格占据与优化使用的轮廓。启用开关为 `false` 时只创建发布者，不生成轮廓 marker。车辆栅格和轮廓在终点搜索前独立更新，不再要求启用 costmap converter；使用 converter 或普通 costmap 障碍物路径时，都会追加同一份车辆轮廓快照。

秒级失效和旧帧不续期已实现；两路车辆数据的统一贴边门控、直接从完整点云逐簇提取轮廓尚未实现。滚动窗口仍可能裁剪车辆，历史格叠加、栅格量化和凸包仍可能使轮廓不同于当前帧点云。

## 验证结果（2026-12-01）

- 执行 `colcon build --merge-install --packages-select teb_local_planner --base-paths src/teb_local_planner --parallel-workers 1 --cmake-args -DTEB_SERIALIZE_COMPILATION=ON -DBUILD_TESTING=OFF`，构建成功。
- 检查模块源码与参数文件中已无 `vehicle_scan_hull_inflation` 或 `vehicle_hull_scale` 的使用；新参数通过声明、加载和动态参数回调接入。
- 未运行单元测试、RViz 或实车；未验证实际避让距离、车辆移动时的栅格拖尾、数据断流或规划耗时。构建成功不代表这些场景已验证。

## 部署 YAML 清理验证（2026-12-01）

- 对 `src/nav2_bringup/params/nav2_params.yaml` 执行 YAML 解析，并核对车辆参数块中的旧键已移除、新键和默认值存在。
- 本次只修改部署配置与本文档，未重新构建 TEB，也未启动导航栈验证部署加载结果。

## 轮廓穿透排查（2026-12-01）

本节保存修复前的诊断证据；修复后的行为见后面的“车辆实体距离、硬检查与建边诊断”。

本节为只读排查与离线数值复现结果，没有修改规划算法或运行参数，没有重启导航。进程映射显示运行中的控制器加载了本工作区 `build/teb_local_planner/libteb_local_planner.so`。

### 建边与距离计算

外扩轮廓通过 `appendVehicleScanInflatedHullObstacles()` 加入 `obstacles_`；`AddEdgesObstacles()` 使用机器人模型到障碍物的距离关联障碍并创建 `EdgeInflatedObstacle`。关联成功只保证存在代价边，不保证碰撞时存在有效的优化梯度。当前距离与代价计算存在两个问题：

- `PolygonRobotFootprint::calculateDistance()` 最终调用 `distance_polygon_to_polygon_2d()`，计算的是两个多边形边界的非负距离，没有包含关系的穿透深度。车体完全位于车辆多边形内部时，也可能得到较大的正距离，进而使避障残差为零；若超过关联截断距离，还会被跳过。
- 边界相交时，`distance_segment_to_segment_2d()` 返回 0。只要小幅移动和转动后边界仍相交，距离和两项残差均不变，数值雅可比为零。提高权重不能从这条边产生脱离碰撞的方向。

此外，内部正距离使软膨胀残差可能通过向轮廓更深处移动而减小。该代价不能作为实体多边形的正确穿透代价。

### 运行参数与离线复现

从 `/controller_server/get_parameters` 读取：`footprint_model.type=polygon`，车体顶点为 `[[1.15,0.65],[1.15,-0.65],[-0.68,-0.65],[-0.68,0.65]]`；`min_obstacle_dist=0.1`、`inflation_dist=0.4`、`penalty_epsilon=0.05`、`weight_obstacle=1000`、`weight_inflation=0.1`、`obstacle_cost_exponent=1`、`legacy_obstacle_association=false`。强制关联阈值为 0.15 m，截断阈值为 0.5 m。

采集到的青色原始矩形为 x=2.1～4.1、y=-0.9～1.1；橙色外扩轮廓为该矩形外扩 0.5 m 的 36 顶点多边形。将采集的顶点和车体尺寸传入真实的 `PolygonObstacle`、`PolygonRobotFootprint`、`EdgeInflatedObstacle`，分别对 x、y、yaw 做 ±1e-6 的中心差分，结果如下。测试位姿为离线构造，yaw 均为 0；不是本次在线轨迹中的碰撞样本。

| 位姿 (x,y) | 几何关系 | 返回距离/m | 硬避障残差 | 膨胀残差 | 单边加权平方代价 |
| --- | --- | ---: | ---: | ---: | ---: |
| (3.0,0.0) | 车体完全在外扩轮廓内部 | 0.45 | 0 | 0 | 0 |
| (4.5,0.0) | 车体边界与外扩轮廓相交 | 0 | 0.15 | 0.4 | 22.516 |
| (3.0,-0.5) | 车体完全在外扩轮廓内部 | 0.243843 | 0 | 0.156157 | 0.0024385 |

前两行的两项残差对 x、y、yaw 的六个数值导数全部为 0。第二行距离为 0，会满足强制关联条件；即使已建立代价边，也会处于碰撞代价不变的区域。表中的代价使用权重倍数 1；外层权重递增不改变零残差或零雅可比这一结论。

### 可行性检查与验证边界

在线读取的 `feasibility_check_obstacle_contours=false`、`feasibility_check_dynamic_prediction=false`，使 `isTrajectoryContourFeasible()` 直接返回 true。车辆外扩栅格仅发布为调试 OccupancyGrid，没有写入 Nav2 主代价图；当前本地代价图的 `rgbd_obstacle_layer.observation_sources=scan_mark`，该来源为 `/scan`。因此 `/vehicle_scan_points` 的外扩区域没有通过这一路接入代价图碰撞检查；真实传感器仍可能独立观测到车辆。

本次 3 s 采集收到 30 帧轮廓、30 帧轨迹、30 帧车辆点云。选取的轮廓和轨迹具有相同 ROS 时间戳 5855.48 s；该帧轨迹有 20 个位姿，最近车体到外扩轮廓边界距离约为 1.167 m，本次在线样本没有穿透。以上离线结果确认了能够导致穿透的代价函数缺陷，未测量运行中优化器每轮实际建立的车辆边数，也未证明历史截图中的所有穿透都由同一原因引起。

复现程序、参数及采样数据暂存于 `/tmp/teb_vehicle_penetration_probe/`：`capture.py`、`runtime.json`、`runtime.txt`、`probe.cpp`、`result.csv`。C++ 复现程序按本工作区 `compile_commands.json` 的包含路径编译并链接现有 TEB 库，执行成功；未运行整套优化器回放或实车避让测试。

修正方向是为车辆凸轮廓提供包含穿透深度的有符号距离，并让障碍关联和代价计算使用同一距离；重叠时距离为负，使增加穿透深度会增加残差。还需要对车辆轮廓增加几何硬碰撞否决，并覆盖位姿之间的插值。若启用现有全障碍物轮廓检查，应先核对贴边引导线等特殊障碍物的处理。将相同多边形改由 costmap converter 输出，不会改变本节验证的距离与代价行为。

## 车辆实体距离、硬检查与建边诊断（2026-12-01）

### 方法与兼容性

- `Obstacle::isVehicleObstacle()` 标记滚动栅格生成的车辆多边形及小簇圆形。普通 converter 障碍物、贴边引导线沿用原来的距离处理。取消 converter 填充后车辆格仅来自车辆点云及其有效历史；仍未实现逐车实例关联。
- `signed_distance_convex_polygons_2d()` 在分离时返回边界的欧氏距离，在重叠时通过分离轴计算负的最小平移脱离深度，完全包含也返回负值。接触为 0。车辆障碍物的点、线段、多边形以及预测距离接口统一使用该方法，小簇圆形也处理被车体完全包含的情况。车辆轮廓和机器人多边形应为有序凸多边形；对非凸车体不保证最小穿透深度准确。
- `AddEdgesVehicleObstacles()` 为每个中间位姿关联范围内的所有车辆轮廓创建 `EdgeObstacle` 或 `EdgeInflatedObstacle`，不参与普通障碍物左右各选一个的竞争，也不受 legacy 最近位姿策略限制。范围取 0、`inflation_dist`、`min_obstacle_dist * obstacle_association_cutoff_factor`、`min_obstacle_dist * obstacle_association_force_inclusion_factor` 中的最大值；负距离总被计入。固定起点和终点不添加位置代价边，但仍接受硬检查。`weight_obstacle=0` 仍关闭建边，不关闭车辆硬检查。
- `isVehicleTrajectoryFeasible()` 在通用轮廓检查开关之前执行，遍历整条轨迹的所有位姿，包括起终点，不受 costmap 检查的前视距离限制。车辆距离必须有限且大于 `max(0, feas_contour_margin)`。车辆兼作 wall guide 时不接受车辆建边或车辆否决。
- 相邻位姿按位置线性、yaw 最短角插值。使用“平移长度 + 车体外接半径 × 转角”作为整段车体点运动上界；只有端点间隙足以保证整段安全才接受，否则递归检查中点。遇到碰撞立即拒绝；细分运动尺度达到 1 mm、递归深度达到 20 或单段中点检查达到 8192 次后，仍不能证明间隙安全也会保守拒绝。此方法避免固定采样漏过窄障碍。自定义车体模型未提供有限外接半径时，旋转段也会保守拒绝。

有符号距离使穿透残差随穿透深度变化；在完全对称的最小脱离方向交界处仍可能不可导、中心差分抵消，因此优化不能保证一定绕出。硬检查保证这些失败候选不会被当作可行轨迹接受；HCP 按已有策略尝试其他候选或返回规划失败，单轨迹模式直接返回失败。

### 参数、日志与部署

新增 `FollowPath.vehicle_obstacle_debug_log_interval`，单位秒，默认及两个 YAML 的配置值均为 1.0。动态参数回调可以修改，<=0 只关闭 INFO 诊断日志。车辆否决 WARN 日志保留 1 s 节流；硬检查始终随有效车辆障碍物执行。`feasibility_check_obstacle_contours=false` 不再关闭车辆检查，但仍保持原来对普通障碍物的开关语义。

最后一轮外层优化在清图前读取真实车辆障碍边的残差与信息矩阵，保存为 `vehicleObstacleDiagnostics()` 快照。对被检查的候选输出 `[TEB vehicle]`：

| 字段 | 含义 |
| --- | --- |
| `teb` | 候选优化器地址；HCP 可能依次检查多个候选，不应把不同地址的计数相加作为单条轨迹统计 |
| `hulls` / `edges` / `nonzero` | 车辆轮廓数、最后一次优化的车辆位置代价边数、至少一项残差非零的边数 |
| `error_max=(a,b)` | 主避障残差与软膨胀残差各自的最大值；不是加权代价 |
| `cost=(a,b)` | 两项残差经各自信息权重计算的平方代价和，包含最后一轮权重倍数 |
| `min_edge_d` | 优化后车辆已建边位姿的最小有符号距离；没有车辆边时为 inf |
| `min_check_d` / `max_penetration` | 几何硬检查最小距离、已建边和已检查样本中最大穿透深度，单位 m；硬检查拒绝后不再遍历剩余样本，因此不是整条失败轨迹的最大穿透 |
| `feasible` / `check_samples` | 车辆硬检查结果、距离计算次数；通过不代表整个导航栈或其他障碍物检查已通过 |

`[TEB vehicle veto] collision` 表示采样到实体碰撞、间隙不足或无效距离；`sweep clearance not certified` 表示在计算界限内不能证明连续运动安全。现有青色/橙色 Marker 保留，配合上述日志核对实际输入几何和建边结果。

本次修改需要重新编译并重启控制器加载新库；单独修改动态日志间隔无需重启。验证使用隔离构建目录 `/tmp/teb_vehicle_fix/`，不会覆盖运行中导航加载的工作区库。

### 修复验证

测试入口为 `teb_local_planner/test/teb_vehicle_obstacle_test.cpp`。实际执行的验证：

- 隔离构建整个 TEB 库与新增测试目标成功，命令如下。构建出现 `teb_local_planner_ros.cpp` 原有两处 `%zu` 对应 `int` 的日志格式警告，本次没有修改这些代码。

  ```bash
  CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon --log-base /tmp/teb_vehicle_fix/log build \
    --build-base /tmp/teb_vehicle_fix/build --install-base /tmp/teb_vehicle_fix/install \
    --merge-install --packages-select teb_local_planner --base-paths src/teb_local_planner \
    --parallel-workers 1 --cmake-target teb_vehicle_obstacle_test \
    --cmake-args -DTEB_SERIALIZE_COMPILATION=ON -DBUILD_TESTING=ON
  ```

- 最终增量构建 `cmake --build /tmp/teb_vehicle_fix/build/teb_local_planner --target teb_vehicle_obstacle_test -j2` 成功。
- 通过以下命令运行 CTest，XML 记录 15 个用例全部通过，0 个失败、0 个错误。显式设置库路径很重要：工作区原有 `LD_LIBRARY_PATH` 会优先找到旧版 TEB 库，未设置时首次测试因缺少新增符号而未能启动。`ldd` 已确认本次测试实际加载 `/tmp/teb_vehicle_fix/build/teb_local_planner/libteb_local_planner.so`。

  ```bash
  LD_LIBRARY_PATH=/tmp/teb_vehicle_fix/build/teb_local_planner:$LD_LIBRARY_PATH \
    ROS_DOMAIN_ID=87 ctest --test-dir /tmp/teb_vehicle_fix/build/teb_local_planner \
    -R '^teb_vehicle_obstacle_test$' --output-on-failure
  ```

- 用例覆盖：完全包含与脱离深度、边界穿透、分离距离、顶点反序与整体旋转不变性、点/线段/预测距离、小簇车辆圆形包含、普通多边形距离兼容性、真实 g2o 数值雅可比、两种关联模式下精确车辆边数与残差/代价统计、`min_obstacle_dist=0` 的穿透关联、截断因子为 0 时的强制关联、权重及通用检查关闭时的车辆否决、0.1 mm 宽窄障碍穿越、转向扫掠碰撞、yaw 跨 ±π 的最短角插值、接触和间隙检查，以及 wall guide 排除。
- 对文档中的矩形回归几何，原来内部距离为 `+0.45 m` 的位姿现在为 `-2.05 m`，边界相交位姿为 `-0.78 m`；两者主避障残差均大于 0.15，真实 g2o 雅可比范数均大于 0.5。该回归使用矩形测试轮廓，不应将其穿透深度数值直接替代前文采集的圆角外扩轮廓数据。
- 两个 YAML 均成功解析，新日志参数为 1.0，`vehicle_hull_margin_m` 保持 0.5。`git diff --check` 通过。

测试域与现有导航隔离。没有覆盖或重载运行中的工作区 TEB 库，没有启动 Nav2 在线回放或实车；没有验证实际绕行成功率、传感器断流、非凸车体、复杂多车环境及控制周期耗时，也没有运行其他模块的完整测试集。几何硬检查可以拒绝失败候选，不代表优化器一定找到绕行路径。

## 取消 converter 填充与秒级缓存（2026-12-01）

### 最终行为

`updateVehicleScanOccupancyGrid()` 不再接收 converter 障碍物。删除原来依据多边形内占据格数量进行填充和刷新寿命的逻辑；普通 converter 障碍物仍通过原来的障碍物更新路径加入 TEB，但不会写入车辆栅格。

车辆栅格保留有效历史占据格，每格保存 `int64_t` 纳秒观测时间。窗口重映射仅搬移世界位置与观测时间，不续期。每次更新删除年龄大于等于 `vehicle_scan_cache_time_s` 的格；没有新消息、空帧或 TF 失败也会进行历史过期检查。空帧不会立刻抹除其他观测留下的格。

点云回调保存最新待处理帧、接收时间及序号。一个接收序号成功处理后不再重复投影，不会在后续规划周期重置观测时间。观测时间规则如下：

- `header.stamp` 非零时使用采集时间，并用接收时间限制其上限；因此延迟帧和重复发布相同时间戳的帧不能延长格子的寿命。未来时间戳超过当前规划时间的帧直接丢弃。
- `header.stamp` 为零时使用 ROS 接收时间。此时无法判断发布端是否重复发送旧几何，因此发布端应提供准确采集时间戳。
- 非 map 坐标系按消息时间戳查询 TF；无时间戳时查询最新 TF。转换成功后点固定到地图坐标系。TF 暂缺时仅在原有效期内重试，不从重试成功时间重新计时。
- 同一格接受多个观测时保留较新的时间，较旧但仍有效的帧不会使新观测提前失效。

输入需要有效的 FLOAT32 xyz 字段和数据布局，非有限 XY 不写入栅格。ROS 时钟回退会清除旧时间线的格；改变栅格分辨率也会清空旧格，等待新帧补充。宽高和窗口移动继续按原有世界栅格索引重映射。

### 参数迁移与使用

两个 YAML 及构造默认值均使用：

```yaml
vehicle_scan_cache_time_s: 0.5  # s，必须有限且 >0
```

删除 `vehicle_scan_max_stale_cycles` 和 `vehicle_scan_polygon_fill_threshold` 的声明、读取、动态更新及 YAML 项，没有周期到秒的隐式换算。已有部署应删除这两个旧键并设置新键。新参数在加载时校验，非法值使配置加载失败；动态设置非法值会被拒绝。合法动态修改在下一次栅格更新时生效，已经过期删除的格不会因调大缓存时间恢复。

新二进制及 YAML 迁移需要重新构建和重启控制器。加载新版后可动态调整：

```bash
ros2 param set /controller_server FollowPath.vehicle_scan_cache_time_s 0.5
```

缓存使用 ROS 时钟；发布端和控制器需要相同的时间基准，缓存寿命应覆盖正常传输及识别延迟。仿真暂停会暂停年龄增长。过期在规划更新时执行；规划完全停止时不会主动发布空 OccupancyGrid，RViz 可能继续显示最后发布的栅格，恢复规划后才会刷新。

### 诊断与验证边界

`/teb_vehicle_scan_grid` 应只有当前有效车辆点云及未过期历史的占据格，converter 多边形内部不会因达到点数阈值而填满。停止新观测后，在达到缓存寿命的后续规划周期检查占据格和轮廓清除；不要把规划循环次数当作缓存寿命。已有 `[TEB vehicle]` 日志及青色/橙色 Marker 继续用于检查下游轮廓和建边。

DEBUG 日志 `vehicle scan: expired or future frame` 输出被丢弃帧的年龄与缓存寿命；TF 查询失败也输出 DEBUG 日志。字段或数据布局无效时输出 `invalid PointCloud2 layout or FLOAT32 xyz fields` WARN 日志。以上日志按 2 s 节流。

本次仍使用机器人附近的矩形滚动窗口、格中心拟合、八邻域连通分量及凸包外扩；没有实现车辆完整点簇准入、凹形还原或移动目标跟踪。局部终点避开车辆的选点已在后续章节实现。短时历史仍可能产生移动拖尾。

### 实际验证结果

- 在 `/tmp/teb_vehicle_fix/build/teb_local_planner` 重新配置并构建完整库及 `teb_vehicle_scan_grid_test`、`teb_vehicle_obstacle_test` 成功。构建仍有上文记录的原有两处日志格式警告，没有新增编译错误。执行命令：

  ```bash
  cmake -S src/teb_local_planner/teb_local_planner \
    -B /tmp/teb_vehicle_fix/build/teb_local_planner \
    -DTEB_SERIALIZE_COMPILATION=ON -DBUILD_TESTING=ON
  cmake --build /tmp/teb_vehicle_fix/build/teb_local_planner \
    --target teb_vehicle_scan_grid_test teb_vehicle_obstacle_test -j2
  LD_LIBRARY_PATH=/tmp/teb_vehicle_fix/build/teb_local_planner:$LD_LIBRARY_PATH \
    ROS_DOMAIN_ID=87 ctest --test-dir /tmp/teb_vehicle_fix/build/teb_local_planner \
    -R '^teb_vehicle_(scan_grid|obstacle)_test$' --output-on-failure
  ```

- `test/teb_vehicle_scan_grid_test.cpp` 的 13 个用例全部通过：时间而非循环次数控制过期、新帧逐格刷新、空帧保留未到期历史、延迟及重复时间戳不能续期、未来帧拒绝、无时间戳接收时刻回退、滚动窗口保留世界位置和时间、按采集时刻 TF 转换且不重复重投影、TF 重试不续期、时钟回退、动态寿命/分辨率修改、converter 不填充也不刷新格子、无效输入处理、参数声明/加载/动态校验。
- 原有车辆有符号距离、建边及硬碰撞检查的 15 个用例全部通过；两个测试程序合计 28 个用例，0 个失败、0 个错误。
- 两个 YAML 解析成功，新缓存值均为 0.5；实现及运行 YAML 中均无旧填充阈值、周期数或 stale/touched 数组的使用。`git diff --check` 通过。

以上为可控 ROS 时钟下的函数及集成路径回归，包括真实 converter 更新入口的模拟输入，没有验证导航现场的发布端断流、实际 TF 延迟、移动目标拖尾、控制周期耗时或实车行为。没有部署或重启运行中的导航；新库仍位于隔离构建目录。

## 车辆轮廓参与局部终点搜索（2026-12-02）

### 方法与调用顺序

车辆轮廓可能超出局部代价图；原先终点只检查局部代价图的可见格，可能落入车辆外扩轮廓。TEB 的固定终点不会被位置代价边推开，所以本次把车辆占用判断加入现有 `transformGlobalPlan()` 选点流程。

每个控制周期先根据车辆点云及秒级历史更新车辆栅格并生成轮廓快照，然后选择局部终点。普通障碍物更新完成后，将快照中的同一批障碍物对象追加到优化器的 `obstacles_`。两步使用相同的几何、外扩距离和缓存结果，中途收到新点云留到下一周期处理。车辆生成流程不再依赖 converter，即使未启用 converter 或 converter 暂无输出也可运行。

普通候选终点必须同时通过两种检查：

1. 局部代价图保持现有可见格规则：按候选朝向放置侧向加宽的 footprint，检查与局部图相交的格；已观测范围内 lethal 和 unknown 阻塞（沿用既有 blockingCost 规则），图外部分不因此直接阻塞。
2. 车辆检查使用优化器的完整 `robot_model` 与外扩车辆轮廓计算最小有符号距离，要求 `d > max(0, feas_contour_margin)`。这不是只检查候选中心所在格，也不会把橙色轮廓再次外扩 `vehicle_hull_margin_m`。局部代价图外仍要检查已知车辆轮廓；车辆轮廓之外无额外观测时，沿用普通图外候选的规则。

启用 `global_plan_overwrite_orientation` 时，提前按现有 `estimateLocalGoalOrientation()` 估算每个候选最终朝向再判定；只改写最终选中终点的朝向，输出轨迹初始化路径的中间位姿仍保留源朝向。真正送入 TEB 前再检查一次最终朝向与当前车体模型。如模式切换改变车体模型、导致新终点被车辆占用，会清空旧轨迹并拒绝本周期，下一周期重新选点。

原局部终点被车辆占用时，从该点向前沿路径找第一个通过两图及既有前后安全间距的点；前方找不到时向后退找安全点。遇到当前行急转角、搜索长度上限或全局路径末尾即停止，不跨行另找终点。远处有其他车辆不会单独触发把安全局部终点一直推过全部车辆。保留原有 costmap 的行尾/近尾障碍调整逻辑，未统一改成另一种覆盖路径策略。

如果搜索范围内没有安全点，输出 `no_safe_terminal`，拒绝规划并保留原路径；有车辆占用参与的当前行不会因临时车辆障碍删除剩余覆盖路径。全局最终终点也参与车辆占用判断：启用已有 `enable_occupied_goal_stop` 时，沿用原有停车等待机制，停车候选额外接受车辆检查；停车点仍要求完整 footprint 位于局部代价图内。单纯车辆占用可在车辆轮廓消失并满足已有 `occupied_goal_clear_duration` 后释放；若同时记住了普通代价图阻塞格，仍要求这些格重新可见且清空。

### 搜索长度与参数

从当前选中的最近路径点起累计路径弧长，车辆功能启用时的搜索上限为：

```text
base = max(local_full_width, local_full_height,
           vehicle_full_width, vehicle_full_height)
raw_limit = base + transform_global_plan_search_margin_m
search_limit = max(0.001, max_global_plan_lookahead_dist, raw_limit)
```

局部图尺寸来自实际格数乘分辨率；车辆图已经初始化时也使用实际格数乘缓存分辨率，未初始化时回退到配置宽高。使用完整宽高，不取半径或对角线，也不假定两张图同一原点。正余量增加范围、负余量减小范围；不能缩到正常前视长度以内，避免负值使搜索无效。稀疏路径不会将超过上限的第一个路径点纳入候选，也不会额外生成插值终点。

正常前视窗口仍使用 `max_global_plan_lookahead_dist` 和既有 `transform_global_plan_costmap_span_scale` 裁剪；仅在占用或原有行尾规则要求时延长。车辆启用后，搜索上限改用上述两图公式，不再使用局部图的两倍。关闭 `enable_vehicle_scan_grid` 时，恢复原有 `transform_global_plan_costmap_span_scale` 搜索范围及原有候选朝向规则。

新增三个参数，已接入声明、加载和动态修改，并同步到两个 YAML：

| 参数（`FollowPath.` 前缀） | 默认值 | 作用 |
| --- | ---: | --- |
| `transform_global_plan_search_margin_m` | `0.0` m | 两图最大完整宽高后的有符号余量；必须有限 |
| `publish_vehicle_goal_search_debug` | `true` | 发布终点搜索 MarkerArray；关闭后发布清除命令 |
| `vehicle_goal_search_debug_log_interval` | `1.0` s | 搜索 INFO 日志间隔；有限，<=0 关闭该日志 |

例如两图均为 10×10 m、正常前视为 2 m：余量 0 时搜索到 10 m，余量 1 时到 11 m，余量 -1 时到 9 m，余量 -20 时以下限 2 m 搜索。当前部署车辆图宽高仍按 YAML 中的现有值使用，本次没有强制同步两张图的尺寸。

```bash
ros2 param set /controller_server FollowPath.transform_global_plan_search_margin_m 1.0
ros2 param set /controller_server FollowPath.publish_vehicle_goal_search_debug true
ros2 param set /controller_server FollowPath.vehicle_goal_search_debug_log_interval 1.0
```

### 日志与可视化

新增日志前缀 `[VehicleGoalSearch]`，独立于全局 `debug_mode`。同一结果按间隔输出，结果类型变化立即输出，ROS 时间回退后也可重新输出。字段如下：

| 字段 | 含义 |
| --- | --- |
| `result` / `success` | `unchanged`、`advanced`、`retreated`、`global_goal_standoff`、`global_goal_hold`、`no_safe_terminal` 或 `final_footprint_or_yaw_changed`；success 仅代表终点检查通过 |
| `idx` / `limit_idx` | 原局部终点→选中点索引，以及当前行受搜索上限约束后的末点索引 |
| `limit` / `raw_limit` / `margin` | 有效搜索长度、未做前视下限处理的长度、有符号余量，单位 m |
| `hulls` | 本周期车辆轮廓快照数量 |
| `rejected(map/vehicle)` | 当前搜索行内分别被普通图、车辆轮廓占用的路径点数量；不是优化失败次数，两种计数可能重叠 |
| `goal` / `d_vehicle` | 最终候选坐标、完整车体到车辆轮廓的最小有符号距离；无车辆为 inf，负值为穿透 |

在 RViz 添加 `MarkerArray`，话题为相对名 `teb_vehicle_goal_search_markers`；默认无 namespace 时为 `/teb_vehicle_goal_search_markers`，请以 `ros2 topic list` 的实际解析结果为准。坐标系为规划的 global frame，与车辆轮廓共用。每次先发 `DELETEALL`，新 marker 生命周期为 1 s：

| namespace / 颜色 | 含义 |
| --- | --- |
| `original_goal` / 橙色球 | 调整前的正常局部终点 |
| `selected_goal` / 绿色球 | 通过检查的选中终点；停车保持或搜索失败时不显示 |
| `search_range` / 蓝色线 | 本周期检查的当前行路径范围 |
| `vehicle_rejected` / 红色点 | 因车辆实体轮廓及间隙要求被拒绝的候选 |
| `costmap_rejected` / 紫色点 | 被局部代价图可见阻塞格拒绝的候选 |
| `decision` / 白色文字 | 结果、原/新索引、搜索上限及车辆距离 |

结合青色/橙色 `teb_vehicle_hull_markers` 和原有 `[TEB vehicle]` 日志，分别确认输入轮廓、终点选取和优化后的轨迹硬检查。

### 验证与边界

验证入口为新增 `test/teb_vehicle_goal_search_test.cpp`；回归目标还包括车辆缓存、车辆代价边/硬检查、原有路径窗口和主流程测试。本次在 `/tmp/teb_vehicle_fix/` 隔离构建完整库及以下五个测试目标成功，最后重新编译终点搜索目标，确保最终的中间姿态保留修正已经进入库。构建仍有前文记录的两处原有日志格式警告。

```bash
cmake -S src/teb_local_planner/teb_local_planner \
  -B /tmp/teb_vehicle_fix/build/teb_local_planner \
  -DTEB_SERIALIZE_COMPILATION=ON -DBUILD_TESTING=ON
cmake --build /tmp/teb_vehicle_fix/build/teb_local_planner \
  --target teb_vehicle_goal_search_test teb_vehicle_scan_grid_test \
  teb_vehicle_obstacle_test teb_plan_window_test teb_main_flow_test -j2
LD_LIBRARY_PATH=/tmp/teb_vehicle_fix/build/teb_local_planner:$LD_LIBRARY_PATH \
  ROS_DOMAIN_ID=87 ctest --test-dir /tmp/teb_vehicle_fix/build/teb_local_planner \
  -R '^(teb_vehicle_(goal_search|scan_grid|obstacle)_test|teb_plan_window_test|teb_main_flow_test)$' \
  --output-on-failure
```

最终 XML 结果如下，合计 50 个用例，49 个通过、1 个既有配置断言失败，0 个错误；上述 CTest 整体返回 8，不能表述为全部通过。

| 目标 | 实际结果 |
| --- | --- |
| `teb_vehicle_goal_search_test` | 18/18 通过 |
| `teb_vehicle_scan_grid_test` | 13/13 通过 |
| `teb_vehicle_obstacle_test` | 15/15 通过 |
| `teb_plan_window_test` | 2/2 通过 |
| `teb_main_flow_test` | 行为组合用例通过；`usesFollowPathParamsFromYaml` 配置断言失败（1/2 通过） |

新增用例覆盖：车辆超出局部图时向前调整固定终点、多个车辆之间优先选第一个安全间隙、安全原终点保持正常前视、正负余量及前视下限、两图实际尺寸优先、关闭车辆图时原有范围、完整车体间隙、急转角截断、无安全点保留覆盖路径、两种障碍来源共同拒绝候选、图外全局终点车辆停车及释放、安全退让停车点、最终估计朝向与中间原朝向保留、成功/失败 Marker 内容及关闭清除、稀疏路径严格限长、轮廓快照与优化器对象共享、新参数声明/加载/动态修改及非法值拒绝。

唯一失败发生在原有 `test/teb_main_flow_test.cpp:9`，硬编码要求 `weight_obstacle=1000`；它加载的样例 `params/teb_params.yaml` 未声明该参数，实际使用构造默认值 50。用 `git show HEAD:...` 分别核对了原版本测试、样例 YAML 和构造默认值，原版本已经存在这三者的不一致；本次没有修改该测试或避障权重。主流程的另一个用例 `walksEachModuleThenMainFlow` 使用三个固定种子，实际通过。

`ldd` 确认测试加载的是隔离构建库；两个 YAML 解析及新增键默认值检查通过，`git diff --check` 通过。Marker 验证检查的是消息内容、清除动作和成功/失败语义，没有启动 RViz 验证实际显示。

搜索只检查有限弧长内的已有路径点，不为每个候选运行一次 TEB。计算量仍随路径点密度、车体/轮廓顶点数及车辆轮廓数增加；大正余量也可能使实际送入 TEB 的路径变长。没有新增降采样或自动耗时调参，未承诺实时性或一定迭代出绕行路径。终点合法不等于中间路径可行，轨迹仍必须通过原有车辆全轨迹硬检查。

现有滚动栅格裁剪、凸包合并、历史拖尾和点云时间/TF 有效性边界保持；本功能只能避开当前快照中的车辆。尚未进行 Nav2 在线回放、RViz 实际显示或实车验证。隔离编译不会更新运行中的控制器，部署需重新编译并重启加载。
