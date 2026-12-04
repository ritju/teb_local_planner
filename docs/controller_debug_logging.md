# controller_server 调试日志开关

在 controller_server.ros__parameters 下设置 debug_mode（bool，默认 false），与 controller_frequency 同级，不放在 FollowPath 下。

```yaml
controller_server:
  ros__parameters:
    debug_mode: false
```

运行时切换：

```bash
ros2 param set /controller_server debug_mode true
ros2 param set /controller_server debug_mode false
```

true 时按原触发条件输出 `[PathWait]`、`原地转:`、`[NearHorizon]`、`[TEB cost dbg]` 日志；false 时关闭这四类日志。导航运行期间可以切换，无需停止 FollowPath。

开关仅控制日志，不更改 logger 等级，不修改 INFO / DEBUG 宏及节流周期，不改变规划、碰撞检查、停车或 Marker 发布。已有 DEBUG 级日志仍受 logger 原等级过滤；普通 INFO 诊断保持 INFO 级。

`[TEB cost dbg]` 还遵循 FollowPath.debug_wall_obstacle_cost_interval（当前示例为 2.0 秒，<=0 关闭成本日志）及既有最优候选输出规则。关闭 debug_mode 时跳过仅为该日志进行的成本统计。

controller_server 声明根级参数；各 TEB 配置加载同一个参数并通过参数回调更新独立原子开关，兼容多控制器和优化工作线程。

当前运行的旧节点需要重启导航以加载此功能；加载之后即可用上述命令动态切换。

## 验证

- controller_server 动态参数测试 2 项通过，包含持有控制循环参数锁时切换 debug_mode；专用超时零速并返回 SUCCEEDED 的 action 测试 1 项通过。
- TEB 参数测试 3 项通过，包含根级启动参数加载、多个配置同步动态切换及 logger 等级保持。
- 终点占用停车测试 21 项、原地转测试 2 项通过。
- 源码核对确认原日志宏和级别不变，五个日志模块除输出条件外其他语句保持一致；两份 YAML 仅新增根级 debug_mode。

## 贴边墙线日志字段修正（2026-12-04）

`updateCurbLineVec` 过去在第二条夹角日志中把方向余弦直接乘 `180/π`，两条几乎平行的线因此显示约 `57.30`。现统一使用 `acos(abs(方向点积)) × 180/π`，并将反余弦输入上限钳为 1；方向相反但平行也显示约 `0°`。日志中的 `0.98 m` 由局部路径**起点**到墙线的垂距计算，并非多个路径点的平均距离，因此字段改为“路径起点到墙线距离”；“所选墙线到路径起点距离”也指同一数值。机器人到墙线距离由机器人位姿另行计算，不能与路径起点距离混用。

筛选仍使用原有的 `parallel_tolerance` 和 `distance_tolerance`，门控公式、参数默认值与输出话题均未改变。历史上这些候选线日志各自按 2 秒节流，可能不是同一控制周期的样本；现已改为下述周期快照。运行中的旧 controller 需重启并加载新构建结果后才会显示新字段。

验证：检查两处夹角日志现在共用同一个角度计算，墙线筛选仍使用未改动的方向余弦与路径起点距离；执行 `colcon build --merge-install --packages-select teb_local_planner --base-paths src/teb_local_planner/teb_local_planner --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF`，构建通过。尚未在运行中的机器人或仿真日志中验证实际显示。

## 贴边周期快照（2026-12-04）

`updateWallLineVec`、`updateCurbLineVec` 将原先各自节流的候选数量、几何量、选中状态和权重合为一条 2 秒节流的 INFO 日志，分别以 `[Edge following][wall]` 和 `[Edge following][curb]` 开头。每条记录中的路径长度、候选墙线长度、夹角、路径起点和机器人到墙线距离、当前线段、优化权重均取自**同一次更新调用**。`选中=0` 表示该次没有接受新墙线；`贴边中=1` 仍可能表示保留了上一条有效墙线。`状态` 和路沿的 `候选点数` 可用于区分无候选线、墙线过短、角度不符及距离超限；缺失的几何量和线段显示 `N/A`，不再以 `-1.00 m` 伪装成实测距离。例如 `状态=无候选线 候选点数=0 选中=0 贴边中=1` 表示本轮没有新路沿，但旧贴边模式仍在保持窗口中。

参考线和融合模式的选中结果统一由 `[Edge following][selected]` 输出；`来源` 指明 `reference`、`reference_cache`、`fusion_reference`、`fusion_cache`，或融合主来源的 `fusion_primary_match`（与参考线匹配）、`fusion_primary_lock`（仍在锁定窗口）、`fusion_primary_only`（参考线不可用）。该条在模式与权重更新后输出，包含所选线段、路径到线距离、机器人到线距离及当前权重；不同来源的路径距离按各自选线算法计算，不能一概视为多点平均值。`reference_cache` 和 `fusion_cache` 的距离字段沿用上次选线时的缓存值，并非当前位姿的重新测量。候选拒绝、退出、模式切换等事件日志保留独立输出；早期门控退出时只有对应事件日志。`[TEB cost dbg]` 在轨迹优化后统计，仍受 `debug_mode` 和自身间隔控制，不与选线快照同步。

没有新增参数或改变墙线筛选、轨迹优化与发布话题。执行 `colcon build --merge-install --packages-select teb_local_planner --base-paths src/teb_local_planner/teb_local_planner --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF`，完整构建、最终增量构建和 `N/A` 修正后的构建均通过；完整构建只报告 `teb_local_planner_ros.cpp` 中两处原有的 `%zu` 格式警告。源码核对确认墙线、路沿、参考线/融合选中结果分别只有一个周期快照节流调用点。尚未在运行中的机器人或仿真日志中检查新快照频率及顺序。
