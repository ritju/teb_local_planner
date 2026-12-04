# 贴边侧隙权重与参数说明

## 当前行为

2026-12-04 撤回沿墙进度目标 `g_ref` 和近墙动态增益；优化边恢复固定目标 `desired_side_clearance`。对第 `i` 个轨迹点，侧隙 Pull 误差为 `g_i - desired_side_clearance`，其中 `g_i` 是 footprint 到墙线的距离。若 `g_i - desired_side_clearance > side_clearance_attract_max`，Pull 仍为零；过近时 Push 误差为 `max(side_clearance_push - g_i, 0)`。障碍、运动学和轨迹可行性检查保持原有行为。

侧隙边有**两个相乘的权重层**：

1. `TebLocalPlannerROS::computeWallLineDistWeightFromRobotDistance` 根据机器人**参考点到墙线的垂距** `d_wall` 调度基础权重。在 `min_wall_dist` 与 `distance_tolerance` 之间，从基础值线性过渡到 `wall_line_dist_weight_scale_at_distance_tolerance` 倍。`weight_wall_side_pull` 按同一比例同步缩放。超过 `distance_tolerance` 后该比例钳在远端值；墙线候选还要经过独立的几何门控。
2. `EdgeWallSideClearance::distanceWeightScale` 根据第 `i` 个轨迹点与轨迹起点（机器人）的**欧氏距离** `r_i` 调度该边的系数 `k_i`。`r_i=0` 时为 `wall_line_dist_weight_scale_at_robot`，`r_i >= wall_line_dist_robot_weight_radius` 时为 `wall_line_dist_weight_scale_far`，中间线性插值。Pull 和 Push 都乘 `k_i`。

因此 `W_pull,i = W_pull,base × wall_distance_scale(d_wall) × k_i`；Push 只乘 `k_i`。这两层输入距离不同，参数没有名称或赋值冲突，但远墙比例和近机器人比例会叠乘，使近处吸引力很弱。`wall_line_dist_weight_scale_far` 的“far”是轨迹点离**机器人**远，不是机器人离**墙线**远。

## 当前部署值及示例

| 参数 | `nav2_params.yaml` | 作用 |
| --- | ---: | --- |
| `wall_line_dist_weight_scale_at_robot` | 0.1 | 轨迹起点附近系数，减少急转 |
| `wall_line_dist_weight_scale_far` | 1.0 | 轨迹点距机器人达到 2 m 后的系数 |
| `wall_line_dist_robot_weight_radius` | 2.0 m | 上述两系数的线性过渡距离 |
| `wall_line_dist_weight_scale_at_distance_tolerance` | 0.1 | 机器人到墙线距离达到 1.0 m 时的基础权重比例 |
| `min_wall_dist` / `distance_tolerance` | 0.1 / 1.0 m | 机器人到墙线距离调度的两个端点；后者也用于墙线匹配 |
| `weight_wall_side_pull` / `weight_wall_side_push` | 100 / 200 | 侧隙 Pull / Push 基础权重 |
| `desired_side_clearance` / `side_clearance_attract_max` | 0.125 / 0.4 m | footprint 目标侧隙 / 远墙 Pull 关闭门限 |

例如机器人参考点距墙线 `d_wall=0.8 m` 时，基础 Pull 由 100 调度至约 30。轨迹点距机器人分别为 0、1、2 m 时，`k_i` 分别为 0.1、0.55、1.0，最终 Pull 信息权重约为 3、16.5、30。第 0 个轨迹点在 TEB 中是固定起点，实际可调轨迹从后续点开始。若 `d_wall` 达到 1.0 m，基础 Pull 为 10，近机器人系数 0.1 使第 0 个点的权重为 1；这解释了两层缩放叠乘后靠墙动力可能不足。

上述 `d_wall` 是机器人参考点到墙线的距离；`desired_side_clearance` 控制的是 footprint 侧隙，两者不能直接比较。现有三参数的更改会影响优化权重与转向行为，不会把 0.125 m 变成硬约束。编辑 YAML 后需重启或重新配置 controller 以加载新值；动态参数回调也支持这三个参数，但运行中的 YAML 文件改动不会自动生效。

## 诊断与验证边界

结合 `[updateCurbLineVec] ... 机器人与贴边线的距离`、`... 墙线距离权重 ... 侧隙Pull` 和 `[TEB cost dbg]` 的 `g0/g_avg/g_min/g_max`、`pull/push` 判断两层缩放与真实侧隙。若 `g - desired_side_clearance` 超过 `side_clearance_attract_max`，Pull 为零属于预期；若贴边模式退出或墙线为空，侧隙边不会加入优化。

2026-12-04：已删除上次新增的进度状态、阶段目标、近墙增益和六个对应参数；保留现有 `at_robot=0.1`、`far=1.0`、`at_distance_tolerance=0.1` 及原有权重公式。执行 `colcon build --merge-install --packages-select teb_local_planner --base-paths src/teb_local_planner/teb_local_planner --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF`，构建通过；仅有两处原有的 `%zu` 与 `int` 日志格式警告。YAML 解析检查通过，新方案的参数和源码引用均已清除；独立数值检查得到 `d_wall=0.8 m` 时第 0、1、2 m 轨迹点的 Pull 权重分别为 3、16.5、30。

尚未在仿真或实车中比较撤回前后的转角、求解成功率和侧隙收敛。当前运行的 controller 若仍加载旧二进制，需重启后才能使用撤回后的实现。
