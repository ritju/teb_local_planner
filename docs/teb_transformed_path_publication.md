# `/teb_transformed_path` 发布时机

## 最终行为

TEB 插件的 `computeVelocityCommands` 在成功得到 `transformed_plan`、并完成当前周期的角点裁剪后，生成一份局部路径窗口并发布 `teb_transformed_path`（通常解析为 `/teb_transformed_path`）。窗口从当前路径首点起，沿相邻点的弧长累计至 `transform_path_line_length`，包含首次达到阈值的点；整条路径不足阈值时发布现有全部点。路径为空时发布空 Path，只有一个点时发布单点 Path。Path 的坐标系与时间戳沿用首个路径点，Pose 列表保持原有坐标和顺序。

发布不再受 `USE_CURB_OR_WALL`、`weight_wall_line_dist`、剩余全局路径长度等贴边条件门控。贴边逻辑在其原有条件满足时读取**同一份窗口的副本**，并保留原有进入、退出和安全检查。发布器仍是深度 1、reliable、volatile 的普通 ROS 2 Publisher。

这个话题表示当前转换后的**参考路径窗口**，不是优化后实际执行的 TEB 轨迹。它在本周期后续的轨迹可行性检查之前发布；若后续规划失败，已发布的窗口不代表机器人会沿它运动。CURB 模式的 `/camera1/extracted_line_path` 会在下一次回调送回 TEB，原有异步链路仍在；普通模式只新增 Path 发布，不启用 CURB 订阅。若相机检测节点也向 `/camera1/extracted_line_path` 发布，需要在部署侧避免两个来源同时驱动该话题。

“实时”指控制器收到导航任务后每次运行 `computeVelocityCommands` 时发布；导航结束、控制器未调用、TF 或全局路径转换在发布点前失败时，没有独立定时发布。当前 `nav2_params.yaml` 的 `controller_frequency` 为 10 Hz，实际频率取决于控制循环能否执行。

## 参数与接口

| 参数 | TEB 内部默认值 | 当前 `nav2_params.yaml` 值 | 单位及作用 |
| --- | ---: | ---: | --- |
| `FollowPath.transform_path_line_length` | 2.0 | 2.5 | 米；决定发布与贴边匹配共用的局部路径窗口弧长 |

本次未新增参数或改变话题名称、消息类型与 QoS。该参数由 TEB 配置加载，修改部署配置后需重启或重新配置控制器才能确保窗口值更新。下游 `wall_lines_to_path` 使用此 Path 按接收时间判断新鲜度，默认 `plan_timeout_s=0.5` 秒；本次改动不改变它对 TF 和墙线几何筛选的处理。

## 诊断与验证

```bash
ros2 topic info -v /teb_transformed_path
ros2 topic hz /teb_transformed_path
ros2 topic echo /teb_transformed_path --once
```

导航执行且 `transformed_plan` 有效时，应持续收到 Path；普通导航模式也应发布。若话题停发，检查控制器是否仍在执行 `computeVelocityCommands` 以及 TF、全局路径转换是否在发布点前提前返回或抛异常。若 Path 持续但 `/camera1/extracted_line_path` 为空，应检查墙线时间戳 TF 和转换节点的几何阈值；该输出仍可能因墙线输入条件而不稳定。

2026-12-03：执行 `CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --merge-install --packages-select teb_local_planner --base-paths src/teb_local_planner/teb_local_planner --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF`，完整构建成功。编译输出有两处原有 `%zu` 与 `int` 不匹配的日志格式警告，未影响构建。代码检查确认 `transformed_path->publish` 只保留在控制周期一处，贴边逻辑复用发布的局部窗口。

未重启正在运行的 controller，未实测普通模式的话题频率、动态 TF、真实机器人或贴边性能。已安装的新库需要控制器进程重新加载后生效；本次构建不能视为现场运行验证。
