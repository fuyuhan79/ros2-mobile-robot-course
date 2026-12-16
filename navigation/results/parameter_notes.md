# 2026 年 11 月 23 日导航参数与重试记录

使用 Humble 本机 Nav2 配置及已验证 sim_preflight.launch.py。导航节点仍在 /navigation；TF 保持全局 /tf 和 /tf_static，Map Server 与 AMCL 保持全局。Scan、Odom、Map 都用绝对名。控制器、行为服务的速度输出均显式接入平滑器输入。首轮使用上游行为树与 DWB，不使用教师 A* 或视觉控制。车辆平面碰撞包络约 0.33×0.31 m，外接半径约 0.226 m，代价地图使用 0.24 m 圆形半径，另有默认 footprint padding。全局/局部膨胀半径 0.55 m。全局导航禁止未知格。控制器终点容差设为 0.12 m、0.16 rad，验收阈值仍为 0.20 m、15°。速度上限 0.26 m/s、0.55 rad/s。

## 首次预检与目标执行

启动时全局代价地图等待 TF，随后进入 active。首次预检过早读取 TF，缓存还没准备好。结果表中的 `attempt1_goal1` 在发送目标前触发断言，路程为零。修改客户端后，我先等待最新的 TF 数据，再检查各项条件，保留原来的验收阈值。

[11 月结果表](results.csv)中的 `attempt2_goal1` 使用 [DWB](../config/navigation.yaml) 到达西南通道。下面的定位异常对应 `attempt2_goal2`。

第二目标在 DWB 下发生四次 Failed to make progress，恢复期间先长期原地转向，之后重新前进。触发停止的是运动中 AMCL 平面位置标准差持续超出 0.35 m；录包中的样本由 0.345 m 升至 0.367 m，取消已确认，仿真车停稳。没有发送第三目标。静止采入新激光后标准差降至约 0.05 m，无 /initialpose 注入及 Gazebo 反馈。

## 东北段重试

我只重启了导航层，切换到 [Regulated Pure Pursuit](../config/navigation_rotate_to_heading.yaml)，启用朝向调整和碰撞前视，保留全局规划器、速度限制与验收阈值。我还把 [AMCL](../config/localization_retry.yaml) 的运动更新阈值从 0.25 m、0.20 rad 降至 0.12 m、0.15 rad，让较小的位移和转角也能触发更新。`map → odom` 始终由同一 AMCL 发布。

`attempt3_goal2` 从东北段停车点起步，随后 `attempt3_goal3` 到达西北房间。控制器和定位参数同时变化，单凭这次重试无法区分两项调整各自的作用。

综合报告表 3 采用 `map_xy_error_m` 和 `map_yaw_error_deg`。11 月 CSV 中的 `gazebo_*` 列只用于独立对照。[12 月复验](../../experiments/2026-12/README.md)另行统计。
