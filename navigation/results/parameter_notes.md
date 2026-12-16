# 2026 年 11 月 23 日导航参数与重试记录

我用 `sim_preflight.launch.py` 启动仿真，再启动地图服务器、AMCL 和 Nav2。导航节点位于 `/navigation` 命名空间，地图服务器和 AMCL 仍在全局命名空间。各节点通过 `/tf`、`/tf_static`、`/scan`、`/odom` 和 `/map` 交换数据。控制器和恢复行为的速度指令都先经过平滑器。首轮采用 Nav2 默认行为树和 DWB，未启用课程自带的 A* 控制入口或视觉控制器。

车体在水平面上的碰撞轮廓约为 0.33 m × 0.31 m，外接圆半径约为 0.226 m。我在代价地图中把机器人半径设为 0.24 m，保留默认的轮廓外扩量。全局和局部代价地图的膨胀半径均为 0.55 m，全局规划器禁止穿越未知区域。线速度和角速度上限分别为 0.26 m/s 和 0.55 rad/s。

控制器用 0.12 m 和 0.16 rad 判断是否到达目标。[验收脚本](../tools/run_goal.py)在停车后重新读取位姿，按 0.20 m 和 15° 核对终点误差。两组阈值分别用于行驶控制和实验验收。

## 首次预检与目标执行

启动时全局代价地图等待 TF，随后进入 active。首次预检过早读取 TF，缓存还没准备好。结果表中的 `attempt1_goal1` 在发送目标前触发断言，路程为零。修改客户端后，我先等待最新的 TF 数据，再检查各项条件，保留原来的验收阈值。

[11 月结果表](results.csv)中的 `attempt2_goal1` 使用 [DWB](../config/navigation.yaml) 到达西南通道。下面的定位异常对应 `attempt2_goal2`。

前往东北房间时，DWB 四次报告 `Failed to make progress`。车辆原地转向后恢复前进，但录包显示 AMCL 的位置标准差从 0.345 m 升至 0.367 m，超过了 0.35 m 的定位检查阈值。脚本在定位检查持续失败超过 1.5 s 后中止本段。目标取消得到确认，车辆停稳，我没有继续发送西北目标。

停车后，AMCL 继续接收激光数据，标准差降至约 0.05 m。这期间我没有通过 `/initialpose` 重设位姿，也没有用 Gazebo 真值修正定位。

## 东北段重试

我只重启了导航层，切换到 [Regulated Pure Pursuit](../config/navigation_rotate_to_heading.yaml)，启用朝向调整和碰撞前视，保留全局规划器、速度限制与验收阈值。我还把 [AMCL](../config/localization_retry.yaml) 的运动更新阈值从 0.25 m、0.20 rad 降至 0.12 m、0.15 rad，让较小的位移和转角也能触发更新。`map → odom` 始终由同一 AMCL 发布。

`attempt3_goal2` 从东北段停车点起步，随后 `attempt3_goal3` 到达西北房间。控制器和定位参数同时变化，单凭这次重试无法区分两项调整各自的作用。

综合报告表 3 采用 `map_xy_error_m` 和 `map_yaw_error_deg`。11 月 CSV 中的 `gazebo_*` 列只用于独立对照。[12 月复验](../../experiments/2026-12/README.md)另行统计。
