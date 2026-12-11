# 导航参数依据

使用 Humble 本机 Nav2 配置及已验证 sim_preflight.launch.py。原版导航入口副本为 previous_navigation_launch.py。导航节点仍在 /navigation；TF 保持全局 /tf 和 /tf_static，Map Server 与 AMCL 保持全局。Scan、Odom、Map 都用绝对名。控制器、行为服务的速度输出均显式接入平滑器输入。使用上游行为树与 DWB，不使用教师 A* 或视觉控制。车辆平面碰撞包络约 0.33×0.31 m，外接半径约 0.226 m，代价地图使用 0.24 m 圆形半径，另有默认 footprint padding。全局/局部膨胀半径 0.55 m。全局导航禁止未知格。控制器终点容差设为 0.12 m、0.16 rad，验收阈值仍为 0.20 m、15°。速度上限 0.26 m/s、0.55 rad/s。

启动早期全局代价地图等待 TF 后恢复并进入 active。首次预检客户端在 TF 缓存刚构建时检查过早，失败见 preflight_attempt1.log。随后预检成功。第一次序列在目标发送前断言失败，车辆保持停车。第二版客户器加入有时限的新鲜 TF 等待、具名断言和异常堆栈，保留第一次代码及结果。参数及验收判据相同。frozen.sha256 中第一次 run_goal.py 对应保留的 run_goal_attempt1.py，第二版使用 attempt2_code.sha256。两个启动故障均未发送运动目标。

第二目标在 DWB 下发生四次 Failed to make progress，恢复期间先长期原地转向，之后重新前进。触发停止的是运动中 AMCL 横向标准差持续超出 0.35 m；已关闭 bag 中的样本由 0.345 m 升至 0.367 m，取消已确认，实车停稳。没有发送第三目标。静止采入新激光后标准差降至约 0.05 m，无 /initialpose 注入及 Gazebo 反馈。

从第二段实际停点开启另一次尝试：只重启导航层，使用已安装 Humble Regulated Pure Pursuit 的 rotate-to-heading 与碰撞前视，保留全局规划器、速度链、限制和全部验收阈值。同时将 AMCL 静态更新最小位移从 0.25 m 改为 0.12 m、最小转角从 0.20 rad 改为 0.15 rad，缩短两次扫描约束间隔。运行值和新冻结摘要另存，map→odom 始终由同一 AMCL 发布。
