# 下次恢复与复跑

先检查 ROS 域 81、Ignition 分区和当前进程。不要重复启动 Gazebo、AMCL 或 RViz。若环境已关闭，按 localization_20261123_213851 的说明恢复同一场景与本人的 final_map_loader/map.yaml，重新核对 Gazebo 真值、起始位姿和激光对齐。保留 source=manual，确认键盘和旧自定义控制器没有发布速度。真值采集仅作独立评价，起点对齐基于建图与此轮相同出生点。

在 nav_ws 中加载本批次 session_env.sh，然后可用下列入口。复跑使用新的证据目录，保留原批次，复制所需参数、QoS、脚本和 goals.json，并记录版本哈希。若采用打包副本，按实际工作区路径更新 session_env.sh，并将地图加载配置指向本人的 final 副本。

```bash
source evidence/nav2_20261123_215519/session_env.sh
ros2 launch course_navigation nav2_velocity_route.launch.py \
  params_file:="$(realpath evidence/nav2_20261123_215519/navigation.yaml)" autostart:=true
```

使用 `python3 <新批次>/run_goal.py <新批次> 0 --attempt <新标识>` 原地验证行动接口、TF、代价图和规划。开始新录包并确认订阅后，用同一脚本将 0 换成 1、2 或 3 执行单段。在成功状态、终点精度和停车证据齐全前不执行下一段。指定新的 attempt 后缀，防止覆盖原结果。退出脚本后用反馈和参数核验没有实车命令残留。若遇到超时，保留取消、失败和停车证据，检查局部代价地图、进度检查器和恢复日志。禁止仅凭成功状态掩盖末端误差。

DWB 版本 navigation.yaml 用于复现第一版与失败记录。修复版应使用 navigation_rotate_to_heading.yaml；若重启定位，使用 localization_retry.yaml 和相同 final_map_loader/map.yaml，若继续现有定位先核对 update_min_d=0.12、update_min_a=0.15。修复后的第二段实际从失败后停车点起步，日志分属 attempt2 与 attempt3。

本批收尾已核验无残余目标，仲裁为 manual。Nav2、rosbag 和独立真值采集已关停；原 Gazebo 和 AMCL、RViz 仍在线，车停在西北房间。若关机重启，位姿重新核对。最后 map 位姿约 (-5.691, -0.005, 80.86°) 仅作历史记录。
