# course_navigation

[`workspace_check`](course_navigation/workspace_check.py) 检查软件包、场景资源和工作区环境，不启动仿真。输出中的 [`preparation_scope`](config/preparation_scope.json) 记录建包时的检查范围。`mapping_or_navigation_validated: false` 表示这一步没有验证建图和导航。实际导航结果见[11 月调试记录](../../results/results.csv)和[12 月复验记录](../../../experiments/2026-12/navigation.csv)。

| 启动文件 | 启动内容 |
| --- | --- |
| `sim_preflight.launch.py` | Fortress、车辆、传感器桥接、机器人状态发布和速度仲裁 |
| `mapping.launch.py` | 仿真、SLAM Toolbox 和建图 RViz |
| `nav2_velocity_route.launch.py` | Nav2 导航节点和速度平滑，接入已经运行的仲裁器 |

`nav_car` 来自课程共享 `ros2_ws8`，在本次导航工作区中校准了车轮和传感器配置。建图和定位使用同一场景。建图结束后关闭 SLAM，再启动地图服务器和 AMCL。使用 `navigation/config/final_map_loader/map.yaml` 加载自己建立的地图。

键盘输入 `/cmd_vel_manual`，Nav2 输入 `/navigation/cmd_vel`。运行 `ros2 topic info /cmd_vel -v` 检查底盘输入的发布者，本次导航验收由脚本切换 `source`，运行前保持 `manual`。附带的 `path_planner` 是课程原有控制入口，复现本次实验时使用上表的 Nav2 启动文件。

## 从导航指令到车轮

[导航启动文件](launch/nav2_velocity_route.launch.py)把控制器和恢复行为的输出都接到 `/navigation/cmd_vel_nav`。速度平滑器把结果发到 `/navigation/cmd_vel`，[仲裁器](course_navigation/velocity_arbiter.py)支持手动、导航和视觉三路输入。本次导航只切换手动和导航两路，底盘接收 `/cmd_vel`。因此，只看控制器的输出，无法判断底盘是否收到了同样的指令。

[验收脚本](../../tools/run_goal.py)在收尾时切回 `manual`，再检查速度指令和里程计。运行结束后查到 `manual`，只能说明查询时的状态。速度通路见[综合报告](../../../experiments/2026-12/final-report.pdf)第 14 页图 9，实际命令见[复跑说明](../../results/continuation.md)。
