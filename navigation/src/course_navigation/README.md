# course_navigation

`workspace_check` 检查包入口、场景资源和工作区环境。运行阶段由下面三个启动文件承担。

| 启动文件 | 启动内容 |
| --- | --- |
| `sim_preflight.launch.py` | Fortress、车辆、传感器桥接、机器人状态发布和速度仲裁 |
| `mapping.launch.py` | 仿真、SLAM Toolbox 和建图 RViz |
| `nav2_velocity_route.launch.py` | Nav2 导航节点和速度平滑，接入已经运行的仲裁器 |

`nav_car` 来自课程共享 `ros2_ws8`，在本次导航工作区中校准了车轮和传感器配置。建图和定位使用同一场景。建图结束后关闭 SLAM，再启动地图服务器和 AMCL。使用 `navigation/config/final_map_loader/map.yaml` 加载自己建立的地图。

键盘输入 `/cmd_vel_manual`，Nav2 输入 `/navigation/cmd_vel`。运行 `ros2 topic info /cmd_vel -v` 检查底盘输入的发布者，再通过 `source` 参数选择仲裁输入。附带的 `path_planner` 是课程原有控制入口，复现本次实验时使用上表的 Nav2 启动文件。
