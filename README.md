# ROS 2 移动机器人课程项目

我在 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress 中完成了循迹、建图导航和港区巡检实验。蓝线赛道实验测试遮挡和停帧后的停车与恢复。建图导航实验用激光采集地图，再加载地图定位。港区巡检车在三个站点停车并识别标志。双海龟绘制心形的脚本和实验报告放在 `turtlesim`。

| 目录 | 内容 |
| --- | --- |
| [tidescout](tidescout/) | 港区巡检车、四项算法对照、报告、数据和录屏 |
| [navigation](navigation) | ROS 2 功能包、自建地图、AMCL/Nav2 配置、目标及实测记录 |
| [vision](vision) | 循迹控制功能包、停帧与遮挡曲线、六次故障恢复整圈结果 |
| [turtlesim](turtlesim) | 双海龟协同绘制心形的脚本与实验报告 |

## 实验报告

| 报告 | PDF | Word |
| --- | --- | --- |
| 港区巡检车自主导航与视觉核验 | [34 页](experiments/2026-12/final-report.pdf) | [下载](experiments/2026-12/final-report.docx) |
| 双海龟协同绘制心形 | [11 页](turtlesim/heart-report.pdf) | [下载](turtlesim/heart-report.docx) |

## 港区巡检车自主导航与视觉核验

[65 秒演示](tidescout/videos/TideScout巡检演示.mp4) · [15 段实验录屏](tidescout/videos/) · [代码与实验数据](tidescout/)

第 11–32 页记录港区三站巡检。联合复测按 C → A → B 完成三站核验，最小激光净距为 20.74 cm，导航仿真时间为 299.495 s。第 33 页列出 17 次任务和录屏编号，第 34 页给出运行命令和源码索引。

第 2 页是摘要，第 3 页是目录，第 4–10 页保留了[前期实验](experiments/2026-12/)的循迹故障恢复、激光建图、定位和三目标停车验收。

[报告复算脚本与数据](tidescout/报告复算/)涵盖九条有向边、风险权重扫描、转角路径代价和时间与净距的权衡。

## 12 月复验

[六页复验简报](experiments/2026-12/report.pdf) · [截图说明与两组 CSV](experiments/2026-12/)

12 月 15 日独立复验三个导航目标，西南首次达标，东北和西北分别重试一次和两次后达标。12 月 16 日补录赛道和车载相机画面。故障恢复曲线沿用 11 月六轮实测。

## 11 月实测结果

| 项目 | 结果 |
| --- | --- |
| Nav2 西南通道 | 地图坐标系终点位置误差 0.113 m，航向误差 8.82° |
| Nav2 东北房间 | 地图坐标系终点位置误差 0.118 m，航向误差 8.64° |
| Nav2 西北房间 | 地图坐标系终点位置误差 0.069 m，航向误差 9.14° |
| 视觉循迹故障恢复 | 灰度遮挡和停帧各通过 3 次，每次恢复后均完成整圈 |

三个导航目标各自的达标轮次和失败尝试见[导航结果表](navigation/results/results.csv)，循迹的停车与恢复时间见[六轮实测记录](vision/results/故障后整圈结果说明.md)。

![SLAM 地图北墙修正前后对照](navigation/results/slam_north_wall_before_after.png)

## 激光建图与自主导航

`navigation/src/nav_car` 基于课程共享 `ros2_ws8` 的 Fortress 版车辆和场景，随源码保留许可证。`navigation/src/course_navigation` 包含本次实验使用的启动入口与速度仲裁。将 `navigation` 作为工作区根目录，在已安装 Humble、Nav2 和 SLAM Toolbox 的 Ubuntu 环境构建：

```bash
cd navigation
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --packages-select nav_car course_navigation
source install/local_setup.bash
ros2 run course_navigation workspace_check
```

建图时运行 `ros2 launch course_navigation mapping.launch.py`。另开终端，加载 Humble 和此工作区环境，使用已安装的 `teleop_twist_keyboard` 探索场景：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r __node:=slam_keyboard -r cmd_vel:=/cmd_vel_manual -p speed:=0.18 -p turn:=0.28
```

原地图北墙有缺口，我检查了已保存的扫描与栅格索引，用原扫描和位姿图重栅格化后恢复墙线。图中是修正前后的对照，完整地图见[最终建图截图](navigation/results/slam_final_rviz.png)。

定位前先关闭建图进程，在已加载工作区环境的终端运行 `ros2 launch course_navigation sim_preflight.launch.py`。另开终端，加载同一个工作区与仿真环境，从 `navigation` 目录启动定位：

```bash
ros2 launch nav2_bringup localization_launch.py \
  map:="$PWD/config/final_map_loader/map.yaml" \
  params_file:="$PWD/config/localization_retry.yaml" \
  use_sim_time:=true use_composition:=False autostart:=true
```

实验地图使用 [`final_map_loader/map.yaml`](navigation/config/final_map_loader/map.yaml) 加载，`free_thresh` 取 `0.196`，使 PGM 中的未知格保留原义。按实际出生点初始化 AMCL，确认地图与激光对齐后，再运行：

```bash
ros2 launch course_navigation nav2_velocity_route.launch.py \
  params_file:="$PWD/config/navigation_rotate_to_heading.yaml" autostart:=true
```

各启动文件的作用见 [course_navigation 说明](navigation/src/course_navigation/README.md)。参数和重试过程见[导航记录](navigation/results/parameter_notes.md)。从已有地图重新启动的步骤见[导航复跑说明](navigation/results/continuation.md)。

验证导航时，先退出键盘控制，确认 AMCL 已完成初始定位、速度仲裁处于 `manual`，再在加载环境的终端从 `navigation` 目录运行以下命令：

```bash
batch=$(mktemp -d)
cp config/goals.json "$batch/"
python3 tools/run_goal.py "$batch" 0 --attempt smoke
```

目标编号 `0` 检查 Nav2 接口，预检结果写入 `$batch/preflight_smoke.json`。预检通过后，将 `0` 改为 `1` 可测试西南通道目标，结果写入 `$batch/smoke_goal1/result.json`。此命令使用上方的导航配置进行单目标核验。原实验的控制器切换及东北段重试起点见[导航记录](navigation/results/parameter_notes.md)。

11 月 23 日的记录中，三个目标各有一次达标实测。西南段使用 DWB，东北段初次定位失稳后取消停车，调整控制器与 AMCL 参数后完成东北和西北段。目标、各次尝试及终点误差见[结果表](navigation/results/results.csv)，最后一段见 [RViz 截图](navigation/results/rviz.png)。

## 视觉循迹与故障恢复

[`trackroad`](vision/src/trackroad) 基于课程 `ros2_ws7` 源码，增加接收超时保护、蓝线证据评分、速度协调和恢复斜坡。仓库包含赛道模型和桥接配置。[默认启动文件](vision/src/trackroad/launch/trackroad.launch.py)启动原版循迹节点和相机桥接。复跑故障试验时，使用[批次脚本](vision/tools/run_trials.py)统一启动仿真、转发器和控制器。六轮整圈使用[可信度保护节点](vision/src/trackroad/trackroad/confidence_guard.py)，27 个短窗口分别测试三种控制模式。安装、运行和离线分析见[循迹实验复现说明](vision/README.md)。

11 月 21 日，我分别做了三次灰度遮挡和三次停帧试验。两组平均停车延迟分别为 0.279 s 和 0.796 s。12 月的录屏展示原版循迹过程，停车和恢复时间取自 11 月的日志。整圈判据与逐轮数据见[实测记录](vision/results/故障后整圈结果说明.md)。

## 双海龟协同绘制心形

[实验报告 PDF（11 页）](turtlesim/heart-report.pdf) · [可编辑 Word](turtlesim/heart-report.docx) · [绘图源码](turtlesim/draw_heart.py)

报告第 3–4 页介绍心形航点采样、坐标变换与速度控制，第 8 页对比初版超时和修订后闭合的绘图结果，第 9–11 页展示 ROS 2 接口验证与绘图节点的通信结构。

我把心形分成左右两半，每侧取 81 个航点。两只海龟分别根据自己的位姿计算速度。中间航点允许在距离 0.055 以内切换，末点收紧到 0.018，减少心尖处的缺口。

两个终端都先执行 `source /opt/ros/humble/setup.bash`。第一个终端运行 `ros2 run turtlesim turtlesim_node`。退出键盘控制后，在第二个终端从仓库根目录执行以下命令。报告第 6 页的 `~/draw_heart.py` 适用于已把脚本复制到主目录的情况。

```bash
python3 turtlesim/draw_heart.py
```

脚本会重置画布、移除默认海龟，再生成 `turtle_left` 和 `turtle_right`。两侧都进入末点容差范围后才输出 `Heart complete.`。绘图循环的时限是 60 s。
