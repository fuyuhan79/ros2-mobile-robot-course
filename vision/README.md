# 视觉循迹故障试验

[综合报告](../experiments/2026-12/final-report.pdf)第 6–7 页用两组试验回答不同的问题。27 个短窗口用于比较三种控制模式的停车反应。六轮整圈用于检查加入可信度保护后，车能否在故障解除后恢复行驶并回到起点。

## 课程原版与两步改动

![灰度遮挡与停帧期间的平均行驶路程和停稳次数](results/fault-windows.png)

[18 次故障测试记录](results/fault-windows.csv)对应综合报告第 4 页。2026 年 11 月 16 日的 27 个短窗口中，另有 9 个正常行驶窗口。按故障类型和控制模式分组，每组 3 次。图中条长取故障期间车体累计路程（`fault_displacement_m`）的均值，停稳次数统计 `safe_stop_during_fault` 为 True 的轮次。

课程原版（original）在两种故障下都没有停车。加上超时保护（guarded）后，停帧时能停车，灰度遮挡时仍能收到新帧。加入蓝线可信度判断（guarded_confidence）后，遮挡期间的平均行驶路程从原版的 1.28 m 降至 0.11 m。

## 准备环境

使用 Ubuntu 22.04 桌面、ROS 2 Humble 和 Gazebo Fortress。在已配置 ROS 软件源的环境中，从仓库根目录进入 `vision`。用同一个终端完成以下步骤。

```bash
cd vision
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions ros-humble-ros-gz ros-humble-rviz2 ros-humble-tf2-ros \
  python3-numpy python3-scipy python3-opencv python3-pil python3-matplotlib
colcon build --base-paths src --packages-select trackroad --symlink-install
source install/local_setup.bash
ign gazebo --versions
ros2 pkg prefix trackroad
```

确认 Gazebo 为 Fortress（6.x），`trackroad` 来自当前工作区。脚本启动 Gazebo 图形界面和 RViz，需要可用的 `DISPLAY`。每轮单独启动世界，默认使用 ROS 域 60 和软件渲染。若该域已有节点，在运行命令末尾加 `--domain 61` 等空闲域编号。不要同时运行默认循迹启动文件，否则会多出一条绕过转发器的控制通路。

## 运行

[批次脚本](tools/run_trials.py)会新建输出目录。下面的第一条试验命令只打印计划，第二条实际运行六轮。两个批次按顺序执行，输出保存在仓库外。

```bash
base=$(mktemp -d "$HOME/vision-runs.XXXXXX")
echo "$base"
python3 tools/run_trials.py laps "$base/laps" --dry-run
python3 tools/run_trials.py laps "$base/laps"
```

六轮依次为三轮灰度遮挡和三轮停帧，每轮上限为 180 个仿真秒。要复跑短窗口对照，在同一终端另行执行：

```bash
python3 tools/run_trials.py matrix "$base/matrix"
```

每个窗口从首帧算起运行 26 个仿真秒。原版、超时保护版和可信度保护版各测试正常、灰度遮挡和停帧三种情况，每种组合重复三次。短窗口逐帧保存 PNG，比整圈试验占用更多磁盘。若程序中断，保留失败批次，检查对应轮次的 `exit_status.json` 和各进程的日志，换新目录再运行。

## 相机与控制器之间发生了什么

[短窗口转发器](tools/relay_record.py)和[整圈转发器](tools/relay_lap.py)订阅 `/camera`，将图像发到 `/camera_control`。[控制启动文件](tools/control.launch.py)把所选控制器的图像订阅重映射到这个话题。只有该控制器发布 `/cmd_vel`。[位姿记录脚本](tools/world_record.py)通过 Gazebo 采集车体位置，用于判断整圈终点和离线评价。

首帧之后满 8 个仿真秒时，转发器在下一次满足条件的图像回调中触发故障。灰度遮挡将图像中间一半宽度转成灰度，时间戳继续更新。停帧期间相机照常采集，转发器暂停发送。经过 3 个墙钟秒后，下一帧恢复正常转发。

## 如何核对结果

每个批次结束后自动运行 [evaluate.py](tools/evaluate.py)。[analyze.py](tools/analyze.py)从事件和世界位姿计算速度、停车延迟和路径。整圈批次还会调用 [supplement.py](tools/supplement.py)检查视频和任务结果，并用 [plot_states.py](tools/plot_states.py)绘图。

| 输出 | 核对内容 |
| --- | --- |
| `matrix/analysis/summary.json` | 27 个窗口的停车、恢复和出线记录。窗口采集完成不代表每个控制器都能停车。 |
| `laps/analysis/extended_summary.json` | 逐轮查看 `task_pass`、`single_cmd_publisher` 和 `resume_speed80_delay_s`。 |
| `laps/analysis/vision.csv` | 与[历史 CSV](../experiments/2026-12/vision-2026-11-21.csv)按 `run` 对照。`lap_pass` 只检查轨迹及采样条件，完整任务还要求故障内停稳、恢复到 0.8 m/s，并在故障解除后完成整圈。 |
| `laps/analysis/*_speed_q_state.png`、`all_six_trajectories.png` | 对照[原实验曲线和验收说明](results/故障后整圈结果说明.md)。 |

重新仿真时，调度和渲染负载会影响墙钟时间。比较停车和恢复延迟时，使用日志中的单调时钟，勿按视频播放时长计时。

## 从已有批次离线复算

若已运行上面的六轮试验，可用下面的命令在新目录复算，不启动 ROS。每轮保留 `config.json`、`exit_status.json`、`events.jsonl`、`world.jsonl`。整圈还需保留 `demo.avi`、`raw` 和 `input`。脚本不会覆盖已有的 `analysis` 目录。

```bash
copy=$(mktemp -d "$base/recheck.XXXXXX")
cp -a "$base/laps/"{degrade,drop3}_guarded_confidence_{1,2,3} "$copy/"
python3 tools/evaluate.py "$copy"
```

原实验的逐帧日志和视频未公开，单凭汇总 CSV 无法还原每一帧。运行时生成的日志可能包含本机路径，默认只在本地保存。
