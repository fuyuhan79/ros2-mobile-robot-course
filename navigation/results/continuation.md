# 从已保存的地图复跑导航

11 月 23 日收尾时，机器人停在西北房间，地图位姿约为 (−5.691 m, −0.005 m, 80.86°)。这是当时的终点。重启仿真后，按实际出生点初始化 AMCL。原实验使用 ROS 域 81，当前复跑只需确保各终端使用相同的 ROS 域和 Ignition 分区。

## 启动仿真和定位

先按[仓库首页](../../README.md)完成构建。以下各终端都从仓库的 `navigation` 目录开始，先加载环境。原批次的 `session_env.sh` 没有随仓库发布。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

确认建图进程已经结束。若同一仿真和定位仍在运行，先核对状态，避免重复启动。全新启动时，终端 1 运行仿真和速度仲裁器。

```bash
ros2 launch course_navigation sim_preflight.launch.py
```

终端 2 启动地图服务器和 AMCL。

```bash
ros2 launch nav2_bringup localization_launch.py \
  map:="$PWD/config/final_map_loader/map.yaml" \
  params_file:="$PWD/config/localization_retry.yaml" \
  use_sim_time:=true use_composition:=False autostart:=true
```

初始化定位并核对激光与地图是否对齐。终端 3 启动导航。这里使用东北段重试时的配置。复查 11 月首轮 DWB 参数时，参见[参数记录](parameter_notes.md)。

```bash
ros2 launch course_navigation nav2_velocity_route.launch.py \
  params_file:="$PWD/config/navigation_rotate_to_heading.yaml" autostart:=true
```

## 预检和单目标验收

退出键盘控制，确认没有其他控制器向底盘发指令。在终端 4 检查仲裁器的 `source` 为 `manual`，再创建独立结果目录。编号 0 检查节点状态、速度通路、代价地图和三段规划，不发送行驶目标。

```bash
ros2 param get /velocity_arbiter source
ros2 topic info /cmd_vel -v
batch=$(mktemp -d)
echo "$batch"
cp config/goals.json "$batch/"
python3 tools/run_goal.py "$batch" 0 --attempt smoke
```

预检通过后，在同一终端测试西南通道。

```bash
python3 tools/run_goal.py "$batch" 1 --attempt smoke
cat "$batch/smoke_goal1/result.json"
```

[目标配置](../config/goals.json)中的 1、2、3 分别对应西南通道、东北房间、西北房间，墙钟超时分别为 120、180、240 s。

[验收脚本](../tools/run_goal.py)要求动作成功，位置误差不超过 0.20 m，偏航误差不超过 15°。停车时同时检查 `/cmd_vel` 和 `/odom`。两路消息的前向速度绝对值都要低于 0.01 m/s，偏航角速度绝对值都要低于 0.02 rad/s，连续保持至少 1 s。确认 `pass` 为 `true` 后再进行下一段。

超时后检查取消结果、仲裁来源和停车记录。确认旧目标已结束、车辆停稳后，保留原目录，从实际停车位置重试。同一目标每次换用新的 `--attempt` 名称，例如 `retry1`、`retry2`。重复使用已有目录会触发 `FileExistsError`。每次的 `path_m` 只统计该次执行，例子见[12 月西北目标记录](../../experiments/2026-12/README.md)。
