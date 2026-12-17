# 港区巡检车综合报告与前期导航复验

[综合实验报告 PDF（32 页）](final-report.pdf) · [Word 版](final-report.docx) · [港区巡检数据](../../tidescout/) · [全部巡检录屏](../../tidescout/videos/)

[六页复验简报](report.pdf) · [导航六次执行记录](navigation.csv) · [视觉故障六轮数据](vision-2026-11-21.csv)

综合报告表 3 对应 [11 月 21 日循迹数据](vision-2026-11-21.csv)，表 4 对应 [11 月 23 日导航结果](../../navigation/results/results.csv)中 `passed=True` 的三行，表 5 列出 [12 月导航复验](navigation.csv)的全部六次执行。

## 2026 年 12 月 15 日 · 自主导航

在独立工作区按西南、东北、西北的顺序发送目标，超时后从当前停车位置继续。只有西南通道首次执行就达标。东北房间重试一次，西北房间重试两次，最终三个目标均达标。下表列出每个目标达标时的误差和该次执行的路程。[完整记录](navigation.csv)保留了三次超时，与 [11 月调试记录](../../navigation/results/results.csv) 分开统计。

| 目标 | 首次执行 | 重试次数 | 达标时位置误差 | 达标时偏航误差 | 达标轮 TF 路程 |
| --- | --- | ---: | ---: | ---: | ---: |
| 西南通道 | 达标 | 0 | 0.125 m | 8.06° | 4.979 m |
| 东北房间 | 超时 | 1 | 0.095 m | 8.78° | 10.872 m |
| 西北房间 | 超时 | 2 | 0.087 m | 8.93° | 0.439 m |

西北目标的前两次执行都触发了 [240 s 墙钟超时](../../navigation/config/goals.json)。异常分支还会尝试取消、切回手动并检查停车，记录总时长因此超过 240 s。第一次重试在取消过程中访问了已关闭的文件，未获得取消确认。三次 TF 路程分别为 11.603806、10.985384 和 0.438537 m，合计约 23.028 m。表中的 0.439 m 只对应最后一次终点调整。

导航数据由终端截图中的 result.json 字段转录，数值保留至多六位小数。空白表示截图未显示有效数值，不能按零处理。goal 为记录目录名，status 为动作状态，pass 为[验收脚本](../../navigation/tools/run_goal.py)的结果。wall_s 和 sim_s 分别为实际耗时与仿真耗时，continuous_wall_s 为连续满足停车条件的实际时长。成功时在动作完成后记录耗时，超时时在收尾后记录。

六页简报第 3、4 页展示建图、代价地图与规划路径，第 5、6 页展示执行结果和西北终点。复跑同一目标需要使用新的 `--attempt` 名称以保留旧记录。

## 2026 年 12 月 16 日 · 视觉循迹画面

六页简报第 1 页展示原版控制器运行时的 Gazebo 外圈和 RViz 相机画面，取自同一轮的不同时间。第 2 页采用 **2026 年 11 月 21 日** 已完成的故障试验数据。灰度遮挡和停帧各三轮，六轮均完成整圈。

| 故障 | 平均停车延迟 | 解除故障后平均恢复到 0.8 m/s 的时间 |
| --- | ---: | ---: |
| 灰度遮挡 | 0.279 s | 2.114 s |
| 停帧 | 0.796 s | 1.896 s |

视觉 CSV 取自原实验的 `extended_summary.json`。[复跑六轮整圈](../../vision/README.md)后，[分析入口](../../vision/tools/evaluate.py)会在新批次中生成同列名的 `analysis/vision.csv`。表中每个均值都由同一类故障的三轮数据算得。两组平均停车延迟相差 0.517 s。command_stop_delay_s、actual_stop_delay_s 以故障开始计时，分别记录首次零指令和实际停车。last_valid_to_zero_s 从最后一次有效接收计时，仅用于停帧。resume_speed80_delay_s 从故障解除计时。这些延迟按墙钟时间计算，整圈仿真时长单列在 `lap_sim_s` 中。

![上排为灰度遮挡，下排为停帧，每列对应一次整圈试验](../../vision/results/all_six_trajectories.png)

[整圈判据与数据说明](../../vision/results/故障后整圈结果说明.md) · [灰度遮挡响应](../../vision/results/degrade_speed_q_state.png) · [停帧响应](../../vision/results/drop3_speed_q_state.png)

## 原始截图和录屏索引

下表页码对应 32 页综合报告。文件名沿用采集编号，便于对照 [导航结果表](navigation.csv) 的记录目录名。截图中的终端输出有时包含上一轮结果，核对时以命令读取的目录为准。

| 综合报告 | 实验记录 | 对应材料 |
| --- | --- | --- |
| 第 5 页 | 原版循迹与车载视野 | [赛道俯视图](evidence/38.png) · [车载图像](evidence/36.png) · [RViz 录屏 GIF](evidence/35.gif) |
| 第 9 页 | 11 月地图边界核验 | [北墙修复前后对照](../../navigation/results/slam_north_wall_before_after.png) |
| 第 10 页 | 西南首次达标 | [smoke_goal1](evidence/14.png) |
| 第 10 页 | 东北两次执行 | [smoke_goal2](evidence/18.png) · [retry1_goal2](evidence/21.png) |
| 第 10 页 | 西北前两次超时 | [smoke_goal3 和 retry1_goal3](evidence/28.png) · [取消错误与后续重试](evidence/31.png) |
| 第 10 页 | 西北第二次重试达标 | [终点画面](evidence/30.png) · [retry2_goal3](evidence/32.png) |
| 第 12 页 | 导航速度通路 | [节点全图](../../navigation/results/rqt_graph.png) · [话题重映射](../../navigation/src/course_navigation/launch/nav2_velocity_route.launch.py) |
