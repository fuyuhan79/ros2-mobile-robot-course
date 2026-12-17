# TideScout 港区巡检车

巡检车从原点出发，依次寻找箱区的红牌、装卸区的绿牌和罐区的蓝牌。各站车头朝向不同，选路线时还要考虑到站转向。到站停稳后，相机连续五帧确认目标，程序才下发下一站。

[港区巡检综合报告 PDF](../experiments/2026-12/final-report.pdf)　[可编辑 Word](../experiments/2026-12/final-report.docx)　[65 秒演示](videos/TideScout巡检演示.mp4)　[15 段实验录屏](videos/)　[分段讲解](videos/分段讲解词.txt)

[四项算法与实测数据复算](报告复算/) · 综合报告第 15–17 页给出限速统计与参数，第 18–19 页比较三站顺序，第 20–23 页分析转角，第 29–32 页对比时间、净距与速度变化。

## 先看两次联合实验

[首轮](videos/11-all.mp4)和[复测](videos/12-all-margin.mp4)都选择了 C → A → B。首轮从 C 前往 A 时，控制器连续发出 21 条碰撞预警，车辆行驶 4.06 m 后中止。复测把增强搜索的栅格代价上限从小于 253 收紧到小于 140，改走左侧通道。该段规划长度从 10.16 m 增至 12.96 m，峰值代价由 164 降至 134。复测三站均通过，控制器日志中没有碰撞预警。

![普通和改进 A 星、联合首轮和复测的实走轨迹](TideScout汇总/图4_路径规划.png)

## 四项对照

| 观察内容 | 实验结果 | 数据 |
|---|---|---|
| 自适应调速 | 单独启用后，最小激光净距从 15.36 cm 增至 18.59 cm，导航时间从 154.13 s 增至 248.30 s。 | [调速统计](TideScout汇总/03调速统计.csv) |
| 访问顺序 | 单独排序仍选 ABC。联合复测中 CAB 的预测代价为 31.996，低于 ABC 的 32.270。 | [候选顺序](TideScout汇总/04候选排序.csv) |
| 路径规划 | 普通 A* 三次在 B 站前中止，改进 A* 两次均完成全程。第二次前往 C 时仍有 48 条预警。 | [逐段记录](TideScout汇总/02分段明细.csv) |
| 视觉确认 | 识别端注入 10 帧灰图后恢复巡检。持续灰屏时 62 帧未识别，车辆停在 A 站。 | [视觉结果](TideScout汇总/06视觉确认.csv) |

## 数据与复现

- [17 次任务](TideScout汇总/01任务汇总.csv)共执行 42 段导航，另有一次 [A 站纠偏](TideScout实验数据/VISION_CORRECTION/)。[原始批次](TideScout实验数据/)按模式归档，保留中止、停车和复测记录。[导航日志表](TideScout汇总/05导航日志.csv)涵盖有独立日志的五次任务。
- [启动环境](tide-lab/README.md)和[各组命令](tide-lab/实验指南.md)适用于 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress。demo_phase2.sh 与 navigation_phase2.yaml 按实验记录重建，将进展检查时间设为 60 s。原始 16 s 配置保留。联合复测使用独立目录，实际运行的搜索代码见 [search_used.py](TideScout实验数据/ALL/mission-y9jexvl6/search_used.py)。
- [下载离线分析页](TideScout汇总/巡检实验分析.html)查看分组图和明细。在 Windows 安装 Python 3、Matplotlib、NumPy 和 Pillow 后，从 tidescout 目录运行 `py -3 -B TideScout汇总/分析.py` 可重算本次归档的表格与图。脚本按固定批次核对历次累计快照，重跑新任务可在对应运行目录执行 `python3 compare.py`。
- [文件校验表](TideScout汇总/07原始文件索引.csv)使用公开副本的 SHA-256。日志中的本地用户目录统一写作 `$HOME`，主机名以 guest 代替。原始录屏与发布文件的对应关系见[索引](videos/录屏与批次索引.csv)。
