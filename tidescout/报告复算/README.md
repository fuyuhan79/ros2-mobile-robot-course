# 港区巡检报告复算

从本目录执行以下命令，第一条只依赖 Python 3.10 以上标准库。第二条还需要 numpy、matplotlib、Pillow 和支持中文的字体，默认使用 Microsoft YaHei。脚本读取上一级的 TideScout实验数据、TideScout汇总 和 tide-lab。输出写入本目录。首次复算请保留目录结构。

```bash
python3 study.py
python3 charts.py
```

| 输出 | 数据与算法 |
|---|---|
| 速度变化量.csv | 逐段读取 limits.json，计算相邻 out_v 之差的绝对值之和，再按时间和路程归一化 |
| 有向边.csv、风险权重.csv | 从联合改进轮 order.json 核对九条边和六种排列，固定转角权重 0.18，改变风险权重 |
| 路径软代价.csv | 以 result.json 中预规划坐标的相邻距离和到达格代价复算。首尾位置保留实际坐标，未加入转角项 |
| 时间净距.csv | 从完成三站的十轮中按导航时间最小、净距最大判定非支配点。TV 只用于着色 |

打印结果还包括联合改进轮按限速原因分组的条数，以及净距至少 0.52 m、请求前进速度大于 0.01 m/s、请求角速度绝对值不超过 0.05 rad/s 的样本统计。该筛选用于分析已有日志，没有改变仿真参数。

图 1、3、10、12、14、17、21 分别由 loop、hyst、share、cross、insets、cam、pareto 七个 PNG 对应。图 14 的底图取自 harbor.pgm，规划路径上的色块使用记录的 costs。图 17 表示投影关系，测量结果见视觉原始记录。
