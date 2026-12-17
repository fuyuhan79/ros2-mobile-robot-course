# 12 月 17 日巡检录屏

[65 秒演示](TideScout巡检演示.mp4)　[分段讲解词](分段讲解词.txt)　[录屏索引](录屏与批次索引.csv)　[下载离线展示页](巡检展示.html)

以下视频保留各自录制时长，按每秒 4 帧导出地图和可用的相机画面，去掉桌面、终端和音轨。01a 与 01b 是同一次任务的两段录屏。两个 14:45 文件的 SHA-256 相同，共用 05a。锁屏、登录或窗口遮挡时段以提示画面代替。08b 的虚拟机画面约从 04:46 至 16:56 不可见，完整结果见实验记录。09、10 的灰图注入在识别端，原始相机仍显示彩色。

| 视频 | 实验 | 批次 | 任务结果 |
|---|---|---|---|
| [01a-base](01a-base.mp4) | 基准 | mission-7q3dwxzr | 完成 |
| [01b-base](01b-base.mp4) | 基准 | mission-7q3dwxzr | 完成 |
| [02-speed](02-speed.mp4) | 自适应调速 | mission-edkmxyx5 | 完成 |
| [03-order](03-order.mp4) | 优化排序 | mission-uevr2r7s | 完成 |
| [04-first](04-first.mp4) | 调速＋排序 | mission-n2bou1bt | 完成 |
| [05a-follow](05a-follow.mp4) | 跟踪① | mission-a_6o6juw | 导航中止 |
| [05b-follow](05b-follow.mp4) | 跟踪② | mission-z9erfec5 | 完成 |
| [06-plain](06-plain.mp4) | 普通A*① | mission-tx5rmx8c | 导航中止 |
| [07-astar](07-astar.mp4) | 改进A*① | mission-d1g6wik6 | 完成 |
| [08a-vision-v1](08a-vision-v1.mp4) | 视觉V1 | mission-7zk398t1 | 视觉未通过 |
| [08b-vision-v2](08b-vision-v2.mp4) | 视觉V2 | mission-wi1vyl4e | 完成 |
| [09-burst](09-burst.mp4) | 短时灰屏 | burst-xe6h_cmf | 完成 |
| [10-gray](10-gray.mp4) | 持续灰屏 | gray-a04hzof2 | 预期停车 |
| [11-all](11-all.mp4) | 联合首轮 | mission-7qg9a2vj | 导航中止 |
| [12-all-margin](12-all-margin.mp4) | 联合改进 | mission-y9jexvl6 | 完成 |
