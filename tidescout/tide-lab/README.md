# TideScout 仿真与复现

Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress。进入仓库内的 tidescout/tide-lab 目录，执行 bash demo.sh check。第一阶段使用默认导航配置。各组命令、视觉 V2 和联合复测配置见[实验指南](实验指南.md)。

脚本直接启动本地文件，无需覆盖课程工作区或执行 colcon build。检查项包含 ROS 包和 SDF 语法。若提示缺包，按需安装 ros-humble-ros-gz、ros-humble-navigation2、ros-humble-nav2-bringup、ros-humble-robot-state-publisher、ros-humble-slam-toolbox、ros-humble-teleop-twist-keyboard、ros-humble-rviz2 和 python3-numpy。请使用未加载旧项目的终端。脚本统一设置 ROS_DOMAIN_ID=95、IGN_PARTITION=tidescout95、本机通信和软件渲染。

## 实验一 · 三站巡检

每行命令单独执行。长期运行的窗口保持打开，新终端先 cd 到工程的 tide-lab 目录。不要同时开第二套仿真或键盘控制。

|顺序|命令|检查项|
|---|---|---|
|1|bash demo.sh sim|启动服务器、图像和速度桥接、TF、仲裁器。无弹窗是正常的|
|2|bash demo.sh gui|可选，查看小车、箱体和罐区。若虚拟机卡顿，优先关此窗口|
|3|bash demo.sh loc|等待地图服务和 AMCL 激活|
|4|bash demo.sh init|仅在初始位姿执行一次。应显示 320×200、base_scan 和接近原点的定位结果|
|5|bash demo.sh nav|等待导航生命周期节点激活|
|6|bash demo.sh view|在 RViz 检查激光与墙面是否重合。可选另开 bash demo.sh camera，需 rqt_image_view|
|7|bash demo.sh mission|先检查三段规划和速度发布关系，再逐站执行。全部通过才输出 MISSION PASS|

A 箱区 (7, 0) 朝东看红牌，B 北侧装卸区 (11, 6.5) 朝北看绿牌，C 西侧罐区 (0, 5.8) 朝西看蓝牌。单位为米。导航时只有速度仲裁器向 /cmd_vel 发布。每站要求动作成功，位置误差不超过 0.20 m、航向误差不超过 15°，切回手动通道后速度指令和里程计的前进速度与转速绝对值连续 1 秒分别低于 0.01 m/s 和 0.02 rad/s。误差来自定位估计，未使用 Gazebo 真值。

到站后才订阅 /camera。取图像中央宽高各三分之一，目标通道大于 105 且比其余通道都高出 55 以上的像素占比至少 40%。需要连续 5 帧，时间戳递增、相邻间隔不超过 0.35 仿真秒，允许消息落后时钟 0.50 秒或领先 0.15 秒。18 秒墙钟内无法确认则终止序列。上述规则用于基准组。颜色相同的物体可能误触发，当前没有做目标身份识别或行驶期间的连续视觉避障。

## 实验二 · 灰屏对照

先结束本轮任务，再按 nav、loc、gui、sim 的次序用 Ctrl+C 停止相关进程，关闭其他可视化窗口。从原点重新执行第 1 至 6 步，第 7 步换成 bash demo.sh gray。仅在 A 站把收到的帧在识别程序内部替换为灰图，原始相机话题仍有颜色。预期 A 站导航通过、视觉失败，显示 HOLD，程序非零退出且没有 B 站目标。若收帧数为零，应先排查相机，不能当成灰屏对照成功。

每次运行新建 mission-* 或 gray-* 目录。preflight_port.json 记录预规划，port_goal1 至 port_goal3 内 result.json 记录导航和停车结果，trajectory.csv 保存定位轨迹，vision.json 保存色彩占比与连续计数，observed.ppm 保存抽样输入。先核对 A 站 result.json 的 pass，再比较 vision.json 中的 passed、frames 和是否产生下一站目录。建议每种条件独立跑三次，保留失败记录。若 NAV FAILED，请先查看该站 error、stop、cancel_confirmed 和 stop_error，停止旧进程再从起点重启。单站墙钟上限为 480 秒。

## 实验三 · 独立建图

全新启动，依次在不同终端执行 bash demo.sh sim、bash demo.sh slam、bash demo.sh view、bash demo.sh keys。此时不要启动 loc、init、nav、mission。RViz 中可取消 Global costmap 和 Global plan。键盘窗口用 i 前进、j/l 旋转、k 停车，沿外侧及箱区通道巡视后回到起点。停车后另开终端执行 bash demo.sh save，结果进入独立的 survey-* 目录。默认导航使用几何生成的 harbor.pgm，实测 SLAM 地图须另行核对原点、朝向和站点坐标后才能替换。

## 设计与复核

- build.py 从几何尺寸生成 harbor.sdf、scout.sdf、scout.urdf、harbor.pgm、harbor.yaml 和 goals.json。场景已内嵌车体，勿再生成第二辆车。URDF 用固定关节显示轮子，仿真使用两个旋转关节和两个球关节。轮半径 85 mm，轮距 380 mm。导航包络半径 340 mm，膨胀半径 620 mm。
- 本项目沿用原课程项目中的速度仲裁、导航启动、定位、建图参数与单目标验收逻辑。新车、场地、配套参考栅格、站点任务和视觉核验为本次扩展。run_goal.py 增加了日志关闭后的反馈保护。Nav2、AMCL 和 SLAM Toolbox 属于现成组件。
- python3 checks.py 需要 NumPy、SciPy 和 Python 3.10 以上，检查栅格连通性、传感器位姿、站牌方向、合成帧和模拟任务分支。输出中的 MISSION PASS 来自模拟调用。python3 preview.py 另需 Pillow 和中文字体。修改设计前先备份，python3 build.py 会重新生成上述六个文件。
