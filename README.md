# 室内墙面开槽机器人（仿真研究）

[English](README.en.md) | 简体中文 · [两页英文简介（PDF）](docs/report/summary_en.pdf) · [技术报告](docs/report/README.md)

[![CI](https://github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning/actions/workflows/ci.yml/badge.svg)](https://github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning/actions/workflows/ci.yml)

在 ROS 2 与 Gazebo 中仿真一台给室内墙面切线管槽的移动机器人。麦克纳姆底盘可以横着走；机械臂有三个直线轴，末端的锯片能在横切与竖切之间转动。机械臂每站只够到沿墙 12 cm 宽的一段，所以要在一排停靠站上逐段切完。

难点有三个：面对平直的墙，激光只能测出离墙多远，看不出沿墙走到了哪里；切削力会把较轻的底盘推开；每条槽都必须满足开槽规范。

**全部结果来自 Gazebo 仿真与离线计算，没有实物。锯片不切入墙体：刀尖在墙前 10 mm 处沿槽线走一遍（下文称“空切”）；带力试验中的切削力由模型算出后加在底盘上。**

<p align="center"><img src="docs/experiments/demo/slot_demo.gif" width="800" alt="多站开槽演示"></p>
<p align="center"><sub>一次完整的空切：导航到墙前 → 精对位 → 11 个停靠站逐站横移、定点保持、切割；播放速度为实际的 4–20 倍。下方为墙面立面图：规划槽线（白）与刀尖真实轨迹（橙）。画面中的标记贴在机械臂够得到的高度，上方的槽从两个标记上经过，真实施工会把它们切掉；标记抬高到机械臂够不到的 0.95 m 后，示例墙的两次复验中刀尖误差最大 0.8 mm。录制时还没有默认使用扰动观测器与标记位置的在线估计。<a href="docs/experiments/demo/slot_demo.mp4">MP4</a> · <a href="docs/experiments/demo/README.md">录制方法</a></sub></p>

## 主要工作

所用的基本方法（卡尔曼滤波、扰动观测器、A\* 搜索、动态规划）都是已有的，[技术报告 1.3 节](docs/report/README.md#13-相关工作)逐项列出了前例。本项目做的是针对开槽的组合、实现与检验。

1. **沿着平直的墙知道自己在哪。** 扩展卡尔曼滤波融合 AprilTag（贴在墙上的方形标记）、二维激光与轮式里程计，作业中同时估计标记的真实位置和里程计横移的比例误差，所以除作为坐标原点的参考标记外，其余标记不必贴得很准：三个标记、间距 0.6 m，比记录位置偏 5 mm 时，把记录当真，刀尖误差为 5.3–5.6 mm（2 次），在线估计则为 0.6–1.1 mm（4 次）。（[报告](docs/experiments/tag_map_estimation/README.md)）
2. **槽线走向与停靠站一起规划，并说明结果有多好。** 开槽规范（GB 50203、GB 50303 的条文加行业做法）是硬约束；执行时间由在 Gazebo 中标定的时间模型预测，每面墙都给出它的下界；找不到方案时尝试证明确实无解。400 面随机墙的离线试验中，320 面有合规方案，25 面证明在机械臂够得到的高度内无解，55 面没有结论（每个新插座从哪个已有线盒引线是随机指定的；改为就近引线时 365 面有方案）。无解的证明以 1 cm 规划栅格为前提；允许任意位置时，25 面中的 24 面仍然成立。（[报告](docs/experiments/task_planning/README.md)）
3. **在切削力下停住，并找出是什么限制了进给。** 模型给出的切削力（烧结砖，5.5 mm/s 时沿墙约 16 N）会让只用比例保持的仿真底盘转过约 6°，刀尖因此沿槽线偏出约 8 cm；扰动观测器加前馈把切割中的峰值偏移降到 4.3–5.5 mm。切削力又随底盘的运动变化，与保持控制构成新的回路；按线性模型计算，相位裕度由刀具在墙外时的 52° 降到切割中的 29°。按静力学估算（假设轮地摩擦系数 0.3、安全系数 1.5，主轴用到功率的 67 %），烧结砖横槽的进给受轮地摩擦限制，而不是主轴功率；摩擦系数高于约 0.47 时反过来。这是[下一步的方向](docs/ROADMAP.md#主要方向受轮地摩擦限制的规划与保持)。（[报告](docs/experiments/cutting_force/README.md)）
4. **先写下预测再运行；对不上时，先查仿真和自己的程序。** 带切削力的整墙运行与六份新的墙面任务都先存档预测。新任务上各站耗时比预测长 2.3–4.8 %，没有达到 ±2 % 的判据，主要因为时间模型标定之后程序又改过；重新标定后，没有参与标定的 6 次运行（同样的六份任务，换一组模拟打滑的随机数种子）相差 −1.1 % 至 +2.0 %，其中 5 次在 ±2 % 以内。每次运行中沿墙位置估计误差的最大值都落在预测区间内，但区间很宽（上下限相差 4–10 倍），只说明误差模型没有被否定。对不上的地方还查出几处错误并改正：底盘转向的角速度只有指令的 18–37 %（早期测量，原始数据未保留）；电脑繁忙时，传感器数据晚 1 s 以上才被处理；切削力插件有两处规则不合物理，使底盘下刀时抖动、看上去失去保持，改正后带力的整墙运行已重做。（[新墙面任务](docs/experiments/other_walls/README.md)、[执行层排查](docs/experiments/execution_issues/README.md)、[仿真保真度](docs/EVOLUTION.md#4-仿真保真度底盘漂移与旋转失真)）

<p align="center"><img src="docs/report/fig_front.png" width="900" alt="沿墙精度、切削力下的刀尖偏移、新墙面任务上误差随标记距离的变化"></p>
<p align="center"><sub>(a) 每次整墙运行中 11 个停靠站的最大刀尖沿墙误差（空切，短线为中位数；最右一列的空心点为标记比记录位置偏 5 mm 的运行）；(b) 模型切削力下横槽的刀尖峰值偏移（烧结砖，5.5 mm/s），每点为一刀，短线与数字为各刀的中位数，正文与下表取最大的一刀；(c) 六份新墙面任务中每个停靠站的刀尖沿墙误差与它到最近标记的距离，点线为 3 mm 容差。</sub></p>

## 主要结果

| 问题 | 对照 | 结果 | 样本与来源 |
|---|---|---|---|
| 停在标记前的位置误差（平均 ± 标准差） | 4.2 ± 0.9 mm（第一版，误差小于 1 cm 就宣布到位，1 s 后为 3.0 mm；里程计无误差） | 同样条件 0.53 ± 0.21 mm；里程计带误差时 1.14 ± 0.75 mm（单独试验）、1.66 ± 0.75 mm（整墙任务开工时，最大 3.7 mm） | 8 + 8 次（起点相同）、24 次、120 次（模拟车轮打滑的随机数种子只有 3 个）；Gazebo |
| 刀尖沿墙误差，11 站中的最大值 | 24.6 mm，切到槽线的 71 %（一个标记，站间只靠里程计；主要来自假设的 3 % 恒定横移偏差，只加上横移比例的在线估计就降到 1.6–1.7 mm，2 次） | 0.8 mm，槽线全部切到（三个标记，间距 0.6 m，在线估计标记位置与横移比例） | 示例墙，各 4 次运行（2 个打滑种子各 2 次）的中位数；Gazebo 空切 |
| 六份新墙面任务上的刀尖沿墙误差，全部停靠站中的最大值 | 8.6 mm，切到槽线的 22–100 %（三个标记；到站时看得到标记的站不超过 1.4 mm） | 2.2 mm，槽线全部切到（六个标记，间距 0.6 m，贴在机械臂够不到的 0.95 m 高处，各站耗时比贴在 0.70 m 时长 2.5–5.4 %；同样的任务与种子用三个标记时为 6.5 mm） | 12 次与 6 次运行；Gazebo 空切 |
| 模型切削力下横槽的刀尖峰值偏移（烧结砖，5.5 mm/s）：切割中；切完后 3 s 内 | 比例保持 79 mm；69 mm（切到槽线的 53 %）。PID 8.6–12.7 mm；19.0–23.3 mm，槽线全部切到 | 扰动观测器加前馈 4.3–5.5 mm；6.1–8.8 mm（力加在刀具上时，切完后为 13.6–13.8 mm），槽线全部切到。不加前馈 6.2–6.4 mm；9.8–19.2 mm | 比例保持 1 次，其余各 2 次；Gazebo |
| 规划器给出违规路线的墙 | 27 / 140（第一版，只避障）；计入行业做法“横槽不超过 50 cm”时为 106 | 0 / 140（133 面给出合规路线，7 面报告没有） | 随机墙，槽从离地 1.5 m 以上开始，超出机械臂的高度，只检验规则；离线 |
| 在该时间模型与 1 cm 规划栅格下已证明最快的方案 | — | 有方案的 201 面非承重墙中的 137 面 | 400 面随机墙；离线 |
| 槽线与停靠站一起规划节省的预测时间 | 先按规则选槽线，再用最少的停靠站依次切完（按 Nguyen 等 2023 的方法在本仓库实现） | 空切 1.8 %（每面墙 3.4 s）；5.5 mm/s 进给时 3.5 %（35 s） | 154 面非承重随机墙；离线 |
| 六份新墙面任务上各站耗时：实测与预测之差 | 运行前定下的判据：±2 % | +2.3 % 至 +4.8 %，没有达到；重新标定后，没有参与标定的 6 次（同样的任务，换一组打滑种子）为 −1.1 % 至 +2.0 %，5 次在 ±2 % 以内 | 每份 2 次；Gazebo |

除节省时间一行外，对照都是本项目的早期版本或更简单的设置。节省的时间是模型预测，按最少停靠站得到的方案没有执行过；实测过的只有示例墙上相对规则路线的节省：空切 3.2 %（预测 2.4 %），带切削力 4.3 %（切削力规则改正之前的运行），更早的逐点执行 7.3 %（预测 6.6 %）。时间模型的误差主要按站数累计，而两种方法在这 154 面墙上的站数都相同（5.5 mm/s 时 151 面相同），所以几乎不影响节省：换成重新标定的模型，空切的 1.8 % 变为 1.7 %。“新的墙面任务”是随机生成的槽线布局，都在同一面仿真平墙上执行，门、柱与梁只在规划中存在。“切到槽线”指规划槽线中刀尖在 3 mm 以内经过的比例（3 mm 是自定的阈值：槽宽 35 mm，管外径 20 mm，每侧余 7.5 mm）。各站耗时含横移、停稳与切割，不含导航与首次对位；示例墙（两条槽，共 2.76 m）空切需 160 s（用现在的程序 2 次都是 163 s；标记贴到 0.95 m 高处的 2 次为 168 s），按 5.5 mm/s 进给约需 980 s，没有与人工比较。

连续轨迹、导航控制器、定位融合、视觉伺服方法对比与房间级规划的结果见[技术报告](docs/report/README.md)与[图集](docs/FIGURES.md)。

## 局限

- **没有实物**：没有切过墙，也没有测过切削力。
- **底盘模型是简化的**：仿真底盘由力直接推动，没有轮地静摩擦。真机上应当先锁住轮子再切：离线模型中，锁住的轮子够硬（每轮不低于约 3×10⁴ N/m，假设值）时比所试的几种反馈保持都好，1×10⁴ N/m 时逐刀峰值与观测器加前馈相当（[对比](docs/experiments/cutting_force/README.md#142-锁住轮子)）。反馈保持适用于没有抱闸或边走边切的情形。
- **轮子打滑时轮式里程计看不到**：在另一个离线模型中，轮子同样不转，但轮地之间没有静摩擦、受力就蠕滑，切一段 60 mm，刀尖平均漂移 75 mm（5 mm/s）与 102 mm（2 mm/s）；真机锁轮之后会不会这样蠕滑，要先测量。Gazebo 中换成由这种轮地接触力驱动的底盘后，带切削力的整墙任务试过一次：第一刀下刀时激光发现打滑，切割中止，重试仍然中止，11 站一站也没有完成。
- **切削力与里程计误差是假设值**：砖有多难切、力朝哪个方向都没有实测，真实的力差一倍并不意外，而按线性模型，砖比假设硬 50 % 时切割中的保持回路就已接近稳定边界（[12.5 节](docs/experiments/cutting_force/README.md#125-限幅时的稳定性)）；前馈取自同一个力模型的 70 %。峰值偏移只计底盘的运动，不含机械臂的误差：把力加在刀具上的 3 次运行中，下刀结束时刀尖最多比规定深度深 4.6 mm。
- **只能切低处的槽**：机械臂只够到离地 0.27–0.80 m，插座够得到，开关和靠近顶棚的接线盒够不到。
- **规划还没有考虑的事**：刀片按一个点处理，墙面切口在每个拐角多出约 6 cm，48 cm 的横段在墙面上约长 61 cm，超过 50 cm 的限长；有方案的 320 面随机墙中，104 面至少有一站离墙端不足 0.45 m，墙端是阴角时底盘站不进去；弯数不限，只有一条槽的非承重墙平均 3.1 个弯，最多 7 个，弯多时穿线要加拉线盒。
- **规范条件部分是假设**：非承重墙上的横槽按已经设计同意处理（规范对两类墙都要求设计同意），线盒、门窗与梁的留距部分是参照其他条文或假设的。
- **感知条件理想**：相机没有畸变、运动模糊和曝光变化，标记平整，墙是理想平面。标记角点噪声加到 5 px、激光测距噪声加到 5 cm 时，精对位误差为 3.2 ± 2.0 mm，与第一版接近；相机安装偏 1° 带来约 10 mm 偏差，须用已知位置的示教消除（均在无误差的里程计下测得）。里程计带误差时，滤波器低估朝向误差：实际均方根约为它给出的标准差的 3 倍。
- **只切不剔**：力模型假设两片锯片切出槽的两条边（槽深、槽宽各 35 mm），中间的砖怎样剔除，以及粉尘、振动和墙内旧管线，都没有涉及。
- **墙面几何由任务文件给出**：线盒、门窗和墙本身都不是测出来的；没有标记时，沿墙位置会漂移。
- **样本小，没有测过成功率**：多数条件只有 2–10 次 Gazebo 运行，少数只有 1 次；整墙运行大多在同一面示例墙上、只用两三个随机种子。精度与耗时只统计正常完成的运行，作废的运行列在各实验报告中。

## 自己实现的与直接采用的

| 在本仓库实现 | 采用的现成组件 |
|---|---|
| C++ 开槽规划器、槽线与停靠站联合规划、下界、无解证明 | — |
| 墙面 EKF（含标记地图与横移比例）、对位控制律、扰动观测器保持、切割力模型 | OpenCV（AprilTag 检测、PnP）；导航用里程计由 `robot_localization` 融合 |
| 麦克纳姆控制器、带编码器误差模型的仿真底盘硬件接口 | ros2_control、`joint_trajectory_controller`、`gazebo_ros2_control` |
| 行为树节点与技能 action 服务器 | BehaviorTree.CPP v3、Nav2（AMCL、Smac 2D、MPPI）、SLAM Toolbox |
| 底盘驱动力与切割力的 Gazebo 插件、实验脚本 | Gazebo Classic 11、ROS 2 Humble、NumPy、Matplotlib |

## 系统结构

<p align="center"><img src="docs/report/fig_pipeline.png" width="900" alt="从墙面任务到开槽的流程"></p>

离线规划器读入墙面任务（线盒、门窗、是否承重），输出槽线、停靠站与每站的机械臂点。行为树依次调用 Nav2 与各个技能 action：Nav2 把底盘送到墙前；精对位把底盘停到定位标记正前方，EKF 估计的标记位置作为墙面坐标原点；之后逐站横移、定点保持、按传感器测得的残差修正机械臂点并切割。仿真中的墙是刚体，刀尖停在墙前 10 mm 处（空切）。节点与话题见[技术报告第 2 章](docs/report/README.md#2-系统概述)。

| 包 | 内容 |
|---|---|
| [`scr_bringup`](src/scr_bringup/README.md) | 一键启动仿真 + Nav2 + 任务层，支持无界面和加速模式 |
| [`scr_description`](src/scr_description/README.md) | URDF、Gazebo 世界、控制器配置、平面运动插件与切割力插件 |
| [`scr_navigation`](src/scr_navigation/README.md) | SLAM Toolbox 与 Nav2 配置、地图 |
| [`scr_arm_controller`](src/scr_arm_controller/README.md) | 墙面 EKF、精对位、定点保持、机械臂轨迹、技能 action 服务器 |
| [`scr_task`](src/scr_task/README.md) | BehaviorTree.CPP 任务执行器：多站开槽与单站任务的行为树 |
| [`scr_interfaces`](src/scr_interfaces/README.md) | 任务与技能的 action / 消息定义 |
| [`scr_base_control`](src/scr_base_control/README.md) | ros2_control 麦克纳姆底盘控制器、编码器误差模型、仿真硬件接口 |
| [`scr_planner`](src/scr_planner/README.md) | C++ 开槽规划器、施工规范、槽线与停靠站联合规划、房间级规划、执行记录 |
| [`scr_viz`](src/scr_viz/README.md) | RViz 开槽可视化、Gazebo 墙面实体、演示录制 |
| [`path_planning`](src/path_planning/README.md) | 第一版规划器（Python 原型） |

<table>
<tr>
<td width="50%"><img src="docs/images/gazebo_world.png" alt="Gazebo 仿真场景"></td>
<td width="50%"><img src="docs/experiments/demo/rviz_plan_viz.png" alt="RViz 中的开槽规划"></td>
</tr>
<tr>
<td align="center">Gazebo 仿真场景</td>
<td align="center">RViz 中的开槽规划：槽线、停靠站与机械臂可达窗口</td>
</tr>
</table>

## 快速开始

环境：Ubuntu 22.04、ROS 2 Humble、Gazebo 11。

```bash
git clone https://github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning.git ~/colcon_ws
cd ~/colcon_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

启动仿真与导航（约 20–30 s 后 Nav2 就绪）：

```bash
ros2 launch scr_bringup sim_nav.launch.py                         # 带 Gazebo 窗口与 RViz
ros2 launch scr_bringup sim_nav.launch.py gui:=false rviz:=false  # 纯后台
```

没有显示器的机器上相机无法渲染，需在命令前加 `xvfb-run -a`（[说明](docs/USER_GUIDE.md#21-一键启动推荐)）。

多站开槽（离线规划 → 逐站执行，空切）与可视化：

```bash
python3 src/scr_planner/scripts/plan_wall_slots.py src/scr_planner/config/wall_task_room3_south.yaml /tmp/plan.yaml --routes=joint
ros2 run scr_arm_controller navigation_cutting_task /tmp/plan.yaml --dry-run-gap=0.01
ros2 launch scr_viz plan_viz.launch.py plan_file:=/tmp/plan.yaml use_sim_time:=true
```

单站任务（导航 → 精对位 → 扫描 → 切割）：

```bash
ros2 run scr_arm_controller navigation_cutting_task task_at_target.yaml
```

测试：

```bash
colcon test && colcon test-result --verbose
```

首页结果表中的结果（运行次数、标记间距等设置除外）由仓库里的数据文件重新算出后核对，链接与锚点也一并检查（只需要 Python 标准库；`--numbers` 列出每个数字的来源文件）：

```bash
python3 docs/check_docs.py --numbers
```

不在本机安装 ROS 2 时可以用 Docker（镜像内已编译好工作空间，入口脚本会启动虚拟显示）：

```bash
docker compose -f docker/docker-compose.yml build
docker compose -f docker/docker-compose.yml up -d sim
docker compose -f docker/docker-compose.yml exec sim bash   # 进入容器后执行上面的任务命令
```

建图、导航、任务文件格式、可视化、Docker 用法和故障排查见[使用指南](docs/USER_GUIDE.md)。

## 文档

**先读**：[两页英文简介](docs/report/summary_en.pdf)、[技术报告](docs/report/README.md)（[PDF](docs/report/report.pdf)）、[项目演进](docs/EVOLUTION.md)（各阶段的目标、问题、诊断与改进）、[图集](docs/FIGURES.md)（全部数据图与术语中英对照）、[路线图](docs/ROADMAP.md)。

**定位与保持**

- [精对位设计与控制分析：AprilTag + 激光 EKF](docs/experiments/fine_alignment/README.md)、[对位鲁棒性对比](docs/experiments/alignment_robustness/README.md)、[视觉伺服方法对比：PBVS / IBVS / 2.5D 混合](docs/experiments/ibvs_vs_pbvs/README.md)
- [多站沿墙精度：多标记地图与横移比例在线估计](docs/experiments/along_wall_accuracy/README.md)、[标记地图在线估计](docs/experiments/tag_map_estimation/README.md)
- [切割力与抗扰定点保持：力模型、控制律对比、Gazebo 验证、切割中的闭环](docs/experiments/cutting_force/README.md)

**规划**

- [墙面开槽规划：C++ 增强 A\* 与施工规范](docs/experiments/cpp_planner/README.md)、[停靠站划分与顺序优化](docs/experiments/slot_execution/README.md)
- [槽线与停靠站联合规划：下界、协商式布线与无解证明](docs/experiments/task_planning/README.md)、[Gazebo 中的规划验证](docs/experiments/plan_validation/README.md)、[六面新墙的预测与实测](docs/experiments/other_walls/README.md)
- [房间级规划与替代方案](docs/experiments/room_planning/README.md)

**系统与执行**

- [行为树、Nav2 MPPI / Smac、定位融合、ros2_control](docs/experiments/system_modernization/README.md)、[机械臂连续轨迹](docs/experiments/arm_trajectory/README.md)
- [执行层问题排查：导航停滞、切割停顿、慢速 EKF、传感器接收滞后](docs/experiments/execution_issues/README.md)
- [仿真器迁移评估](docs/experiments/gazebo_migration/README.md)、[可视化与演示](docs/experiments/demo/README.md)

## 关于

本项目起源于本科毕业设计《面向室内墙体线槽开槽任务的机器人自主路径规划设计》，在此基础上持续迭代：补充真值评估与可复现实验，引入视觉伺服与状态估计的精对位，修正仿真保真度问题，并把开槽规划扩展为满足施工规范、在多个停靠站上联合优化并执行的完整流程。

本项目以 [MIT 许可证](LICENSE) 开源。
