# Swarm Lab

Swarm Lab 是地面车群的编队实验工作台。可以在浏览器里配置实验、观察车辆、启动和停止实车，也可以用 Python 命令直接运行同一套实验配置。实验结束后，从本地记录生成轨迹图、误差报告和动画。

项目支持 Bearing 向量 PI、Bearing 投影矩阵和 Subspace 矩阵权编队。现成实验包括三车三角编队、四车伸缩与平移、四车与六车拓扑切换，以及七车飞翼任务。更多示例见[实验配置目录](configs/README.md)。

| 启动方式 | 适合的场景 |
| --- | --- |
| **网页实验台** | 在现场核对动捕和车辆状态，交互调整参数，保存初始位置，观察轨迹和拓扑切换。没有设备时可用演示模式熟悉操作。 |
| **Python 命令行** | 按版本管理实验配置，以一条命令复现实验，或从终端运行并记录数据。 |

## 1. 准备实验环境

以下命令均从项目根目录 `swarm_lab/` 执行。使用实验环境中的 Python 3 安装依赖：

```bash
python3 -m pip install -r requirements.txt
```

实车实验还需要已加载的 ROS1 环境、可用的 ROS Master 与 VRPN 动捕，以及能访问车辆底盘的 UDP 网络。启动前核对车辆编号、IP、动捕话题前缀和世界坐标系。默认配置 `bearing_three` 使用 `car3`、`car6`、`car7`，动捕话题前缀为 `/vrpn_client_node`。同一组车辆一次只由一个控制进程运行。

## 2. 从网页运行实验

### 启动实验台

首次使用时，在 Linux 或 WSL 中安装项目的 Node.js 工具链和网页依赖：

```bash
cd web
bash scripts/setup-node.sh
bash scripts/npm.sh ci
cd ..
```

之后只需在项目根目录运行：

```bash
bash start_web.sh --config bearing_three
```

打开 [http://localhost:5173](http://localhost:5173)。页面默认进入**演示模式**，可用模拟车辆体验配置、地图点选和复位。需要观察真实动捕但禁止运动授权时，在启动命令后加 `--monitor-only`。一键启动会打开本地网页服务，ROS Master 和 VRPN 由实验环境提供。

### 配置、连接、运行

1. **选实验。** 切换到「真实设备」，在右侧「Python 实验配置」选择配置。按需编辑参数，点击「校验并应用真实配置」。
2. **确认车辆。** 点击「连接动捕」，确认所有车辆的位置与速度数据持续更新，车辆在线且位于场地范围内。在二维或三维地图上核对位置、朝向、轨迹及当前拓扑。
3. **准备初始位置。** 可在「初始位置」页签采集当前位置，或者编辑并保存一组目标坐标。获得控制授权后，可执行逐车复位，也可在地图上给选中的车辆指定目标点。复位完成后按页面提示重新授权，再启动正式实验。
4. **开始记录。** 确认「数据记录与输出」中已开启实验记录。点击「授权实车控制」，然后点击「启动实车实验」。
5. **结束实验。** 点击「停止」。需要立即停车时使用「急停」。停止或解除急停后，再次运行需要重新授权。修改配置前先断开设备。退出网页服务时，在启动终端按 `Ctrl+C`。

网页适合反复调参和重复实验：可保存浏览器草稿、导入或导出 JSON，并为同一组车辆复用初始位置方案。位置任务恢复的是平面坐标，复位由操作员触发。地图上的目标连线是位置提示，现场仍需确认移动空间。[网页操作手册](web/README.md) · [设备连接与停止说明](docs/web_bridge.md)

## 3. 从 Python 运行实验

在已加载 ROS 环境的终端中，从项目根目录执行下列任一命令：

```bash
# 运行默认三车编队
python3 run_experiment.py

# 运行四车拓扑切换，关闭独立绘图窗口并保留数据记录
python3 run_experiment.py --config switch_subspace_four_line --no-plot
```

`--config` 接受文件名去掉 `.py` 后的模块名，也接受 `configs.flyingwing` 这样的完整模块名。命令会直接进入实车实验流程。`--no-plot` 关闭实时绘图，`--no-record` 关闭本地数据记录。用 `Ctrl+C` 结束，或事先设置 `runtime.duration_s` 让实验到时停止。查看命令选项可运行 `python3 run_experiment.py --help`。

## 4. 修改实验配置

**现场调参**可直接使用网页。选择的配置来自 `configs/<模块名>.py` 导出的 `CONFIG`。常用参数在右侧按组展开，复杂拓扑和矩阵可通过「完整真实配置 JSON」编辑。保存草稿写入当前浏览器，应用后的配置保存在本机服务内存中。重启服务会重新加载磁盘配置，需要时可载入草稿并再次应用。

**长期维护和复现**请在 `configs/` 中修改或新建 Python 模块并导出 `CONFIG`，将配置随项目纳入版本管理。自定义时间函数和闭环任务程序可放在 `task_programs/`。网页与命令行都可选择新增的模块。修改 Python 文件后，命令行需要重新运行，网页需要重启本地服务并重新加载配置。[配置设计与模板](configs/README.md#如何设计实验配置)

| 调整项 | 可以改什么 |
| --- | --- |
| 车辆与通信 | 车辆编号、IP、Bearing 的 Leader/Follower、动捕话题前缀、UDP 端口与超时。网页按现有车辆槽位换编号，支持自动生成 IP 或使用自定义 IP。 |
| 构型与拓扑 | 在兼容构型中选择 Bearing 或 Subspace 控制，设置编队增益、相对约束、阶段起始时间、启用边、矩阵覆盖及循环周期。阶段时间以实验有效控制时间计。 |
| 任务运动 | Bearing 可设 Leader 运动参考。Subspace 可编辑运动模态，使用固定系数、分段时间函数或正弦函数，也可启用闭环任务，编排位置、相对位移、距离、投影、延时、驻留和释放。时间系数与闭环任务二选一。 |
| 运行与底盘 | 控制频率 `runtime.control_hz`、实验时长 `runtime.duration_s`、目标速度上限 `runtime.command_speed_limit_mps`、底盘控制器、转向参数及 PID。公共默认频率为 50 Hz，目标速度上限为 0.30 m/s，实验模块可以覆盖默认值。 |
| 避障与数据 | 静态障碍物、车间排斥、作用距离、排斥增益，以及终端输出、实时绘图和记录开关与频率。默认记录频率为 5 Hz。 |

网页的「任务运动设计」可预览系数曲线。能准确读取的 Python 分段常数函数会直接显示原时间段和数值，复杂函数继续通过源码维护。车辆数量、物理速度上限与记录根目录由 Python 配置管理。改编号或换算法后，应用配置时会校验拓扑和车辆引用。[参数与控制参考](docs/control_reference.md)

## 5. 查看记录与做离线分析

开启记录后，网页和命令行运行的实验默认将数据保存到 `runs/<CONFIG.name>/<CONFIG.name>_<时间戳>/`。网页点选移动和复位的记录单独归入 `<CONFIG.name>__positioning` 分组。如修改了 `runtime.telemetry.record_root`，到对应目录查找。复盘时选中**某一次运行目录**，其中包含：

- `metadata.json` 保存本次使用的配置，`trajectory.csv` 保存各车实测状态、目标速度、底盘指令与发送状态。
- `bearing_edges.csv` 保存 Bearing 边角误差。Subspace 运行按需生成 `subspace_edges.csv` 和 `subspace_summary.csv`，分别保存逐边误差和全局 RMS。
- `subspace_topology.jsonl` 记录初始拓扑与实际切换事件，`tasks.jsonl` 记录闭环任务进度与误差，两者随实验类型生成。

把下面的路径换成实际运行目录，先运行综合分析，再选用需要的图表或动画。离线工具不依赖 ROS 或实车。

```bash
RUN_DIR="runs/bearing_three/实际运行目录"
python3 tools/postprocess.py "$RUN_DIR"
python3 tools/plot_speed_tracking.py "$RUN_DIR"
```

| 脚本 | 用途与输出 |
| --- | --- |
| [postprocess.py](tools/postprocess.py) | 实验结束后先运行它。生成统计报告 `analysis.json`、误差分析图 `analysis.png` 和静态轨迹 `trajectory.png`，Subspace 另生成 `edge_error.png`。 |
| [plot_trajectory.py](tools/plot_trajectory.py) | 单独生成各车的 XY 轨迹、起终点。记录含拓扑事件时，还会标出实际切换位置。默认输出 `trajectory.png`，可用 `--output` 指定 SVG 等格式。 |
| [plot_speed_tracking.py](tools/plot_speed_tracking.py) | 按车比较目标与实测速度、目标航向与实测航向。PNG 分别写入 `speed_tracking/` 和 `angle_tracking/`。 |
| [plot_trajectory_animation.py](tools/plot_trajectory_animation.py) | 回放车辆实际位置，默认输出 `trajectory_animation.mp4`。FFmpeg 编码失败时回退为 GIF，也可用 `--output` 直接指定 GIF。 |
| [plot_constraint_animation.py](tools/plot_constraint_animation.py) | 回放位置、约束边和子空间自由方向，按记录展示实际拓扑切换。默认输出 `trajectory_constraints.gif`。 |
| [plot_constraint_animation_obstacle.py](tools/plot_constraint_animation_obstacle.py) | 在约束动画上叠加固定矩形场地障碍标注，可指定场地矩形。默认输出同为 `trajectory_constraints.gif`，同时保留两个版本时请指定不同的 `--output`。 |
| [plot_error_animation.py](tools/plot_error_animation.py) | 用于 Subspace，逐步展开全局 RMS 和逐边误差曲线，输出 `analysis.gif` 与 `edge_error.gif`。 |

动画可用 `--fps 20` 设置画面更新频率，播放时长仍以记录时间为准。支持 `--max-time-s` 的工具可截取指定时刻前的数据，综合分析中的统计仍使用完整记录。每个脚本都支持 `--help`。网页的数据分析入口目前是占位，后处理通过上述脚本完成。[记录格式、稳态指标与绘图参数](docs/data_analysis.md)

## 项目导航

| 路径 | 内容 |
| --- | --- |
| [configs/](configs/) · [task_programs/](task_programs/) | 实验配置、时间函数与任务程序 |
| [web/](web/) · [swarm/web_bridge/](swarm/web_bridge/) | 网页工作台与本地设备接口 |
| [swarm/](swarm/) | 编队算法、控制流程与设备驱动 |
| [tools/](tools/) · [tests/](tests/) | 离线分析脚本与测试 |

[更新日志](CHANGELOG.md)
