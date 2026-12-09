# Swarm Lab

Swarm Lab 是地面车群的编队实验工作台。网页可用同一套 Python 配置运行闭环仿真和实车实验，支持 ROS 1/2 动捕观测与录制。可以在网页回放实验数据，或用命令行生成轨迹图、误差报告和动画。实车实验也可直接从 Python 命令行运行。

项目支持 Bearing 向量 PI、Bearing 投影矩阵和 Subspace 矩阵权编队。现成实验包括三车三角编队、四车伸缩与平移、四车与六车拓扑切换，以及七车飞翼任务。更多示例见[实验配置目录](configs/README.md)。

| 启动方式 | 适合的场景 |
| --- | --- |
| **网页实验台** | 先验证仿真，再切换到实车。可以交互调参、预览期望构型、执行同步复位，以及录制和回放动捕数据。 |
| **Python 命令行** | 按版本管理实验配置，以一条命令复现实验，或从终端运行并记录数据。 |

## 1. 准备实验环境

以下命令均从项目根目录 `swarm_lab/` 执行。使用实验环境中的 Python 3 安装依赖：

```bash
python3 -m pip install -r requirements.txt
```

网页实车实验需要可用的 ROS 动捕话题，以及能访问车辆底盘的 UDP 网络。默认使用 ROS 1 和 ROS Master，也可在 ROS 2 环境启动网页并使用 ROS 2 动捕话题。Python 实验命令使用 ROS 1。启动前核对车辆编号、IP、动捕话题前缀和世界坐标系。默认配置 `bearing_three` 使用 `car3`、`car6`、`car7`，动捕话题前缀为 `/vrpn_client_node`。同一组车辆一次只由一个控制进程运行。 启动按钮下方会显示未就绪原因，例如缺少实验车辆的实时 pose/twist、坐标系不一致或车辆出界。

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

打开 [http://localhost:5173](http://localhost:5173)。工作台默认进入**仿真实验**。在「Python 实验配置」选择配置并应用后，点击「启动仿真实验」。编队、避障、点选和同步复位均由 Python 控制循环执行。虚拟底盘接收轮指令并回传位姿与速度，仿真无需 ROS 或车辆。

切换模式会停止当前任务并保留已应用的 Python 配置。在上方工具栏选择「真实实验」，再从「动捕连接」选择 ROS 1 或 ROS 2。工作台自动扫描已发布的话题，在左侧列出可识别的刚体。勾选控制地图显示，每个刚体的坐标、航向和平面速度在左侧列表内单独展开或折叠。「套用实验车辆」按已应用的 Python 配置勾选，「显示全部」恢复显示实时发现的对象。外部程序控制车辆时，连接动捕即可观察。

使用 ROS 2 时，发布端与订阅端使用相同的 `ROS_DOMAIN_ID`。同一工作台需要连接两个 ROS 版本时，可通过 `SWARM_LAB_ROS1_SETUP` 和 `SWARM_LAB_ROS2_SETUP` 分别提供已安装版本的环境脚本，网页按选项启动对应的动捕进程。 [连接与环境配置](docs/web_bridge.md#ros-环境与动捕)

### 配置、连接、运行

1. **选实验。** 在右侧「Python 实验配置」选择配置以读取 Python 实验参数。点击「校验并应用实验配置」后，仿真车辆列表与地图会按新配置更新。下拉框下方显示已应用的模块和车辆数。
2. **确认车辆。** 切换到「真实实验」，在上方「动捕连接」选择 ROS 版本，核对首选前缀，再点击「连接动捕」。连接栏显示 Bridge 实测的动捕位姿接收帧率。在刚体列表可点击「套用实验车辆」，确认所有实验车辆的位置与速度数据持续更新，车辆在线且位于场地范围内。在二维或三维地图上核对位置、朝向、轨迹及当前拓扑。
3. **准备初始位置。** 可在「初始位置」页签采集当前位置，或者编辑并保存一组目标坐标。可执行同步复位，也可在地图上给选中的车辆指定目标点。实车位置任务在执行时只控制具备有效反馈的目标车辆，缺席的编队车辆不影响位置任务。在刚体列表展开车辆详情后，可选 M5stack 并登记底盘 IPv4，型号和连接设置保存在当前浏览器。幻儿和 TELLO 可选，单车控制待接入。例如 car1 和 car2 的默认地址分别为 10.1.1.81 和 10.1.1.82。修改即时生效。同步复位启用车间避障，两种任务均以 0.05 m 作为平面到达阈值并暂停实时轨迹绘图。复位完成后可手动启动正式实验。
4. **开始记录。** 确认「数据记录与输出」中已开启实验记录。在右侧「实验设置」的执行区点击「启动真实实验」。
5. **结束实验。** 在同一执行区点击「停止」或「急停」。收起实验设置后，任务运行期间仍可从右下角执行区操作。停止或解除急停后，可手动启动新任务。退出网页服务时，在启动终端按 `Ctrl+C`。

网页适合反复调参和重复实验：可将参数保存至原 Python 文件、导入或导出 JSON，并为同一组车辆复用初始位置方案。位置任务恢复的是平面坐标，复位由操作员触发。地图上的目标连线是位置提示，现场仍需确认移动空间。[网页操作手册](web/README.md) · [设备连接与停止说明](docs/web_bridge.md)

在地图工具栏打开「地图图层 → 实验拓扑与期望构型」，即可查看已应用配置的 XY 参考形状与当前阶段连接边。收到配置后即可预览。编队允许平移、缩放或滑动时，图中位置仅供参考。无法从约束得到可用形状时，显示连接示意图。

## 3. 从 Python 运行实验

在已加载 ROS 1 环境的终端中，从项目根目录执行下列任一命令：

```bash
# 运行默认三车编队
python3 run_experiment.py

# 运行四车拓扑切换，关闭独立绘图窗口并保留数据记录
python3 run_experiment.py --config switch_subspace_four_line --no-plot
```

`--config` 接受文件名去掉 `.py` 后的模块名，也接受 `configs.flyingwing` 这样的完整模块名。命令会直接进入实车实验流程。`--no-plot` 关闭实时绘图，`--no-record` 关闭本地数据记录。用 `Ctrl+C` 结束，或事先设置 `runtime.duration_s` 让实验到时停止。查看命令选项可运行 `python3 run_experiment.py --help`。

## 4. 修改实验配置

**现场调参**可直接使用网页。选择的配置来自 `configs/<模块名>.py` 导出的 `CONFIG`。常用参数在右侧按组展开，复杂拓扑和矩阵可通过「完整实验配置 JSON」编辑。点击「保存至 Python 文件」会校验并将改动写入所选文件末尾的网页配置段，保留原始定义和注释。点击「校验并应用实验配置」会更新当前运行配置。重启服务时会从磁盘读取已保存参数。

**长期维护和复现**请在 `configs/` 中修改或新建 Python 模块并导出 `CONFIG`，将配置随项目纳入版本管理。自定义时间函数和闭环任务程序可放在 `task_programs/`。网页与命令行都可选择新增的模块。修改 Python 文件后，命令行需要重新运行，网页需要重启本地服务并重新加载配置。[配置设计与模板](configs/README.md#如何设计实验配置)

| 调整项 | 可以改什么 |
| --- | --- |
| 车辆与通信 | 车辆编号、IP、Bearing 的 Leader/Follower、底盘 UDP 端口与超时。网页按现有车辆槽位换编号，支持自动生成 IP 或使用自定义 IP。 |
| 构型与拓扑 | 在兼容构型中选择 Bearing 或 Subspace 控制，设置编队增益、相对约束、阶段起始时间、启用边、矩阵覆盖及循环周期。阶段时间以实验有效控制时间计。 |
| 任务运动 | Bearing 可设 Leader 运动参考。Subspace 可编辑运动模态，使用固定系数、分段时间函数或正弦函数，也可启用闭环任务，编排位置、相对位移、距离、投影、延时、驻留和释放。时间系数与闭环任务二选一。 |
| 运行与底盘 | 控制频率 `runtime.control_hz`、实验时长 `runtime.duration_s`、目标速度上限 `runtime.command_speed_limit_mps`、底盘控制器、转向参数及 PID。公共默认频率为 50 Hz，目标速度上限为 0.30 m/s，实验模块可以覆盖默认值。 |
| 避障与数据 | 静态障碍物、车间排斥、作用距离、排斥增益，以及终端输出、实时绘图和记录开关与频率。默认记录频率为 5 Hz。 |

网页的「任务运动设计」可预览系数曲线。能准确读取的 Python 分段常数函数会直接显示原时间段和数值，复杂函数继续通过源码维护。车辆数量、物理速度上限与记录根目录由 Python 配置管理。改编号或换算法后，应用配置时会校验拓扑和车辆引用。[参数与控制参考](docs/control_reference.md)

工作台场地默认为 5 m × 4 m，世界坐标范围为 X ±2.5 m、Y ±2 m。地图、点选移动、初始位置校验及实验越界检查使用同一边界。

## 5. 查看记录与做离线分析

工作台的通用动捕录制适用于外部控制实验。在「真实实验」连接 ROS 1/2 动捕后，
在空间视图正下方点击「开始动捕录制」和「停止录制」，然后从左侧「数据分析」打开记录，或点击
「查看最近录制」。录制前可选择 CSV 文件名、保存目录和采样频率（5 / 10 / 20 / 30 Hz，
默认 20 Hz）。位姿无需配套速度话题。每次录制在所选目录的 `<记录编号>/` 中保存
`manifest.json` 和位姿 CSV。默认保存目录来自启动配置的
`runtime.telemetry.record_root/web_mocap`，可通过 `--recording-dir` 添加其他目录。
数据分析中央默认打开空间视图，右侧「回放数据」按 `runs/<实验名>/<运行目录>` 或
`runs/web_mocap/<记录编号>` 展开记录。回放时间轴位于空间视图正下方，左侧刚体栏与地图同步显示当前采样数据。
可导入同一次录制的 `manifest.json` 和位姿 CSV。
工作台与回放的地图工具栏都可显示或隐藏轨迹。
已有内置实验的 `metadata.json` 与 `trajectory.csv` 显示为「历史轨迹」。
数据分析下方的「绘图」可为选定记录生成运动轨迹图、轨迹 GIF 或指定时刻状态图。
含误差数据的记录还可生成 Bearing 误差与稳态分析、Subspace 全局 RMS 和逐边误差的静态图与 GIF。
命令行入口和格式选项见[通用科研绘图](docs/data_analysis.md#通用科研绘图)。
[Web 录制和回放说明](web/README.md#动捕录制与回放)

也可从项目根目录直接导出某次录制在指定时刻的状态图。将路径替换为实际记录目录：

```bash
python3 -m tools.scientific_plots.state "runs/web_mocap/实际记录编号" --at-s 2.5 --output figures/state_2_5.svg
```

内置实验遥测开启后，网页和命令行运行的实验默认将数据保存到 `runs/<CONFIG.name>/<CONFIG.name>_<时间戳>/`。网页点选移动和复位的记录单独归入 `<CONFIG.name>__positioning` 分组。如修改了 `runtime.telemetry.record_root`，到对应目录查找。复盘时选中**某一次运行目录**，其中包含：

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

动画可用 `--fps 20` 设置画面更新频率，播放时长仍以记录时间为准。支持 `--max-time-s` 的工具可截取指定时刻前的数据，综合分析中的统计仍使用完整记录。每个脚本都支持 `--help`。上述脚本负责内置实验记录的离线后处理。[记录格式、稳态指标与绘图参数](docs/data_analysis.md)

## 项目导航

| 路径 | 内容 |
| --- | --- |
| [configs/](configs/) · [task_programs/](task_programs/) | 实验配置、时间函数与任务程序 |
| [web/](web/) · [swarm/web_bridge/](swarm/web_bridge/) | 网页工作台、共享 Python 运行时与仿真底盘接口 |
| [swarm/](swarm/) | 编队算法、控制流程与设备驱动 |
| [tools/](tools/) · [tools/scientific_plots/](tools/scientific_plots/) | 实验后处理与通用科研绘图 |
| [tests/](tests/) | Python 测试 |

协作者修改功能后，请更新 [CHANGELOG.md](CHANGELOG.md)，并在对应条目末尾署名。
