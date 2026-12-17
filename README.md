<div align="center">

# Swarm Lab

**面向地面车群的分布式编队实验与仿真工作台**

[![Python](https://img.shields.io/badge/Python-3.x-3776AB?logo=python&logoColor=white)](requirements.txt)
[![ROS](https://img.shields.io/badge/ROS-1%20%7C%202-22314E?logo=ros&logoColor=white)](docs/web_bridge.md#ros-环境与动捕)
[![Web Console](https://img.shields.io/badge/Web%20Console-React%20%2B%20Three.js-61DAFB?logo=react&logoColor=black)](web/README.md)
[![Algorithms](https://img.shields.io/badge/Formation-Bearing%20%7C%20Subspace-0F766E)](docs/control_reference.md)

[快速开始](#-快速开始) · [网页实验台](#-从网页运行实验) · [命令行运行](#-从-python-运行实验) · [配置系统](#-自定义与修改实验配置) · [数据分析与绘图](#-数据录制回放与离线分析) · [项目结构](#-项目结构) · [扩展开发](#扩展开发)

</div>

---

**Swarm Lab** 是一套面向地面车群的编队控制实验工作台，支持**同一套 Python 实验配置**无缝运行于**闭环仿真**与**实车实验**。

工作台内置 **ROS 1 / ROS 2** 动捕接入、2D/3D 实时可视化、在线交互调参、同步复位，以及仿真和实车位姿的录制与回放。离线分析与科研绘图工具链可生成轨迹图、稳态误差报告及动画。实车实验也可直接通过 Python 命令行运行。

## ✨ 核心特性

- **多算法编队引擎**：原生支持 **Bearing 向量 PI**、**Bearing 投影矩阵** 与 **Subspace 矩阵权** 编队控制，支持静态编队、伸缩平移、拓扑动态切换与闭环任务编排。
- **仿实同源（Sim-to-Real）**：仿真与实车共用同一套 Python 控制循环与 `configs/` 配置模块；虚拟底盘接收轮指令并回传位姿与速度，零硬件即可验证算法、避障与复位逻辑。
- **双模式交互工作台**：提供基于 Web 的实时控制台（支持 2D/3D 地图、期望构型预览、同步复位、点选移动、急停保护），以及适合版本化复现的 Python CLI 入口。
- **ROS 1 / ROS 2 双栈动捕**：自动扫描已发布的动捕话题与刚体列表，支持单机双版本环境切换；内置通用动捕录制器，可配合外部控制程序进行独立数据采集与回放。
- **科研级离线分析管线**：自动记录配置快照、轨迹、逐边误差、拓扑切换与任务进度，内置一键后处理、速度/航向跟踪对比、约束动画与出版级矢量图导出。

### 两种启动方式对比

| 启动方式 | 适用场景 |
| --- | --- |
| **网页实验台** | 先仿真验证，再切换实车。支持在线调参、预览期望构型、同步复位、位姿录制与网页回放。 |
| **Python 命令行** | 配合 Git 版本化管理配置，以单条命令精准复现实验，或在终端直接运行实车并记录数据。 |

> **内置实验示例**：三车三角编队（`bearing_three`）、四车伸缩与平移、四车/六车拓扑切换（`switch_subspace_four_line` 等）、七车飞翼任务（`flyingwing`）等。完整列表见 [实验配置目录](configs/README.md)。

---

## 🚀 快速开始

以下命令均在项目根目录 `swarm_lab/` 下执行。

### 1. 安装 Python 依赖

```bash
python3 -m pip install -r requirements.txt
```

### 2. 启动网页工作台（推荐）

首次运行前，在 **Linux 或 WSL** 中初始化项目内置的 Node.js 工具链与前端依赖：

```bash
cd web
bash scripts/setup-node.sh
bash scripts/npm.sh ci
cd ..
```

随后在项目根目录启动服务：

```bash
bash start_web.sh
```

在浏览器打开 [http://localhost:5173](http://localhost:5173)，默认进入**纯数值仿真**模式。工作台与回放地图默认隐藏运动轨迹，可点击地图工具栏的眼睛图标显示。
1. 在右侧 **「Python 实验配置」** 选择并应用配置；
2. 选择「纯数值仿真」直接跟踪编队层最终速度，或选择「平台仿真」运行地面车底盘模型，点击对应的启动按钮。纯数值仿真的实时视图和录制回放以实心圆点（2D）或圆球（3D）表示质点。纯数值仿真的编队实验默认不限时，可点击「停止」结束。编队、移动与复位默认无统一速度上限，保留避障和算法内部约束，每周期按 `p[k+1] = p[k] + v[k] Δt` 更新平面位置，航向保持不变，跳过底盘 PID、轮速量化和电机响应。

### 3. 实车环境前置要求

进行实车实验前，请确认：
- **通信环境**：具备可用的 ROS 动捕话题，以及可访问车辆底盘的 UDP 网络。
- **ROS 版本**：网页端默认使用 ROS 1（含 ROS Master），也支持在 ROS 2 环境下启动并订阅 ROS 2 动捕话题；Python 命令行入口使用 ROS 1。
- **现场核对**：确认车辆编号、底盘 IP、动捕话题前缀及世界坐标系一致。默认配置 `bearing_three` 使用 `car3`、`car6`、`car7`，动捕前缀为 `/vrpn_client_node`。
- **互斥与安全**：同一组车辆同一时间仅由一个控制进程接管；若系统未就绪（如缺少实时 `pose`/`twist`、坐标系不一致或实车越界），启动按钮下方会直接提示原因。

---

## 🖥️ 从网页运行实验

### 模式切换与 ROS 动捕接入

- 切换「纯数值仿真 / 平台仿真 / 真实实验」会自动停止当前任务，同时保留已应用的 Python 配置。
- 在 **「真实实验」** 模式下，从顶部 **「动捕连接」** 选择 ROS 1 或 ROS 2，工作台将自动扫描已发布话题并在左侧列出刚体：
  - 勾选刚体可控制地图显示，展开单条可查看实时坐标、航向与平面速度；
  - 点击 **「套用实验车辆」** 仅筛选当前配置涉及的车辆，点击 **「显示全部」** 恢复全部实时对象；
  - 外部程序控制车辆时，仅连接动捕即可将其作为观测与录制台使用。

> [!TIP]
> **ROS 2 与双版本共存**：使用 ROS 2 时，发布端与订阅端需保持相同的 `ROS_DOMAIN_ID`。若需在同一工作台按需切换 ROS 1 / ROS 2，可通过环境变量 `SWARM_LAB_ROS1_SETUP` 与 `SWARM_LAB_ROS2_SETUP` 分别指定环境脚本，网页将按选项自动拉起对应动捕进程。详见 [ROS 环境与动捕配置](docs/web_bridge.md#ros-环境与动捕)。

### 实车实验标准流程

1. **选择并应用配置**：在右侧 **「Python 实验配置」** 中选定模块并点击 **「校验并应用实验配置」**，仿真车辆列表与地图将同步更新，下拉框下方会显示已应用的模块名与车辆数。
2. **连接并核对车辆**：切换至 **「真实实验」**，在 **「动捕连接」** 选定 ROS 版本与首选前缀后点击 **「连接动捕」**（连接栏实时显示 Bridge 实测接收帧率）。点击 **「套用实验车辆」**，在 2D/3D 地图上确认所有实验车辆位姿/速度持续更新、在线且位于场地内，同时核对朝向、轨迹与拓扑。
3. **准备初始位置与复位**：
   - 在 **「初始位置」** 页签可采集当前位姿或编辑目标坐标，支持一键**同步复位**或在地图上为选中车辆点选目标点；
   - 位置任务仅控制具备有效反馈的目标车辆（缺席车辆不阻塞任务），以 **0.05 m** 作为平面到达阈值，同步复位期间自动启用车间避障并暂停实时轨迹绘图；
   - 在刚体列表展开详情可选用 **M5stack** 并登记底盘 IPv4（如 `car1`/`car2` 默认分别为 `10.1.1.81`、`10.1.1.82`），修改即时生效并保存于当前浏览器（幻儿、TELLO 已预留选项，单车控制待接入）。
4. **启动实验与记录**：确认 **「数据记录与输出」** 已开启记录，在右侧 **「实验设置」** 执行区点击 **「启动真实实验」**。
5. **停止与急停**：在执行区点击 **「停止」** 或 **「急停」**（收起配置面板后，运行期间仍可通过右下角执行区操作）。停止或解除急停后可再次手动启动新任务；退出整个网页服务请在启动终端按 `Ctrl+C`。

> [!NOTE]
> - **期望构型预览**：在地图工具栏开启 **「地图图层 → 实验拓扑与期望构型」**，加载配置后即可预览 XY 参考形状与当前阶段连接边（当编队存在平移/缩放/滑动自由度时位置仅供参考；无法解析出几何形状时显示连接示意图）。
> - **调参与安全提示**：网页支持将改动写回原 Python 文件、导入/导出 JSON 及复用初始位置方案。位置任务仅恢复平面坐标，地图目标连线为位置提示，复位前请在现场确认安全移动空间。
> - 更多细节请查阅 [网页操作手册](web/README.md) 与 [设备连接与停止说明](docs/web_bridge.md)。

---

## 💻 从 Python 运行实验

在已加载 **ROS 1** 环境的终端中，从项目根目录执行：

```bash
# 运行默认三车编队（bearing_three）
python3 run_experiment.py

# 运行四车拓扑切换，关闭实时绘图窗口并保留数据记录
python3 run_experiment.py --config switch_subspace_four_line --no-plot
```

**常用参数说明**：
- `--config`：支持去掉 `.py` 的模块短名（如 `bearing_three`）或完整模块路径（如 `configs.flyingwing`），执行后直接进入实车流程。
- `--no-plot`：关闭独立实时绘图窗口。
- `--no-record`：关闭本地遥测数据记录。
- 结束方式：按 `Ctrl+C` 手动终止，或在配置中设置 `runtime.duration_s` 到时自动停止。运行 `python3 run_experiment.py --help` 查看全部选项。

---

## ⚙️ 自定义与修改实验配置

Swarm Lab 同时支持**现场快速调参**与**代码级版本管理**：

- **现场调参（网页）**：配置读取自 `configs/<模块名>.py` 导出的 `CONFIG`。常用项按组呈现，复杂拓扑/矩阵可在 **「完整实验配置 JSON」** 中编辑。点击 **「校验并应用实验配置」** 立即生效；点击 **「保存至 Python 文件」** 会将改动以网页配置段写入原文件末尾，**无损保留原始定义与注释**，重启服务后自动加载。
- **长期维护与复现（代码）**：在 `configs/` 中修改或新建模块并导出 `CONFIG` 纳入 Git 管理；自定义时间函数与闭环任务程序统一放在 `task_programs/`。网页与命令行均会自动识别新增模块（修改 Python 文件后，命令行需重跑，网页需重启本地服务重新加载）。

### 可配置模块一览

| 配置域 | 可调整内容 |
| --- | --- |
| **车辆与通信** | 车辆编号、底盘 IP、Bearing 的 Leader/Follower 角色、UDP 端口与超时。网页支持按槽位替换编号，自动生成或自定义 IP。 |
| **构型与拓扑** | 兼容构型下切换 Bearing / Subspace 控制；配置编队增益、相对约束、阶段起始时间（以有效控制时间计）、启用边、矩阵覆盖及循环周期。 |
| **任务运动** | **Bearing**：设置 Leader 运动参考。<br>**Subspace**：编辑运动模态（固定系数 / 分段时间函数 / 正弦函数）或启用闭环任务（编排位置、相对位移、距离、投影、延时、驻留与释放）。Web 仿真还支持独立的领航跟随模式。 |
| **运行与底盘** | 控制频率 `runtime.control_hz`（默认 `50 Hz`）、时长 `runtime.duration_s`、平台仿真与实车的目标速度上限 `runtime.command_speed_limit_mps`（默认 `0.30 m/s`）、底盘控制器、转向参数及 PID（实验模块可覆盖默认值）。 |
| **避障与数据** | 静态障碍物、车间排斥距离与增益；终端日志、实时绘图及遥测记录开关与采样频率（默认 `5 Hz`）。 |

> [!NOTE]
> - 网页 **「控制算法」** 下方显示当前 Bearing 或 Subspace 的反馈公式；展开 **「底盘控制与 PID」** 或 **「位置闭环 PID」** 可查看离散 PID 公式。公式分步排版，并附符号说明。
> - 网页 **「任务运动设计」** 支持系数曲线预览；可解析的 Python 分段常数函数会直接展示时间段与数值，复杂函数仍通过源码维护。
> - 网页数字框可先清空再输入，也可逐键输入负数和小数。必填框失焦时会恢复最后一个有效数字，带留空说明的字段可保存为空。
> - 车辆数量、物理速度上限与记录根目录由 Python 配置统一管控；修改编号或算法后，应用配置时会自动校验拓扑与车辆引用。
> - **默认场地边界**：`5 m × 4 m`（世界坐标 `X ∈ [-2.5, 2.5] m`，`Y ∈ [-2.0, 2.0] m`），真实实验按此范围校验车辆和目标。纯数值仿真和平台仿真均隐藏场地框，运行、拖动、点选和复位均无场地范围限制。
> - 完整参数与模板见 [配置设计与模板](configs/README.md#如何设计实验配置) 与 [参数与控制参考](docs/control_reference.md)。

### Web 仿真领航跟随

在「纯数值仿真」或「平台仿真」应用 Subspace 配置后，待机时勾选地图下方的 **「启用领航跟随」**。

- **直接拖动**。待机或实验运行时，按住地图上的小车或质点拖动即可设为领航。松开后保持当前位置。实验停止、窗口失焦或页面进入后台时会结束当前拖动并释放指针。
- **速度函数**：选中机器人，展开其 **「领航速度函数」**，编辑世界坐标系的 (v_x(t))、(v_y(t))（m/s），再点击 **「应用速度函数并设为领航」**。每个分量支持常值、分段或正弦，时间从本次实验有效控制的 0 s 起算。运行中可重新应用函数。
- 可设置多名领航机器人。选中领航机器人后，点击 **「恢复为跟随」** 可重新启用该机器人的编队反馈。领航设置保存在当前仿真会话中，重新应用实验配置或切换实验模式时清除。

领航跟随模式停用模态任务速度 `Zw` 和模态任务闭环。Follower 使用原有 Subspace 边反馈及其限速和避障配置，含连接至 Leader 的边。Leader 使用直接的仿真位置或世界速度输入，绕过编队反馈、避障和底盘动力学。

---

## 📊 数据录制、回放与离线分析

### 1. 仿真和动捕录制与网页回放

- **录制**。在空间视图下方点击 **「开始仿真录制」**，或在真实实验连接 ROS 1/2 动捕后点击 **「开始动捕录制」**。两种模式均可设置 CSV 文件名、保存目录与采样频率（`5 / 10 / 20 / 30 Hz`，默认 `20 Hz`）。每次录制生成 `manifest.json` 和位姿 CSV，默认保存在 `runtime.telemetry.record_root/web_mocap/<记录编号>`。选择 **「自定义目录」** 可输入本机绝对路径，也可用 `--recording-dir` 预设目录。
- **仿真保存**。网页仿真仅在手动录制时保存位姿。启动编队、点选移动和复位均不会自动写入实验遥测。任务停止后可继续录制，点击 **「停止录制」** 完成保存。
- **回放与在线绘图**。从 **「数据分析」** 或 **「查看最近录制」** 打开记录。仿真、动捕与历史轨迹共用 2D/3D 地图、时间轴、刚体列表和轨迹绘图，也支持导入 `manifest.json` 与位姿 CSV。包含算法误差数据的历史记录还可绘制 Bearing/Subspace 误差图与动画。

也可通过命令行直接导出任意录制在指定时刻的状态图。详见 [通用科研绘图](docs/data_analysis.md#通用科研绘图) 与 [Web 录制和回放说明](web/README.md#仿真和动捕录制与回放)。

```bash
python3 -m tools.scientific_plots.state "runs/web_mocap/<记录编号>" --at-s 2.5 --output figures/state_2_5.svg
```

### 2. 内置实验遥测目录结构

开启遥测后，网页与命令行实验默认输出至 `runs/<CONFIG.name>/<CONFIG.name>_<时间戳>/`（点选移动与复位记录归入 `<CONFIG.name>__positioning` 分组；若自定义了 `runtime.telemetry.record_root` 请前往对应目录）：

| 文件 | 说明 |
| --- | --- |
| `metadata.json` | 本次运行的完整配置快照 |
| `trajectory.csv` | 各车实测状态、目标速度、底盘控制指令与发送状态 |
| `bearing_edges.csv` | Bearing 编队边角误差 |
| `subspace_edges.csv` / `subspace_summary.csv` | Subspace 逐边误差与全局 RMS（按需生成） |
| `subspace_topology.jsonl` | 初始拓扑与实际拓扑切换事件（按需生成） |
| `tasks.jsonl` | 闭环任务进度与误差记录（按需生成） |

### 3. 离线后处理与科研绘图工具

离线工具**完全不依赖 ROS 或实车**。建议先运行 `postprocess.py` 生成综合报告，再按需选用专项脚本：

```bash
RUN_DIR="runs/bearing_three/<实际运行目录>"
python3 tools/postprocess.py "$RUN_DIR"
python3 tools/plot_speed_tracking.py "$RUN_DIR"
```

| 脚本 | 功能与默认输出 |
| --- | --- |
| [postprocess.py](tools/postprocess.py) | **首选综合分析**：生成统计报告 `analysis.json`、误差分析图 `analysis.png`、静态轨迹 `trajectory.png`（Subspace 另生成 `edge_error.png`）。 |
| [plot_trajectory.py](tools/plot_trajectory.py) | 单独绘制各车 XY 轨迹与起终点，含拓扑事件时自动标注切换位置。默认 `trajectory.png`，可用 `--output` 导出 SVG 等格式。 |
| [plot_speed_tracking.py](tools/plot_speed_tracking.py) | 逐车对比目标/实测速度与航向，分别输出 PNG 至 `speed_tracking/` 与 `angle_tracking/`。 |
| [plot_trajectory_animation.py](tools/plot_trajectory_animation.py) | 车辆位置回放动画，默认 `trajectory_animation.mp4`（FFmpeg 不可用时自动回退 GIF，也可用 `--output` 直接指定 GIF）。 |
| [plot_constraint_animation.py](tools/plot_constraint_animation.py) | 回放位置、约束边、子空间自由方向与拓扑切换，默认 `trajectory_constraints.gif`。 |
| [plot_constraint_animation_obstacle.py](tools/plot_constraint_animation_obstacle.py) | 在约束动画上叠加可配置的固定矩形障碍物标注，默认 `trajectory_constraints.gif`（与前者共存时请指定不同 `--output`）。 |
| [plot_error_animation.py](tools/plot_error_animation.py) | 适用于 Subspace，动态展开全局 RMS 与逐边误差曲线，输出 `analysis.gif` 与 `edge_error.gif`。 |

> [!TIP]
> 动画脚本支持 `--fps 20` 调整刷新率（播放时长仍严格对应真实记录时间）；支持 `--max-time-s` 的脚本可截取指定时刻前的数据（综合统计仍基于完整记录）。所有脚本均支持 `--help`，详细指标与参数见 [记录格式、稳态指标与绘图参数](docs/data_analysis.md)。

---

## 📁 项目结构

| 路径 | 职责说明 |
| --- | --- |
| [configs/](configs/) · [task_programs/](task_programs/) | 实验配置模块、时间函数与闭环任务程序 |
| [web/](web/) · [swarm/web_bridge/](swarm/web_bridge/) | React + Three.js 网页工作台、共享 Python 运行时与仿真底盘接口 |
| [swarm/](swarm/) | 编队控制算法、核心控制流程与硬件通信驱动 |
| [tools/](tools/) · [tools/scientific_plots/](tools/scientific_plots/) | 实验离线后处理与通用科研绘图工具 |
| [docs/](docs/) | 控制参考、Web Bridge 接入与数据分析文档 |
| [tests/](tests/) | Python 单元测试 |

---

## 扩展开发

下面四个方向分别对应平台执行、编队、网页展示和定位输入。当前内置执行链路以地面车和 ROS 动捕为主，无人机、机器狗、额外传感器视图及 GPS/UWB 均需按所用设备接入。

### 1. 智能体类型与单体控制器

同类地面车可在实验配置中增加 `VehicleConfig`，并更新拓扑与任务中的车辆引用。接入无人机或机器狗时，先确定目标速度、机体坐标系和设备指令的约定，再实现单体控制器和通信适配。通过 `VehicleActuator.execute(command, state, dt)` 接收编队速度目标，通过 `stop()` 接入平台的停止逻辑。在实验装配中按 `VehicleConfig.platform` 选择执行器。若要支持网页运行或仿真，还需接入 Bridge 并提供对应的仿真模型。三维平台需核对 `spatial_xyz` 下的状态维度和控制指令是否满足设备要求。见[执行器接口](swarm/application/interfaces.py)、[现有地面车执行器](swarm/infrastructure/ground_vehicle.py)和[实验装配](swarm/application/bootstrap.py)。

### 2. 编队层算法

在 `swarm/algorithms/` 中实现 `SwarmPlanner.step(snapshot, dt)` 和 `reset()`，将状态快照转换为按智能体编号组织的 `PlannerResult`。在 `_PLANNER_BUILDERS` 中注册构造函数，并通过实验配置的 `algorithm` 选择实现。算法专属参数按需加入配置模型；如需在网页编辑参数或预览构型，再扩展 Bridge 的配置转换和前端界面。见[编队算法工厂](swarm/application/planner_factory.py)和[新增编队算法](docs/control_reference.md#新增编队算法)。

### 3. Web 感知数据可视化

接入机载摄像头、激光雷达或毫米波雷达时，在 Bridge 增加独立的感知数据入口，在前端增加图像面板或地图图层。为数据标注智能体编号、时间戳和传感器坐标系；在地图叠加点云或雷达目标前，先转换到地图使用的坐标系。为图像和点云单独设置传输频率与数据量，避免阻塞控制状态更新。见 [Bridge 服务](swarm/web_bridge/server.py)和[网页地图组件](web/src/MapView.tsx)。

### 4. 定位数据源

为 GPS、UWB 或融合定位实现 `StateSource`，把定位结果转换为每个智能体的 `VehicleState`，并通过 `get_snapshot()` 提供 `MocapSnapshot`。GPS 经纬度需转换为以米计的局部世界坐标，UWB 位置需对齐基站坐标与实验坐标。统一时间戳并检查数据是否过期。若定位源只提供位置，需补充控制所需的速度或航向，再按实际可用数据设置状态就绪标志。在命令行装配或网页运行时接入新的状态源。见[状态源接口](swarm/application/interfaces.py)、[状态模型](swarm/domain/models.py)和[网页运行时](swarm/web_bridge/runtime.py)。

---

## 🤝 协作规范

协作者在修改或新增功能后，请同步更新 [CHANGELOG.md](CHANGELOG.md)，并在对应条目末尾署名。
