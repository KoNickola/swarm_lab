# 网页与真实实验接口

工作台默认进入纯数值仿真。纯数值仿真、平台仿真和真实实验共用已应用的 `ExperimentConfig`、规划器、控制循环和避障过滤。切换模式时停止运动并释放控制权，保留内存中的实验配置。

## 启动与连接

仿真实验只需 Python 与前端依赖。真实实验使用发布端对应的 ROS 版本，环境设置见下节。

依赖已安装时，可在项目根目录运行 `bash start_web.sh --config bearing_three`，
同时启动 Vite 与 bridge，访问 <http://localhost:5173>。
脚本继承当前终端的 ROS 环境，固定使用 5173/8765，端口占用时报错。
按 `Ctrl+C` 或任一服务退出时统一清理两个进程组，不自动连接设备或启动实验。
以下为保留的独立后端启动方式：

```bash
cd /home/konick/semi-rigid/swarm_lab
source /opt/ros/noetic/setup.bash
# 使用现有 ROS_MASTER_URI、ROS_IP/ROS_HOSTNAME 及 VRPN 配置。
# 若 Master 在其他主机，先将 ROS_MASTER_URI 设置为实际地址。
python3 run_web_bridge.py --config bearing_three
```

前端已构建时打开 <http://127.0.0.1:8765>。尚未构建则在另一终端执行：

```bash
cd /home/konick/semi-rigid/swarm_lab/web
bash scripts/npm.sh run build
```

开发时可另开 `bash scripts/npm.sh run dev`，访问 <http://localhost:5173>，
Vite 将 `/api` 转发到 `127.0.0.1:8765`。仿真和真实实验都需要运行 bridge。

服务启动本身不初始化 ROS、不连接底盘、不发送 UDP，连接按钮仅建立 ROS 订阅。
确保已有实验控制进程退出后，再由网页持有同一组车辆的控制权；本服务的页面租约
不能识别外部 CLI 控制进程。

### ROS 环境与动捕

使用单一 ROS 环境时，可在加载相应环境的终端运行 `bash start_web.sh`，随后在网页「动捕连接」中选择版本。若同一工作台需要切换两套 ROS 安装，可在启动前设置两个环境脚本路径：

```bash
export SWARM_LAB_ROS1_SETUP=/opt/ros/noetic/setup.bash
export SWARM_LAB_ROS2_SETUP=/opt/ros/humble/setup.bash
bash start_web.sh
```

以上路径以 Noetic 和 Humble 为例，请替换为本机的实际安装路径。所选版本有对应环境脚本时，服务会在独立进程中加载该脚本并运行其 Python，使两套消息包可以在各自环境中加载；只需启动一次工作台。ROS 1 继承 `ROS_MASTER_URI`，ROS 2 继承 `ROS_DOMAIN_ID`，均由实验环境提供发布端。

动捕卡片管理 ROS 版本与首选话题前缀，修改连接参数前先断开动捕。连接后约每秒扫描 ROS 中已发布的话题，发现所有命名空间中符合 `<prefix>/<id>/pose` 且类型为 `PoseStamped` 的刚体，匹配时一并订阅相邻的 `twist`。首选前缀下的刚体以短编号匹配实验车辆，其他命名空间保留路径以区分同名对象。

左侧刚体列表随发布者增减更新。勾选只筛选空间视图，图上仅显示位姿新鲜且坐标系匹配的刚体。「套用实验车辆」根据已应用的 Python 配置勾选，「显示全部」也会显示之后新发现的刚体。只发布位姿的对象可以观察；实车控制仍要求实验车辆的位姿和速度均有效。外部控制程序运行时，连接动捕即可观察，只有启动或执行位置任务才会接管车辆。

工作台订阅 `<prefix>/<id>/pose`（ROS 2 使用 `geometry_msgs/msg/PoseStamped`）和 `<prefix>/<id>/twist`（ROS 2 使用 `geometry_msgs/msg/TwistStamped`）。默认前缀为 `/vrpn_client_node`。两个话题需要持续更新、带有效时间戳并使用同一坐标系。ROS 2 订阅使用传感器 QoS。确认发布端处于相同的 `ROS_DOMAIN_ID` 后，可用 `ros2 topic list -t` 以及 `ros2 topic info -v <话题>` 核对。

### 网页操作顺序

1. 在右侧选择当前 `configs/` 中的 Python 模块。
2. 编辑基础字段或完整 JSON，点击“校验并应用实验配置”。修改仅保存在服务内存中；
   闭环任务和参数式时间函数通过“任务运动设计”编辑。应用前须停止实验并解除急停。
3. 仿真实验可直接启动。运行真实实验时，先切换模式并点击“连接动捕”，等待每辆车的 pose 与 twist 均有效、持续更新且位于配置场地内。
4. 在右侧「实验设置」点击「启动真实实验」开始编队。点选移动和复位只控制本次目标车辆。
5. 在同一区域停止或急停。任务运行期间即使收起设置，也可从右下角执行区直接操作。停止、Esc、软件急停或保护触发后释放控制权。解除急停后可手动启动新任务。

实验配置中，基础字段保持展开，其余常用参数按运行、算法/拓扑、动捕通信、底盘 PID、
位置 PID、避障、记录输出分组，默认折叠。控件直接编辑相应 JSON 字段，不覆盖同一配置
中其他控制器的 PID。可选时长、循环周期与 PID 输出限幅的空值按配置声明还原为 `None`；
非可选数值不能清空。点击应用或保存时会提交服务端校验。

## 对齐关系

```text
React / Three.js
  -> 本机 JSON API（配置、操作、状态轮询、页面心跳）
  -> swarm/web_bridge：生命周期、数据新鲜度、控制租约与停止保护
  -> 原有 build_swarm_planner / ControlLoop
  -> 原有 ArtificialPotentialField / GroundVehicleActuator
  -> 原有底盘控制器
      纯数值仿真 -> 平面速度直接积分 -> 位姿、速度反馈
      平台仿真 -> 虚拟底盘积分 -> 位姿、速度反馈
      真实实验 -> UDP <front_left,front_right,rear_left,rear_right> -> ROS 动捕反馈
```

真实实验状态来自 `/前缀/carID/pose` 与 `/前缀/carID/twist`，前缀、地址、UDP 端口、控制频率、
速度、PID、子空间矩阵、阶段边与阶段矩阵覆盖均来自所选 `ExperimentConfig`。
Bearing 的有效 Leader 按 `topology.leader_mask` 显示；`VehicleConfig.role` 只是配置标签。
车辆列表的 Leader/Follower 下拉框同步掩码和标签；新 Leader 自动添加零速度参考。
改为 Follower 时保留已有参考，以便切回 Leader；参考是否参与控制由掩码决定。
适配器允许为当前车辆增加三维固定速度参考；原有函数引用仍按配置模块校验，
不能给新 Leader 注入函数或借用其他车辆的函数引用。「校验并应用实验配置」更新服务内存。「保存至 Python 文件」将校验后的改动写入所选配置文件末尾的网页配置段，保留原始定义和注释。
阶段显示使用规划器返回的实际阶段。

JSON 保留 `{"$callable":"模块.函数"}` 引用，接收时仅允许还原该配置模块中原有的函数；
不执行 Python 字符串，不接受任意模块路径。实验名称、记录根目录不能在网页改写；
网页不能提高 Python 配置中的底盘物理速度上限。算法切换需要满足所选拓扑类型的原有校验。
手动修改 Python 模块后请重启服务，以加载磁盘上的配置和函数定义。

车辆编号可在停止实车控制后按现有槽位替换或交换，保留车辆数量、矩阵索引、角色与参考函数。
网页自动将编号同步到编辑区，可统一保存或应用。适配器按原 Python 配置槽位还原受保护参考，
同步 Leader 字典键、子空间边、阶段边和矩阵覆盖；闭环任务仅映射 `node_id`、`source_id`、
`target_id`。任务内容通过独立白名单解析为原任务对象。编号须唯一且匹配 `[A-Za-z_][A-Za-z0-9_]*`，不接受话题路径。
每车的编号与 IP 同行显示；“自定义 IP”未勾选时自动生成地址，勾选后允许编辑。
自动规则为 `carN → 10.1.1.(80 + N)`，范围 `car1–car174`；
勾选自定义后更改编号会保留地址。Python 配置中的非标准地址默认勾选自定义。
导出 JSON 的 `ipModes` 字段保留 IP 模式，Python 配置只保存最终地址；
bridge 接收最终编号和 IPv4 并继续校验，动捕订阅使用新编号，UDP 使用提交的最终 IP。
重启 bridge 后读取 Python 文件中已保存的编号。原位置方案仍按原车组匹配。

### 声明式任务配置

`subspace_control.task_feedback` 可设为 `null` 或任务对象，包含 `program`、
`mode_speed_limit`、`mode_acceleration_limit`、`regularization`。
`task_configuration.py` 仅允许原有九种 `kind`：`sequence`、`parallel`、`delay`、`hold`、
`release`、`node_position`、`relative_position`、`edge_length`、`projected_distance`。
节点按 `swarm.domain.tasks` 的 dataclass 字段还原，拒绝未知字段、错误类型和代码引用；
程序最多 256 节点、16 层嵌套。完成解析后，继续调用原 `ExperimentConfig.validate()` 和
planner 工厂，检查目标维度、车辆、并行语义、模态零空间和阶段约束。

启用闭环时将 `coefficients` 清空；关闭闭环时使用系数输入，两者不能同时生效。
清空系数不会改变 Python 模块中的时间函数；原 `$callable` 引用仍需与所选模块一致。
任务树和其他网页参数一起保存至所选实验配置文件。记录元数据保存实际应用的任务树。

### 声明式时间函数

`subspace_control.coefficients` 每项可为有限数、原槽位的 `$callable`，或
`{"$time_function": {...}}`。`time_configuration.py` 解析白名单参数并创建可调用
`TimeCoefficient`，原 planner 仍调用 `coefficient(time_s)`，不改变算法或控制时钟。
支持以下两种规格：

```json
{
  "$time_function": {
    "kind": "segments",
    "repeat_s": null,
    "segments": [
      {"start_s": 5, "end_s": 8, "value": 0.1, "ramp_s": 0.25, "curve": "cosine"},
      {"start_s": 9, "end_s": 12, "value": -0.1, "ramp_s": 0.25, "curve": "linear"}
    ]
  }
}
```

`segments` 最多 128 段，按时间排序且不重叠，区间 `[start_s,end_s)`，间隙返回零。
不循环的最后一段允许 `end_s: null`，表示从开始时刻持续运行；有无限末段时禁止循环。
`ramp_s` 为每端的渐变时长，不超过该段的一半；曲线为 `step`、`linear` 或 `cosine`。
阶跃时 `ramp_s = 0`；线性和余弦在入口从零升至 `value`，出口降至零，无限末段只有入口渐变。
`repeat_s` 留空只执行一次；循环时不得短于最后一段结束时间，并使用 `t % repeat_s`。

```json
{
  "$time_function": {
    "kind": "sine", "start_s": 5, "end_s": null,
    "offset": 0, "amplitude": 0.1, "period_s": 4, "phase_rad": 0
  }
}
```

正弦在活动区间内计算 `offset + amplitude * sin(2π*(t-start_s)/period_s + phase_rad)`；
`end_s = null` 表示持续运行。两种函数均以实验有效控制秒计时，活动区间外返回零，
系数最终仍经过原模态叠加与控制限幅。参数不会自动沿用闭环任务的加速度限制。

GET 响应与导出 JSON继续使用 `$time_function` 结构，支持重复应用与导入/导出。
原记录器经 `asdict` 将实际参数保存为 `coefficients[i].time_function`，不需要修改记录器。
`time_source.py` 对已加载的 `configs.*` / `task_programs.*` 单参数函数进行静态语法读取，
仅将可准确表示的分段常数函数映射为时间段：数值全局常量、算术、时间平移、
`if/return`、串联区间判断及半开区间。使用原函数参数，不进行采样拟合或函数调用。
动态调用、非恒定返回值、闭上端点等无法准确表示的形式返回普通引用，不猜测实现。
可识别的引用在 GET 响应中同时包含 `$callable` 与 `$time_function`，前端直接编辑时间段。
完整 JSON 仍可保留该来源字段修改时间参数；bridge 检查来源必须与原槽位一致。
时间参数未变时保留原函数对象，改变后生成 `TimeCoefficient`；旧的纯 `$callable` JSON 配置兼容。
浏览器不提交 Python 源码；任意表达式、未知字段及新增模块路径均被拒绝。
网页可替换某个模态的原函数，仍不能借用其他槽位或注入新的 `$callable` 引用。
输入仅在配置应用后生效，不自动连接或启动实车，Python 文件和原命令行入口保持原样。

`runtime.telemetry` 保留原配置的记录、终端和独立绘图开关；无桌面环境可在 JSON 中将
`live_plot_enabled` 设为 `false`。真实实验启用遥测保存时，点选和复位记录写入 `CONFIG.name__positioning` 分组。

### 纯数值仿真

`numerical` 模式将智能体建模为平面单积分器。编队实验默认不限时，`runtime.duration_s` 仅在平台仿真和真实实验中生效。每周期使用同一份快照计算所有智能体的速度，按 `p[k+1] = p[k] + v[k] Δt` 更新位置。速度反馈等于该周期最终指令，航向保持不变。编队、点选移动与复位默认不应用 `runtime.command_speed_limit_mps`，保留避障、领航输入和算法内部约束，执行时跳过底盘 PID、轮指令换算和轮速响应。

### 平台仿真（地面车底盘）

仿真按配置顺序将车辆放在半径为 `min(0.6 m, 较短轴的半边长 / 2)` 的圆上，从负 X 轴逆时针排列，初始航向为零。进入仿真或在仿真中应用配置时初始化位姿。底盘按真实 UDP 的取整方式处理四个轮指令，并使用配置中的轮指令量程、速度上限及差速轮距换算。固定 0.08 s 的一阶轮速响应供运动学积分使用。每个周期将结果作为下一周期的平面位姿与速度反馈。模型包含差速、投影差速和麦克纳姆轮三种控制器对应的运动关系，未建模摩擦、车辆碰撞、动捕噪声和网络时延。两种仿真均隐藏场地边界，车辆和目标无场地范围限制，继续执行避障过滤、反馈有效性检查、时长和页面心跳停车。

网页仿真的编队和位置任务均关闭自动遥测保存。手动录制使用与动捕相同的位姿 CSV 和 `manifest.json`，通过 `streams[].source` 标记为 `simulation` 或 `numerical`。默认目录为启动配置的 `runtime.telemetry.record_root/web_mocap`。保存路径可使用 `--recording-dir` 预设，或在网页中选择「自定义目录」后填写本机绝对路径。自定义目录索引保存在默认录制目录下的 `.destinations` 中，数据分析会读取这些目录。已有的仿真遥测轨迹仍可从数据分析打开。

## 位置任务与保护边界

点选移动和初始位置复位使用现有 `LeaderReferenceController` 的 XY 位置 PID 和底盘控制器。
点选移动驱动所选车辆并沿用实验的避障配置。复位同时驱动所有目标车辆，复用人工势场过滤器并启用车间排斥。
复位保留已启用的静态避障及现有车辆半径、影响距离等参数。若车间排斥增益为零，复位使用默认增益。

到达判据为 XY 误差不超过 0.05 m、平面速度不超过 0.05 m/s，连续保持 0.3 s。
复位在整组车辆均满足到达条件时结束，整组超时 60 s 后停车。点选移动每个目标的超时为 60 s。
两种任务均暂停地图轨迹绘制和独立实时轨迹图，保留地图车辆位置、任务状态及已启用的记录。
复位只恢复 XY，须主动触发。

人工势场提供局部避障。目标或路径过近时可能无法收敛，地图直线仅示意目标。
现有 UDP 协议没有底盘执行回执，`udpSent` 仅表示主机发送是否成功。软件急停和失联停车
需要网络与底盘仍能接收停车指令，不能替代底盘侧看门狗或硬件急停。

三种模式按车辆编号和 `--world-frame` 匹配初始位置方案。实车复位显示方案中与当前就绪车辆的交集及跳过的车辆。位置方案保存到 `swarm-lab-position-presets:v1`。首次读取时可载入既有实车位置和用户采集过的浏览器位置。数据按浏览器来源地址隔离。

| 服务参数 | 默认值 | 作用 |
| --- | --- | --- |
| `--port` | 8765 | 只监听 `127.0.0.1` |
| `--config` | bearing_three | 初始 Python 配置模块 |
| `--mocap-timeout` | 0.5 s | pose、twist 分别按接收时间过期；拒绝重复/倒退时间戳 |
| `--lease-timeout` | 2.0 s | 当前控制页面心跳失联停车 |
| `--arena-limit` | X ±2.5 m、Y ±2 m | 指定后将两轴的半边长设为同一值，用于地图显示、实车目标校验与实车越界检查 |
| `--world-frame` | world | 仿真反馈、动捕位置任务及点选目标使用的世界坐标系 |

页面每 400 ms 发送心跳，状态按请求完成后约 150 ms 再轮询；控制循环仍按 Python 配置运行。
页面隐藏/关闭时请求停止，心跳超时作为后备；动捕丢失、坐标系不一致、超出场地、UDP 发送失败
或控制异常会停车并释放控制权，数据恢复后不自动继续。多个页面仅一个持有控制租约。
接口仅服务本机实验台，包含本机 Host/Origin 校验与写操作令牌，不作为公网服务部署。

## API 与检查

| 接口 | 内容 |
| --- | --- |
| `GET /api/session` | 接口版本与本次进程的写操作令牌 |
| `GET /api/catalog` | 当前配置目录及加载错误 |
| `GET /api/config?module=...` | 所选模块的完整配置 JSON |
| `GET /api/state` | 当前实验模式（`experimentMode`）及刚体状态、拓扑阶段、任务、事件、控制租约与故障 |
| `POST /api/configure` | `{module, config}`：校验并应用内存副本 |
| `POST /api/config/save` | `{module, config}`：校验并保存至所选 Python 配置文件 |
| `POST /api/command` | `{action, ...}`：switch-experiment/connect/disconnect/start/stop/estop/clear-estop/move/reset/clear-trails |
| `POST /api/heartbeat` | 控制页面心跳 |

动捕自动发现请求使用 `{action:"connect", rosVersion, topicPrefix, discover:true}`。状态中的 `bodies` 是实验参与者，`mocap.bodies` 是实时发现的观测列表。
写操作需发送 `Content-Type: application/json`、`X-Swarm-Token`、`X-Swarm-Client` 和 `X-Swarm-Mode`。最后一项为当前模式 `simulation`、`numerical` 或 `real`，旧请求省略时按 `real` 校验。切换请求使用 `{action:"switch-experiment", mode:"simulation"、"numerical"或"real"}`，请求头仍为切换前的模式。
位置请求为 `{action:"move"或"reset", frame:"<world-frame>", targets:[{vehicleId,x,y}]}`。启动与位置请求会为当前任务建立控制租约。可附带 `positioningVehicles: {车辆ID: {model, settings}}` 指定本次任务的独立型号与连接参数，适用于实车待机时。当前型号 `m5stack` 接收 `settings.address`，调用已有 UDP 单车控制器。旧请求的 `positioningAddresses` 继续按 M5stack 处理。未指定的车辆沿用已应用配置中的地址。位置任务只检查目标车辆反馈，并沿用当前的底盘、通信、PID 与场地设置。正式编队实验仍需全部配置车辆就绪。
参数或运行条件不满足时返回带 `error` 的 4xx。

```bash
# 新增适配器检查，使用内存动捕和底盘替身，无实车下发。
python3 -m unittest discover -s tests -p test_web_bridge.py -v
python3 -m unittest discover -s tests -p 'test_web_config*.py' -v
python3 -m unittest discover -s tests -p test_web_time_source.py -v
# 一键启动检查需要项目内 Node.js 与依赖、空闲的 5173/8765 端口。
python3 -m unittest discover -s tests -p test_web_launcher.py -v
cd web
bash scripts/npm.sh test
bash scripts/npm.sh run test:browser
bash scripts/npm.sh run build
```

浏览器真实模式回归使用接口替身，配置数据从当前 Python 模块读取。
初次检查时 `http://localhost:11311` 拒绝连接，已验证只读服务的真实错误反馈。
随后已启动 ROS Master，目前不在动捕环境；尚未验证实际动捕数据、底盘接收、运动精度或实车停车效果。
