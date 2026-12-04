# 网页与真实设备接口

网页提供演示模式与真实设备模式；默认打开演示模式。左侧只保留实验工作台与未开放的
实验数据分析入口；初始位置和操作记录仍在工作台内。原有命令行入口、算法、配置模块、
ROS/UDP 驱动与控制循环不改写。

## 启动与连接

在运行现有实验的 Linux/ROS1 环境执行：

依赖已安装时，可在项目根目录运行 `bash start_web.sh --config bearing_three`，
同时启动 Vite 与 bridge，访问 <http://localhost:5173>；`--monitor-only` 限制为只读监测。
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
Vite 将 `/api` 转发到 `127.0.0.1:8765`。独立 `npm run preview` 只预览静态页面；
真实模式请使用 8765 服务或 Vite 开发代理。

只读监测使用 `python3 run_web_bridge.py --monitor-only`；服务端拒绝控制授权。
服务启动本身不初始化 ROS、不连接底盘、不发送 UDP，连接按钮仅建立 ROS 订阅。
确保已有实验控制进程退出后，再由网页持有同一组车辆的控制权；本服务的页面租约
不能识别外部 CLI 控制进程。

操作顺序：

1. 选择“真实设备”，在右侧选择当前 `configs/` 中的 Python 模块。
2. 编辑基础字段或完整 JSON，点击“校验并应用真实配置”。修改仅保存在服务内存中；
   闭环任务和参数式时间函数通过“任务运动设计”编辑。配置编辑要求先断开设备。
3. 点击“连接动捕”，等待每辆车的 pose 与 twist 均有效、持续更新且位于配置场地内。
4. 点击“授权实车控制”，再点击“启动实车实验”或执行点选/复位目标。
5. 停止、Esc、软件急停或保护触发后撤销授权；解除急停不会恢复运动，需要重新授权。

实验配置中，基础字段保持展开，其余常用参数按运行、算法/拓扑、动捕通信、底盘 PID、
位置 PID、避障、记录输出分组，默认折叠。控件直接编辑相应 JSON 字段，不覆盖同一配置
中其他控制器的 PID。可选时长、循环周期与 PID 输出限幅的空值按配置声明还原为 `None`；
非可选数值不能清空。所有改动在点击应用后才提交服务端校验。

## 对齐关系

```text
React / Three.js
  -> 本机 JSON API（配置、操作、状态轮询、页面心跳）
  -> swarm/web_bridge：生命周期、数据新鲜度、控制授权与停止保护
  -> 原有 build_swarm_planner / ControlLoop
  -> 原有 ArtificialPotentialField / GroundVehicleActuator
  -> 原有底盘控制器 / ChassisSocketDriver
  -> UDP <front_left,front_right,rear_left,rear_right>
```

真实状态来自 `/前缀/carID/pose` 与 `/前缀/carID/twist`，前缀、地址、UDP 端口、控制频率、
速度、PID、子空间矩阵、阶段边与阶段矩阵覆盖均来自所选 `ExperimentConfig`。
Bearing 的有效 Leader 按 `topology.leader_mask` 显示；`VehicleConfig.role` 只是配置标签。
车辆列表的 Leader/Follower 下拉框同步掩码和标签；新 Leader 自动添加零速度参考。
改为 Follower 时保留已有参考，以便切回 Leader；参考是否参与控制由掩码决定。
适配器允许为当前车辆增加三维固定速度参考；原有函数引用仍按配置模块校验，
不能给新 Leader 注入函数或借用其他车辆的函数引用。全部修改只应用于服务内存。
阶段显示使用 planner 返回的实际阶段，而不是前端演示模板的计时表。

JSON 保留 `{"$callable":"模块.函数"}` 引用，接收时仅允许还原该配置模块中原有的函数；
不执行 Python 字符串，不接受任意模块路径。实验名称、记录根目录不能在网页改写；
网页不能提高 Python 配置中的底盘物理速度上限。算法切换需要满足所选拓扑类型的原有校验。
修改磁盘上的 Python 模块后需要重启服务，避免运行期间替换已加载的函数与配置对象。

车辆编号可在断开设备后按现有槽位替换或交换，保留车辆数量、矩阵索引、角色与参考函数。
网页自动同步编号到草稿，再统一应用。适配器按原 Python 配置槽位还原受保护参考，
同步 Leader 字典键、子空间边、阶段边和矩阵覆盖；闭环任务仅映射 `node_id`、`source_id`、
`target_id`。任务内容通过独立白名单解析为原任务对象。编号须唯一且匹配 `[A-Za-z_][A-Za-z0-9_]*`，不接受话题路径。
每车的编号与 IP 同行显示；“自定义 IP”未勾选时自动生成地址，勾选后允许编辑。
自动规则为 `carN → 10.1.1.(80 + N)`，范围 `car1–car174`；
勾选自定义后更改编号会保留地址。Python 配置中的非标准地址默认勾选自定义。
IP 模式随浏览器草稿及导出 JSON 的 `ipModes` 字段保存，不进入 Python 配置对象；
bridge 接收最终编号和 IPv4 并继续校验，动捕订阅使用新编号，UDP 使用提交的最终 IP。
重启 bridge 后恢复 Python 文件中的编号；浏览器草稿可重新载入应用，原位置方案不自动迁移。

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
任务编辑只作用于内存副本，记录元数据会保存实际应用的任务树，不写回任务 Python 文件。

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

GET 响应与草稿继续使用 `$time_function` 结构，支持重复应用与导入/导出。
原记录器经 `asdict` 将实际参数保存为 `coefficients[i].time_function`，不需要修改记录器。
`time_source.py` 对已加载的 `configs.*` / `task_programs.*` 单参数函数进行静态语法读取，
仅将可准确表示的分段常数函数映射为时间段：数值全局常量、算术、时间平移、
`if/return`、串联区间判断及半开区间。使用原函数参数，不进行采样拟合或函数调用。
动态调用、非恒定返回值、闭上端点等无法准确表示的形式返回普通引用，不猜测实现。
可识别的引用在 GET 响应中同时包含 `$callable` 与 `$time_function`，前端直接编辑时间段。
完整 JSON 仍可保留该来源字段修改时间参数；bridge 检查来源必须与原槽位一致。
时间参数未变时保留原函数对象，改变后生成 `TimeCoefficient`；旧的纯 `$callable` 草稿兼容。
浏览器不提交 Python 源码；任意表达式、未知字段及新增模块路径均被拒绝。
网页可替换某个模态的原函数，仍不能借用其他槽位或注入新的 `$callable` 引用。
输入仅在配置应用后生效，不自动连接或启动实车，Python 文件和原命令行入口保持原样。

`runtime.telemetry` 保留原配置的记录、终端和独立绘图开关；无桌面环境可在 JSON 中将
`live_plot_enabled` 设为 `false`。实验记录继续使用现有 recorder 与 `runs/` 格式；
点选/复位记录放入 `CONFIG.name__positioning` 分组，避免混入编队实验。

## 位置任务与保护边界

点选和逐车复位使用现有 `LeaderReferenceController` 的位置 PID，再进入相同的底盘控制器与 UDP
发送链。每次仅允许当前目标车辆产生运动指令，其余车辆停车；避障过滤仅作用于当前车辆。
到达判据为 XY 误差不超过 0.03 m、速度不超过 0.05 m/s，连续保持 0.3 s；每车超时 60 s
则中止。恢复 XY，不恢复最终航向，不在实验结束后自动触发。

位置任务没有路径规划，障碍物与车间排斥是否启用以原有配置为准。地图直线为目标示意；
现有 UDP 协议没有底盘执行回执，`udpSent` 仅表示主机发送是否成功。软件急停和失联停车
需要网络与底盘仍能接收停车指令，不能替代底盘侧看门狗或硬件急停。

网页位置方案当前使用 `world` 坐标，真实方案与演示方案分开保存，不自动导入演示初始位置。
真实配置草稿与真实位置方案分别使用 `swarm-lab-real-draft:v1`、`swarm-lab-real-presets:v1`；
演示数据继续使用 `swarm-lab-ui:v1`。数据按浏览器来源地址隔离。

| 服务参数 | 默认值 | 作用 |
| --- | --- | --- |
| `--port` | 8765 | 只监听 `127.0.0.1` |
| `--config` | bearing_three | 初始 Python 配置模块 |
| `--mocap-timeout` | 0.5 s | pose、twist 分别按接收时间过期；拒绝重复/倒退时间戳 |
| `--lease-timeout` | 2.0 s | 当前控制页面心跳失联停车 |
| `--arena-limit` | 2.0 m | 地图及实车 XY 有效范围 `[-limit,+limit]` |
| `--world-frame` | world | 点选目标所使用的动捕世界坐标系 |
| `--monitor-only` | 关闭 | 启用后拒绝运动授权 |

页面每 400 ms 发送心跳，状态按请求完成后约 150 ms 再轮询；控制循环仍按 Python 配置运行。
页面隐藏/关闭时请求停止，心跳超时作为后备；动捕丢失、坐标系不一致、超出场地、UDP 发送失败
或控制异常会停车并撤销授权，数据恢复后不自动继续。多个页面仅一个持有控制租约。
接口仅服务本机实验台，包含本机 Host/Origin 校验与写操作令牌，不作为公网服务部署。

## API 与检查

| 接口 | 内容 |
| --- | --- |
| `GET /api/session` | 接口版本与本次进程的写操作令牌 |
| `GET /api/catalog` | 当前配置目录及加载错误 |
| `GET /api/config?module=...` | 所选模块的完整配置 JSON |
| `GET /api/state` | 实际刚体、有效性、拓扑阶段、任务、事件、授权与故障 |
| `POST /api/configure` | `{module, config}`：校验并应用内存副本 |
| `POST /api/command` | `{action, ...}`：connect/disconnect/arm/start/stop/estop/clear-estop/move/reset/clear-trails |
| `POST /api/heartbeat` | 控制页面心跳 |

写操作请求头为 `Content-Type: application/json`、`X-Swarm-Token`、`X-Swarm-Client`。
位置请求为 `{action:"move"或"reset", frame:"world", targets:[{vehicleId,x,y}]}`。
参数、状态或授权不满足时返回带 `error` 的 4xx；错误不会切换为模拟设备。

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
