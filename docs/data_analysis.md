# 实验记录与离线分析

[返回项目首页](../README.md) · [控制与配置参考](control_reference.md)

所有命令从仓库根目录执行，`runs/<实验名>/<运行目录>` 需替换为实际单次记录目录。
`<实验名>` 为 `CONFIG.name`，同名实验的多次运行归入同一分组；
分析工具的输入仍是包含 `trajectory.csv` 的运行目录。

Subspace 切换实验的 `subspace_edges.csv` 增加 `active` 标记，停用边的残差和
误差留空；`subspace_summary.csv` 的 RMS 只统计启用且指标有效的边。
汇总中的 `total_edges` 是候选边总数，`active_edges` 是当前拓扑启用数，
`valid_edges` 是其中可计算归一化误差的边数。两表的 `control_time_s` 为有效
控制时间，`topology_stage` 为从零开始的阶段索引；静态拓扑的阶段索引为空。
全部边停用或指标无效时，RMS 留空，静态图和误差动画均保留曲线断点。

切换实验另有 `subspace_topology.jsonl`，保存初始拓扑及实际应用的阶段变化，
事件不受 CSV 记录频率限制。`time_s` 对齐轨迹播放时间，`control_time_s` 对齐
切换时间表；动捕丢失停车期间二者可能存在差值。普通版及带场地障碍标注版
约束动画均按事件切换边、仿射辅助线和闭合区域，不对拓扑变化插值。
新记录的事件包含 `edge_matrices`，逐边 CSV 包含实际矩阵维度和 `matrix_xx` 至
`matrix_zz`。约束动画排除零矩阵边的约束线及相关闭合区域；通信边启用状态仍保持为真。
历史静态记录无需事件文件；配置包含切换时间表时，动画要求相应事件文件存在。

## 实验数据

默认每次记录会在 `runs/<实验名>/<实验名>_<时间戳>/` 下生成：

- `metadata.json`：实验配置和参数快照。
- `trajectory.csv`：车辆位置、速度、目标速度、执行器控制量、轮速指令和发送状态。
- `bearing_edges.csv`：每条有向 bearing 边的期望方向、实际方向、有效性和角误差。

Bearing 角误差定义为有向边的三维夹角误差：

```text
theta_ij = atan2(||g_ij_desired x g_ij_actual||,
                 g_ij_desired . g_ij_actual)
```

零长度实际 bearing 没有定义，会记录为无效样本，并从最大值和稳态值计算
中排除。

后处理命令：

```bash
python3 tools/postprocess.py runs/<实验名>/<运行目录>
```

默认使用每个误差序列最后 `20%` 的观测帧估计稳态误差。估计值为尾段内
有效误差的算术平均，稳态容差带默认为估计值的 `±5%`。从实验末帧向前
搜索连续处于容差带内的记录样本，该终端连续区域定义为稳态区间，其起点
即 `convergence_time_s`。缺失或无效样本会中断连续区域；若最后一帧无效
或超出容差带，则该序列不报告稳态区间。

`convergence_time_s` 是相对于本次记录首帧的收敛时刻，不是判稳计算耗时。
`duration_s` 等于实验末帧时间减去 `convergence_time_s`，表示最终连续稳态
区间覆盖的时间长度；若只有末帧落在容差带内，则样本数为 `1` 且
`duration_s=0`。

尾段比例和相对容差可通过命令行调整：

```bash
python3 tools/postprocess.py runs/<实验名>/<运行目录> \
  --steady-tail-percent 20 \
  --steady-tolerance-percent 5
```

逐边误差独立使用上述方法。全局误差只在全部观测有向边均存在且有效的
完整帧上计算：

```text
global_error = sqrt(edge_1_error^2 + ... + edge_n_error^2)
```

该二范数不除以边数，然后作为全局标量误差使用同一尾段估计和稳态区间
搜索方法。

生成产物：

- `analysis.json`（bearing 数值统一使用 `deg`）：
  - 每辆车的样本数、时长、二维路径长度、最大速度误差和发送成功率；
  - 全局二范数和每条有向边的全程最大误差；
  - 尾段稳态估计、收敛时间、稳态区间时长和样本数；
  - 稳态区间内的平均误差和 RMS；
  - 期望边数、观测帧数、完整帧数、完整帧率和最大观测间隔。
  JSON 中 `bearing_global` 位于 `bearing_edges` 之前。
- `analysis.png`：二维轨迹、全局二范数误差，以及按有向边源车辆拆分的
  bearing 误差子图。每辆具有出边的车辆对应一张子图，图内包含该车所有
  `source->target` 边；全局图显示稳态估计、容差带和最终稳态区间，不再
  绘制速度跟踪曲线。
- subspace 实验的 `analysis.png` 只包含归一化边误差 RMS 随时间变化曲线，
  纵轴为 `Normalized constraint error (RMS)`，范围固定为 0–1，无标题和图例，
  坐标轴名称和刻度字号为默认值的 3 倍，画布为 10×9 英寸，
  不绘制车辆轨迹或 bearing 面板。
- subspace 实验同时生成 `edge_error.png`：将 `subspace_edges.csv` 中所有
  无向边的 `normalized_error` 绘制在同一坐标轴，图例标识源车和目标车，
  无效样本显示为断点。纵轴范围为 0–1，时间范围沿用 `--max-time-s`。
- `trajectory.png`：独立的二维静态轨迹图，适用于 subspace 和 bearing。
  每车使用不同颜色，空心圆标记起点、叉号标记终点，坐标单位为米，x/y 等比例。
  Switch 实验存在 `subspace_topology.jsonl` 时，用实心小圆点标记各车网络切换位置，
  图例为 `Topology switch`；首次配置不添加切换点，边集合或实际矩阵变化都会添加标记。
  使用原始实测样本按时间连接，不绘制网络边；不改变 `analysis.png` 的内容。

仅生成静态轨迹图时，无需运行完整后处理：

```bash
python3 tools/plot_trajectory.py runs/<实验名>/<运行目录>
python3 tools/plot_trajectory.py runs/<实验名>/<运行目录> --max-time-s 8 --dpi 200
python3 tools/plot_trajectory.py runs/<实验名>/<运行目录> --output figures/trajectory.svg
```

该脚本只需 `trajectory.csv` 中的 `time_s`、`vehicle_id`、`x_m`、`y_m`，
不依赖误差 CSV、配置快照或 ROS。默认输出 `runs/<实验名>/<运行目录>/trajectory.png`，
`--output` 指定其他路径及 Matplotlib 支持的图像格式，`--dpi` 默认为 `160`。
`--max-time-s` 保留指定秒数及以前的样本，各车终点按截取后的最后一个样本确定；
整个区间没有样本时报错。完整后处理也生成此图，时间截取规则相同，统计仍使用完整记录。

切换点使用事件日志的 `time_s` 对齐实测轨迹，不使用可能在动捕丢失期间冻结的
`control_time_s`，也不按配置中的预设时间猜测。事件落在相邻两帧之间时，对位置做
线性插值；仅标记每车已绘制样本时间范围内的事件，不对首帧之前或末帧之后的位置外推。
`--max-time-s` 截取后也遵循这个范围。缺少事件文件时保留普通静态轨迹图。
新事件的 `edge_matrices` 用于识别边集合不变的矩阵权切换；历史事件没有该字段时，
仍按边集合变化识别切换点。

subspace 两张误差图可分别生成随时间逐步展开的 GIF：

```bash
python3 tools/plot_error_animation.py runs/<实验名>/<运行目录> --fps 20
```

输出 `analysis.gif`（整体 RMS）和 `edge_error.gif`（逐边误差），读取与
后处理相同的 `subspace_summary.csv`、`subspace_edges.csv`，沿用静态图的
曲线样式、有效性规则及 0–1 纵轴。超出纵轴范围的值沿用静态图的裁剪显示。
两张动画从实验 `time_s=0` 开始，`--fps` 默认为 `20`，支持 `(0, 50]`。
曲线沿相邻有效样本的线段连续展开，逐边无效数据断点保留；提高帧率不改变
实验播放速度，也不增加测量数据。GIF 时间精度为 10 ms，按绝对时间取整
避免累计漂移；帧间隔至少 20 ms，末帧停留 20 ms 后循环播放。
播放一轮时长与实验末时间相差不超过 25 ms（播放器自身计时误差除外）。
`--output-directory` 指定输出目录，`--dpi` 默认 `160`；
`--max-time-s` 仅保留指定时刻及以前的数据，与后处理截取方式一致。

全流程 bearing 统计只保留最大值；mean 和 RMS 仅用于最终稳态区间。
后处理不再生成 P95、固定末尾窗口或旧的固定阈值保持时间指标。

逐车生成独立速度和航向跟踪图：

```bash
python3 tools/plot_speed_tracking.py runs/<实验名>/<运行目录>
```

默认分别在 `runs/<实验名>/<运行目录>/speed_tracking/` 和
`runs/<实验名>/<运行目录>/angle_tracking/` 下生成 `car1.png`、`car2.png` 等文件。
速度图绘制对应车辆的 `target_speed_mps` 和 `measured_speed_mps`；航向图
将 `target_heading_rad` 和动捕 `yaw_rad` 直接换算为度，不展开 `-π` 到
`π` 边界处的跳变。不同车辆不会画在同一个 Figure 中，速度与航向也使用
不同 Figure。可通过
`--output-directory <目录>` 指定速度图目录，
`--angle-output-directory <目录>` 指定航向图目录，通过 `--dpi <整数>`
调整图片分辨率。

约束边 GIF（从 `trajectory.csv` 和 `metadata.json` 读取实际位置及实验拓扑）：

```bash
python3 tools/plot_constraint_animation.py runs/<实验名>/<运行目录> --fps 20
```

默认生成横向紧凑布局的 `trajectory_constraints.gif`，标题按构型或约束内容
生成，副标题为 `Measured robot positions`；节点以 `Robot N` 标注，时间保留
一位小数，坐标范围在整段动画中固定。
线性子空间约束使用实线连接节点；仿射约束 `A(r-b)=0` 在 `A b` 非零时，
绘制两条经过当前两节点、沿 `ker(A)` 方向的平行实线，不直接连接两节点。实线随节点移动，
表示自由运动方向，约束尚未满足时两线间距是当前实测间距。自由方向另用
双向箭头和 `Relative motion along x/y` 直接标注。两条平行线之间使用带方向
箭头的紫色虚线表示实测有符号偏移；画面右上角分别显示固定的
`Target x/y-offset` 与逐帧更新的 `Measured x/y-offset`。目标值取自实验配置，
实测值按 source 到 target 的目标法向计算，因此会保留正负号。
按拓扑中的无弦闭合环淡色填充内部区域；不补充缺失边，也不填充开放链。
带对角约束边的四边形按闭合三角形填色，重叠填色保持统一透明度。
支持二维 `subspace` 与 bearing 拓扑；仿射平行线表示要求自由空间为一维，
不支持三维记录或自由空间为零维的仿射约束。
`--output <文件.gif>` 指定输出，`--dpi` 默认 `180`，
画面不使用底部图例，约束含义由线旁标注和右上角数值说明。`--fps` 默认为
`20`，支持 `(0, 50]`，对相邻实测位置做线性插值；改变帧率
只影响画面更新频率，实验仍按原速播放。原 `plot_trajectory_animation.py`
也采用此规则。两个轨迹脚本的 GIF 与误差 GIF 共用时间轴和逐帧编码器，
相同数据起止时刻和帧率下保持同步；GIF 时间精度和末帧停留规则同上。
`--axis-max <数值>` 可将 x、y 坐标轴上限同时固定到指定值；例如 seven
实验使用 `--axis-max 2.5`。仿射自由方向的双向箭头及文字位于目标节点外侧
的方向延长线上，并按方向旋转，避免遮挡机器人节点。
若构型较密，可用 `--hide-free-direction-label` 隐藏自由方向文字，同时保留
双向箭头；seven 实验采用该选项避免文字遮挡节点。
`--obstacle-rectangle XMIN YMIN XMAX YMAX` 添加一个固定浅色障碍物方块，
该参数可重复传入；障碍物参与固定坐标范围计算，但不改变实验数据。
seven 实车画面中的单个障碍物来自原四角测量点的外接矩形，使用
`--obstacle-rectangle 0.534 -0.185 0.874 0.4407`。

## 普通轨迹动画与障碍物标注

```bash
python3 tools/plot_trajectory_animation.py runs/<实验名>/<运行目录> --fps 20
python3 tools/plot_constraint_animation_obstacle.py runs/<实验名>/<运行目录> --fps 20
```

普通轨迹动画默认尝试用 FFmpeg 输出 `trajectory_animation.mp4`；
编码失败时自动回退为同名 GIF。通过 `--output runs/<实验名>/<运行目录>/trajectory_animation.gif` 可生成 GIF。
普通轨迹动画默认不填充车辆围成的区域；仅在显式传入
`--obstacle-rectangle XMIN YMIN XMAX YMAX` 时绘制固定矩形障碍标注。
`plot_constraint_animation_obstacle.py` 是带固定场地图形的展示脚本，
其图形用于离线标注，不参与实车控制或配置中的避障计算。
各工具的完整选项通过 `python3 tools/<脚本名>.py --help` 查看。


## 通用科研绘图

从 `swarm_lab/` 执行，`RUN` 指向含 `metadata.json` 和 `trajectory.csv` 的历史运行，
或含 `manifest.json` 和对应位姿 CSV 的动捕运行。

```bash
RUN="runs/<实验名>/<运行目录>"
python3 -m tools.scientific_plots.trajectory "$RUN" --agents car1 car3 --start-s 0 --end-s 5 --format pdf
python3 -m tools.scientific_plots.trajectory_gif "$RUN" --speed 2 --fps 20 --trail-s 3
python3 -m tools.scientific_plots.state "$RUN" --at-s 2.5 --output figures/state_2_5.svg
```

- 通用选项包括 `--agents`、`--frame`、`--start-s`、`--end-s`、`--title`、`--xlabel`、
  `--ylabel`、`--dpi`、`--figsize`、`--xlim`、`--ylim`、`--no-legend` 和 `--no-grid`。
  多坐标系记录需要指定 `--frame`，未标注坐标系用空字符串。
- 静态图支持 PNG、PDF 和 SVG，默认 PNG、300 DPI。GIF 默认 20 fps、120 DPI。
  可以用 `--format` 或输出后缀选择格式。相对输出路径以单次记录目录为基准，默认存到 `figures/`。
- 状态图的 `--at-s` 默认为所选区间的起点。指定已知收敛时刻即可绘制该时刻的状态。
  「允许的采样时间差」默认是记录采样间隔的三倍，可用 `--max-age-s` 调整。
  状态图取目标时刻及之前的最近位姿，时间差超过此值时标为缺测。
  轨迹图会在相邻采样的时间差超过此值时断开，动画同时应用这两条规则。
- 数据分析的「绘图」板块可选智能体、时间范围和格式。状态图可以取回放游标，生成后可预览 PNG、SVG、GIF
  并下载文件。PDF 可直接下载。网页 GIF 每次最多 600 帧。
- 历史记录含相应误差数据时，「绘图」还提供 Bearing 误差与稳态分析、Subspace 全局约束误差 RMS
  和逐边约束误差。三项均支持自定义标题、轴名称、轴范围、时间范围和网格线，并可导出 PNG、PDF、SVG 和 GIF。
  Bearing 的轴范围应用于误差图，轨迹图可单独命名坐标轴。起止时间截取绘图数据，稳态统计使用完整记录。
  GIF 可调整播放速度和帧率，生成的文件可在页面预览和下载。
- 「绘图细节」可显示或隐藏图例，静态图和 GIF 均适用。全局 RMS 默认隐藏图例，逐边误差和 Bearing 默认显示。
- Web 根据历史记录里实际存在且含数据行的误差表提供图表选项。Bearing 读取 `bearing_edges.csv`，
  Subspace 的全局 RMS 和逐边图分别读取 `subspace_summary.csv` 与 `subspace_edges.csv`。
  仅含位姿的动捕记录可使用通用轨迹和状态图。
- 自定义标题和轴标签使用 Matplotlib 的字体配置，中文标签需要可用的中文字体。
- 若绘图请求返回 HTTP 404，请重启 Swarm Lab，确保网页与提供 `/api/plot` 的 Web Bridge 同时更新。
