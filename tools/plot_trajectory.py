#!/usr/bin/env python3
# 功能：绘制各车完整的二维实测轨迹，按车辆区分颜色，并标记起点、终点和网络切换位置。
# 输入：RUN_DIR/trajectory.csv，包含 time_s、vehicle_id、x_m、y_m 列。
#       存在 subspace_topology.jsonl 时，读取实际拓扑/矩阵权切换时间，不标记初始配置。
# 使用：在 swarm_lab/ 下执行，RUN_DIR 替换为实际实验记录目录。
#   python3 tools/plot_trajectory.py RUN_DIR
#   python3 tools/plot_trajectory.py RUN_DIR --max-time-s 8 --dpi 200
#   python3 tools/plot_trajectory.py RUN_DIR --output figures/trajectory.svg
# 参数：--output 指定静态图路径，默认 RUN_DIR/trajectory.png；--dpi 为正整数，默认 160；
#       --max-time-s 只保留指定秒数及以前的实测样本；--help 查看完整参数。
# 输出：独立轨迹图，x/y 坐标使用相同比例，单位为米；支持 PNG、SVG 等 Matplotlib 格式。
#       适用于 subspace 和 bearing 记录，不需要误差 CSV、metadata.json 或 ROS。
# 标记：空心圆为起点、叉号为终点、实心小圆点为网络切换点；帧间切换按相邻位置线性插值。
#       仅标记各车已绘制时间范围内的切换，不外推位置；没有事件文件时只绘制普通轨迹。
"""Save XY trajectories with endpoint and recorded topology-switch markers."""

from __future__ import annotations

import argparse
from bisect import bisect_right
import json
from math import isfinite
from pathlib import Path
from typing import Optional

if __package__:
    from .plot_trajectory_animation import _read_vehicle_samples
    from .topology_playback import event_edge_matrices
else:
    from plot_trajectory_animation import _read_vehicle_samples
    from topology_playback import event_edge_matrices


def _positive_int(value: str) -> int:
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("value must be positive")
    return number


def _read_switch_times(run_directory: Path):
    """Return times of changed graphs or matrix weights, excluding initialization."""
    path = run_directory / "subspace_topology.jsonl"
    if not path.is_file():
        return []
    switches, previous_time, previous_state = [], None, None
    with path.open(encoding="utf-8") as source:
        for line in source:
            record = json.loads(line)
            time_s = float(record["time_s"])
            if (not isfinite(time_s) or time_s < 0
                    or (previous_time is not None and time_s < previous_time)):
                raise ValueError("topology event times must be finite and nondecreasing")
            if previous_time is None and time_s != 0:
                raise ValueError("topology events must begin at time zero")
            pairs = []
            for pair in record["active_edges"]:
                if (not isinstance(pair, list) or len(pair) != 2
                        or not all(isinstance(name, str) for name in pair) or pair[0] == pair[1]):
                    raise ValueError("topology event edges must contain two distinct vehicle IDs")
                pairs.append(frozenset(pair))
            edges = frozenset(pairs)
            if len(edges) != len(pairs):
                raise ValueError("duplicate undirected edge in topology event")
            matrices = event_edge_matrices(record)
            weights = (None if matrices is None else frozenset(matrices.items()))
            state = (edges, weights)
            if previous_state is not None and state != previous_state:
                switches.append(time_s)
            previous_time, previous_state = time_s, state
    if previous_time is None:
        raise ValueError("topology event file contains no events")
    return switches


def _switch_positions(samples, switch_times):
    """Interpolate switch positions only inside the displayed sample interval."""
    times = [sample[0] for sample in samples]
    points = []
    for time_s in switch_times:
        if time_s < times[0] or time_s > times[-1]:
            continue
        index = bisect_right(times, time_s) - 1
        start, x, y = samples[index]
        if index + 1 < len(samples):
            end, next_x, next_y = samples[index + 1]
            fraction = (time_s - start) / (end - start)
            x += fraction * (next_x - x)
            y += fraction * (next_y - y)
        points.append((x, y))
    return points


def plot_trajectory(
    run_directory: Path,
    output_path: Optional[Path] = None,
    dpi: int = 160,
    max_time_s: Optional[float] = None,
) -> Path:
    """Draw recorded samples in time order without reconstructing graph edges."""
    if not isfinite(dpi) or dpi <= 0:
        raise ValueError("dpi must be positive and finite")
    if max_time_s is not None and (not isfinite(max_time_s) or max_time_s < 0):
        raise ValueError("max_time_s must be nonnegative and finite")
    run_directory = run_directory.resolve()
    vehicles = _read_vehicle_samples(run_directory / "trajectory.csv")
    selected = {}
    for vehicle_id, samples in sorted(vehicles.items()):
        if any(not all(isfinite(value) for value in sample) or sample[0] < 0
               for sample in samples):
            raise ValueError("trajectory times and positions must be finite; times must be nonnegative")
        retained = [sample for sample in samples if max_time_s is None or sample[0] <= max_time_s]
        if retained:
            selected[vehicle_id] = retained
    if not selected:
        raise ValueError("trajectory.csv contains no samples in the selected time range")
    switch_times = _read_switch_times(run_directory)
    destination = (output_path or run_directory / "trajectory.png").resolve()
    destination.parent.mkdir(parents=True, exist_ok=True)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    figure, axis = plt.subplots(figsize=(8, 6))
    try:
        lines = []
        switches_drawn = False
        for vehicle_id, samples in selected.items():
            xs, ys = [sample[1] for sample in samples], [sample[2] for sample in samples]
            line, = axis.plot(xs, ys, linewidth=1.8, label=vehicle_id)
            color = line.get_color()
            axis.scatter([xs[0]], [ys[0]], s=60, marker="o", facecolors="none",
                         edgecolors=color, linewidths=1.5, zorder=3)
            axis.scatter([xs[-1]], [ys[-1]], s=65, marker="x", color=color,
                         linewidths=1.8, zorder=4)
            switches = _switch_positions(samples, switch_times)
            if switches:
                points = axis.scatter(
                    [point[0] for point in switches], [point[1] for point in switches],
                    s=20, marker="o", color=color, linewidths=0, zorder=3.5,
                )
                points.set_gid("topology-switch-" + vehicle_id)
                switches_drawn = True
            lines.append(line)
        # Endpoint legend entries describe markers shared by all vehicle colors.
        markers = [
            Line2D([], [], color="black", marker="o", markerfacecolor="none",
                   linestyle="None", label="Start"),
            Line2D([], [], color="black", marker="x", linestyle="None", label="End"),
        ]
        if switches_drawn:
            markers.append(Line2D([], [], color="black", marker="o", markersize=4.5,
                                  markeredgewidth=0, linestyle="None", label="Topology switch"))
        axis.set_title("2D vehicle trajectories")
        axis.set_xlabel("x (m)")
        axis.set_ylabel("y (m)")
        axis.set_aspect("equal", adjustable="datalim")
        axis.grid(True, linestyle="--", alpha=0.4)
        axis.legend(handles=lines + markers, loc="best")
        figure.tight_layout()
        figure.savefig(str(destination), dpi=dpi)
    finally:
        plt.close(figure)
    return destination


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path, help="directory containing trajectory.csv")
    parser.add_argument("--output", type=Path, help="image path; default: <run_directory>/trajectory.png")
    parser.add_argument("--dpi", type=_positive_int, default=160, help="image resolution; default: 160")
    parser.add_argument("--max-time-s", type=float, help="include samples at or before this time")
    args = parser.parse_args()
    print("trajectory plot |", plot_trajectory(args.run_directory, args.output, args.dpi, args.max_time_s))


if __name__ == "__main__":
    main()
