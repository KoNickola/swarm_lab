"""Shared command-line options, pose selection, and figure exports."""

import argparse
from bisect import bisect_left, bisect_right
from dataclasses import dataclass
from math import ceil, degrees, isfinite
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.colors import TABLEAU_COLORS
from matplotlib.figure import Figure

from tools.animation_frames import animation_timing, save_timed_gif

STATIC_FORMATS = ("png", "pdf", "svg")
TITLES = {"trajectory": "Agent trajectories", "trajectory_gif": "Agent trajectories",
          "state": "Agent state at {time:.3f} s"}


@dataclass
class PlotOptions:
    agents: tuple = ()
    frame: str = None
    start_s: float = None
    end_s: float = None
    at_s: float = None
    max_age_s: float = None
    title: str = None
    xlabel: str = "X (m)"
    ylabel: str = "Y (m)"
    dpi: int = 300
    figsize: tuple = (7, 5)
    xlim: tuple = None
    ylim: tuple = None
    legend: bool = True
    grid: bool = True
    endpoints: bool = True
    speed: float = 1
    fps: float = 20
    trail_s: float = None


def _selection(recording, options):
    samples = sorted(recording["samples"], key=lambda row: row[0])
    if not samples:
        raise ValueError("记录中没有有效位姿")
    frames = sorted({row[2] for row in samples})
    frame = options.frame
    if frame is None and len(frames) == 1:
        frame = frames[0]
    if frame not in frames:
        raise ValueError("请选择坐标系。可选项为 " + ", ".join(repr(item) for item in frames))
    by_agent = {}
    for row in samples:
        if row[2] == frame:
            by_agent.setdefault(row[1], []).append(row)
    ids = sorted(by_agent)
    agents = tuple(dict.fromkeys(options.agents or ids))
    if set(agents) - set(ids):
        raise ValueError("找不到所选刚体。当前坐标系中的刚体有 " + ", ".join(ids))
    palette = list(TABLEAU_COLORS.values())
    colours = {agent: palette[index % len(palette)] for index, agent in enumerate(ids)}
    series = {agent: by_agent[agent] for agent in agents}
    start = min(rows[0][0] for rows in series.values()) if options.start_s is None else options.start_s
    end = max(rows[-1][0] for rows in series.values()) if options.end_s is None else options.end_s
    if not isfinite(start) or not isfinite(end) or not 0 <= start <= end:
        raise ValueError("起始和结束时间须为非负秒数，起始时间须早于或等于结束时间。")
    max_age = options.max_age_s
    if max_age is None:
        max_age = 3 / recording["metadata"]["sample_hz"]
    if not isfinite(max_age) or max_age < 0:
        raise ValueError("允许的采样时间差须为非负秒数。")
    return series, start, end, max_age, colours


def _xy(rows, gap):
    """Insert line breaks where consecutive positions exceed the sample age."""
    x, y = [], []
    previous = None
    for time, _, _, px, py, *_ in rows:
        if previous is not None and time - previous > gap:
            x.append(float("nan"))
            y.append(float("nan"))
        x.append(px)
        y.append(py)
        previous = time
    return x, y


def render(kind, recording, options, output, output_format, *, max_frames=None):
    """Render one figure from the same pose rows used by browser replay."""
    formats = ("gif",) if kind == "trajectory_gif" else STATIC_FORMATS
    if kind not in TITLES or output_format not in formats:
        raise ValueError("图表类型与图表格式不匹配。")
    series, start, end, gap, colours = _selection(recording, options)
    times = {agent: [row[0] for row in rows] for agent, rows in series.items()}
    window = {agent: [row for row in rows if start <= row[0] <= end] for agent, rows in series.items()}
    at = start if options.at_s is None else options.at_s
    if kind == "state" and not start <= at <= end:
        raise ValueError("查看时刻须位于起始时间和结束时间之间。")

    def pose_at(agent, time):
        index = bisect_right(times[agent], time) - 1
        row = series[agent][index] if index >= 0 else None
        return row if row is not None and time - row[0] <= gap else None

    bounds = [row for rows in window.values() for row in rows]
    snapshot = {}
    if kind == "state":
        snapshot = {agent: pose_at(agent, at) for agent in series}
        if not any(snapshot.values()):
            raise ValueError("所选刚体在查看时刻附近都没有可用的位姿。请调整查看时刻或允许的采样时间差。")
        bounds.extend(row for row in snapshot.values() if row is not None)
    if not bounds:
        raise ValueError("所选时间段内没有可绘制的位姿。")

    if options.dpi <= 0 or any(not isfinite(size) or size <= 0 for size in options.figsize):
        raise ValueError("画布尺寸和 DPI 须为正数")
    for limits in (options.xlim, options.ylim):
        if limits is not None and (not all(isfinite(value) for value in limits) or limits[0] >= limits[1]):
            raise ValueError("坐标轴范围须为由小到大的有限数值")
    figure = Figure(figsize=options.figsize, dpi=options.dpi, constrained_layout=True)
    FigureCanvasAgg(figure)
    axes = figure.add_subplot()
    axes.set(xlabel=options.xlabel, ylabel=options.ylabel, aspect="equal")
    axes.set_title(options.title if options.title is not None else TITLES[kind].format(time=at))
    if options.grid:
        axes.grid(True, alpha=0.25)
    axes.update_datalim([(row[3], row[4]) for row in bounds])
    axes.margins(0.12)
    axes.autoscale_view()
    axes.set_xlim(options.xlim or axes.get_xlim())
    axes.set_ylim(options.ylim or axes.get_ylim())

    if kind == "trajectory":
        for agent, rows in window.items():
            if not rows:
                continue
            color = colours[agent]
            axes.plot(*_xy(rows, gap), label=agent, color=color, linewidth=1.5, marker="." if len(rows) == 1 else None)
            if options.endpoints:
                axes.scatter(rows[0][3], rows[0][4], facecolors="none", edgecolors=color, zorder=3)
                axes.scatter(rows[-1][3], rows[-1][4], marker="x", color=color, zorder=3)
    elif kind == "state":
        for agent, row in snapshot.items():
            if row is not None:
                _, _, _, x, y, _, yaw, *_ = row
                axes.scatter(x, y, color=colours[agent], marker=(3, 0, degrees(yaw) - 90),
                             s=70, label=agent)
        missing = [agent for agent, row in snapshot.items() if row is None]
        if missing:
            axes.text(0.02, 0.02, "Missing: " + ", ".join(missing), transform=axes.transAxes)
    else:
        if not isfinite(options.speed) or options.speed <= 0 or not isfinite(options.fps) or not 0 < options.fps <= 50:
            raise ValueError("播放速度须大于 0 倍，动画帧率须大于 0 且不超过 50 帧/秒。")
        if options.trail_s is not None and (not isfinite(options.trail_s) or options.trail_s < 0):
            raise ValueError("保留轨迹时长须为非负秒数。")
        playback_duration = (end - start) / options.speed
        frame_count = playback_duration * options.fps
        if not isfinite(frame_count) or (max_frames is not None and ceil(frame_count) + 1 > max_frames):
            raise ValueError("动画帧数过多，请缩短区间、提高倍速或降低帧率")
        tick_times, delays = animation_timing([playback_duration], options.fps)
        lines = {}
        markers = {}
        for agent in series:
            lines[agent], = axes.plot([], [], color=colours[agent], label=agent, linewidth=1.5)
            markers[agent], = axes.plot([], [], linestyle="none", color=colours[agent], markersize=8)
        clock = axes.text(0.02, 0.97, "", va="top", transform=axes.transAxes)

        def update(index):
            time = end if index == len(tick_times) - 1 else start + tick_times[index] * options.speed
            clock.set_text(f"{time:.3f} s")
            lower = start if options.trail_s is None else max(start, time - options.trail_s)
            for agent, rows in series.items():
                first = bisect_left(times[agent], lower)
                last = bisect_right(times[agent], time)
                lines[agent].set_data(*_xy(rows[first:last], gap))
                row = pose_at(agent, time)
                if row is None:
                    markers[agent].set_data([], [])
                else:
                    markers[agent].set_data([row[3]], [row[4]])
                    markers[agent].set_marker((3, 0, degrees(row[6]) - 90))

        if options.legend:
            axes.legend(loc="upper right")
        save_timed_gif(figure, update, delays, output)
        return

    if options.legend:
        axes.legend(loc="upper right")
    figure.savefig(output, format=output_format, dpi=options.dpi)


def main(kind):
    from swarm.web_bridge.recording import RecordingLibrary

    parser = argparse.ArgumentParser(description=TITLES[kind].split(" at ")[0])
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--output", type=Path)
    formats = ("gif",) if kind == "trajectory_gif" else STATIC_FORMATS
    parser.add_argument("--format", choices=formats)
    parser.add_argument("--agents", nargs="+", default=())
    parser.add_argument("--frame", help="coordinate system (use an empty string for unlabelled records)")
    for name in ("start-s", "end-s", "max-age-s"):
        parser.add_argument(f"--{name}", type=float)
    parser.add_argument("--title")
    parser.add_argument("--xlabel", default="X (m)")
    parser.add_argument("--ylabel", default="Y (m)")
    parser.add_argument("--dpi", type=int, default=120 if kind == "trajectory_gif" else 300)
    parser.add_argument("--figsize", nargs=2, type=float, default=(7, 5))
    parser.add_argument("--xlim", nargs=2, type=float)
    parser.add_argument("--ylim", nargs=2, type=float)
    for flag in ("legend", "grid"):
        parser.add_argument(f"--no-{flag}", dest=flag, action="store_false")
    if kind == "trajectory":
        parser.add_argument("--no-endpoints", dest="endpoints", action="store_false")
    if kind == "state":
        parser.add_argument("--at-s", type=float)
    if kind == "trajectory_gif":
        parser.add_argument("--fps", type=float, default=20)
        parser.add_argument("--speed", type=float, default=1)
        parser.add_argument("--trail-s", type=float)
    values = vars(parser.parse_args())
    run_dir, output, output_format = [values.pop(key) for key in ("run_dir", "output", "format")]
    suffix = output.suffix[1:].lower() if output else ""
    output_format = output_format or suffix or formats[0]
    if output_format not in formats or (suffix and suffix != output_format):
        parser.error("输出后缀与图类型或 --format 不匹配")
    if output is None:
        output = Path("figures") / f"{kind}.{output_format}"
    elif not suffix:
        output = output.with_suffix("." + output_format)
    output = run_dir / output
    try:
        recording = RecordingLibrary(run_dir.resolve().parent.parent).read_directory(run_dir.resolve())
        output.parent.mkdir(parents=True, exist_ok=True)
        render(kind, recording, PlotOptions(**values), output, output_format)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print(output)
