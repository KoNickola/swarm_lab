"""Export the existing Bearing and Subspace figures as stills or animations."""

from bisect import bisect_right
from math import ceil, isfinite

from matplotlib.backends.backend_agg import FigureCanvasAgg

from tools import postprocess
from tools.animation_frames import animation_timing, save_timed_gif, visible_curve


def render_error_plot(kind, source, output, output_format, options, *, trajectory_labels=(None, None)):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    start = 0 if options.start_s is None else options.start_s
    end_s = options.end_s
    if not isfinite(start) or start < 0 or (end_s is not None and (not isfinite(end_s) or end_s < start)):
        raise ValueError("起始和结束时间须为非负秒数，起始时间须早于或等于结束时间。")
    for bounds in (options.xlim, options.ylim):
        if bounds is not None and (not all(isfinite(value) for value in bounds) or bounds[0] >= bounds[1]):
            raise ValueError("坐标轴范围须为由小到大的有限数值。")

    def in_window(time):
        return start <= time and (end_s is None or time <= end_s)

    if kind == "bearing":
        vehicles = postprocess._read_rows(source / "trajectory.csv")
        edges = postprocess._read_bearing_rows(source / "bearing_edges.csv")
        analysis = postprocess._metrics(vehicles, edges)
        vehicles = {key: [row for row in rows if in_window(row["time_s"])] for key, rows in vehicles.items()}
        edges = {key: [row for row in rows if in_window(row["time_s"])] for key, rows in edges.items()}
        if not any(edges.values()):
            raise ValueError("所选时间段内没有 Bearing 误差样本。")
        figure, curves = postprocess.bearing_figure(vehicles, edges, analysis, legend=options.legend)
        time_axes = [axis for axis in figure.axes[1:] if axis.get_visible()]
    elif kind == "subspace_rms":
        rows = postprocess._read_subspace_summary(source / "subspace_summary.csv")
        rows = [row for row in rows if in_window(row["time_s"])]
        if not rows:
            raise ValueError("所选时间段内没有 Subspace 全局误差样本。")
        figure = postprocess.subspace_rms_figure(rows, legend=options.legend)
        time_axes = figure.axes
        curves = [(time_axes[0].lines[0], [row["time_s"] for row in rows])]
    else:
        recorded_edges = postprocess.read_subspace_edges(source / "subspace_edges.csv", end_s)
        edges = {}
        for edge, points in recorded_edges.items():
            selected = [point for point in points if in_window(point[0])]
            if selected:
                edges[edge] = selected
        if not edges:
            raise ValueError("所选时间段内没有 Subspace 逐边误差样本。")
        figure = postprocess.subspace_edge_figure(edges, legend=options.legend)
        time_axes = figure.axes
        curves = [(line, list(line.get_xdata())) for line in time_axes[0].lines]

    try:
        end = max((max(times) for _, times in curves if len(times)), default=start)
        display_end = end_s if end_s is not None else end
        for axis in time_axes:
            if options.xlabel is not None:
                axis.set_xlabel(options.xlabel)
            if options.ylabel is not None:
                axis.set_ylabel(options.ylabel)
            if options.xlim:
                axis.set_xlim(options.xlim)
            elif (options.start_s is not None or end_s is not None) and display_end > start:
                axis.set_xlim(start, display_end)
            if options.ylim:
                axis.set_ylim(options.ylim)
        if kind == "bearing":
            for setter, label in zip((figure.axes[0].set_xlabel, figure.axes[0].set_ylabel), trajectory_labels):
                if label is not None:
                    setter(label)
        if not options.grid:
            for axis in figure.axes:
                axis.grid(False)
        if options.title:
            figure.suptitle(options.title)
        figure.tight_layout()

        if output_format != "gif":
            figure.savefig(output, format=output_format, dpi=options.dpi)
            return
        speed, fps = options.speed, options.fps
        if not isfinite(speed) or speed <= 0 or not isfinite(fps) or not 0 < fps <= 50:
            raise ValueError("播放速度须大于 0，动画帧率须在 0–50 帧/秒之间。")
        playback = (end - start) / speed
        if not isfinite(playback * fps) or ceil(playback * fps) + 1 > 600:
            raise ValueError("动画超过 600 帧。请缩短时间、提高播放速度或降低帧率。")
        if playback < 0.02:
            raise ValueError("动画播放时长须至少为 0.02 秒。")
        frame_times, delays = animation_timing([playback], fps)
        figure.set_dpi(options.dpi)
        FigureCanvasAgg(figure)
        # Capture full-series limits before revealing the individual samples.
        for axis in figure.axes:
            axis.apply_aspect()
            axis.set_xlim(axis.get_xlim())
            axis.set_ylim(axis.get_ylim())
        cursors = [axis.axvline(start, color="#777777", linestyle=":", linewidth=1) for axis in time_axes]
        clock = figure.text(0.99, 0.95 if options.title else 0.99, "", ha="right", va="top")
        data = [(line, times, line.get_xdata(), line.get_ydata()) for line, times in curves]

        def update(index):
            elapsed = end if index == len(frame_times) - 1 else start + frame_times[index] * speed
            for line, times, x, y in data:
                if line.axes in time_axes:
                    line.set_data(*visible_curve(times, y, elapsed))
                else:
                    count = bisect_right(times, elapsed)
                    line.set_data(x[:count], y[:count])
            for cursor in cursors:
                cursor.set_xdata([elapsed, elapsed])
            clock.set_text(f"t = {elapsed:.2f} s")

        save_timed_gif(figure, update, delays, output)
    finally:
        plt.close(figure)
