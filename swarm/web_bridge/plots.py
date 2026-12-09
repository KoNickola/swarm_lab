"""Render read-only exports from the Web Bridge recording library."""

from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Lock

_RENDER_LOCK = Lock()

CONTENT_TYPES = {"png": "image/png", "pdf": "application/pdf", "svg": "image/svg+xml", "gif": "image/gif"}
ERROR_PLOTS = {"bearing", "subspace_rms", "subspace_edges"}


def plot_export(library, active_id, query):
    def value(key, default=None):
        return query.get(key, [default])[0]

    def number(key, default=None, convert=float):
        raw = value(key)
        return default if raw in ("", None) else convert(raw)

    def limits(key):
        values = query.get(key)
        if values is None:
            return None
        if len(values) != 2:
            raise ValueError("坐标范围需要上下限")
        return tuple(map(float, values))

    kind = value("kind", "trajectory")
    output_format = value("format", "gif" if kind == "trajectory_gif" else "png")
    if kind not in ({"trajectory", "state", "trajectory_gif"} | ERROR_PLOTS) or output_format not in CONTENT_TYPES:
        raise ValueError("图类型或保存格式无效")
    dpi = number("dpi", 120 if output_format == "gif" else 300, int)
    if not 50 <= dpi <= 600:
        raise ValueError("网页导出 DPI 须在 50–600 内")
    if not _RENDER_LOCK.acquire(blocking=False):
        raise ValueError("正在生成另一张图，请稍后重试")
    try:
        if output_format == "gif" and dpi > 180:
            raise ValueError("网页 GIF 的 DPI 须在 50–180 内")
        from tools.scientific_plots.plot_base import PlotOptions, render

        is_error_plot = kind in ERROR_PLOTS
        options = PlotOptions(
            agents=tuple(query.get("agent", [])), frame=value("frame"),
            title=value("title"),
            xlabel=value("xlabel", None if is_error_plot else "X (m)"),
            ylabel=value("ylabel", None if is_error_plot else "Y (m)"),
            start_s=number("start_s"), end_s=number("end_s"), at_s=number("at_s"),
            max_age_s=number("max_age_s"), speed=number("speed", 1), fps=number("fps", 20),
            trail_s=number("trail_s"), dpi=dpi, xlim=limits("xlim"), ylim=limits("ylim"),
            legend=value("legend", "0" if kind == "subspace_rms" else "1") != "0",
            grid=value("grid") != "0", endpoints=value("endpoints") != "0",
        )
        if is_error_plot:
            from tools.scientific_plots.experiment_errors import render_error_plot

            source, metadata = library.analysis_source(value("run", ""), active_id)
            if kind not in metadata["analysis_plots"]:
                raise ValueError("该记录缺少此图所需的误差数据。")
            with TemporaryDirectory() as directory:
                output = Path(directory) / (kind + "." + output_format)
                render_error_plot(kind, source, output, output_format, options,
                                  trajectory_labels=(value("trajectory_xlabel"), value("trajectory_ylabel")))
                return output.name, CONTENT_TYPES[output_format], output.read_bytes()

        recording = library.read(value("run", ""), active_id)
        with TemporaryDirectory() as directory:
            output = Path(directory) / (kind + "." + output_format)
            render(kind, recording, options, output, output_format, max_frames=600)
            return output.name, CONTENT_TYPES[output_format], output.read_bytes()
    finally:
        _RENDER_LOCK.release()
