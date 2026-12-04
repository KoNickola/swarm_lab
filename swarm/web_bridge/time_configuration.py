"""Declarative scalar time coefficients adapted to the existing callable interface."""

from copy import deepcopy
from dataclasses import dataclass
from math import cos, isfinite, pi, sin
from swarm.web_bridge.time_source import describe_time_function


def _number(value, name, minimum=None, positive=False):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not isfinite(value) or (minimum is not None and value < minimum)
            or (positive and value <= 0)):
        raise ValueError("时间函数参数无效：" + name)
    return value


def validate_time_function(spec):
    """Accept bounded numeric data and known shapes, without evaluating source code."""
    if not isinstance(spec, dict):
        raise ValueError("时间函数必须是对象")
    kind = spec.get("kind")
    if kind == "segments":
        if set(spec) != {"kind", "repeat_s", "segments"}:
            raise ValueError("分段时间函数字段无效")
        repeat = spec["repeat_s"]
        if repeat is not None:
            _number(repeat, "repeat_s", positive=True)
        segments = spec["segments"]
        if not isinstance(segments, list) or not 1 <= len(segments) <= 128:
            raise ValueError("时间函数需要 1 至 128 个时间段")
        previous_end = 0
        for index, segment in enumerate(segments):
            if not isinstance(segment, dict) or set(segment) != {
                    "start_s", "end_s", "value", "ramp_s", "curve"}:
                raise ValueError("时间段字段无效")
            start = _number(segment["start_s"], "start_s", minimum=0)
            end = float("inf") if segment["end_s"] is None else _number(segment["end_s"], "end_s", minimum=0)
            if segment["end_s"] is None and (index != len(segments) - 1 or repeat is not None):
                raise ValueError("仅不循环的最后一段可不设结束时间")
            ramp = _number(segment["ramp_s"], "ramp_s", minimum=0)
            _number(segment["value"], "value")
            if start < previous_end or end <= start:
                raise ValueError("时间段须按起始时间排列且不能重叠，结束时间须晚于开始时间")
            if segment["curve"] not in ("step", "linear", "cosine"):
                raise ValueError("未知渐变曲线")
            if ramp > (end - start) / 2 or (segment["curve"] == "step" and ramp != 0):
                raise ValueError("渐变时间不能超过时间段的一半；阶跃的渐变时间须为零")
            previous_end = end
        if repeat is not None and repeat < previous_end:
            raise ValueError("循环周期不能短于最后时间段的结束时间")
    elif kind == "sine":
        if set(spec) != {"kind", "start_s", "end_s", "offset", "amplitude", "period_s", "phase_rad"}:
            raise ValueError("正弦时间函数字段无效")
        start = _number(spec["start_s"], "start_s", minimum=0)
        if spec["end_s"] is not None and _number(spec["end_s"], "end_s") <= start:
            raise ValueError("正弦结束时间须晚于开始时间，或留空")
        _number(spec["period_s"], "period_s", positive=True)
        for key in ("offset", "amplitude", "phase_rad"):
            _number(spec[key], key)
    else:
        raise ValueError("未知时间函数类型")


@dataclass(frozen=True)
class TimeCoefficient:
    """Store parameters in experiment metadata and evaluate with control elapsed time."""

    time_function: dict

    def __call__(self, time_s):
        spec = self.time_function
        if time_s < 0:
            return 0.0
        if spec["kind"] == "sine":
            if time_s < spec["start_s"] or (spec["end_s"] is not None and time_s >= spec["end_s"]):
                return 0.0
            return spec["offset"] + spec["amplitude"] * sin(
                2 * pi * ((time_s - spec["start_s"]) % spec["period_s"]) / spec["period_s"] + spec["phase_rad"])
        if spec["repeat_s"] is not None:
            time_s %= spec["repeat_s"]
        for segment in spec["segments"]:
            end = float("inf") if segment["end_s"] is None else segment["end_s"]
            if segment["start_s"] <= time_s < end:
                ramp = segment["ramp_s"]
                factor = 1.0
                if ramp and segment["curve"] != "step":
                    fraction = min(time_s - segment["start_s"], end - time_s, ramp) / ramp
                    factor = fraction if segment["curve"] == "linear" else (1 - cos(pi * fraction)) / 2
                return segment["value"] * factor
        return 0.0


def restore_coefficients(base, value):
    """Retain trusted original references per slot or replace them with numeric specs."""
    if not isinstance(value, list):
        raise ValueError("模态系数须为数组或原 Python 向量函数引用")
    original = base if isinstance(base, (list, tuple)) else ()
    restored = []
    for index, item in enumerate(value):
        if isinstance(item, dict) and set(item) == {"$callable", "$time_function"}:
            old = original[index] if index < len(original) else None
            if (not callable(old) or isinstance(old, TimeCoefficient)
                    or item["$callable"] != old.__module__ + "." + old.__qualname__):
                raise ValueError("只能使用该模态原有的 Python 函数来源")
            validate_time_function(item["$time_function"])
            schedule = describe_time_function(old)
            if schedule is None:
                raise ValueError("此 Python 函数无法准确转换为时间段")
            restored.append(old if item["$time_function"] == schedule
                            else TimeCoefficient(deepcopy(item["$time_function"])))
        elif isinstance(item, dict) and set(item) == {"$time_function"}:
            validate_time_function(item["$time_function"])
            restored.append(TimeCoefficient(deepcopy(item["$time_function"])))
        elif isinstance(item, dict) and set(item) == {"$callable"}:
            old = original[index] if index < len(original) else None
            if (not callable(old) or isinstance(old, TimeCoefficient)
                    or item["$callable"] != old.__module__ + "." + old.__qualname__):
                raise ValueError("只能保留该模态原有的 Python 函数引用")
            restored.append(old)
        else:
            restored.append(_number(item, "coefficient"))
    return tuple(restored)
