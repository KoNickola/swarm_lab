"""Decode declarative task JSON through an explicit domain-node whitelist."""

from dataclasses import fields
from math import isfinite

from swarm.domain.tasks import (
    Delay, EdgeLengthGoal, Hold, NodePositionGoal, Parallel, ProjectedDistanceGoal,
    RelativePositionGoal, Release, Sequence, TaskFeedbackConfig,
)


NODE_TYPES = {
    "sequence": Sequence, "parallel": Parallel, "delay": Delay, "hold": Hold,
    "release": Release, "node_position": NodePositionGoal,
    "relative_position": RelativePositionGoal, "edge_length": EdgeLengthGoal,
    "projected_distance": ProjectedDistanceGoal,
}


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
        raise ValueError("任务参数 %s 必须是有限数值" % name)
    return value


def _vector(value, name, integers=False):
    if not isinstance(value, (tuple, list)):
        raise ValueError("任务参数 %s 必须是数组" % name)
    for item in value:
        _number(item, name)
        if integers and not isinstance(item, int):
            raise ValueError("任务坐标轴必须是整数索引")
    return tuple(value)


def restore_task_feedback(value):
    """Construct data-only task objects; executable references are never accepted."""
    if value is None:
        return None
    allowed = {field.name for field in fields(TaskFeedbackConfig)}
    if not isinstance(value, dict) or set(value) - allowed or "program" not in value:
        raise ValueError("闭环任务需包含 program，且只能使用 TaskFeedbackConfig 字段")
    count = [0]

    def node(data, depth=0):
        count[0] += 1
        if depth > 16 or count[0] > 256:
            raise ValueError("任务程序最多 256 个节点，嵌套最多 16 层")
        if not isinstance(data, dict) or not isinstance(data.get("kind"), str):
            raise ValueError("任务节点必须是包含 kind 的对象")
        kind = data["kind"]
        cls = NODE_TYPES.get(kind)
        if cls is None:
            raise ValueError("不支持的任务类型：" + kind)
        known = {field.name for field in fields(cls) if field.init}
        if set(data) - known - {"kind"}:
            raise ValueError("任务节点包含未知字段：" + ", ".join(sorted(set(data) - known - {"kind"})))
        kwargs = {}
        for name, item in data.items():
            if name == "kind":
                continue
            if name == "children":
                if not isinstance(item, list) or not item:
                    raise ValueError("串行或并行组必须包含子任务")
                kwargs[name] = tuple(node(child, depth + 1) for child in item)
            elif name in ("id", "node_id", "source_id", "target_id"):
                if not isinstance(item, str) or not item.strip():
                    raise ValueError("任务 %s 必须是非空字符串" % name)
                kwargs[name] = item
            elif name == "goal_ids":
                if not isinstance(item, list) or not item or any(
                        not isinstance(goal, str) or not goal.strip() for goal in item):
                    raise ValueError("释放目标需填写非空的目标 ID 数组")
                kwargs[name] = tuple(item)
            elif name == "hold_after_completion":
                if not isinstance(item, bool):
                    raise ValueError("完成后保持必须是布尔值")
                kwargs[name] = item
            elif name in ("axes", "axis") or (name == "target" and cls in (
                    NodePositionGoal, RelativePositionGoal)):
                kwargs[name] = _vector(item, name, integers=name == "axes")
            elif name == "timeout_s" and item is None:
                kwargs[name] = None
            else:
                kwargs[name] = _number(item, name)
        try:
            return cls(**kwargs)
        except TypeError as error:
            raise ValueError("任务节点缺少必要字段：" + kind) from error

    kwargs = {name: _number(item, name) for name, item in value.items() if name != "program"}
    return TaskFeedbackConfig(program=node(value["program"]), **kwargs)
