"""Load trusted Python configurations and validate web overrides."""

from __future__ import annotations

from dataclasses import fields, is_dataclass, replace
import importlib
from ipaddress import IPv4Address
from math import isfinite
import os
from pathlib import Path
from pprint import pformat
import re
from stat import S_IMODE
from tempfile import NamedTemporaryFile
from typing import get_args, get_type_hints

from swarm.application.planner_factory import build_swarm_planner
from swarm.domain.config import (
    ExperimentConfig, StaticObstacleConfig, SubspaceEdgeConfig,
    SubspaceTopologyStageConfig, VehicleConfig,
)
from swarm.web_bridge.task_configuration import restore_task_feedback
from swarm.web_bridge.time_configuration import TimeCoefficient, restore_coefficients
from swarm.web_bridge.time_source import describe_time_function


def plain(value):
    """Represent callable references without accepting executable browser content."""
    if isinstance(value, TimeCoefficient):
        return {"$time_function": plain(value.time_function)}
    if callable(value):
        reference = {"$callable": value.__module__ + "." + value.__qualname__}
        schedule = describe_time_function(value)
        if schedule is not None:
            reference["$time_function"] = schedule
        return reference
    if is_dataclass(value):
        return {field.name: plain(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        return {str(key): plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    return value


_CONFIG_ROOT = Path(__file__).resolve().parents[2] / "configs"
_SAVE_MARKER = b"\n\n# BEGIN WEB EXPERIMENT CONFIG\n"
_SAVE_END = b"# END WEB EXPERIMENT CONFIG\n"


def module_names():
    return sorted(path.stem for path in _CONFIG_ROOT.glob("*.py") if not path.stem.startswith("_"))


def _config_module(name):
    if name not in module_names():
        raise ValueError("配置模块不在 configs 目录中")
    return importlib.import_module("configs." + name)


def _module_config(source):
    config = getattr(source, "CONFIG", None)
    if not isinstance(config, ExperimentConfig):
        raise ValueError("配置模块必须导出 ExperimentConfig 类型的 CONFIG")
    config.validate()
    return config


def load_config(name):
    return _module_config(_config_module(name))


def catalog():
    entries = []
    for name in module_names():
        try:
            config = load_config(name)
            entries.append({"module": name, "name": config.name,
                            "algorithm": config.algorithm, "vehicleIds": list(config.vehicle_ids)})
        except Exception as error:
            entries.append({"module": name, "error": str(error)})
    return entries


_ITEM_TYPES = {"vehicles": VehicleConfig, "edges": SubspaceEdgeConfig,
               "stages": SubspaceTopologyStageConfig, "edge_overrides": SubspaceEdgeConfig,
               "static_obstacles": StaticObstacleConfig}


def _finite_json(value):
    if isinstance(value, float) and not isfinite(value):
        raise ValueError("配置不能包含 NaN 或 Infinity")
    if isinstance(value, dict):
        for item in value.values():
            _finite_json(item)
    elif isinstance(value, (tuple, list)):
        for item in value:
            _finite_json(item)


def _collection_item(kind, data):
    if not isinstance(data, dict):
        raise ValueError("配置序列元素必须是对象")
    known = {field.name for field in fields(kind)}
    if set(data) - known:
        raise ValueError("未知配置字段：" + ", ".join(sorted(set(data) - known)))
    values = dict(data)
    if kind is SubspaceTopologyStageConfig:
        values["active_edges"] = tuple(tuple(pair) for pair in values.get("active_edges", ()))
        values["edge_overrides"] = tuple(_collection_item(SubspaceEdgeConfig, edge)
                                         for edge in values.get("edge_overrides", ()))
    return kind(**values)


def _restore_leader_targets(base, value, vehicle_ids):
    """Allow fixed references for configured vehicles while retaining callable guards."""
    if not isinstance(value, dict) or set(value) - set(vehicle_ids):
        raise ValueError("Leader 参考只能使用当前配置中的车辆 ID")
    targets = {}
    for vehicle_id, target in value.items():
        if vehicle_id in base:
            targets[vehicle_id] = _restore(base[vehicle_id], target, vehicle_id)
        else:
            if (not isinstance(target, (list, tuple)) or len(target) != 3
                    or any(isinstance(item, bool) or not isinstance(item, (int, float))
                           or not isfinite(item) for item in target)):
                raise ValueError("新增 Leader 参考必须是三个有限数值组成的速度向量")
            targets[vehicle_id] = tuple(target)
    return targets


def _restore(base, value, key=""):
    if value == plain(base):
        return base
    if key == "task_feedback":
        return restore_task_feedback(value)
    if key == "coefficients":
        return restore_coefficients(base, value)
    if callable(base):
        if value != plain(base):
            raise ValueError("Python 函数引用只能在配置文件中修改：" + key)
        return base
    if is_dataclass(base):
        if not isinstance(value, dict):
            raise ValueError(key + " 必须是对象")
        known = {field.name for field in fields(base) if field.init}
        readonly = {field.name for field in fields(base) if not field.init}
        for name in readonly:
            if name in value and value[name] != plain(getattr(base, name)):
                raise ValueError("派生字段不能修改：" + name)
        value = {name: item for name, item in value.items() if name not in readonly}
        if set(value) - known:
            raise ValueError("未知配置字段：" + ", ".join(sorted(set(value) - known)))
        annotations = get_type_hints(type(base))
        # Nullable fields preserve their declared None semantics during JSON restoration.
        updates = {}
        for name, item in value.items():
            if isinstance(base, ExperimentConfig) and name == "leader_target_velocities":
                updates[name] = _restore_leader_targets(
                    base.leader_target_velocities, item, base.vehicle_ids)
            elif (item is None and name != "task_feedback"
                  and type(None) in get_args(annotations.get(name))):
                updates[name] = None
            else:
                updates[name] = _restore(getattr(base, name), item, name)
        return replace(base, **updates)
    if key in _ITEM_TYPES:
        if not isinstance(value, list):
            raise ValueError(key + " 必须是数组")
        return tuple(_collection_item(_ITEM_TYPES[key], item) for item in value)
    if isinstance(base, dict):
        if not isinstance(value, dict) or set(value) != set(base):
            raise ValueError(key + " 的键必须与配置模块一致")
        return {name: _restore(item, value[name], name) for name, item in base.items()}
    if isinstance(base, (list, tuple)) and any(callable(item) for item in base):
        if not isinstance(value, list) or len(base) != len(value):
            raise ValueError("函数序列的长度不能在网页中修改")
        return tuple(_restore(item, value[index], key) for index, item in enumerate(base))
    if isinstance(base, bool) and not isinstance(value, bool):
        raise ValueError(key + " 必须是布尔值")
    if isinstance(base, str) and not isinstance(value, str):
        raise ValueError(key + " 必须是字符串")
    if isinstance(base, (int, float)) and not isinstance(base, bool):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(key + " 必须是数值")
    return value


def _remap_references(value, mapping):
    """Remap structured vehicle references without changing functions or numeric parameters."""
    if is_dataclass(value):
        updates = {}
        for field in fields(value):
            if not field.init:
                continue
            item = getattr(value, field.name)
            if field.name in ("node_id", "source_id", "target_id"):
                updates[field.name] = mapping.get(item, item)
            elif field.name == "active_edges":
                updates[field.name] = tuple(tuple(mapping.get(node, node) for node in pair)
                                           for pair in item)
            else:
                updates[field.name] = _remap_references(item, mapping)
        return replace(value, **updates)
    if isinstance(value, tuple):
        return tuple(_remap_references(item, mapping) for item in value)
    if isinstance(value, list):
        return [_remap_references(item, mapping) for item in value]
    return value


def _vehicle_mapping_base(base, overrides):
    """Apply a positional vehicle mapping before restoring protected reference fields."""
    if not isinstance(overrides, dict) or "vehicles" not in overrides:
        return base
    vehicles = overrides["vehicles"]
    if not isinstance(vehicles, list) or len(vehicles) != len(base.vehicles):
        raise ValueError("车辆映射必须保留原配置的车辆数量和槽位顺序")
    ids = [vehicle.get("vehicle_id") if isinstance(vehicle, dict) else None
           for vehicle in vehicles]
    if any(not isinstance(name, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name)
           for name in ids):
        raise ValueError("车辆编号须以字母或下划线开头，仅包含字母、数字和下划线，例如 car3")
    if len(set(ids)) != len(ids):
        raise ValueError("车辆编号不能重复")
    if tuple(ids) == base.vehicle_ids:
        return base
    mapping = dict(zip(base.vehicle_ids, ids))
    return replace(
        base,
        vehicles=tuple(replace(vehicle, vehicle_id=name)
                       for vehicle, name in zip(base.vehicles, ids)),
        topology=_remap_references(base.topology, mapping),
        leader_target_velocities={mapping.get(name, name): reference
                                  for name, reference in base.leader_target_velocities.items()},
        subspace_control=replace(base.subspace_control, task_feedback=_remap_references(
            base.subspace_control.task_feedback, mapping)),
    )


def configure(module, overrides=None):
    """Construct a validated runtime copy; never rewrite a configuration module."""
    source = _config_module(module)
    base = _module_config(source)
    original = getattr(source, "_web_base_config", base)
    return restore_web_config(base, overrides, original)


def restore_web_config(base, overrides, original=None):
    """Restore data using trusted configuration objects and validate the result."""
    if original is None:
        original = base
    _finite_json(overrides)
    base = _vehicle_mapping_base(base, overrides)
    config = _restore(base, overrides) if overrides is not None else base
    if config.name != base.name:
        raise ValueError("实验名称由所选 Python 模块定义")
    if config.runtime.telemetry.record_root != base.runtime.telemetry.record_root:
        raise ValueError("记录目录只能在 Python 配置中修改")
    if not 1 <= config.runtime.control_hz <= 200:
        raise ValueError("网页控制频率必须在 1 至 200 Hz 之间")
    if not config.runtime.stop_on_loss_of_mocap:
        raise ValueError("网页运行必须启用动捕丢失停车")
    if not isinstance(config.runtime.udp_port, int) or not 1 <= config.runtime.udp_port <= 65535:
        raise ValueError("UDP 端口必须在 1 至 65535 之间")
    if not 0 < config.runtime.udp_timeout_s <= 0.5:
        raise ValueError("UDP 超时必须在 0 至 0.5 秒之间")
    if config.ground_vehicle_control.max_speed_mps > original.ground_vehicle_control.max_speed_mps:
        raise ValueError("网页不能提高 Python 配置中的底盘物理速度上限")
    for vehicle in config.vehicles:
        IPv4Address(vehicle.address)
        if vehicle.platform != "ground_vehicle":
            raise ValueError("网页执行器只支持 ground_vehicle")
    if config.control_space != "planar_xy":
        raise ValueError("当前实车网页适配器只支持 planar_xy")
    config.validate()
    build_swarm_planner(config)
    return config


def _changed_fields(base, updated, before, after):
    """Keep original Python defaults for fields the web editor did not change."""
    changes = {}
    for field in fields(base):
        name = field.name
        if not field.init or before[name] == after[name]:
            continue
        old, new = getattr(base, name), getattr(updated, name)
        if name != "task_feedback" and is_dataclass(old) and type(old) is type(new):
            changes[name] = _changed_fields(old, new, before[name], after[name])
        else:
            changes[name] = after[name]
    return changes


def save_config(module, overrides):
    """Atomically replace the managed footer and publish the saved CONFIG."""
    if not isinstance(overrides, dict):
        raise ValueError("保存时必须提供实验配置对象")
    source = _config_module(module)
    path = _CONFIG_ROOT / (module + ".py")
    if path.is_symlink() or Path(source.__file__).resolve() != path:
        raise ValueError("只能保存 configs 目录中的原 Python 配置文件")
    current = _module_config(source)
    original = getattr(source, "_web_base_config", current)
    updated = restore_web_config(current, overrides, original)
    data = plain(updated)
    mapped = _vehicle_mapping_base(original, data)
    changes = _changed_fields(mapped, updated, plain(mapped), data)
    if updated.vehicle_ids != original.vehicle_ids:
        changes["vehicles"] = data["vehicles"]
    # Verify that a fresh import can rebuild the saved data from the original CONFIG.
    if plain(restore_web_config(original, changes)) != data:
        raise ValueError("实验配置无法从原 Python 配置完整恢复")
    original_bytes = path.read_bytes()
    prefix, marker, footer = original_bytes.partition(_SAVE_MARKER)
    if marker and (not footer.endswith(_SAVE_END) or _SAVE_MARKER in footer):
        raise ValueError("Python 文件中的网页配置段格式不正确")
    block = (
        "from swarm.web_bridge.configuration import restore_web_config as _restore_web_config\n\n"
        "_web_base_config = CONFIG\n"
        "CONFIG = _restore_web_config(_web_base_config, "
        + pformat(changes, width=96, sort_dicts=False)
        + ")\n"
    )
    # The footer uses Python literals only, including for browser-provided strings.
    contents = prefix + _SAVE_MARKER + block.encode("ascii", "backslashreplace") + _SAVE_END
    temporary = None
    try:
        with NamedTemporaryFile(dir=path.parent, suffix=".tmp", delete=False) as stream:
            temporary = Path(stream.name)
            os.fchmod(stream.fileno(), S_IMODE(path.stat().st_mode))
            stream.write(contents)
            stream.flush()
            os.fsync(stream.fileno())
        if path.read_bytes() != original_bytes:
            raise ValueError("Python 配置文件已被修改，请重试")
        # Remove stale bytecode before replacement, including same-size writes within one second.
        Path(source.__cached__).unlink(missing_ok=True)
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    source._web_base_config = original
    source.CONFIG = updated


def topology_edges(config, stage=None):
    topology = config.topology
    if config.algorithm == "subspace":
        if topology.stages:
            index = min(max(stage or 0, 0), len(topology.stages) - 1)
            return [list(pair) for pair in topology.stages[index].active_edges]
        return [[edge.source_id, edge.target_id] for edge in topology.edges]
    ids = config.vehicle_ids
    return [[ids[i], ids[j]] for i, row in enumerate(topology.adjacency_matrix)
            for j, active in enumerate(row) if active]
