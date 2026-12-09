"""XY positioning using the existing position reference controller."""

from dataclasses import replace
from ipaddress import IPv4Address
from math import hypot, isfinite

from swarm.algorithms.leader_motion import LeaderReferenceController
from swarm.domain.config import TimePositionReference, VehicleConfig
from swarm.domain.models import PlannerResult, VelocityCommand


POSITION_TOLERANCE_M = 0.05
ARRIVAL_SPEED_MPS = 0.05
ARRIVAL_DWELL_S = 0.3
POSITION_TIMEOUT_S = 60.0


def arena_half_extents(arena_limit):
    """Return X and Y half-extents in metres, including legacy square limits."""
    if arena_limit is None:
        return (2.5, 2.0)
    if isinstance(arena_limit, (int, float)):
        return (arena_limit, arena_limit)
    return tuple(arena_limit)


class M5stackPositioningModel:
    """Adapt M5stack connection settings to its existing UDP wheel controller."""

    def parse_settings(self, name, settings):
        if not isinstance(settings, dict) or set(settings) != {"address"} or not isinstance(settings["address"], str):
            raise ValueError(name + " 需要配置底盘 IPv4")
        try:
            ip = IPv4Address(settings["address"])
        except ValueError:
            raise ValueError(name + " 的底盘 IPv4 无效") from None
        if ip.packed[0] == 0 or ip.is_multicast or ip.is_loopback or ip.is_reserved:
            raise ValueError(name + " 需要单播底盘 IPv4")
        return str(ip)

    def endpoint(self, address):
        return ("udp-ipv4", address)

    def build_actuator(self, name, address, config, runtime, factory):
        vehicle = VehicleConfig(name, "peer", "ground_vehicle", address)
        return factory(replace(config, vehicles=(vehicle,)), runtime)[name]


POSITIONING_MODELS = {"m5stack": M5stackPositioningModel()}


def resolve_positioning_models(config, targets, bindings):
    """Validate model settings and reserve a unique endpoint per rigid body."""
    if not isinstance(bindings, dict) or not isinstance(targets, list):
        raise ValueError("位置车辆和型号格式无效")
    ids = {target.get("vehicleId") for target in targets
           if isinstance(target, dict) and isinstance(target.get("vehicleId"), str)}
    if not bindings.keys() <= ids:
        raise ValueError("车型设置只能用于本次目标车辆")
    endpoints = [(("udp-ipv4", vehicle.address), vehicle.vehicle_id) for vehicle in config.vehicles]
    resolved = {}
    for name, binding in bindings.items():
        if not name or len(name) > 100 or not isinstance(binding, dict) or set(binding) != {"model", "settings"}:
            raise ValueError("位置车辆编号或型号格式无效")
        model_id = binding["model"]
        model = POSITIONING_MODELS.get(model_id) if isinstance(model_id, str) else None
        if model is None:
            raise ValueError(name + " 使用了不支持的智能体型号")
        settings = model.parse_settings(name, binding["settings"])
        endpoint = model.endpoint(settings)
        if any(assigned == endpoint and other != name for assigned, other in endpoints):
            raise ValueError(name + " 的控制地址已分配给另一辆车")
        endpoints.append((endpoint, name))
        resolved[name] = (model, settings)
    return resolved


class PositionQueuePlanner:
    def __init__(self, config, targets, arena_limit=None, *, simultaneous=False, models=None):
        if not isinstance(targets, list) or not targets:
            raise ValueError("至少需要一个目标点")
        self.models = models if models is not None else {}
        known_ids = {*config.vehicle_ids, *self.models}
        self.targets = []
        seen = set()
        x_limit, y_limit = arena_half_extents(arena_limit)
        for target in targets:
            if not isinstance(target, dict) or set(target) != {"vehicleId", "x", "y"}:
                raise ValueError("目标必须包含 vehicleId、x、y")
            name, x, y = target["vehicleId"], target["x"], target["y"]
            if not isinstance(name, str) or name not in known_ids or name in seen:
                raise ValueError("目标车辆未知或重复")
            if any(isinstance(v, bool) or not isinstance(v, (int, float))
                   or not isfinite(v) or abs(v) > limit
                   for v, limit in ((x, x_limit), (y, y_limit))):
                raise ValueError("目标超出配置的地图场地范围")
            seen.add(name)
            self.targets.append(dict(target))
        self.vehicle_ids = tuple(target["vehicleId"] for target in self.targets)
        self.config = config
        self.simultaneous = simultaneous
        self.controllers = [LeaderReferenceController(
            TimePositionReference(lambda t, goal=goal: (goal["x"], goal["y"])),
            config.leader_position_pid,
        ) for goal in self.targets]

        self.reset()

    def reset(self):
        self.index = 0
        self.dwell_s = [0.0] * len(self.targets)
        self.target_time_s = 0.0
        self.completed = False
        for controller in self.controllers:
            controller.reset()

    @property
    def completed_count(self):
        if self.simultaneous:
            return sum(dwell >= ARRIVAL_DWELL_S for dwell in self.dwell_s)
        return self.index

    def active_indices(self):
        if self.completed:
            return ()
        return range(len(self.targets)) if self.simultaneous else (self.index,)

    def step(self, snapshot, dt):
        result = PlannerResult(snapshot.timestamp, ready=all(s.valid for s in snapshot.states.values()))
        for name in dict.fromkeys((*self.config.vehicle_ids, *self.vehicle_ids)):
            result.commands[name] = VelocityCommand(name, valid=result.ready)
        if self.completed or not result.ready:
            return result
        self.target_time_s += dt
        if self.target_time_s > POSITION_TIMEOUT_S:
            raise ValueError("位置闭环任务超过 60 秒，已中止")

        if self.simultaneous:
            # Recheck every vehicle so an arrival invalidated by repulsion cannot finish the group.
            for index in self.active_indices():
                self._step_target(index, snapshot, dt, result)
            self.completed = self.completed_count == len(self.targets)
        elif self._step_target(self.index, snapshot, dt, result):
            self.index += 1
            self.target_time_s = 0.0
            self.completed = self.index == len(self.targets)
        return result

    def _step_target(self, index, snapshot, dt, result):
        target = self.targets[index]
        name = target["vehicleId"]
        state = snapshot.states[name]
        arrived = (hypot(state.x - target["x"], state.y - target["y"]) <= POSITION_TOLERANCE_M
                   and hypot(state.vx, state.vy) <= ARRIVAL_SPEED_MPS)
        self.dwell_s[index] = self.dwell_s[index] + dt if arrived else 0.0
        settled = self.dwell_s[index] >= ARRIVAL_DWELL_S
        # During parallel dwell the nominal command is zero and repulsion can still move the vehicle.
        if settled or (self.simultaneous and arrived):
            return settled
        vx, vy, _ = self.controllers[index].velocity(0.0, state, dt)
        speed = hypot(vx, vy)
        limit = self.config.runtime.command_speed_limit_mps
        scale = min(1.0, limit / max(speed, 1e-12))
        result.commands[name] = VelocityCommand(name, vx * scale, vy * scale, 0.0, valid=True)
        return False


class PositioningFilter:
    """Apply the configured avoidance filter only to active positioning vehicles."""
    def __init__(self, planner, avoidance, observed_states=None):
        self.planner = planner
        self.avoidance = avoidance
        self.observed_states = observed_states

    def apply(self, snapshot, nominal):
        if self.observed_states is not None:
            # Passive vehicles can contribute repulsion without joining the control loop.
            snapshot = replace(snapshot, states={**self.observed_states(), **snapshot.states})
        filtered = self.avoidance.apply(snapshot, nominal)
        active = {self.planner.targets[index]["vehicleId"] for index in self.planner.active_indices()}
        commands = {name: command if name in active else VelocityCommand(name, valid=command.valid)
                    for name, command in filtered.commands.items()}
        return replace(filtered, commands=commands)
