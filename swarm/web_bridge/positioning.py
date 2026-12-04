"""Sequential XY positioning using the existing position reference controller."""

from dataclasses import replace
from math import hypot, isfinite

from swarm.algorithms.leader_motion import LeaderReferenceController
from swarm.domain.config import TimePositionReference
from swarm.domain.models import PlannerResult, VelocityCommand


class PositionQueuePlanner:
    def __init__(self, config, targets, arena_limit=2.0):
        if not isinstance(targets, list) or not targets:
            raise ValueError("至少需要一个目标点")
        self.targets = []
        seen = set()
        for target in targets:
            if not isinstance(target, dict) or set(target) != {"vehicleId", "x", "y"}:
                raise ValueError("目标必须包含 vehicleId、x、y")
            name, x, y = target["vehicleId"], target["x"], target["y"]
            if name not in config.vehicle_ids or name in seen:
                raise ValueError("目标车辆未知或重复")
            if any(isinstance(v, bool) or not isinstance(v, (int, float))
                   or not isfinite(v) or abs(v) > arena_limit for v in (x, y)):
                raise ValueError("目标超出配置的地图场地范围")
            seen.add(name)
            self.targets.append(dict(target))
        self.config = config
        self.index = 0
        self.dwell_s = 0.0
        self.target_time_s = 0.0
        self.completed = False
        self.controllers = [LeaderReferenceController(
            TimePositionReference(lambda t, goal=goal: (goal["x"], goal["y"])),
            config.leader_position_pid,
        ) for goal in self.targets]

    def reset(self):
        self.index = 0
        self.dwell_s = self.target_time_s = 0.0
        self.completed = False
        for controller in self.controllers:
            controller.reset()

    def step(self, snapshot, dt):
        result = PlannerResult(snapshot.timestamp, ready=all(s.valid for s in snapshot.states.values()))
        for name in self.config.vehicle_ids:
            result.commands[name] = VelocityCommand(name, valid=result.ready)
        if self.completed or not result.ready:
            return result
        target = self.targets[self.index]
        name = target["vehicleId"]
        state = snapshot.states[name]
        self.target_time_s += dt
        if self.target_time_s > 60.0:
            raise ValueError("单车位置恢复超过 60 秒，任务已中止")
        arrived = hypot(state.x - target["x"], state.y - target["y"]) <= 0.03
        arrived = arrived and hypot(state.vx, state.vy) <= 0.05
        self.dwell_s = self.dwell_s + dt if arrived else 0.0
        if self.dwell_s >= 0.3:
            self.index += 1
            self.dwell_s = self.target_time_s = 0.0
            self.completed = self.index == len(self.targets)
            return result
        vx, vy, _ = self.controllers[self.index].velocity(0.0, state, dt)
        speed = hypot(vx, vy)
        limit = self.config.runtime.command_speed_limit_mps
        scale = min(1.0, limit / max(speed, 1e-12))
        result.commands[name] = VelocityCommand(name, vx * scale, vy * scale, 0.0, valid=True)
        return result


class PositioningFilter:
    """Apply the configured avoidance filter only to the active positioning vehicle."""
    def __init__(self, planner, avoidance):
        self.planner = planner
        self.avoidance = avoidance

    def apply(self, snapshot, nominal):
        filtered = self.avoidance.apply(snapshot, nominal)
        active = None if self.planner.completed else self.planner.targets[self.planner.index]["vehicleId"]
        commands = {name: command if name == active else VelocityCommand(name, valid=command.valid)
                    for name, command in filtered.commands.items()}
        return replace(filtered, commands=commands)
