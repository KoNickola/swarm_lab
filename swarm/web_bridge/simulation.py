"""Planar chassis feedback for the web experiment runtime."""

from dataclasses import replace
from math import cos, expm1, isfinite, pi, sin, tau
import time

from swarm.domain.models import MocapSnapshot, VehicleState


WHEEL_TIME_CONSTANT_S = 0.08
STOPPED_WHEELS = (0.0, 0.0, 0.0, 0.0)


class SimulatedChassis:
    """Apply wheel commands and publish a pose/twist snapshot for the next cycle."""

    def __init__(self, config, world_frame, arena_limit):
        self.control = config.ground_vehicle_control
        if not (self.control.wheel_command_min <= 0 < self.control.wheel_command_max):
            raise ValueError("仿真要求轮指令范围包含零且上限为正")
        if self.control.controller_type != "mecanum" and not (
            isfinite(self.control.track_width_m) and self.control.track_width_m > 0
        ):
            raise ValueError("差速仿真要求轮距为正")
        self.commands = {}
        self.wheel_speeds = {}
        radius = min(0.6, arena_limit / 2)
        now = time.time()
        self.states = {}
        for index, name in enumerate(config.vehicle_ids):
            angle = pi + tau * index / len(config.vehicle_ids)
            self.states[name] = VehicleState(
                name, x=radius * cos(angle), y=radius * sin(angle),
                timestamp=now, frame_id=world_frame, valid=True,
                pose_ready=True, twist_ready=True,
            )

    def get_snapshot(self):
        return MocapSnapshot(max(state.timestamp for state in self.states.values()), dict(self.states))

    def stop(self):
        self.commands.clear()
        self.wheel_speeds.clear()
        now = time.time()
        self.states = {name: replace(state, vx=0.0, vy=0.0, wz=0.0, timestamp=now)
                       for name, state in self.states.items()}

    def set_wheels(self, name, values):
        # Match the integer wheel values sent by the physical chassis transport.
        self.commands[name] = tuple(self._wheel_speed(round(values[key])) for key in (
            "front_left", "front_right", "rear_left", "rear_right",
        ))

    def _wheel_speed(self, command):
        if not command:
            return 0.0
        full_scale = self.control.wheel_command_max
        if command < 0 and self.control.controller_type != "differential":
            full_scale = -self.control.wheel_command_min
        return command * max(self.control.max_speed_mps, 1e-6) / full_scale

    def _body_twist(self, wheels):
        fl, fr, rl, rr = wheels
        forward = (fl + fr + rl + rr) / 4
        if self.control.controller_type == "mecanum":
            # The shared mecanum controller issues zero yaw-rate commands.
            return forward, (-fl + fr + rl - rr) / 4, 0.0
        yaw_rate = (fr + rr - fl - rl) / (2 * self.control.track_width_m)
        return forward, 0.0, yaw_rate

    def advance(self, dt):
        now = time.time()
        # The interval average integrates wheel acceleration into the pose update.
        response = -expm1(-dt / WHEEL_TIME_CONSTANT_S)
        average_response = 1 - response * WHEEL_TIME_CONSTANT_S / dt
        for name, state in self.states.items():
            previous = self.wheel_speeds.get(name, STOPPED_WHEELS)
            target = self.commands.get(name, STOPPED_WHEELS)
            changes = tuple(goal - speed for goal, speed in zip(target, previous))
            self.wheel_speeds[name] = tuple(speed + change * response
                                            for speed, change in zip(previous, changes))
            average = tuple(speed + change * average_response
                            for speed, change in zip(previous, changes))
            forward, lateral, yaw_rate = self._body_twist(average)
            turn = yaw_rate * dt
            midpoint = state.yaw + turn / 2
            arc_scale = sin(turn / 2) / (turn / 2) if turn else 1.0
            vx = forward * cos(midpoint) - lateral * sin(midpoint)
            vy = forward * sin(midpoint) + lateral * cos(midpoint)
            yaw = (state.yaw + turn + pi) % tau - pi
            forward, lateral, yaw_rate = self._body_twist(self.wheel_speeds[name])
            self.states[name] = replace(
                state, x=state.x + vx * dt * arc_scale, y=state.y + vy * dt * arc_scale,
                yaw=yaw, vx=forward * cos(yaw) - lateral * sin(yaw),
                vy=forward * sin(yaw) + lateral * cos(yaw), wz=yaw_rate, timestamp=now,
            )


class SimulatedWheelDriver:
    def __init__(self, chassis, vehicle_id):
        self.chassis = chassis
        self.vehicle_id = vehicle_id

    def send(self, values):
        self.chassis.set_wheels(self.vehicle_id, values)
        return True
