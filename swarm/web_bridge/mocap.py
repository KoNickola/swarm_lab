"""Freshness checks scoped to the web runtime's ROS pose and twist streams."""

from dataclasses import replace
from math import isfinite
import time

from swarm.infrastructure.ros_mocap import RosMocapSource


class FreshRosMocapSource(RosMocapSource):
    def __init__(self, vehicle_ids, topic_prefix, timeout_s=0.5):
        super().__init__(vehicle_ids, topic_prefix)
        self.timeout_s = timeout_s
        self._received = {}
        self._stamps = {}
        self._frames = {}

    def _accept(self, vehicle_id, kind, message):
        stamp = self._stamp_to_sec(message.header.stamp)
        key = (vehicle_id, kind)
        if not isfinite(stamp) or stamp <= 0 or stamp <= self._stamps.get(key, -float("inf")):
            return False
        self._stamps[key] = stamp
        self._frames[key] = str(message.header.frame_id).strip("/")
        self._received[key] = time.monotonic()
        return True

    def _handle_pose(self, vehicle_id, message):
        with self._lock:
            if not self._accept(vehicle_id, "pose", message):
                return
            super()._handle_pose(vehicle_id, message)

    def _handle_twist(self, vehicle_id, message):
        with self._lock:
            if not self._accept(vehicle_id, "twist", message):
                return
            super()._handle_twist(vehicle_id, message)

    def get_snapshot(self):
        with self._lock:
            snapshot = super().get_snapshot()
            now = time.monotonic()
            states = {}
            for name, state in snapshot.states.items():
                fresh = all(now - self._received.get((name, kind), -float("inf")) <= self.timeout_s
                            for kind in ("pose", "twist"))
                finite = all(isfinite(value) for value in (
                    state.x, state.y, state.z, state.vx, state.vy, state.vz, state.yaw,
                ))
                same_frame = self._frames.get((name, "pose")) == self._frames.get((name, "twist"))
                states[name] = replace(state, valid=bool(state.valid and fresh and finite and same_frame))
            return replace(snapshot, states=states)

    def all_valid(self):
        return all(state.valid for state in self.get_snapshot().states.values())
