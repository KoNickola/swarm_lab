"""Freshness checks scoped to the web runtime's ROS pose and twist streams."""

from collections import defaultdict, deque
from dataclasses import replace
from functools import partial
from logging import getLogger
from math import isfinite
from threading import Event, Thread
import time

from swarm.domain.models import VehicleState
from swarm.infrastructure.ros_mocap import PoseStamped, RosMocapSource, TwistStamped, rospy


_STAMPED_TYPES = {"pose": "PoseStamped", "twist": "TwistStamped"}
_POSE_RATE_WINDOW_S = 2.0


def rigid_body_topics(topics, preferred_prefix):
    """Find stamped pose topics and their optional matching twist topics."""
    bodies = {}
    for topic, types in topics:
        base, _, kind = topic.rpartition("/")
        expected = _STAMPED_TYPES.get(kind)
        if not base or not expected or not any(
            msg_type in ("geometry_msgs/" + expected, "geometry_msgs/msg/" + expected)
            for msg_type in ((types,) if isinstance(types, str) else types)
        ):
            continue
        namespace, _, name = base.rpartition("/")
        body_id = name if namespace == preferred_prefix else base
        bodies.setdefault(body_id, {})[kind] = topic
    return {(body_id, kind): topic for body_id, channels in bodies.items()
            if "pose" in channels for kind, topic in channels.items()}


class FreshMocapMixin:
    """Apply the same pose and twist validity checks to each web transport."""

    def __init__(self, vehicle_ids, topic_prefix, timeout_s=0.5, *, discover=False):
        super().__init__(vehicle_ids, topic_prefix)
        self.timeout_s = timeout_s
        self.discover = discover
        self._discovered = {}
        if discover:
            self._states.clear()
        self._received = {}
        self._stamps = {}
        self._frames = {}
        self._pose_arrivals = defaultdict(partial(deque, maxlen=1024))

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
            received = self._received[vehicle_id, "pose"]
            arrivals = self._pose_arrivals[vehicle_id]
            # A resumed stream starts a new frequency estimate.
            if arrivals and received - arrivals[-1] > self.timeout_s:
                arrivals.clear()
            arrivals.append(received)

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
            pose_frames = {}
            pose_rates_hz = {}
            for name, state in snapshot.states.items():
                fresh = all(now - self._received.get((name, kind), -float("inf")) <= self.timeout_s
                            for kind in ("pose", "twist"))
                finite = all(isfinite(value) for value in (
                    state.x, state.y, state.z, state.vx, state.vy, state.vz, state.yaw,
                ))
                same_frame = self._frames.get((name, "pose")) == self._frames.get((name, "twist"))
                states[name] = replace(state, valid=bool(state.valid and fresh and finite and same_frame))
                pose_key = (name, "pose")
                if (now - self._received.get(pose_key, -float("inf")) <= self.timeout_s
                        and all(isfinite(v) for v in (state.x, state.y, state.z, state.yaw))):
                    pose_frames[name] = self._frames[pose_key]
                    arrivals = self._pose_arrivals.get(name)
                    while arrivals and now - arrivals[0] > _POSE_RATE_WINDOW_S:
                        arrivals.popleft()
                    if arrivals and len(arrivals) >= 2 and arrivals[-1] > arrivals[0]:
                        pose_rates_hz[name] = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0])
            return replace(snapshot, states=states, pose_frames=pose_frames, pose_rates_hz=pose_rates_hz)

    def all_valid(self):
        return all(state.valid for state in self.get_snapshot().states.values())

    def _refresh_discovery(self, topics, subscribe, unsubscribe):
        desired = rigid_body_topics(topics, self.topic_prefix)
        with self._lock:
            for key in self._discovered.keys() - desired.keys():
                _, subscription = self._discovered.pop(key)
                self._received.pop(key, None)
                self._stamps.pop(key, None)
                self._frames.pop(key, None)
                if key[1] == "pose":
                    self._pose_arrivals.pop(key[0], None)
                state = self._states[key[0]]
                setattr(state, key[1] + "_ready", False)
                state.valid = False
                unsubscribe(subscription)
            for name in self._states.keys() - {name for name, _ in desired}:
                del self._states[name]
            for key, topic in desired.items():
                if key in self._discovered:
                    continue
                name, kind = key
                self._states.setdefault(name, VehicleState(name))
                token = object()
                callback = partial(self._receive_discovered, key, token)
                self._discovered[key] = (token, None)
                try:
                    self._discovered[key] = (token, subscribe(kind, topic, callback))
                except Exception:
                    del self._discovered[key]
                    raise

    def _receive_discovered(self, key, token, message):
        with self._lock:
            current = self._discovered.get(key)
            if current is None or current[0] is not token:
                return
            name, kind = key
            handler = self._handle_pose if kind == "pose" else self._handle_twist
            handler(name, message)


class FreshRosMocapSource(FreshMocapMixin, RosMocapSource):
    """Read ROS 1 motion capture with the web freshness checks."""

    def start(self):
        if not self.discover:
            super().start()
            return
        self._discovery_stopped = Event()
        Thread(target=self._scan_ros1, args=(self._discovery_stopped,),
               name="swarm-ros1-discovery", daemon=True).start()

    def _scan_ros1(self, stopped):
        def subscribe(kind, topic, callback):
            msg_type = PoseStamped if kind == "pose" else TwistStamped
            return rospy.Subscriber(topic, msg_type, callback=callback, queue_size=self.queue_size)

        while not stopped.is_set():
            try:
                topics = rospy.get_published_topics()
                with self._lock:
                    if not stopped.is_set():
                        self._refresh_discovery(topics, subscribe, lambda sub: sub.unregister())
            except Exception as error:
                getLogger(__name__).debug("ROS 1 topic discovery failed: %s", error)
            stopped.wait(1.0)

    def stop(self):
        if self.discover and hasattr(self, "_discovery_stopped"):
            self._discovery_stopped.set()
            self._refresh_discovery((), None, lambda sub: sub.unregister())
        super().stop()
