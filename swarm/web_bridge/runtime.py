"""Single-owner web runtime reusing the production planner and actuator chain."""

from __future__ import annotations

from collections import deque
from concurrent.futures import Future, TimeoutError
from dataclasses import replace
from math import isfinite
import os
from queue import Empty, Queue
from threading import Event, RLock, Thread
import time
import xmlrpc.client

from swarm.algorithms.obstacle_avoidance import ArtificialPotentialField
from swarm.algorithms.vehicle import build_vehicle_controller
from swarm.application.bootstrap import _build_telemetry
from swarm.application.control_loop import ControlLoop
from swarm.application.planner_factory import build_swarm_planner
from swarm.infrastructure.ground_vehicle import GroundVehicleActuator
from swarm.infrastructure.ros_mocap import rospy
from swarm.infrastructure.udp_chassis import ChassisSocketDriver, SocketConfig
from swarm.web_bridge.configuration import configure, plain, topology_edges
from swarm.web_bridge.mocap import FreshRosMocapSource
from swarm.web_bridge.positioning import PositionQueuePlanner, PositioningFilter


class _MasterTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 2.0
        return connection


def connect_ros():
    if rospy is None:
        raise RuntimeError("未加载 ROS1 rospy，请先 source /opt/ros/noetic/setup.bash")
    uri = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")
    try:
        with xmlrpc.client.ServerProxy(uri, transport=_MasterTransport()) as master:
            code, message, _ = master.getPid("/swarm_web_bridge_probe")
            if code != 1:
                raise RuntimeError(message)
    except Exception as error:
        raise RuntimeError("ROS Master 不可达 (%s)：%s" % (uri, error)) from error
    if not rospy.core.is_initialized():
        rospy.init_node("swarm_web_bridge", anonymous=True, disable_signals=True)
    if rospy.is_shutdown():
        raise RuntimeError("ROS 节点已关闭，请重新启动网页服务")


class _GatedDriver:
    """Reject nonzero datagrams after cancellation or loss of a control lease."""
    def __init__(self, driver, runtime):
        self.driver = driver
        self.runtime = runtime

    def send(self, values):
        if any(value != 0 for value in values.values()) and not self.runtime.output_allowed():
            return False
        return self.driver.send(values)


def build_actuators(config, runtime):
    socket_config = SocketConfig(config.runtime.udp_port, config.runtime.udp_timeout_s)
    return {vehicle.vehicle_id: GroundVehicleActuator(
        vehicle.vehicle_id, build_vehicle_controller(config.ground_vehicle_control),
        _GatedDriver(ChassisSocketDriver(vehicle.address, socket_config), runtime),
    ) for vehicle in config.vehicles}


class DeviceRuntime:
    """Serialize configuration, ROS connections, motion tasks, and stop operations."""
    def __init__(self, module="bearing_three", mocap_timeout=0.5, lease_timeout=2.0,
                 arena_limit=2.0, world_frame="world", monitor_only=False,
                 ros_connect=connect_ros, source_factory=FreshRosMocapSource,
                 actuator_factory=build_actuators, telemetry_factory=_build_telemetry):
        self.config = configure(module)
        self.module = module
        self.revision = 1
        self.mocap_timeout = mocap_timeout
        self.lease_timeout = lease_timeout
        self.arena_limit = arena_limit
        self.world_frame = world_frame.strip("/")
        self.monitor_only = monitor_only
        self.ros_connect = ros_connect
        self.source_factory = source_factory
        self.actuator_factory = actuator_factory
        self.telemetry_factory = telemetry_factory
        self.source = None
        self.actuators = {}
        self.loop = None
        self.positioning = None
        self.mode = "idle"
        self.armed = False
        self.owner = None
        self.last_heartbeat = 0.0
        self.started_at = 0.0
        self.elapsed = 0.0
        self.stage = None
        self.fault = ""
        self.events = deque(maxlen=80)
        self.next_event = 1
        self.trails = {}
        self.last_actuations = {}
        self.interrupt = Event()
        self.interrupt.set()
        self.closed = Event()
        self.lock = RLock()
        self.commands = Queue()
        self.view = {}
        self._log("实车适配服务已启动；尚未连接 ROS 或发送 UDP")
        self._publish()
        self.thread = Thread(target=self._work, name="swarm-web-runtime", daemon=True)
        self.thread.start()

    def _log(self, message, level="info"):
        self.events.appendleft({"id": self.next_event, "time": time.time() * 1000,
                                "level": level, "message": message})
        self.next_event += 1

    def status(self):
        with self.lock:
            return dict(self.view)

    def heartbeat(self, client):
        with self.lock:
            if client == self.owner:
                self.last_heartbeat = time.monotonic()

    def request(self, action, payload=None, client=""):
        if action in ("stop", "estop", "disconnect"):
            self.interrupt.set()
        if self.closed.is_set():
            raise RuntimeError("网页服务已关闭")
        future = Future()
        self.commands.put((action, payload or {}, client, future))
        try:
            return future.result(timeout=12)
        except TimeoutError:
            self.interrupt.set()
            future.cancel()
            raise

    def _ready(self, positioning=False):
        if self.source is None:
            return False
        snapshot = self.source.get_snapshot()
        if set(snapshot.states) != set(self.config.vehicle_ids):
            return False
        if len({state.frame_id.strip("/") for state in snapshot.states.values()}) != 1:
            return False
        for state in snapshot.states.values():
            if not state.valid or any(not isfinite(v) for v in (
                    state.x, state.y, state.z, state.yaw, state.vx, state.vy, state.vz)):
                return False
            if abs(state.x) > self.arena_limit or abs(state.y) > self.arena_limit:
                return False
            if positioning and state.frame_id.strip("/") != self.world_frame:
                return False
        return True

    def output_allowed(self):
        return (not self.interrupt.is_set() and self.armed
                and time.monotonic() - self.last_heartbeat <= self.lease_timeout
                and self._ready(self.positioning is not None))

    def _halt(self, mode="idle", reason=""):
        self.interrupt.set()
        self.armed = False
        failed = []
        for name, actuator in self.actuators.items():
            try:
                if not actuator.stop():
                    failed.append(name)
            except Exception:
                failed.append(name)
        if self.loop:
            try:
                self.loop.telemetry.close()
            except Exception as error:
                self._log("遥测关闭失败：" + str(error), "warning")
        self.loop = self.positioning = None
        self.mode = mode
        self.fault = reason
        if reason:
            self._log(reason, "warning")
        if failed:
            self.fault = "停车 UDP 发送失败：" + ", ".join(failed)
            self._log(self.fault, "warning")
            if mode != "estop":
                self.mode = "fault"

    def _start(self, planner, mode, client):
        if self.mode != "idle" or not self.armed or self.owner != client:
            raise ValueError("请先在当前页面授权实车控制")
        if not self.output_allowed():
            raise ValueError("动捕未就绪、超出场地或页面心跳已过期")
        recording_config = (replace(self.config, name=self.config.name + "__positioning")
                            if isinstance(planner, PositionQueuePlanner) else self.config)
        telemetry = self.telemetry_factory(recording_config)
        velocity_filter = ArtificialPotentialField(
            self.config.obstacle_avoidance, self.config.runtime.command_speed_limit_mps,
            self.config.static_obstacles)
        if isinstance(planner, PositionQueuePlanner):
            velocity_filter = PositioningFilter(planner, velocity_filter)
        self.loop = ControlLoop(
            control_hz=self.config.runtime.control_hz,
            stop_on_loss_of_mocap=True, state_source=self.source, planner=planner,
            actuators=self.actuators, telemetry=telemetry,
            shutdown_requested=self.closed.is_set,
            velocity_filter=velocity_filter,
            control_space=self.config.control_space,
            duration_s=self.config.runtime.duration_s,
        )
        self.started_at = time.monotonic()
        self.elapsed = 0.0
        self.stage = None
        self.mode = mode
        self._log("已启动实车" + ("实验" if mode == "running" else "位置闭环任务"), "success")

    def _command(self, action, payload, client):
        if action == "configure":
            if self.source is not None or self.mode == "estop":
                raise ValueError("请先停止并断开设备，再应用真实配置")
            config = configure(payload.get("module"), payload.get("config"))
            self.config, self.module = config, payload["module"]
            self.revision += 1
            self.trails = {}
            self.last_actuations = {}
            self.stage = None
            self.elapsed = 0.0
            self.fault = ""
            self.mode = "idle"
            self._log("已应用 Python 配置的内存副本：" + self.module, "success")
        elif action == "connect":
            if self.source is not None:
                return
            self.ros_connect()
            source = self.source_factory(self.config.vehicle_ids, self.config.runtime.mocap_prefix,
                                         self.mocap_timeout)
            try:
                source.start()
            except Exception:
                source.stop()
                raise
            self.source = source
            self._log("ROS 动捕订阅已建立；等待 pose 和 twist，尚未授权下发", "success")
        elif action == "disconnect":
            self._halt("estop" if self.mode == "estop" else "idle")
            if self.source:
                self.source.stop()
            self.source = None
            self.actuators = {}
            self.owner = None
            self._log("已断开设备，控制授权已撤销")
        elif action == "arm":
            if self.monitor_only:
                raise ValueError("服务运行于只读监测模式")
            if self.mode not in ("idle", "fault") or not self._ready():
                raise ValueError("全部车辆需要新鲜的 pose/twist，且位于场地内")
            if not client:
                raise ValueError("缺少控制页面标识")
            if self.owner not in (None, client) and time.monotonic() - self.last_heartbeat <= self.lease_timeout:
                raise ValueError("另一页面持有控制权")
            self.actuators = self.actuator_factory(self.config, self)
            self.owner = client
            self.last_heartbeat = time.monotonic()
            self.armed = True
            self.interrupt.clear()
            self.mode, self.fault = "idle", ""
            self._log("实车控制已授权；点击启动或执行目标后才发送运动指令", "success")
        elif action == "start":
            self._start(build_swarm_planner(self.config), "running", client)
        elif action in ("move", "reset"):
            if payload.get("frame") != self.world_frame or not self._ready(True):
                raise ValueError("位置任务要求动捕就绪，且目标与动捕使用相同世界坐标系")
            planner = PositionQueuePlanner(self.config, payload.get("targets"), self.arena_limit)
            self._start(planner, "resetting" if action == "reset" else "moving", client)
            self.positioning = planner
        elif action in ("stop", "estop"):
            self._halt("estop" if action == "estop" or self.mode == "estop" else "idle")
            self._log("软件急停已锁定" if self.mode == "estop" else "已发送停车指令并撤销控制授权")
        elif action == "clear-estop":
            if self.mode != "estop":
                raise ValueError("当前没有急停锁定")
            self.mode = "idle"
            self.fault = ""
            self._log("已解除软件急停；需要重新授权，不自动恢复任务")
        elif action == "clear-trails":
            self.trails = {}
        else:
            raise ValueError("未知操作：" + action)

    def _tick(self):
        if self.armed and (self.interrupt.is_set()
                           or time.monotonic() - self.last_heartbeat > self.lease_timeout):
            self._halt("fault", "控制授权中断或页面心跳超时，已停车；需重新授权")
            self.owner = None
        if self.armed and not self._ready(self.positioning is not None):
            self._halt("fault", "动捕过期、数据无效、坐标系不一致或车辆超出场地，已停车")
        if self.loop is not None:
            self.elapsed = time.monotonic() - self.started_at
            duration = self.config.runtime.duration_s
            if self.mode == "running" and duration is not None and self.elapsed >= duration:
                self._halt(reason="实验达到配置时长，已停车")
                return
            frame = self.loop.run_cycle()
            if frame is None:
                self._halt("fault", "控制周期缺少有效动捕，已停车")
                return
            self.stage = frame.planner.subspace_topology_stage
            self.last_actuations = {name: result.sent for name, result in frame.actuations.items()}
            if not all(self.last_actuations.values()):
                self._halt("fault", "UDP 发送失败或运动指令被中断，已停车")
            elif self.positioning and self.positioning.completed:
                self._halt(reason="位置闭环任务完成，已停车并撤销授权")

    def _publish(self):
        try:
            snapshot = self.source.get_snapshot() if self.source else None
        except Exception:
            snapshot = None
        bodies = []
        for vehicle_index, vehicle in enumerate(self.config.vehicles):
            name = vehicle.vehicle_id
            state = snapshot.states.get(name) if snapshot else None
            valid = bool(state and state.valid)
            trail = self.trails.setdefault(name, deque(maxlen=400))
            if valid:
                point = {"x": state.x, "y": state.y}
                if not trail or trail[-1] != point:
                    trail.append(point)
            body = {key: (float(getattr(state, key)) if state and isfinite(getattr(state, key)) else 0.0)
                    for key in ("x", "y", "z", "yaw", "vx", "vy")}
            role = ("peer" if self.config.algorithm == "subspace" else
                    "leader" if self.config.topology.leader_mask[vehicle_index] else "follower")
            body.update(id=name, role=role, online=valid, trail=list(trail),
                        frameId=state.frame_id if state else self.world_frame,
                        udpSent=self.last_actuations.get(name), tracked=bool(state and state.pose_ready))
            bodies.append(body)
        motion = None
        if self.positioning and not self.positioning.completed:
            motion = {"targets": self.positioning.targets, "index": self.positioning.index,
                      "progress": 0, "from": {"x": 0, "y": 0}}
        with self.lock:
            self.view = dict(schemaVersion=1, connected=self.source is not None, armed=self.armed,
                             mode=self.mode, configModule=self.module, config=plain(self.config),
                             revision=self.revision, bodies=bodies, elapsed=self.elapsed,
                             events=list(self.events),
                             edges=[] if self.positioning else topology_edges(self.config, self.stage),
                             stage=self.stage, motion=motion, fault=self.fault,
                             leaseOwner=self.owner, monitorOnly=self.monitor_only,
                             worldFrame=self.world_frame, arenaLimit=self.arena_limit,
                             mocapTimeoutS=self.mocap_timeout, leaseTimeoutS=self.lease_timeout)

    def _work(self):
        while not self.closed.is_set():
            try:
                action, payload, client, future = self.commands.get(timeout=0.02 if not self.loop else 0)
            except Empty:
                future = None
            if future is not None:
                if not future.set_running_or_notify_cancel():
                    continue
                try:
                    self._command(action, payload, client)
                    self._publish()
                    future.set_result(self.status())
                except Exception as error:
                    self._log(str(error), "warning")
                    self._publish()
                    future.set_exception(error)
            try:
                self._tick()
                self._publish()
            except Exception as error:
                self._halt("fault", "运行异常，已停车：" + str(error))
                self._publish()
        self._halt("estop" if self.mode == "estop" else "idle")
        if self.source:
            self.source.stop()

    def close(self):
        self.interrupt.set()
        self.closed.set()
        self.thread.join(timeout=5.0)
