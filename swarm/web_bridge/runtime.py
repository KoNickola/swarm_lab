"""Single-owner web runtime reusing the production planner and actuator chain."""

from __future__ import annotations

from collections import deque
from concurrent.futures import Future, TimeoutError
from dataclasses import replace
from math import isfinite
import os
from queue import Empty, Queue
import re
import sys
from threading import Event, RLock, Thread
import time
import xmlrpc.client

from swarm.algorithms.obstacle_avoidance import ArtificialPotentialField
from swarm.algorithms.vehicle import build_vehicle_controller
from swarm.application.bootstrap import _build_telemetry
from swarm.application.control_loop import ControlLoop
from swarm.domain.config import ObstacleAvoidanceConfig
from swarm.domain.models import VehicleState
from swarm.application.planner_factory import build_swarm_planner
from swarm.infrastructure.ground_vehicle import GroundVehicleActuator
from swarm.infrastructure.ros_mocap import rospy
from swarm.infrastructure.udp_chassis import ChassisSocketDriver, SocketConfig
from swarm.web_bridge.configuration import configure, plain, save_config, topology_edges
from swarm.web_bridge.formation_preview import formation_previews
from swarm.web_bridge.mocap import FreshRosMocapSource
from swarm.web_bridge.mocap_process import ProcessMocapSource
from swarm.web_bridge.recording import PoseRecording, RecordingLibrary
from swarm.web_bridge.positioning import PositionQueuePlanner, PositioningFilter, arena_half_extents, resolve_positioning_models
from swarm.web_bridge.ros2_mocap import Ros2MocapSource
from swarm.web_bridge.simulation import (
    NumericalActuator, NumericalSimulation, SimulatedChassis, SimulatedWheelDriver, SimulationLeaderActuator, SimulationLeaderFilter,
)
from swarm.web_bridge.time_configuration import restore_coefficients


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
        _GatedDriver(
            SimulatedWheelDriver(runtime.source, vehicle.vehicle_id) if runtime.simulating
            else ChassisSocketDriver(vehicle.address, socket_config), runtime),
    ) for vehicle in config.vehicles}


class ExperimentStateSource:
    """Expose only experiment participants to the existing control loop."""

    def __init__(self, source, vehicle_ids):
        self.source = source
        self.vehicle_ids = vehicle_ids

    def start(self):
        self.source.start()

    def stop(self):
        self.source.stop()

    def get_snapshot(self):
        snapshot = self.source.get_snapshot()
        if set(snapshot.states) == set(self.vehicle_ids):
            return snapshot
        states = {name: snapshot.states.get(name) or VehicleState(name)
                  for name in self.vehicle_ids}
        return replace(snapshot, timestamp=max(state.timestamp for state in states.values()),
                       states=states)

    def all_valid(self):
        return all(state.valid for state in self.get_snapshot().states.values())


class DeviceRuntime:
    """Serialize configuration, ROS connections, motion tasks, and stop operations."""
    def __init__(self, module="bearing_three", mocap_timeout=0.5, lease_timeout=2.0,
                 arena_limit=None, world_frame="world", monitor_only=False,
                 ros_connect=None, source_factory=None,
                 actuator_factory=build_actuators, telemetry_factory=_build_telemetry,
                 *, ros_version=1, recording_dirs=(), experiment_mode="real"):
        self.config = configure(module)
        self.module = module
        self.revision = 1
        self._formation_previews = formation_previews(self.config)
        self.mocap_timeout = mocap_timeout
        self.lease_timeout = lease_timeout
        self.arena_limits = arena_half_extents(arena_limit)
        # Keep the inscribed square for circular spawns and legacy clients.
        self.arena_limit = min(self.arena_limits)
        self.world_frame = world_frame.strip("/")
        self.monitor_only = monitor_only
        if ros_version not in (1, 2):
            raise ValueError("ros_version must be 1 or 2")
        self.ros_version = ros_version
        self.mocap_prefix = self.config.runtime.mocap_prefix
        self.mocap_ids = self.config.vehicle_ids
        self.ros_connect = ros_connect
        self.source_factory = source_factory
        self.actuator_factory = actuator_factory
        self.telemetry_factory = telemetry_factory
        if experiment_mode not in ("simulation", "numerical", "real"):
            raise ValueError("无效的实验模式")
        self.experiment_mode = experiment_mode
        self.source = self._simulation_source(self.config) if self.simulating else None
        self._published_simulation = (None, None)
        self.recording_library = RecordingLibrary(
            self.config.runtime.telemetry.record_root, recording_dirs)
        self.recording = None
        self.recording_error = ""
        self.last_recording_id = None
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
        self.stop_generation = 0
        self.view = {}
        self._log({"numerical": "纯数值仿真已就绪", "simulation": "平台仿真已就绪",
                   "real": "真实实验服务已启动，等待动捕连接"}[self.experiment_mode])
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

    @property
    def simulating(self):
        return self.experiment_mode in ("simulation", "numerical")

    def _planner_config(self):
        if self.experiment_mode != "numerical":
            return self.config
        # Subspace requires a finite limit. Accept every representable finite speed.
        runtime = replace(self.config.runtime, command_speed_limit_mps=sys.float_info.max, duration_s=None)
        return replace(self.config, runtime=runtime)

    def _simulation_source(self, config, mode=None):
        model = NumericalSimulation if (mode or self.experiment_mode) == "numerical" else SimulatedChassis
        return model(config, self.world_frame, self.arena_limit)

    def heartbeat(self, client, experiment_mode=None):
        with self.lock:
            if client == self.owner and experiment_mode in (None, self.experiment_mode):
                self.last_heartbeat = time.monotonic()

    def _check_experiment_mode(self, expected):
        if expected is not None and expected != self.experiment_mode:
            raise ValueError("实验模式已切换，请根据当前模式重新操作")

    def request(self, action, payload=None, client="", experiment_mode=None):
        future = Future()
        with self.lock:
            self._check_experiment_mode(experiment_mode)
            if self.closed.is_set():
                raise RuntimeError("网页服务已关闭")
            if action in ("stop", "estop", "disconnect"):
                self.stop_generation += 1
                self.interrupt.set()
            self.commands.put((action, payload or {}, client, experiment_mode,
                               self.stop_generation, future))
        try:
            return future.result(timeout=12)
        except TimeoutError:
            with self.lock:
                self.stop_generation += 1
                self.interrupt.set()
                future.cancel()
            raise

    def _feedback_problem(self, snapshot, positioning_ids=None):
        if snapshot is None:
            return "请先连接动捕" if not self.simulating else "仿真反馈不可用"
        states = snapshot.states
        vehicle_ids = self.config.vehicle_ids if positioning_ids is None else positioning_ids
        missing = [name for name in vehicle_ids if name not in states]
        if missing:
            return "未收到实验车辆反馈：" + "、".join(missing)
        participants = [states[name] for name in vehicle_ids]
        if len({state.frame_id.strip("/") for state in participants}) != 1:
            return "实验车辆的动捕坐标系不一致"
        x_limit, y_limit = self.arena_limits
        for name, state in zip(vehicle_ids, participants):
            if not state.valid or any(not isfinite(v) for v in (
                    state.x, state.y, state.z, state.yaw, state.vx, state.vy, state.vz)):
                return name + " 缺少有效的实时 pose/twist，请检查话题和坐标系"
            if not self.simulating and (abs(state.x) > x_limit or abs(state.y) > y_limit):
                return name + " 超出实验场地"
            if positioning_ids is not None and state.frame_id.strip("/") != self.world_frame:
                return name + " 的动捕坐标系与位置任务坐标系不一致"
        return ""

    def _ready(self):
        targets = self.positioning.vehicle_ids if self.positioning else None
        return not self._feedback_problem(self.source.get_snapshot() if self.source else None, targets)

    def _positioning_obstacles(self):
        snapshot = self.source.get_snapshot()
        return {name: state for name, state in snapshot.states.items()
                if state.valid and state.frame_id.strip("/") == self.world_frame
                and isfinite(state.x) and isfinite(state.y)}

    def output_allowed(self):
        return (not self.interrupt.is_set() and self.armed
                and time.monotonic() - self.last_heartbeat <= self.lease_timeout
                and self._ready())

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
        if self.simulating:
            self.source.stop()
            self.owner = None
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
            self.fault = ("仿真停车失败：" if self.simulating else "停车 UDP 发送失败：") + ", ".join(failed)
            self._log(self.fault, "warning")
            if mode != "estop":
                self.mode = "fault"

    def _start(self, planner, mode, client, stop_generation, *, experiment_config=None):
        placement = planner if isinstance(planner, PositionQueuePlanner) else None
        allow_simulation_retry = self.simulating and placement is None and self.mode == "fault"
        if self.armed or (self.mode != "idle" and not allow_simulation_retry):
            raise ValueError("请先停止当前任务并解除急停")
        self._acquire_control(client, stop_generation, placement.vehicle_ids if placement else None,
                              models=placement.models if placement else None)
        try:
            self.positioning = placement
            if not self.output_allowed():
                raise ValueError(self._feedback_error())
            self._start_loop(planner, mode, experiment_config or self.config)
        except Exception:
            self._halt()
            raise

    def _feedback_error(self):
        if self.simulating:
            return "仿真反馈未就绪或页面心跳已过期"
        return "动捕未就绪、超出场地或页面心跳已过期"

    def _start_loop(self, planner, mode, recording_config):
        run_name = recording_config.name
        if self.simulating:
            run_name += "__simulation"
        positioning = isinstance(planner, PositionQueuePlanner)
        avoidance = self.config.obstacle_avoidance
        obstacles = self.config.static_obstacles
        if positioning:
            run_name += "__positioning"
            telemetry_config = replace(self.config.runtime.telemetry, live_plot_enabled=False)
            recording_config = replace(self.config, runtime=replace(self.config.runtime, telemetry=telemetry_config))
        if self.simulating:
            # Web simulation saves poses only through the explicit recording controls.
            telemetry_config = replace(recording_config.runtime.telemetry, record_enabled=False)
            recording_config = replace(recording_config, runtime=replace(recording_config.runtime,
                                                                         telemetry=telemetry_config))
        if mode == "resetting":
            if not avoidance.enabled:
                obstacles = ()
            avoidance = replace(avoidance, enabled=True, avoid_other_vehicles=True,
                                repulsive_gain=avoidance.repulsive_gain or ObstacleAvoidanceConfig().repulsive_gain)
        recording_config = replace(recording_config, name=run_name, obstacle_avoidance=avoidance,
                                   static_obstacles=obstacles)
        telemetry = self.telemetry_factory(recording_config)
        velocity_filter = ArtificialPotentialField(
            avoidance, self._planner_config().runtime.command_speed_limit_mps, obstacles)
        vehicle_ids = planner.vehicle_ids if positioning else self.config.vehicle_ids
        actuators = {name: self.actuators[name] for name in vehicle_ids}
        if positioning:
            velocity_filter = PositioningFilter(planner, velocity_filter, self._positioning_obstacles)
        elif self.simulating and self.source.leader_following:
            velocity_filter = SimulationLeaderFilter(velocity_filter, self.source.leader_inputs)
            if self.experiment_mode == "simulation":
                actuators = {name: SimulationLeaderActuator(actuator, self.output_allowed)
                             for name, actuator in actuators.items()}
        self.loop = ControlLoop(
            control_hz=self.config.runtime.control_hz,
            stop_on_loss_of_mocap=True,
            state_source=ExperimentStateSource(self.source, vehicle_ids), planner=planner,
            actuators=actuators, telemetry=telemetry,
            shutdown_requested=self.closed.is_set,
            velocity_filter=velocity_filter,
            control_space=self.config.control_space,
            duration_s=recording_config.runtime.duration_s,
        )
        self.started_at = time.monotonic()
        self.elapsed = 0.0
        self.stage = None
        self.mode = mode
        label = {"numerical": "纯数值仿真", "simulation": "平台仿真", "real": "真实实验"}[self.experiment_mode]
        self._log("已启动" + label + ("" if mode == "running" else "位置闭环任务"), "success")

    def _acquire_control(self, client, stop_generation, positioning_ids=None, *, models=None):
        if self.monitor_only:
            raise ValueError("服务运行于只读监测模式")
        problem = self._feedback_problem(self.source.get_snapshot() if self.source else None, positioning_ids)
        if problem:
            raise ValueError(problem)
        if not client:
            raise ValueError("缺少控制页面标识")
        if self.owner not in (None, client) and time.monotonic() - self.last_heartbeat <= self.lease_timeout:
            raise ValueError("另一页面持有控制权")
        factory = build_actuators if self.simulating else self.actuator_factory
        config = self.config
        models = models or {}
        if positioning_ids is not None:
            config = replace(config, vehicles=tuple(vehicle for vehicle in config.vehicles
                                                   if vehicle.vehicle_id in positioning_ids
                                                   and vehicle.vehicle_id not in models))
        if self.experiment_mode == "numerical":
            actuators = {name: NumericalActuator(self.output_allowed) for name in config.vehicle_ids}
        else:
            actuators = factory(config, self) if config.vehicles else {}
        for name, (model, settings) in models.items():
            actuators[name] = model.build_actuator(name, settings, self.config, self, factory)
        with self.lock:
            # A stop accepted while the actuator factory runs cancels this start.
            if stop_generation != self.stop_generation or self.closed.is_set():
                raise ValueError("启动已被停车请求取消")
            self.actuators = actuators
            self.owner = client
            self.last_heartbeat = time.monotonic()
            self.armed = True
            self.interrupt.clear()
            self.mode, self.fault = "idle", ""

    def _switch_experiment(self, target):
        if target not in ("simulation", "numerical", "real"):
            raise ValueError("请选择有效的实验模式")
        if target == self.experiment_mode:
            return
        if self.mode == "estop":
            raise ValueError("请先解除急停，再切换实验模式")
        replacement = self._simulation_source(self.config, target) if target != "real" else None
        self._halt()
        if self.mode == "fault":
            raise ValueError(self.fault)
        if self.recording is not None:
            self.recording.stop_event.set()
        if self.source and not self.simulating:
            self.source.stop()
        self.source = replacement
        self.actuators = {}
        self.owner = None
        self.trails = {}
        self.last_actuations = {}
        self.stage = None
        self.elapsed = 0.0
        with self.lock:
            self.experiment_mode = target
        self._log({"numerical": "已切换至纯数值仿真", "simulation": "已切换至平台仿真",
                   "real": "已切换至真实实验，等待动捕连接"}[target])

    def _finish_recording(self, recording):
        self.recording = None
        label = "动捕" if recording.metadata["streams"][0]["source"] == "mocap" else "仿真"
        if recording.destination_warning:
            self._log(recording.destination_warning, "warning")
        if recording.error:
            self.recording_error = recording.error
            self._log(label + "录制失败：" + recording.error, "warning")
        else:
            self.last_recording_id = recording.metadata["run_id"]
            self._log(label + "记录已保存", "success")

    def _simulation_recording_snapshot(self, source):
        # Sample a complete published cycle and keep its source tied to the recording.
        published_source, snapshot = self._published_simulation
        return snapshot if published_source is source else None

    def _simulation_leader_command(self, action, payload, client, stop_generation):
        if not self.simulating or self.config.algorithm != "subspace" or self.monitor_only:
            raise ValueError("领航输入仅适用于可控制的 Subspace 仿真")
        if payload.get("revision") != self.revision:
            raise ValueError("实验配置已更新，请重新选择领航机器人")
        running = self.mode == "running"
        if self.mode != "idle" and not running:
            raise ValueError("请先结束当前任务或解除急停")
        if running and (client != self.owner or stop_generation != self.stop_generation
                        or not self.output_allowed()):
            raise ValueError("当前页面没有有效的仿真控制权")
        if action == "simulation-leader-following":
            if running or type(payload.get("enabled")) is not bool:
                raise ValueError("请在待机时切换领航跟随模式")
            self.source.leader_following = payload["enabled"]
            if not self.source.leader_following:
                self.source.leader_inputs.clear()
            return
        if not self.source.leader_following:
            raise ValueError("请先启用领航跟随模式")
        name = payload.get("vehicleId")
        if not isinstance(name, str) or name not in self.config.vehicle_ids:
            raise ValueError("请选择当前实验中的机器人")
        if action == "simulation-leader-drag":
            if payload.get("running") is not running:
                raise ValueError("实验运行状态已改变，请重新拖动")
            x, y = payload.get("x"), payload.get("y")
            if any(type(value) not in (int, float) or not isfinite(value) for value in (x, y)):
                raise ValueError("拖动目标坐标必须为有限数值")
            self.source.drag_leader(name, x, y)
        elif action == "simulation-leader-velocity":
            inputs = restore_coefficients((), payload.get("velocity"))
            if len(inputs) != 2:
                raise ValueError("请提供世界坐标 X、Y 两个速度分量")
            self.source.leader_inputs[name] = inputs
        else:
            self.source.leader_inputs.pop(name, None)

    def _command(self, action, payload, client, stop_generation):
        if action == "switch-experiment":
            self._switch_experiment(payload.get("mode"))
        elif action in ("simulation-leader-following", "simulation-leader-drag",
                        "simulation-leader-velocity", "simulation-leader-clear"):
            self._simulation_leader_command(action, payload, client, stop_generation)
        elif self.simulating and action in ("connect", "disconnect"):
            raise ValueError("该操作适用于真实实验")
        elif action == "start_recording":
            if self.recording is not None:
                raise ValueError("已有录制正在进行")
            if self.source is None:
                raise ValueError("请先连接动捕")
            root, file_name, sample_hz, remember_directory = self.recording_library.settings(payload)
            source = self.source
            self.recording_error = ""
            self.recording = PoseRecording(
                root, (lambda: self._simulation_recording_snapshot(source)) if self.simulating else source.get_snapshot,
                source=self.experiment_mode if self.simulating else "mocap",
                ros_version=self.ros_version, topic_prefix=self.mocap_prefix,
                file_name=file_name, sample_hz=sample_hz, remember_directory=remember_directory)
        elif action == "stop_recording":
            if self.recording is not None:
                self.recording.stop_event.set()
        elif action == "save-config":
            if self.armed or self.loop is not None or self.mode == "estop":
                raise ValueError("请先停止实验控制并解除急停，再保存实验配置")
            save_config(payload.get("module"), payload.get("config"))
        elif action == "configure":
            if self.armed or self.loop is not None or self.mode == "estop":
                raise ValueError("请先停止实验控制并解除急停，再应用实验配置")
            config = configure(payload.get("module"), payload.get("config"))
            previews = formation_previews(config)
            if self.simulating:
                source = self._simulation_source(config)
                if self.recording is not None:
                    self.recording.stop_event.set()
                self.source = source
                self.trails = {}
            self.config, self.module = config, payload["module"]
            self.revision += 1
            self._formation_previews = previews
            self.actuators = {}
            self.last_actuations = {}
            self.stage = None
            self.elapsed = 0.0
            self.fault = ""
            self.mode = "idle"
            self._log("已应用 Python 配置的内存副本：" + self.module, "success")
        elif action == "connect":
            if self.source is not None:
                if payload:
                    raise ValueError("请先断开动捕，再更改连接设置")
                return
            version = payload.get("rosVersion", self.ros_version)
            prefix = payload.get("topicPrefix", self.mocap_prefix)
            ids = payload.get("rigidBodyIds", list(self.mocap_ids))
            discover = payload.get("discover", "rigidBodyIds" not in payload and bool(payload))
            if type(version) is not int or version not in (1, 2):
                raise ValueError("请选择 ROS 1 或 ROS 2")
            if type(discover) is not bool:
                raise ValueError("动捕发现设置必须为布尔值")
            if not isinstance(prefix, str) or not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", prefix.strip().rstrip("/")):
                raise ValueError("动捕话题前缀须为绝对 ROS 话题路径")
            if (not isinstance(ids, list) or not 0 < len(ids) <= 100
                    or any(not isinstance(name, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]{0,63}", name)
                           for name in ids) or len(set(ids)) != len(ids)):
                raise ValueError("请输入 1–100 个唯一的刚体编号，仅使用字母、数字和下划线")
            self.ros_version = version
            self.mocap_prefix = prefix.strip().rstrip("/")
            self.mocap_ids = tuple(ids)
            setup = os.environ.get("SWARM_LAB_ROS%d_SETUP" % version)
            args = (self.mocap_ids, self.mocap_prefix, self.mocap_timeout)
            if setup and self.source_factory is None and self.ros_connect is None:
                source = ProcessMocapSource(version, setup, *args, discover=discover)
            else:
                if self.ros_connect is not None:
                    self.ros_connect()
                elif version == 1:
                    connect_ros()
                if self.source_factory is not None:
                    source = self.source_factory(*args)
                else:
                    factory = FreshRosMocapSource if version == 1 else Ros2MocapSource
                    source = factory(*args, discover=discover)
            try:
                source.start()
            except Exception:
                source.stop()
                raise
            self.source = source
            self.trails = {}
            self._log("ROS %d 动捕已连接；正在接收发布的话题"
                      % self.ros_version, "success")
        elif action == "disconnect":
            self._halt("estop" if self.mode == "estop" else "idle")
            if self.recording is not None:
                self.recording.stop_event.set()
            if self.source:
                self.source.stop()
            self.source = None
            self.actuators = {}
            self.owner = None
            self._log("已断开动捕，已释放控制权")
        elif action == "start":
            config = self._planner_config()
            if self.simulating and self.source.leader_following:
                # Keep every edge for follower feedback and disable both modal task inputs for this run.
                control = replace(config.subspace_control, modes=None, coefficients=(), task_feedback=None)
                config = replace(config, name=config.name + "__leader_follower", subspace_control=control)
            self._start(build_swarm_planner(config), "running", client, stop_generation, experiment_config=config)
        elif action in ("move", "reset"):
            if payload.get("frame") != self.world_frame:
                raise ValueError("位置任务要求车辆反馈就绪，且目标与反馈使用相同世界坐标系")
            targets = payload.get("targets")
            bindings = payload.get("positioningVehicles", {})
            if "positioningAddresses" in payload:
                addresses = payload["positioningAddresses"]
                if not isinstance(addresses, dict) or "positioningVehicles" in payload:
                    raise ValueError("位置车辆连接设置格式无效")
                bindings = {name: {"model": "m5stack", "settings": {"address": address}}
                            for name, address in addresses.items()}
            models = {}
            if bindings or not isinstance(bindings, dict):
                if self.simulating or self.armed:
                    raise ValueError("请在真实实验待机时使用独立车型设置")
                models = resolve_positioning_models(self.config, targets, bindings)
            # Only physical vehicles require targets inside the configured arena.
            target_limits = float("inf") if self.simulating else self.arena_limits
            planner = PositionQueuePlanner(self._planner_config(), targets, target_limits,
                                           simultaneous=action == "reset", models=models)
            problem = self._feedback_problem(self.source.get_snapshot() if self.source else None,
                                             planner.vehicle_ids)
            if problem:
                raise ValueError(problem)
            self._start(planner, "resetting" if action == "reset" else "moving", client, stop_generation)
            self.trails.clear()
        elif action in ("stop", "estop"):
            had_actuators = bool(self.actuators)
            self._halt("estop" if action == "estop" or self.mode == "estop" else "idle")
            if not self.fault:
                self.owner = None
                if self.mode == "estop":
                    self._log("软件急停已锁定")
                elif had_actuators:
                    self._log("已发送停车指令并释放控制权")
                else:
                    self._log("当前没有由工作台控制的车辆")
        elif action == "clear-estop":
            if self.mode != "estop":
                raise ValueError("当前没有急停锁定")
            self.mode = "idle"
            self.fault = ""
            self._log("已解除软件急停，可启动新的仿真任务" if self.simulating
                      else "已解除软件急停，可手动启动新任务")
        elif action == "clear-trails":
            self.trails = {}
        else:
            raise ValueError("未知操作：" + action)

    def _tick(self):
        if self.armed and (self.interrupt.is_set()
                           or time.monotonic() - self.last_heartbeat > self.lease_timeout):
            self._halt("fault", "控制中断或页面心跳超时，已停车")
            self.owner = None
        if self.armed and not self._ready():
            self._halt("fault", self._feedback_error() + "，已停车")
        if self.loop is not None:
            self.elapsed = time.monotonic() - self.started_at
            duration = self.loop.duration_s
            if self.mode == "running" and duration is not None and self.elapsed >= duration:
                self._halt(reason="实验达到配置时长，已停车")
                return
            frame = self.loop.run_cycle()
            if frame is None:
                self._halt("fault", self._feedback_error() + "，已停车")
                return
            self.stage = frame.planner.subspace_topology_stage
            self.last_actuations = {name: result.sent for name, result in frame.actuations.items()}
            if not all(self.last_actuations.values()):
                self._halt("fault", "运动指令被中断或发送失败，已停车")
            elif self.positioning and self.positioning.completed:
                self._halt(reason="位置闭环任务完成，已停车")
            elif self.experiment_mode == "numerical" and not self.interrupt.is_set():
                self.source.advance(frame.dt, {name: frame.planner.commands[name] for name in frame.actuations})
            elif self.experiment_mode == "simulation" and not self.interrupt.is_set():
                leaders = {name: command for name, command in frame.planner.commands.items()
                           if command.is_leader} if self.mode == "running" and self.source.leader_following else None
                self.source.advance(frame.dt, leaders)

    def _publish(self):
        try:
            snapshot = self.source.get_snapshot() if self.source else None
        except Exception:
            snapshot = None
        self._published_simulation = (self.source, snapshot) if self.simulating else (None, None)
        if self.recording is not None and self.recording.finished.is_set():
            self._finish_recording(self.recording)
        def body_for(name, role, *, observation=False):
            state = snapshot.states.get(name) if snapshot else None
            valid = bool(state and state.valid)
            frame = state.frame_id if state else self.world_frame
            if observation and snapshot and snapshot.pose_frames is not None:
                valid = name in snapshot.pose_frames
                frame = snapshot.pose_frames.get(name, frame)
            trail = self.trails.setdefault(name, deque(maxlen=400))
            if valid and self.positioning is None:
                point = {"x": state.x, "y": state.y}
                if not trail or trail[-1] != point:
                    trail.append(point)
            body = {key: (float(getattr(state, key)) if state and isfinite(getattr(state, key)) else 0.0)
                    for key in ("x", "y", "z", "yaw", "vx", "vy")}
            body.update(id=name, role=role, online=valid, trail=list(trail),
                        frameId=frame, velocityAvailable=bool(state and state.valid),
                        udpSent=None if self.simulating else self.last_actuations.get(name),
                        tracked=bool(state and state.pose_ready))
            if observation and valid:
                body["poseHz"] = snapshot.pose_rates_hz.get(name)
            return body

        bodies = []
        leader_following = self.simulating and self.source.leader_following
        leader_inputs = self.source.leader_inputs if leader_following else {}
        for index, name in enumerate(self.config.vehicle_ids):
            role = "peer" if self.config.algorithm == "subspace" else (
                "leader" if self.config.topology.leader_mask[index] else "follower")
            if leader_following and self.positioning is None:
                role = "leader" if name in leader_inputs else "follower"
            bodies.append(body_for(name, role))
        roles = {body["id"]: body["role"] for body in bodies}
        observed_ids = sorted(snapshot.states) if snapshot and not self.simulating else ()
        mocap_bodies = [body_for(name, roles.get(name, "peer"), observation=True)
                        for name in observed_ids]
        if snapshot is not None:
            for name in self.trails.keys() - snapshot.states.keys() - roles.keys():
                del self.trails[name]
        motion = None
        if self.positioning and not self.positioning.completed:
            motion = {"targets": self.positioning.targets, "index": self.positioning.completed_count,
                      "progress": 0, "from": {"x": 0, "y": 0}}
        preview_stage = self.stage if self.stage is not None else 0
        with self.lock:
            self.view = dict(schemaVersion=1, connected=self.source is not None, armed=self.armed,
                             experimentMode=self.experiment_mode, mode=self.mode,
                             simulationLeaderFollowing=leader_following, simulationLeaders=plain(leader_inputs),
                             configModule=self.module, config=plain(self.config),
                             revision=self.revision, bodies=bodies, elapsed=self.elapsed,
                             events=list(self.events),
                             edges=[] if self.positioning else topology_edges(self.config, self.stage),
                             stage=self.stage, motion=motion, fault=self.fault,
                             formationPreview=self._formation_previews.get(preview_stage),
                             leaseOwner=self.owner, monitorOnly=self.monitor_only,
                             controlFeedbackProblem=self._feedback_problem(snapshot),
                             rosVersion=self.ros_version,
                             mocap=dict(topicPrefix=self.mocap_prefix, rigidBodyIds=self.mocap_ids,
                                        bodies=mocap_bodies),
                             recordingId=self.recording.metadata["run_id"] if self.recording else None,
                             activeRecording=(
                                 dict(fileName=self.recording.file_name,
                                      path=str(self.recording.directory.parent),
                                      sampleHz=self.recording.metadata["sample_hz"])
                                 if self.recording else None),
                             recordingOptions=self.recording_library.options(),
                             recordingStopping=bool(self.recording and self.recording.stop_event.is_set()),
                             recordingError=self.recording_error,
                             lastRecordingId=self.last_recording_id,
                             worldFrame=self.world_frame, arenaLimit=self.arena_limit,
                             arenaLimits=dict(x=self.arena_limits[0], y=self.arena_limits[1]),
                             mocapTimeoutS=self.mocap_timeout, leaseTimeoutS=self.lease_timeout)

    def _work(self):
        while not self.closed.is_set():
            try:
                action, payload, client, experiment_mode, stop_generation, future = self.commands.get(
                    timeout=0.02 if not self.loop else 0)
            except Empty:
                future = None
            if future is not None:
                if not future.set_running_or_notify_cancel():
                    continue
                try:
                    self._check_experiment_mode(experiment_mode)
                    self._command(action, payload, client, stop_generation)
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
        if self.recording is not None:
            self.recording.stop_event.set()
            self.recording.thread.join(timeout=2)
        if self.source:
            self.source.stop()

    def close(self):
        self.interrupt.set()
        self.closed.set()
        self.thread.join(timeout=5.0)
