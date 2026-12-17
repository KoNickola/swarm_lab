"""Web adapter contracts verified with in-memory mocap and chassis substitutes."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import http.client
import importlib
import json
import math
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import configs

from swarm.domain.models import ActuationResult, MocapSnapshot, VehicleState
from swarm.web_bridge import configuration
from swarm.web_bridge.configuration import catalog, configure, plain, topology_edges
from swarm.web_bridge.mocap import FreshRosMocapSource
from swarm.web_bridge.recording import RecordingLibrary
from swarm.web_bridge.positioning import POSITION_TOLERANCE_M, PositionQueuePlanner, PositioningFilter
from swarm.web_bridge.runtime import DeviceRuntime, _GatedDriver
from swarm.web_bridge.server import BridgeServer


def eventually(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError("condition did not become true")


class MemorySource:
    def __init__(self, ids, prefix, timeout):
        self.valid = True
        self.stopped = False
        self.states = {name: VehicleState(name, x=i * 0.4, y=0.2, valid=True,
                                         pose_ready=True, twist_ready=True)
                       for i, name in enumerate(ids)}

    def start(self):
        pass

    def stop(self):
        self.stopped = True

    def get_snapshot(self):
        return MocapSnapshot(time.time(), {name: replace(state, valid=self.valid)
                                          for name, state in self.states.items()})

    def all_valid(self):
        return self.valid


class MemoryActuator:
    def __init__(self, name):
        self.name = name
        self.commands = []
        self.stops = 0
        self.sent = True

    def execute(self, command, state, dt):
        self.commands.append(command)
        return ActuationResult(self.name, "ground_vehicle", {}, self.sent)

    def stop(self):
        self.stops += 1
        return self.sent


class MemoryTelemetry:
    def __init__(self, config):
        self.config = config
        self.closed = False
        self.frames = []

    def emit(self, frame):
        self.frames.append(frame)

    def close(self):
        self.closed = True


def memory_runtime(**kwargs):
    return DeviceRuntime(ros_connect=lambda: None, source_factory=MemorySource,
                         actuator_factory=lambda config, runtime: {
                             name: MemoryActuator(name) for name in config.vehicle_ids},
                         telemetry_factory=MemoryTelemetry, **kwargs)


class ConfigurationContractTests(unittest.TestCase):
    def test_projection_selection_uses_existing_planner_factory(self):
        from swarm.application.planner_factory import build_swarm_planner
        config = configure("bearing_three", {"algorithm": "bearing_projection",
                                            "formation_control": {"projection_k_p": 0.9}})
        self.assertEqual(type(build_swarm_planner(config)).__name__, "BearingProjectionFormationController")
        self.assertEqual(config.formation_control.projection_k_p, 0.9)

    def test_web_overrides_cannot_raise_the_physical_chassis_limit(self):
        base = configure("bearing_three")
        with self.assertRaises(ValueError):
            configure("bearing_three", {"ground_vehicle_control": {
                "max_speed_mps": base.ground_vehicle_control.max_speed_mps * 2}})

    def test_all_current_modules_round_trip_without_changing_functions(self):
        for entry in catalog():
            with self.subTest(module=entry["module"]):
                self.assertNotIn("error", entry)
                config = configure(entry["module"])
                self.assertEqual(plain(config), plain(configure(entry["module"], plain(config))))

    def test_override_is_memory_only(self):
        before = configure("bearing_three")
        changed = configure("bearing_three", {"runtime": {"control_hz": 30.0}})
        self.assertEqual(changed.runtime.control_hz, 30.0)
        self.assertEqual(configure("bearing_three").runtime.control_hz, before.runtime.control_hz)

    def test_real_six_car_schedule_and_matrix_overrides_are_preserved(self):
        config = configure("switch_subspace_six_line")
        rebuilt = configure("switch_subspace_six_line", plain(config))
        self.assertEqual(rebuilt.topology.stages, config.topology.stages)
        self.assertEqual(topology_edges(rebuilt, 1), [list(pair) for pair in config.topology.stages[1].active_edges])
        self.assertTrue(rebuilt.topology.stages[1].edge_overrides)

    def test_rejects_unknown_module_fields_nonfinite_and_vehicle_renaming(self):
        for module, overrides in [("../os", None), ("bearing_three", {"unknown": 1}),
                                  ("bearing_three", {"runtime": {"control_hz": float("nan")}}),
                                  ("bearing_three", {"name": "../outside"}),
                                  ("bearing_three", {"runtime": {"stop_on_loss_of_mocap": False}})]:
            with self.subTest(module=module, overrides=overrides), self.assertRaises((ValueError, TypeError)):
                configure(module, overrides)

    def test_callable_replacement_is_rejected(self):
        value = plain(configure("subspace_four_square"))
        value["subspace_control"]["coefficients"] = ["exec('x')"]
        with self.assertRaises((ValueError, TypeError)):
            configure("subspace_four_square", value)


class RuntimeContractTests(unittest.TestCase):
    def test_position_tasks_have_separate_recording_group_and_reject_concurrent_start(self):
        self.connect()
        self.runtime.request("move", {"frame": "world", "targets": [
            {"vehicleId": "car3", "x": 1, "y": 1}]}, client="operator")
        self.assertTrue(self.runtime.loop.telemetry.config.name.endswith("__positioning"))
        planner = self.runtime.positioning
        with self.assertRaises(ValueError):
            self.runtime.request("start", client="operator")
        self.assertIs(self.runtime.positioning, planner)
        self.runtime.request("stop", client="operator")

    def test_source_exception_stops_motion_and_keeps_status_worker_alive(self):
        self.connect()
        self.runtime.request("start", client="operator")
        def unavailable():
            raise RuntimeError("state source failed")
        self.runtime.source.get_snapshot = unavailable
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.assertTrue(self.runtime.thread.is_alive())
        self.assertTrue(all(a.stops for a in self.runtime.actuators.values()))
        self.assertTrue(all(not b["online"] for b in self.runtime.status()["bodies"]))

    def test_bearing_roles_follow_effective_leader_mask(self):
        runtime = memory_runtime(module="bearing_four")
        self.addCleanup(runtime.close)
        self.assertEqual([b["role"] == "leader" for b in runtime.status()["bodies"]],
                         list(runtime.config.topology.leader_mask))

    def setUp(self):
        self.runtime = memory_runtime(lease_timeout=0.35)
        self.addCleanup(self.runtime.close)

    def connect(self):
        self.runtime.request("connect", client="operator")

    def test_connect_does_not_send_motion(self):
        self.assertFalse(self.runtime.status()["connected"])
        self.connect()
        self.assertEqual(self.runtime.actuators, {})
        self.assertFalse(self.runtime.status()["armed"])

    def test_start_reports_the_vehicle_missing_feedback(self):
        self.connect()
        name = self.runtime.config.vehicle_ids[0]
        saved = self.runtime.source.states.pop(name)
        expected = "未收到实验车辆反馈：" + name
        eventually(lambda: self.runtime.status()["controlFeedbackProblem"] == expected)
        with self.assertRaisesRegex(ValueError, expected):
            self.runtime.request("start", client="operator")
        self.runtime.source.states[name] = saved
        self.assertTrue(self.runtime.request("start", client="operator")["armed"])

    def test_stop_reports_failed_datagram_and_can_be_retried(self):
        self.connect()
        self.runtime.request("start", client="operator")
        name = self.runtime.config.vehicle_ids[0]
        actuator = self.runtime.actuators[name]
        actuator.sent = False
        state = self.runtime.request("stop", client="operator")
        self.assertFalse(state["armed"])
        self.assertEqual(state["fault"], "停车 UDP 发送失败：" + name)
        self.assertEqual(state["events"][0]["message"], state["fault"])
        actuator.sent = True
        state = self.runtime.request("stop", client="operator")
        self.assertFalse(state["fault"])
        self.assertIsNone(state["leaseOwner"])
        self.assertFalse(state["armed"])

    def test_positioning_controls_only_present_target_vehicles(self):
        self.connect()
        self.runtime.source.states.pop("car7")
        with self.assertRaisesRegex(ValueError, "car7"):
            self.runtime.request("start", client="operator")
        targets = [{"vehicleId": name, "x": 0.9, "y": 0.2} for name in ("car3", "car6")]
        payload = {"frame": "world", "targets": targets}
        state = self.runtime.request("reset", payload, "operator")
        self.assertEqual(state["mode"], "resetting")
        self.assertEqual(set(self.runtime.actuators), {"car3", "car6"})
        eventually(lambda: all(actuator.commands for actuator in self.runtime.actuators.values()))
        self.runtime.source.states.pop("car6")
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.assertFalse(self.runtime.status()["armed"])
        self.assertTrue(all(actuator.stops for actuator in self.runtime.actuators.values()))

    def test_independent_vehicle_address_only_applies_to_position_task(self):
        self.connect()
        self.runtime.source.states["car2"] = VehicleState("car2", valid=True,
                                                           pose_ready=True, twist_ready=True)
        payload = {"frame": "world",
                   "targets": [{"vehicleId": "car2", "x": 0.5, "y": 0.2}]}
        with self.assertRaisesRegex(ValueError, "未知"):
            self.runtime.request("move", payload, "operator")
        with self.assertRaisesRegex(ValueError, "已分配"):
            self.runtime.request("move", {**payload, "positioningAddresses": {
                "car2": self.runtime.config.vehicles[0].address}}, "operator")
        with self.assertRaisesRegex(ValueError, "未收到"):
            self.runtime.request("move", {**payload, "targets": [
                {"vehicleId": "car8", "x": 0.5, "y": 0.2}],
                "positioningAddresses": {"car8": "10.1.1.88"}}, "operator")
        factory = self.runtime.actuator_factory
        with patch.object(self.runtime, "actuator_factory", wraps=factory) as create:
            state = self.runtime.request("move", {**payload, "positioningVehicles": {
                "car2": {"model": "m5stack", "settings": {"address": "10.1.1.82"}}}}, "operator")
            self.assertEqual(state["mode"], "moving")
            self.assertEqual(set(self.runtime.actuators), {"car2"})
            self.assertEqual(create.call_args.args[0].vehicles[0].address, "10.1.1.82")
            self.assertNotIn("car2", self.runtime.config.vehicle_ids)
            self.runtime.request("stop", client="operator")
            self.assertFalse(self.runtime.status()["armed"])

    def test_start_requires_client_and_rejects_parallel_control(self):
        self.connect()
        with self.assertRaisesRegex(ValueError, "页面标识"):
            self.runtime.request("start")
        self.runtime.request("start", client="operator")
        with self.assertRaises(ValueError):
            self.runtime.request("start", client="different-tab")

    def test_stop_cancels_start_during_actuator_setup(self):
        self.connect()
        factory = self.runtime.actuator_factory
        preparing, resume = Event(), Event()
        created = {}

        def delayed_factory(config, runtime):
            created.update(factory(config, runtime))
            preparing.set()
            resume.wait(2)
            return created

        with patch.object(self.runtime, "actuator_factory", delayed_factory), ThreadPoolExecutor(2) as executor:
            starting = executor.submit(self.runtime.request, "start", client="operator")
            self.assertTrue(preparing.wait(1))
            stopping = executor.submit(self.runtime.request, "stop", client="operator")
            try:
                eventually(lambda: self.runtime.stop_generation > 0)
            finally:
                resume.set()
            with self.assertRaisesRegex(ValueError, "停车请求取消"):
                starting.result()
            self.assertEqual(stopping.result()["mode"], "idle")
        self.assertFalse(self.runtime.status()["armed"])
        self.assertTrue(all(not actuator.commands for actuator in created.values()))

    def test_start_reuses_real_planner_and_stop_prevents_further_steps(self):
        self.connect()
        self.runtime.request("start", client="operator")
        eventually(lambda: any(a.commands for a in self.runtime.actuators.values()))
        self.runtime.request("stop", client="operator")
        count = sum(len(a.commands) for a in self.runtime.actuators.values())
        time.sleep(0.06)
        self.assertEqual(count, sum(len(a.commands) for a in self.runtime.actuators.values()))
        self.assertTrue(all(a.stops > 0 for a in self.runtime.actuators.values()))
        self.assertFalse(self.runtime.status()["armed"])

    def test_mocap_loss_latches_fault_and_does_not_resume(self):
        self.connect()
        self.runtime.request("start", client="operator")
        self.runtime.source.valid = False
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.runtime.source.valid = True
        count = sum(len(a.commands) for a in self.runtime.actuators.values())
        time.sleep(0.06)
        self.assertFalse(self.runtime.status()["armed"])
        self.assertEqual(count, sum(len(a.commands) for a in self.runtime.actuators.values()))

    def test_control_lease_expiry_stops_motion(self):
        self.connect()
        self.runtime.request("start", client="operator")
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.assertIn("心跳", self.runtime.status()["fault"])

    def test_emergency_stop_survives_disconnect_and_clear_does_not_start(self):
        self.connect()
        self.runtime.request("estop", client="operator")
        self.runtime.request("disconnect", client="operator")
        self.assertEqual(self.runtime.status()["mode"], "estop")
        self.runtime.request("clear-estop", client="operator")
        self.assertFalse(self.runtime.status()["armed"])

    def test_can_change_experiment_while_monitoring(self):
        self.connect()
        source = self.runtime.source
        state = self.runtime.request("configure", {"module": "bearing_two"})
        self.assertEqual(state["configModule"], "bearing_two")
        self.assertTrue(state["connected"])
        self.assertIs(self.runtime.source, source)
        self.assertEqual(len(state["bodies"]), 2)
        self.assertEqual(len(state["mocap"]["bodies"]), 3)

    def test_cannot_change_experiment_while_running(self):
        self.connect()
        self.runtime.request("start", client="operator")
        with self.assertRaises(ValueError):
            self.runtime.request("configure", {"module": "bearing_two"})
        self.assertEqual(self.runtime.status()["configModule"], "bearing_three")

    def test_udp_failure_stops_all(self):
        self.connect()
        factory = self.runtime.actuator_factory

        def failed_chassis(config, runtime):
            actuators = factory(config, runtime)
            actuators["car3"].sent = False
            return actuators

        with patch.object(self.runtime, "actuator_factory", failed_chassis):
            self.runtime.request("start", client="operator")
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.assertFalse(self.runtime.status()["armed"])
        self.assertTrue(all(a.stops for a in self.runtime.actuators.values()))

    def test_positioning_frame_and_bounds_are_validated_before_motion(self):
        self.connect()
        for payload in ({"frame": "other", "targets": [{"vehicleId": "car3", "x": 0, "y": 0}]},
                        {"frame": "world", "targets": [{"vehicleId": "car3", "x": 3, "y": 0}]}):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                self.runtime.request("move", payload, client="operator")
        self.assertTrue(all(not a.commands for a in self.runtime.actuators.values()))

    def test_rectangular_arena_validates_each_axis(self):
        self.runtime.request("connect", client="operator")
        self.assertEqual(self.runtime.status()["arenaLimits"], {"x": 2.5, "y": 2.0})
        source = self.runtime.source
        car = source.states["car3"]
        source.states["car3"] = replace(car, x=2.5, y=-2.0)
        self.assertTrue(self.runtime._ready())
        goal = {"vehicleId": "car3", "x": 2.5, "y": -2.0}
        PositionQueuePlanner(self.runtime.config, [goal], self.runtime.arena_limits)
        for outside in ({"x": 2.51}, {"y": -2.01}):
            with self.subTest(outside=outside):
                source.states["car3"] = replace(car, **outside)
                self.assertFalse(self.runtime._ready())
                with self.assertRaisesRegex(ValueError, "场地"):
                    PositionQueuePlanner(self.runtime.config, [{**goal, **outside}], self.runtime.arena_limits)

    def test_monitor_mode_cannot_start(self):
        runtime = memory_runtime(monitor_only=True)
        self.addCleanup(runtime.close)
        runtime.request("connect", client="operator")
        with self.assertRaises(ValueError):
            runtime.request("start", client="operator")

    def test_nonzero_driver_gate_closes_on_cancel_but_allows_stop(self):
        calls = []
        driver = _GatedDriver(SimpleNamespace(send=lambda value: calls.append(value) or True), self.runtime)
        self.assertFalse(driver.send({"front_left": 1}))
        self.assertTrue(driver.send({"front_left": 0}))
        self.assertEqual(calls, [{"front_left": 0}])


class PositioningTests(unittest.TestCase):
    def test_sequential_goals_use_measured_arrival_and_stop_other_vehicles(self):
        config = configure("bearing_three")
        source = MemorySource(config.vehicle_ids, "", 1)
        source.states["car3"].x = source.states["car3"].y = 0
        planner = PositionQueuePlanner(config, [{"vehicleId": "car3", "x": 0, "y": 0},
                                                {"vehicleId": "car6", "x": 0.8, "y": 0.8}])
        for _ in range(4):
            planner.step(source.get_snapshot(), 0.1)
        self.assertEqual(planner.index, 1)
        result = planner.step(source.get_snapshot(), 0.1)
        self.assertEqual(result.commands["car3"].vx, 0)
        self.assertLessEqual(math.hypot(result.commands["car6"].vx, result.commands["car6"].vy), config.runtime.command_speed_limit_mps + 1e-12)
        source.states["car6"].x = source.states["car6"].y = 0.8
        for _ in range(4):
            planner.step(source.get_snapshot(), 0.1)
        self.assertTrue(planner.completed)

    def test_parallel_arrival_rechecks_vehicles_and_uses_five_centimetres(self):
        config = configure("bearing_three")
        source = MemorySource(config.vehicle_ids, "", 1)
        planner = PositionQueuePlanner(config, [{"vehicleId": "car3", "x": 0.5, "y": 0.2},
                                                {"vehicleId": "car6", "x": 0.9, "y": 0.2}],
                                       simultaneous=True)
        first, second = source.states["car3"], source.states["car6"]
        result = planner.step(source.get_snapshot(), 0.1)
        self.assertGreater(result.commands["car3"].vx, 0)
        self.assertGreater(result.commands["car6"].vx, 0)
        self.assertEqual(result.commands["car7"].vx, 0)
        first.x = 0.46
        for _ in range(3):
            planner.step(source.get_snapshot(), 0.1)
        self.assertEqual(planner.completed_count, 1)
        first.vx = 0.06
        second.x = 0.86
        for _ in range(3):
            planner.step(source.get_snapshot(), 0.1)
        self.assertFalse(planner.completed)
        self.assertEqual(planner.completed_count, 1)
        first.vx = 0.0
        for _ in range(3):
            planner.step(source.get_snapshot(), 0.1)
        self.assertTrue(planner.completed)

    def test_positioning_timeout_is_not_interpolation_completion(self):
        config = configure("bearing_three")
        source = MemorySource(config.vehicle_ids, "", 1)
        planner = PositionQueuePlanner(config, [{"vehicleId": "car3", "x": 1, "y": 1}])
        with self.assertRaises(ValueError):
            planner.step(source.get_snapshot(), 61)

    def test_avoidance_cannot_move_inactive_vehicles_during_sequential_reset(self):
        config = configure("bearing_three")
        source = MemorySource(config.vehicle_ids, "", 1)
        planner = PositionQueuePlanner(config, [{"vehicleId": "car3", "x": 1, "y": 1}])
        result = planner.step(source.get_snapshot(), 0.02)
        def avoidance(snapshot, nominal):
            return replace(nominal, commands={name: replace(command, vx=0.2)
                                             for name, command in nominal.commands.items()})
        filtered = PositioningFilter(planner, SimpleNamespace(apply=avoidance)).apply(source.get_snapshot(), result)
        self.assertEqual(filtered.commands["car6"].vx, 0)
        self.assertEqual(filtered.commands["car3"].vx, 0.2)


class FreshMocapTests(unittest.TestCase):
    def test_pose_rate_counts_unique_messages_and_expires_without_twist(self):
        with patch("swarm.infrastructure.ros_mocap.rospy", SimpleNamespace()):
            source = FreshRosMocapSource(["car3"], "/vrpn", 0.1)
        pose = SimpleNamespace(header=SimpleNamespace(stamp=10.0, frame_id="world"),
            pose=SimpleNamespace(position=SimpleNamespace(x=0, y=0, z=0),
                                 orientation=SimpleNamespace(x=0, y=0, z=0, w=1)))
        with patch("swarm.web_bridge.mocap.time.monotonic", return_value=1.0):
            source._handle_pose("car3", pose)
            self.assertEqual(source.get_snapshot().pose_rates_hz, {})
        with patch("swarm.web_bridge.mocap.time.monotonic", return_value=1.01):
            source._handle_pose("car3", pose)
        pose.header.stamp = 10.02
        with patch("swarm.web_bridge.mocap.time.monotonic", return_value=1.02):
            source._handle_pose("car3", pose)
            snapshot = source.get_snapshot()
            self.assertAlmostEqual(snapshot.pose_rates_hz["car3"], 50)
            self.assertFalse(snapshot.states["car3"].valid)
        with patch("swarm.web_bridge.mocap.time.monotonic", return_value=1.2):
            self.assertEqual(source.get_snapshot().pose_rates_hz, {})
            pose.header.stamp = 10.2
            source._handle_pose("car3", pose)
            self.assertEqual(source.get_snapshot().pose_rates_hz, {})

    def test_pose_and_twist_expire_independently_and_replayed_stamps_do_not_refresh(self):
        with patch("swarm.infrastructure.ros_mocap.rospy", SimpleNamespace()):
            source = FreshRosMocapSource(["car3"], "/vrpn", 0.1)
        pose = SimpleNamespace(header=SimpleNamespace(stamp=1.0, frame_id="world"),
            pose=SimpleNamespace(position=SimpleNamespace(x=0, y=0, z=0),
                                 orientation=SimpleNamespace(x=0, y=0, z=0, w=1)))
        twist = SimpleNamespace(header=SimpleNamespace(stamp=1.0, frame_id="world"),
            twist=SimpleNamespace(linear=SimpleNamespace(x=0, y=0, z=0), angular=SimpleNamespace(x=0, y=0, z=0)))
        with patch("swarm.web_bridge.mocap.time.monotonic", return_value=1.0):
            source._handle_pose("car3", pose)
            source._handle_twist("car3", twist)
            self.assertTrue(source.all_valid())
        with patch("swarm.web_bridge.mocap.time.monotonic", return_value=1.2):
            source._handle_pose("car3", pose)
            source._handle_twist("car3", twist)
            self.assertFalse(source.all_valid())
            pose.header.stamp = 2.0
            source._handle_pose("car3", pose)
            self.assertFalse(source.all_valid())
            twist.header.stamp = 2.0
            twist.header.frame_id = "other"
            source._handle_twist("car3", twist)
            self.assertFalse(source.all_valid())


class SimulationRuntimeTests(unittest.TestCase):
    def test_numerical_run_ignores_platform_duration_without_overwriting_it(self):
        runtime = memory_runtime(experiment_mode="numerical")
        self.addCleanup(runtime.close)
        runtime.request("configure", {"module": "bearing_three", "config": {"runtime": {"duration_s": 0.1}}})
        runtime.request("start", client="operator")
        eventually(lambda: runtime.status()["elapsed"] > 0.2)
        self.assertTrue(runtime.status()["armed"])
        self.assertIsNone(runtime.loop.duration_s)
        runtime.request("stop")
        for mode in ("simulation", "real"):
            runtime.request("switch-experiment", {"mode": mode})
            if mode == "real":
                runtime.request("connect")
            runtime.request("start", client="operator")
            eventually(lambda: not runtime.status()["armed"])
            self.assertEqual(runtime.status()["mode"], "idle")
            self.assertEqual(runtime.config.runtime.duration_s, 0.1)

    def test_numerical_speed_is_independent_of_platform_limit(self):
        runtime = memory_runtime(module="subspace_two_y", experiment_mode="numerical")
        self.addCleanup(runtime.close)
        limit = runtime.config.runtime.command_speed_limit_mps
        initial = runtime.status()["bodies"][0]
        target = {"vehicleId": initial["id"], "x": initial["x"] + 2, "y": initial["y"]}
        for action in ("start", "move", "reset"):
            payload = {} if action == "start" else {"frame": "world", "targets": [target]}
            runtime.request(action, payload, "operator")
            telemetry = runtime.loop.telemetry
            eventually(lambda: len(telemetry.frames) >= 2)
            runtime.request("stop")
            state = telemetry.frames[1].snapshot.states[initial["id"]]
            self.assertGreater(math.hypot(state.vx, state.vy), limit, action)
        for mode in ("simulation", "real"):
            runtime.request("switch-experiment", {"mode": mode})
            if mode == "real":
                runtime.request("connect")
            runtime.request("start", client="operator")
            self.assertEqual(runtime.loop.planner.command_speed_limit_mps, limit)
            self.assertEqual(runtime.loop.velocity_filter.command_speed_limit_mps, limit)
            runtime.request("stop")

    def test_numerical_mode_integrates_final_velocity_without_chassis(self):
        runtime = memory_runtime(experiment_mode="simulation")
        self.addCleanup(runtime.close)
        initial = runtime.request("switch-experiment", {"mode": "numerical"})
        self.assertEqual(initial["experimentMode"], "numerical")
        with self.assertRaises(ValueError):
            runtime.request("start", client="operator", experiment_mode="simulation")
        with patch("swarm.web_bridge.runtime.build_actuators", side_effect=AssertionError):
            runtime.request("start", client="operator", experiment_mode="numerical")
            telemetry = runtime.loop.telemetry
            eventually(lambda: len(telemetry.frames) >= 4)
            runtime.request("stop")
        self.assertTrue(any(command.vy for command in telemetry.frames[0].planner.commands.values()))
        for frame, following in zip(telemetry.frames, telemetry.frames[1:]):
            for name, command in frame.planner.commands.items():
                previous = frame.snapshot.states[name]
                state = following.snapshot.states[name]
                self.assertEqual((state.vx, state.vy), (command.vx, command.vy))
                self.assertAlmostEqual(state.x, previous.x + command.vx * frame.dt)
                self.assertAlmostEqual(state.y, previous.y + command.vy * frame.dt)
                self.assertEqual(state.yaw, previous.yaw)
        self.assertTrue(all(body["vx"] == body["vy"] == 0 for body in runtime.status()["bodies"]))
        runtime.request("switch-experiment", {"mode": "real"})
        self.assertFalse(runtime.status()["connected"])

    def test_subspace_simulation_leaders_bypass_feedback_and_followers_keep_leader_edges(self):
        runtime = memory_runtime(module="subspace_two_y", experiment_mode="simulation")
        self.addCleanup(runtime.close)
        initial = runtime.status()
        leader, follower = (body["id"] for body in initial["bodies"])
        original_control = runtime.config.subspace_control

        def command(action, **payload):
            return runtime.request(action, dict(revision=initial["revision"], **payload), "operator", "simulation")

        command("simulation-leader-following", enabled=True)
        dragged = command("simulation-leader-drag", vehicleId=leader, x=-0.45, y=0.25, running=False)
        self.assertEqual(dragged["simulationLeaders"], {leader: None})
        self.assertEqual(dragged["bodies"][0]["role"], "leader")
        self.assertEqual(dragged["bodies"][0]["y"], 0.25)
        command("start")
        telemetry = runtime.loop.telemetry
        eventually(lambda: bool(telemetry.frames))
        frame = telemetry.frames[0]
        self.assertIsNone(telemetry.config.subspace_control.modes)
        self.assertEqual(telemetry.config.subspace_control.coefficients, ())
        self.assertIs(runtime.config.subspace_control, original_control)
        self.assertLess(frame.planner.commands[follower].vx, 0.0)
        self.assertEqual(frame.planner.commands[follower].vy, 0.0)
        self.assertGreater(frame.nominal_planner.commands[leader].vx, 0.0)
        self.assertEqual(frame.planner.commands[leader].vx, 0.0)
        self.assertEqual(frame.actuations[leader].platform, "simulation_leader")
        self.assertTrue(frame.planner.subspace_samples[0].active)

        vy = {"$time_function": {"kind": "segments", "repeat_s": None, "segments": [
            {"start_s": 0, "end_s": None, "value": 0.11, "ramp_s": 0, "curve": "step"},
        ]}}
        command("simulation-leader-velocity", vehicleId=leader, velocity=[0.04, vy])
        eventually(lambda: runtime.status()["bodies"][0]["y"] > 0.255)
        moving = runtime.status()["bodies"][0]
        self.assertEqual((moving["vx"], moving["vy"]), (0.04, 0.11))
        self.assertGreater(moving["x"], -0.45)

        command("simulation-leader-drag", vehicleId=leader, x=-0.3, y=-0.2, running=True)
        eventually(lambda: telemetry.frames[-1].snapshot.states[leader].y == -0.2)
        self.assertEqual(telemetry.frames[-1].planner.commands[leader].vy, 0.0)
        command("simulation-leader-clear", vehicleId=leader)
        eventually(lambda: not telemetry.frames[-1].planner.commands[leader].is_leader)
        self.assertEqual(runtime.status()["bodies"][0]["role"], "follower")
        command("stop")

    def test_reset_enables_car_avoidance_and_disables_live_plot_and_trails(self):
        runtime = memory_runtime(experiment_mode="simulation")
        self.addCleanup(runtime.close)
        state = runtime.status()
        targets = [{"vehicleId": body["id"], "x": body["x"] + 0.2, "y": body["y"]}
                   for body in state["bodies"]]
        state = runtime.request("reset", {"frame": "world", "targets": targets}, "operator", "simulation")
        self.assertEqual(state["mode"], "resetting")
        self.assertTrue(runtime.positioning.simultaneous)
        self.assertFalse(any(body["trail"] for body in state["bodies"]))
        effective_config = runtime.loop.telemetry.config
        self.assertFalse(effective_config.runtime.telemetry.live_plot_enabled)
        self.assertTrue(effective_config.obstacle_avoidance.enabled)
        self.assertTrue(effective_config.obstacle_avoidance.avoid_other_vehicles)

    def test_all_chassis_feed_measured_motion_back_into_the_position_loop(self):
        for controller_type in ("differential", "projected", "mecanum"):
            with self.subTest(controller_type=controller_type):
                runtime = memory_runtime(experiment_mode="simulation")
                self.addCleanup(runtime.close)
                configuration = runtime.request("configure", {
                    "module": "bearing_three", "config": {
                        "ground_vehicle_control": {"controller_type": controller_type},
                    },
                })
                first = configuration["bodies"][0]
                target = first["x"] + 0.1
                payload = {"frame": "world", "targets": [
                    {"vehicleId": first["id"], "x": target, "y": first["y"]},
                ]}
                with patch("swarm.web_bridge.runtime.ChassisSocketDriver") as udp:
                    runtime.request("move", payload, "operator", "simulation")
                    telemetry = runtime.loop.telemetry
                    def completed():
                        runtime.heartbeat("operator", "simulation")
                        return runtime.status()["mode"] == "idle"
                    eventually(completed, timeout=8.0)
                    udp.assert_not_called()
                self.assertTrue(telemetry.closed)
                self.assertFalse(telemetry.config.runtime.telemetry.live_plot_enabled)
                self.assertTrue(telemetry.config.name.endswith("__simulation__positioning"))
                frames = telemetry.frames
                self.assertNotEqual(frames[0].actuations[first["id"]].values["front_left"], 0)
                self.assertGreater(frames[1].snapshot.states[first["id"]].vx, 0)
                self.assertAlmostEqual(runtime.status()["bodies"][0]["x"], target, delta=POSITION_TOLERANCE_M)
                self.assertEqual(runtime.status()["bodies"][0]["vx"], 0.0)
                self.assertFalse(runtime.status()["armed"])


    def test_saves_only_explicit_recordings_and_replays_motion(self):
        with TemporaryDirectory() as root:
            config = configure("bearing_three")
            telemetry = replace(config.runtime.telemetry, record_root=root, live_plot_enabled=False)
            self.assertTrue(telemetry.record_enabled)
            config = replace(config, runtime=replace(config.runtime, telemetry=telemetry))
            archive = Path(root) / "archive"
            with patch("swarm.web_bridge.runtime.configure", return_value=config):
                runtime = DeviceRuntime(experiment_mode="simulation", recording_dirs=(archive,))
            try:
                self._verify_simulation_recording(runtime, Path(root), archive)
            finally:
                runtime.close()

    def _verify_simulation_recording(self, runtime, root, archive):
        def command(action, **payload):
            return runtime.request(action, payload, "operator", "simulation")

        command("start")
        eventually(lambda: runtime.status()["elapsed"] > 0)
        command("stop")
        self.assertEqual(list(root.iterdir()), [])

        state = command("start_recording", fileName="仿真轨迹", destination="archive-1", sampleHz=30)
        run_id = state["recordingId"]
        library = runtime.recording_library
        self.assertEqual(state["activeRecording"]["fileName"], "仿真轨迹.csv")
        output = archive / run_id / "仿真轨迹.csv"
        eventually(lambda: output.exists() and output.stat().st_size > 0)
        initial_size = output.stat().st_size
        self.assertEqual(library.list(run_id), [])
        initial = runtime.status()["bodies"][1]
        command("start")
        eventually(lambda: math.hypot(runtime.status()["bodies"][1]["x"] - initial["x"],
                                      runtime.status()["bodies"][1]["y"] - initial["y"]) > 0.005)
        command("stop")
        self.assertEqual(runtime.status()["recordingId"], run_id)
        eventually(lambda: output.stat().st_size > initial_size)
        command("stop_recording")
        eventually(lambda: runtime.status()["lastRecordingId"] == run_id)
        self.assertEqual(list(root.iterdir()), [archive])

        replay = library.read(run_id, None)
        metadata = replay["metadata"]
        self.assertEqual(metadata["streams"][0]["source"], "simulation")
        self.assertEqual(metadata["sample_hz"], 30)
        self.assertNotIn("ros_version", metadata)
        poses = [sample for sample in replay["samples"] if sample[1] == initial["id"]]
        self.assertTrue(all(pose[2] == "world" for pose in poses))
        self.assertGreater(len({tuple(pose[3:]) for pose in poses}), 1)
        self.assertEqual(library.list(None)[0]["run_id"], run_id)

        imported_id = library.import_recording(metadata, output.name, output.read_text(encoding="utf-8"))
        imported = library.read(imported_id, None)
        self.assertEqual(imported["metadata"]["streams"][0]["source"], "simulation")
        self.assertEqual(imported["samples"], replay["samples"])


class HttpContractTests(unittest.TestCase):
    def setUp(self):
        self.runtime = memory_runtime()
        self.server = BridgeServer(("127.0.0.1", 0), self.runtime)
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.runtime.close()

    def request(self, method, path, payload=None, **headers):
        connection = http.client.HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            connection.request(method, path, json.dumps(payload) if payload is not None else None,
                               {"Content-Type": "application/json", **headers})
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_get_is_read_only_and_post_requires_token_and_local_origin(self):
        code, session = self.request("GET", "/api/session")
        self.assertEqual(code, 200)
        self.assertFalse(self.runtime.status()["connected"])
        self.assertEqual(self.request("POST", "/api/command", {"action": "connect"})[0], 403)
        headers = {"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator"}
        self.assertEqual(self.request("POST", "/api/command", {"action": "connect"},
                                      Origin="https://untrusted.example", **headers)[0], 403)
        code, state = self.request("POST", "/api/command", {"action": "connect"}, **headers)
        self.assertEqual(code, 200)
        self.assertTrue(state["connected"])
        self.assertFalse(state["armed"])

    def test_experiment_switch_preserves_config_and_rejects_stale_commands(self):
        _, session = self.request("GET", "/api/session")
        real = {"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator",
                "X-Swarm-Mode": "real"}
        simulation = dict(real, **{"X-Swarm-Mode": "simulation"})
        code, before = self.request("POST", "/api/configure", {
            "module": "switch_subspace_six_line", "config": {"runtime": {"duration_s": 1.0}},
        }, **real)
        self.assertEqual(code, 200)
        code, state = self.request("POST", "/api/command", {
            "action": "switch-experiment", "mode": "simulation",
        }, **real)
        self.assertEqual(code, 200)
        self.assertEqual(state["experimentMode"], "simulation")
        self.assertEqual((state["revision"], state["config"]), (before["revision"], before["config"]))
        self.assertTrue(all(body["online"] for body in state["bodies"]))
        self.assertEqual(self.request("POST", "/api/command", {"action": "connect"}, **simulation)[0], 409)
        self.assertEqual(self.request("POST", "/api/command", {"action": "start"}, **simulation)[0], 200)
        eventually(lambda: self.runtime.status()["stage"] == 0)
        self.assertEqual(self.request("POST", "/api/command", {"action": "stop"}, **real)[0], 409)
        self.assertEqual(self.runtime.status()["mode"], "running")
        code, state = self.request("POST", "/api/command", {
            "action": "switch-experiment", "mode": "real",
        }, **simulation)
        self.assertEqual(code, 200)
        self.assertEqual(state["experimentMode"], "real")
        self.assertEqual((state["revision"], state["config"]), (before["revision"], before["config"]))
        self.assertFalse(state["connected"] or state["armed"])
        self.assertEqual(self.request("POST", "/api/command", {"action": "start"}, **simulation)[0], 409)

    def test_records_and_replays_pose_only_observations(self):
        def pose_only_snapshot():
            state = VehicleState("external_body", x=1.25, z=0.2, pose_ready=True)
            return MocapSnapshot(time.time(), {state.vehicle_id: state},
                                 {state.vehicle_id: "capture_frame"})

        _, session = self.request("GET", "/api/session")
        headers = {"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator"}
        with TemporaryDirectory() as root:
            self.runtime.recording_library = RecordingLibrary(root)
            self.assertEqual(self.request("POST", "/api/command", {"action": "connect"}, **headers)[0], 200)
            self.runtime.source.get_snapshot = pose_only_snapshot
            code, state = self.request("POST", "/api/command", {"action": "start_recording"}, **headers)
            self.assertEqual(code, 200)
            run_id = state["recordingId"]
            self.assertFalse(state["armed"])
            self.assertEqual(self.request("GET", "/api/recordings")[1]["runs"], [])
            eventually(lambda: (self.runtime.recording_library.root / run_id / "poses.csv").exists()
                       and (self.runtime.recording_library.root / run_id / "poses.csv").stat().st_size > 0)
            self.assertEqual(self.request("POST", "/api/command", {"action": "stop_recording"}, **headers)[0], 200)
            eventually(lambda: self.runtime.status()["lastRecordingId"] == run_id)
            code, run = self.request("GET", "/api/recordings/" + run_id)
            self.assertEqual(code, 200)
            self.assertEqual(run["metadata"]["status"], "completed")
            self.assertEqual(run["samples"][0][1:], ["external_body", "capture_frame", 1.25, 0, 0.2, 0])
            self.assertEqual(self.request("GET", "/api/recordings")[1]["runs"][0]["run_id"], run_id)
            self.assertFalse(self.runtime.actuators)

    def test_records_with_selected_name_directory_and_sample_rate(self):
        _, session = self.request("GET", "/api/session")
        headers = {"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator"}
        with TemporaryDirectory() as root:
            archive = Path(root) / "archive"
            self.runtime.recording_library = RecordingLibrary(root, [archive])
            _, state = self.request("POST", "/api/command", {"action": "connect"}, **headers)
            self.assertEqual(state["recordingOptions"]["destinations"][1]["path"], str(archive))
            options = {"action": "start_recording", "fileName": "外部实验.csv",
                       "destination": "archive-1", "sampleHz": 30}
            for invalid in ({"fileName": "../escape"}, {"destination": "/tmp"}, {"sampleHz": 60}):
                code, _ = self.request("POST", "/api/command", {**options, **invalid}, **headers)
                self.assertEqual(code, 409)
            code, state = self.request("POST", "/api/command", options, **headers)
            self.assertEqual(code, 200)
            run_id = state["recordingId"]
            output = archive / run_id / "外部实验.csv"
            eventually(lambda: output.exists() and output.stat().st_size > 0)
            self.request("POST", "/api/command", {"action": "stop_recording"}, **headers)
            eventually(lambda: self.runtime.status()["lastRecordingId"] == run_id)
            _, listed = self.request("GET", "/api/recordings")
            self.assertEqual(listed["runs"][0]["file_name"], output.name)
            code, replay = self.request("GET", "/api/recordings/" + run_id)
            self.assertEqual(code, 200)
            self.assertEqual(replay["metadata"]["sample_hz"], 30)
            self.assertTrue(replay["samples"])

    def test_custom_recording_directory_is_created_and_reopened_by_replay(self):
        _, session = self.request("GET", "/api/session")
        headers = {"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator"}
        with TemporaryDirectory() as temporary:
            record_root = Path(temporary) / "runs"
            custom = Path(temporary) / "实验归档" / "当天数据"
            self.runtime.recording_library = RecordingLibrary(record_root)
            self.assertEqual(self.request("POST", "/api/command", {"action": "connect"}, **headers)[0], 200)

            def record(**options):
                return self.request("POST", "/api/command", {"action": "start_recording", **options}, **headers)

            self.assertEqual(record(destinationPath="relative/path")[0], 409)
            self.assertEqual(record(destination="default", destinationPath=str(custom))[0], 409)
            self.assertFalse(custom.exists())
            code, state = record(destination="custom", destinationPath=str(custom), fileName="track")
            self.assertEqual(code, 200, state)
            run_id = state["recordingId"]
            output = custom / run_id / "track.csv"
            self.assertEqual(state["activeRecording"]["path"], str(custom))
            eventually(lambda: output.exists() and output.stat().st_size > 0)
            self.assertEqual(record(destinationPath=str(custom.parent))[0], 409)
            self.request("POST", "/api/command", {"action": "stop_recording"}, **headers)
            eventually(lambda: self.runtime.status()["lastRecordingId"] == run_id)

            reopened = RecordingLibrary(record_root)
            self.assertIn(custom, reopened.destinations.values())
            code, replay = self.request("GET", "/api/recordings/" + run_id)
            self.assertEqual(code, 200, replay)
            self.assertTrue(replay["samples"])
            self.assertEqual(reopened.read(run_id, None), replay)

            self.assertEqual(record(destinationPath=str(output))[0], 200)
            eventually(lambda: "无法在所选目录创建录制" in self.runtime.status()["recordingError"])
            self.assertNotIn(output, self.runtime.recording_library.destinations.values())

    def test_save_config_persists_python_without_applying_it(self):
        _, session = self.request("GET", "/api/session")
        headers = {"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator"}
        module = "web_save_fixture"
        module_path = "configs." + module
        source = (configuration._CONFIG_ROOT / "subspace_four_square.py").read_bytes()
        with TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / (module + ".py")
            path.write_bytes(source)
            self.addCleanup(sys.modules.pop, module_path, None)
            self.addCleanup(lambda: vars(configs).pop(module, None))
            with patch.object(configuration, "_CONFIG_ROOT", root), patch.object(configs, "__path__", [directory]):
                base = configuration.load_config(module)
                coefficient = base.subspace_control.coefficients[0]
                rate = base.runtime.control_hz + 1
                payload = {"module": module, "config": {"runtime": {"control_hz": rate}}}
                self.assertEqual(self.request("POST", "/api/config/save", payload)[0], 403)
                self.assertEqual(path.read_bytes(), source)
                revision = self.runtime.status()["revision"]
                code, state = self.request("POST", "/api/config/save", payload, **headers)
                self.assertEqual(code, 200, state)
                self.assertEqual(state["revision"], revision)
                self.assertEqual(state["configModule"], "bearing_three")
                self.assertEqual(self.request("GET", "/api/config?module=" + module)[1]
                                 ["config"]["runtime"]["control_hz"], rate)
                self.assertIs(configuration.load_config(module).subspace_control.coefficients[0],
                              coefficient)
                payload["config"]["runtime"]["control_hz"] = rate + 1
                self.assertEqual(self.request("POST", "/api/config/save", payload, **headers)[0], 200)
                written = path.read_bytes()
                self.assertTrue(written.startswith(source))
                self.assertEqual(written.count(b"# BEGIN WEB EXPERIMENT CONFIG"), 1)
                module_object = importlib.reload(sys.modules[module_path])
                self.assertEqual(module_object.CONFIG.runtime.control_hz, rate + 1)
                self.assertEqual(plain(module_object.CONFIG.subspace_control),
                                 plain(base.subspace_control))
                payload["config"]["runtime"]["control_hz"] = 0
                self.assertEqual(self.request("POST", "/api/config/save", payload, **headers)[0], 409)
                self.assertEqual(path.read_bytes(), written)

    def test_backend_reports_invalid_config_without_changing_active_config(self):
        _, session = self.request("GET", "/api/session")
        code, value = self.request("POST", "/api/configure", {"module": "../os"},
            **{"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator"})
        self.assertEqual(code, 409)
        self.assertIn("error", value)
        self.assertEqual(self.runtime.status()["configModule"], "bearing_three")


if __name__ == "__main__":
    unittest.main()
