"""Web adapter contracts verified with in-memory mocap and chassis substitutes."""

from dataclasses import replace
import http.client
import json
import math
from threading import Thread
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from swarm.domain.models import ActuationResult, MocapSnapshot, VehicleState
from swarm.web_bridge.configuration import catalog, configure, plain, topology_edges
from swarm.web_bridge.mocap import FreshRosMocapSource
from swarm.web_bridge.positioning import PositionQueuePlanner, PositioningFilter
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
        self.arm()
        self.runtime.request("move", {"frame": "world", "targets": [
            {"vehicleId": "car3", "x": 1, "y": 1}]}, client="operator")
        self.assertTrue(self.runtime.loop.telemetry.config.name.endswith("__positioning"))
        planner = self.runtime.positioning
        with self.assertRaises(ValueError):
            self.runtime.request("start", client="operator")
        self.assertIs(self.runtime.positioning, planner)
        self.runtime.request("stop", client="operator")

    def test_source_exception_stops_motion_and_keeps_status_worker_alive(self):
        self.arm()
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

    def arm(self):
        self.connect()
        self.runtime.request("arm", client="operator")

    def test_connect_and_arm_do_not_send_motion(self):
        self.assertFalse(self.runtime.status()["connected"])
        self.connect()
        self.assertEqual(self.runtime.actuators, {})
        self.runtime.request("arm", client="operator")
        self.assertTrue(self.runtime.status()["armed"])
        self.assertTrue(all(not actuator.commands for actuator in self.runtime.actuators.values()))

    def test_motion_requires_authorization_and_owner(self):
        self.connect()
        with self.assertRaises(ValueError):
            self.runtime.request("start", client="operator")
        self.runtime.request("arm", client="operator")
        with self.assertRaises(ValueError):
            self.runtime.request("start", client="different-tab")

    def test_start_reuses_real_planner_and_stop_prevents_further_steps(self):
        self.arm()
        self.runtime.request("start", client="operator")
        eventually(lambda: any(a.commands for a in self.runtime.actuators.values()))
        self.runtime.request("stop", client="operator")
        count = sum(len(a.commands) for a in self.runtime.actuators.values())
        time.sleep(0.06)
        self.assertEqual(count, sum(len(a.commands) for a in self.runtime.actuators.values()))
        self.assertTrue(all(a.stops > 0 for a in self.runtime.actuators.values()))
        self.assertFalse(self.runtime.status()["armed"])

    def test_mocap_loss_latches_fault_and_does_not_resume(self):
        self.arm()
        self.runtime.request("start", client="operator")
        self.runtime.source.valid = False
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.runtime.source.valid = True
        count = sum(len(a.commands) for a in self.runtime.actuators.values())
        time.sleep(0.06)
        self.assertFalse(self.runtime.status()["armed"])
        self.assertEqual(count, sum(len(a.commands) for a in self.runtime.actuators.values()))

    def test_control_lease_expiry_stops_motion(self):
        self.arm()
        self.runtime.request("start", client="operator")
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.assertIn("心跳", self.runtime.status()["fault"])

    def test_emergency_stop_survives_disconnect_and_clear_does_not_arm(self):
        self.arm()
        self.runtime.request("estop", client="operator")
        self.runtime.request("disconnect", client="operator")
        self.assertEqual(self.runtime.status()["mode"], "estop")
        self.runtime.request("clear-estop", client="operator")
        self.assertFalse(self.runtime.status()["armed"])

    def test_cannot_change_config_while_connected(self):
        self.connect()
        with self.assertRaises(ValueError):
            self.runtime.request("configure", {"module": "bearing_two"})
        self.assertEqual(self.runtime.status()["configModule"], "bearing_three")

    def test_udp_failure_stops_all(self):
        self.arm()
        self.runtime.actuators["car3"].sent = False
        self.runtime.request("start", client="operator")
        eventually(lambda: self.runtime.status()["mode"] == "fault")
        self.assertFalse(self.runtime.status()["armed"])
        self.assertTrue(all(a.stops for a in self.runtime.actuators.values()))

    def test_positioning_frame_and_bounds_are_validated_before_motion(self):
        self.arm()
        for payload in ({"frame": "other", "targets": [{"vehicleId": "car3", "x": 0, "y": 0}]},
                        {"frame": "world", "targets": [{"vehicleId": "car3", "x": 3, "y": 0}]}):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                self.runtime.request("move", payload, client="operator")
        self.assertTrue(all(not a.commands for a in self.runtime.actuators.values()))

    def test_monitor_mode_cannot_arm(self):
        runtime = memory_runtime(monitor_only=True)
        self.addCleanup(runtime.close)
        runtime.request("connect", client="operator")
        with self.assertRaises(ValueError):
            runtime.request("arm", client="operator")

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

    def test_backend_reports_invalid_config_without_changing_active_config(self):
        _, session = self.request("GET", "/api/session")
        code, value = self.request("POST", "/api/configure", {"module": "../os"},
            **{"X-Swarm-Token": session["token"], "X-Swarm-Client": "operator"})
        self.assertEqual(code, 409)
        self.assertIn("error", value)
        self.assertEqual(self.runtime.status()["configModule"], "bearing_three")


if __name__ == "__main__":
    unittest.main()
