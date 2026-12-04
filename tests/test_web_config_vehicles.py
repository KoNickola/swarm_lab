"""Vehicle mappings preserve slot semantics and protected references in memory."""

from pathlib import Path
import json
import unittest

from swarm.web_bridge.configuration import configure, plain


class WebVehicleMappingTests(unittest.TestCase):
    def test_bearing_slot_replacement_preserves_matrix_role_and_python_file(self):
        path = Path(__file__).resolve().parents[1] / "configs/bearing_three.py"
        before = path.read_bytes()
        base = configure("bearing_three")
        for algorithm in ("bearing", "bearing_projection"):
            value = plain(base)
            value["algorithm"] = algorithm
            value["vehicles"][0]["vehicle_id"] = "car9"
            value["leader_target_velocities"]["car9"] = value["leader_target_velocities"].pop("car3")
            value["vehicles"][0]["address"] = "10.1.1.89"
            restored = configure("bearing_three", value)
            self.assertEqual(restored.vehicle_ids, ("car9", "car6", "car7"))
            self.assertEqual(restored.topology, base.topology)
            self.assertEqual(restored.vehicles[0].role, base.vehicles[0].role)
            self.assertEqual(restored.vehicles[0].address, "10.1.1.89")
            self.assertEqual(set(restored.leader_target_velocities), {"car9"})
        self.assertEqual(configure("bearing_three").vehicle_ids, base.vehicle_ids)
        self.assertEqual(path.read_bytes(), before)

    def test_id_swap_uses_slots_without_losing_leader_reference(self):
        base = configure("bearing_three")
        vehicles = plain(base)["vehicles"]
        vehicles[0]["vehicle_id"], vehicles[1]["vehicle_id"] = "car6", "car3"
        restored = configure("bearing_three", {"vehicles": vehicles})
        self.assertEqual(restored.vehicle_ids, ("car6", "car3", "car7"))
        self.assertEqual(restored.leader_target_velocities["car6"], base.leader_target_velocities["car3"])
        self.assertEqual(restored.vehicles[0].address, base.vehicles[0].address)

    def test_subspace_stage_edges_and_weight_overrides_follow_mapping(self):
        base = configure("switch_subspace_six_line")
        ids = ["robot%d" % i for i in range(len(base.vehicles))]
        vehicles = plain(base)["vehicles"]
        for vehicle, name in zip(vehicles, ids):
            vehicle["vehicle_id"] = name
        restored = configure("switch_subspace_six_line", {"vehicles": vehicles})
        mapping = dict(zip(base.vehicle_ids, ids))
        for old, new in zip(base.topology.edges, restored.topology.edges):
            self.assertEqual((new.source_id, new.target_id), (mapping[old.source_id], mapping[old.target_id]))
            self.assertEqual(new.matrix, old.matrix)
        for old, new in zip(base.topology.stages, restored.topology.stages):
            self.assertEqual(new.active_edges, tuple(tuple(mapping[node] for node in pair) for pair in old.active_edges))
            self.assertEqual(new.start_s, old.start_s)
            for old_edge, new_edge in zip(old.edge_overrides, new.edge_overrides):
                self.assertEqual((new_edge.source_id, new_edge.target_id),
                                 (mapping[old_edge.source_id], mapping[old_edge.target_id]))
                self.assertEqual(new_edge.matrix, old_edge.matrix)

    def test_leader_callable_is_remapped_by_slot_and_cannot_be_changed(self):
        base = configure("bearing_leader_motion")
        value = plain(base)
        old_id = base.vehicle_ids[0]
        value["vehicles"][0]["vehicle_id"] = "car9"
        value["leader_target_velocities"]["car9"] = value["leader_target_velocities"].pop(old_id)
        restored = configure("bearing_leader_motion", value)
        self.assertIs(restored.leader_target_velocities["car9"], base.leader_target_velocities[old_id])
        value["leader_target_velocities"]["car9"]["function"] = {"$callable": "os.system"}
        with self.assertRaises(ValueError):
            configure("bearing_leader_motion", value)

    def test_task_goal_ids_follow_mapping_and_task_parameters_are_editable(self):
        base = configure("flyingwing")
        vehicles = plain(base)["vehicles"]
        for i, vehicle in enumerate(vehicles):
            vehicle["vehicle_id"] = "robot%d" % i
        restored = configure("flyingwing", {"vehicles": vehicles})
        program = plain(restored.subspace_control.task_feedback)
        original = plain(base.subspace_control.task_feedback)
        self.assertNotEqual(program, original)
        self.assertNotIn('"car', json.dumps(program))
        round_trip = plain(restored)
        self.assertEqual(plain(configure("flyingwing", round_trip)), round_trip)
        round_trip["subspace_control"]["task_feedback"]["mode_speed_limit"] += 0.01
        edited = configure("flyingwing", round_trip)
        self.assertEqual(edited.subspace_control.task_feedback.mode_speed_limit,
                         restored.subspace_control.task_feedback.mode_speed_limit + 0.01)

    def test_rejects_empty_duplicate_unsafe_ids_and_vehicle_count_changes(self):
        base = configure("bearing_three")
        for bad_id in ("", "car6", "9", "car/9", "../car9", "car9\n", "car 9"):
            with self.subTest(id=bad_id), self.assertRaises(ValueError):
                vehicles = plain(base)["vehicles"]
                vehicles[0]["vehicle_id"] = bad_id
                configure("bearing_three", {"vehicles": vehicles})
        with self.assertRaises(ValueError):
            configure("bearing_three", {"vehicles": plain(base)["vehicles"][:-1]})

    def test_runtime_publishes_new_ids_and_edges_without_connecting(self):
        from swarm.web_bridge.runtime import DeviceRuntime
        runtime = DeviceRuntime(monitor_only=True)
        self.addCleanup(runtime.close)
        vehicles = plain(runtime.config)["vehicles"]
        vehicles[0]["vehicle_id"] = "car9"
        status = runtime.request("configure", {
            "module": "bearing_three", "config": {"vehicles": vehicles}}, client="mapping-test")
        self.assertEqual([body["id"] for body in status["bodies"]], ["car9", "car6", "car7"])
        self.assertTrue(any("car9" in edge for edge in status["edges"]))
        self.assertFalse(status["connected"])
        self.assertFalse(status["armed"])


if __name__ == "__main__":
    unittest.main()
