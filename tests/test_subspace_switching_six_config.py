"""Six-peer common-subspace convergence and exactly four applied switches."""

from dataclasses import asdict
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from configs.switch_subspace_six_line import CONFIG
from run_experiment import _load_config
from swarm.application.planner_factory import build_swarm_planner
from swarm.domain.models import ControlFrame, MocapSnapshot, VehicleState
from swarm.domain.subspace import prepare_subspace, prepare_topology_schedule
from swarm.infrastructure.telemetry.recorder import ExperimentRecorder


class SixPeerSwitchConfigTest(unittest.TestCase):
    def test_loader_common_row_space_and_five_distinct_connected_topologies(self):
        self.assertIs(_load_config("switch_subspace_six_line"), CONFIG)
        CONFIG.validate()
        self.assertEqual(CONFIG.vehicle_ids, ("car1", "car2", "car3", "car5", "car6", "car8"))
        self.assertEqual(tuple(vehicle.address for vehicle in CONFIG.vehicles), (
            "10.1.1.81", "10.1.1.82", "10.1.1.83", "10.1.1.85", "10.1.1.86", "10.1.1.88",
        ))
        _, edges, modes = prepare_subspace(
            CONFIG.vehicle_ids, CONFIG.topology, CONFIG.subspace_control, CONFIG.control_space,
        )
        self.assertEqual(len(edges), 15)
        self.assertEqual(modes.shape, (12, 0))
        for edge in edges:
            np.testing.assert_allclose(edge.matrix, ((.2, -.4), (-.4, .8)), atol=1e-14)
            np.testing.assert_allclose(edge.matrix @ [1, -2], [1, -2], atol=1e-14)
            np.testing.assert_array_equal(edge.bias, [0, 0])
        schedule = prepare_topology_schedule(CONFIG.topology)
        self.assertEqual(schedule.starts, (0, 2, 4, 6, 8))
        self.assertIsNone(schedule.repeat_period_s)
        self.assertEqual(len(set(schedule.masks)), 5)
        self.assertEqual(schedule.select(1e6)[0], 4)
        for time_s, expected_stage in ((0, 0), (2, 1), (4, 2), (6, 3), (8, 4)):
            self.assertEqual(schedule.select(time_s)[0], expected_stage)
        for stage in CONFIG.topology.stages:
            visited = {CONFIG.vehicle_ids[0]}
            while True:
                expanded = visited | {name for pair in stage.active_edges if visited.intersection(pair)
                                      for name in pair}
                if expanded == visited:
                    break
                visited = expanded
            self.assertEqual(visited, set(CONFIG.vehicle_ids))

    def test_convergence_and_event_log_contain_exactly_four_switches(self):
        direction = np.array([1., -2.]) / np.sqrt(5)
        normal = np.array([2., 1.]) / np.sqrt(5)
        positions = (np.outer([-1., -.6, -.2, .2, .6, 1.], direction)
                     + np.outer([.03, -.02, .01, -.01, .02, -.03], normal) + [.3, .4])
        planner = build_swarm_planner(CONFIG)
        matrices = [edge.matrix.copy() for edge in planner.edges]
        biases = [edge.bias.copy() for edge in planner.edges]
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "run"
            recorder = ExperimentRecorder(directory, {"experiment": asdict(CONFIG)}, 1, 1)
            try:
                for index in range(1000):
                    snapshot = MocapSnapshot(index * .02, {
                        name: VehicleState(name, x=point[0], y=point[1], valid=True)
                        for name, point in zip(CONFIG.vehicle_ids, positions)
                    })
                    result = planner.step(snapshot, .02)
                    recorder.emit(ControlFrame(index * .02, .02, snapshot, result, {}))
                    velocities = np.array([[result.commands[name].vx, result.commands[name].vy]
                                           for name in CONFIG.vehicle_ids])
                    self.assertLessEqual(np.max(np.linalg.norm(velocities, axis=1)), .3 + 1e-12)
                    positions += .02 * velocities
            finally:
                recorder.close()
            records = [json.loads(line) for line in
                       (directory / "subspace_topology.jsonl").read_text().splitlines()]
            self.assertEqual([record["topology_stage"] for record in records], [0, 1, 2, 3, 4])
            self.assertEqual(len(records) - 1, 4)
            self.assertEqual([len(record["active_edges"]) for record in records], [6, 5, 5, 5, 15])
            for record, stage in zip(records, CONFIG.topology.stages):
                self.assertGreaterEqual(record["control_time_s"], stage.start_s)
                self.assertLess(record["control_time_s"] - stage.start_s, .020001)
        # The common row direction is constrained; identity stages can also alter
        # the orthogonal coordinates, and per-vehicle saturation can move the centroid.
        np.testing.assert_allclose(positions @ direction, np.mean(positions @ direction), atol=1e-8)
        self.assertTrue(np.all(np.isfinite(positions)))
        self.assertEqual(result.subspace_topology_stage, 4)
        self.assertTrue(all(sample.active for sample in result.subspace_samples))
        for edge, matrix, bias in zip(planner.edges, matrices, biases):
            np.testing.assert_array_equal(edge.matrix, matrix)
            np.testing.assert_array_equal(edge.bias, bias)


if __name__ == "__main__":
    unittest.main()
