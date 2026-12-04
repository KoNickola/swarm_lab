"""Switch-event recording and graph visibility during offline playback."""

import csv
from dataclasses import asdict, replace
import json
from math import isnan
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from configs.switch_subspace_four_line import CONFIG
from swarm.algorithms.obstacle_avoidance import ArtificialPotentialField
from swarm.application.planner_factory import build_swarm_planner
from swarm.domain.config import SubspaceTopologyStageConfig
from swarm.domain.models import ActuationResult, ControlFrame, MocapSnapshot, PlannerResult
from swarm.infrastructure.telemetry.recorder import ExperimentRecorder
from tools import plot_constraint_animation as animation
from tools import plot_constraint_animation_obstacle as obstacle_animation
from tools.plot_error_animation import _read_errors
from tools.postprocess import _plot, _read_rows
from tools.topology_playback import TopologyPlayback

from test_subspace_switching import make_snapshot


class SwitchingTelemetryTest(unittest.TestCase):
    def write_run(self, root, record_hz=100):
        stages = tuple(replace(stage, start_s=index / 20)
                       for index, stage in enumerate(CONFIG.topology.stages))
        stages += (SubspaceTopologyStageConfig(.15, ()),)
        config = replace(CONFIG, topology=replace(
            CONFIG.topology, stages=stages, repeat_period_s=None,
        ))
        planner = build_swarm_planner(config)
        snapshot = make_snapshot(dict(zip(config.vehicle_ids, ((0, 0), (1, 0), (1, 1), (0, 1)))))
        directory = Path(root) / "run"
        recorder = ExperimentRecorder(directory, {"experiment": asdict(config)}, record_hz, 1)
        try:
            for index in range(5):
                result = planner.step(snapshot, .05)
                actuations = {name: ActuationResult(name, "ground_vehicle", {}, True)
                              for name in config.vehicle_ids}
                recorder.emit(ControlFrame(index / 20, .05, snapshot, result, actuations))
        finally:
            recorder.close()
            recorder.close()
        return directory

    def test_events_are_recorded_even_between_csv_samples(self):
        with tempfile.TemporaryDirectory() as root:
            directory = self.write_run(root, record_hz=1)
            records = [json.loads(line) for line in (directory / "subspace_topology.jsonl").read_text().splitlines()]
            self.assertEqual([row["topology_stage"] for row in records], [0, 1, 2, 3])
            self.assertEqual([len(row["active_edges"]) for row in records], [4, 3, 3, 0])
            self.assertEqual([row["time_s"] for row in records], [0, .05, .1, .15])
            with (directory / "subspace_summary.csv").open() as source:
                rows = list(csv.DictReader(source))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["total_edges"], "6")
            self.assertEqual(rows[0]["active_edges"], "4")

    def test_csv_flags_empty_rms_and_error_curve_gaps(self):
        with tempfile.TemporaryDirectory() as root:
            directory = self.write_run(root)
            with (directory / "subspace_edges.csv").open() as source:
                rows = list(csv.DictReader(source))
            self.assertEqual(len(rows), 30)
            for row in rows:
                self.assertAlmostEqual(float(row["matrix_norm"]), 1.0)
                if row["active"] == "0":
                    self.assertEqual(row["normalized_error"], "")
                    self.assertEqual(row["residual_x"], "")
                    self.assertEqual(row["valid"], "0")
                    self.assertEqual(row["invalid_reason"], "inactive_topology")
            with (directory / "subspace_summary.csv").open() as source:
                summaries = list(csv.DictReader(source))
            self.assertEqual(summaries[-1]["active_edges"], "0")
            self.assertEqual(summaries[-1]["valid_edges"], "0")
            self.assertEqual(summaries[-1]["subspace_edge_rms"], "")
            rms, edges, _ = _read_errors(directory, None)
            self.assertTrue(isnan(rms[-1][1]))
            self.assertTrue(all(isnan(points[-1][1]) for points in edges.values()))
            _plot(directory, _read_rows(directory / "trajectory.csv"))
            self.assertTrue((directory / "analysis.png").is_file())
            self.assertTrue((directory / "edge_error.png").is_file())

    def test_static_and_bearing_frames_do_not_create_events(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "run"
            recorder = ExperimentRecorder(directory, {}, 1, 1)
            static_config = replace(CONFIG, topology=replace(CONFIG.topology, stages=(), repeat_period_s=None))
            snapshot = make_snapshot({name: (0, 0) for name in CONFIG.vehicle_ids})
            result = build_swarm_planner(static_config).step(snapshot, .02)
            recorder.emit(ControlFrame(0, .02, snapshot, result, {}))
            recorder.emit(ControlFrame(1, .02, MocapSnapshot(0), PlannerResult(0), {}))
            recorder.close()
            self.assertFalse((directory / "subspace_topology.jsonl").exists())

    def test_apf_preserves_activation_stage_and_control_time(self):
        snapshot = make_snapshot({name: (index, index) for index, name in enumerate(CONFIG.vehicle_ids)})
        result = build_swarm_planner(CONFIG).step(snapshot, .02)
        filtered = ArtificialPotentialField(replace(CONFIG.obstacle_avoidance, enabled=True), .3).apply(
            snapshot, result,
        )
        self.assertEqual(filtered.subspace_samples, result.subspace_samples)
        self.assertEqual(filtered.subspace_topology_stage, result.subspace_topology_stage)
        self.assertEqual(filtered.subspace_control_time_s, result.subspace_control_time_s)

    def test_playback_uses_recorded_wall_time_and_reverse_edge_references(self):
        with tempfile.TemporaryDirectory() as root:
            directory = self.write_run(root)
            edges = animation._read_edges(directory / "metadata.json", set(CONFIG.vehicle_ids))
            path = directory / "subspace_topology.jsonl"
            records = [json.loads(line) for line in path.read_text().splitlines()]
            records[1]["time_s"] = 20.05
            records[2]["time_s"] = 20.1
            records[3]["time_s"] = 20.15
            records[1]["active_edges"] = [pair[::-1] for pair in records[1]["active_edges"]]
            path.write_text("\n".join(json.dumps(record) for record in records) + "\n")
            playback = TopologyPlayback(directory, edges)
            self.assertEqual(len(playback.active_pairs(20)), 4)
            self.assertEqual(len(playback.active_pairs(20.05)), 3)
            self.assertEqual(len(playback.active_pairs(20.15)), 0)

    def test_legacy_static_playback_and_missing_scheduled_events(self):
        with tempfile.TemporaryDirectory() as root:
            directory = self.write_run(root)
            edges = animation._read_edges(directory / "metadata.json", set(CONFIG.vehicle_ids))
            (directory / "subspace_topology.jsonl").unlink()
            with self.assertRaisesRegex(ValueError, "requires subspace_topology"):
                TopologyPlayback(directory, edges)
            metadata_path = directory / "metadata.json"
            metadata = json.loads(metadata_path.read_text())
            del metadata["experiment"]["topology"]["stages"]
            del metadata["experiment"]["topology"]["repeat_period_s"]
            metadata_path.write_text(json.dumps(metadata))
            playback = TopologyPlayback(directory, edges)
            self.assertEqual(len(playback.active_pairs(0)), 6)
            self.assertEqual(len(playback.active_pairs(100)), 6)

    def test_both_constraint_animations_hide_edges_and_regions(self):
        with tempfile.TemporaryDirectory() as root:
            directory = self.write_run(root)
            for module in (animation, obstacle_animation):
                observations = []

                def capture(figure, update, durations_ms, output_path):
                    for index in range(len(durations_ms)):
                        update(index)
                        axis = figure.axes[0]
                        visible_edges = sum(line.get_visible() for line in axis.lines if line.get_zorder() == 3)
                        filled_region = len(axis.patches[0].get_path().vertices) > 0
                        observations.append((visible_edges, filled_region))

                with self.subTest(module=module.__name__), patch.object(module, "save_timed_gif", capture):
                    module.plot_constraint_animation(directory, fps=20, dpi=30)
                    self.assertEqual(observations[0], (4, True))
                    self.assertEqual(observations[1], (3, False))
                    self.assertEqual(observations[2], (3, False))
                    self.assertEqual(observations[-1], (0, False))


if __name__ == "__main__":
    unittest.main()
