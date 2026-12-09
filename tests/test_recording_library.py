"""Verify that the recording library adapts historical experiment trajectories."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from swarm.web_bridge.recording import RecordingLibrary


class RecordingLibraryTests(unittest.TestCase):
    def test_legacy_trajectory_uses_recorded_pose_and_leaves_files_unchanged(self):
        with TemporaryDirectory() as root:
            directory = Path(root) / "bearing_three" / "bearing_three_20260724_170957"
            directory.mkdir(parents=True)
            metadata_file = directory / "metadata.json"
            metadata_file.write_text(json.dumps({
                "schema_version": 2,
                "created_at": "2026-07-24T17:09:57",
                "experiment": {"name": "bearing_three", "runtime": {"telemetry": {"record_hz": 10}}},
            }), encoding="utf-8")
            trajectory = directory / "trajectory.csv"
            contents = ("time_s,vehicle_id,x_m,y_m,z_m,yaw_rad,bearing_error\n"
                        "0,car3,0.5,0.6,0.1,0.7,20\n"
                        "0.1,car3,0.55,0.65,0.1,0.8,15\n"
                        "0.2,car3,")
            trajectory.write_text(contents, encoding="utf-8")

            library = RecordingLibrary(root)
            record, = library.list(None)
            self.assertEqual(record["recording_name"], "bearing_three")
            self.assertEqual(record["status"], "legacy")
            self.assertEqual(record["sample_hz"], 10)
            self.assertEqual(record["storage_path"], {
                "root": str(Path(root).resolve()), "group": "bearing_three", "run": directory.name,
            })
            replay = library.read(record["run_id"], None)
            self.assertEqual(replay["metadata"]["duration_s"], 0.1)
            self.assertEqual(replay["samples"], [
                [0, "car3", "", 0.5, 0.6, 0.1, 0.7],
                [0.1, "car3", "", 0.55, 0.65, 0.1, 0.8],
            ])
            self.assertEqual(trajectory.read_text(encoding="utf-8"), contents)

    def test_legacy_trajectory_includes_measured_velocity_when_available(self):
        with TemporaryDirectory() as root:
            directory = Path(root) / "subspace" / "run"
            directory.mkdir(parents=True)
            (directory / "metadata.json").write_text(json.dumps({
                "created_at": "2026-07-24T17:09:57", "experiment": {"name": "subspace"},
            }), encoding="utf-8")
            (directory / "trajectory.csv").write_text(
                "time_s,vehicle_id,x_m,y_m,z_m,yaw_rad,measured_vx_mps,measured_vy_mps\n"
                "0,car1,1,2,3,0,0.3,0.4\n"
                "0.1,car1,1,2,3,0,,\n", encoding="utf-8")
            library = RecordingLibrary(root)
            record, = library.list(None)
            self.assertEqual(library.read(record["run_id"], None)["samples"], [
                [0, "car1", "", 1, 2, 3, 0, 0.3, 0.4],
                [0.1, "car1", "", 1, 2, 3, 0],
            ])
