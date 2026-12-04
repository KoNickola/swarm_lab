"""Recorded graph changes are marked at interpolated trajectory positions."""

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from matplotlib.figure import Figure

from tools.plot_trajectory import plot_trajectory


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class TrajectorySwitchMarkerTest(unittest.TestCase):
    def write_run(self, directory):
        with (directory / "trajectory.csv").open("w", newline="", encoding="utf-8") as output:
            writer = csv.DictWriter(output, fieldnames=("time_s", "vehicle_id", "x_m", "y_m"))
            writer.writeheader()
            writer.writerows(
                dict(time_s=time_s, vehicle_id="car1", x_m=2 * time_s, y_m=-time_s)
                for time_s in (0, 2, 4, 6)
            )
            writer.writerows(
                dict(time_s=time_s, vehicle_id="car8", x_m=10 + time_s, y_m=time_s / 2)
                for time_s in (2, 4)
            )
        records = [
            dict(time_s=0, control_time_s=0, active_edges=[["car1", "car8"]]),
            dict(time_s=1, control_time_s=.25, active_edges=[]),
            dict(time_s=2, control_time_s=.5, active_edges=[]),
            dict(time_s=3, control_time_s=.75, active_edges=[["car1", "car8"]]),
            dict(time_s=3.5, control_time_s=1, active_edges=[["car8", "car1"]]),
            dict(time_s=4, control_time_s=1.25, active_edges=[]),
            dict(time_s=6, control_time_s=1.5, active_edges=[["car1", "car8"]]),
        ]
        self.write_events(directory, records)

    def write_events(self, directory, records):
        (directory / "subspace_topology.jsonl").write_text(
            "".join(json.dumps(record) + "\n" for record in records), encoding="utf-8",
        )

    def capture_plot(self, directory, **options):
        captured = {}
        original = Figure.savefig

        def capture(figure, *args, **kwargs):
            axis = figure.axes[0]
            captured["points"] = {
                collection.get_gid(): collection.get_offsets().tolist()
                for collection in axis.collections
                if (collection.get_gid() or "").startswith("topology-switch-")
            }
            captured["legend"] = [text.get_text() for text in axis.get_legend().get_texts()]
            return original(figure, *args, **kwargs)

        with patch.object(Figure, "savefig", capture):
            plot_trajectory(directory, dpi=40, **options)
        return captured

    def test_marks_actual_event_time_and_skips_initial_or_unchanged_graphs(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            self.write_run(directory)
            captured = self.capture_plot(directory)
        self.assertEqual(captured["points"], {
            "topology-switch-car1": [[2, -1], [6, -3], [8, -4], [12, -6]],
            "topology-switch-car8": [[13, 1.5], [14, 2]],
        })
        self.assertEqual(captured["legend"].count("Topology switch"), 1)

    def test_cutoff_keeps_boundary_switch_and_does_not_extrapolate_positions(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            self.write_run(directory)
            captured = self.capture_plot(directory, max_time_s=4)
        self.assertEqual(captured["points"], {
            "topology-switch-car1": [[2, -1], [6, -3], [8, -4]],
            "topology-switch-car8": [[13, 1.5], [14, 2]],
        })

    def test_initial_topology_alone_has_no_switch_markers_or_legend_entry(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            self.write_run(directory)
            self.write_events(directory, [dict(time_s=0, active_edges=[["car1", "car8"]])])
            captured = self.capture_plot(directory)
        self.assertEqual(captured["points"], {})
        self.assertNotIn("Topology switch", captured["legend"])

    def test_cli_svg_contains_switch_markers_without_metadata_or_error_csv(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            self.write_run(directory)
            destination = directory / "switches.svg"
            result = subprocess.run([
                sys.executable, str(PROJECT_ROOT / "tools" / "plot_trajectory.py"),
                str(directory), "--output", str(destination),
            ], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            tree = ET.parse(destination)
            ids = {element.get("id") for element in tree.iter()}
            self.assertIn("topology-switch-car1", ids)
            self.assertIn("topology-switch-car8", ids)

    def test_invalid_event_times_and_duplicate_edges_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            self.write_run(directory)
            initial = dict(time_s=0, active_edges=[["car1", "car8"]])
            cases = [
                [],
                [dict(time_s=1, active_edges=[])],
                [initial, dict(time_s=float("nan"), active_edges=[])],
                [initial, dict(time_s=float("inf"), active_edges=[])],
                [initial, dict(time_s=-1, active_edges=[])],
                [initial, dict(time_s=2, active_edges=[]), dict(time_s=1, active_edges=[])],
                [dict(time_s=0, active_edges=[["car1", "car8"], ["car8", "car1"]])],
                [dict(time_s=0, active_edges=[["car1", "car1"]])],
            ]
            for records in cases:
                self.write_events(directory, records)
                with self.subTest(records=records), self.assertRaises(ValueError):
                    plot_trajectory(directory)


if __name__ == "__main__":
    unittest.main()
