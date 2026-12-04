"""Static XY plotting, time selection, and subspace postprocess output."""

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from matplotlib.figure import Figure
from PIL import Image

from swarm.infrastructure.telemetry.recorder import CSV_COLUMNS
from tools.plot_trajectory import plot_trajectory


PROJECT_ROOT = Path(__file__).resolve().parents[1]


def write_csv(path, columns, rows):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


class StaticTrajectoryPlotTest(unittest.TestCase):
    def test_sorts_samples_clips_time_and_marks_retained_endpoints(self):
        rows = [
            dict(time_s=2, vehicle_id="car8", x_m=4, y_m=-1),
            dict(time_s=1, vehicle_id="car1", x_m=1, y_m=2),
            dict(time_s=0, vehicle_id="car8", x_m=2, y_m=-2),
            dict(time_s=2, vehicle_id="car1", x_m=2, y_m=4),
            dict(time_s=0, vehicle_id="car1", x_m=0, y_m=0),
        ]
        captured = {}
        original = Figure.savefig

        def capture(figure, *args, **kwargs):
            axis = figure.axes[0]
            captured["lines"] = [(line.get_label(), list(line.get_xdata()), list(line.get_ydata()))
                                 for line in axis.lines]
            captured["endpoints"] = [collection.get_offsets().tolist() for collection in axis.collections]
            captured["aspect"] = axis.get_aspect()
            captured["legend"] = [text.get_text() for text in axis.get_legend().get_texts()]
            return original(figure, *args, **kwargs)

        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            write_csv(directory / "trajectory.csv", ("time_s", "vehicle_id", "x_m", "y_m"), rows)
            with patch.object(Figure, "savefig", capture):
                result = plot_trajectory(directory, dpi=80, max_time_s=1)
            self.assertEqual(result, directory / "trajectory.png")
            with Image.open(result) as image:
                self.assertEqual(image.format, "PNG")
                self.assertEqual(image.size, (640, 480))
        self.assertEqual(captured["lines"], [("car1", [0, 1], [0, 2]), ("car8", [2], [-2])])
        self.assertEqual(captured["endpoints"], [[[0, 0]], [[1, 2]], [[2, -2]], [[2, -2]]])
        self.assertEqual(captured["aspect"], 1)
        self.assertEqual(captured["legend"], ["car1", "car8", "Start", "End"])

    def test_cli_accepts_minimal_csv_and_creates_custom_svg_directory(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            write_csv(directory / "trajectory.csv", ("time_s", "vehicle_id", "x_m", "y_m"), [
                dict(time_s=0, vehicle_id="car1", x_m=0, y_m=0),
                dict(time_s=1, vehicle_id="car1", x_m=1, y_m=-2),
            ])
            destination = directory / "figures" / "path.svg"
            result = subprocess.run([
                sys.executable, str(PROJECT_ROOT / "tools" / "plot_trajectory.py"),
                str(directory), "--output", str(destination), "--max-time-s", "1",
            ], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("<svg", destination.read_text())
            self.assertIn(str(destination), result.stdout)

    def test_empty_window_nonfinite_data_and_invalid_parameters_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            columns = ("time_s", "vehicle_id", "x_m", "y_m")
            write_csv(directory / "trajectory.csv", columns, [dict(time_s=2, vehicle_id="car1", x_m=0, y_m=0)])
            for options in ({"max_time_s": 1}, {"max_time_s": -1}, {"max_time_s": float("nan")},
                            {"max_time_s": float("inf")}, {"dpi": 0}):
                with self.subTest(options=options), self.assertRaises(ValueError):
                    plot_trajectory(directory, **options)
            for values in ((0, float("nan"), 0), (0, 0, float("inf")), (-1, 0, 0)):
                write_csv(directory / "trajectory.csv", columns, [
                    dict(time_s=values[0], vehicle_id="car1", x_m=values[1], y_m=values[2]),
                ])
                with self.subTest(values=values), self.assertRaises(ValueError):
                    plot_trajectory(directory)
            write_csv(directory / "trajectory.csv", columns, [])
            with self.assertRaisesRegex(ValueError, "no samples"):
                plot_trajectory(directory)
            self.assertFalse((directory / "trajectory.png").exists())

    def test_subspace_postprocess_adds_trajectory_and_preserves_full_record_statistics(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            rows = []
            for time_s in (0, 1, 2):
                for vehicle_id, offset in (("car1", 0), ("car8", 1)):
                    row = dict.fromkeys(CSV_COLUMNS, 0)
                    row.update(time_s=time_s, vehicle_id=vehicle_id, x_m=time_s + offset,
                               y_m=-2 * time_s, command_sent=1)
                    rows.append(row)
            write_csv(directory / "trajectory.csv", CSV_COLUMNS, rows)
            write_csv(directory / "subspace_summary.csv", ("time_s", "subspace_edge_rms"), [
                dict(time_s=0, subspace_edge_rms=.2), dict(time_s=1, subspace_edge_rms=.1),
                dict(time_s=2, subspace_edge_rms=0),
            ])
            write_csv(directory / "subspace_edges.csv",
                      ("time_s", "source_id", "target_id", "valid", "normalized_error"), [
                          dict(time_s=time_s, source_id="car1", target_id="car8", valid=1,
                               normalized_error=value)
                          for time_s, value in ((0, .2), (1, .1), (2, 0))
                      ])
            result = subprocess.run([
                sys.executable, str(PROJECT_ROOT / "tools" / "postprocess.py"),
                str(directory), "--max-time-s", "1",
            ], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            for name in ("trajectory.png", "analysis.png", "edge_error.png", "analysis.json"):
                self.assertTrue((directory / name).is_file(), name)
            metrics = json.loads((directory / "analysis.json").read_text())
            self.assertEqual(metrics["vehicles"]["car1"]["samples"], 3)
            self.assertEqual(metrics["vehicles"]["car1"]["duration_s"], 2)


if __name__ == "__main__":
    unittest.main()
