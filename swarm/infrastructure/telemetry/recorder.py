"""Rate-limited CSV recording with compact experiment metadata."""

from __future__ import annotations

import csv
import json
from dataclasses import asdict
from math import degrees
from pathlib import Path
from typing import Any, Dict, Optional, TextIO

from swarm.domain.models import ControlFrame
from swarm.infrastructure.telemetry.bearing_metrics import bearing_angle_error_rad


CSV_COLUMNS = (
    "time_s",
    "mocap_time_s",
    "vehicle_id",
    "x_m",
    "y_m",
    "z_m",
    "yaw_rad",
    "target_vx_mps",
    "target_vy_mps",
    "target_vz_mps",
    "measured_vx_mps",
    "measured_vy_mps",
    "measured_vz_mps",
    "target_heading_rad",
    "target_speed_mps",
    "measured_speed_mps",
    "speed_command_mps",
    "angle_command",
    "front_left_command",
    "front_right_command",
    "rear_left_command",
    "rear_right_command",
    "command_sent",
)

BEARING_EDGE_COLUMNS = (
    "time_s",
    "mocap_time_s",
    "source_id",
    "target_id",
    "desired_x",
    "desired_y",
    "desired_z",
    "actual_x",
    "actual_y",
    "actual_z",
    "bearing_valid",
    "bearing_error_rad",
    "bearing_error_deg",
)


class ExperimentRecorder:
    """Persist a small analysis-ready subset instead of every 50 Hz frame."""

    def __init__(
        self,
        run_directory: Path,
        metadata: Dict[str, Any],
        record_hz: float,
        flush_interval_s: float,
    ) -> None:
        run_directory.mkdir(parents=True, exist_ok=False)
        self.run_directory = run_directory
        self.interval = 1.0 / max(record_hz, 1e-6)
        self.flush_interval_s = max(0.1, flush_interval_s)
        self._subspace_files = []
        self._subspace_edge_writer = None
        self._subspace_summary_writer = None
        self._topology_file = None
        self._last_topology_stage = None
        self._last_topology_control_time = None
        self._task_file = None
        self._first_time: Optional[float] = None
        self._next_record_time: Optional[float] = None
        self._last_flush_time: Optional[float] = None
        self._file: TextIO = (run_directory / "trajectory.csv").open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=CSV_COLUMNS)
        self._writer.writeheader()
        self._bearing_file: TextIO = (
            run_directory / "bearing_edges.csv"
        ).open("w", newline="", encoding="utf-8")
        self._bearing_writer = csv.DictWriter(
            self._bearing_file,
            fieldnames=BEARING_EDGE_COLUMNS,
        )
        self._bearing_writer.writeheader()
        with (run_directory / "metadata.json").open("w", encoding="utf-8") as metadata_file:
            json.dump(metadata, metadata_file, indent=2, ensure_ascii=False)

    def emit(self, frame: ControlFrame) -> None:
        if self._first_time is None:
            self._first_time = frame.monotonic_time
            self._next_record_time = frame.monotonic_time
            self._last_flush_time = frame.monotonic_time
        elapsed = frame.monotonic_time - self._first_time
        # Switch events are inspected before the regular CSV rate limit.
        self._record_topology(frame, elapsed)
        if self._next_record_time is not None and frame.monotonic_time < self._next_record_time:
            return
        self._next_record_time = frame.monotonic_time + self.interval
        for vehicle_id, state in frame.snapshot.states.items():
            if not state.valid:
                continue
            command = frame.planner.commands.get(vehicle_id)
            actuation = frame.actuations.get(vehicle_id)
            if command is None or actuation is None:
                continue
            values = actuation.values
            self._writer.writerow(
                {
                    "time_s": "%.6f" % elapsed,
                    "mocap_time_s": "%.9f" % frame.snapshot.timestamp,
                    "vehicle_id": vehicle_id,
                    "x_m": "%.6f" % state.x,
                    "y_m": "%.6f" % state.y,
                    "z_m": "%.6f" % state.z,
                    "yaw_rad": "%.6f" % state.yaw,
                    "target_vx_mps": "%.6f" % command.vx,
                    "target_vy_mps": "%.6f" % command.vy,
                    "target_vz_mps": "%.6f" % command.vz,
                    "measured_vx_mps": "%.6f" % state.vx,
                    "measured_vy_mps": "%.6f" % state.vy,
                    "measured_vz_mps": "%.6f" % state.vz,
                    "target_heading_rad": "%.6f" % values.get("target_heading", 0.0),
                    "target_speed_mps": "%.6f" % values.get("target_speed", 0.0),
                    "measured_speed_mps": "%.6f" % values.get("measured_speed", 0.0),
                    "speed_command_mps": "%.6f" % values.get("speed_mps", 0.0),
                    "angle_command": "%.6f" % values.get("steer_rad", 0.0),
                    "front_left_command": "%.6f" % values.get("front_left", 0.0),
                    "front_right_command": "%.6f" % values.get("front_right", 0.0),
                    "rear_left_command": "%.6f" % values.get("rear_left", 0.0),
                    "rear_right_command": "%.6f" % values.get("rear_right", 0.0),
                    "command_sent": int(actuation.sent),
                }
            )
        self._record_subspace(frame, elapsed)
        if frame.planner.task_feedback is not None:
            if self._task_file is None:
                self._task_file = (self.run_directory / "tasks.jsonl").open("w", encoding="utf-8")
            record = asdict(frame.planner.task_feedback)
            record.update(time_s=elapsed, mocap_time_s=frame.snapshot.timestamp)
            self._task_file.write(json.dumps(record, ensure_ascii=False) + "\n")
        for sample in frame.planner.bearing_samples:
            angle_rad = bearing_angle_error_rad(sample)
            valid = angle_rad is not None
            self._bearing_writer.writerow(
                {
                    "time_s": "%.6f" % elapsed,
                    "mocap_time_s": "%.9f" % frame.snapshot.timestamp,
                    "source_id": sample.source_id,
                    "target_id": sample.target_id,
                    "desired_x": "%.9f" % sample.desired[0],
                    "desired_y": "%.9f" % sample.desired[1],
                    "desired_z": "%.9f" % sample.desired[2],
                    "actual_x": "%.9f" % sample.actual[0],
                    "actual_y": "%.9f" % sample.actual[1],
                    "actual_z": "%.9f" % sample.actual[2],
                    "bearing_valid": int(valid),
                    "bearing_error_rad": "%.9f" % angle_rad if valid else "",
                    "bearing_error_deg": "%.6f" % degrees(angle_rad) if valid else "",
                }
            )
        if self._last_flush_time is not None and frame.monotonic_time - self._last_flush_time >= self.flush_interval_s:
            for output in self._subspace_files:
                output.flush()
            self._file.flush()
            self._bearing_file.flush()
            if self._task_file is not None:
                self._task_file.flush()
            self._last_flush_time = frame.monotonic_time

    def _record_topology(self, frame: ControlFrame, elapsed: float) -> None:
        """Persist the initial topology and each stage actually used by control."""
        planner = frame.planner
        stage = planner.subspace_topology_stage
        if stage is None or planner.subspace_samples is None:
            return
        control_time = planner.subspace_control_time_s
        restarted = (self._last_topology_control_time is not None
                     and control_time < self._last_topology_control_time)
        self._last_topology_control_time = control_time
        if stage == self._last_topology_stage and not restarted:
            return
        if self._topology_file is None:
            self._topology_file = (self.run_directory / "subspace_topology.jsonl").open(
                "w", encoding="utf-8")
        record = {
            "time_s": elapsed,
            "mocap_time_s": frame.snapshot.timestamp,
            "control_time_s": control_time,
            "topology_stage": stage,
            "active_edges": [[sample.source_id, sample.target_id]
                             for sample in planner.subspace_samples if sample.active],
        }
        matrices = [
            {"source_id": sample.source_id, "target_id": sample.target_id, "matrix": sample.matrix}
            for sample in planner.subspace_samples if sample.active and sample.matrix is not None
        ]
        if len(matrices) == len(record["active_edges"]):
            record["edge_matrices"] = matrices
        self._topology_file.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._topology_file.flush()
        self._last_topology_stage = stage

    def _record_subspace(self, frame: ControlFrame, elapsed: float) -> None:
        samples = frame.planner.subspace_samples
        if samples is None:
            return
        if self._subspace_edge_writer is None:
            edge_columns = ["time_s", "mocap_time_s", "source_id", "target_id"]
            for prefix in ("relative", "bias", "residual"):
                edge_columns.extend(prefix + "_" + axis for axis in "xyz")
            edge_columns += ["matrix_norm", "normalized_error", "valid", "invalid_reason"]
            edge_columns += ["active", "control_time_s", "topology_stage"]
            edge_columns += ["matrix_dimension"] + ["matrix_" + first + second
                for first in "xyz" for second in "xyz"]
            summary_columns = ["time_s", "mocap_time_s", "subspace_edge_rms", "valid_edges", "total_edges"]
            summary_columns += ["active_edges", "control_time_s", "topology_stage"]
            for filename, columns in (("subspace_edges.csv", edge_columns),
                                      ("subspace_summary.csv", summary_columns)):
                output = (self.run_directory / filename).open("w", newline="", encoding="utf-8")
                self._subspace_files.append(output)
                writer = csv.DictWriter(output, fieldnames=columns)
                writer.writeheader()
                if filename == "subspace_edges.csv":
                    self._subspace_edge_writer = writer
                else:
                    self._subspace_summary_writer = writer
        times = {"time_s": "%.6f" % elapsed, "mocap_time_s": "%.9f" % frame.snapshot.timestamp,
                 "control_time_s": frame.planner.subspace_control_time_s,
                 "topology_stage": frame.planner.subspace_topology_stage}
        for sample in samples:
            row = dict(times, source_id=sample.source_id, target_id=sample.target_id,
                       matrix_norm=sample.matrix_norm, normalized_error=sample.error,
                       valid=int(sample.error is not None), invalid_reason=sample.invalid_reason,
                       active=int(sample.active))
            dimension = len(sample.matrix) if sample.matrix is not None else 0
            row["matrix_dimension"] = dimension or None
            for i, first in enumerate("xyz"):
                for j, second in enumerate("xyz"):
                    row["matrix_" + first + second] = (
                        sample.matrix[i][j] if i < dimension and j < dimension else None
                    )
            for prefix in ("relative", "bias", "residual"):
                vector = getattr(sample, prefix)
                for index, axis in enumerate("xyz"):
                    row[prefix + "_" + axis] = vector[index] if vector is not None else None
            self._subspace_edge_writer.writerow(row)
        self._subspace_summary_writer.writerow(dict(
            times, subspace_edge_rms=frame.planner.subspace_edge_rms,
            valid_edges=frame.planner.subspace_valid_edges, total_edges=len(samples),
            active_edges=sum(sample.active for sample in samples)))

    def close(self) -> None:
        if self._file.closed:
            return
        self._file.flush()
        self._bearing_file.flush()
        for output in self._subspace_files:
            output.close()
        self._file.close()
        self._bearing_file.close()
        if self._task_file is not None:
            self._task_file.close()
        if self._topology_file is not None:
            self._topology_file.close()
