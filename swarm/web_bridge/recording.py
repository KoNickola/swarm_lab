"""Record pose snapshots for the web replay page."""

import csv
from datetime import datetime, timezone
from hashlib import sha256
from io import StringIO
import json
from math import isfinite
from pathlib import Path
import re
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
from uuid import uuid4


COLUMNS = ("time_s", "entity_id", "frame_id", "x_m", "y_m", "z_m", "yaw_rad")
DEFAULT_SAMPLE_HZ = 20
SAMPLE_RATES = (5, 10, 20, 30)
RUN_ID = re.compile(r"[0-9a-f]{32}")
MAX_IMPORT_BYTES = 64 * 1024 * 1024


def _manifest(directory):
    return json.loads((directory / "manifest.json").read_text(encoding="utf-8"))


def pose_filename(value):
    if not isinstance(value, str):
        raise ValueError("录制文件名必须是文本")
    name = value.strip()
    if name.lower().endswith(".csv"):
        name = name[:-4].strip()
    if not name:
        return "poses.csv"
    if (len(name) > 64 or len(name.encode("utf-8")) > 200
            or name.startswith(".") or not re.fullmatch(r"[\w .()-]+", name)):
        raise ValueError("文件名最多 64 个字符，可使用文字、数字、空格、点、括号、下划线和连字符")
    return name + ".csv"


class PoseRecording:
    """Sample fresh poses on a worker independent of the vehicle control loop."""

    def __init__(self, root, get_snapshot, *, file_name, sample_hz, source,
                 ros_version=None, topic_prefix=None, remember_directory=None):
        run_id = uuid4().hex
        self.directory = root / run_id
        self.get_snapshot = get_snapshot
        self.file_name = file_name
        self.interval = 1 / sample_hz
        self.started = time.monotonic()
        self.stop_event = Event()
        self.finished = Event()
        self.error = ""
        self.destination_warning = ""
        self.remember_directory = remember_directory
        self.metadata = {
            "schema_version": 1,
            "run_id": run_id,
            "created_at": datetime.now(timezone.utc).isoformat(),
            "status": "recording",
            "time_base": "monotonic_seconds_since_recording_start",
            "sample_hz": sample_hz,
            "position_unit": "m",
            "yaw_unit": "rad",
            "streams": [{"kind": "pose.xy", "version": 1, "file": file_name, "source": source}],
        }
        if source == "mocap":
            self.metadata.update(ros_version=ros_version, topic_prefix=topic_prefix)
        self.thread = Thread(target=self._record, name="swarm-pose-recording", daemon=True)
        self.thread.start()

    def _write_manifest(self):
        temporary = self.directory / "manifest.tmp"
        temporary.write_text(json.dumps(self.metadata, ensure_ascii=False, indent=2), encoding="utf-8")
        temporary.replace(self.directory / "manifest.json")

    def _record(self):
        count = 0
        entities = set()
        manifest_written = False
        try:
            self.directory.mkdir(parents=True)
            self.directory = self.directory.resolve()
            self._write_manifest()
            manifest_written = True
            with (self.directory / self.file_name).open("w", newline="", encoding="utf-8") as output:
                writer = csv.writer(output)
                writer.writerow(COLUMNS)
                if self.remember_directory is not None:
                    self.destination_warning = self.remember_directory(self.directory.parent)
                next_flush = self.started
                while not self.stop_event.is_set():
                    now = time.monotonic()
                    try:
                        snapshot = self.get_snapshot()
                    except Exception:
                        snapshot = None
                    if snapshot is not None:
                        frames = snapshot.pose_frames
                        for name, state in snapshot.states.items():
                            if frames is not None and name not in frames:
                                continue
                            if frames is None and not state.valid:
                                continue
                            pose = (state.x, state.y, state.z, state.yaw)
                            if all(isfinite(value) for value in pose):
                                frame = frames[name] if frames is not None else state.frame_id
                                writer.writerow((round(now - self.started, 6), name, frame, *pose))
                                entities.add(name)
                                count += 1
                    if now >= next_flush:
                        output.flush()
                        next_flush = now + 1
                    self.stop_event.wait(max(0, now + self.interval - time.monotonic()))
        except Exception as error:
            prefix = "无法在所选目录创建录制：" if not manifest_written else ""
            self.error = prefix + str(error)
        try:
            self.metadata.update(status="interrupted" if self.error else "completed",
                                 sample_count=count, duration_s=time.monotonic() - self.started,
                                 entities=[{"id": name} for name in sorted(entities)])
            if manifest_written:
                self._write_manifest()
        except OSError as error:
            self.error = self.error or str(error)
        finally:
            self.finished.set()


class RecordingLibrary:
    """Read runs created by the pose recorder, identified by generated IDs."""

    def __init__(self, root, extra_roots=()):
        self.legacy_root = (Path(__file__).resolve().parents[2] / root).resolve()
        self.root = self.legacy_root / "web_mocap"
        self.destination_index = self.root / ".destinations"
        roots = dict.fromkeys([self.root.resolve(), *(Path(path).expanduser().resolve() for path in extra_roots)])
        self.destinations = {("default" if index == 0 else "archive-%d" % index): path
                             for index, path in enumerate(roots)}
        for marker in sorted(self.destination_index.glob("custom-*.json")):
            if marker.is_symlink():
                continue
            try:
                path = Path(json.loads(marker.read_text(encoding="utf-8")))
                if path.is_absolute() and marker.stem == self._custom_key(path) and path not in self.destinations.values():
                    self.destinations[marker.stem] = path
            except (OSError, TypeError, ValueError):
                continue

    @staticmethod
    def _custom_key(path):
        return "custom-" + sha256(str(path).encode("utf-8")).hexdigest()

    def remember(self, path):
        """Keep an explicitly chosen directory available to replay and future sessions."""
        if path == self.destinations["default"]:
            return ""
        key = self._custom_key(path)
        if path not in self.destinations.values():
            self.destinations = {**self.destinations, key: path}
        try:
            self.destination_index.mkdir(parents=True, exist_ok=True)
            saved = self.destination_index / (key + ".json")
            if saved.is_file() and not saved.is_symlink():
                return ""
            with TemporaryDirectory(dir=self.destination_index, prefix=".save-") as temporary:
                marker = Path(temporary) / saved.name
                marker.write_text(json.dumps(str(path), ensure_ascii=False), encoding="utf-8")
                marker.replace(saved)
        except OSError as error:
            return "自定义录制目录已用于本次录制，但无法保存为下次启动的选项：" + str(error)
        return ""

    def options(self):
        return {"sampleRates": SAMPLE_RATES, "defaultSampleHz": DEFAULT_SAMPLE_HZ,
                "destinations": [{"id": key, "path": str(path)} for key, path in self.destinations.items()]}

    def settings(self, payload):
        destination = payload.get("destination", "default")
        sample_hz = payload.get("sampleHz", DEFAULT_SAMPLE_HZ)
        if type(sample_hz) is not int or sample_hz not in SAMPLE_RATES:
            raise ValueError("请选择可用的录制帧率")
        custom = "destinationPath" in payload
        if custom:
            raw = payload["destinationPath"]
            if ("destination" in payload and destination != "custom") or not isinstance(raw, str) or "\0" in raw:
                raise ValueError("请提供一个有效的自定义录制目录")
            try:
                root = Path(raw.strip()).expanduser()
            except RuntimeError:
                raise ValueError("无法展开自定义录制目录，请填写绝对路径") from None
            if not root.is_absolute():
                raise ValueError("请填写本机绝对目录路径，例如 /home/user/recordings")
        else:
            if not isinstance(destination, str) or destination not in self.destinations:
                raise ValueError("请选择可用的录制保存路径")
            root = self.destinations[destination]
        return root, pose_filename(payload.get("fileName", "")), sample_hz, self.remember if custom else None

    def list(self, active_id):
        entries = []
        seen = set()
        for root in self.destinations.values():
            for directory in root.glob("*"):
                if (directory.name == active_id or directory.name in seen
                        or not RUN_ID.fullmatch(directory.name) or directory.is_symlink()):
                    continue
                try:
                    entries.append(self._metadata(directory))
                    seen.add(directory.name)
                except (ValueError, OSError):
                    continue
        for run_id, directory in self._legacy_runs():
            try:
                entries.append(self._legacy_metadata(run_id, directory))
            except (ValueError, OSError):
                continue
        return sorted(entries, key=lambda item: item["created_at"], reverse=True)

    def _legacy_runs(self):
        """Identify Python run directories without exposing their paths as API IDs."""
        for group in self.legacy_root.iterdir() if self.legacy_root.is_dir() else ():
            if group == self.root or group.is_symlink() or not group.is_dir():
                continue
            for directory in group.iterdir():
                if directory.is_symlink() or not directory.is_dir():
                    continue
                if not all((directory / name).is_file() and not (directory / name).is_symlink()
                           for name in ("metadata.json", "trajectory.csv")):
                    continue
                key = directory.relative_to(self.legacy_root).as_posix()
                yield "legacy-" + sha256(key.encode("utf-8")).hexdigest(), directory

    def _legacy_metadata(self, run_id, directory):
        original = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
        if not isinstance(original, dict) or not isinstance(original.get("created_at"), str):
            raise ValueError("历史实验记录格式无效")
        experiment = original.get("experiment")
        if not isinstance(experiment, dict):
            raise ValueError("历史实验缺少配置快照")
        runtime = experiment.get("runtime", {})
        telemetry = runtime.get("telemetry", {}) if isinstance(runtime, dict) else {}
        rate = telemetry.get("record_hz") if isinstance(telemetry, dict) else None
        if type(rate) not in (int, float) or not isfinite(rate) or rate <= 0:
            rate = 5
        name = experiment.get("name")
        return {
            "run_id": run_id,
            "created_at": original["created_at"],
            "recording_name": name if isinstance(name, str) and name else directory.parent.name,
            "file_name": "trajectory.csv",
            "status": "legacy",
            "sample_hz": rate,
            "storage_path": {
                "root": str(self.legacy_root),
                "group": directory.parent.name,
                "run": directory.name,
            },
        }

    def _metadata(self, directory):
        if (directory / "manifest.json").is_symlink():
            raise ValueError("记录文件路径无效")
        metadata = _manifest(directory)
        if (not isinstance(metadata, dict) or metadata.get("schema_version") != 1
                or metadata.get("run_id") != directory.name
                or not isinstance(metadata.get("created_at"), str)
                or metadata.get("status") not in ("recording", "completed", "interrupted")):
            raise ValueError("位姿记录格式无效")
        streams = metadata.get("streams", [])
        if not isinstance(streams, list):
            raise ValueError("位姿记录通道格式无效")
        file_name = next((item.get("file") for item in streams
                          if isinstance(item, dict) and item.get("kind") == "pose.xy"), "poses.csv")
        if (pose_filename(file_name) != file_name or (directory / file_name).is_symlink()):
            raise ValueError("记录文件路径无效")
        metadata["file_name"] = file_name
        default_location = directory.parent == self.destinations["default"]
        metadata["storage_path"] = {
            "root": str(self.legacy_root if default_location else directory.parent),
            "group": "web_mocap" if default_location else None,
            "run": directory.name,
        }
        if metadata["status"] == "recording":
            metadata["status"] = "interrupted"
        return metadata

    def read(self, run_id, active_id):
        if run_id.startswith("legacy-"):
            directory, metadata = self.analysis_source(run_id, active_id)
            return self._read_poses(directory, metadata, legacy=True)
        if not RUN_ID.fullmatch(run_id) or run_id == active_id:
            raise ValueError("请选择已结束的位姿记录")
        directory = next((root / run_id for root in self.destinations.values()
                          if (root / run_id).is_dir() and not (root / run_id).is_symlink()), None)
        if directory is None:
            raise ValueError("位姿记录不存在")
        return self._read_poses(directory, self._metadata(directory))

    def import_recording(self, manifest, file_name, csv_text):
        """Validate a recording and publish it under a new run ID."""
        if not isinstance(manifest, dict) or type(manifest.get("schema_version")) is not int or manifest["schema_version"] != 1:
            raise ValueError("请选择版本为 1 的录制清单 manifest.json。")
        status = manifest.get("status")
        if status not in ("completed", "interrupted", "recording"):
            raise ValueError("录制清单中的记录状态无效。")
        try:
            created_at = manifest["created_at"]
            datetime.fromisoformat(created_at.replace("Z", "+00:00"))
        except (KeyError, AttributeError, ValueError):
            raise ValueError("录制清单缺少有效的录制时间。") from None
        rate = manifest.get("sample_hz")
        if type(rate) not in (int, float) or not 0 < rate < float("inf"):
            raise ValueError("录制清单缺少有效的采样频率。")
        streams = manifest.get("streams", [])
        if not isinstance(streams, list):
            raise ValueError("录制清单中的数据通道格式无效。")
        pose_stream = next((stream for stream in streams if isinstance(stream, dict)
                            and stream.get("kind") == "pose.xy"), {})
        if pose_stream.get("version", 1) != 1 or pose_filename(file_name) != file_name or file_name != pose_stream.get("file", "poses.csv"):
            raise ValueError("所选 CSV 必须与录制清单中的位姿文件名及版本一致。")
        if any(manifest.get(key, expected) != expected for key, expected in (
            ("position_unit", "m"), ("yaw_unit", "rad"),
            ("time_base", "monotonic_seconds_since_recording_start"),
        )):
            raise ValueError("录制清单的时间基准或单位与录制格式不符。")
        if not isinstance(csv_text, str):
            raise ValueError("请选择位姿 CSV 文件。")
        csv_text = csv_text.lstrip("\ufeff")
        samples = csv.DictReader(StringIO(csv_text, newline=""), strict=True)
        if tuple(samples.fieldnames or ()) != COLUMNS:
            raise ValueError("CSV 列名或顺序与位姿录制格式不一致。")
        previous = 0.0
        count = 0
        entities = set()
        for line, row in enumerate(samples, start=2):
            try:
                values = [float(row[key]) for key in ("time_s", *COLUMNS[3:])]
                if (None in row or not row["entity_id"] or row["frame_id"] is None
                        or not all(isfinite(value) for value in values) or values[0] < previous):
                    raise ValueError
            except (KeyError, TypeError, ValueError):
                raise ValueError(f"CSV 第 {line} 条记录无效，请检查位姿数值和时间顺序。") from None
            previous = values[0]
            count += 1
            entities.add(row["entity_id"])
        if count == 0:
            raise ValueError("位姿 CSV 中没有采样记录。")

        run_id = uuid4().hex
        duration = manifest.get("duration_s")
        if type(duration) not in (int, float) or not previous <= duration < float("inf"):
            duration = previous
        metadata = {
            "schema_version": 1, "run_id": run_id, "created_at": created_at,
            "status": status if status != "recording" else "interrupted",
            "time_base": "monotonic_seconds_since_recording_start",
            "sample_hz": rate, "position_unit": "m", "yaw_unit": "rad",
            "streams": [{"kind": "pose.xy", "version": 1, "file": file_name,
                         "source": pose_stream.get("source") if pose_stream.get("source") in ("simulation", "numerical")
                         else "mocap"}],
            "duration_s": duration, "sample_count": count,
            "entities": [{"id": entity} for entity in sorted(entities)],
        }
        for key in ("topic_prefix", "ros_version"):
            if isinstance(manifest.get(key), str if key == "topic_prefix" else int):
                metadata[key] = manifest[key]
        root = self.destinations["default"]
        root.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=root, prefix=".import-") as temporary:
            staging = Path(temporary) / run_id
            staging.mkdir()
            (staging / file_name).write_text(csv_text, encoding="utf-8")
            (staging / "manifest.json").write_text(
                json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
            staging.rename(root / run_id)
        return run_id

    def analysis_source(self, run_id, active_id):
        """Resolve recorded error tables through the same run IDs as replay."""
        if run_id == active_id or not run_id.startswith("legacy-"):
            raise ValueError("请选择含实验误差数据的历史记录。")
        for candidate, directory in self._legacy_runs():
            if candidate == run_id:
                metadata = self._legacy_metadata(run_id, directory)
                metadata["analysis_plots"] = []
                for kind, name in (
                    ("bearing", "bearing_edges.csv"),
                    ("subspace_rms", "subspace_summary.csv"),
                    ("subspace_edges", "subspace_edges.csv"),
                ):
                    path = directory / name
                    if path.is_symlink() or not path.is_file():
                        continue
                    try:
                        with path.open(newline="", encoding="utf-8") as stream:
                            if next(csv.DictReader(stream), None):
                                metadata["analysis_plots"].append(kind)
                    except (OSError, UnicodeError, csv.Error):
                        continue
                return directory, metadata
        raise ValueError("历史实验记录不存在")

    def read_directory(self, directory):
        """Read a user-selected run directory for offline figure generation."""
        if (directory / "manifest.json").is_file():
            return self._read_poses(directory, self._metadata(directory))
        if all((directory / name).is_file() for name in ("metadata.json", "trajectory.csv")):
            return self._read_poses(directory, self._legacy_metadata(directory.name, directory), legacy=True)
        raise ValueError("请选择包含位姿记录的单次实验目录")

    @staticmethod
    def _read_poses(directory, metadata, *, legacy=False):
        samples = []
        pose_path = directory / metadata["file_name"]
        if pose_path.is_file():
            with pose_path.open(newline="", encoding="utf-8") as stream:
                for row in csv.DictReader(stream):
                    try:
                        values = [float(row[key]) for key in ("time_s", *COLUMNS[3:])]
                        entity = row["vehicle_id"] if legacy else row["entity_id"]
                        # Historical trajectory rows share a coordinate system but do not label it.
                        frame = "" if legacy else row["frame_id"]
                        if entity and frame is not None and all(isfinite(value) for value in values) and values[0] >= 0:
                            sample = [values[0], entity, frame, *values[1:]]
                            if legacy:
                                try:
                                    velocity = [float(row[key]) for key in ("measured_vx_mps", "measured_vy_mps")]
                                except (KeyError, TypeError, ValueError):
                                    velocity = []
                                if velocity and all(isfinite(value) for value in velocity):
                                    sample.extend(velocity)
                            samples.append(sample)
                    except (KeyError, TypeError, ValueError):
                        # An interrupted run can end with a partially written row.
                        continue
        if legacy:
            metadata["duration_s"] = samples[-1][0] if samples else 0
        return {"metadata": metadata, "samples": samples}
