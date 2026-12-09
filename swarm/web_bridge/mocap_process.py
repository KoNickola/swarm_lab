"""Run motion capture in a separate ROS installation when a setup is configured."""

from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import subprocess
import sys
from threading import Event, Thread
import time

from swarm.domain.models import MocapSnapshot, VehicleState


_MESSAGE_PREFIX = "swarm-mocap "


class ProcessMocapSource:
    """Read snapshots from the ROS environment selected for this connection."""

    def __init__(self, version, setup, vehicle_ids, topic_prefix, timeout_s, *, discover=False):
        self.version = version
        self.setup = setup
        self.vehicle_ids = vehicle_ids
        self.topic_prefix = topic_prefix
        self.timeout_s = timeout_s
        self.discover = discover
        self.process = None
        self.reader = None
        self.ready = Event()
        self.error = ""
        self.latest = (0.0, MocapSnapshot(0.0))

    def start(self):
        env = os.environ.copy()
        for name in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH",
                     "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "ROS_PACKAGE_PATH",
                     "ROS_DISTRO", "ROS_VERSION", "ROS_PYTHON_VERSION", "ROS_ROOT", "BASH_ENV"):
            env.pop(name, None)
        env["PATH"] = os.defpath
        self.process = subprocess.Popen(
            ["bash", "-c", 'source "$1" >&2 && shift && exec python3 -u -m '
             'swarm.web_bridge.mocap_process "$@"', "swarm-mocap", self.setup,
             str(self.version), self.topic_prefix, str(self.timeout_s),
             str(int(self.discover)), *self.vehicle_ids],
            cwd=Path(__file__).resolve().parents[2], env=env, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, text=True,
        )
        self.reader = Thread(target=self._read, name="swarm-mocap-reader", daemon=True)
        self.reader.start()
        if not self.ready.wait(8) or self.error:
            raise RuntimeError(self.error or "ROS 动捕进程启动超时，请检查本机 ROS 环境")

    def _read(self):
        try:
            for line in self.process.stdout:
                if not line.startswith(_MESSAGE_PREFIX):
                    continue
                message = json.loads(line[len(_MESSAGE_PREFIX):])
                if "error" in message:
                    self.error = message["error"]
                    break
                states = {name: VehicleState(**state) for name, state in message["states"].items()}
                self.latest = (time.monotonic(), MocapSnapshot(
                    message["timestamp"], states, message.get("pose_frames"),
                    pose_rates_hz=message.get("pose_rates_hz", {})))
                self.ready.set()
        finally:
            if not self.ready.is_set() and not self.error:
                self.error = "ROS 动捕进程退出，请检查本机 ROS 环境"
            self.ready.set()

    def get_snapshot(self):
        received, snapshot = self.latest
        if self.process is not None and self.process.poll() is None and time.monotonic() - received <= self.timeout_s:
            return snapshot
        return replace(snapshot, states={name: replace(state, valid=False)
                                        for name, state in snapshot.states.items()},
                       pose_frames={}, pose_rates_hz={})

    def stop(self):
        if self.process is None:
            return
        self.process.stdin.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        if self.reader is not None:
            self.reader.join()
        self.process.stdout.close()
        self.process = self.reader = None


def _serve(version, topic_prefix, timeout_s, discover, vehicle_ids):
    """Send snapshots until the controlling web process closes its pipe."""
    from swarm.web_bridge.mocap import FreshRosMocapSource
    from swarm.web_bridge.ros2_mocap import Ros2MocapSource

    source = None
    try:
        if version == "1":
            from swarm.web_bridge.runtime import connect_ros

            connect_ros()
            source = FreshRosMocapSource(vehicle_ids, topic_prefix, float(timeout_s),
                                         discover=discover == "1")
        else:
            source = Ros2MocapSource(vehicle_ids, topic_prefix, float(timeout_s),
                                     discover=discover == "1")
        source.start()
        closed = Event()

        def wait_for_parent():
            sys.stdin.read()
            closed.set()

        Thread(target=wait_for_parent, daemon=True).start()
        interval = min(0.01, float(timeout_s) / 4)
        while not closed.is_set():
            snapshot = source.get_snapshot()
            print(_MESSAGE_PREFIX + json.dumps(asdict(snapshot)), flush=True)
            closed.wait(interval)
    except BrokenPipeError:
        pass
    except Exception as error:
        print(_MESSAGE_PREFIX + json.dumps({"error": str(error)}), flush=True)
    finally:
        if source is not None:
            source.stop()


if __name__ == "__main__":
    _serve(*sys.argv[1:5], sys.argv[5:])
