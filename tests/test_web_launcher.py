"""Exercise local service startup and cleanup without connecting ROS or hardware."""

import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "start_web.sh"
READY = (ROOT / "web/.tooling/node/bin/node").is_file() and (
    ROOT / "web/node_modules/vite/bin/vite.js").is_file()


class LauncherArgumentsTests(unittest.TestCase):
    def test_ros_version_is_selected_in_web_interface(self):
        result = subprocess.run(["bash", str(SCRIPT), "--ros-version", "2", "--monitor-only"],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)

    def test_help_does_not_start_services(self):
        result = subprocess.run(["bash", str(SCRIPT), "--help"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0)
        self.assertNotIn("--monitor-only", result.stdout)

    def test_removed_monitor_only_argument_is_rejected(self):
        for command in (["bash", str(SCRIPT)], [sys.executable, str(ROOT / "run_web_bridge.py")]):
            with self.subTest(command=command):
                result = subprocess.run([*command, "--monitor-only"], capture_output=True, text=True)
                self.assertEqual(result.returncode, 2)
                self.assertIn("--monitor-only", result.stderr)

    def test_invalid_arguments_fail_before_startup(self):
        for args in (["--config"], ["--config="], ["--port", "9000"]):
            with self.subTest(args=args):
                result = subprocess.run(["bash", str(SCRIPT), *args],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 2)


@unittest.skipUnless(READY and shutil.which("setsid"), "requires the Linux web toolchain")
class LauncherLifecycleTests(unittest.TestCase):
    def setUp(self):
        for port in (5173, 8765):
            with socket.socket() as listener:
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                try:
                    listener.bind(("127.0.0.1", port))
                except OSError as error:
                    self.skipTest("launcher ports unavailable: %s" % error)
        self.log = tempfile.TemporaryFile(mode="w+")
        self.addCleanup(self.log.close)
        self.process = None
        self.addCleanup(self.stop_process)

    def stop_process(self):
        if self.process and self.process.poll() is None:
            self.process.terminate()
            self.process.wait(timeout=15)

    def start(self, *args):
        # Run from another directory to verify path resolution and ROS environment inheritance.
        self.process = subprocess.Popen(["bash", str(SCRIPT), *args], cwd="/tmp",
                                        stdout=self.log, stderr=subprocess.STDOUT,
                                        start_new_session=True)

    def logs(self):
        self.log.seek(0)
        return self.log.read()

    def wait_ready(self):
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                self.fail(self.logs())
            try:
                with urlopen("http://127.0.0.1:5173/", timeout=1) as response:
                    self.assertIn("text/html", response.headers["Content-Type"])
                with urlopen("http://127.0.0.1:5173/api/state", timeout=1) as response:
                    return json.load(response)
            except OSError:
                time.sleep(0.1)
        self.fail("startup timed out: " + self.logs())

    def assert_ports_closed(self):
        for port in (5173, 8765):
            with socket.socket() as client:
                client.settimeout(1)
                self.assertNotEqual(client.connect_ex(("127.0.0.1", port)), 0,
                                    "service left running on port %s" % port)

    def test_start_proxy_config_and_ctrl_c_cleanup(self):
        self.start("--config", "bearing_two")
        state = self.wait_ready()
        self.assertEqual(state["configModule"], "bearing_two")
        self.assertFalse(state["connected"])
        self.assertFalse(state["armed"])
        self.process.send_signal(signal.SIGINT)
        self.assertEqual(self.process.wait(timeout=15), 130, self.logs())
        self.assert_ports_closed()

    def test_backend_exit_stops_frontend(self):
        self.start()
        self.wait_ready()
        children = Path("/proc/%s/task/%s/children" % (self.process.pid, self.process.pid))
        bridge = None
        for child in children.read_text().split():
            if b"run_web_bridge.py" in Path("/proc/%s/cmdline" % child).read_bytes():
                bridge = int(child)
        self.assertIsNotNone(bridge)
        os.kill(bridge, signal.SIGTERM)
        self.assertNotEqual(self.process.wait(timeout=15), 0, self.logs())
        self.assert_ports_closed()

    def test_invalid_configuration_cleans_up_frontend(self):
        self.start("--config", "missing_launcher_test_module")
        self.assertNotEqual(self.process.wait(timeout=15), 0, self.logs())
        self.assert_ports_closed()

    def test_occupied_port_does_not_replace_existing_listener(self):
        with socket.socket() as existing:
            existing.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            existing.bind(("127.0.0.1", 5173))
            existing.listen()
            self.start()
            self.assertNotEqual(self.process.wait(timeout=15), 0)
            self.assertIn("5173", self.logs())
            self.assertEqual(existing.getsockname()[1], 5173)
            with socket.create_connection(("127.0.0.1", 5173), timeout=1):
                pass
        self.assert_ports_closed()


if __name__ == "__main__":
    unittest.main()
