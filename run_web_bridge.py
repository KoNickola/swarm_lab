#!/usr/bin/env python3
"""Serve the web console without connecting ROS or sending commands on startup."""

import argparse
from pathlib import Path
import signal
from threading import Thread

from swarm.web_bridge.runtime import DeviceRuntime
from swarm.web_bridge.server import BridgeServer


def main():
    parser = argparse.ArgumentParser(description="Local Swarm Lab web/ROS/UDP bridge")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--config", default="bearing_three")
    parser.add_argument("--mocap-timeout", type=float, default=0.5)
    parser.add_argument("--lease-timeout", type=float, default=2.0)
    parser.add_argument("--arena-limit", type=float,
                        help="override both arena half-extents in metres (default: X 2.5, Y 2)")
    parser.add_argument("--world-frame", default="world")
    parser.add_argument("--recording-dir", action="append", default=[], metavar="PATH",
                        help="additional selectable motion-capture recording directory (repeatable)")
    args = parser.parse_args()
    if not (0.05 <= args.mocap_timeout <= 2 and 0.5 <= args.lease_timeout <= 5
            and (args.arena_limit is None or 0 < args.arena_limit <= 20)):
        parser.error("动捕超时需在 0.05–2s，心跳超时在 0.5–5s，场地半边长须大于 0 且不超过 20m")
    runtime = DeviceRuntime(args.config, args.mocap_timeout, args.lease_timeout,
                            args.arena_limit, args.world_frame, recording_dirs=args.recording_dir,
                            experiment_mode="simulation")
    server = BridgeServer(("127.0.0.1", args.port), runtime,
                          Path(__file__).resolve().parent / "web" / "dist")

    def shutdown(signum, frame):
        runtime.interrupt.set()
        Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    print("Swarm Lab: http://127.0.0.1:%s (simulation ready)" % args.port, flush=True)
    try:
        server.serve_forever(poll_interval=0.1)
    finally:
        runtime.close()
        server.server_close()


if __name__ == "__main__":
    main()
