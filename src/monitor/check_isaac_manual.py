"""Exercise manual desktop launch and the isolation of an optional process."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import rclpy
from sensor_msgs.msg import JointState
from websockets.sync.client import connect


def check(directory, preferred):
    port_file = directory / "dashboard-port"
    release = directory / "exit-code"
    fixture = directory / "isaac-test"
    fixture.write_text(
        f"#!{sys.executable}\n"
        "from pathlib import Path\n"
        "import time\n"
        f"file = Path({str(release)!r})\n"
        "print('app ready', flush=True)\n"
        "while not file.exists():\n"
        "    time.sleep(.05)\n"
        "raise SystemExit(int(file.read_text()))\n",
        encoding="utf-8",
    )
    fixture.chmod(0o700)
    process = subprocess.Popen([
        sys.executable, str(Path(__file__).with_name("monitor.py")),
        "--port", str(preferred), "--port-file", str(port_file),
        "--isaac-launcher", str(fixture), "--isaac-logs", str(directory),
    ])
    end = time.monotonic() + 8
    try:
        while not port_file.is_file() and process.poll() is None and time.monotonic() < end:
            time.sleep(.05)
        port = int(port_file.read_text())
        assert preferred != port, "Monitor attempted to use the occupied port"
        base = f"http://127.0.0.1:{port}"

        def read_status():
            with urlopen(f"{base}/api/status", timeout=1) as reply:
                return json.load(reply)

        def wait_state(expected):
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                try:
                    current = read_status()["isaac"]
                    if current["state"] == expected:
                        return current
                except OSError:
                    pass
                time.sleep(.05)
            raise AssertionError(f"Did not reach Isaac state {expected}")

        def start(origin):
            request = Request(f"{base}/api/isaac/start", method="POST", headers={"Origin": origin})
            try:
                with urlopen(request, timeout=2) as reply:
                    return reply.status
            except HTTPError as error:
                return error.code

        assert wait_state("idle")["log_file"] is None and not list(directory.glob("isaac*.log"))
        assert start("http://example.invalid") == 403
        print("PASS busy preferred port falls back and cross-origin launch is denied", flush=True)

        with connect(f"ws://127.0.0.1:{port}/ws/telemetry", origin=base, open_timeout=3) as stream:
            def live_round(value):
                message = JointState(name=["joint1"], position=[value])
                end = time.monotonic() + 4
                while time.monotonic() < end:
                    publisher.publish(message)
                    state = json.loads(stream.recv(timeout=2))
                    rows = state["sources"]["follower"]["samples"]
                    if rows and rows[0]["position"] == value and state["sources"]["follower"]["state"] == "receiving":
                        return
                raise AssertionError("Joint stream failed to track sample")

            live_round(0.1)
            assert start(base) == 202
            first = wait_state("running")
            assert first["log_file"] == "isaac.log"
            assert start(base) == 409
            live_round(0.2)
            release.write_text("17")
            failed = wait_state("failed")
            assert failed["exit_code"] == 17 and process.poll() is None
            live_round(0.3)
            release.unlink()
            assert start(base) == 202
            assert wait_state("running")["log_file"] == "isaac-2.log"
            release.write_text("0")
            assert wait_state("stopped")["exit_code"] == 0
            live_round(0.4)
            print("PASS same WebSocket receives ROS before start, during run, after failure and after close", flush=True)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=10) == 0


if __name__ == "__main__":
    os.environ.update(ROS_DOMAIN_ID="179", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    rclpy.init()
    node = rclpy.create_node("omx_isaac_manual_mock")
    publisher = node.create_publisher(JointState, "/joint_states", 10)
    try:
        with TemporaryDirectory() as temp, socket.socket() as occupied:
            occupied.bind(("127.0.0.1", 0))
            occupied.listen()
            check(Path(temp), occupied.getsockname()[1])
    finally:
        node.destroy_node()
        rclpy.shutdown()
