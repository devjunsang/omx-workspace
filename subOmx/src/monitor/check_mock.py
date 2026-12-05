import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import socket as net
import subprocess
import sys
import tempfile
import time
from urllib.request import urlopen
from zipfile import ZipFile

import rclpy
from control_msgs.msg import DynamicJointState, InterfaceValue
from sensor_msgs.msg import JointState
from websockets.exceptions import InvalidStatus
from websockets.sync.client import connect

parser = argparse.ArgumentParser()
parser.add_argument("--check-report", action="store_true")
args = parser.parse_args()
monitor = Path(__file__).with_name("monitor.py")
os.environ.update(ROS_DOMAIN_ID="179", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
rclpy.init()
node = rclpy.create_node("omx_monitor_smoke_mock")
deadline = time.monotonic() + 2
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
    others = set(node.get_node_names()) - {node.get_name()}
    if others:
        raise RuntimeError(f"Mock ROS domain 179 is in use: {sorted(others)}")
leader = node.create_publisher(JointState, "/leader/joint_states", 10)
follower = node.create_publisher(JointState, "/joint_states", 10)
load = node.create_publisher(DynamicJointState, "/dynamic_joint_states", 10)
with net.socket() as listener:
    listener.bind(("127.0.0.1", 0))
    port = listener.getsockname()[1]
with tempfile.TemporaryDirectory() as directory:
    command = [sys.executable, str(monitor), "--port", str(port),
               "--stale-seconds", "0.5", "--record-dir", directory]
    if args.check_report:
        command.extend(("--report-dir", directory))
    process = subprocess.Popen(command)
    try:
        for _ in range(40):
            try:
                with urlopen(f"http://127.0.0.1:{port}/api/status", timeout=1) as response:
                    assert json.load(response)["sources"]["leader"]["state"] == "waiting"
                break
            except OSError:
                time.sleep(0.2)
        else:
            raise AssertionError("HTTP startup")
        with urlopen(f"http://127.0.0.1:{port}/") as response:
            assert b"OMX" in response.read()
        try:
            with connect(f"ws://127.0.0.1:{port}/ws/telemetry", origin="https://example.invalid"):
                raise AssertionError("Cross-origin browser WebSocket was accepted")
        except InvalidStatus as error:
            assert error.response.status_code == 403
        with connect(f"ws://127.0.0.1:{port}/ws/telemetry") as socket:
            for _ in range(24):
                stamp = node.get_clock().now().to_msg()
                a = JointState(name=["joint2", "joint1"], position=[0.2, 0.1],
                               effort=[math.nan, 0.0])
                a.header.stamp = stamp
                leader.publish(a)
                follower.publish(JointState(name=["joint1"], position=[0.0], velocity=[1.0, 2.0]))
                load.publish(DynamicJointState(
                    joint_names=["dxl13", "dxl11", "dxl12", "dxl14"],
                    interface_values=[
                        InterfaceValue(interface_names=["Present Load"], values=[65511.0]),
                        InterfaceValue(interface_names=["Present Load"], values=[125.0]),
                        InterfaceValue(interface_names=["Present Load"], values=[math.nan]),
                        InterfaceValue(interface_names=["Present Current"], values=[500.0]),
                    ],
                ))
                frame = json.loads(socket.recv(timeout=2))
                state = frame["sources"]
                if frame["follower_load_percent"] and all(item["state"] == "receiving" for item in state.values()):
                    break
            else:
                raise AssertionError("No live Mock publisher data")
            row = state["leader"]["samples"][0]
            assert row["joint"] == "joint2" and row["position"] == 0.2
            assert row["effort"] is None and row["effort_validity"] == "nonfinite"
            assert row["velocity_validity"] == "missing" and row["stamp_sec"]
            assert state["follower"]["samples"][0]["velocity_validity"] == "invalid_length"
            assert frame["follower_load_percent"] == {"joint1": 12.5, "joint3": -2.5}
            time.sleep(0.75)
            for _ in range(12):
                frame = json.loads(socket.recv(timeout=2))
                state = frame["sources"]
                if all(source["state"] == "stale" for source in state.values()):
                    break
            else:
                raise AssertionError("Timeout did not mark stale")
            assert frame["follower_load_percent"] == {}
        with connect(f"ws://127.0.0.1:{port}/ws/telemetry") as socket:
            assert json.loads(socket.recv(timeout=2))["sources"]["leader"]["state"] == "stale"
    finally:
        process.send_signal(signal.SIGINT)
        assert process.wait(timeout=10) == 0
    with next(Path(directory).glob("telemetry_*.csv")).open(newline="") as file:
        rows = list(csv.DictReader(file))
        assert any(row["effort"] == "" and row["effort_validity"] == "nonfinite" for row in rows)
        assert any(row["source"] == "follower" and row["position"] == "0.0" for row in rows)
    if args.check_report:
        report = next(Path(directory).glob("telemetry_*.xlsx"))
        with ZipFile(report) as book:
            assert book.testzip() is None and "xl/charts/chart1.xml" in book.namelist()
        print("PASS shutdown generated an Excel report from the same recorded CSV")
node.destroy_node()
rclpy.shutdown()
print("PASS HTTP, ROS subscriptions, WebSocket, load %, reconnect, stale, NaN/missing, and CSV")
