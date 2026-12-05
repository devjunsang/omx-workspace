"""Exercise first-motion recording on an isolated ROS domain and inspect its artifacts."""
from io import BytesIO
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen
from zipfile import ZipFile

import cv2
from control_msgs.msg import DynamicJointState, InterfaceValue
import rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def wait_for(check, timeout=12):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        try:
            value = check()
            if value:
                return value
        except URLError:
            pass
        time.sleep(0.1)
    raise AssertionError(f"Timed out waiting for {check}")


def check_artifacts(bundle, temp):
    with ZipFile(BytesIO(bundle)) as archive:
        assert archive.testzip() is None
        assert set(archive.namelist()) == {"report.xlsx", "telemetry.jsonl", "frames.jsonl", "hand.mp4", "top.mp4"}
        events = [json.loads(line) for line in archive.read("telemetry.jsonl").splitlines()]
        assert events[0]["mode"] == "mock"
        assert events[1]["kind"] == "command" and events[1]["elapsed_ns"] == 0
        assert events[-1]["kind"] == "stop"
        assert events[1]["joint_names"] == ["joint2", "joint1"]
        assert any(event["kind"] == "load" and event["signed_percent"] == {"joint1": -42.5} for event in events)
        assert any(event["kind"] == "joint_state" for event in events)
        with ZipFile(BytesIO(archive.read("report.xlsx"))) as workbook:
            assert workbook.testzip() is None
            assert len([name for name in workbook.namelist() if name.startswith("xl/media/image")]) == 2
            assert b"42.5" in workbook.read("xl/worksheets/sheet1.xml")
            assert b"hand.mp4" in workbook.read("xl/drawings/_rels/drawing1.xml.rels")
            assert b"top.mp4" in workbook.read("xl/drawings/_rels/drawing1.xml.rels")
            chart = workbook.read("xl/charts/chart1.xml").decode()
            assert "최고 부하" in chart and "관절별 부하 크기" in chart
        for name in ("hand.mp4", "top.mp4"):
            path = temp / name
            path.write_bytes(archive.read(name))
            video = cv2.VideoCapture(str(path))
            try:
                assert video.isOpened() and video.read()[0]
                assert video.get(cv2.CAP_PROP_FRAME_COUNT) >= 2
            finally:
                video.release()


def main():
    os.environ.update(ROS_DOMAIN_ID="178", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", OMX_MONITOR_MOCK="1")
    rclpy.init()
    node = rclpy.create_node("omx_recording_test")
    try:
        until = time.monotonic() + 2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
            assert set(node.get_node_names()) <= {node.get_name()}, "Mock ROS domain 178 is occupied"
        command = node.create_publisher(JointTrajectory, "/leader/joint_trajectory", 10)
        joint = node.create_publisher(JointState, "/joint_states", 10)
        load = node.create_publisher(DynamicJointState, "/dynamic_joint_states", 10)
        with TemporaryDirectory() as directory:
            temp = Path(directory)
            port_file = temp / "port"
            recordings = temp / "sessions"
            program = Path(__file__).with_name("monitor.py")
            process = subprocess.Popen([sys.executable, str(program), "--port", "0",
                                        "--port-file", str(port_file), "--mock-cameras",
                                        "--session-record-dir", str(recordings)])
            try:
                port = wait_for(lambda: port_file.read_text().strip() if port_file.exists() else None)
                base = f"http://127.0.0.1:{port}"

                def request(path, origin=None):
                    args = {"method": "POST", "headers": {"Origin": origin}} if origin else {}
                    with urlopen(Request(base + path, **args), timeout=3) as response:
                        return response.read()

                def status():
                    return json.loads(request("/api/status"))["session_recording"]

                assert wait_for(status)["state"] == "idle"
                try:
                    request("/api/recording/arm", "http://example.invalid")
                except HTTPError as error:
                    assert error.code == 403
                else:
                    raise AssertionError("Cross-origin arm accepted")

                def publish_target(value, names=None):
                    names = names or ["joint2", "joint1"]
                    positions = [value if name == "joint1" else 0.0 for name in names]
                    command.publish(JointTrajectory(joint_names=names, points=[JointTrajectoryPoint(positions=positions)]))

                wait_for(lambda: command.get_subscription_count() and load.get_subscription_count())
                assert json.loads(request("/api/recording/arm", base))["state"] == "armed"
                publish_target(0.0)
                time.sleep(0.2)
                publish_target(0.006, ["joint1", "joint2"])
                time.sleep(0.2)
                assert status()["state"] == "armed" and not recordings.exists()
                assert json.loads(request("/api/recording/stop", base))["state"] == "idle"
                assert json.loads(request("/api/recording/arm", base))["state"] == "armed"
                publish_target(0.03)
                assert wait_for(lambda: status()["state"] == "recording")

                for index in range(8):
                    value = 65111.0 if index == 3 else 125.0
                    load.publish(DynamicJointState(
                        joint_names=["dxl11"],
                        interface_values=[InterfaceValue(interface_names=["Present Load"], values=[value])]))
                    joint.publish(JointState(name=["joint1"], position=[0.03], velocity=[0.02]))
                    time.sleep(0.15)

                assert json.loads(request("/api/recording/stop", base))["state"] in {"saving", "ready"}

                def ready():
                    current = status()
                    assert current["state"] != "error", current
                    return current if current["state"] == "ready" else None

                data = wait_for(ready)
                check_artifacts(request(data["archive"]), temp)
                assert request(data["report"]).startswith(b"PK")
                assert request(data["files"]["top"])[4:8] == b"ftyp"
                print("PASS arm, noise rejection, cancellation, motion trigger, MP4s, synchronized stills, peak, charts and ZIP")
            finally:
                process.send_signal(signal.SIGINT)
                assert process.wait(timeout=20) == 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
