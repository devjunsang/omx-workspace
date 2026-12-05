"""Exercise first-motion recording on an isolated ROS domain and inspect its artifacts."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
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
from urllib.parse import unquote
from urllib.request import Request, urlopen
from xml.etree import ElementTree
from zipfile import ZipFile

import cv2
from control_msgs.msg import DynamicJointState, InterfaceValue
import rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from report_library import reserve_report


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
        expected = {"report.xlsx", "telemetry.jsonl", "frames.jsonl", "hand.mp4", "top.mp4"}
        assert set(archive.namelist()) == expected
        events = [json.loads(line) for line in archive.read("telemetry.jsonl").splitlines()]
        assert events[0]["mode"] == "mock"
        assert events[1]["kind"] == "command" and events[1]["elapsed_ns"] == 0
        assert events[-1]["kind"] == "stop"
        assert events[1]["joint_names"] == ["joint2", "joint1"]
        assert any(event["kind"] == "load" and event["signed_percent"] == {"joint1": -42.5} for event in events)
        assert any(event["kind"] == "joint_state" for event in events)
        current = next(event for event in events if event["kind"] == "motor_telemetry")
        assert {sample["joint"]: sample["value"] for sample in current["samples"]
                if sample["source_interface"] == "Present Current"} == {
                    "joint4": 500.0, "joint5": -500.0, "gripper_joint_1": 0.0,
                }
        with ZipFile(BytesIO(archive.read("report.xlsx"))) as workbook:
            assert workbook.testzip() is None
            assert "모터 요약" in workbook.read("xl/workbook.xml").decode()
            assert "최대 전류 (mA)" in workbook.read("xl/worksheets/sheet1.xml").decode()
            replay = workbook.read("xl/worksheets/sheet2.xml").decode()
            assert "모터 전류 (mA)" in replay and "gripper_joint_1" in replay
            assert "A52" in replay and "R16" in replay
            assert "팔 끝 위치 XYZ (mm)" in replay
            assert "conditionalFormatting" in replay
            assert "conditionalFormatting" in workbook.read("xl/worksheets/sheet1.xml").decode()
            assert "모터 부하 크기 (%)" in replay
            from xml.etree import ElementTree
            namespace = {"c": "http://schemas.openxmlformats.org/drawingml/2006/chart"}
            for name in workbook.namelist():
                if not name.startswith("xl/charts/chart"):
                    continue
                xml = workbook.read(name)
                if "모터 부하 크기".encode() in xml:
                    chart = ElementTree.fromstring(xml)
                    values = [float(value.text) for value in chart.findall(".//c:yVal//c:pt/c:v", namespace)]
                    assert 42.5 in values and min(values) >= 0
                    assert chart.find(".//c:valAx/c:majorUnit", namespace).attrib["val"] == "10"
                    break
            else:
                raise AssertionError("Missing replay load magnitude chart")
            assert any("XL330 관절별 전류 크기" in workbook.read(name).decode()
                       for name in workbook.namelist() if name.startswith("xl/charts/chart"))
            assert b'ObjectType="Scroll"' in workbook.read("xl/drawings/omx-scrollbar.vml")
            assert len([name for name in workbook.namelist() if name.startswith("xl/media/image")]) == 2
            assert b"42.5" in workbook.read("xl/worksheets/sheet1.xml")
            assert b"hand.mp4" in workbook.read("xl/drawings/_rels/drawing2.xml.rels")
            assert b"top.mp4" in workbook.read("xl/drawings/_rels/drawing2.xml.rels")
            chart = next(workbook.read(name).decode() for name in workbook.namelist()
                         if name.startswith("xl/charts/chart") and "최고 부하" in workbook.read(name).decode())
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


def check_report_numbering(root):
    before_midnight = datetime(2026, 12, 5, 14, 59, 59, tzinfo=timezone.utc)
    after_midnight = datetime(2026, 12, 5, 15, 0, 0, tzinfo=timezone.utc)
    first = reserve_report(root, before_midnight)
    assert first.report_base == root / "26/12/05/act_1"
    first.report_base.with_suffix(".ods").touch()
    first.release()
    with ThreadPoolExecutor(max_workers=4) as pool:
        bookings = list(pool.map(lambda _: reserve_report(root, before_midnight), range(4)))
    assert {booking.report_base.name for booking in bookings} == {"act_2", "act_3", "act_4", "act_5"}
    next_day = reserve_report(root, after_midnight)
    assert next_day.report_base == root / "26/12/06/act_1"
    assert next_day.video_directory == root / "부하 영상/26/12/06/act_1"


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
            check_report_numbering(temp / "numbering")
            port_file = temp / "port"
            recordings = temp / "sessions"
            library = temp / "보고서"
            program = Path(__file__).with_name("monitor.py")
            process = subprocess.Popen([sys.executable, str(program), "--port", "0",
                                        "--port-file", str(port_file), "--mock-cameras",
                                        "--session-record-dir", str(recordings),
                                        "--report-library", str(library)])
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
                assert (library / "부하 영상").is_dir()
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
                        joint_names=["dxl11", "dxl14", "dxl15", "dxl16"],
                        interface_values=[
                            InterfaceValue(interface_names=["Present Load"], values=[value]),
                            InterfaceValue(interface_names=["Present Current"], values=[500.0]),
                            InterfaceValue(interface_names=["Present Current"], values=[65036.0]),
                            InterfaceValue(interface_names=["Present Current"], values=[0.0]),
                        ]))
                    joint.publish(JointState(name=[f"joint{i}" for i in range(1, 6)],
                                             position=[0.03, 0.0, 0.0, 0.0, 0.0], velocity=[0.02] * 5))
                    time.sleep(0.15)

                assert json.loads(request("/api/recording/stop", base))["state"] in {"saving", "ready"}

                def ready():
                    current = status()
                    assert current["state"] != "error", current
                    return current if current["state"] == "ready" else None

                data = wait_for(ready)
                check_artifacts(request(data["archive"]), temp)
                saved = library / data["saved_report"]
                saved_videos = library / data["saved_videos"]
                assert saved.stem == "act_1"
                assert saved_videos == library / "부하 영상" / saved.parent.relative_to(library) / saved.stem
                assert {path.name for path in saved_videos.iterdir()} == {"hand.mp4", "top.mp4"}
                assert request(data["report"]).startswith(b"PK")
                assert "calc_report" not in data
                assert saved.is_file() and saved.suffix == ".xlsx"
                with ZipFile(saved) as workbook:
                    for member in ("xl/worksheets/_rels/sheet2.xml.rels", "xl/drawings/_rels/drawing2.xml.rels"):
                        links = ElementTree.fromstring(workbook.read(member))
                        targets = {link.get("Target") for link in links if link.get("TargetMode") == "External"}
                        expected_links = {saved_videos / "hand.mp4", saved_videos / "top.mp4"}
                        assert {(saved.parent / unquote(target)).resolve() for target in targets} == expected_links
                assert request(data["files"]["top"])[4:8] == b"ftyp"
                print("PASS date rollover, concurrent numbering, automatic workbook/video storage, recording and ZIP")
            finally:
                process.send_signal(signal.SIGINT)
                assert process.wait(timeout=20) == 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
