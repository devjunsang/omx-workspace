"""Summarize the recorded OMX motion, motor load and synchronized camera frames."""
from io import BytesIO
import json
import logging
import os

import xlsxwriter

from session_recording import VIDEO_NAMES

JOINTS = ("joint1", "joint2", "joint3")
VIEW_NAMES = {"front": "핸드", "top": "탑뷰"}
MAX_FRAME_OFFSET_S = 0.5
MAX_ROWS = 1_048_576


class DataSheet:
    def __init__(self, book, name, columns, header):
        self.book = book
        self.name = name
        self.columns = columns
        self.header = header
        self.pages = []
        self._new_page()

    def _new_page(self):
        name = self.name if not self.pages else f"{self.name} {len(self.pages) + 1}"
        self.sheet = self.book.add_worksheet(name)
        self.sheet.freeze_panes(1, 0)
        self.sheet.set_column(0, len(self.columns) - 1, 20)
        self.sheet.write_row(0, 0, self.columns, self.header)
        self.pages.append(self.sheet.name)
        self.row = 1

    def write(self, values):
        if self.row >= MAX_ROWS:
            self._new_page()
        self.sheet.write_row(self.row, 0, values)
        self.row += 1


def read_events(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            try:
                yield json.loads(line)
            except ValueError:
                # A partial tail can remain if the disk stopped accepting telemetry.
                logging.warning("Skipping incomplete OMX recording row in %s", path.name)


def channel(values, index):
    return values[index] if index < len(values) else None


def add_camera_still(summary, directory, cv, view, row, frame, peak_time):
    if frame is None:
        summary.write(row, 0, "최고 부하 근처의 프레임 없음")
        return
    delta = frame["elapsed_ns"] / 1e9 - peak_time
    if abs(delta) > MAX_FRAME_OFFSET_S:
        summary.write(row, 0, f"가장 가까운 프레임이 {abs(delta):.2f}초 떨어져 있음")
        return
    name = VIDEO_NAMES[view]
    camera = cv.VideoCapture(str(directory / name))
    try:
        camera.set(cv.CAP_PROP_POS_FRAMES, frame["frame"])
        ok, image = camera.read()
        if ok:
            ok, jpeg = cv.imencode(".jpg", image)
            if ok:
                summary.write(row, 0, "영상 위치 (s)")
                summary.write(row, 1, frame["video_seconds"])
                summary.write(row, 2, "최고 부하 시각과 차이 (s)")
                summary.write(row, 3, round(delta, 3))
                summary.insert_image(row + 1, 0, f"{view}.jpg", {
                    "image_data": BytesIO(jpeg.tobytes()), "url": f"external:{name}",
                    "x_scale": 0.5, "y_scale": 0.5, "object_position": 3,
                })
                return
    finally:
        camera.release()
    summary.write(row, 0, "프레임 추출 실패")


def export_session(directory, cv, dropped, camera_errors, recording_error):
    temporary = directory / "report.tmp.xlsx"
    try:
        _write_report(temporary, directory, cv, dropped, camera_errors, recording_error)
        os.replace(temporary, directory / "report.xlsx")
    finally:
        temporary.unlink(missing_ok=True)


def _write_report(path, directory, cv, dropped, camera_errors, recording_error):
    with xlsxwriter.Workbook(path, {"constant_memory": True, "strings_to_formulas": False,
                                     "strings_to_urls": False}) as book:
        header = book.add_format({"bold": True, "bg_color": "#E8EDF3", "font_color": "#172536"})
        highlight = book.add_format({"bold": True, "num_format": "0.000", "bg_color": "#FFF0C5"})
        summary = book.add_worksheet("요약")
        summary.set_column("A:A", 24)
        summary.set_column("B:B", 17)
        summary.set_column("C:D", 26)
        summary.write("A1", "OMX 조작 기록", header)
        states = DataSheet(book, "관절 상태", (
            "경과 (s)", "출처", "관절", "위치 (rad)", "속도 (rad/s)", "Effort (N·m)",
            "위치 유효성", "속도 유효성", "Effort 유효성", "ROS 시각 (s)", "ROS 시각 (ns)",
            "수신 UTC (ns)",
        ), header)
        commands = DataSheet(book, "조작 명령", (
            "경과 (s)", "관절", "점 번호", "점 시간 (s)", "목표 위치 (rad)", "목표 속도 (rad/s)",
            "목표 가속도 (rad/s²)", "명령 Effort (N·m)", "ROS 시각 (s)", "ROS 시각 (ns)", "프레임",
        ), header)
        loads = DataSheet(book, "부하 데이터", (
            "경과 (s)", *(f"{joint} 부호 포함 (%)" for joint in JOINTS),
            *(f"{joint} 크기 (%)" for joint in JOINTS), "ROS 시각 (s)", "ROS 시각 (ns)",
        ), header)
        frames = DataSheet(book, "카메라 프레임", (
            "카메라", "경과 (s)", "영상 위치 (s)", "프레임 번호",
        ), header)
        peaks = {}
        load_page_rows = {}
        mode = started = ""
        duration = None
        for event in read_events(directory / "telemetry.jsonl"):
            seconds = event["elapsed_ns"] / 1e9
            kind = event["kind"]
            if kind == "start":
                mode = event["mode"]
                started = event["utc"]
            elif kind == "stop":
                duration = seconds
            elif kind == "joint_state":
                for row in event["samples"]:
                    states.write([
                        seconds, row["source"], row["joint"], row["position"], row["velocity"], row["effort"],
                        row["position_validity"], row["velocity_validity"], row["effort_validity"],
                        row["stamp_sec"], row["stamp_nanosec"], str(row["received_utc_ns"]),
                    ])
            elif kind == "command":
                for number, point in enumerate(event["points"], start=1):
                    sec, ns = point["time_from_start"]
                    for index, name in enumerate(event["joint_names"]):
                        commands.write([
                            seconds, name, number, sec + ns / 1e9,
                            *(channel(point[key], index) for key in ("positions", "velocities", "accelerations", "effort")),
                            *event["ros_stamp"], event["frame_id"],
                        ])
            elif kind == "load":
                signed = [event["signed_percent"].get(name) for name in JOINTS]
                sizes = [abs(value) if value is not None else None for value in signed]
                loads.write([seconds, *signed, *sizes, *event["ros_stamp"]])
                load_page_rows[loads.sheet.name] = loads.row - 1
                for name, magnitude, raw in zip(JOINTS, sizes, signed):
                    if magnitude is not None and (name not in peaks or magnitude > peaks[name][0]):
                        peaks[name] = magnitude, seconds, raw

        peak_joint = max(peaks, key=lambda joint: peaks[joint][0]) if peaks else None
        peak = peaks.get(peak_joint)
        nearest = {}
        counts = dict.fromkeys(VIDEO_NAMES, 0)
        manifest = directory / "frames.jsonl"
        for frame in read_events(manifest) if manifest.exists() else ():
            view = frame["view"]
            counts[view] += 1
            frames.write([VIEW_NAMES[view], frame["elapsed_ns"] / 1e9, frame["video_seconds"], frame["frame"]])
            if peak is not None:
                distance = abs(frame["elapsed_ns"] / 1e9 - peak[1])
                if view not in nearest or distance < nearest[view][0]:
                    nearest[view] = distance, frame

        summary.write("A2", "수집 환경")
        summary.write("B2", "모의" if mode == "mock" else "실물")
        summary.write("C2", "시작 UTC")
        summary.write("D2", started)
        summary.write("A3", "기록 시간 (s)")
        if duration is not None:
            summary.write("B3", duration, highlight)
        summary.write_row("A4", ["최고 부하 관절", "크기 (%)", "경과 (s)", "부호 포함 (%)"], header)
        if peak is not None:
            summary.write("A5", peak_joint, highlight)
            summary.write_row("B5", [peak[0], peak[1], peak[2]], highlight)
        else:
            summary.write("A5", "유효한 부하 없음")
        summary.write_row("A8", ["관절", "최대 부하 (%)", "경과 (s)", "부호 포함 (%)"], header)
        for number, joint in enumerate(JOINTS, start=8):
            value = peaks.get(joint)
            summary.write(number, 0, joint)
            summary.write_row(number, 1, value if value else ["미제공"])
        if recording_error:
            summary.write("A13", f"원본 기록 중단: {recording_error}")
        for index, view in enumerate(VIDEO_NAMES):
            row = 14 + index * 17
            summary.write(row, 0, f"{VIEW_NAMES[view]} 영상", header)
            summary.write(row, 1, f"{counts[view]} 프레임 / 큐 누락 {dropped[view]}")
            if counts[view]:
                summary.write_url(row + 1, 0, f"external:{VIDEO_NAMES[view]}", string="전체 영상 열기")
            if view in camera_errors:
                summary.write(row + 1, 1, f"카메라 저장 오류: {camera_errors[view]}")
            if peak is not None:
                add_camera_still(summary, directory, cv, view, row + 2, nearest.get(view, (None, None))[1], peak[1])

        if peak is not None:
            chart = book.add_chart({"type": "scatter", "subtype": "straight"})
            for index, joint in enumerate(JOINTS):
                if joint not in peaks:
                    continue
                for page, last in load_page_rows.items():
                    chart.add_series({
                        "name": joint, "categories": [page, 1, 0, last, 0],
                        "values": [page, 1, 4 + index, last, 4 + index],
                        "line": {"color": ("#2964A3", "#278565", "#8659A3")[index]},
                    })
            chart.add_series({
                "name": "최고 부하", "categories": ["요약", 4, 2, 4, 2],
                "values": ["요약", 4, 1, 4, 1], "line": {"none": True},
                "marker": {"type": "diamond", "size": 9,
                           "border": {"color": "#D3463A"}, "fill": {"color": "#D3463A"}},
            })
            chart.set_title({"name": "관절별 부하 크기"})
            chart.set_x_axis({"name": "경과 시간 (s)", "min": 0})
            chart.set_y_axis({"name": "부하 크기 (%)", "min": 0})
            chart.show_blanks_as("gap")
            chart.set_size({"width": 670, "height": 365})
            summary.insert_chart("F4", chart)
