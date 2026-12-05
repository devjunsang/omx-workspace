"""Summarize the recorded OMX motion, motor load and synchronized camera frames."""
from io import BytesIO
import json
import logging
import os

import xlsxwriter

from excel_timeline import REPLAY, Replay, add_scrollbar, finish_replay, shade_current
from session_recording import VIDEO_NAMES
from motor_telemetry import MOTORS, primary_interface

JOINTS = ("joint1", "joint2", "joint3")
VIEW_NAMES = {"front": "핸드", "top": "탑뷰", "right": "오른쪽 핸드"}
ARM_LABELS = {"follower_left": "Left", "follower_right": "Right"}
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
    name = VIDEO_NAMES[view]
    camera = cv.VideoCapture(str(directory / name))
    delta = frame["elapsed_ns"] / 1e9 - peak_time if frame is not None else None
    try:
        if frame is not None:
            camera.set(cv.CAP_PROP_POS_FRAMES, frame["frame"])
        ok, image = camera.read()
        if not ok and frame is not None:
            camera.set(cv.CAP_PROP_POS_FRAMES, 0)
            ok, image = camera.read()
            delta = None
        if ok:
            ok, jpeg = cv.imencode(".jpg", image)
            if ok:
                if delta is None:
                    summary.write(row, 0, "첫 프레임 미리보기")
                elif abs(delta) > MAX_FRAME_OFFSET_S:
                    summary.write(row, 0, f"최고 부하와 {abs(delta):.2f}초 차이")
                    summary.write(row, 1, frame["video_seconds"])
                else:
                    summary.write(row, 0, "영상 위치 (s)")
                    summary.write(row, 1, frame["video_seconds"])
                    summary.write(row, 2, "최고 부하 시각과 차이 (s)")
                    summary.write(row, 3, round(delta, 3))
                summary.insert_image(row + 1, 0, f"{view}.jpg", {
                    "image_data": BytesIO(jpeg.tobytes()), "url": f"external:{name}",
                    "description": f"{VIEW_NAMES[view]} 원본 영상 열기",
                    "x_scale": 0.5, "y_scale": 0.5, "object_position": 3,
                })
                return
    finally:
        camera.release()
    summary.write(row, 0, "미리보기 추출 실패")


def export_session(directory, cv, dropped, camera_errors, recording_error):
    temporary = directory / "report.tmp.xlsx"
    try:
        replay_index, steps = _write_report(temporary, directory, cv, dropped, camera_errors, recording_error)
        add_scrollbar(temporary, replay_index, steps)
        os.replace(temporary, directory / "report.xlsx")
    finally:
        temporary.unlink(missing_ok=True)


def current_chart(book, current_joints, current_pages):
    chart = book.add_chart({"type": "scatter", "subtype": "straight"})
    for column, joint in enumerate(current_joints, 1):
        for page, last in current_pages.items():
            chart.add_series({"name": joint, "categories": [page, 1, 0, last, 0],
                              "values": [page, 1, column, last, column]})
    chart.show_blanks_as("gap")
    chart.set_title({"name": "XL330 관절별 전류 크기"})
    chart.set_x_axis({"name": "경과 (s)"})
    chart.set_y_axis({"name": "전류 크기 (mA)", "min": 0})
    chart.set_size({"width": 1020, "height": 560})
    return chart


def _write_report(path, directory, cv, dropped, camera_errors, recording_error):
    with xlsxwriter.Workbook(path, {"constant_memory": True, "strings_to_formulas": False,
                                     "strings_to_urls": False}) as book:
        header = book.add_format({"bold": True, "bg_color": "#E8EDF3", "font_color": "#172536"})
        highlight = book.add_format({"bold": True, "num_format": "0.000", "bg_color": "#FFF0C5"})
        summary_text = book.add_format({"font_size": 13})
        summary_header = book.add_format({"font_size": 13, "bold": True, "bg_color": "#E8EDF3", "font_color": "#172536"})
        summary_highlight = book.add_format({"font_size": 13, "bold": True, "num_format": "0.000", "bg_color": "#FFF0C5"})
        summary_link = book.add_format({"font_size": 13, "underline": 1, "font_color": "#0563A0"})
        summary = book.add_worksheet("요약")
        summary.set_default_row(22)

        def load_fill(value, bold=False):
            fraction = max(0, min(value / 100, 1))
            rgb = [round(255 + (component - 255) * fraction) for component in (142, 18, 35)]
            ink = "#FFFFFF" if fraction >= 0.72 else "#172536"
            return book.add_format({
                "font_size": 13, "num_format": "0.0", "bold": bold, "font_color": ink,
                "bg_color": "#{:02X}{:02X}{:02X}".format(*rgb),
            })
        summary.set_column("A:A", 27, summary_text)
        summary.set_column("B:B", 18, summary_text)
        summary.set_column("C:C", 23, summary_text)
        summary.set_column("D:D", 38, summary_text)
        summary.write("A1", "OMX 조작 기록", summary_header)
        replay_sheet = book.add_worksheet(REPLAY)
        replay = Replay()
        states = DataSheet(book, "관절 상태", (
            "경과 (s)", "출처", "관절", "위치 (rad)", "속도 (rad/s)", "Effort (N·m)",
            "위치 유효성", "속도 유효성", "Effort 유효성", "ROS 시각 (s)", "ROS 시각 (ns)",
            "수신 UTC (ns)",
        ), header)
        commands = DataSheet(book, "조작 명령", (
            "경과 (s)", "관절", "점 번호", "점 시간 (s)", "목표 위치 (rad)", "목표 속도 (rad/s)",
            "목표 가속도 (rad/s²)", "명령 Effort (N·m)", "ROS 시각 (s)", "ROS 시각 (ns)", "프레임", "출처",
        ), header)
        loads = DataSheet(book, "부하 데이터", (
            "경과 (s)", *(f"{joint} 부호 포함 (%)" for joint in JOINTS),
            *(f"{joint} 크기 (%)" for joint in JOINTS), "ROS 시각 (s)", "ROS 시각 (ns)",
        ), header)
        motor_summary = book.add_worksheet("모터 요약")
        motor_summary.set_column("A:H", 22, summary_text)
        motor_summary.write_row(0, 0, ("ID", "관절", "모델", "측정항목", "단위",
                                                    "최대 절댓값", "경과 (s)", "유효", "누락·무효"), header)
        motor_details = DataSheet(book, "모터 원본", (
            "경과 (s)", "ID", "관절", "모델", "인터페이스", "원본", "값", "단위", "유효성",
            "ROS 시각 (s)", "ROS 시각 (ns)", "출처",
        ), header)
        current_joints = tuple(joint for motor_id, joint, _ in MOTORS.values() if motor_id >= 14)
        currents = DataSheet(book, "전류 데이터", (
            "경과 (s)", *(f"{joint} 전류 크기 (mA)" for joint in current_joints),
        ), header)
        current_pages = {}
        motor_stats = {}
        motor_events = 0
        dual_stats = {}
        dual_events = dict.fromkeys(ARM_LABELS, 0)
        dual_seen = False
        peaks = {}
        load_page_rows = {}
        mode = started = ""
        duration = None
        for event in read_events(directory / "telemetry.jsonl"):
            seconds = event["elapsed_ns"] / 1e9
            replay.add(event, seconds)
            kind = event["kind"]
            role = event.get("source", "follower")
            dual = role in ARM_LABELS
            dual_seen |= dual or (kind == "joint_state" and any(
                row["source"] in ARM_LABELS for row in event["samples"]
            ))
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
                            *event["ros_stamp"], event["frame_id"], role,
                        ])
            elif kind == "motor_telemetry":
                if dual:
                    dual_events[role] += 1
                else:
                    motor_events += 1
                current = {}
                for sample in event["samples"]:
                    motor_id = sample["motor_id"]
                    interface = sample["source_interface"]
                    value = sample["value"] if sample["validity"] == "valid" else None
                    motor_details.write([
                        seconds, motor_id, sample["joint"], sample["model"], interface,
                        sample["raw_value"], value, sample["unit"], sample["validity"], *event["ros_stamp"], role,
                    ])
                    if interface == primary_interface(motor_id) and value is not None:
                        stats = dual_stats if dual else motor_stats
                        key = (role, motor_id) if dual else motor_id
                        count, maximum, when = stats.get(key, (0, -1, None))
                        if abs(value) > maximum:
                            maximum, when = abs(value), seconds
                        stats[key] = count + 1, maximum, when
                        if interface == "Present Current":
                            current[sample["joint"]] = abs(value)
                if not dual:
                    currents.write([seconds, *(current.get(joint) for joint in current_joints)])
                    current_pages[currents.sheet.name] = currents.row - 1
            elif kind == "load" and not dual:
                signed = [event["signed_percent"].get(name) for name in JOINTS]
                sizes = [abs(value) if value is not None else None for value in signed]
                loads.write([seconds, *signed, *sizes, *event["ros_stamp"]])
                load_page_rows[loads.sheet.name] = loads.row - 1
                for name, magnitude, raw in zip(JOINTS, sizes, signed):
                    if magnitude is not None and (name not in peaks or magnitude > peaks[name][0]):
                        peaks[name] = magnitude, seconds, raw

        if dual_seen:
            motor_summary.set_column("A:J", 22, summary_text)
            motor_summary.write_row(0, 0, [
                "Follower", "ID", "관절", "모델", "측정항목", "단위", "최대 절댓값", "경과 (s)", "유효", "누락·무효",
            ], header)
            row = 1
            for role, label in ARM_LABELS.items():
                for motor_id, joint, model in MOTORS.values():
                    count, maximum, when = dual_stats.get((role, motor_id), (0, "미기록", None))
                    motor_summary.write_row(row, 0, [
                        label, motor_id, joint, model, primary_interface(motor_id),
                        "%" if motor_id <= 13 else "mA", maximum, when, count, dual_events[role] - count,
                    ], summary_text)
                    if motor_id >= 14:
                        shade_current(book, motor_summary, row, 6, 6)
                    row += 1
        else:
            for row, (motor_id, joint, model) in enumerate(MOTORS.values(), 1):
                count, maximum, when = motor_stats.get(motor_id, (0, "N/A", "N/A"))
                if not motor_events and joint in peaks:
                    maximum, when, _ = peaks[joint]
                motor_summary.write_row(row, 0, (
                    motor_id, joint, model, primary_interface(motor_id), "%" if motor_id <= 13 else "mA",
                    maximum, when, count if motor_events else "N/A",
                    motor_events - count if motor_events else "N/A",
                ))
        if any(motor_stats.get(motor_id) for motor_id in (14, 15, 16)):
            motor_summary.insert_chart("A11", current_chart(book, current_joints, current_pages))
            summary.insert_chart("F34", current_chart(book, current_joints, current_pages))

        peak_joint = max(peaks, key=lambda joint: peaks[joint][0]) if peaks else None
        peak = peaks.get(peak_joint)
        nearest = {}
        counts = dict.fromkeys(VIDEO_NAMES, 0)
        first_frame = {}
        last_frame = {}
        manifest = directory / "frames.jsonl"
        for frame in read_events(manifest) if manifest.exists() else ():
            view = frame["view"]
            counts[view] += 1
            first_frame.setdefault(view, frame)
            last_frame[view] = frame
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
            summary.write("B3", duration, summary_highlight)
        if dual_seen:
            summary.write_row("A4", ["Follower", "관절", "최대 부하 (%)", "최대 전류 (mA)"], summary_header)
            row = 4
            for role, label in ARM_LABELS.items():
                for motor_id, joint, _ in MOTORS.values():
                    _, maximum, _ = dual_stats.get((role, motor_id), (0, "미기록", None))
                    summary.write_row(row, 0, [label, joint,
                                              maximum if motor_id <= 13 else None,
                                              maximum if motor_id >= 14 else None], summary_text)
                    if motor_id >= 14:
                        shade_current(book, summary, row, 3, 3)
                    row += 1
            summary.write_url("A18", f"internal:'{REPLAY}'!A1", summary_link, "양팔 시간 탐색 열기")
        else:
            summary.write_row("A4", ["최고 부하 관절", "크기 (%)", "경과 (s)", "부호 포함 (%)"], summary_header)
            if peak is not None:
                summary.write("A5", peak_joint, summary_highlight)
                summary.write("B5", peak[0], load_fill(peak[0], bold=True))
                summary.write_row("C5", [peak[1], peak[2]], summary_highlight)
            else:
                summary.write("A5", "유효한 부하 없음")
            summary.write_row("A8", ["관절", "최대 부하 (%)", "경과 (s)", "부호 포함 (%)"], summary_header)
            for number, joint in enumerate(JOINTS, start=8):
                value = peaks.get(joint)
                summary.write(number, 0, joint)
                if value is None:
                    summary.write(number, 1, "미제공")
                else:
                    summary.write(number, 1, value[0], load_fill(value[0]))
                    summary.write_row(number, 2, value[1:])
            summary.write_url("A12", f"internal:'{REPLAY}'!A1", summary_link, "시간 탐색 그래프 열기")
            if recording_error:
                summary.write("A13", f"원본 기록 중단: {recording_error}")
            summary.write_row("A15", ["관절", "최대 전류 (mA)", "경과 (s)"], summary_header)
            for row, (motor_id, label) in enumerate(((14, "Joint 4"), (15, "Joint 5"), (16, "그리퍼")), 15):
                _, maximum, when = motor_stats.get(motor_id, (0, "미기록", None))
                summary.write_row(row, 0, [label, maximum, when], summary_text)
                shade_current(book, summary, row, 1, 1)
            summary.write("A19", "전류 색상: 0~100 mA, 10 mA 간격 (100 mA 이상 진한 보라)", summary_text)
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
                chart.set_title({"name": "관절별 부하 크기", "name_font": {"size": 13}})
                chart.set_legend({"font": {"size": 13}})
                chart.set_x_axis({"name": "경과 시간 (s)", "min": 0, "name_font": {"size": 13}, "num_font": {"size": 13}})
                chart.set_y_axis({"name": "부하 크기 (%)", "min": 0, "max": 100, "major_unit": 10, "num_format": "0", "name_font": {"size": 13}, "num_font": {"size": 13}})
                chart.show_blanks_as("gap")
                chart.set_size({"width": 1020, "height": 560})
                summary.insert_chart("F4", chart)

        frame_rows = ((VIEW_NAMES[frame["view"]], frame["elapsed_ns"] / 1e9, frame["video_seconds"])
                      for frame in read_events(manifest)) if manifest.exists() else ()
        steps = finish_replay(book, replay_sheet, replay, header, frame_rows)
        for index, view in enumerate(VIDEO_NAMES):
            if view == "right" and not counts[view] and not dual_seen:
                continue
            row = 51 + index * 20
            label = "왼쪽 핸드" if dual_seen and view == "front" else VIEW_NAMES[view]
            replay_sheet.write(row, 0, f"{label} 영상", header)
            replay_sheet.write(row, 1, f"{counts[view]} 프레임 / 큐 누락 {dropped.get(view, 0)}")
            if counts[view] > 1:
                elapsed = (last_frame[view]["elapsed_ns"] - first_frame[view]["elapsed_ns"]) / 1e9
                video_elapsed = last_frame[view]["video_seconds"] - first_frame[view]["video_seconds"]
                if elapsed > 0:
                    replay_sheet.write(row, 2, f"실제 저장 {(counts[view] - 1) / elapsed:.1f} FPS")
                if video_elapsed > 0:
                    replay_sheet.write(row, 3, f"MP4 {(counts[view] - 1) / video_elapsed:.1f} FPS")
            if (directory / VIDEO_NAMES[view]).is_file():
                replay_sheet.write_url(row + 1, 0, f"external:{VIDEO_NAMES[view]}", string="전체 영상 열기")
                add_camera_still(replay_sheet, directory, cv, view, row + 2,
                                 nearest.get(view, (None, None))[1], peak[1] if peak else None)
            if view in camera_errors:
                replay_sheet.write(row + 1, 1, f"카메라 저장 오류: {camera_errors[view]}")
    return replay_sheet.index + 1, steps
