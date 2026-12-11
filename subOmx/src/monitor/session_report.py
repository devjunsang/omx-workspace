"""Summarize the recorded OMX motion, motor load and synchronized camera frames."""
from dataclasses import dataclass
from io import BytesIO
import json
import logging
import os

import xlsxwriter

from excel_timeline import CURRENT, GRID, JOINT_ANGLE, JOINT_TORQUE, LOAD, POSITION, REPORT, Replay
from motor_telemetry import MOTORS, primary_interface
from report_details import ReportDetails
from session_recording import VIDEO_NAMES


JOINTS = ("joint1", "joint2", "joint3")
VIEW_NAMES = {"front": "핸드", "top": "탑뷰", "right": "오른쪽 핸드"}
ARM_LABELS = {"follower_left": "Left", "follower_right": "Right"}


@dataclass(frozen=True)
class Peak:
    value: float
    time: float

    @property
    def magnitude(self):
        return abs(self.value)


def read_events(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            try:
                yield json.loads(line)
            except ValueError:
                logging.warning("Skipping incomplete OMX recording row in %s", path.name)


def update_peak(peaks, key, value, seconds):
    if value is not None and (key not in peaks or abs(value) > peaks[key].magnitude):
        peaks[key] = Peak(value, seconds)


def export_session(directory, cv, dropped, camera_errors, recording_error):
    temporary = directory / "report.tmp.xlsx"
    try:
        _write_report(temporary, directory, cv, dropped, camera_errors, recording_error)
        os.replace(temporary, directory / "report.xlsx")
    finally:
        temporary.unlink(missing_ok=True)


def read_cameras(directory, peak):
    manifest = directory / "frames.jsonl"
    first, last, nearest = {}, {}, {}
    counts = dict.fromkeys(VIDEO_NAMES, 0)
    for frame in read_events(manifest) if manifest.exists() else ():
        view = frame["view"]
        if view not in counts:
            continue
        counts[view] += 1
        first.setdefault(view, frame)
        last[view] = frame
        if peak is not None:
            distance = abs(frame["elapsed_ns"] / 1e9 - peak.time)
            if view not in nearest or distance < nearest[view][0]:
                nearest[view] = distance, frame
    cards = {}
    for view, count in counts.items():
        fps = [f"{count}프레임"]
        if count > 1:
            elapsed = (last[view]["elapsed_ns"] - first[view]["elapsed_ns"]) / 1e9
            playback = last[view]["video_seconds"] - first[view]["video_seconds"]
            if elapsed > 0:
                fps.append(f"저장 {(count - 1) / elapsed:.1f} FPS")
            if playback > 0:
                fps.append(f"MP4 {(count - 1) / playback:.1f} FPS")
        distance, frame = nearest.get(view, (None, None))
        cards[view] = " / ".join(fps) if count else "", distance, frame
    rows = ((VIEW_NAMES[frame["view"]], frame["elapsed_ns"] / 1e9, frame["video_seconds"])
            for frame in read_events(manifest) if frame["view"] in VIEW_NAMES) if manifest.exists() else ()
    return cards, rows


def camera_preview(directory, cv, view, frame):
    camera = cv.VideoCapture(str(directory / VIDEO_NAMES[view]))
    try:
        if frame is not None:
            camera.set(cv.CAP_PROP_POS_FRAMES, frame["frame"])
        ok, image = camera.read()
        used_frame = ok and frame is not None
        if not ok and frame is not None:
            camera.set(cv.CAP_PROP_POS_FRAMES, 0)
            ok, image = camera.read()
        if ok:
            ok, jpeg = cv.imencode(".jpg", image)
            if ok:
                return jpeg.tobytes(), image.shape[:2], used_frame
    finally:
        camera.release()
    return None


def write_dashboard(book, sheet, directory, cv, mode, started, duration, grid, peak, peaks,
                    dual, cards, dropped, camera_errors, recording_error):
    simulated = mode == "Isaac Sim"
    navy, ink, muted, pale = "#233B50", "#172536", "#41566C", "#EDF3F8"

    def style(**kw):
        return book.add_format({"font_name": "Calibri", "font_size": 10, "font_color": ink,
                                "valign": "vcenter", **kw})

    title = style(font_size=14, bold=True, font_color=navy, bottom=1, bottom_color="#B9C9D8")
    meta = style(font_color=muted)
    centered_meta = style(font_color=muted, align="center", text_wrap=True)
    section = style(bg_color=pale, bold=True)
    section_mid = style(bg_color=pale, bold=True, align="center")
    numeric_input = style(bg_color="#FFF0C5", bold=True, align="center", num_format="0.000")
    number = style(align="center", num_format="0.000")
    header = style(align="center", bold=True, font_color="#FFFFFF", bg_color=navy)
    link = style(align="center", underline=True, bold=True, font_color="#165A84")
    warning = style(font_color="#8B2D27")
    stripes = ["#F7F9FB", "#FFFFFF"]
    labels = [style(bg_color=fill) for fill in stripes]
    number_styles = {
        (fill, code): style(bg_color=fill, align="center", num_format=code)
        for fill in (*stripes, "#DCECF5") for code in ("0.0", "0", "0.000")
    }
    coordinates = {
        axis: style(bg_color=pale, align="center", num_format=f'"{axis} "0.0;"{axis} -"0.0')
        for axis in "XYZ"
    }

    def write(row, first, last, value, fmt, formula=None):
        if first != last:
            sheet.merge_range(row, first, row, last, None, fmt)
        if formula is not None:
            sheet.write_formula(row, first, formula, fmt, value)
        else:
            sheet.write(row, first, value, fmt)

    sheet.activate()
    sheet.hide_gridlines(2)
    sheet.set_zoom(90)
    sheet.set_column_pixels("A:A", 16)
    sheet.set_column_pixels("B:U", 54)
    sheet.set_column("W:AC", 12, None, {"hidden": True})
    heights = (6, 25, 18, 5, 21, 17, 20, 20, *(16 for _ in range(6)), 20, 5)
    for row, height in enumerate(heights):
        sheet.set_row(row, height)
    chart_row = 17 if dual else 16
    if dual:
        sheet.set_row(12, 26)
        sheet.set_row(16, 5)
    for row in range(chart_row, chart_row + 14):
        sheet.set_row(row, 12)
    sheet.set_landscape()
    sheet.set_margins(0.25, 0.25, 0.25, 0.25)
    sheet.fit_to_pages(1, 1)
    sheet.print_area(0, 0, chart_row + 15, 20)

    initial = grid.elapsed
    write(1, 1, 20, REPORT, title)
    environment = {"mock": "모의", "live": "실물"}.get(mode, mode)
    write(2, 1, 14, f"OMX 조작 기록   {environment}   {started}", meta)
    write(2, 15, 17, "기록 길이 (초)", meta)
    write(2, 18, 20, duration, number)
    write(4, 1, 3, "탐색 시간 (초)", section)
    write(4, 4, 5, initial, numeric_input)
    write(4, 6, 7, "표본 시각 (초)", section_mid)
    write(4, 8, 10, grid.elapsed, number,
          f'=IF($W$5="","",INDEX(\'{GRID}\'!$A$2:$A${grid.last},$W$5))')
    video_views = ("front", "top", "right") if dual or (directory / VIDEO_NAMES["right"]).is_file() else ("front", "top")
    spans = [(11, 15), (16, 20)] if len(video_views) == 2 else [(11, 13), (14, 16), (17, 20)]
    previews = {}
    for view, (first, last) in zip(video_views, spans):
        label = "왼쪽 핸드" if dual and view == "front" else VIEW_NAMES[view]
        write(4, first, last, f"{label} 카메라", section_mid)
        if (directory / VIDEO_NAMES[view]).is_file():
            previews[view] = camera_preview(directory, cv, view, cards[view][2])
    steps = f"'{GRID}'!$Z$1"
    elapsed = f"'{GRID}'!$A${grid.last}"
    index = f'IF({elapsed}>0,1+ROUND(MAX(0,MIN({elapsed},E5))/{elapsed}*{steps},0),1)'
    sheet.write_formula("W5", f'=IF(COUNT(E5),{index},"")', None, grid.selected + 1)
    write(5, 1, 10, "노란 셀에 시간을 입력하면 가장 가까운 표본과 그래프의 세로선이 이동합니다.", meta)
    if dual:
        write(6, 1, 2, "팔 끝 좌표 (mm)", section)
        for i, prefix in enumerate(("L ", "R ")):
            write(6, 3 + 4*i, 3 + 4*i, prefix.strip(), section_mid)
            for j, axis in enumerate("XYZ", 1):
                formula, value = grid.value(POSITION, prefix + axis)
                write(6, 3 + 4*i + j, 3 + 4*i + j, value, coordinates[axis], formula)
    else:
        write(6, 1, 3, "팔 끝 좌표 (mm, link0)", section)
        for axis, (first, last) in zip("XYZ", ((4, 5), (6, 7), (8, 10))):
            formula, value = grid.value(POSITION, axis)
            write(6, first, last, value, coordinates[axis], formula)
    if dual:
        write(7, 1, 2, "모터", header)
        write(7, 3, 6, "왼쪽 (Left)", header)
        write(7, 7, 10, "오른쪽 (Right)", header)
        write(8, 1, 2, "관절", section_mid)
        for cols in ((3, 4, 5, 6), (7, 8, 9, 10)):
            write(8, cols[0], cols[0], "각도 (rad)" if simulated else "탐색값", section_mid)
            write(8, cols[1], cols[1], "피크 토크" if simulated else "피크 값", section_mid)
            write(8, cols[2], cols[3], "피크 (초)", section_mid)
    else:
        write(7, 1, 3, "모터", header)
        for (first, last), label in zip(((4, 5), (6, 7), (8, 10)), ("탐색값", "피크 값", "피크 시각 (초)")):
            write(7, first, last, label, header)
    roles = tuple(ARM_LABELS) if dual else ("follower",)
    first_row = 9 if dual else 8
    def write_cameras(row):
        for view, (first, last) in zip(video_views, spans):
            status, delta, frame = cards[view]
            preview = previews.get(view)
            name = VIDEO_NAMES[view]
            video_exists = view in previews
            if row == 12:
                if dropped.get(view, 0):
                    status += f" / 누락 {dropped[view]}"
                if dual and status:
                    status = status.replace(" / ", "\n", 1)
                write(row, first, last, status if video_exists else "미기록", centered_meta)
            elif row == 13 and video_exists:
                write(row, first, last, None, link)
                sheet.write_url(row, first, f"external:{name}", link, "MP4 재생")
            elif row == 14 and video_exists:
                if preview and preview[2] and frame is not None:
                    text = f"피크 장면 {frame['video_seconds']:.3f}초 (시간차 {delta:.3f}초)"
                else:
                    text = "첫 프레임 미리보기" if preview else "미리보기 없음"
                write(row, first, last, text, centered_meta)

    for i, (motor_id, joint, _) in enumerate(MOTORS.values()):
        row, fill = first_row + i, stripes[i % 2]
        group, unit, code = (LOAD, "%", "0.0") if motor_id <= 13 else (CURRENT, "mA", "0")
        if simulated and motor_id >= 16:
            break
        if simulated:
            group, unit, code = JOINT_ANGLE, "rad", "0.000"
        label = joint.replace("gripper_joint_1", "그리퍼")
        write(row, 1, 2 if dual else 3, f"{label} ({unit})", labels[i % 2])
        for j, role in enumerate(roles):
            if dual:
                start = 3 + 4*j
                ranges = ((start, start), (start+1, start+1), (start+2, start+3))
            else:
                ranges = ((4, 5), (6, 7), (8, 10))
            formula, value = grid.value(group, (("L " if j == 0 else "R ") if dual else "") + joint)
            write(row, *ranges[0], value, number_styles[fill, code], formula)
            record = peaks.get((role, motor_id))
            peak_fill = "#DCECF5" if record is not None and record is peak else fill
            write(row, *ranges[1], record.value if record else "", number_styles[peak_fill, code])
            write(row, *ranges[2], record.time if record else "", number_styles[fill, "0.000"])
        if row in (12, 13, 14):
            write_cameras(row)
    if not dual or simulated:
        write_cameras(14)
    note = ("피크 토크는 PhysX 추정값(N·m)입니다. 실물 부하율과 전류는 기록하지 않습니다."
            if simulated else "탐색값은 부하 크기와 부호 포함 전류입니다. 피크에는 원본 부호가 표시됩니다.")
    write(first_row + 6, 1, 10, note, meta)
    for view, (first, last) in zip(video_views, spans):
        preview = previews.get(view)
        if preview is None:
            continue
        data, (height, width), _ = preview
        slot = (last - first + 1) * 54
        scale = min((200 if len(spans) == 2 else 145) / width, 150 / height)
        sheet.insert_image(5, first, f"{view}.jpg", {
            "image_data": BytesIO(data), "url": f"external:{VIDEO_NAMES[view]}",
            "description": f"{VIEW_NAMES[view]} 영상 열기", "object_position": 1,
            "x_offset": round((slot - width * scale) / 2), "y_offset": 6,
            "x_scale": scale, "y_scale": scale,
        })
    grid.add_charts(book, sheet, chart_row)
    warnings = [f"원본 기록 중단: {recording_error}"] if recording_error else []
    warnings.extend(f"{VIEW_NAMES[view]} 저장 오류: {error}" for view, error in camera_errors.items()
                    if view in VIEW_NAMES)
    for row, text in enumerate(warnings, start=chart_row+16):
        write(row, 1, 20, text, warning)


def _write_report(path, directory, cv, dropped, camera_errors, recording_error):
    telemetry = directory / "telemetry.jsonl"
    replay = Replay()
    peaks, loads, valid_counts = {}, {}, {}
    event_counts = dict.fromkeys(("follower", *ARM_LABELS), 0)
    mode = started = ""
    dual = False
    with xlsxwriter.Workbook(path, {"constant_memory": True, "strings_to_formulas": False,
                                     "strings_to_urls": False}) as book:
        sheet = book.add_worksheet(REPORT)
        details = ReportDetails(book, JOINTS, ARM_LABELS, read_events(telemetry))
        for event in read_events(telemetry):
            seconds = event["elapsed_ns"] / 1e9
            replay.add(event, seconds)
            details.write(event, seconds)
            kind, role = event["kind"], event.get("source", "follower")
            dual |= role in ARM_LABELS or (kind == "joint_state" and any(
                sample["source"] in ARM_LABELS for sample in event["samples"]
            ))
            if kind == "joint_state" and mode == "Isaac Sim":
                for sample in event["samples"]:
                    joint = sample["joint"]
                    if joint in ("joint1", "joint2", "joint3", "joint4", "joint5") and sample.get("effort_validity") == "valid":
                        update_peak(peaks, (sample["source"], 10 + int(joint[-1])), sample["effort"], seconds)
            if kind == "start":
                mode, started = event["mode"], event["utc"]
            elif kind == "load":
                for joint, value in event["signed_percent"].items():
                    update_peak(loads, (role, joint), value, seconds)
            elif kind == "motor_telemetry" and role in event_counts:
                event_counts[role] += 1
                for sample in event["samples"]:
                    motor_id = sample["motor_id"]
                    value = sample["value"]
                    if sample["source_interface"] == primary_interface(motor_id) and sample["validity"] == "valid" and value is not None:
                        key = role, motor_id
                        valid_counts[key] = valid_counts.get(key, 0) + 1
                        update_peak(peaks, key, value, seconds)

        roles = tuple(ARM_LABELS) if dual else ("follower",)
        summary = []
        for role in roles:
            for motor_id, joint, model in MOTORS.values():
                key = role, motor_id
                if motor_id <= 13 and key not in peaks and (role, joint) in loads:
                    peaks[key] = loads[role, joint]
                record = None if mode == "Isaac Sim" else peaks.get(key)
                count = valid_counts.get(key, 0)
                prefix = [ARM_LABELS[role]] if dual else []
                summary.append([*prefix, motor_id, joint, model, primary_interface(motor_id),
                                "%" if motor_id <= 13 else "mA", record.magnitude if record else None,
                                record.time if record else None, record.value if record else None,
                                count if event_counts[role] else None,
                                event_counts[role] - count if event_counts[role] else None])
        details.write_motor_summary(summary, dual)
        peak = max((peak for (_, motor_id), peak in peaks.items() if mode == "Isaac Sim" or motor_id <= 13),
                   key=lambda p: p.magnitude, default=None)
        cards, frames = read_cameras(directory, peak)
        grid = replay.write_grid(book, peak.time if peak else 0, started, frames)
        write_dashboard(book, sheet, directory, cv, mode, started, replay.duration, grid, peak, peaks,
                        dual, cards, dropped, camera_errors, recording_error)
