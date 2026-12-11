"""Follow a local OMX recording in VLC and move the corresponding Calc chart."""
from base64 import b64encode
from bisect import bisect_right
import json
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import time
from urllib.parse import unquote, urlparse
from urllib.request import Request, urlopen


CAMERA_NAMES = {"hand.mp4": "핸드", "top.mp4": "탑뷰", "hand_right.mp4": "오른쪽 핸드"}
DASHBOARD = "종합 보고"
LEGACY_DASHBOARD = "시간 탐색"
TIMELINE_SOURCE = "시간축 데이터"


def office_program():
    return next((p for p in sorted(Path("/opt").glob("libreoffice*/program"), reverse=True)
                 if (p / "soffice").is_file() and (p / "python").is_file()), None)


def local_video(argument):
    uri = urlparse(argument)
    if uri.scheme == "file" and uri.netloc in ("", "localhost"):
        return Path(unquote(uri.path)).resolve()
    if not uri.scheme:
        return Path(argument).resolve()
    return None


def associated_report(video):
    if video is None or video.name not in CAMERA_NAMES:
        return None
    for ancestor in video.parents:
        if ancestor.name == "부하 영상":
            session = video.relative_to(ancestor).parent
            return ancestor.parent / session.parent / (session.name + ".xlsx")
    bundled = video.with_name("report.xlsx")
    if bundled.is_file():
        return bundled
    reports = list(video.parent.glob("(아이작심)act_*.xlsx"))
    return reports[0] if len(reports) == 1 else None


def connect_calc(pipe, attempts=40):
    import uno

    bootstrap = uno.getComponentContext()
    resolver = bootstrap.ServiceManager.createInstanceWithContext("com.sun.star.bridge.UnoUrlResolver", bootstrap)
    for attempt in range(attempts):
        try:
            ctx = resolver.resolve(f"uno:pipe,name={pipe};urp;StarOffice.ComponentContext")
            return ctx.ServiceManager.createInstanceWithContext("com.sun.star.frame.Desktop", ctx)
        except Exception:
            if attempt + 1 < attempts:
                time.sleep(0.15)
    raise RuntimeError("LibreOffice의 자동 동기화 연결을 열 수 없습니다")


def workbook(desktop, report):
    url = report.as_uri()
    doc = next((item for item in desktop.Components if unquote(getattr(item, "URL", "")) == unquote(url)), None)
    if doc is None and report.is_file():
        doc = desktop.loadComponentFromURL(url, "_default", 0, ())
    if doc is None:
        raise RuntimeError("Calc에서 보고서를 열 수 없습니다")
    return doc


def report_started(doc):
    sheets = doc.Sheets
    if sheets.hasByName(TIMELINE_SOURCE):
        started = sheets.getByName(TIMELINE_SOURCE).getCellRangeByName("Y1").String
        if started:
            return started
    if sheets.hasByName("요약"):
        return sheets.getByName("요약").getCellRangeByName("D2").String
    return ""


def is_active_report_copy(active, report, doc):
    active_url = getattr(active, "URL", "")
    active_path = local_video(active_url) if active_url else None
    sheets = getattr(active, "Sheets", None)
    if sheets is None or not active_path or not active_path.stem.startswith(report.stem + "_"):
        return False
    if not (sheets.hasByName(DASHBOARD) or sheets.hasByName(LEGACY_DASHBOARD)):
        return False
    started = report_started(doc)
    return bool(started and report_started(active) == started)


def timeline_control(doc):
    if doc.Sheets.hasByName(DASHBOARD):
        return doc.Sheets.getByName(DASHBOARD), "E5", True
    if doc.Sheets.hasByName(LEGACY_DASHBOARD):
        return doc.Sheets.getByName(LEGACY_DASHBOARD), "B3", False
    raise RuntimeError("이 보고서에는 시간 탐색 시트가 없습니다")


def seek_value(elapsed, duration, steps, uses_seconds):
    step = max(0, min(steps, round(steps * elapsed / duration)))
    return step * duration / steps if uses_seconds else step


def frame_mapping(sheet, camera, first_column=0):
    columns = sheet.createCursor()
    columns.gotoEndOfUsedArea(False)
    end = columns.RangeAddress.EndRow
    data = sheet.getCellRangeByPosition(first_column, 1, first_column + 2, max(1, end)).getDataArray()
    return sorted((video, elapsed) for name, elapsed, video in data if name == camera)


def recording_time(mapping, time_in_video):
    if not mapping:
        return time_in_video
    index = bisect_right(mapping, (time_in_video, float("inf")))
    if index == 0:
        return mapping[0][1]
    if index == len(mapping):
        return mapping[-1][1]
    left, right = mapping[index - 1], mapping[index]
    return left[1] + (right[1] - left[1]) * (time_in_video - left[0]) / (right[0] - left[0])


class PlaybackClock:
    """Render between VLC status samples while honoring pauses and seeks."""
    def __init__(self):
        self.position = 0.0
        self.sample = None
        self.anchor = 0.0
        self.playing = False
        self.rate = 1.0

    def time_at(self, now):
        if not self.playing or self.sample is None:
            return self.position
        estimated = self.position + (now - self.anchor) * self.rate
        # Stop extrapolating if VLC is buffering or has ceased reporting.
        return min(estimated, self.sample + 0.55 * self.rate)

    def update(self, position, playing, rate, now):
        if not playing or not self.playing or self.sample is None:
            self.position = position
        elif position != self.sample:
            estimate = self.time_at(now)
            difference = position - estimate
            if position < self.sample - 0.08 or abs(difference) > 0.38:
                self.position = position
            else:
                # Slight corrections keep the playhead moving forward without a jump.
                self.position = max(self.time_at(now - 1 / 30), estimate + difference * 0.18)
        elif rate != self.rate:
            self.position = self.time_at(now)
        else:
            return
        self.sample = position
        self.anchor = now
        self.playing = playing
        self.rate = rate


def start_vlc(video):
    with socket.socket() as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    password = secrets.token_urlsafe(24)
    process = subprocess.Popen([
        "/usr/bin/vlc", "--no-one-instance", "--extraintf=http", "--http-host=127.0.0.1",
        f"--http-port={port}", f"--http-password={password}", str(video),
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    auth = b64encode(f":{password}".encode()).decode()
    request = Request(f"http://127.0.0.1:{port}/requests/status.json", headers={"Authorization": f"Basic {auth}"})
    return process, request


def follow(program, report, video, lock_path):
    token = secrets.token_hex(16)
    marker = lock_path.with_name(token)
    marker.write_text(token)
    marker.replace(lock_path)
    pipe = f"omx-calc-sync-{os.getuid()}"
    try:
        desktop = connect_calc(pipe, attempts=1)
    except RuntimeError:
        subprocess.Popen([
            str(program / "soffice"), f"--accept=pipe,name={pipe};urp;StarOffice.ServiceManager",
        ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        desktop = connect_calc(pipe)
    active = desktop.CurrentComponent
    doc = workbook(desktop, report)
    if is_active_report_copy(active, report, doc):
        doc = active
    sheet, control_address, uses_seconds = timeline_control(doc)
    source = doc.Sheets.getByName(TIMELINE_SOURCE)
    cursor = source.createCursor()
    cursor.gotoEndOfUsedArea(False)
    steps = int(source.getCellRangeByName("Z1").Value) or cursor.RangeAddress.EndRow - 1
    duration = source.getCellByPosition(0, steps + 1).Value
    if steps <= 0 or duration <= 0:
        raise RuntimeError("이 보고서에는 탐색 가능한 녹화 시간이 없습니다")
    camera = CAMERA_NAMES[video.name]
    if doc.Sheets.hasByName("카메라 프레임"):
        mapping = frame_mapping(doc.Sheets.getByName("카메라 프레임"), camera)
    else:
        mapping = frame_mapping(source, camera, first_column=26)
    video_duration = (mapping[-1][0] + (mapping[-1][0] - mapping[-2][0]) if len(mapping) > 1 else 0)
    controller = doc.CurrentController
    controller.setActiveSheet(sheet)
    controller.select(sheet.getCellRangeByName("A1"))
    controller.setFirstVisibleRow(0)
    controller.setFirstVisibleColumn(0)
    cell = sheet.getCellRangeByName(control_address)
    process, request = start_vlc(video)
    clock = PlaybackClock()
    next_status = 0
    while process.poll() is None and lock_path.read_text() == token:
        now = time.monotonic()
        if now >= next_status:
            next_status = now + 0.08
            try:
                with urlopen(request, timeout=0.12) as response:
                    status = json.load(response)
                if status["state"] in ("playing", "paused"):
                    position = status["position"] * video_duration if video_duration else status["time"]
                    clock.update(position, status["state"] == "playing", float(status.get("rate", 1)), time.monotonic())
                elif clock.sample is not None:
                    clock.update(clock.time_at(time.monotonic()), False, clock.rate, time.monotonic())
            except (OSError, ValueError):
                pass
        if clock.sample is None:
            time.sleep(0.03)
            continue
        elapsed = recording_time(mapping, clock.time_at(time.monotonic()))
        value = seek_value(elapsed, duration, steps, uses_seconds)
        try:
            if cell.Value != value:
                modified = doc.isModified()
                cell.Value = value
                if not modified:
                    doc.setModified(False)
        except Exception:
            # The user closed the report. The opened VLC window can keep playing.
            break
        time.sleep(max(0, 1 / 30 - (time.monotonic() - now)))
    return 0

def main():
    if len(sys.argv) != 2:
        return 2
    argument = sys.argv[1]
    video = local_video(argument)
    report = associated_report(video)
    program = office_program()
    if not report or not program:
        return subprocess.call(["/usr/bin/vlc", argument])
    if not report.is_file():
        # A report can remain open in Calc after its file was moved or removed.
        # Avoid starting Calc just to search for a workbook if it is not running.
        pipe_path = Path("/tmp") / f"OSL_PIPE_{os.getuid()}_omx-calc-sync-{os.getuid()}"
        if not pipe_path.exists():
            return subprocess.call(["/usr/bin/vlc", argument])
    runtime = Path(os.environ.get("XDG_RUNTIME_DIR", f"/tmp/omx-sync-{os.getuid()}"))
    runtime.mkdir(mode=0o700, exist_ok=True)
    try:
        return follow(program, report, video, runtime / "omx-vlc-sync.active")
    except Exception as error:
        print(f"OMX 동기화 오류: {error}", file=sys.stderr)
        subprocess.run(["notify-send", "OMX 자동 동기화", str(error)], check=False)
        return subprocess.call(["/usr/bin/vlc", argument])


if __name__ == "__main__":
    sys.exit(main())
