"""Publish locally saved reports and original recordings by recording day."""
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from urllib.parse import quote
from xml.etree import ElementTree
from zipfile import ZipFile
from zoneinfo import ZoneInfo

DEFAULT_REPORT_LIBRARY = Path(__file__).resolve().parents[1] / "보고서"
DEFAULT_SESSION_ROOT = DEFAULT_REPORT_LIBRARY / "원본 기록"

REPORT_ZONE = ZoneInfo("Asia/Seoul")
VIDEO_FOLDER = "부하 영상"
VIDEO_NAMES = {"front": "hand.mp4", "top": "top.mp4", "right": "hand_right.mp4"}
VIDEO_FILES = tuple(VIDEO_NAMES.values())
RELATIONSHIPS = "http://schemas.openxmlformats.org/package/2006/relationships"


def initialize_library(root):
    (root / VIDEO_FOLDER).mkdir(parents=True, exist_ok=True)


def reserve_report(root, started_at, prefix=""):
    """Claim an act number across processes using an exclusive file in its date folder."""
    day = Path(started_at.astimezone(REPORT_ZONE).strftime("%y/%m/%d"))
    directory = root / day
    directory.mkdir(parents=True, exist_ok=True)
    for number in range(1, 100_000):
        name = f"{prefix}act_{number}"
        booking = ReportDestination(root, day, name)
        if booking.exists():
            continue
        try:
            booking.reservation.touch(mode=0o600, exist_ok=False)
        except FileExistsError:
            continue
        # A previous exporter may have published and released its claim after our first check.
        if not booking.exists():
            return booking
        booking.release()
    raise OSError("No recording number available for this date")


class ReportDestination:
    def __init__(self, root, day, name):
        self.report_base = root / day / name
        self.video_directory = root / VIDEO_FOLDER / day / name
        self.reservation = self.report_base.with_name(f".{name}.pending")

    def exists(self):
        return (
            self.report_base.with_suffix(".ods").exists()
            or self.report_base.with_suffix(".xlsx").exists()
            or self.video_directory.exists()
        )

    def release(self):
        self.reservation.unlink(missing_ok=True)

    def publish_videos(self, source_dir):
        originals = [source_dir / name for name in VIDEO_FILES if (source_dir / name).is_file()]
        if not originals:
            return None
        parent = self.video_directory.parent
        parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=parent, prefix=".omx-video-") as temp:
            stage = Path(temp) / self.video_directory.name
            stage.mkdir(mode=0o700)
            for original in originals:
                shutil.copyfile(original, stage / original.name)
            if self.video_directory.exists():
                raise FileExistsError("The act video directory already exists")
            stage.rename(self.video_directory)
        return self.video_directory

    def publish_workbook(self, source_dir):
        destination = self.report_base.with_suffix(".xlsx")
        with TemporaryDirectory(dir=destination.parent, prefix=".omx-report-") as temp:
            stage = Path(temp) / destination.name
            write_linked_xlsx(source_dir / "report.xlsx", stage, self.video_directory, destination.parent)
            # The complete workbook becomes visible atomically, without overwriting an older act.
            os.link(stage, destination)
        return destination


def write_linked_xlsx(source, destination, videos, workbook_directory):
    """Point a standalone XLSX at the archived videos for its act."""
    relative = Path(os.path.relpath(videos, workbook_directory)).as_posix()
    with ZipFile(source) as original, ZipFile(destination, "w") as saved:
        for item in original.infolist():
            data = original.read(item)
            if item.filename.endswith(".rels"):
                links = ElementTree.fromstring(data)
                changed = False
                for link in links.findall(f"{{{RELATIONSHIPS}}}Relationship"):
                    target = link.get("Target")
                    if link.get("TargetMode") == "External" and target in VIDEO_FILES:
                        link.set("Target", quote(f"{relative}/{target}", safe="/."))
                        changed = True
                if changed:
                    data = ElementTree.tostring(links, encoding="utf-8", xml_declaration=True)
            saved.writestr(item, data)
