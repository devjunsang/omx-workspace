"""Expire only videos managed by the Sub_OMX recorder."""
import logging
from pathlib import Path
import re
import shutil
from tempfile import TemporaryDirectory
import time
from zipfile import BadZipFile, ZipFile

from report_library import DEFAULT_REPORT_LIBRARY, DEFAULT_SESSION_ROOT, VIDEO_FILES, VIDEO_FOLDER

RETENTION_SECONDS = 3 * 24 * 60 * 60
MARKER = ".sub-omx-video-expiry"
SESSION_NAME = re.compile(r"session_\d{8}T\d{6}Z_\d{4}")
ACT_NAME = re.compile(r"(?:\((?:아이작심|실물)\))?act_\d+")


def mark_video_expiry(directory, now=None):
    if directory is not None and any((directory / name).is_file() for name in VIDEO_FILES):
        now = time.time() if now is None else now
        (directory / MARKER).write_text(str(now + RETENTION_SECONDS) + "\n", encoding="ascii")


def strip_archive_videos(path):
    if not path.is_file() or path.is_symlink():
        return
    with TemporaryDirectory(dir=path.parent, prefix=".retention-") as directory:
        replacement = Path(directory) / path.name
        with ZipFile(path) as source:
            if not set(source.namelist()).intersection(VIDEO_FILES):
                return
            with ZipFile(replacement, "w") as target:
                for member in source.infolist():
                    if member.filename not in VIDEO_FILES:
                        with source.open(member) as original, target.open(member, "w") as output:
                            shutil.copyfileobj(original, output)
        replacement.replace(path)


def prune_videos(session_root, library_root, now=None):
    """Remove expired MP4s, including their copies inside downloadable archives."""
    now = time.time() if now is None else now
    roots = [(session_root, f"*/{MARKER}", SESSION_NAME)]
    if library_root is not None:
        roots.append((library_root / VIDEO_FOLDER, f"*/*/*/*/{MARKER}", ACT_NAME))
    for root, pattern, folder_name in roots:
        for marker in root.glob(pattern):
            folder = marker.parent
            relative = marker.relative_to(root)
            if not folder_name.fullmatch(folder.name) or (root / relative).resolve() != root.resolve() / relative:
                continue
            if marker.is_symlink():
                continue
            try:
                if float(marker.read_text(encoding="ascii")) > now:
                    continue
                strip_archive_videos(folder / "recording.zip")
                for name in VIDEO_FILES:
                    (folder / name).unlink(missing_ok=True)
                marker.unlink(missing_ok=True)
            except (BadZipFile, ValueError, OSError) as error:
                logging.warning("Could not expire Sub_OMX videos in %s: %s", folder, error)


if __name__ == "__main__":
    prune_videos(DEFAULT_SESSION_ROOT, DEFAULT_REPORT_LIBRARY)
