from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, main

from sync import associated_report, is_active_report_copy, seek_value, timeline_control


class Sheets(dict):
    def hasByName(self, name):
        return name in self

    def getByName(self, name):
        return self[name]


def sheet(**cells):
    return SimpleNamespace(getCellRangeByName=lambda address: SimpleNamespace(String=cells.get(address, "")))


class ReportSyncTest(TestCase):
    def test_supports_seconds_and_legacy_sample_index(self):
        dashboard, legacy = sheet(), sheet()
        combined = SimpleNamespace(Sheets=Sheets({"종합 보고": dashboard}))
        previous = SimpleNamespace(Sheets=Sheets({"시간 탐색": legacy}))
        self.assertEqual(timeline_control(combined), (dashboard, "E5", True))
        self.assertEqual(timeline_control(previous), (legacy, "B3", False))
        self.assertEqual(seek_value(2.54, 6, 60, True), 2.5)
        self.assertEqual(seek_value(2.54, 6, 60, False), 25)
        self.assertEqual(seek_value(-1, 6, 60, True), 0)
        self.assertEqual(seek_value(9, 6, 60, True), 6)

    def test_only_the_active_copy_of_the_same_session_is_used(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            report = folder / "act_15.xlsx"
            started = "2026-12-05T09:05:47.829922+00:00"
            document = SimpleNamespace(Sheets=Sheets({
                "종합 보고": sheet(), "시간축 데이터": sheet(Y1=started),
            }))
            active = SimpleNamespace(URL=(folder / "act_15_copy.xlsx").as_uri(), Sheets=Sheets({
                "시간 탐색": sheet(), "요약": sheet(D2=started), "시간축 데이터": sheet(),
            }))
            self.assertTrue(is_active_report_copy(active, report, document))
            active.Sheets["요약"] = sheet(D2="another-session")
            self.assertFalse(is_active_report_copy(active, report, document))
            self.assertFalse(is_active_report_copy(None, report, document))

    def test_report_is_found_in_the_library_or_a_downloaded_bundle(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            library_video = folder / "부하 영상" / "26" / "12" / "05" / "act_15" / "hand_right.mp4"
            self.assertEqual(associated_report(library_video), folder / "26" / "12" / "05" / "act_15.xlsx")
            bundle_video = folder / "top.mp4"
            self.assertIsNone(associated_report(bundle_video))
            report = folder / "report.xlsx"
            report.touch()
            self.assertEqual(associated_report(bundle_video), report)
            self.assertIsNone(associated_report(folder / "unrelated.mp4"))


if __name__ == "__main__":
    main()
