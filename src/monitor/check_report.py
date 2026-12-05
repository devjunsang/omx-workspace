"""Regression checks for the offline exporter and the immutable CSV input."""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree
from zipfile import ZipFile

from report import export_report
from telemetry_schema import CSV_FIELDS

XLS = {"m": "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}


def main():
    with TemporaryDirectory() as folder:
        directory = Path(folder)
        source = directory / "telemetry_fixture.csv"
        base = dict(
            schema_version=1, source="follower", joint="joint1", stamp_sec="1743500000",
            stamp_nanosec="123456789", received_utc_ns="1743500000123456789",
            clock_type="ros_header", position=0.0, velocity="", effort="",
            position_validity="valid", velocity_validity="missing", effort_validity="nonfinite",
        )
        with source.open("x", newline="") as handle:
            writer = csv.DictWriter(handle, CSV_FIELDS)
            writer.writeheader()
            writer.writerow(base)
            second = dict(base, position=0.5, received_utc_ns="1743500000623456789")
            writer.writerow(second)
            writer.writerow(dict(second, source="leader", position="", position_validity="missing"))
        contents = source.read_bytes()
        report = export_report(source, directory)
        duplicate = export_report(source, directory)
        assert report != duplicate and source.read_bytes() == contents
        with ZipFile(report) as book:
            assert book.testzip() is None
            assert "xl/charts/chart1.xml" in book.namelist()
            assert "xl/charts/chart2.xml" not in book.namelist()
            summary = ElementTree.fromstring(book.read("xl/worksheets/sheet1.xml"))
            def cell(name):
                return summary.find(f".//m:c[@r='{name}']/m:v", XLS).text
            assert (cell("E2"), cell("F2"), cell("G2"), cell("H2"), cell("I2")) == ("2", "0", "0", "0.5", "0.25")
            assert (cell("E4"), cell("F4")) == ("0", "2")
            sheet = ElementTree.fromstring(book.read("xl/worksheets/sheet2.xml"))
            text = [value.text for value in sheet.findall(".//m:is/m:t", XLS)]
            assert "1743500000123456789" in text
            assert sheet.find(".//m:c[@r='K2']/m:v", XLS) is None
        print("PASS CSV preserved, repeated exports do not overwrite, invalid values excluded, statistics and chart present")


if __name__ == "__main__":
    main()
