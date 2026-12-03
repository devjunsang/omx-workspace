"""Create a local Excel report from a completed OMX telemetry CSV v1."""
import argparse
import csv
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import re
from tempfile import TemporaryDirectory

import xlsxwriter

from telemetry_schema import CSV_FIELDS, FIELDS

UNITS = {"position": "rad", "velocity": "rad/s", "effort": "N·m"}
MAX_DATA_ROWS = 1_048_575


@dataclass
class Stats:
    count: int = 0
    minimum: float | None = None
    maximum: float | None = None
    mean: float = 0.0

    def add(self, value):
        self.count += 1
        self.minimum = value if self.minimum is None else min(self.minimum, value)
        self.maximum = value if self.maximum is None else max(self.maximum, value)
        self.mean = self.mean * ((self.count - 1) / self.count) + value / self.count


@dataclass
class Joint:
    sheet: object
    first_received_ns: int
    rows: int = 0
    stats: dict = field(default_factory=lambda: {name: Stats() for name in FIELDS})


def sheet_name(source, joint, names):
    base = re.sub(r"[^a-zA-Z0-9_-]", "_", f"{source}_{joint}")[:31]
    candidate = base
    suffix = 2
    while candidate.casefold() in names:
        tag = f"_{suffix}"
        candidate = base[:31 - len(tag)] + tag
        suffix += 1
    names.add(candidate.casefold())
    return candidate


def read_value(row, key):
    if row[f"{key}_validity"] != "valid":
        return None
    number = float(row[key])
    if not math.isfinite(number):
        raise ValueError(f"{key} is marked valid but is non-finite")
    return number


def build_workbook(csv_path, output):
    with csv_path.open(newline="", encoding="utf-8") as file, xlsxwriter.Workbook(
        output, {"constant_memory": True, "strings_to_formulas": False, "strings_to_urls": False},
    ) as book:
        reader = csv.DictReader(file)
        if tuple(reader.fieldnames or ()) != CSV_FIELDS:
            raise ValueError("Expected the approved OMX telemetry CSV v1 columns")
        header = book.add_format({"bold": True, "bg_color": "#16324F", "font_color": "#FFFFFF"})
        decimal = book.add_format({"num_format": "0.000000"})
        summary = book.add_worksheet("Summary")
        headings = ["Source", "Joint", "Field", "Unit", "Valid", "Excluded", "Minimum", "Maximum", "Mean"]
        summary.write_row(0, 0, headings, header)
        summary.freeze_panes(1, 0)
        summary.set_column(0, 3, 19)
        summary.set_column(4, 8, 15)
        groups = {}
        names = {"summary"}
        for line, row in enumerate(reader, 2):
            try:
                if row.get(None) or any(row[key] is None for key in CSV_FIELDS) or row["schema_version"] != "1":
                    raise ValueError("Invalid CSV v1 row")
                received = int(row["received_utc_ns"])
                int(row["stamp_sec"])
                stamp_nsec = int(row["stamp_nanosec"])
                if not 0 <= stamp_nsec < 1_000_000_000 or not row["source"] or not row["joint"]:
                    raise ValueError("Missing identity or invalid ROS stamp")
                values = {key: read_value(row, key) for key in FIELDS}
            except (TypeError, ValueError) as error:
                raise ValueError(f"CSV line {line}: {error}") from error

            label = row["source"], row["joint"]
            if label not in groups:
                sheet = book.add_worksheet(sheet_name(*label, names))
                sheet.write_row(0, 0, ["Receive offset (s)", *CSV_FIELDS], header)
                sheet.freeze_panes(1, 0)
                sheet.set_column(0, 13, 19)
                groups[label] = Joint(sheet, received)
            group = groups[label]
            group.rows += 1
            if group.rows > MAX_DATA_ROWS:
                raise ValueError(f"One joint exceeds the Excel sheet row limit: {label}")
            cells = [values[key] if key in values else row[key] for key in CSV_FIELDS]
            group.sheet.write_number(group.rows, 0, (received - group.first_received_ns) / 1e9, decimal)
            group.sheet.write_row(group.rows, 1, cells)
            for key, number in values.items():
                if number is not None:
                    group.stats[key].add(number)

        for start, (label, group) in enumerate(groups.items()):
            for index, key in enumerate(FIELDS):
                stats = group.stats[key]
                summary.write_row(1 + start * len(FIELDS) + index, 0, [
                    *label, key, UNITS[key], stats.count, group.rows - stats.count,
                    stats.minimum, stats.maximum, stats.mean if stats.count else None,
                ])
            group.sheet.autofilter(0, 0, group.rows, len(CSV_FIELDS))
            if group.stats["position"].count:
                chart = book.add_chart({"type": "scatter", "subtype": "straight_with_markers"})
                chart.add_series({
                    "name": "Position",
                    "categories": [group.sheet.name, 1, 0, group.rows, 0],
                    "values": [group.sheet.name, 1, CSV_FIELDS.index("position") + 1,
                               group.rows, CSV_FIELDS.index("position") + 1],
                })
                chart.set_title({"name": f"{label[0]} · {label[1]}"})
                chart.set_x_axis({"name": "Receive offset (s)"})
                chart.set_y_axis({"name": "Position (rad)"})
                chart.set_legend({"none": True})
                group.sheet.insert_chart("P2", chart)
        if not groups:
            summary.write(1, 0, "No recorded joint samples")


def export_report(csv_path, output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output_dir) as folder:
        pending = Path(folder) / "report.xlsx"
        build_workbook(csv_path, pending)
        for sequence in range(10000):
            suffix = f"_{sequence:04d}" if sequence else ""
            destination = output_dir / f"{csv_path.stem}{suffix}.xlsx"
            try:
                os.link(pending, destination)
                return destination
            except FileExistsError:
                continue
    raise OSError("No available Excel report sequence")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    print(export_report(args.csv_path, args.output_dir))


if __name__ == "__main__":
    main()
