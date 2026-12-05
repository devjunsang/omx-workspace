"""Build a workbook-native replay chart and its linked scroll bar."""
from bisect import bisect_right
from collections import defaultdict
from itertools import zip_longest
from pathlib import Path
from math import ceil, floor, isfinite
from xml.etree import ElementTree as ET
from zipfile import ZipFile

from xlsxwriter.utility import xl_col_to_name, xl_rowcol_to_cell

from follower_position import tool_xyz

REPLAY = "시간 탐색"
REL_NS = "http://schemas.openxmlformats.org/package/2006/relationships"
DOC_REL = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
COLORS = ("#187485", "#A74F28", "#62539B", "#387949", "#B84E75", "#596C82")


class Replay:
    def __init__(self):
        self.duration = 0
        self.series = defaultdict(lambda: defaultdict(dict))

    def add(self, event, time):
        source = event.get("source", "follower")
        prefix = {"follower_left": "L ", "follower_right": "R "}.get(source, "")
        self.duration = max(self.duration, time)
        if event["kind"] == "load":
            for name, value in event["signed_percent"].items():
                self.series["모터 부하 크기"][prefix + name][time] = abs(value) if value is not None else None
        elif event["kind"] == "motor_telemetry":
            for sample in event["samples"]:
                if sample["source_interface"] == "Present Current":
                    self.series["모터 전류"][prefix + sample["joint"]][time] = (
                        sample["value"] if sample["validity"] == "valid" else None
                    )
        elif event["kind"] == "joint_state":
            for role, label in (("follower", ""), ("follower_left", "L "), ("follower_right", "R ")):
                rows = [sample for sample in event["samples"] if sample["source"] == role]
                if not rows:
                    continue
                positions = {row["joint"]: row["position"] for row in rows if row["position_validity"] == "valid"}
                joints = [positions.get(f"joint{i}") for i in range(1, 6)]
                xyz = tool_xyz(joints) if all(v is not None and isfinite(v) for v in joints) else (None,) * 3
                for axis, value in zip("XYZ", xyz):
                    self.series["팔 끝 위치 XYZ"][label + axis][time] = value


def shade_current(book, sheet, row, first, last):
    """Apply absolute-current color bands, saturating at 100 mA."""
    cell = xl_rowcol_to_cell(row, first)
    for band in range(10, -1, -1):
        rgb = tuple(round(255 + (target - 255) * band / 10) for target in (107, 33, 168))
        color = book.add_format({
            "bg_color": "#{:02X}{:02X}{:02X}".format(*rgb),
            "font_color": "#FFFFFF" if band >= 7 else "#172536",
        })
        sheet.conditional_format(row, first, row, last, {
            "type": "formula", "criteria": f"=AND(ISNUMBER({cell}),ABS({cell})>={band * 10})",
            "format": color, "stop_if_true": True,
        })


def finish_replay(book, sheet, replay, header, frame_rows=()):
    # Build dashboard and hidden source grid independently so they can stream in row order.
    source = book.add_worksheet("시간축 데이터")
    source.hide()
    dashboard = sheet
    dashboard.hide_gridlines(2)
    dashboard.set_column("A:A", 20)
    dashboard.set_column("B:J", 13)
    steps = min(10000, max(1, round(replay.duration * 100)))
    times = [replay.duration * i / steps for i in range(steps + 1)]
    last = steps + 2
    number = book.add_format({"num_format": "0.000"})
    control = book.add_format({"bold": True, "bg_color": "#E1F0F5"})
    dashboard.write("A1", "OMX 시간 탐색", header)
    dashboard.write("A3", "위치 번호", header)
    dashboard.write("B3", 0, control)
    dashboard.write("A4", "경과 시간 (초)", header)
    dashboard.write_formula("B4", f"=INDEX('시간축 데이터'!$A$2:$A${last},1+MAX(0,MIN({steps},INT(B3))))", number, 0)
    dashboard.write("A6", f"스크롤바 또는 B3 (0~{steps}) · XYZ 기준: 로봇 베이스 link0")
    dashboard.write_url("A7", f"internal:'{REPLAY}'!A52", string="카메라 영상으로 이동")
    dashboard.data_validation("B3", {"validate": "integer", "criteria": "between", "minimum": 0, "maximum": steps})
    source.write(0, 0, "경과 시간 (초)")
    groups = []
    all_lines = []
    for group, unit in (("모터 부하 크기", "%"), ("팔 끝 위치 XYZ", "mm"), ("모터 전류", "mA")):
        lines = []
        for name, samples in sorted(replay.series.get(group, {}).items()):
            ordered = sorted(samples)
            values = [
                samples[ordered[i - 1]]
                if (i := bisect_right(ordered, t)) and (group == "모터 부하 크기" or t - ordered[i - 1] <= 1)
                else None
                for t in times
            ]
            column = len(all_lines) + 1
            source.write(0, column, f"{group} {name}")
            lines.append((name, column, values))
            all_lines.append(values)
        if lines:
            groups.append((group, unit, lines))
    source.write("Z1", steps)
    source.write_row("AA1", ["카메라", "경과 (s)", "영상 위치 (s)"])
    for index, (time, frame) in enumerate(zip_longest(times, frame_rows), 1):
        if index >= 1_048_576:
            break
        if time is not None:
            source.write_row(index, 0, [time, *(line[index - 1] for line in all_lines)])
        if frame is not None:
            source.write_row(index, 26, frame)
    display_row = 7
    for group, unit, lines in groups:
        dashboard.write_row(display_row, 0, [f"{group} ({unit})", *(name for name, _, _ in lines)], header)
        for output, (_, column, values) in enumerate(lines, 1):
            ref = xl_col_to_name(column)
            selected = f"INDEX('시간축 데이터'!${ref}$2:${ref}${last},1+MAX(0,MIN({steps},INT($B$3))))"
            dashboard.write_formula(display_row + 1, output, f'=IF(ISNUMBER({selected}),{selected},"")',
                                    number, values[0] if values[0] is not None else "")
        if group == "모터 전류":
            shade_current(book, dashboard, display_row + 1, 1, len(lines))
        display_row += 2
    if "모터 전류" not in {group for group, _, _ in groups}:
        dashboard.write(display_row, 0, "Joint 4 · Joint 5 · 그리퍼 전류 (mA): 미기록")
    dashboard.set_column("L:Q", 12, None, {"hidden": True})
    markers = []
    for index, (group, unit, lines) in enumerate(groups):
        chart = book.add_chart({"type": "scatter", "subtype": "straight"})
        limits = [v for _, _, values in lines for v in values if v is not None]
        low, high = (min(limits + [0]), max(limits + [0]))
        axis_options = {"num_format": "0"}
        if group == "모터 부하 크기":
            low, high = 0, 100
            axis_options["major_unit"] = 10
        elif group == "팔 끝 위치 XYZ":
            low, high = floor(low / 10) * 10, ceil(high / 10) * 10
        if low == high:
            high = low + 1
        for line_index, (name, column, values) in enumerate(lines):
            chart.add_series({"name": name,
                              "categories": [source.name, 1, 0, steps + 1, 0],
                              "values": [source.name, 1, column, steps + 1, column],
                              "categories_data": times, "values_data": values,
                              "line": {"color": COLORS[line_index % len(COLORS)], "width": 1.4}})
        marker_col = 11 + index * 2
        chart.add_series({"name": "선택한 시점",
                          "categories": [dashboard.name, 12, marker_col, 13, marker_col],
                          "values": [dashboard.name, 12, marker_col + 1, 13, marker_col + 1],
                          "categories_data": [0, 0], "values_data": [low, high],
                          "line": {"color": "#222B38", "width": 2}})
        markers.append((marker_col, low, high))
        chart.set_title({"name": group})
        chart.set_x_axis({"name": "녹화 시간 (초)", "min": 0, "max": replay.duration or 1})
        chart.set_y_axis({"name": unit, "min": low, "max": high, **axis_options})
        chart.set_legend({"position": "bottom"})
        chart.show_hidden_data()
        chart.show_blanks_as("gap")
        chart.set_size({"width": 820, "height": 325})
        if group == "모터 전류":
            dashboard.insert_chart(15, 17, chart)
        else:
            dashboard.insert_chart(15 + 17 * index, 0, chart)
    for row in (12, 13):
        for column, low, high in markers:
            dashboard.write_formula(row, column, "=$B$4", None, 0)
            dashboard.write_number(row, column + 1, low if row == 12 else high)
    # In constant-memory mode writing the link earlier would flush marker row 13.
    if any(group == "모터 전류" for group, _, _ in groups):
        dashboard.write_url("A14", f"internal:'{REPLAY}'!R16", string="모터 전류 그래프 열기")
    return steps


def add_scrollbar(path, sheet_number, steps):
    """Attach the Excel Forms control to the chart sheet's B3 input."""
    sheet = f"xl/worksheets/sheet{sheet_number}.xml"
    relationships = f"xl/worksheets/_rels/sheet{sheet_number}.xml.rels"
    drawing = "xl/drawings/omx-scrollbar.vml"
    staging = Path(path).with_suffix(".scroll.tmp")
    vml = f'''<xml xmlns:v="urn:schemas-microsoft-com:vml" xmlns:o="urn:schemas-microsoft-com:office:office"
 xmlns:x="urn:schemas-microsoft-com:office:excel">
 <o:shapelayout v:ext="edit"><o:idmap v:ext="edit" data="2"/></o:shapelayout>
 <v:shapetype id="_x0000_t201" coordsize="21600,21600" o:spt="201" path="m,l,21600r21600,l21600,xe"/>
 <v:shape id="_x0000_s2049" type="#_x0000_t201" style="position:absolute;margin-left:176pt;margin-top:28pt;width:360pt;height:17pt;z-index:1" o:button="t">
  <x:ClientData ObjectType="Scroll"><x:Anchor>2, 4, 1, 3, 8, 10, 2, 6</x:Anchor>
   <x:AutoFill>False</x:AutoFill><x:Val>0</x:Val><x:Min>0</x:Min><x:Max>{steps}</x:Max>
   <x:Inc>1</x:Inc><x:Page>{max(1, steps // 20)}</x:Page><x:Horiz/>
   <x:FmlaLink>'{REPLAY}'!$B$3</x:FmlaLink>
  </x:ClientData>
 </v:shape></xml>'''
    try:
        with ZipFile(path) as original, ZipFile(staging, "w") as output:
            rel = ET.fromstring(original.read(relationships)) if relationships in original.namelist() else ET.Element(f"{{{REL_NS}}}Relationships")
            ET.SubElement(rel, f"{{{REL_NS}}}Relationship", {
                "Id": "rIdFormScroll", "Type": f"{DOC_REL}/vmlDrawing", "Target": "../drawings/omx-scrollbar.vml",
            })
            for item in original.infolist():
                data = original.read(item)
                if item.filename == sheet:
                    data = data.replace(b"</worksheet>", (
                        f'<legacyDrawing xmlns:r="{DOC_REL}" r:id="rIdFormScroll"/></worksheet>'
                    ).encode())
                elif item.filename == relationships:
                    data = ET.tostring(rel)
                elif item.filename == "[Content_Types].xml" and b'Extension="vml"' not in data:
                    data = data.replace(b"</Types>", b'<Default Extension="vml" ContentType="application/vnd.openxmlformats-officedocument.vmlDrawing"/></Types>')
                output.writestr(item, data)
            if relationships not in original.namelist():
                output.writestr(relationships, ET.tostring(rel))
            output.writestr(drawing, vml)
        staging.replace(path)
    finally:
        staging.unlink(missing_ok=True)
