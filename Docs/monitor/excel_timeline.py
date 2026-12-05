"""Build a workbook-native replay chart and its linked scroll bar."""
from bisect import bisect_right
from collections import defaultdict
from itertools import zip_longest
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

from xlsxwriter.utility import xl_col_to_name

REPLAY = "시간 탐색"
REL_NS = "http://schemas.openxmlformats.org/package/2006/relationships"
DOC_REL = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
COLORS = ("#187485", "#A74F28", "#62539B", "#387949", "#B84E75", "#596C82")


class Replay:
    def __init__(self):
        self.duration = 0
        self.series = defaultdict(lambda: defaultdict(dict))

    def add(self, event, time):
        self.duration = max(self.duration, time)
        if event["kind"] == "load":
            for name, value in event["signed_percent"].items():
                self.series["모터 부하"][name][time] = value
        elif event["kind"] == "joint_state":
            for sample in event["samples"]:
                if sample["source"] == "follower":
                    self.series["종동 관절 위치"][sample["joint"]][time] = (
                        sample["position"] if sample["position_validity"] == "valid" else None
                    )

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
    dashboard.write("A6", f"스크롤바를 움직이거나 B3에 0~{steps} 사이의 번호를 입력하세요.")
    dashboard.write_url("A7", f"internal:'{REPLAY}'!A52", string="카메라 영상으로 이동")
    dashboard.data_validation("B3", {"validate": "integer", "criteria": "between", "minimum": 0, "maximum": steps})
    source.write(0, 0, "경과 시간 (초)")
    groups = []
    all_lines = []
    for group, unit in (("모터 부하", "%"), ("종동 관절 위치", "rad")):
        lines = []
        for name, samples in sorted(replay.series.get(group, {}).items()):
            ordered = sorted(samples)
            values = [samples[ordered[i - 1]] if (i := bisect_right(ordered, t)) else None for t in times]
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
        display_row += 2
    dashboard.set_column("L:Q", 12, None, {"hidden": True})
    markers = []
    for index, (group, unit, lines) in enumerate(groups):
        chart = book.add_chart({"type": "scatter", "subtype": "straight"})
        limits = [v for _, _, values in lines for v in values if v is not None]
        low, high = (min(limits + [0]), max(limits + [0]))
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
        chart.set_y_axis({"name": unit, "min": low, "max": high})
        chart.set_legend({"position": "bottom"})
        chart.show_hidden_data()
        chart.show_blanks_as("gap")
        chart.set_size({"width": 820, "height": 325})
        dashboard.insert_chart(15 + 17 * index, 0, chart)
    for row in (12, 13):
        for column, low, high in markers:
            dashboard.write_formula(row, column, "=$B$4", None, 0)
            dashboard.write_number(row, column + 1, low if row == 12 else high)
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
