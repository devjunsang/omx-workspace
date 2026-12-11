"""Build the sampled time grid and editable charts for the session report."""
from bisect import bisect_right
from collections import defaultdict
from itertools import zip_longest
from math import ceil, floor, isfinite, log10

from xlsxwriter.utility import xl_col_to_name

from follower_position import tool_xyz


REPORT = "종합 보고"
GRID = "시간축 데이터"
LOAD = "모터 부하 크기"
POSITION = "팔 끝 좌표"
CURRENT = "모터 전류"
JOINT_ANGLE = "시뮬레이션 관절 각도"
JOINT_TORQUE = "PhysX 추정 관절 토크"
PLOTS = ((LOAD, "%"), (POSITION, "mm"), (CURRENT, "mA, 부호 포함"),
         (JOINT_ANGLE, "rad"), (JOINT_TORQUE, "N·m"))
COLORS = ("#187485", "#A74F28", "#62539B", "#387949", "#B84E75", "#596C82")
ARM_JOINTS = {f"joint{i}" for i in range(1, 6)}
ARMS = {"follower_left": "L ", "follower_right": "R "}
MAX_ROWS = 1_048_576


class Replay:
    def __init__(self):
        self.simulated = False
        self.duration = 0
        self.series = defaultdict(lambda: defaultdict(dict))

    def add(self, event, time):
        self.duration = max(self.duration, time)
        source = event.get("source", "follower")
        prefix = ARMS.get(source, "")
        if event["kind"] == "start":
            self.simulated = event.get("mode") == "Isaac Sim"
        elif event["kind"] == "load":
            for name, value in event["signed_percent"].items():
                self.series[LOAD][prefix + name][time] = abs(value) if value is not None else None
        elif event["kind"] == "motor_telemetry":
            for sample in event["samples"]:
                if sample["source_interface"] == "Present Current":
                    self.series[CURRENT][prefix + sample["joint"]][time] = (
                        sample["value"] if sample["validity"] == "valid" else None
                    )
        elif event["kind"] == "joint_state":
            sources = defaultdict(dict)
            for row in event["samples"]:
                if row["source"] in ("follower", *ARMS):
                    positions = sources[row["source"]]
                    if self.simulated and row["joint"] in ARM_JOINTS:
                        label = ARMS.get(row["source"], "") + row["joint"]
                        for group, field in ((JOINT_ANGLE, "position"), (JOINT_TORQUE, "effort")):
                            self.series[group][label][time] = row.get(field) if row.get(f"{field}_validity") == "valid" else None
                    if row["position_validity"] == "valid":
                        positions[row["joint"]] = row["position"]
            for role, positions in sources.items():
                joints = [positions.get(f"joint{i}") for i in range(1, 6)]
                xyz = tool_xyz(joints) if all(v is not None and isfinite(v) for v in joints) else (None,) * 3
                for axis, value in zip("XYZ", xyz):
                    self.series[POSITION][ARMS.get(role, "") + axis][time] = value

    def write_grid(self, book, initial_seconds, started, frame_rows):
        steps = min(10000, max(1, round(self.duration * 100)))
        times = [self.duration * i / steps for i in range(steps + 1)]
        selected = min(steps, floor(initial_seconds / self.duration * steps + 0.5)) if self.duration else 0
        source = book.add_worksheet(GRID)
        source.hide()
        source.write("A1", "경과 시간 (초)")
        groups = {}
        all_lines = []
        sim_lines = []
        for group, _ in PLOTS:
            lines = {}
            for name, samples in sorted(self.series[group].items()):
                ordered = sorted(samples)
                values = [
                    samples[ordered[i - 1]]
                    if (i := bisect_right(ordered, t)) and (group == LOAD or t - ordered[i - 1] <= 1)
                    else None
                    for t in times
                ]
                if not any(v is not None for v in values):
                    continue
                storage = sim_lines if group in (JOINT_ANGLE, JOINT_TORQUE) else all_lines
                column = (29 if storage is sim_lines else 1) + len(storage)
                source.write(0, column, f"{group} {name}")
                lines[name] = column, values
                storage.append(values)
            if lines:
                groups[group] = lines
        source.write("Y1", started)
        source.write("Z1", steps)
        source.write_row("AA1", ["카메라", "경과 (s)", "영상 위치 (s)"])
        for index, (time, frame) in enumerate(zip_longest(times, frame_rows), 1):
            if index >= MAX_ROWS:
                break
            if time is not None:
                source.write_row(index, 0, [time, *(line[index - 1] for line in all_lines)])
            if frame is not None:
                source.write_row(index, 26, frame)
            if time is not None and sim_lines:
                source.write_row(index, 29, [line[index - 1] for line in sim_lines])
        return ReplayGrid(times, groups, selected)


class ReplayGrid:
    def __init__(self, times, groups, selected):
        self.times = times
        self.groups = groups
        self.selected = selected
        self.last = len(times) + 1
        self.elapsed = times[selected]

    def value(self, group, name):
        line = self.groups.get(group, {}).get(name)
        if line is None:
            return None, ""
        column, values = line
        ref = xl_col_to_name(column)
        sample = f"INDEX('{GRID}'!${ref}$2:${ref}${self.last},$W$5)"
        formula = f'=IF($W$5="","",IF(COUNT({sample}),{sample},""))'
        value = values[self.selected]
        return formula, value if value is not None else ""

    def add_charts(self, book, sheet, row):
        definitions = [(group, unit, self.groups[group]) for group, unit in PLOTS if group in self.groups]
        offsets = ((1, 0), (7, 40), (14, 26))
        box = {1: 1064, 2: 534, 3: 352}
        charts = []
        for index, (group, unit, lines) in enumerate(definitions):
            chart = book.add_chart({"type": "scatter", "subtype": "straight"})
            values_in_plot = [value for _, values in lines.values() for value in values if value is not None]
            low, high = min([0, *values_in_plot]), max([0, *values_in_plot])
            step = {LOAD: 10, CURRENT: 25, POSITION: 50}.get(group)
            if step is None:
                spread = high - low
                step = 10 ** floor(log10(spread / 4)) if spread > 0 else 0.01
            low, high = floor(low / step) * step, max(step, ceil(high / step) * step)
            for line_index, (name, (column, values)) in enumerate(lines.items()):
                chart.add_series({
                    "name": name.replace("gripper_joint_1", "그리퍼"),
                    "categories": [GRID, 1, 0, self.last - 1, 0],
                    "values": [GRID, 1, column, self.last - 1, column],
                    "categories_data": self.times, "values_data": values,
                    "line": {"color": COLORS[line_index % len(COLORS)], "width": 1.4,
                             **({"dash_type": "dash"} if name.startswith("R ") else {})},
                })
            marker_col = 23 + 2 * index
            chart.add_series({
                "name": "선택 시점",
                "categories": [REPORT, row, marker_col, row + 1, marker_col],
                "values": [REPORT, row, marker_col + 1, row + 1, marker_col + 1],
                "categories_data": [self.elapsed] * 2, "values_data": [low, high],
                "line": {"color": "#233B50", "width": 1.5, "dash_type": "dash"},
            })
            chart.set_title({"name": f"{group} ({unit})", "name_font": {"size": 11, "color": "#233B50"}})
            chart.set_x_axis({"min": 0, "max": self.times[-1] or 1, "crossing": "min",
                              "label_position": "low", "num_format": '0.##"초"',
                              "num_font": {"size": 9}})
            chart.set_y_axis({"min": low, "max": high, "crossing": "min", "num_format": "0.###" if group in (JOINT_ANGLE, JOINT_TORQUE) else "0",
                              "major_unit": max(step, ceil((high - low) / (5 * step)) * step),
                              "num_font": {"size": 9},
                              "major_gridlines": {"visible": True, "line": {"color": "#DFE7EE"}}})
            chart.set_chartarea({"border": {"color": "#D5DFE8"}})
            chart.set_legend({"position": "bottom", "font": {"size": 9}})
            chart.show_hidden_data()
            chart.show_blanks_as("gap")
            chart.set_size({"width": box[len(definitions)], "height": 224})
            col, x_offset = offsets[index] if len(definitions) == 3 else ((1, 0), (11, 8))[index]
            sheet.insert_chart(row, col, chart, {"x_offset": x_offset})
            charts.append((marker_col, low, high))
        for line in range(2):
            for col, low, high in charts:
                sheet.write_formula(row + line, col, '=IF($W$5="",NA(),$I$5)', None, self.elapsed)
                sheet.write_number(row + line, col + 1, (low, high)[line])
