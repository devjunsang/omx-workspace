"""Write the documented, filterable data sheets in an OMX session report."""
from dataclasses import dataclass

from motor_telemetry import MOTORS

MAX_ROWS = 1_048_576
ELAPSED = ("elapsed", "경과 (s)", 17, "seconds")
SOURCE = ("source", "출처", 21)
JOINT = ("joint", "관절", 23)
ROS_TIME = (("stamp_sec", "ROS 시각 (s)", 17),
            ("stamp_nanosec", "ROS 시각 (ns)", 18, "nanoseconds"))
ROS_NOTE = "ROS 시각은 메시지 헤더의 초와 나노초를 합쳐 읽습니다."
ELAPSED_NOTE = "경과(s)는 수집 시작부터의 시간입니다."
STATE_FIELDS = (
    ("position", "위치 (rad)", 18, "reading"),
    ("velocity", "속도 (rad/s)", 18, "reading"),
    ("effort", "Effort (N·m)", 18, "reading"),
)
COMMAND_FIELDS = (
    ("positions", "목표 위치 (rad)", 22, "reading"),
    ("velocities", "목표 속도 (rad/s)", 23, "reading"),
    ("accelerations", "목표 가속도 (rad/s²)", 24, "reading"),
    ("effort", "명령 Effort (N·m)", 22, "reading"),
)
FIELD_NAMES = {"position": "위치", "velocity": "속도", "effort": "Effort"}


class DataSheet:
    def __init__(self, book, sheet, columns, notes, formats):
        self.book, self.sheet = book, sheet
        self.name = sheet.name
        self.columns, self.notes, self.formats = columns, notes, formats
        self.page = 1
        self._start_page()

    def _start_page(self):
        self.sheet.hide_gridlines(2)
        self.sheet.set_zoom(90)
        # Short tables still need enough width to show the legend at ordinary zoom.
        width_total = sum(width for _, _, width, *_ in self.columns)
        for index, (_, _, width, *kind) in enumerate(self.columns):
            if index == len(self.columns) - 1:
                width += max(0, 65 - width_total)
            self.sheet.set_column(index, index, width, self.formats[kind[0]] if kind else None)
        last_column = len(self.columns) - 1
        self.sheet.set_row(0, 28)
        self.sheet.merge_range(0, 0, 0, last_column, self.name, self.formats["title"])
        for row, note in enumerate(self.notes, 1):
            self.sheet.set_row(row, 27 if width_total < 85 else 22)
            self.sheet.merge_range(row, 0, row, last_column, note, self.formats["note"])
        self.header_row = len(self.notes) + 2
        self.sheet.set_row(self.header_row, 27)
        self.sheet.write_row(self.header_row, 0, [item[1] for item in self.columns], self.formats["header"])
        self.row = self.header_row + 1
        self.sheet.freeze_panes(self.row, 0)

    def write(self, values):
        if self.row >= MAX_ROWS:
            self.finish()
            self.page += 1
            self.sheet = self.book.add_worksheet(f"{self.name} {self.page}")
            self._start_page()
        self.sheet.write_row(self.row, 0, [values.get(item[0]) for item in self.columns])
        self.row += 1

    def finish(self):
        if self.row > self.header_row + 1:
            self.sheet.autofilter(self.header_row, 0, self.row - 1, len(self.columns) - 1)
        else:
            self.sheet.write(self.row, 0, "기록 없음", self.formats["note"])


def report_formats(book):
    return {
        "title": book.add_format({"bold": True, "font_size": 15, "font_color": "#FFFFFF",
                                  "bg_color": "#163047", "valign": "vcenter", "indent": 1}),
        "note": book.add_format({"font_size": 10, "font_color": "#30475A", "bg_color": "#F0F5FA",
                                 "valign": "vcenter", "text_wrap": True, "indent": 1}),
        "header": book.add_format({"bold": True, "font_color": "#163047", "bg_color": "#DCE7F0",
                                   "valign": "vcenter", "text_wrap": True}),
        "seconds": book.add_format({"num_format": "0.000000000"}),
        "nanoseconds": book.add_format({"num_format": "000000000"}),
        "reading": book.add_format({"num_format": "0.000000"}),
        "percent_points": book.add_format({"num_format": "0.0"}),
    }


def set_stamp(row, stamp):
    row["stamp_sec"], row["stamp_nanosec"] = stamp


def source_column(roles):
    return (SOURCE,) if roles - {"follower"} else ()


def motor_key(role, sample):
    return role, sample["motor_id"], sample["source_interface"]


@dataclass
class MotorCoverage:
    observed: bool = False
    invalid: bool = False
    raw_differs: bool = False


class ReportDetails:
    def __init__(self, book, joints, arm_labels, events):
        self.joints, self.arm_labels = joints, arm_labels
        self.current_joints = tuple(joint for motor_id, joint, _ in MOTORS.values() if motor_id >= 14)
        self.book, self.formats = book, report_formats(book)
        self.state_fields, self.state_errors, self.roles = set(), set(), set()
        self.command_fields, self.command_sources = set(), set()
        self.load_sources, self.current_sources = set(), set()
        self.motor_coverage = {}
        for event in events:
            self._scan(event)
        self.motor_sources = {key[0] for key, seen in self.motor_coverage.items() if seen.observed}
        self.state_exceptions = any(
            field in self.state_fields or status not in {"missing", "nonfinite"}
            for field, status in self.state_errors
        )
        self.states = self._state_sheet()
        self.commands = self._command_sheet()
        self.loads = self._load_sheet()
        self.summary_sheet = book.add_worksheet("모터 요약")
        self.motors = self._motor_sheet()
        self.currents = self._current_sheet()

    def _scan(self, event):
        role = event.get("source", "follower")
        kind = event["kind"]
        if kind == "joint_state":
            for sample in event["samples"]:
                self.roles.add(sample["source"])
                for key, *_ in STATE_FIELDS:
                    if sample.get(key) is not None:
                        self.state_fields.add(key)
                    status = sample.get(f"{key}_validity", "missing")
                    if status != "valid":
                        self.state_errors.add((key, status))
        elif kind == "command" and event["joint_names"] and event["points"]:
            self.command_sources.add(role)
            if len(event["points"]) > 1:
                self.command_fields.add("point")
            if any(event["ros_stamp"]):
                self.command_fields.add("stamp_sec")
            if event["frame_id"]:
                self.command_fields.add("frame")
            count = len(event["joint_names"])
            for point in event["points"]:
                if any(point["time_from_start"]):
                    self.command_fields.add("point_time")
                self.command_fields.update(key for key, *_ in COMMAND_FIELDS
                                           if any(value is not None for value in point[key][:count]))
        elif kind == "load":
            if any(value is not None for value in event["signed_percent"].values()):
                self.load_sources.add(role)
        elif kind == "motor_telemetry":
            for sample in event["samples"]:
                key = motor_key(role, sample)
                coverage = self.motor_coverage.get(key)
                if coverage is None:
                    coverage = self.motor_coverage[key] = MotorCoverage()
                status, raw, value = sample["validity"], sample["raw_value"], sample["value"]
                if sample["source_interface"] == "Present Current" and status == "valid" and value is not None:
                    self.current_sources.add(role)
                coverage.observed |= status != "missing" or raw is not None or value is not None
                coverage.invalid |= status != "valid"
                coverage.raw_differs |= raw != value

    def _sheet(self, name, columns, notes):
        return DataSheet(self.book, self.book.add_worksheet(name), columns, notes, self.formats)

    def _source_note(self, roles):
        names = {"leader": "조작기", "follower": "추종 로봇", **self.arm_labels}
        names.update(follower_left="왼쪽 팔", follower_right="오른쪽 팔")
        return "출처는 " + ", ".join(f"{role} = {names.get(role, role)}" for role in sorted(roles)) + "입니다."

    def _state_sheet(self):
        fields = tuple(field for field in STATE_FIELDS if field[0] in self.state_fields)
        status = (("status", "기록 상태", 32),) if self.state_exceptions else ()
        notes = [f"{ELAPSED_NOTE} 위치(rad)는 관절 각도, 속도(rad/s)는 각속도입니다.",
                 f"{ROS_NOTE} 수신 UTC(ns)는 정밀도를 유지하도록 텍스트로 저장합니다."]
        if self.roles:
            notes.insert(1, self._source_note(self.roles))
        if "effort" in self.state_fields:
            notes.append("Effort(N·m)는 수신 메시지의 관절 토크 항목입니다.")
        missing = [FIELD_NAMES[key] for key, *_ in STATE_FIELDS if key not in self.state_fields]
        if self.roles and missing:
            notes.append(f"값이 기록되지 않은 항목은 표에서 생략했습니다 · {', '.join(missing)}")
        if status:
            notes.append("기록 상태는 missing(누락), nonfinite(유한하지 않은 값), invalid_length(배열 길이 불일치)로 표시합니다.")
        return self._sheet("관절 상태", (ELAPSED, SOURCE, JOINT, *fields, *status, *ROS_TIME,
                                        ("received", "수신 UTC (ns)", 27)), notes)

    def _command_sheet(self):
        optional = (("point", "점 번호", 14), ("point_time", "점 시간 (s)", 17, "seconds"),
                    *COMMAND_FIELDS, ("frame", "프레임", 23))
        fields = tuple(field for field in optional if field[0] in self.command_fields)
        ros = ROS_TIME if "stamp_sec" in self.command_fields else ()
        source = source_column(self.command_sources)
        notes = [ELAPSED_NOTE, "목표 위치는 해당 관절에 전달된 각도 명령(rad)입니다."]
        if self.command_fields.intersection({"point", "point_time"}):
            notes.append("점 번호는 명령 안에서의 순서이며, 점 시간은 명령 시작 기준 초입니다.")
        if self.command_fields.intersection({"velocities", "accelerations", "effort"}):
            notes.append("기록된 경우 속도(rad/s), 가속도(rad/s²), Effort(N·m) 명령도 표시합니다.")
        if source:
            notes.append(self._source_note(self.command_sources))
        if ros:
            notes.append(ROS_NOTE)
        return self._sheet("조작 명령", (ELAPSED, *source, JOINT, *fields, *ros), notes)

    def _load_sheet(self):
        source = source_column(self.load_sources)
        notes = [f"{ELAPSED_NOTE} joint1~3은 XL430 모터의 부호 있는 부하(%)입니다.",
                 "부하는 모터가 보고한 값입니다. 부하의 크기는 부호를 뺀 절댓값으로 읽습니다.", ROS_NOTE]
        if source:
            notes.append(self._source_note(self.load_sources))
        readings = tuple((joint, f"{joint} 부하 (%)", 21, "percent_points") for joint in self.joints)
        return self._sheet("부하 데이터", (ELAPSED, *source, *readings, *ROS_TIME), notes)

    def _motor_sheet(self):
        observed = [item for item in self.motor_coverage.values() if item.observed]
        raw = (("raw_value", "원본", 18),) if any(item.raw_differs for item in observed) else ()
        status = (("validity", "기록 상태", 21),) if any(item.invalid for item in observed) else ()
        source = source_column(self.motor_sources)
        notes = [f"{ELAPSED_NOTE} Load = 부하(%), Current = 전류(mA), Position = 각도(rad), Velocity = 각속도(rad/s).",
                 "Input Voltage = 전압(V), Temperature = 온도(°C). 값은 각 단위로 변환된 측정값입니다.", ROS_NOTE]
        if raw:
            notes.append("원본은 모터 인터페이스가 제공한 변환 전 값입니다.")
        if len(observed) < len(self.motor_coverage):
            notes.append("한 번도 수신되지 않은 모터·측정 항목 조합은 표에서 생략했습니다.")
        if status:
            notes.append("빈 상태는 정상입니다. missing = 누락, nonfinite = 비유한 값, duplicate = 중복 항목, invalid_* = 형식·범위 오류.")
        if source:
            notes.append(self._source_note(self.motor_sources))
        return self._sheet("모터 원본", (ELAPSED, *source, ("motor_id", "ID", 10), JOINT,
                                        ("model", "모델", 19), ("source_interface", "인터페이스", 27),
                                        *raw, ("value", "값", 18), ("unit", "단위", 11),
                                        *status, *ROS_TIME), notes)

    def _current_sheet(self):
        source = source_column(self.current_sources)
        notes = [ELAPSED_NOTE, "joint4·joint5·그리퍼의 부호 있는 모터 전류(mA)입니다. 크기는 절댓값입니다.",
                 "빈칸은 수신값이 없는 관절입니다. 0은 실제로 기록된 0 mA입니다."]
        if source:
            notes.append(self._source_note(self.current_sources))
        readings = tuple((joint, f"{joint} (mA)", 23 if joint != "gripper_joint_1" else 29)
                         for joint in self.current_joints)
        return self._sheet("전류 데이터", (ELAPSED, *source, *readings), notes)

    def write(self, event, seconds):
        kind, role = event["kind"], event.get("source", "follower")
        if kind == "joint_state":
            for sample in event["samples"]:
                row = {**sample, "elapsed": seconds, "received": str(sample["received_utc_ns"])}
                if self.state_exceptions:
                    exceptions = []
                    for key, *_ in STATE_FIELDS:
                        status = sample.get(f"{key}_validity", "missing")
                        if status != "valid" and (key in self.state_fields or status not in {"missing", "nonfinite"}):
                            exceptions.append(f"{FIELD_NAMES[key]} {status}")
                    row["status"] = ", ".join(exceptions) or None
                self.states.write(row)
        elif kind == "command":
            for number, point in enumerate(event["points"], 1):
                sec, nanosec = point["time_from_start"]
                for index, joint in enumerate(event["joint_names"]):
                    row = {"elapsed": seconds, "source": role, "joint": joint, "point": number,
                           "point_time": sec + nanosec / 1e9, "frame": event["frame_id"] or None}
                    row.update((key, point[key][index]) for key, *_ in COMMAND_FIELDS if index < len(point[key]))
                    set_stamp(row, event["ros_stamp"])
                    self.commands.write(row)
        elif kind == "load" and role in self.load_sources:
            row = {"elapsed": seconds, "source": role, **event["signed_percent"]}
            set_stamp(row, event["ros_stamp"])
            self.loads.write(row)
        elif kind == "motor_telemetry":
            current = {"elapsed": seconds, "source": role}
            for sample in event["samples"]:
                if not self.motor_coverage[motor_key(role, sample)].observed:
                    continue
                row = {**sample, "elapsed": seconds, "source": role}
                set_stamp(row, event["ros_stamp"])
                if sample["validity"] == "valid":
                    row["validity"] = None
                    if sample["source_interface"] == "Present Current":
                        current[sample["joint"]] = sample["value"]
                else:
                    row["value"] = None
                self.motors.write(row)
            if role in self.current_sources:
                self.currents.write(current)

    def write_motor_summary(self, rows, dual):
        columns = (
            ((SOURCE,) if dual else ()) + (("motor_id", "ID", 10), JOINT, ("model", "모델", 19),
                                ("interface", "측정항목", 23), ("unit", "단위", 11),
                                ("max_abs", "최대 절댓값", 20), ELAPSED,
                                ("signed", "부호 포함 값", 19),
                                ("count", "정상 건수", 17), ("missing", "누락·무효 건수", 19))
        )
        values = [dict(zip((item[0] for item in columns), row)) for row in rows]
        issues = any(row["missing"] for row in values)
        counts = {row["count"] for row in values}
        hidden = set() if issues else {"missing"}
        if not issues and len(counts) <= 1:
            hidden.add("count")
        visible = tuple(item for item in columns if item[0] not in hidden)
        notes = ["XL430은 부하(%), XL330은 전류(mA)를 표시합니다. 단위가 다른 수치는 직접 비교할 수 없습니다.",
                 "최대 절댓값은 전체 기록에서 가장 큰 크기입니다. 부호 포함 값과 경과(s)는 그 순간의 기록입니다."]
        if dual:
            notes.append("출처에서 Left는 왼쪽 팔, Right는 오른쪽 팔을 뜻합니다.")
        if issues:
            notes.append("누락·무효 건수는 수신한 모터 샘플 중 정상 측정값이 없었던 횟수입니다.")
        elif len(counts) == 1 and None not in counts:
            notes.append(f"모든 모터의 측정값이 {next(iter(counts)):,}건씩 기록됐습니다.")
        summary = DataSheet(self.book, self.summary_sheet, visible, notes, self.formats)
        for row in values:
            summary.write(row)
        for sheet in (self.states, self.commands, self.loads, summary, self.motors, self.currents):
            sheet.finish()
