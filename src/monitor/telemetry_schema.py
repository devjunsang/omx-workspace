"""Field names for the approved local telemetry CSV v1."""
FIELDS = ("position", "velocity", "effort")
CSV_FIELDS = (
    "schema_version", "source", "joint", "stamp_sec", "stamp_nanosec",
    "received_utc_ns", "clock_type", "position", "velocity", "effort",
    "position_validity", "velocity_validity", "effort_validity",
)
