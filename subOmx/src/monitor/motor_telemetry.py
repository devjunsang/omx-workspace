"""Decode DYNAMIXEL GPIO feedback using the installed driver’s published units."""
import math

MOTORS = {
    f"dxl{motor_id}": (motor_id, joint, "XL430-W250" if motor_id <= 13 else "XL330-M288")
    for motor_id, joint in enumerate(
        ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"), 11
    )
}


def primary_interface(motor_id):
    return "Present Load" if motor_id <= 13 else "Present Current"


def decode(msg):
    aligned = len(msg.joint_names) == len(msg.interface_values)
    for name, (motor_id, joint, model) in MOTORS.items():
        primary = primary_interface(motor_id)
        fields = {
            primary: (16, "%" if motor_id <= 13 else "mA", 0.1 if motor_id <= 13 else 1),
            "Present Position": (None, "rad", 1),
            "Present Velocity": (None, "rad/s", 1),
            "Present Input Voltage": (None, "V", 1),
            "Present Temperature": (0, "°C", 1),
        }
        for interface, (bits, unit, scale) in fields.items():
            raw = None
            value = None
            state = "missing"
            if not aligned:
                state = "invalid_length"
            elif msg.joint_names.count(name) > 1:
                state = "duplicate"
            elif name in msg.joint_names:
                entry = msg.interface_values[msg.joint_names.index(name)]
                if len(entry.interface_names) != len(entry.values):
                    state = "invalid_length"
                elif entry.interface_names.count(interface) > 1:
                    state = "duplicate"
                elif interface in entry.interface_names:
                    observed = entry.values[entry.interface_names.index(interface)]
                    if not math.isfinite(observed):
                        state = "nonfinite"
                    else:
                        raw = observed
                        if bits is None:
                            value = observed if unit != "V" or observed >= 0 else None
                            state = "valid" if value is not None else "invalid_value"
                        else:
                            value = register_value(raw, bits, unit, scale)
                            state = "valid" if value is not None else "invalid_value"
            yield {
                "motor_id": motor_id, "model": model, "joint": joint,
                "source_interface": interface, "raw_value": raw,
                "value": value, "unit": unit, "validity": state,
            }


def register_value(raw, bits, unit, scale):
    lower, upper = (-(1 << (bits - 1)), (1 << bits) - 1) if bits else (0, 255)
    if not lower <= raw <= upper or int(raw) != raw:
        return None
    signed = raw - (1 << bits) if bits and raw >= (1 << (bits - 1)) else raw
    if unit == "%" and abs(signed) > 1000:
        return None
    return signed / 10 if unit == "%" else signed * scale


def load_percent(rows):
    return {
        row["joint"]: row["value"] for row in rows
        if row["source_interface"] == "Present Load" and row["validity"] == "valid"
    }
