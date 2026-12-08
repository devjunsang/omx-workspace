"""Check DYNAMIXEL IDs and read XL330-M288 diagnostics on hardware alerts."""

import argparse
import os

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
from serial import SerialException


HARDWARE_ALERT = 0x80
XL330_M288 = 1200


def print_xl330_diagnostics(packet, port, motor_id):
    # ROBOTIS XL330-M288 control table. An alert alone may accompany valid READ data.
    registers = (
        ("하드웨어 상태", packet.read1ByteTxRx, 70, "#04x"),
        ("현재 전압", packet.read2ByteTxRx, 144, ".1f"),
        ("설정 하한", packet.read2ByteTxRx, 34, ".1f"),
        ("설정 상한", packet.read2ByteTxRx, 32, ".1f"),
    )
    for label, read, address, fmt in registers:
        value, result, error = read(port, motor_id, address)
        if result != COMM_SUCCESS or error & ~HARDWARE_ALERT:
            detail = (
                packet.getTxRxResult(result) if result != COMM_SUCCESS
                else packet.getRxPacketError(error & ~HARDWARE_ALERT)
            )
            print(f"    {label} 읽기 실패 ({detail})")
        elif address == 70:
            description = " (입력 전압 오류)" if value & 0x01 else ""
            print(f"    {label} {value:{fmt}}{description}")
        else:
            print(f"    {label} {value / 10:{fmt}} V")


def check_arm(name, device, motor_ids):
    if not device:
        print(f"{name}: source setup_omx.bash before running this check")
        return False
    if not os.path.exists(device):
        print(f"{name}: device missing: {device}")
        return False
    if not os.access(device, os.R_OK | os.W_OK):
        print(f"{name}: serial port access denied: {device}")
        return False

    port = PortHandler(device)
    packet = PacketHandler(2.0)
    ok = True
    print(f"{name}: {device}")
    try:
        if not port.setBaudRate(1_000_000):
            print("  Could not open the port at 1 Mbps")
            return False
        for motor_id in motor_ids:
            model, result, error = packet.ping(port, motor_id)
            if result != COMM_SUCCESS:
                print(f"  ID {motor_id}: {packet.getTxRxResult(result)}")
                ok = False
            elif error:
                print(f"  ID {motor_id}: {packet.getRxPacketError(error)} (model {model})")
                ok = False
                if model == XL330_M288 and error & HARDWARE_ALERT:
                    print_xl330_diagnostics(packet, port, motor_id)
            else:
                print(f"  ID {motor_id}: OK (model {model})")
    except (OSError, SerialException) as exc:
        print(f"  Serial communication failed: {exc}")
        return False
    finally:
        if port.is_open:
            port.closePort()
    return ok


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--role", choices=("leader", "follower"))
    role = parser.parse_args().role
    leader_ok = role == "follower" or check_arm("OMX-L", os.getenv("OMX_LEADER_PORT"), range(1, 7))
    follower_ok = role == "leader" or check_arm("OMX-F", os.getenv("OMX_FOLLOWER_PORT"), range(11, 17))
    raise SystemExit(0 if leader_ok and follower_ok else 1)
