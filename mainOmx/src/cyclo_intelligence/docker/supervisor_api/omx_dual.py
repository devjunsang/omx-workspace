"""OMX Dual process control for the Cyclo Home tab.

Every action runs the same host CLI (tools/omx_dual_teleop/omx.py) that the
README documents, so the web path keeps its safety checks: --armed for any
hardware start, serial PING role/health, and one owner per arm side. This
module never talks to motors itself and never adds --armed on its own; the
request must say the operator confirmed physical safety preparation.

Starting or stopping these units is not an emergency stop.
"""
from __future__ import annotations

import base64
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import threading
from typing import Literal

from fastapi import APIRouter, HTTPException, Response
from pydantic import BaseModel

router = APIRouter(prefix="/omx-dual", tags=["omx-dual"])

TOOL = Path(os.environ.get(
    "CYCLO_OMX_DUAL_TOOL",
    "/root/ros2_ws/src/cyclo_intelligence/tools/omx_dual_teleop/omx.py",
))
CONTAINER = "open_manipulator"
SESSION = "/tmp/omx_dual_teleop/session.py"
TELEOP_UNITS = ("left", "right")
FOLLOWER_UNITS = ("left-follower", "right-follower")
ARM_UNITS = TELEOP_UNITS + FOLLOWER_UNITS
UNITS = ARM_UNITS + ("cameras",)
TOOL_TIMEOUT_S = 120
CAMERA_NAMES = ("camera1", "camera2", "camera3", "camera4")
CAMERA_PATH = re.compile(r"/dev/v4l/by-path/pci-[0-9a-f:.]+-usb-\d+:[0-9.]+:[0-9.]+-video-index0")

_operation = threading.Lock()
_snapshot = threading.Lock()


class StartRequest(BaseModel):
    # Operator confirmed: arms supported, workspace clear, stop means ready.
    armed: bool = False


class CameraAssignmentRequest(BaseModel):
    # camera1..camera4 -> /dev/v4l/by-path/...-video-index0
    cameras: dict[str, str]


class SequenceRequest(BaseModel):
    armed: bool = False
    # Inference only: operator supported the arms so teleop may be stopped.
    stop_teleop: bool = False


def _router_ready() -> bool:
    try:
        with socket.create_connection(("127.0.0.1", 7447), timeout=0.5):
            return True
    except OSError:
        return False


def _unit_alive(unit: str) -> bool:
    try:
        result = subprocess.run(
            ["docker", "exec", CONTAINER, "python3", SESSION, "status", unit],
            capture_output=True, text=True, timeout=10,
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    for line in result.stdout.splitlines():
        if line.startswith("{"):
            try:
                return bool(json.loads(line).get("alive"))
            except ValueError:
                return False
    return False


def _status() -> dict:
    with ThreadPoolExecutor(max_workers=len(UNITS)) as pool:
        alive = dict(zip(UNITS, pool.map(_unit_alive, UNITS)))
    teleop = [u for u in TELEOP_UNITS if alive[u]]
    followers = [u for u in FOLLOWER_UNITS if alive[u]]
    if teleop and followers:
        mode = "mixed"
    elif teleop:
        mode = "teleop"
    elif followers:
        mode = "inference"
    else:
        mode = "off"
    return {"units": alive, "router": _router_ready(), "mode": mode,
            "busy": _operation.locked()}


def _run_tool(args: list, label: str) -> str:
    try:
        result = subprocess.run(["python3", "-B", str(TOOL), *args], capture_output=True,
                                text=True, timeout=TOOL_TIMEOUT_S)
    except subprocess.TimeoutExpired as exc:
        raise HTTPException(504, f"{label} timed out") from exc
    except OSError as exc:
        raise HTTPException(503, f"OMX Dual tool unavailable: {exc}") from exc
    if result.returncode:
        output = (result.stdout + result.stderr).strip()
        lines = [line for line in output.splitlines() if line.strip()]
        raise HTTPException(400, f"{label} failed: {lines[-1] if lines else 'no output'}")
    return result.stdout


def _tool(action: str, unit: str, armed: bool = False) -> dict:
    args = [action, unit] + (["--armed"] if armed else [])
    output = _run_tool(args, f"{action} {unit}").strip()
    return {"step": f"{action} {unit}", "output": output[-2000:]}


def _require_armed(armed: bool) -> None:
    if not armed:
        raise HTTPException(
            400,
            "Hardware start requires confirming physical safety preparation (armed)",
        )


def _exclusive(work):
    """Run one operation at a time; on failure report the steps already done."""
    if not _operation.acquire(blocking=False):
        raise HTTPException(409, "Another OMX Dual operation is running")
    steps: list = []
    try:
        work(steps)
    except HTTPException as exc:
        failure = exc
    else:
        failure = None
    finally:
        _operation.release()
    status = _status()
    if failure is not None:
        raise HTTPException(failure.status_code, {
            "message": failure.detail, "steps": steps, "status": status,
        })
    return {"steps": steps, "status": status}


@router.get("/status")
def get_status():
    return _status()


@router.post("/units/{unit}/start")
def start_unit(unit: str, request: StartRequest):
    if unit not in UNITS:
        raise HTTPException(404, "Unknown OMX Dual unit")
    if unit in ARM_UNITS:
        _require_armed(request.armed)
    return _exclusive(lambda steps: steps.append(_tool("start", unit, armed=unit in ARM_UNITS)))


@router.post("/units/{unit}/stop")
def stop_unit(unit: str):
    if unit not in UNITS:
        raise HTTPException(404, "Unknown OMX Dual unit")
    return _exclusive(lambda steps: steps.append(_tool("stop", unit)))


def _run_sequence(name: str, request: SequenceRequest, steps: list) -> None:
    alive = _status()["units"]
    if name == "stop-all":
        # Robots before cameras; the shared Zenoh router is left running.
        for unit in ARM_UNITS + ("cameras",):
            if alive[unit]:
                steps.append(_tool("stop", unit))
        return

    _require_armed(request.armed)
    if name == "teleop":
        running = [u for u in FOLLOWER_UNITS if alive[u]]
        if running:
            raise HTTPException(409, "Inference followers are running; stop them first: " + ", ".join(running))
        wanted = TELEOP_UNITS
    else:
        running = [u for u in TELEOP_UNITS if alive[u]]
        if running and not request.stop_teleop:
            raise HTTPException(409, "Teleop is running; confirm the arms are supported to stop it: " + ", ".join(running))
        for unit in running:
            steps.append(_tool("stop", unit))
        wanted = FOLLOWER_UNITS
    if not alive["cameras"]:
        steps.append(_tool("start", "cameras"))
    for unit in wanted:
        if not alive[unit]:
            steps.append(_tool("start", unit, armed=True))


@router.post("/sequences/{name}")
def run_sequence(name: Literal["teleop", "inference", "stop-all"], request: SequenceRequest):
    return _exclusive(lambda steps: _run_sequence(name, request, steps))


# -- Camera assignment ---------------------------------------------------------
# camera1..camera4 must mean the same view when recording and at inference.
# The cameras have no unique serial, so each PC maps numbers to USB ports in
# devices.local.json (git-ignored); omx.py validates and stages it.

def _require_cameras_off(action: str) -> None:
    if _unit_alive("cameras"):
        raise HTTPException(409, f"Turn cameras off before {action}")


@router.get("/cameras")
def get_cameras():
    report = json.loads(_run_tool(["cameras"], "camera detection"))
    report["cameras_running"] = _unit_alive("cameras")
    return report


@router.get("/cameras/snapshot")
def camera_snapshot(path: str):
    if not CAMERA_PATH.fullmatch(path):
        raise HTTPException(400, "Not a camera USB port path")
    _require_cameras_off("previewing")
    # One camera at a time: opening several USB cameras at once can exceed bandwidth.
    with _snapshot:
        encoded = _run_tool(["camera-snapshot", "--path", path], "camera preview")
    try:
        image = base64.b64decode(encoded, validate=True)
    except ValueError as exc:
        raise HTTPException(502, "Camera preview was not an image") from exc
    return Response(content=image, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@router.post("/cameras/assignment")
def save_camera_assignment(request: CameraAssignmentRequest):
    if sorted(request.cameras) != list(CAMERA_NAMES):
        raise HTTPException(400, "Assign exactly camera1, camera2, camera3 and camera4")
    if any(not CAMERA_PATH.fullmatch(p) for p in request.cameras.values()):
        raise HTTPException(400, "Not a camera USB port path")

    def work(steps):
        _require_cameras_off("changing the camera assignment")
        _run_tool(["assign-cameras", "--mapping", json.dumps(request.cameras)], "camera assignment")
        steps.append({"step": "save camera assignment", "output": ""})

    return _exclusive(work)
