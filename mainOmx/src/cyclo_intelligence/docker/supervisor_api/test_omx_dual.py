"""OMX Dual web control: no hardware, Docker or tool process is touched."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

from fastapi import HTTPException
import pytest

_PATH = Path(__file__).resolve().with_name("omx_dual.py")
_spec = importlib.util.spec_from_file_location("omx_dual_under_test", _PATH)
omx_dual = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(omx_dual)


@pytest.fixture
def rig(monkeypatch):
    """Fake unit liveness and record every tool call."""
    state = SimpleNamespace(alive={u: False for u in omx_dual.UNITS}, calls=[], fail=None)

    def tool(action, unit, armed=False):
        state.calls.append((action, unit, armed))
        if state.fail == (action, unit):
            raise HTTPException(400, f"{action} {unit} failed: boom")
        state.alive[unit] = action == "start"
        return {"step": f"{action} {unit}", "output": ""}

    monkeypatch.setattr(omx_dual, "_tool", tool)
    monkeypatch.setattr(omx_dual, "_unit_alive", lambda unit: state.alive[unit])
    monkeypatch.setattr(omx_dual, "_router_ready", lambda: True)
    return state


def test_hardware_start_without_armed_never_runs_tool(rig):
    with pytest.raises(HTTPException) as err:
        omx_dual.start_unit("left", omx_dual.StartRequest())
    assert err.value.status_code == 400
    with pytest.raises(HTTPException):
        omx_dual.run_sequence("inference", omx_dual.SequenceRequest())
    assert rig.calls == []


def test_unknown_or_mock_unit_rejected(rig):
    for unit in ("router", "mock-left", "both"):
        with pytest.raises(HTTPException) as err:
            omx_dual.start_unit(unit, omx_dual.StartRequest(armed=True))
        assert err.value.status_code == 404
    assert rig.calls == []


def test_cameras_start_needs_no_armed(rig):
    omx_dual.start_unit("cameras", omx_dual.StartRequest())
    assert rig.calls == [("start", "cameras", False)]


def test_inference_refuses_to_stop_teleop_without_confirmation(rig):
    rig.alive["left"] = True
    with pytest.raises(HTTPException) as err:
        omx_dual.run_sequence("inference", omx_dual.SequenceRequest(armed=True))
    assert err.value.status_code == 409
    assert rig.calls == []
    assert rig.alive["left"]


def test_inference_stops_teleop_then_starts_followers(rig):
    rig.alive.update(left=True, right=True, cameras=True)
    result = omx_dual.run_sequence(
        "inference", omx_dual.SequenceRequest(armed=True, stop_teleop=True))
    assert rig.calls == [
        ("stop", "left", False), ("stop", "right", False),
        ("start", "left-follower", True), ("start", "right-follower", True),
    ]
    assert result["status"]["mode"] == "inference"


def test_teleop_sequence_refuses_while_followers_run(rig):
    rig.alive["right-follower"] = True
    with pytest.raises(HTTPException) as err:
        omx_dual.run_sequence("teleop", omx_dual.SequenceRequest(armed=True, stop_teleop=True))
    assert err.value.status_code == 409
    assert rig.calls == []


def test_teleop_sequence_starts_cameras_and_both_sets(rig):
    result = omx_dual.run_sequence("teleop", omx_dual.SequenceRequest(armed=True))
    assert rig.calls == [("start", "cameras", False), ("start", "left", True), ("start", "right", True)]
    assert result["status"]["mode"] == "teleop"


def test_stop_all_stops_running_arms_before_cameras_and_keeps_router(rig):
    rig.alive.update({"left-follower": True, "right": True, "cameras": True})
    omx_dual.run_sequence("stop-all", omx_dual.SequenceRequest())
    assert rig.calls == [("stop", "right", False), ("stop", "left-follower", False),
                         ("stop", "cameras", False)]


def test_failure_mid_sequence_reports_completed_steps(rig):
    rig.alive.update(left=True, cameras=True)
    rig.fail = ("start", "right-follower")
    with pytest.raises(HTTPException) as err:
        omx_dual.run_sequence("inference", omx_dual.SequenceRequest(armed=True, stop_teleop=True))
    detail = err.value.detail
    assert err.value.status_code == 400
    assert [s["step"] for s in detail["steps"]] == ["stop left", "start left-follower"]
    assert "right-follower" in detail["message"]
    assert detail["status"]["units"]["left-follower"]


def test_concurrent_operation_rejected(rig):
    assert omx_dual._operation.acquire(blocking=False)
    try:
        with pytest.raises(HTTPException) as err:
            omx_dual.stop_unit("left")
        assert err.value.status_code == 409
    finally:
        omx_dual._operation.release()
    assert rig.calls == []


def test_tool_passes_armed_only_when_asked(monkeypatch):
    seen = []

    def run(command, **_kwargs):
        seen.append(command)
        return SimpleNamespace(returncode=0, stdout="ok", stderr="")

    monkeypatch.setattr(omx_dual.subprocess, "run", run)
    omx_dual._tool("stop", "left")
    omx_dual._tool("start", "left", armed=True)
    assert "--armed" not in seen[0]
    assert seen[1][-3:] == ["start", "left", "--armed"]


def test_tool_failure_surfaces_last_line(monkeypatch):
    monkeypatch.setattr(omx_dual.subprocess, "run", lambda *a, **k: SimpleNamespace(
        returncode=1, stdout="", stderr="Traceback\nSystemExit: Serial ports busy: 123"))
    with pytest.raises(HTTPException) as err:
        omx_dual._tool("start", "left", armed=True)
    assert "Serial ports busy" in err.value.detail
