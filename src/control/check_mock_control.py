"""Regression against the running, dedicated OMX Mock control WebSocket."""
import json
import math
import time

from websockets.sync.client import connect

URL = "ws://127.0.0.1:8767/ws/mock-control"
ORIGIN = "http://127.0.0.1:8767"


def send(socket, action, **fields):
    socket.send(json.dumps({"action": action, **fields}))


def wait_for(socket, predicate, *, renew=False, timeout=12):
    ends = time.monotonic() + timeout
    renewed = 0
    seen = None
    while time.monotonic() < ends:
        seen = json.loads(socket.recv(timeout=2))
        if predicate(seen):
            return seen
        now = time.monotonic()
        if renew and now - renewed >= 0.45:
            send(socket, "heartbeat")
            renewed = now
    raise AssertionError(f"Expected control state not observed: {seen}")


def main():
    with connect(URL, origin=ORIGIN) as owner, connect(URL, origin=ORIGIN) as peer:
        wait_for(owner, lambda s: s["stationary"])
        send(owner, "acquire")
        before = wait_for(owner, lambda s: s["owns_control"])
        positions = before["positions_rad"]
        send(peer, "acquire")
        wait_for(peer, lambda s: s["error"] is not None and not s["owns_control"])
        print("PASS competing client cannot acquire control", flush=True)

        send(owner, "plan", positions_rad=[positions[0] + 0.5, *positions[1:]])
        wait_for(owner, lambda s: "exceeds" in s["notice"], renew=True)
        print("PASS out-of-range Mock target rejected", flush=True)

        target = positions[0] + 0.16
        send(owner, "plan", positions_rad=[target, *positions[1:]])
        planned = wait_for(owner, lambda s: s["state"] == "planned", renew=True)
        assert math.isclose(planned["positions_rad"][0], positions[0], abs_tol=0.005)
        send(owner, "execute")
        wait_for(owner, lambda s: s["state"] == "executing" and
                 abs(s["positions_rad"][0] - positions[0]) > 0.008, renew=True)
        owner.close()

        stopped = wait_for(peer, lambda s: s["state"] == "stopped" and s["stationary"])
        angle = stopped["positions_rad"][0]
        assert abs(angle - target) > 0.025, (angle, target)
        send(peer, "acquire")
        refused = wait_for(peer, lambda s: s["error"] is not None)
        assert refused["state"] == "stopped" and not refused["owns_control"]
        print("PASS disconnect cancels moving Mock goal and reconnection cannot restart it", flush=True)

        send(peer, "reset")
        wait_for(peer, lambda s: s["state"] == "idle" and not s["owner_present"])
        send(peer, "acquire")
        wait_for(peer, lambda s: s["owns_control"])
        endpoint = angle + 0.07
        send(peer, "plan", positions_rad=[endpoint, *positions[1:]])
        wait_for(peer, lambda s: s["state"] == "planned", renew=True)
        send(peer, "execute")
        completed = wait_for(peer, lambda s: s["notice"] == "Execution completed", renew=True)
        assert math.isclose(completed["positions_rad"][0], endpoint, abs_tol=0.015)
        print("PASS explicit reset permits a new plan and separate execution", flush=True)

        expired = wait_for(peer, lambda s: s["state"] == "stopped", timeout=6)
        assert not expired["owner_present"] and "expired" in expired["notice"]
        print("PASS missed heartbeat revokes control and latches a stop", flush=True)
        send(peer, "reset")
        wait_for(peer, lambda s: s["state"] == "idle")
        send(peer, "acquire")
        initial = wait_for(peer, lambda s: s["owns_control"])
        positions = initial["positions_rad"]
        target = positions[0] - 0.16
        send(peer, "plan", positions_rad=[target, *positions[1:]])
        wait_for(peer, lambda s: s["state"] == "planned", renew=True)
        send(peer, "execute")
        wait_for(peer, lambda s: s["state"] == "executing" and
                 abs(s["positions_rad"][0] - positions[0]) > 0.008, renew=True)
        send(peer, "stop")
        hold = wait_for(peer, lambda s: s["state"] == "stopped" and s["stationary"])
        assert "Software stop" in hold["notice"] and abs(hold["positions_rad"][0] - target) > 0.025
        print("PASS software stop cancels motion before reaching its target", flush=True)
        send(peer, "reset")
        wait_for(peer, lambda s: s["state"] == "idle")


if __name__ == "__main__":
    main()
