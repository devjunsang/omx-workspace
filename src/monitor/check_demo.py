"""Check a running local OMX demo over its public read-only routes."""
import argparse
import json
import time
from urllib.error import HTTPError
from urllib.request import urlopen

from websockets.sync.client import connect


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    origin = f"http://127.0.0.1:{args.port}"
    with urlopen(origin, timeout=3) as response:
        page = response.read().decode()
        assert 'data-view="front"' in page and 'data-view="top"' in page
    with connect(f"ws://127.0.0.1:{args.port}/ws/telemetry", origin=origin, open_timeout=3) as socket:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            payload = json.loads(socket.recv(timeout=3))
            assert payload["mode"] == "mock", "Expected the isolated Mock launcher"
            if payload["moveit"]["state"] == "ready" and payload["sources"]["follower"]["state"] == "receiving":
                break
        else:
            raise AssertionError("MoveIt or Mock joint states did not become ready")
        samples = {entry["joint"]: entry for entry in payload["sources"]["follower"]["samples"]}
        for name in ("joint1", "joint2", "joint3", "joint4", "joint5"):
            assert samples[name]["position_validity"] == "valid", samples
    images = []
    for view in ("front", "top"):
        with urlopen(f"{origin}/api/cameras/{view}", timeout=3) as response:
            assert response.headers.get_content_type() == "image/jpeg"
            image = response.read()
            assert image.startswith(bytes.fromhex("ffd8")) and image.endswith(bytes.fromhex("ffd9"))
            images.append(image)
    assert images[0] != images[1], "Both views returned the same frame"
    try:
        with urlopen(f"{origin}/api/cameras/unknown", timeout=3):
            raise AssertionError("Unknown camera route succeeded")
    except HTTPError as error:
        assert error.code == 404
    print("PASS HTML, MoveIt service reply, five live Mock joint positions, and two distinct JPEG views")


if __name__ == "__main__":
    main()
