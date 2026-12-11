"""Independently retire approved training Pods once all backups verify."""
import argparse
from datetime import datetime, timedelta, timezone
from decimal import Decimal
import json
import os
from pathlib import Path
import re
import subprocess
import time
import tomllib

import cloud

COMPLETE = 60000
PERIOD = 5000
SHA = re.compile(r"[0-9a-f]{40}")
REMOTE_PROOF = """
import json, sys
from pathlib import Path

p = Path(sys.argv[1])
def read(file):
    return json.loads(file.read_text()) if file.exists() else None
exit_file = p / 'exit-status'
if exit_file.exists():
    final = p / 'model/checkpoints/060000/training_state/training_step.json'
    print(json.dumps({
        'exit': exit_file.read_text().strip(), 'final': read(p / 'verified.json'),
        'step': (read(final) or {}).get('step'),
        'receipts': [read(f) for f in sorted((p / 'checkpoint-backups').glob('*.verified.json'))],
    }))
"""


def validated_proof(value, run, repository):
    final = value.get("final") or {}
    receipts = value.get("receipts", [])
    expected = {f"checkpoints/{step:06d}" for step in range(PERIOD, COMPLETE + 1, PERIOD)}
    return (
        value.get("exit") == "0" and value.get("step") == COMPLETE
        and final.get("run") == run and final.get("repo") == repository
        and bool(SHA.fullmatch(final.get("revision", "")))
        and len(receipts) == len(expected)
        and {item.get("prefix") for item in receipts} == expected
        and all(item.get("repo") == repository and SHA.fullmatch(item.get("revision", "")) for item in receipts)
    )


def write_state(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, indent=2) + "\n")
    temp.replace(path)


def billing_totals(pod_id):
    return cloud.api("/billing/pods", query={"podId": pod_id, "bucketSize": "day", "lastN": 2})[
        "metadata"]["totals"]


def observe(pod_id, run, repository, state_file, dry_run):
    state = json.loads(state_file.read_text()) if state_file.exists() and not dry_run else {}
    if state.get("proof") and not validated_proof(state["proof"], run, repository):
        raise RuntimeError("Saved backup report does not match")
    try:
        pod, record = cloud.owned(pod_id)
    except cloud.RunPodHTTPError as error:
        if error.status != 404 or not state.get("proof"):
            raise
        pod = {"id": pod_id, "status": "TERMINATED"}
    else:
        expected_run = record.get("training_reservation", {}).get("run", record["name"])
        if expected_run != run or (pod["status"] == "RUNNING" and pod.get("stopAt") != record["stop_at"]):
            raise RuntimeError("Pod training identity or stopAt does not match")
    now = datetime.now(timezone.utc)
    balance = cloud.account_balance()
    phase = pod["status"]
    if not state.get("proof") and phase == "RUNNING" and pod.get("ssh", {}).get("direct"):
        output = cloud.ssh(pod, [
            f"{cloud.REMOTE}/venv/bin/python", "-c", REMOTE_PROOF, f"{cloud.REMOTE}/runs/{run}",
        ], capture_output=True, text=True, timeout=25).stdout
        if output.strip():
            result = json.loads(output)
            if validated_proof(result, run, repository):
                state["proof"] = result
                state["storage_before"] = pod.get("mounts", {})
                state["billing_before"] = billing_totals(pod_id)
                if not dry_run:
                    write_state(state_file, state)
            else:
                state["state"] = "unverified_backup_preserve_pod"
                if not dry_run:
                    write_state(state_file, state)
                print(pod_id, state["state"], flush=True)
                return True

    if dry_run:
        print(json.dumps({"pod": pod_id, "run": run, "status": phase, "balance_usd": str(balance),
                          "ready_to_finalize": bool(state.get("proof"))}), flush=True)
        return True

    if phase in {"EXITED", "ERROR", "TERMINATED"} and not state.get("proof"):
        state["state"] = "not_running_without_proof_preserve_pod"
        write_state(state_file, state)
        print(pod_id, state["state"], flush=True)
        return True

    if phase == "RUNNING" and state.get("proof"):
        cloud.stop(pod)
        print(pod_id, "stop_requested_with_verified_backup", flush=True)
    elif phase == "RUNNING" and balance <= cloud.FLOOR + Decimal("0.15"):
        cloud.stop(pod)
        state["state"] = "reserve_stop_preserve_pod"
        write_state(state_file, state)
        print(pod_id, state["state"], flush=True)
        return True
    elif phase == "EXITED" and state.get("proof"):
        receipt = state_file.with_suffix(".verified.json")
        write_state(receipt, state["proof"]["final"])
        cloud.cleanup(pod, {"name": run}, receipt)
        print(pod_id, "delete_requested_with_verified_backup", flush=True)
    elif phase == "TERMINATED" and state.get("proof"):
        state.setdefault("first_confirmed_terminated", now.isoformat())
        state["storage_remaining_on_pod"] = pod.get("mounts", {})
        state["separate_network_mounts_before"] = state.get("storage_before", {}).get("network", [])
        state["billing_after"] = billing_totals(pod_id)
        elapsed = now - datetime.fromisoformat(state["first_confirmed_terminated"])
        state["state"] = "terminated_billing_checked" if elapsed >= timedelta(minutes=10) else "terminated_billing_recheck_pending"
        write_state(state_file, state)
        if state["state"] == "terminated_billing_checked":
            print(pod_id, state["state"], json.dumps(state["billing_after"]), flush=True)
            return True
    return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--target", nargs=3, metavar=("POD", "RUN", "REPO"), action="append", required=True)
    args = parser.parse_args()
    os.umask(0o077)
    config = Path.home() / ".runpod/config.toml"
    if config.stat().st_mode & 0o077:
        parser.error("Expected a private RunPod CLI configuration")
    os.environ["RUNPOD_API_KEY"] = tomllib.loads(config.read_text())["apikey"]
    folder = cloud.STATE / "finalization"
    if not args.dry_run:
        folder.mkdir(parents=True, exist_ok=True, mode=0o700)
    remaining = list(args.target)
    while remaining:
        for target in remaining[:]:
            pod_id, run, repo = target
            try:
                if observe(pod_id, run, repo, folder / (pod_id + ".json"), args.dry_run):
                    remaining.remove(target)
            except (RuntimeError, OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
                print(pod_id, "monitor_error", type(error).__name__, flush=True)
                if args.dry_run:
                    raise
        if remaining:
            time.sleep(60)


if __name__ == "__main__":
    main()
