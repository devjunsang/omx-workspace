#!/usr/bin/env python3
"""Local RunPod control. Credentials stay in the controller environment."""
import argparse
from datetime import datetime, timedelta, timezone
from decimal import Decimal
import fcntl
import getpass
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time
from urllib.error import HTTPError
from urllib.parse import quote, urlencode
from urllib.request import Request, urlopen
import uuid

ROOT = Path(__file__).resolve().parent
STATE = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local/state")) / "omx-cloud-training"
IMAGE = ("runpod/pytorch:1.0.3-cu1281-torch291-ubuntu2404@"
         "sha256:3e874356857adfa3e8faa3fd913b65bd127f77a0fe2e489513e7775e1c1e16b1")
GPU_TYPES = {
    "rtx-4090": "NVIDIA GeForce RTX 4090",
    "rtx-5090": "NVIDIA GeForce RTX 5090",
    "rtx-a6000": "NVIDIA RTX A6000",
    "rtx-6000-ada": "NVIDIA RTX 6000 Ada Generation",
    "l40s": "NVIDIA L40S",
    "a100-sxm-40gb": "NVIDIA A100-SXM4-40GB",
    "a100-pcie-80gb": "NVIDIA A100 80GB PCIe",
    "a100-sxm-80gb": "NVIDIA A100-SXM4-80GB",
}
DEFAULT_GPU = "rtx-4090"
REMOTE = "/workspace/omx-act-cloud"
FLOOR = Decimal("3")
BENCHMARK_MAX_USD = Decimal("5")
BENCHMARK_MAX_MINUTES = 240
PROJECT_MAX_USD = Decimal("30")
DISK_HOURLY = Decimal(8) / (30 * 24)  # 80 GB at USD 0.10/GB/month.
STOPPED_DISK_HOURLY = Decimal(10) / (30 * 24)  # 50 GB at USD 0.20/GB/month.


class RunPodHTTPError(RuntimeError):
    def __init__(self, method, path, status, detail):
        self.status = status
        self.detail = detail
        super().__init__(f"RunPod {method} {path}: HTTP {status}" + (f" ({detail})" if detail else ""))


def api(path, method="GET", body=None, query=None):
    key = os.environ.get("RUNPOD_API_KEY")
    if not key:
        raise RuntimeError("Set RUNPOD_API_KEY securely in the controller environment")
    url = "https://api.runpod.io/v2" + path
    if query:
        url += "?" + urlencode(query)
    req = Request(url, method=method, headers={
        "Authorization": f"Bearer {key}", "Content-Type": "application/json",
    }, data=json.dumps(body).encode() if body is not None else None)
    try:
        with urlopen(req, timeout=12) as response:
            content = response.read()
    except HTTPError as exc:
        detail = ""
        try:
            error = json.loads(exc.read(8192))
            if isinstance(error, dict):
                detail = next(
                    (error[field] for field in ("message", "detail", "error") if isinstance(error.get(field), str)), ""
                )
        except (ValueError, OSError):
            pass
        detail = " ".join(detail.replace(key, "[redacted]").split())[:300]
        raise RunPodHTTPError(method, path, exc.code, detail) from None
    return json.loads(content) if content else None


def account_balance():
    value = api("/billing/balance")
    if value["billingMode"] != "PREPAID":
        raise RuntimeError("Prepaid billing is required")
    return Decimal(str(value["balanceAmount"]))


def gpu_quote(gpu_type, cloud_tier="COMMUNITY"):
    gpu = api("/catalog/gpus/" + quote(gpu_type, safe=""), query={
        "include": "AVAILABILITY", "product": "POD", "cloud": cloud_tier, "minCudaVersion": "12.8",
    })
    raw = gpu["price"][cloud_tier.lower()]
    if not isinstance(raw, (float, int)) or not 0 < raw < 100:
        raise RuntimeError("GPU catalog has no usable price")
    return gpu, Decimal(str(raw)) + DISK_HOURLY


def active_pods():
    cursor = None
    while True:
        query = {"includeClusterPods": "true", "limit": 100}
        if cursor:
            query["cursor"] = cursor
        page = api("/pods", query=query)
        yield from page["pods"]
        cursor = page["pagination"].get("nextCursor")
        if not cursor:
            return


def budget_allocations():
    project = benchmark = Decimal(0)
    for path in STATE.glob("*.json"):
        if path.name.endswith(".verified.json") or path.name.startswith("pending-"):
            continue
        record = json.loads(path.read_text())
        allocation = Decimal(record.get("finalized_cost_reserve_usd", record["approved_usd"]))
        project += allocation
        if record["purpose"] == "bench":
            benchmark += allocation
    return project, benchmark


def check_project_budget(approved, purpose):
    project, benchmark = budget_allocations()
    if project + approved > PROJECT_MAX_USD:
        raise RuntimeError("Allocation would exceed the $30 project ceiling")
    if purpose == "bench" and benchmark + approved > BENCHMARK_MAX_USD:
        raise RuntimeError(f"Allocation would exceed the ${BENCHMARK_MAX_USD} cumulative benchmark ceiling")


def quote_plan(minutes, gpu_choice=DEFAULT_GPU, cloud_tier="COMMUNITY"):
    balance = account_balance()
    gpu, hourly = gpu_quote(GPU_TYPES[gpu_choice], cloud_tier)
    project, benchmark = budget_allocations()
    return {
        "image": IMAGE, "gpu": gpu, "cloud": cloud_tier, "hourly_usd": float(hourly),
        "max_minutes": minutes, "estimated_running_usd": float(hourly * minutes / 60),
        "benchmark_stop_and_cleanup_reserve_usd": float(hourly * 2 / 60 + STOPPED_DISK_HOURLY),
        "prepaid_balance_usd": float(balance), "minimum_reserve_usd": float(FLOOR),
        "project_ceiling_usd": float(PROJECT_MAX_USD), "benchmark_ceiling_usd": float(BENCHMARK_MAX_USD),
        "project_allocated_usd": float(project), "benchmark_allocated_usd": float(benchmark),
        "container_disk_gb": 30, "volume_disk_gb": 50,
    }


def check_budget(plan, approved, purpose, commitments=Decimal(0)):
    amount = Decimal(str(plan["estimated_running_usd"]))
    if purpose == "bench":
        # The provider checks stopAt asynchronously. Allow for two minutes of
        # running charges and one hour of stopped disk while verifying cleanup.
        amount += Decimal(str(plan["hourly_usd"])) * 2 / 60 + STOPPED_DISK_HOURLY
    if plan["gpu"]["availability"] not in {"LOW", "MEDIUM", "HIGH"}:
        raise RuntimeError(f"Selected GPU currently has no matching {plan.get('cloud', 'COMMUNITY').title()} capacity")
    if not approved.is_finite() or not 0 < amount <= approved or (
        purpose == "bench" and approved > BENCHMARK_MAX_USD
    ):
        raise RuntimeError("Quote exceeds the approved budget")
    balance = Decimal(str(plan["prepaid_balance_usd"]))
    if balance - commitments - max(approved, Decimal(str(plan["hourly_usd"]))) < FLOOR:
        raise RuntimeError(f"Projected remaining balance is below ${FLOOR}")


def deadline(minutes):
    return (datetime.now(timezone.utc) + timedelta(minutes=minutes)).isoformat(timespec="seconds")


def local_record(pod_id):
    if not re.fullmatch(r"[a-zA-Z0-9_-]+", pod_id):
        raise ValueError("Invalid Pod ID")
    return STATE / (pod_id + ".json")


def create(args):
    if not args.approve or not args.autopay_off:
        raise RuntimeError("Explicit approval and a console check of auto-pay OFF are required")
    if args.purpose == "bench" and args.minutes > BENCHMARK_MAX_MINUTES:
        raise RuntimeError(f"Benchmark reservation exceeds the {BENCHMARK_MAX_MINUTES}-minute limit")
    gpu_id = GPU_TYPES[args.gpu]
    cloud_tier = getattr(args, "cloud_tier", "COMMUNITY")
    with (STATE / "create.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        pending = list(STATE.glob("pending-*.json"))
        if pending:
            raise RuntimeError("Reconcile the existing pending create in the console before retrying")
        pods = [p for p in active_pods() if p["status"] != "TERMINATED"]
        commitments = Decimal(0)
        for pod in pods:
            if pod["status"] in {"EXITED", "ERROR"}:
                raise RuntimeError("Reconcile existing stopped Pod storage charges before provisioning")
            record = local_record(pod["id"])
            if not record.exists() or not pod.get("stopAt"):
                raise RuntimeError("An active Pod has no locally verified cost allocation and stop deadline")
            allowed = json.loads(record.read_text())
            if pod["stopAt"] != allowed["stop_at"]:
                raise RuntimeError("An existing Pod's stop deadline changed")
            if args.purpose == "bench" and allowed.get("gpu_id") == gpu_id:
                raise RuntimeError("A benchmark Pod already uses this GPU type")
            commitments += Decimal(str(allowed["approved_usd"]))
        if pods and not args.additional_pod_approved:
            raise RuntimeError("An additional Pod needs separate user approval")
        plan = quote_plan(args.minutes, args.gpu, cloud_tier)
        image = getattr(args, "image", None) or plan.get("image", IMAGE)
        check_budget(plan, args.max_usd, args.purpose, commitments)
        if args.max_gpu_hourly is not None:
            hourly = Decimal(str(plan["gpu"]["price"][cloud_tier.lower()]))
            if not args.max_gpu_hourly.is_finite() or not 0 < hourly <= args.max_gpu_hourly:
                raise RuntimeError("Current GPU price exceeds the approved hourly limit")
        check_project_budget(args.max_usd, args.purpose)
        if not api("/account/ssh-keys")["keys"]:
            raise RuntimeError("RunPod account has no registered SSH key")
        suffix = uuid.uuid4().hex[:12]
        name = f"omx-act-{args.purpose}-task{args.task}-{suffix}"
        stop_at = deadline(args.minutes)
        record = {
            "name": name, "task": args.task, "purpose": args.purpose, "approved_usd": str(args.max_usd),
            "gpu_id": gpu_id, "cloud": cloud_tier, "image": image,
            "hourly_usd": plan["hourly_usd"], "deadline_requested": stop_at,
        }
        pending_path = STATE / f"pending-{suffix}.json"
        pending_path.write_text(json.dumps(record) + "\n")
        pod = api("/pods", "POST", {
            "name": name, "image": image, "cloud": cloud_tier, "disk": 30,
            "mounts": {"persistent": {"size": 50, "path": "/workspace"}},
            "gpu": {"id": gpu_id, "count": 1, "minCudaVersion": "12.8"},
            "startSsh": True, "ports": ["22/tcp"], "startJupyter": False,
            "stopAt": stop_at, "restarts": {"policy": "NEVER", "terminateOnExit": False},
            "env": {"OMX_PLAN_NAME": name},
        })
        pod_id = pod["id"]
        record["stop_at"] = pod.get("stopAt")
        record["created_at"] = pod["createdAt"]
        pending_path.write_text(json.dumps(record) + "\n")
        pending_path.replace(local_record(pod_id))
        planned_stop = datetime.fromisoformat(stop_at)
        actual_stop = datetime.fromisoformat(pod["stopAt"]) if pod.get("stopAt") else None
        quoted_gpu_hourly = Decimal(str(plan["gpu"]["price"][cloud_tier.lower()]))
        if not actual_stop or actual_stop > planned_stop or Decimal(str(pod["cost"])) > quoted_gpu_hourly:
            api(f"/pods/{pod_id}/action", "POST", {"action": "stop"})
            raise RuntimeError(f"Stopped {pod_id}: provider returned an unexpected stop time or price")
        print(json.dumps({"pod_id": pod_id, **record}, indent=2))


def owned(pod_id):
    record = json.loads(local_record(pod_id).read_text())
    pod = api(f"/pods/{pod_id}")
    if pod["name"] != record["name"]:
        raise RuntimeError("Pod identity differs from local provisioning record")
    return pod, record


def ssh(pod, arguments, **kwargs):
    direct = pod.get("ssh", {}).get("direct")
    if pod["status"] != "RUNNING" or not direct:
        raise RuntimeError("Direct SSH is unavailable; Community hosts do not all expose a public port")
    host, username = direct["host"], direct["username"]
    if not re.fullmatch(r"[a-zA-Z0-9.:-]+", host) or not re.fullmatch(r"[a-zA-Z0-9_-]+", username):
        raise RuntimeError("Unexpected SSH endpoint")
    cmd = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new",
           "-p", str(int(direct["port"]))]
    identity = os.environ.get("OMX_SSH_IDENTITY")
    dedicated_key = Path.home() / ".ssh/id_ed25519_runpod"
    if identity or dedicated_key.is_file():
        cmd.extend(["-o", "IdentitiesOnly=yes", "-i", identity or str(dedicated_key)])
    return subprocess.run([*cmd, f"{username}@{host}", shlex.join(arguments)], check=True, **kwargs)


def stage(pod, record):
    tasks = "3 7" if record["purpose"] == "bench" else str(record["task"])
    gpu = shlex.quote(record.get("gpu_id", GPU_TYPES[DEFAULT_GPU]))
    target = shlex.quote(REMOTE)
    ssh(pod, ["test", "!", "-e", f"{REMOTE}/runs/{record['name']}"])
    if record.get("image", IMAGE) != IMAGE:
        ssh(pod, ["bash", "-o", "pipefail", "-c",
                  f"set -eu; install -d {target}; cd {target}; "
                  "cp /opt/omx-act-cloud/{bootstrap.sh,job.sh,worker.py,task_3.json,task_7.json} .; "
                  "ln -s /opt/omx-act-cloud/lerobot lerobot; ln -s /opt/omx-act-cloud/venv venv; "
                  f"OMX_GPU_ID={gpu} bash bootstrap.sh --check-only {tasks} 2>&1 | tee setup.log"])
        return
    repo = ROOT.parents[1]
    src = repo / "mainOmx/src/cyclo_intelligence/cyclo_brain/policy/lerobot/lerobot"
    revision = "83405ab5059297d34faff105bd95690c75953a1a"
    archive = subprocess.check_output([
        "git", "-C", str(src), "archive", "--format=tar.gz", "--prefix=lerobot/", revision,
        "src", "setup.py", "pyproject.toml", "uv.lock", "README.md", "MANIFEST.in",
    ])
    ssh(pod, ["mkdir", "-p", REMOTE])
    ssh(pod, ["tar", "--no-same-owner", "-xzf", "-", "-C", REMOTE], input=archive)
    files = ["bootstrap.sh", "job.sh", "worker.py", "task_3.json", "task_7.json"]
    bundle = subprocess.check_output(["tar", "-czf", "-", "-C", str(ROOT), *files])
    ssh(pod, ["tar", "--no-same-owner", "-xzf", "-", "-C", REMOTE], input=bundle)
    ssh(pod, ["bash", "-o", "pipefail", "-c",
              f"OMX_GPU_ID={gpu} bash {REMOTE}/bootstrap.sh {tasks} 2>&1 | tee {REMOTE}/setup.log"])


def remote_token(pod):
    if not sys.stdin.isatty():
        raise RuntimeError("HF credential must be provided at a private terminal prompt")
    token = getpass.getpass("Hugging Face token with write access to a new private repository: ")
    if not re.fullmatch(r"hf_[A-Za-z0-9]+", token):
        raise RuntimeError("Invalid Hugging Face token format")
    cmd = 'umask 077; cat > /dev/shm/omx-act-hf-token'
    ssh(pod, ["bash", "-c", cmd], input=(token + "\n").encode())


def launch(pod, record, args):
    if record["purpose"] == "train" and not args.training_approved:
        raise RuntimeError("Full training needs a separate approved time and cost estimate")
    if pod.get("stopAt") != record["stop_at"] or account_balance() <= FLOOR + Decimal("0.05"):
        raise RuntimeError("Stop deadline or reserve check failed")
    if not re.fullmatch(r"[\w.-]+/omx-act-cloud-[\w.-]+", args.backup_repo):
        raise RuntimeError("Use a new private omx-act-cloud-* model repository")
    arguments = ["bash", REMOTE + "/job.sh", record["name"], record["purpose"], str(record["task"]),
                 "--hourly", str(record["hourly_usd"]), "--backup-repo", args.backup_repo]
    if record["purpose"] == "bench":
        stop_epoch = datetime.fromisoformat(record["stop_at"]).timestamp()
        gpu_id = record.get("gpu_id", GPU_TYPES[DEFAULT_GPU])
        arguments.extend(["--stop-epoch", str(stop_epoch), "--gpu-id", gpu_id])
        if gpu_id == GPU_TYPES["rtx-a6000"]:
            arguments.append("--large-batch-first")
            if record.get("cloud") == "SECURE":
                arguments.append("--sweep-workers")
    if record["purpose"] == "train":
        if args.batch is None:
            raise RuntimeError("Choose a batch from a reviewed benchmark")
        arguments.extend(["--batch", str(args.batch), "--mode", args.mode])
        if args.workers is not None:
            arguments.extend(["--workers", str(args.workers)])
        if args.prefetch is not None:
            arguments.extend(["--prefetch", str(args.prefetch)])
        if args.resume_revision:
            if args.step is None:
                raise RuntimeError("Resume requires a checkpoint step")
            arguments.extend(["--resume-revision", args.resume_revision, "--step", str(args.step)])
    ssh(pod, arguments)


def billing(pod_id, record):
    balance = account_balance()
    report = api("/billing/pods", query={"podId": pod_id, "bucketSize": "day", "lastN": 2})
    total = report["metadata"]["totals"]["totalAmount"]
    return {"balance_usd": float(balance), "reported_pod_cost_usd": total}


def stop(pod):
    if pod["status"] not in {"EXITED", "TERMINATED"}:
        api(f'/pods/{pod["id"]}/action', "POST", {"action": "stop"})


def watch(pod_id, record, cleanup_after_verified):
    started = time.monotonic()
    while True:
        pod, _ = owned(pod_id)
        if pod["status"] in {"EXITED", "ERROR", "TERMINATED"}:
            print(f"Pod status: {pod['status']}")
            return
        try:
            running_hours = max(0, (datetime.now(timezone.utc) - datetime.fromisoformat(record["created_at"])).total_seconds()) / 3600
            actual = billing(pod_id, record)
            estimate = record["hourly_usd"] * running_hours
            event = json.dumps({**actual, "running_estimate_usd": estimate,
                                "observed_at": datetime.now(timezone.utc).isoformat(),
                                "watch_seconds": time.monotonic() - started})
            with (STATE / (pod_id + ".billing.jsonl")).open("a") as log:
                log.write(event + "\n")
            print(event, flush=True)
            if actual["balance_usd"] <= float(FLOOR) + 0.05:
                raise RuntimeError("Prepaid reserve threshold reached")
            if pod["status"] == "RUNNING" and pod.get("ssh", {}).get("direct"):
                path = f"{REMOTE}/runs/{record['name']}/exit-status"
                result = ssh(pod, ["bash", "-c", f'if test -f {path}; then cat {path}; fi'], capture_output=True, timeout=25)
                if result.stdout.strip():
                    proof = f"{REMOTE}/runs/{record['name']}/verified.json"
                    result_proof = ssh(pod, ["cat", proof], capture_output=True, timeout=25)
                    receipt = STATE / (pod_id + ".verified.json")
                    receipt.write_bytes(result_proof.stdout)
                    stop(pod)
                    print(f"Pod stopped; job exit status {result.stdout.decode().strip()}")
                    if cleanup_after_verified:
                        for _ in range(12):
                            pod, _ = owned(pod_id)
                            if pod["status"] == "EXITED":
                                cleanup(pod, record, receipt)
                                return
                            time.sleep(5)
                        raise RuntimeError("Stop not yet confirmed; the verified receipt permits cleanup later")
                    return
        except (RuntimeError, OSError, subprocess.SubprocessError, KeyError, ValueError):
            latest, _ = owned(pod_id)
            stop(latest)
            raise
        time.sleep(30)


def cleanup(pod, record, receipt):
    proof = json.loads(receipt.read_text())
    if proof.get("run") != record["name"] or not re.fullmatch(r"[0-9a-f]{40}", proof.get("revision", "")):
        raise RuntimeError("Backup receipt does not match the Pod")
    if pod["status"] != "EXITED":
        raise RuntimeError("Stop the Pod before deleting its persistent disk")
    api(f'/pods/{pod["id"]}', "DELETE")
    print(f"Deleted Pod {pod['id']} and its attached volume disk")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("plan", "create"):
        action = commands.add_parser(name)
        action.add_argument("--minutes", type=int, required=True)
        action.add_argument("--gpu", choices=tuple(GPU_TYPES), default=DEFAULT_GPU)
        action.add_argument("--cloud-tier", choices=("COMMUNITY", "SECURE"), default="COMMUNITY")
        action.add_argument("--image", help="Published OMX image at an immutable SHA-256 digest")
        if name == "create":
            action.add_argument("--task", choices=(3, 7), type=int, required=True)
            action.add_argument("--purpose", choices=("bench", "train"), required=True)
            action.add_argument("--max-usd", type=Decimal, required=True)
            action.add_argument("--max-gpu-hourly", type=Decimal)
            action.add_argument("--approve", action="store_true")
            action.add_argument("--autopay-off", action="store_true")
            action.add_argument("--additional-pod-approved", action="store_true")
    for name in ("status", "setup", "hf-auth", "launch", "watch", "logs", "hardware", "stop", "cleanup"):
        action = commands.add_parser(name)
        action.add_argument("pod")
        if name == "launch":
            action.add_argument("--backup-repo", required=True)
            action.add_argument("--batch", choices=(8, 16, 24, 32, 48, 64), type=int)
            action.add_argument("--mode", choices=("bf16", "fp32_tf32_on", "fp32_tf32_off"), default="bf16")
            action.add_argument("--workers", type=int, choices=range(9))
            action.add_argument("--prefetch", type=int, choices=range(1, 5))
            action.add_argument("--training-approved", action="store_true")
            action.add_argument("--resume-revision")
            action.add_argument("--step", type=int)
        if name == "watch":
            action.add_argument("--cleanup-after-verified", action="store_true")
        if name == "cleanup":
            action.add_argument("--confirm-delete", action="store_true")
    args = parser.parse_args()
    STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
    if args.command in {"plan", "create"} and not 1 <= args.minutes <= 2880:
        parser.error("minutes must be in 1..2880")
    if args.command in {"plan", "create"} and args.image and not re.fullmatch(
        r"[a-zA-Z0-9._/:\-]+@sha256:[0-9a-f]{64}", args.image,
    ):
        parser.error("--image requires a registry image pinned by SHA-256 digest")
    if args.command == "plan":
        plan = quote_plan(args.minutes, args.gpu, args.cloud_tier)
        if args.image:
            plan["image"] = args.image
        print(json.dumps(plan, indent=2))
        return
    if args.command == "create":
        create(args)
        return
    pod, record = owned(args.pod)
    run = f"{REMOTE}/runs/{record['name']}"
    if args.command == "status":
        print(json.dumps({"status": pod["status"], "gpu": pod.get("gpu"), "ssh": pod.get("ssh"),
                          "stop_at": pod.get("stopAt"), **billing(args.pod, record)}, indent=2))
    elif args.command == "setup":
        try:
            ready_until = time.monotonic() + 300
            while pod["status"] != "RUNNING" or not pod.get("ssh", {}).get("direct"):
                if pod["status"] in {"ERROR", "EXITED", "TERMINATED"} or time.monotonic() >= ready_until:
                    raise RuntimeError("Pod did not expose direct SSH within the setup window")
                time.sleep(5)
                pod, _ = owned(args.pod)
            stage(pod, record)
        except (RuntimeError, OSError, subprocess.SubprocessError):
            stop(pod)
            raise
    elif args.command == "hf-auth":
        remote_token(pod)
    elif args.command == "launch":
        launch(pod, record, args)
    elif args.command == "watch":
        watch(args.pod, record, args.cleanup_after_verified)
    elif args.command == "logs":
        ssh(pod, ["tail", "-F", run + "/worker.log"])
    elif args.command == "hardware":
        ssh(pod, ["tail", "-F", run + "/hardware.csv"])
    elif args.command == "stop":
        stop(pod)
    elif args.command == "cleanup":
        receipt = STATE / (args.pod + ".verified.json")
        if not args.confirm_delete or not receipt.is_file():
            raise RuntimeError("Deletion requires a verified checkpoint/log receipt and explicit confirmation")
        cleanup(pod, record, receipt)


if __name__ == "__main__":
    os.umask(0o077)
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, subprocess.SubprocessError) as error:
        sys.exit(str(error))
