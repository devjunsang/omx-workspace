"""Watch A6000 inventory and quote Task 3 without provisioning anything."""
import argparse
from datetime import datetime, timezone
from decimal import Decimal, ROUND_CEILING
import json
import os
from pathlib import Path
import time
import tomllib

import cloud


def money(value):
    return str(value.quantize(Decimal("0.01"), rounding=ROUND_CEILING))


def snapshot(task7_pod, hours):
    inventory = [cloud.gpu_quote(cloud.GPU_TYPES["rtx-a6000"], tier)
                 for tier in ("COMMUNITY", "SECURE")]
    pod, record = cloud.owned(task7_pod)
    now = datetime.now(timezone.utc)
    remaining_hours = Decimal(0)
    if pod["status"] not in ("EXITED", "TERMINATED"):
        if not pod.get("stopAt") or pod["stopAt"] != record["stop_at"]:
            raise RuntimeError("Task 7 stopAt cannot be verified")
        remaining_hours = Decimal(str(max(0, (datetime.fromisoformat(pod["stopAt"]) - now).total_seconds()))) / 3600
    task7_rate = Decimal(str(record["hourly_usd"]))
    task7_reserve = remaining_hours * task7_rate + task7_rate * Decimal("0.1")
    balance = cloud.account_balance()
    allocated, _ = cloud.budget_allocations()
    candidates = []
    for (offer, hourly), tier in zip(inventory, ("COMMUNITY", "SECURE"), strict=True):
        cap = Decimal(money(hourly * (hours + Decimal(2) / 60) + cloud.STOPPED_DISK_HOURLY))
        candidates.append({
            "tier": tier,
            "stock": offer["availability"],
            "gpu_usd_h": offer["price"][tier.lower()],
            "usd_h_with_disk": str(hourly),
            "vram_gb": offer.get("memory"),
            "min_vcpu": offer.get("minVcpuCount"),
            "min_ram_gb": offer.get("minRam"),
            "host_cuda": [item["version"] for item in offer.get("cudaVersions", []) if item["available"]],
            "task3_cap_usd": str(cap),
            "combined_remaining_cap_usd": money(task7_reserve + cap),
            "additional_prepaid_usd": money(max(Decimal(0), cloud.FLOOR + task7_reserve + cap - balance)),
            "project_allocated_with_task3_usd": money(allocated + cap),
            "project_within_ceiling": allocated + cap <= cloud.PROJECT_MAX_USD,
        })
    return {
        "touched_at_utc": now.isoformat(),
        "task7_status": pod["status"],
        "task7_stop_at": pod["stopAt"],
        "balance_usd": money(balance),
        "minimum_prepaid_usd": str(cloud.FLOOR),
        "task7_remaining_cost_reserve_usd": money(task7_reserve),
        "task3_reservation_hours": str(hours),
        "candidates": candidates,
    }


def write_status(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, indent=2) + "\n")
    tmp.replace(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("task7_pod")
    parser.add_argument("--status", required=True, type=Path)
    parser.add_argument("--hours", type=Decimal, default=Decimal(18))
    parser.add_argument("--minutes", type=int, default=30)
    parser.add_argument("--interval", type=int, choices=range(30, 61), default=55)
    args = parser.parse_args()
    if not args.hours.is_finite() or args.hours <= 0 or args.minutes <= 0:
        parser.error("The reservation and monitoring periods must be positive")
    if not os.environ.get("RUNPOD_API_KEY"):
        config = Path.home() / ".runpod/config.toml"
        if config.stat().st_mode & 0o077:
            parser.error("Expected a private RunPod CLI configuration")
        os.environ["RUNPOD_API_KEY"] = tomllib.loads(config.read_text())["apikey"]

    deadline = time.monotonic() + args.minutes * 60
    last_signature = None
    while time.monotonic() < deadline:
        try:
            status = snapshot(args.task7_pod, args.hours)
            write_status(args.status, status)
            signature = tuple((quote["stock"], quote["gpu_usd_h"]) for quote in status["candidates"])
            if signature != last_signature:
                print(json.dumps(status), flush=True)
                last_signature = signature
            community = status["candidates"][0]
            if community["stock"] in ("LOW", "MEDIUM", "HIGH") and Decimal(str(community["gpu_usd_h"])) <= Decimal(".33"):
                return
        except (RuntimeError, KeyError, ValueError, OSError) as error:
            print(json.dumps({"inventory_error": type(error).__name__}), flush=True)
        time.sleep(max(0, min(args.interval, deadline - time.monotonic())))
    print(json.dumps({"inventory_window": "ended"}), flush=True)


if __name__ == "__main__":
    main()
