"""Run the repository-pinned LeRobot trainer on the Pod."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
from importlib.metadata import version
import json
import math
import os
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parent
BENCHMARK_STEPS = 100
WARMUP_STEPS = 10
MATCHED_SAMPLES = 768  # Divisible by every physical batch and reached within 100 steps.
COST_COMPARISON_SAMPLES = 960_000  # 60,000 steps at batch 16; divisible by all batches.
BACKUP_RESERVE_SECONDS = 600
OOM_EXIT = 42
NONFINITE_EXIT = 43
PRECISION_MODES = {"bf16": "bf16", "fp32_tf32_on": "no", "fp32_tf32_off": "no"}
FP32_TF32 = {"fp32_tf32_on": True, "fp32_tf32_off": False}
PUBLIC_TRAINING_BACKUP_REPOS = {
    "omx-workspace/omx-act-cloud-task3-1d1c0643ed68",
    "omx-workspace/omx-act-cloud-task7-feb8773ee131",
}


def read_json(path):
    return json.loads(path.read_text())


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def sha256(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def task_config(task):
    return read_json(ROOT / f"task_{task}.json")


def dataset_root(task):
    config = task_config(task)["train"]["dataset"]
    return ROOT / "datasets" / f"{task}-{config['revision']}"


def validate_dataset(task):
    info = read_json(dataset_root(task) / "meta/info.json")
    contract = task_config(task)["dataset_contract"]
    for key, expected in contract.items():
        if info.get(key) != expected:
            raise ValueError(f"Task {task}: dataset metadata mismatch for {key}")
    revision = task_config(task)["train"]["dataset"]["revision"]
    if (dataset_root(task) / ".omx_revision").read_text().strip() != revision:
        raise ValueError("Dataset revision marker mismatch")


def fetch_dataset(task):
    from huggingface_hub import snapshot_download

    config = task_config(task)["train"]["dataset"]
    root = dataset_root(task)
    snapshot_download(
        config["repo_id"], repo_type="dataset", revision=config["revision"],
        local_dir=root, allow_patterns=["meta/**", "data/**", "videos/**"],
    )
    (root / ".omx_revision").write_text(config["revision"] + "\n")
    validate_dataset(task)


def manifest(folder):
    files = {}
    for item in sorted(folder.rglob("*")):
        if item.is_symlink():
            raise RuntimeError(f"Unexpected artifact symlink: {item.name}")
        if item.is_file():
            files[item.relative_to(folder).as_posix()] = sha256(item)
    return files


def required_checkpoint(folder, scheduled):
    required = [
        "pretrained_model/config.json",
        "pretrained_model/model.safetensors",
        "pretrained_model/train_config.json",
        "pretrained_model/policy_preprocessor.json",
        "pretrained_model/policy_postprocessor.json",
        "training_state/optimizer_state.safetensors",
        "training_state/optimizer_param_groups.json",
        "training_state/rng_state.safetensors",
        "training_state/training_step.json",
    ]
    if scheduled:
        required.append("training_state/scheduler_state.json")
    if not all((folder / file).is_file() for file in required):
        raise RuntimeError(f"Incomplete checkpoint: {folder.name}")


def verify_remote(api, repo, revision, index, destination):
    from huggingface_hub import hf_hub_download

    if not index:
        raise ValueError("Empty artifact manifest")
    for name, expected in index.items():
        path = Path(name)
        if path.is_absolute() or ".." in path.parts or not re.fullmatch(r"[0-9a-f]{64}", expected):
            raise ValueError("Invalid artifact manifest entry")
        local = Path(hf_hub_download(repo, name, revision=revision, local_dir=destination, token=api.token))
        if sha256(local) != expected:
            raise RuntimeError(f"Backup hash mismatch: {name}")


def upload(api, repo, folder, prefix):
    from huggingface_hub import hf_hub_download

    index = {f"{prefix}/{name}": digest for name, digest in manifest(folder).items()}
    if not index or f"{prefix}/SHA256SUMS.json" in index:
        raise RuntimeError("Invalid artifact set")
    remote_index = f"{prefix}/SHA256SUMS.json"
    parent = api.model_info(repo).sha
    with tempfile.TemporaryDirectory(dir=ROOT) as temp:
        temp = Path(temp)
        manifest_path = temp / "SHA256SUMS.json"
        write_json(manifest_path, index)
        if api.file_exists(repo, remote_index, revision=parent):
            existing = Path(hf_hub_download(repo, remote_index, revision=parent, token=api.token))
            if read_json(existing) != index:
                raise RuntimeError("Refusing to overwrite an existing backup")
            revision = parent
        else:
            from huggingface_hub import CommitOperationAdd

            operations = [
                CommitOperationAdd(path_in_repo=name, path_or_fileobj=str(folder / name[len(prefix) + 1:]))
                for name in index
            ]
            operations.append(CommitOperationAdd(path_in_repo=remote_index, path_or_fileobj=str(manifest_path)))
            revision = api.create_commit(
                repo, operations, commit_message=f"Backup {prefix}", parent_commit=parent,
            ).oid
        verify_remote(api, repo, revision, index, temp / "verified")
    return revision


def stage_checkpoint(run, checkpoint, scheduler):
    required_checkpoint(checkpoint, scheduler)
    queue = run / "checkpoint-backups"
    queue.mkdir(exist_ok=True)
    target = queue / checkpoint.name
    if target.exists():
        return target
    with tempfile.TemporaryDirectory(dir=queue) as temporary:
        snapshot = Path(temporary) / checkpoint.name
        # Numbered LeRobot checkpoints are immutable and share the run volume.
        shutil.copytree(checkpoint, snapshot, copy_function=os.link, symlinks=True)
        for source, name in (
            (run / "worker.log", "training.log"),
            (run / "hardware.csv", "hardware.csv"),
            (run / "environment.json", "environment.json"),
            (run / "precision.json", "precision.json"),
        ):
            shutil.copyfile(source, snapshot / name)
        snapshot.rename(target)
    return target


def backup_checkpoint(repo, snapshot):
    from huggingface_hub import HfApi

    prefix = f"checkpoints/{snapshot.name}"
    receipt = snapshot.with_suffix(".verified.json")
    if receipt.exists():
        return read_json(receipt)
    for attempt in range(3):
        try:
            revision = upload(HfApi(), repo, snapshot, prefix)
            record = {"repo": repo, "prefix": prefix, "revision": revision}
            write_json(receipt.with_suffix(".tmp"), record)
            receipt.with_suffix(".tmp").replace(receipt)
            print(f"Verified checkpoint {snapshot.name} at {repo}/{prefix} ({revision})", flush=True)
            return record
        except Exception as error:
            # Provider exceptions can embed request details. Keep those out of training logs.
            print(f"Checkpoint {snapshot.name} backup attempt {attempt + 1}: {type(error).__name__}", flush=True)
            if attempt < 2:
                time.sleep(10 * (attempt + 1))
    return None


def precision_settings(torch, accelerator, mode):
    # Read after LeRobot applies its backend defaults, including CUDA matmul TF32.
    with accelerator.autocast():
        autocast = torch.is_autocast_enabled("cuda")
        dtype = str(torch.get_autocast_dtype("cuda")) if autocast else None
    if (autocast, dtype) != (mode == "bf16", "torch.bfloat16" if mode == "bf16" else None):
        raise RuntimeError(f"Unexpected CUDA autocast state for {mode}")
    cuda_matmul = torch.backends.cuda.matmul
    cudnn = torch.backends.cudnn
    tf32_enabled = FP32_TF32.get(mode)
    if tf32_enabled is not None and (
        cuda_matmul.allow_tf32 != tf32_enabled or cudnn.allow_tf32 != tf32_enabled
    ):
        raise RuntimeError(f"Unexpected CUDA matmul or cuDNN TF32 setting for {mode}")
    return {
        "requested_mode": mode,
        "accelerate_mixed_precision": accelerator.mixed_precision,
        "cuda_autocast_enabled": autocast,
        "cuda_autocast_dtype": dtype,
        "requested_tf32": tf32_enabled,
        "float32_matmul_precision": torch.get_float32_matmul_precision(),
        "cuda_matmul_allow_tf32": cuda_matmul.allow_tf32,
        "cudnn_allow_tf32": cudnn.allow_tf32,
        "global_fp32_precision": getattr(torch.backends, "fp32_precision", None),
        "cuda_matmul_fp32_precision": getattr(cuda_matmul, "fp32_precision", None),
        "cudnn_fp32_precision": getattr(cudnn, "fp32_precision", None),
        "cudnn_conv_fp32_precision": getattr(getattr(cudnn, "conv", None), "fp32_precision", None),
        "cudnn_rnn_fp32_precision": getattr(getattr(cudnn, "rnn", None), "fp32_precision", None),
        "nvidia_tf32_override": os.environ.get("NVIDIA_TF32_OVERRIDE"),
        "torch_allow_tf32_cublas_override": os.environ.get("TORCH_ALLOW_TF32_CUBLAS_OVERRIDE"),
    }


def start_training(config_path, metrics_path, backup_repo=None, mode="bf16", resume_output=None):
    tf32_enabled = FP32_TF32.get(mode)
    if tf32_enabled is not None:
        # Establish vendor overrides before importing torch in the fresh worker.
        os.environ.pop("TORCH_ALLOW_TF32_CUBLAS_OVERRIDE", None)
        if tf32_enabled:
            os.environ.pop("NVIDIA_TF32_OVERRIDE", None)
        else:
            os.environ["NVIDIA_TF32_OVERRIDE"] = "0"
    import torch
    from lerobot.scripts import lerobot_train as trainer

    base_update = trainer.update_policy
    base_save = trainer.save_checkpoint
    prior = None
    precision_recorded = False
    decode_seconds = 0.0
    decode_calls = 0
    worker_decode = None
    if backup_repo is None:
        from lerobot.datasets import dataset_reader

        if read_json(config_path)["num_workers"] > 0:
            import multiprocessing

            worker_decode = multiprocessing.Array("d", (0, 0))
        decode_video = dataset_reader.decode_video_frames

        def timed_decode(*args, **kwargs):
            nonlocal decode_seconds, decode_calls
            started = time.perf_counter()
            try:
                return decode_video(*args, **kwargs)
            finally:
                elapsed = time.perf_counter() - started
                if worker_decode is None:
                    decode_seconds += elapsed
                    decode_calls += 1
                else:
                    with worker_decode.get_lock():
                        worker_decode[0] += elapsed
                        worker_decode[1] += 1

        dataset_reader.decode_video_frames = timed_decode

    def update(*args, **kwargs):
        nonlocal prior, precision_recorded, decode_seconds, decode_calls
        if not precision_recorded:
            if tf32_enabled is not None:
                # The pinned trainer enables matmul TF32 during initialization.
                # Apply the benchmark setting before the first forward pass.
                torch.backends.cuda.matmul.allow_tf32 = tf32_enabled
                torch.backends.cudnn.allow_tf32 = tf32_enabled
            write_json(metrics_path.with_name("precision.json"), precision_settings(torch, accelerator, mode))
            precision_recorded = True
        tracker, output = base_update(*args, **kwargs)
        torch.cuda.synchronize()
        now = time.monotonic()
        loss, gradient = tracker.loss.val, tracker.grad_norm.val
        finite = math.isfinite(loss) and math.isfinite(gradient)
        if worker_decode is not None:
            with worker_decode.get_lock():
                decode_seconds, decode_calls = worker_decode[:]
                worker_decode[:] = (0, 0)
        sample = {
            "step": tracker.steps + 1,
            "timestamp": time.time(),
            "capacity_bytes": torch.cuda.get_device_properties(0).total_memory,
            "seconds_per_step": now - prior if prior is not None else None,
            "allocated_bytes": torch.cuda.memory_allocated(),
            "reserved_bytes": torch.cuda.memory_reserved(),
            "peak_allocated_bytes": torch.cuda.max_memory_allocated(),
            "peak_reserved_bytes": torch.cuda.max_memory_reserved(),
            "loss": loss if math.isfinite(loss) else None,
            "gradient_norm": gradient if math.isfinite(gradient) else None,
            "finite": finite,
            "nan_detected": math.isnan(loss) or math.isnan(gradient),
            "inf_detected": math.isinf(loss) or math.isinf(gradient),
            "dataloading_seconds": tracker.dataloading_s.val,
            "optimizer_update_seconds": tracker.update_s.val,
            "video_decode_seconds": decode_seconds if backup_repo is None else None,
            "video_decode_calls": decode_calls if backup_repo is None else None,
        }
        with metrics_path.open("a") as metrics:
            metrics.write(json.dumps(sample, allow_nan=False) + "\n")
        if not finite:
            raise FloatingPointError("Non-finite loss or gradient norm")
        prior = now
        decode_seconds = 0.0
        decode_calls = 0
        return tracker, output

    def save_and_backup(*args, **kwargs):
        nonlocal prior
        base_save(*args, **kwargs)
        checkpoint = kwargs["checkpoint_dir"]
        snapshot = stage_checkpoint(metrics_path.parent, checkpoint, kwargs["scheduler"] is not None)
        backups.submit(backup_checkpoint, backup_repo, snapshot)
        prior = None

    if torch.cuda.device_count() != 1:
        raise RuntimeError("Exactly one CUDA device is required")
    if mode == "bf16" and not torch.cuda.is_bf16_supported():
        raise RuntimeError("CUDA BF16 support is required for AMP ON")
    mixed_precision = PRECISION_MODES[mode]
    os.environ["ACCELERATE_MIXED_PRECISION"] = mixed_precision
    from accelerate import Accelerator

    accelerator = Accelerator(mixed_precision=mixed_precision, step_scheduler_with_optimizer=False)
    if accelerator.mixed_precision != mixed_precision or accelerator.num_processes != 1:
        raise RuntimeError(f"Expected single-process precision mode {mode}")
    trainer.update_policy = update
    backups = None
    if backup_repo:
        gpu = torch.cuda.get_device_properties(0)
        write_json(metrics_path.with_name("environment.json"), {
            "python": sys.version, "pytorch": torch.__version__, "cuda": torch.version.cuda,
            "lerobot": version("lerobot"), "torchcodec": version("torchcodec"),
            "torchvision": version("torchvision"), "gpu": gpu.name, "gpu_bytes": gpu.total_memory,
            "driver": subprocess.check_output([
                "nvidia-smi", "--query-gpu=driver_version", "--format=csv,noheader",
            ], text=True).strip(),
            "cpu_affinity_count": len(os.sched_getaffinity(0)),
            "meminfo": Path("/proc/meminfo").read_text().splitlines()[0],
            "seed": read_json(config_path)["seed"],
        })
        backups = ThreadPoolExecutor(max_workers=1)
        trainer.save_checkpoint = save_and_backup
    sys.argv = ["lerobot-train", f"--config_path={config_path}"]
    if resume_output is not None:
        sys.argv.extend([
            "--resume=true", f"--steps={BENCHMARK_STEPS + 2}",
            "--save_checkpoint=false", f"--output_dir={resume_output}",
        ])
    try:
        trainer.train(accelerator=accelerator)
    except torch.OutOfMemoryError:
        if backup_repo:
            raise
        return OOM_EXIT
    except FloatingPointError:
        if backup_repo:
            raise
        return NONFINITE_EXIT
    finally:
        if backups is not None:
            backups.shutdown()
    return 0


def configure(task, output, batch, benchmark, mode="bf16"):
    validate_dataset(task)
    config = task_config(task)["train"]
    config["dataset"]["root"] = str(dataset_root(task))
    config.update(output_dir=str(output), job_name=output.name, batch_size=batch)
    config["policy"]["use_amp"] = mode == "bf16"
    if benchmark:
        config.update(steps=BENCHMARK_STEPS, save_checkpoint=False, log_freq=100)
    return config


def benchmark_cases(first_task, large_batch_first=False):
    tasks = (first_task, 7 if first_task == 3 else 3)
    # Complete comparable pairs before running coverage and large-batch probes.
    batches = (32, 48, 64, 16, 8, 24) if large_batch_first else (16, 32, 8, 24, 48, 64)
    for batch in batches:
        for task in tasks:
            for mode in PRECISION_MODES:
                yield task, batch, mode


def vram_allows(rows, batch, mode):
    smaller = [row for row in rows if row["mode"] == mode and row["batch"] < batch]
    if any(row["status"] == "OOM" or (
        row.get("capacity_bytes") and row["peak_reserved_bytes"] >= 0.95 * row["capacity_bytes"]
    ) for row in smaller):
        return False
    if batch <= 32:
        return True
    required = {48: 32, 64: 48}[batch]
    previous = next((row for row in smaller if row["batch"] == required and row["status"] == "PASS"), None)
    return previous is not None and (
        previous["peak_reserved_bytes"] * batch / required <= 0.82 * previous["capacity_bytes"]
    )


def benchmark_case(task, batch, mode, target, hourly, stop_before, hardware_path, save_checkpoint=False,
                   num_workers=None):
    target.mkdir()
    config_path = target / "config.json"
    metrics_path = target / "steps.jsonl"
    config = configure(task, target / "model", batch, benchmark=True, mode=mode)
    if num_workers is not None:
        config["num_workers"] = num_workers
    if save_checkpoint:
        config.update(save_checkpoint=True, save_freq=BENCHMARK_STEPS)
    write_json(config_path, config)
    command = [sys.executable, __file__, "child", str(config_path), str(metrics_path), mode]
    timeout = stop_before - time.time()
    try:
        if timeout <= 0:
            return {"status": "SKIPPED_BUDGET"}
        result = subprocess.run(command, check=False, timeout=timeout)
        status = {0: "PASS", OOM_EXIT: "OOM", NONFINITE_EXIT: "NONFINITE"}.get(result.returncode, "FAILED")
    except subprocess.TimeoutExpired:
        status = "TIME_LIMIT"

    raw_steps = metrics_path.read_text() if metrics_path.is_file() else ""
    if status == "TIME_LIMIT" and raw_steps and not raw_steps.endswith("\n"):
        raw_steps = raw_steps.rpartition("\n")[0]
    steps = [json.loads(line) for line in raw_steps.splitlines()]
    precision_path = target / "precision.json"
    row = {
        "status": status, "steps_measured": len(steps),
        "physical_batch_size": batch, "effective_batch_size": batch, "num_workers": config["num_workers"],
        "precision": read_json(precision_path) if precision_path.is_file() else None,
        "nan_detected": any(step["nan_detected"] for step in steps) if steps else None,
        "inf_detected": any(step["inf_detected"] for step in steps) if steps else None,
    }
    if steps:
        row.update(
            final_loss=steps[-1]["loss"], final_gradient_norm=steps[-1]["gradient_norm"],
            allocated_bytes=steps[-1]["allocated_bytes"], reserved_bytes=steps[-1]["reserved_bytes"],
            peak_allocated_bytes=max(step["peak_allocated_bytes"] for step in steps),
            peak_reserved_bytes=max(step["peak_reserved_bytes"] for step in steps),
            capacity_bytes=steps[-1]["capacity_bytes"],
        )
    matched_steps = MATCHED_SAMPLES // batch
    if len(steps) >= matched_steps:
        prefix = steps[:matched_steps]
        matched = prefix[-1]
        row["matched_samples"] = {
            "samples": MATCHED_SAMPLES, "optimizer_steps": matched_steps,
            "loss": matched["loss"], "gradient_norm": matched["gradient_norm"],
            "nan_detected": any(step["nan_detected"] for step in prefix),
            "inf_detected": any(step["inf_detected"] for step in prefix),
        }
    if status != "PASS":
        return row
    if len(steps) != BENCHMARK_STEPS or not all(step["finite"] for step in steps) or row["precision"] is None:
        return {**row, "status": "FAILED"}
    steady = steps[WARMUP_STEPS:]
    seconds = statistics.mean(step["seconds_per_step"] for step in steady)
    samples_per_second = batch / seconds
    hours = seconds * 60000 / 3600
    matched_hours = COST_COMPARISON_SAMPLES / (3600 * samples_per_second)
    row.update(
        seconds_per_step=seconds, samples_per_second=samples_per_second,
        optimizer_steps_per_second=1 / seconds,
        total_samples=BENCHMARK_STEPS * batch,
        estimated_hours_60000=hours, estimated_usd_60000=hours * hourly,
        estimated_usd_per_million_samples=hourly * 1_000_000 / (3600 * samples_per_second),
        equal_sample_cost={
            "samples": COST_COMPARISON_SAMPLES,
            "optimizer_steps": COST_COMPARISON_SAMPLES // batch,
            "estimated_hours": matched_hours,
            "estimated_usd": matched_hours * hourly,
        },
        mean_dataloading_seconds=statistics.mean(step["dataloading_seconds"] for step in steady),
        mean_video_decode_seconds=statistics.mean(step["video_decode_seconds"] for step in steady),
        mean_video_decode_calls=statistics.mean(step["video_decode_calls"] for step in steady),
        mean_optimizer_update_seconds=statistics.mean(step["optimizer_update_seconds"] for step in steady),
        **hardware_summary(hardware_path, steady[0]["timestamp"], steady[-1]["timestamp"]),
    )
    if save_checkpoint:
        checkpoint = target / "model/checkpoints" / f"{BENCHMARK_STEPS:06d}"
        required_checkpoint(checkpoint, config["scheduler"] is not None)
        row["validation_checkpoint"] = checkpoint.relative_to(target).as_posix()
    return row


def write_benchmark_reports(run, rows):
    write_json(run / "benchmark.json", rows)
    write_json(run / "amp_comparison.json", {
        str(batch): {row["mode"]: row for row in rows if row["batch"] == batch}
        for batch in (8, 16, 24, 32, 48, 64)
    })
    write_json(run / "matched_samples.json", {
        "samples": MATCHED_SAMPLES,
        "runs": [
            {"batch": row["batch"], "mode": row["mode"], "status": row["status"],
             "measurement": row.get("matched_samples")}
            for row in rows
        ],
    })
    stable = [
        row for row in rows
        if row["status"] == "PASS" and row["peak_reserved_bytes"] <= 0.85 * row["capacity_bytes"]
    ]
    selection = {}
    for mode in PRECISION_MODES:
        candidates = [row for row in stable if row["mode"] == mode]
        selection[mode] = {
            "max_stable_physical_batch": max((row["batch"] for row in candidates), default=None),
            "throughput_choice": max(candidates, key=lambda row: row["samples_per_second"], default=None),
            "fastest_step_choice": min(candidates, key=lambda row: row["seconds_per_step"], default=None),
        }
    write_json(run / "selection.json", selection)


def verify_checkpoint_resume(case, checkpoint, stop_before):
    remaining = stop_before - time.time()
    if remaining < 90:
        return {"status": "SKIPPED_BUDGET"}
    output = case / "resume"
    output.mkdir()
    metrics = output / "steps.jsonl"
    config = checkpoint / "pretrained_model/train_config.json"
    try:
        result = subprocess.run([
            sys.executable, __file__, "child", str(config), str(metrics), "bf16",
            "--resume-output", str(output / "model"),
        ], check=False, timeout=min(300, remaining))
    except subprocess.TimeoutExpired:
        return {"status": "TIME_LIMIT"}
    steps = [json.loads(line) for line in metrics.read_text().splitlines()] if metrics.is_file() else []
    passed = result.returncode == 0 and [row["step"] for row in steps] == [
        BENCHMARK_STEPS + 1, BENCHMARK_STEPS + 2,
    ] and all(row["finite"] for row in steps)
    return {"status": "PASS" if passed else "FAILED", "steps": [row["step"] for row in steps],
            "exit_code": result.returncode}


def dataloader_sweep(run, rows, hourly, stop_before):
    for task, task_rows in rows.items():
        task_dir = run / f"task_{task}"
        candidates = [row for row in task_rows if row["mode"] == "bf16" and row["status"] == "PASS"
                      and row["peak_reserved_bytes"] <= 0.85 * row["capacity_bytes"]]
        baseline = next((row for row in candidates if row["batch"] == 32), None)
        if baseline is None:
            baseline = max(candidates, key=lambda row: row["samples_per_second"], default=None)
        results = [baseline] if baseline else []
        for workers in (2, 4):
            if baseline is None or stop_before - time.time() < 900:
                results.append({"num_workers": workers, "status": "SKIPPED_NO_BASELINE" if baseline is None
                                else "SKIPPED_BUDGET"})
                continue
            case = task_dir / f"workers_{workers}"
            results.append(benchmark_case(task, baseline["batch"], "bf16", case, hourly,
                                          stop_before, run / "hardware.csv", num_workers=workers))
        write_json(task_dir / "dataloader_sweep.json", results)


def benchmark(first_task, run, hourly, stop_epoch, large_batch_first=False, sweep_workers=False):
    stop_before = stop_epoch - BACKUP_RESERVE_SECONDS
    rows = {task: [] for task in (3, 7)}
    for task in rows:
        (run / f"task_{task}").mkdir()
    for task, batch, mode in benchmark_cases(first_task, large_batch_first):
        target = run / f"task_{task}"
        if not vram_allows(rows[task], batch, mode):
            result = {"status": "SKIPPED_VRAM"}
        elif stop_before - time.time() < 60:
            result = {"status": "SKIPPED_BUDGET"}
        else:
            case = target / f"batch_{batch}_{mode}"
            save_checkpoint = mode == "bf16" and not any(
                row.get("validation_checkpoint") for row in rows[task]
            )
            result = benchmark_case(
                task, batch, mode, case, hourly, stop_before, run / "hardware.csv",
                save_checkpoint=save_checkpoint,
            )
            if result.get("validation_checkpoint"):
                checkpoint = case / result["validation_checkpoint"]
                result["checkpoint_resume"] = verify_checkpoint_resume(case, checkpoint, stop_before)
        rows[task].append({"batch": batch, "mode": mode, **result})
        write_benchmark_reports(target, rows[task])
    if sweep_workers:
        dataloader_sweep(run, rows, hourly, stop_before)
    return 0 if all(any(row["status"] == "PASS" for row in task_rows) for task_rows in rows.values()) else 1


def compare_benchmarks(runs):
    groups = {}
    for run in runs:
        context = read_json(run / "benchmark_context.json")
        for task in (3, 7):
            rows = read_json(run / f"task_{task}" / "benchmark.json")
            for row in rows:
                if row["status"] != "PASS":
                    continue
                key = (task, row["batch"], row["mode"])
                groups.setdefault(key, []).append({
                    "gpu": context["gpu"],
                    "run": context["run"],
                    "samples_per_second": row["samples_per_second"],
                    "optimizer_steps_per_second": row["optimizer_steps_per_second"],
                    "estimated_hours_60000": row["estimated_hours_60000"],
                    "estimated_usd_60000": row["estimated_usd_60000"],
                    "equal_sample_cost": row["equal_sample_cost"],
                })
    return [
        {"task": task, "batch": batch, "mode": mode, "gpus": rows}
        for (task, batch, mode), rows in sorted(groups.items())
        if len({row["gpu"] for row in rows}) > 1
    ]


def download(repo, revision, prefix, target):
    from huggingface_hub import HfApi, hf_hub_download

    target.mkdir(mode=0o700, parents=True, exist_ok=False)
    index = read_json(Path(hf_hub_download(repo, f"{prefix}/SHA256SUMS.json", revision=revision)))
    if any(not name.startswith(prefix + "/") for name in index):
        raise RuntimeError("Manifest references an unrelated artifact")
    verify_remote(HfApi(), repo, revision, index, target)


def sample_hardware(path):
    columns = ("timestamp", "gpu_util_pct", "gpu_used_mib", "cpu_util_pct", "system_ram_used_kib")
    last = None
    with path.open("w", newline="", buffering=1) as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        while True:
            raw = subprocess.check_output([
                "nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits",
            ], text=True, timeout=5)
            gpu_util, gpu_used = (int(value) for value in raw.strip().split(","))
            ticks = [int(value) for value in Path("/proc/stat").read_text().splitlines()[0].split()[1:9]]
            total, idle = sum(ticks), ticks[3] + ticks[4]
            cpu_util = None
            if last and total > last[0]:
                cpu_util = 100 * (1 - (idle - last[1]) / (total - last[0]))
            last = total, idle
            memory = {line.split(":")[0]: int(line.split()[1]) for line in Path("/proc/meminfo").read_text().splitlines()}
            writer.writerow((time.time(), gpu_util, gpu_used, cpu_util, memory["MemTotal"] - memory["MemAvailable"]))
            time.sleep(2)


def hardware_summary(path, start, end):
    with path.open() as stream:
        rows = [r for r in csv.DictReader(stream) if start <= float(r["timestamp"]) <= end]
    return {
        "hardware_sample_count": len(rows),
        "mean_gpu_util_pct": statistics.mean(float(r["gpu_util_pct"]) for r in rows) if rows else None,
        "peak_nvidia_smi_used_mib": max((int(r["gpu_used_mib"]) for r in rows), default=None),
        "mean_cpu_util_pct": statistics.mean(float(r["cpu_util_pct"]) for r in rows if r["cpu_util_pct"])
        if any(r["cpu_util_pct"] for r in rows) else None,
        "peak_system_ram_used_kib": max((int(r["system_ram_used_kib"]) for r in rows), default=None),
    }


def finalize(repo, run, status):
    from huggingface_hub import HfApi

    api = HfApi()
    if read_json(run / "backup-repo.json") != {"repo": repo, "run": run.name}:
        raise RuntimeError("Backup repository was not created by this run")
    metadata = api.model_info(repo)
    if not metadata.private and repo not in PUBLIC_TRAINING_BACKUP_REPOS:
        raise RuntimeError("Backup repository must be private unless explicitly approved for public access")
    for checkpoint in sorted((run / "model/checkpoints").glob("[0-9]*")):
        if not checkpoint.is_dir():
            continue
        config = read_json(checkpoint / "pretrained_model/train_config.json")
        required_checkpoint(checkpoint, config["scheduler"] is not None)
        snapshot = stage_checkpoint(run, checkpoint, config["scheduler"] is not None)
        receipt = backup_checkpoint(repo, snapshot)
        if receipt is None or receipt["repo"] != repo or receipt["prefix"] != f"checkpoints/{checkpoint.name}":
            raise RuntimeError(f"Checkpoint {checkpoint.name} has no verified backup")
    for checkpoint in sorted(run.glob("task_*/batch_*/model/checkpoints/[0-9]*")):
        config = read_json(checkpoint / "pretrained_model/train_config.json")
        required_checkpoint(checkpoint, config["scheduler"] is not None)
        upload(api, repo, checkpoint, f"benchmark_checkpoints/{checkpoint.relative_to(run).as_posix()}")
    with tempfile.TemporaryDirectory(dir=ROOT) as temp:
        import shutil

        artifacts = Path(temp)
        candidates = (ROOT / "setup.log", *run.glob("*"), *run.glob("task_*/*"),
                      *run.glob("task_*/batch_*/*"), *run.glob("task_*/batch_*/resume/*"),
                      *run.glob("task_*/workers_*/*"))
        for file in candidates:
            if not file.is_file() or file.name not in {
                "setup.log", "worker.log", "hardware.csv", "benchmark.json", "amp_comparison.json",
                "matched_samples.json", "selection.json", "config.json", "steps.jsonl", "precision.json",
                "benchmark_context.json", "dataloader_sweep.json", "environment.json",
            }:
                continue
            relative = file.relative_to(run) if file.is_relative_to(run) else Path(file.name)
            target = artifacts / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(file, target)
        write_json(artifacts / "status.json", {"exit_status": status, "run": run.name})
        revision = upload(api, repo, artifacts, "logs")
    write_json(run / "verified.json", {"run": run.name, "repo": repo, "revision": revision})


def main():
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest="operation", required=True)
    fetch = commands.add_parser("dataset")
    fetch.add_argument("task", nargs="+", type=int, choices=(3, 7))
    for name in ("bench", "train"):
        command = commands.add_parser(name)
        command.add_argument("task", type=int, choices=(3, 7))
        command.add_argument("run", type=Path)
        command.add_argument("--hourly", type=float, required=True)
        command.add_argument("--backup-repo", required=True)
        if name == "train":
            command.add_argument("--batch", type=int, choices=(8, 16, 24, 32, 48, 64), required=True)
            command.add_argument("--resume-revision")
            command.add_argument("--step", type=int)
            command.add_argument("--mode", choices=tuple(PRECISION_MODES), default="bf16")
            command.add_argument("--workers", type=int, choices=range(9))
            command.add_argument("--prefetch", type=int, choices=range(1, 5))
        else:
            command.add_argument("--stop-epoch", type=float, required=True)
            command.add_argument("--gpu-id", required=True)
            command.add_argument("--large-batch-first", action="store_true")
            command.add_argument("--sweep-workers", action="store_true")
    child = commands.add_parser("child")
    child.add_argument("config", type=Path)
    child.add_argument("metrics", type=Path)
    child.add_argument("mode", choices=tuple(PRECISION_MODES))
    child.add_argument("--resume-output", type=Path)
    hardware = commands.add_parser("hardware")
    hardware.add_argument("file", type=Path)
    finale = commands.add_parser("finalize")
    finale.add_argument("repo")
    finale.add_argument("target", type=Path)
    finale.add_argument("status", type=int)
    downloader = commands.add_parser("download")
    downloader.add_argument("repo")
    downloader.add_argument("revision")
    downloader.add_argument("prefix")
    downloader.add_argument("target", type=Path)
    comparison = commands.add_parser("compare")
    comparison.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    if args.operation == "hardware":
        sample_hardware(args.file)
        return 0
    if args.operation == "finalize":
        finalize(args.repo, args.target, args.status)
        return 0
    if args.operation == "dataset":
        for task in args.task:
            fetch_dataset(task)
        return 0
    if args.operation == "download":
        download(args.repo, args.revision, args.prefix, args.target)
        return 0
    if args.operation == "compare":
        print(json.dumps(compare_benchmarks(args.runs), indent=2, allow_nan=False))
        return 0
    if args.operation == "child":
        return start_training(args.config, args.metrics, mode=args.mode, resume_output=args.resume_output)

    from huggingface_hub import HfApi

    namespace = "omx-workspace" if args.operation == "train" else r"[\w.-]+"
    if not re.fullmatch(rf"{namespace}/omx-act-cloud-[\w.-]+", args.backup_repo):
        raise ValueError("Use a new omx-act-cloud-* private repository")
    api = HfApi()
    target = args.run.resolve()
    api.create_repo(args.backup_repo, private=True, exist_ok=False)
    write_json(target / "backup-repo.json", {"repo": args.backup_repo, "run": target.name})
    if args.operation == "bench":
        if not math.isfinite(args.stop_epoch):
            raise ValueError("Benchmark requires a finite provider stop time")
        write_json(target / "benchmark_context.json", {
            "gpu": args.gpu_id, "run": target.name, "hourly_usd": args.hourly,
        })
        return benchmark(args.task, target, args.hourly, args.stop_epoch, args.large_batch_first, args.sweep_workers)
    config_path = target / "config.json"
    output = target / "model"
    config = configure(args.task, output, args.batch, benchmark=False, mode=args.mode)
    if args.workers is not None:
        config["num_workers"] = args.workers
    if args.prefetch is not None:
        config["prefetch_factor"] = args.prefetch
    if args.resume_revision:
        if not args.step or args.step % 5000 or not 0 < args.step < 60000:
            raise ValueError("Resume requires an intermediate 5,000-step checkpoint")
        source_repo, revision = args.resume_revision.split("@", 1)
        prefix = f"checkpoints/{args.step:06d}"
        restore = target / "restore"
        download(source_repo, revision, prefix, restore)
        checkpoint = restore / prefix
        required_checkpoint(checkpoint, config["scheduler"] is not None)
        config_path = checkpoint / "pretrained_model/train_config.json"
        original = read_json(config_path)
        if (original["dataset"]["repo_id"], original["dataset"]["revision"], original["batch_size"]) != (
            config["dataset"]["repo_id"], config["dataset"]["revision"], config["batch_size"],
        ):
            raise RuntimeError("Resume dataset or batch differs from the checkpoint")
        if original["optimizer"] != config["optimizer"] or original["scheduler"] != config["scheduler"]:
            raise RuntimeError("Optimizer or scheduler differs from the checkpoint")
        ignored_policy_keys = {"pretrained_path", "pretrained_revision"}
        checkpoint_policy = {k:v for k,v in original["policy"].items() if k not in ignored_policy_keys}
        training_policy = {k:v for k,v in config["policy"].items() if k not in ignored_policy_keys}
        if checkpoint_policy != training_policy:
            raise RuntimeError("ACT policy settings differ from the checkpoint")
        config["resume"] = True
    write_json(config_path, config)
    return start_training(config_path, target / "steps.jsonl", args.backup_repo, mode=args.mode)


if __name__ == "__main__":
    sys.exit(main())
