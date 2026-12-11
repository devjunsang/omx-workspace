"""Offline regression tests for spending, destructive actions and artifact guards."""
from argparse import Namespace
from decimal import Decimal
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
from types import ModuleType
import unittest
from unittest.mock import patch

import cloud
import worker


class SpendingTests(unittest.TestCase):
    def test_create_without_approval_never_calls_provider(self):
        with patch.object(cloud, "api") as api:
            with self.assertRaisesRegex(RuntimeError, "Explicit approval"):
                cloud.create(Namespace(approve=False, autopay_off=True))
            api.assert_not_called()

    def test_create_without_autopay_confirmation_never_calls_provider(self):
        with patch.object(cloud, "api") as api:
            with self.assertRaisesRegex(RuntimeError, "auto-pay OFF"):
                cloud.create(Namespace(approve=True, autopay_off=False))
            api.assert_not_called()

    def test_cost_guard(self):
        plan = {"estimated_running_usd": 0.53, "hourly_usd": 0.3512, "prepaid_balance_usd": 10,
                "gpu": {"availability": "LOW", "price": {"community": 0.34}}}
        cloud.check_budget(plan, Decimal("0.60"), "bench")
        with self.assertRaisesRegex(RuntimeError, "approved budget"):
            cloud.check_budget(plan, Decimal("5.01"), "bench")
        cloud.check_budget(plan, Decimal("5"), "bench")
        with self.assertRaisesRegex(RuntimeError, "below"):
            cloud.check_budget(plan, Decimal("0.60"), "bench", Decimal("6.50"))
        with self.assertRaisesRegex(RuntimeError, "no matching Community capacity"):
            cloud.check_budget({**plan, "gpu": {"availability": "NONE"}}, Decimal("0.60"), "bench")

    def test_create_sets_provider_deadline_and_never_restarts(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = Namespace(approve=True, autopay_off=True, minutes=90, max_usd=Decimal("0.60"),
                             purpose="bench", task=3, gpu="rtx-a6000", max_gpu_hourly=None)
            plan = {"estimated_running_usd": 0.53, "hourly_usd": 0.3511111111111111, "prepaid_balance_usd": 10,
                    "gpu": {"availability": "LOW", "price": {"community": 0.34}}}

            def provider(path, method="GET", body=None, query=None):
                if method == "POST":
                    self.assertEqual(body["stopAt"], "2099-01-01T00:00:00+00:00")
                    self.assertEqual(body["restarts"], {"policy": "NEVER", "terminateOnExit": False})
                    self.assertEqual(body["ports"], ["22/tcp"])
                    self.assertEqual(body["gpu"]["id"], "NVIDIA RTX A6000")
                    self.assertEqual(body["cloud"], "COMMUNITY")
                    self.assertEqual(body["env"], {"OMX_PLAN_NAME": body["name"]})
                    return {"id": "pod_test", "createdAt": body["stopAt"], "stopAt": body["stopAt"],
                            "cost": 0.34}
                return {"keys": ["public"]}

            with patch.multiple(cloud, STATE=Path(tmp)), patch.object(cloud, "api", side_effect=provider), \
                 patch.object(cloud, "active_pods", return_value=[]), patch.object(cloud, "quote_plan", return_value=plan), \
                 patch.object(cloud, "deadline", return_value="2099-01-01T00:00:00+00:00"), patch("builtins.print"):
                cloud.create(args)
            self.assertTrue((Path(tmp) / "pod_test.json").is_file())
            self.assertFalse(list(Path(tmp).glob("pending-*.json")))

    def test_higher_actual_rate_stops_created_pod(self):
        with tempfile.TemporaryDirectory() as tmp:
            args = Namespace(approve=True, autopay_off=True, minutes=90, max_usd=Decimal("0.60"),
                             purpose="bench", task=7, gpu=cloud.DEFAULT_GPU, max_gpu_hourly=None)
            plan = {"estimated_running_usd": 0.53, "hourly_usd": 0.3511111111111111, "prepaid_balance_usd": 10,
                    "gpu": {"availability": "LOW", "price": {"community": 0.34}}}
            pod = {"id": "pod_test", "createdAt": "2099-01-01T00:00:00Z",
                   "stopAt": "2099-01-01T00:00:00Z", "cost": 1.12}
            with patch.multiple(cloud, STATE=Path(tmp)), patch.object(cloud, "api", side_effect=[{"keys": ["public"]}, pod, {}]) as api, \
                 patch.object(cloud, "active_pods", return_value=[]), patch.object(cloud, "quote_plan", return_value=plan), \
                 patch.object(cloud, "deadline", return_value=pod["stopAt"]):
                with self.assertRaisesRegex(RuntimeError, "unexpected stop time or price"):
                    cloud.create(args)
            api.assert_called_with("/pods/pod_test/action", "POST", {"action": "stop"})

    def test_prior_allocations_count_against_both_cumulative_ceilings(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(cloud, "STATE", Path(tmp)):
            (Path(tmp) / "pod_bench.json").write_text(json.dumps({"purpose": "bench", "approved_usd": "4.20"}))
            (Path(tmp) / "pod_train.json").write_text(json.dumps({"purpose": "train", "approved_usd": "24.00"}))
            cloud.check_project_budget(Decimal("0.80"), "bench")
            with self.assertRaisesRegex(RuntimeError, "benchmark ceiling"):
                cloud.check_project_budget(Decimal("0.81"), "bench")
            with self.assertRaisesRegex(RuntimeError, "project ceiling"):
                cloud.check_project_budget(Decimal("1.81"), "train")

    def test_cleanup_rejects_wrong_run_without_delete(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(cloud, "api") as api:
            receipt = Path(tmp) / "verified.json"
            receipt.write_text(json.dumps({"run": "other", "revision": "a" * 40}))
            with self.assertRaisesRegex(RuntimeError, "does not match"):
                cloud.cleanup({"status": "EXITED", "id": "pod_test"}, {"name": "test"}, receipt)
            api.assert_not_called()


class ArtifactTests(unittest.TestCase):
    def test_task_configs_keep_inference_contract(self):
        for task, fps, episodes in ((3, 20, 60), (7, 15, 105)):
            task_data = worker.task_config(task)
            data, train = task_data["dataset_contract"], task_data["train"]
            self.assertEqual((data["codebase_version"], data["fps"], data["total_episodes"]), ("v3.0", fps, episodes))
            self.assertEqual(data["features"]["observation.state"]["names"], data["features"]["action"]["names"])
            self.assertEqual(len(train["policy"]["input_features"]), 5)
            self.assertEqual(train["policy"]["output_features"]["action"]["shape"], [12])
            self.assertEqual((train["steps"], train["save_freq"], train["log_freq"]), (60000, 5000, 100))
            self.assertEqual(train["optimizer"]["lr"], 1e-5)
            self.assertIsNone(train["policy"]["pretrained_path"])

    def test_manifest_rejects_symlink_and_missing_resume_state(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "file").write_text("checkpoint")
            self.assertEqual(worker.manifest(root), {"file": worker.sha256(root / "file")})
            (root / "alias").symlink_to("file")
            with self.assertRaisesRegex(RuntimeError, "symlink"):
                worker.manifest(root)
            with self.assertRaisesRegex(RuntimeError, "Incomplete checkpoint"):
                worker.required_checkpoint(root, scheduled=False)

    def test_checkpoint_queue_preserves_log_snapshot_and_retries_before_receipt(self):
        hub = ModuleType("huggingface_hub")
        hub.HfApi = object
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            checkpoint = run / "model/checkpoints/005000"
            checkpoint.mkdir(parents=True)
            (checkpoint / "weights").write_text("weights")
            (checkpoint / "training_state").mkdir()
            (checkpoint / "training_state/optimizer").write_text("optimizer")
            for name in ("worker.log", "hardware.csv", "environment.json", "precision.json"):
                (run / name).write_text("at 5000")
            with patch.object(worker, "required_checkpoint"):
                snapshot = worker.stage_checkpoint(run, checkpoint, False)
                (run / "worker.log").write_text("at 6000")
                self.assertEqual(worker.stage_checkpoint(run, checkpoint, False), snapshot)
            self.assertEqual((snapshot / "training.log").read_text(), "at 5000")
            self.assertEqual((snapshot / "training_state/optimizer").read_text(), "optimizer")
            repo = "omx-workspace/omx-act-cloud-test"
            receipt = snapshot.with_suffix(".verified.json")
            with patch.dict("sys.modules", {"huggingface_hub": hub}), patch.object(
                worker, "upload", side_effect=RuntimeError("private request details"),
            ) as failed, patch.object(worker.time, "sleep"), patch("builtins.print") as log:
                self.assertIsNone(worker.backup_checkpoint(repo, snapshot))
                self.assertEqual(failed.call_count, 3)
                self.assertNotIn("private request details", str(log.call_args_list))
            self.assertFalse(receipt.exists())
            self.assertTrue(snapshot.is_dir())
            self.assertTrue(checkpoint.is_dir())
            with patch.dict("sys.modules", {"huggingface_hub": hub}), patch.object(
                worker, "upload", return_value="verified-commit",
            ) as uploaded, patch("builtins.print"):
                result = worker.backup_checkpoint(repo, snapshot)
                self.assertEqual(result, worker.backup_checkpoint(repo, snapshot))
                uploaded.assert_called_once()
            self.assertEqual(result, {"repo": repo, "prefix": "checkpoints/005000", "revision": "verified-commit"})


class BenchmarkTests(unittest.TestCase):
    def test_priority_pairs_cover_both_modes_and_tasks_before_optional_batches(self):
        cases = list(worker.benchmark_cases(3))
        self.assertEqual(cases[:6], [
            (3, 16, "bf16"), (3, 16, "fp32_tf32_on"), (3, 16, "fp32_tf32_off"),
            (7, 16, "bf16"), (7, 16, "fp32_tf32_on"), (7, 16, "fp32_tf32_off"),
        ])
        self.assertEqual(len(cases), 36)
        self.assertIn((3, 48, "fp32_tf32_on"), cases)
        self.assertIn((7, 64, "fp32_tf32_off"), cases)
        large_first = list(worker.benchmark_cases(7, large_batch_first=True))
        self.assertEqual([row[1] for row in large_first[:18:6]], [32, 48, 64])

    def test_vram_cutoff_applies_to_larger_batches_in_same_mode(self):
        rows = [{"batch": 16, "mode": "fp32_tf32_on", "status": "OOM"}]
        self.assertFalse(worker.vram_allows(rows, 32, "fp32_tf32_on"))
        self.assertTrue(worker.vram_allows(rows, 8, "fp32_tf32_on"))
        self.assertTrue(worker.vram_allows(rows, 32, "bf16"))
        self.assertTrue(worker.vram_allows(rows, 32, "fp32_tf32_off"))
        self.assertFalse(worker.vram_allows(rows, 48, "bf16"))
        rows.append({"batch": 32, "mode": "bf16", "status": "PASS", "capacity_bytes": 24, "peak_reserved_bytes": 13})
        self.assertTrue(worker.vram_allows(rows, 48, "bf16"))
        self.assertFalse(worker.vram_allows(rows, 64, "bf16"))

    def test_budget_stops_new_cases_with_backup_time_remaining(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            with patch.object(worker.time, "time", return_value=1000), patch.object(worker, "benchmark_case") as case:
                result = worker.benchmark(3, run, 0.3511, 1650)
            self.assertEqual(result, 1)
            case.assert_not_called()
            self.assertEqual(worker.read_json(run / "task_3/amp_comparison.json")["16"]["fp32_tf32_on"]["status"],
                             "SKIPPED_BUDGET")

    def test_fp32_and_bf16_configs_only_change_amp_between_modes(self):
        with patch.object(worker, "validate_dataset"):
            on = worker.configure(3, Path("/tmp/model"), 16, True, "bf16")
            off = worker.configure(3, Path("/tmp/model"), 16, True, "fp32_tf32_on")
        self.assertTrue(on["policy"].pop("use_amp"))
        self.assertFalse(off["policy"].pop("use_amp"))
        self.assertEqual(on, off)

    def test_case_cost_and_speed_exclude_warmup_and_keep_precision(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            hardware = root / "hardware.csv"
            hardware.write_text("timestamp,gpu_util_pct,gpu_used_mib,cpu_util_pct,system_ram_used_kib\n")

            def child(command, **kwargs):
                metrics = Path(command[-2])
                rows = [
                    {"timestamp": i, "seconds_per_step": 99 if i < 10 else 2,
                     "finite": True, "loss": 1.5, "gradient_norm": 2.5,
                     "nan_detected": False, "inf_detected": False,
                     "allocated_bytes": 12, "reserved_bytes": 14, "capacity_bytes": 24,
                     "peak_allocated_bytes": 13, "peak_reserved_bytes": 15,
                     "dataloading_seconds": 0.5, "video_decode_seconds": 0.3,
                     "video_decode_calls": 64, "optimizer_update_seconds": 1.5}
                    for i in range(100)
                ]
                metrics.write_text("".join(json.dumps(row) + "\n" for row in rows))
                worker.write_json(metrics.with_name("precision.json"), {"cuda_matmul_allow_tf32": True})
                return subprocess.CompletedProcess(command, 0)

            with patch.object(worker, "validate_dataset"), patch.object(worker.subprocess, "run", side_effect=child):
                row = worker.benchmark_case(3, 16, "fp32_tf32_on", root / "case", 0.36, time.time() + 180, hardware)
            self.assertEqual((row["status"], row["seconds_per_step"], row["samples_per_second"]), ("PASS", 2, 8))
            self.assertAlmostEqual(row["estimated_usd_per_million_samples"], 12.5)
            self.assertEqual(row["optimizer_steps_per_second"], 0.5)
            self.assertEqual(row["total_samples"], 1600)
            self.assertEqual(row["matched_samples"]["optimizer_steps"], 48)
            self.assertEqual(row["equal_sample_cost"]["optimizer_steps"], 60000)
            self.assertAlmostEqual(row["equal_sample_cost"]["estimated_usd"], 12)
            self.assertAlmostEqual(row["mean_video_decode_seconds"], 0.3)
            self.assertTrue(row["precision"]["cuda_matmul_allow_tf32"])

    def test_gpu_comparison_only_pairs_same_task_batch_and_precision(self):
        with tempfile.TemporaryDirectory() as tmp:
            runs = []
            for gpu, throughput in (("RTX 4090", 120), ("RTX A6000", 100)):
                root = Path(tmp) / gpu
                root.mkdir()
                runs.append(root)
                worker.write_json(root / "benchmark_context.json", {"gpu": gpu, "run": gpu})
                for task in (3, 7):
                    folder = root / f"task_{task}"
                    folder.mkdir()
                    batch = 16 if task == 3 or gpu == "RTX 4090" else 32
                    worker.write_json(folder / "benchmark.json", [{
                        "status": "PASS", "batch": batch, "mode": "fp32_tf32_off",
                        "samples_per_second": throughput, "optimizer_steps_per_second": throughput / batch,
                        "estimated_hours_60000": 1.5, "estimated_usd_60000": 0.5,
                        "equal_sample_cost": {"samples": 960000, "estimated_usd": 0.5},
                    }])
            report = worker.compare_benchmarks(runs)
            self.assertEqual([(row["task"], row["batch"], row["mode"]) for row in report],
                             [(3, 16, "fp32_tf32_off")])
            self.assertEqual([row["samples_per_second"] for row in report[0]["gpus"]], [120, 100])

    def test_detached_job_finishes_after_launcher_exits_and_preserves_failed_backup(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shutil.copyfile(worker.ROOT / "job.sh", root / "job.sh")
            interpreter = root / "venv/bin/python"
            interpreter.parent.mkdir(parents=True)
            interpreter.write_text(
                '#!/bin/bash\ncase "$2" in\n'
                'hardware) sleep 0.1 ;;\nbench) sleep 0.2 ;;\n'
                'finalize) echo simulated_upload_failure; exit 1 ;;\nesac\n'
            )
            interpreter.chmod(0o700)
            smi = root / "nvidia-smi"
            smi.write_text("#!/bin/bash\nexit 0\n")
            smi.chmod(0o700)
            name = "omx-act-bench-task3-0123456789ab"
            env = {**os.environ, "PATH": str(root) + os.pathsep + os.environ["PATH"],
                   "HF_TOKEN_PATH": str(root / "test-token")}
            subprocess.run(["bash", str(root / "job.sh"), name, "bench", "3", "--backup-repo", "mock"],
                           env=env, check=True, timeout=3)
            result = root / "runs" / name
            deadline = time.monotonic() + 3
            while not (result / "exit-status").is_file() and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual((result / "exit-status").read_text().strip(), "1")
            self.assertIn("simulated_upload_failure", (result / "finalize.log").read_text())
            self.assertFalse((result / "verified.json").exists())


if __name__ == "__main__":
    unittest.main()
