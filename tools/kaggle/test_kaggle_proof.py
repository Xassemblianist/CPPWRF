#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline staging, streaming and result-collection fixtures for kaggle_proof.sh."""

from collections import Counter
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest
from unittest.mock import patch

import kaggle_proof as proof
import kg_proof_body as body


class ProofFixture(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.out = self.root / "out"

    def archive_bytes(self):
        stream = io.BytesIO()
        with tarfile.open(fileobj=stream, mode="w") as archive:
            for name, payload in (("./wrf_runs/reference", b"checked data"), ("unused", b"other data")):
                member = tarfile.TarInfo(name)
                member.size = len(payload)
                archive.addfile(member, io.BytesIO(payload))
        return stream.getvalue()

    def test_checked_split_archive_and_filtered_overlay(self):
        assets = self.root / "assets"
        assets.mkdir()
        raw = self.archive_bytes()
        parts = [raw[:731], raw[731:]]
        spec = {"name": proof.OVERLAY, "bytes": len(raw), "exact": True, "sha256": hashlib.sha256(raw).hexdigest(),
                "assets": [], "members": ["wrf_runs/reference"], "disk": len(raw)}
        for i, payload in enumerate(parts):
            name = f"{proof.OVERLAY}.part{i:03d}"
            (assets / name).write_bytes(payload)
            spec["assets"].append([name, hashlib.sha256(payload).hexdigest()])
        job = {"data_url": assets.as_uri(), "asset_limit": proof.ASSET_LIMIT}
        dest = self.root / "data"
        dest.mkdir()
        body.fetch_tar(job, spec, self.root, dest, self.root / "data.log")
        self.assertEqual((dest / "wrf_runs/reference").read_bytes(), b"checked data")
        self.assertFalse((dest / "unused").exists())
        self.assertFalse((self.root / "current.part").exists())
        body.fetch_tar(job, dict(spec, members=[]), self.root, dest, self.root / "data.log")
        self.assertEqual((dest / "unused").read_bytes(), b"other data")
        with self.assertRaisesRegex(RuntimeError, "aggregate size or SHA256"):
            body.fetch_tar(job, dict(spec, sha256="a" * 64), self.root, dest, self.root / "data.log")
        (assets / spec["assets"][1][0]).write_bytes(b"wrong checksum")
        with patch.object(body.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "DATA_FAILED.*SHA256"):
                body.fetch_tar(job, spec, self.root, dest, self.root / "data.log")

    def launcher(self, *args):
        fake = self.root / "bin"
        fake.mkdir(exist_ok=True)
        trap = fake / "kaggle"
        trap.write_text(f"#!/bin/sh\ntouch '{fake / 'called'}'\nexit 99\n")
        trap.chmod(0o755)
        env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}")
        result = subprocess.run([str(proof.HERE / "kaggle_proof.sh"), *args, "--out", str(self.out)],
                                text=True, capture_output=True, env=env)
        self.assertFalse((fake / "called").exists())
        return result

    def dry_run(self, *extra):
        case_dir = self.root / "cases"
        case_dir.mkdir()
        cases = {"dp": "real_p1t2_r8_fp64_cuda_1h", "id": "real_p1_fp32_cuda_id"}
        for mode, name in cases.items():
            (case_dir / f"{mode}_cases.txt").write_text(name + "\n")
        names = {"p1t2_data.tar", "v05_suite_refs.tar", "fp32id_data.tar", "suite_data.tar", "ideal_data.tar",
                 "port_b03_data.tar"}
        # The CTest batch fetches every tar that the candidate's ctest_data.txt lists.
        names |= set(proof.lines(proof.REPO / "tests/verify/ctest_data.txt"))
        sizes = {name: 10240 for name in names}
        sizes.update({"v05_suite_refs.tar": 10 * 2**20, "fp32id_data.tar": 10 * 2**20})
        digest = "a" * 64
        (self.root / "TARS.txt").write_text("".join(f"{name} {sizes[name]} {digest} 1\n" for name in sorted(names)))
        (self.root / "SHA256SUMS").write_text("".join(f"{digest}  {name}.part000\n" for name in sorted(names)))
        (self.root / "INDEX.tsv").write_text("")
        v3 = self.root / "data-v3"  # the later data release: nothing of this plan comes from it
        v3.mkdir()
        for name in ("TARS.txt", "SHA256SUMS", "INDEX.tsv"):
            (v3 / name).write_text("")
        result = self.launcher("--rev", "HEAD", "--dry-run", "--shards", "1", "--owner", "fixture", "--cases-dir",
                               str(case_dir), "--metadata-dir", str(self.root), "--disk-gib", "0.015",
                               *(extra or ("--ctest-tests", "dp=20,id=20")))
        self.assertEqual(result.returncode, 0, result.stderr)
        plan = json.loads((self.out / "plan.json").read_text())
        metadata = json.loads((self.out / "kernel-01/kernel-metadata.json").read_text())
        self.assertEqual(metadata["machine_shape"], "NvidiaTeslaT4")
        self.assertTrue(metadata["is_private"] and metadata["enable_internet"])
        self.assertIn(plan["commit"][:10], metadata["id"])
        self.assertEqual(len(plan["shards"]), len(plan["modes"]) if plan["ctest"] else 1)
        self.assertFalse((self.out / "kernel-02/run.py").exists())
        self.assertEqual(plan["bundle"]["src.tgz.dat"], proof.file_digest(self.out / "dataset/src.tgz.dat"))
        program = self.out / "kernel-01/run.py"
        compile(program.read_text(), str(program), "exec")
        return plan

    def push(self, plan, number):
        """What upload() records for a successful push: the kernel version and the push's nonce."""
        nonce = os.urandom(16).hex()
        proof.write_json(self.out / f"submitted-{number:02d}.json", {"version": 1, "nonce": nonce})
        return nonce

    def artifact(self, plan, number, outcome="PASS", *, stale=False, nonce=None, manifest=None, code=None,
                 ctest=None):
        work = self.root / f"logs-{number}"
        work.mkdir(exist_ok=True)
        shard = plan["shards"][number - 1]
        for batch in shard["batches"]:
            for lane in batch["lanes"]:
                for case in lane:
                    mode, name, kind = (case[k] for k in ("mode", "name", "kind"))
                    logfile = work / "suite" / mode / f"{name}.log"
                    logfile.parent.mkdir(parents=True, exist_ok=True)
                    if mode == "id" and outcome == "FAIL":
                        logfile.write_text(f"FAIL  {name}  comparator failure\n\nexit 1\n")
                        failed = work / "failed" / mode / name / "run.failed.log"
                        failed.parent.mkdir(parents=True, exist_ok=True)
                        failed.write_text("failed diagnostics\n")
                    else:
                        logfile.write_text(f"PASS  {name}  compared  [{kind}]  (1 s)\n"
                                           f"{proof.split_line(Counter({kind: 1}))}\n"
                                           "SUITE PASS 1 FAIL 0 SKIP 0\n\nexit 0\n")
        if number == 1:
            for mode in proof.BUILDS:
                (work / f"ctest-b-{mode}.log").write_text(
                    (ctest or {}).get(mode, "100% tests passed, 0 tests failed out of 20\n\nexit 0\n"))
            (work / "glibc-math.log").write_text("glibc_math_proof_cuda: identical\n\nexit 0\n")
        if nonce is None:
            nonce = self.push(plan, number)
        shard = plan["shards"][number - 1]
        proof.write_json(work / "done.json", {
            "id": "old" if stale else plan["id"], "shard": number,
            "exit": int(outcome != "PASS") if code is None else code, "nonce": nonce,
            "manifest": manifest or hashlib.sha256(proof.shard_manifest(plan, shard)).hexdigest()})
        result = self.out / f"shard-{number:02d}" / proof.RESULTS
        result.parent.mkdir(exist_ok=True)
        with tarfile.open(result, "w:gz") as archive:
            for path in work.iterdir():
                archive.add(path, arcname=path.name)

    def test_dry_run_and_collector(self):
        plan = self.dry_run()
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SHARD 01 MISSING", result.stdout)
        self.assertIn("SUITE PASS 0 FAIL 0 SKIP 0\nMISSING 1", result.stdout)
        self.artifact(plan, 1, stale=True)
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SHARD 01 MISSING", result.stdout)
        self.artifact(plan, 1)
        (self.out / "status-02.log").write_text('fixture/kernel/1 has status "KernelWorkerStatus.RUNNING"\n')
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SHARD 01 PASS", result.stdout)
        self.assertIn("SHARD 02 MISSING", result.stdout)
        self.assertIn('shard 02 Kaggle status: fixture/kernel/1 has status "KernelWorkerStatus.RUNNING"', result.stdout)
        self.artifact(plan, 2)
        # the fixture's case lists hold one case of each build: the rest of the candidate's cases are not run, so
        # the run is no release proof (REV181 H4)
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 3, result.stdout + result.stderr)
        self.assertNotIn("KAGGLE PROOF PASS", result.stdout)
        self.assertIn("KAGGLE PROOF PARTIAL", result.stdout)
        self.assertRegex(result.stdout, r"NOT RUN \d+ cuda_dp cases of the candidate that dp_cases.txt leaves out: ")
        self.assertRegex(result.stdout, r"NOT RUN \d+ cuda_sp_id cases of the candidate that id_cases.txt leaves out")
        self.assertGreater(len(plan["omitted"]["dp"]), 600)
        self.assertNotIn("real_p1t2_r8_fp64_cuda_1h", plan["omitted"]["dp"])
        # the same plan with complete lists (nothing omitted) passes
        whole = dict(plan, omitted={})
        proof.write_json(self.out / "plan.json", whole)
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("KAGGLE PROOF PASS", result.stdout)
        self.assertIn("SPLIT PASS vs WRF at tolerance 0: 1;", result.stdout)
        # The deprecated fast FP32 build is stated as not run, without making the proof partial.
        self.assertIn("NOT RUN suite_fast and ctest b-fast: fast FP32 CUDA build (deprecated", result.stdout)
        self.assertEqual(result.stdout.count("NOT RUN"), 1)
        # a plan written without the case-list check is not a release proof either
        proof.write_json(self.out / "plan.json", {k: v for k, v in plan.items() if k != "omitted"})
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 3, result.stdout + result.stderr)
        self.assertIn("NOT CHECKED the case lists against the candidate's suite", result.stdout)
        proof.write_json(self.out / "plan.json", whole)
        id_shard = next(s["number"] for s in plan["shards"]
                        if any(c["mode"] == "id" for b in s["batches"] for lane in b["lanes"] for c in lane))
        self.artifact(plan, id_shard, "FAIL")
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SUITE PASS 0 FAIL 1 SKIP 0", result.stdout)
        self.assertIn(f"failed log shard-{id_shard:02d}/logs/failed/id/real_p1_fp32_cuda_id/run.failed.log", result.stdout)

    def test_h1_reduced_run_is_partial(self):
        plan = self.dry_run("--modes", "dp", "--no-ctest")
        self.assertEqual(plan["modes"], ["dp"])
        for shard in plan["shards"]:
            self.artifact(plan, shard["number"])
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 3, result.stdout + result.stderr)
        self.assertNotIn("KAGGLE PROOF PASS", result.stdout)
        self.assertIn("KAGGLE PROOF PARTIAL", result.stdout)
        self.assertIn("NOT RUN suite_id: FP32 identity CUDA build (left out by --modes)", result.stdout)
        self.assertIn("NOT RUN ctest b-dp, b-id and the glibc math proof (--no-ctest)", result.stdout)
        self.assertIn("NOT RUN suite_fast and ctest b-fast", result.stdout)

    def test_h2_ctest_skips_and_count(self):
        skipped = ("10/20 Test #10: test_wrf_readers .................***Skipped   0.01 sec\n"
                   "100% tests passed, 0 tests failed out of 20\n\nThe following tests did not run:\n"
                   "\t 10 - test_wrf_readers (Skipped)\n\nexit 0\n")
        ok, lines = proof.read_ctest(skipped, 20, {})
        self.assertFalse(ok)
        self.assertIn("FAIL Skipped test_wrf_readers (not on the CTest skip allowlist)", lines)
        ok, lines = proof.read_ctest(skipped, 20, {"test_wrf_readers": "no wrf_run in the public data"})
        self.assertTrue(ok, lines)
        self.assertIn("allowed Skipped test_wrf_readers: no wrf_run in the public data", lines)
        disabled = ("3/20 Test  #3: old_test .........***Not Run (Disabled)   0.00 sec\n"
                    "100% tests passed, 0 tests failed out of 20\n\nexit 0\n")
        self.assertFalse(proof.read_ctest(disabled, 20, {})[0])
        ok, lines = proof.read_ctest("100% tests passed, 0 tests failed out of 19\n\nexit 0\n", 20, {})
        self.assertFalse(ok)
        self.assertIn("FAIL 19 tests registered, the plan expects 20", lines)
        self.assertTrue(proof.read_ctest("100% tests passed, 0 tests failed out of 20\n\nexit 0\n", 20, {})[0])
        # Through the collector: a skip in the CTest batch fails shard 1 and the proof.
        plan = self.dry_run()
        self.assertEqual(plan["ctest_tests"], {"dp": 20, "id": 20})
        # (test_wrf_readers itself is on the default allowlist: a test that is not.)
        self.artifact(plan, 1, ctest={"dp": skipped.replace("test_wrf_readers", "test_unlisted")})
        self.artifact(plan, 2)
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SHARD 01 FAIL", result.stdout)
        self.assertIn("ctest b-dp: FAIL Skipped test_unlisted", result.stdout)
        self.assertIn("KAGGLE PROOF FAIL", result.stdout)
        # The allowlist and the counts are part of the plan, so a different list is a different plan.
        allow = self.root / "allow.txt"
        allow.write_text("test_wrf_readers\n")
        result = self.launcher("--rev", "HEAD", "--plan", "--metadata-dir", str(self.root), "--cases-dir",
                               str(self.root / "cases"), "--ctest-skip-allow", str(allow), "--ctest-tests", "dp=20,id=20")
        self.assertEqual(result.returncode, 2)
        self.assertIn("needs one 'name reason' line", result.stderr)
        result = self.launcher("--rev", "HEAD", "--plan", "--metadata-dir", str(self.root), "--cases-dir",
                               str(self.root / "cases"), "--ctest-tests", "dp=20")
        self.assertEqual(result.returncode, 2)
        self.assertIn("CTest counts for dp,id are required", result.stderr)

    def test_h3_artifact_of_an_earlier_push(self):
        plan = self.dry_run()
        proof.write_json(self.out / "plan.json", dict(plan, omitted={}))  # as with complete case lists
        old = self.push(plan, 1)
        self.artifact(plan, 1, nonce=old)
        self.artifact(plan, 2)
        self.assertEqual(self.launcher("collect", "--local").returncode, 0)
        # The same plan is pushed again: until its artifact arrives, the old one is not evidence for it.
        self.push(plan, 1)
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SHARD 01 MISSING", result.stdout)
        self.assertIn("receipt of an earlier push, not the latest submission", result.stdout)
        # No push record at all: nothing to compare the receipt with.
        (self.out / "submitted-01.json").unlink()
        result = self.launcher("collect", "--local")
        self.assertIn("no push record", result.stdout)
        # upload() discards the previous artifact and pushes a program with a fresh nonce.
        proof.write_json(self.out / "submitted-01.json", {"version": 1, "nonce": old})
        responses = iter(["ready", "ready", "Kernel version 7 successfully pushed"])
        with patch.object(proof, "kaggle", side_effect=lambda *a, **k: subprocess.CompletedProcess(a, 0, next(responses))):
            self.assertEqual(proof.upload(self.out, plan, "fixture", "fixture/ds", {1}), {1})
        self.assertFalse((self.out / "shard-01" / proof.RESULTS).exists())
        pushed = json.loads((self.out / "submitted-01.json").read_text())
        self.assertEqual(pushed["version"], 7)
        self.assertNotEqual(pushed["nonce"], old)
        self.assertIn(repr(pushed["nonce"]), (self.out / "kernel-01/run.py").read_text())

    def run_kernel(self, plan, number, dataset):
        """Run the generated kernel program with /kaggle/input and /kaggle/working under the fixture root."""
        working = self.root / "working"
        working.mkdir(exist_ok=True)
        program = proof.kernel_program(plan, number, "nonce-1")
        program = program.replace('"/kaggle/input"', repr(str(dataset))).replace('"/kaggle/working"', repr(str(working)))
        result = subprocess.run([sys.executable, "-c", program], text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        with tarfile.open(working / proof.RESULTS) as archive:
            names = archive.getnames()
            receipt = json.load(archive.extractfile("done.json"))
        return receipt, names, working

    def test_h4_kernel_runs_only_the_planned_manifest(self):
        plan = self.dry_run()
        dataset = self.out / "dataset"
        # A fake worker body: one big log, to see that packaging leaves no second copy in /kaggle/working.
        (dataset / proof.BODY).write_text("import sys, pathlib\n"
                                          "(pathlib.Path(sys.argv[2]) / 'suite').mkdir()\n"
                                          "(pathlib.Path(sys.argv[2]) / 'suite/case.log').write_text('x' * 4096)\n")
        plan["bundle"][proof.BODY] = proof.file_digest(dataset / proof.BODY)
        (dataset / "shard-01.json").write_bytes(proof.shard_manifest(plan, plan["shards"][0]))
        receipt, names, working = self.run_kernel(plan, 1, dataset)
        self.assertEqual(receipt["exit"], 0)
        self.assertEqual(receipt["nonce"], "nonce-1")
        self.assertEqual(receipt["manifest"], hashlib.sha256(proof.shard_manifest(plan, plan["shards"][0])).hexdigest())
        self.assertIn("suite/case.log", names)
        self.assertEqual(sorted(p.name for p in working.iterdir()), [proof.RESULTS])
        # A staged manifest with the right plan ID, but another source archive with a matching digest: refused.
        tampered = json.loads((dataset / "shard-01.json").read_text())
        (dataset / "src.tgz.dat").write_bytes(b"other sources")
        tampered["bundle"]["src.tgz.dat"] = proof.file_digest(dataset / "src.tgz.dat")
        proof.write_json(dataset / "shard-01.json", tampered)
        receipt, names, _ = self.run_kernel(plan, 1, dataset)
        self.assertEqual(receipt["exit"], 2)
        self.assertIn("setup.log", names)
        # And the collector refuses a receipt that names another manifest.
        self.artifact(plan, 1, manifest="b" * 64)
        result = self.launcher("collect", "--local")
        self.assertIn("receipt for a shard manifest other than the planned one", result.stdout)
        self.assertIn("SHARD 01 MISSING", result.stdout)

    def test_m7_deadline(self):
        result = self.launcher("--rev", "HEAD", "--plan", "--metadata-dir", str(self.root), "--limit-hours", "0.0001")
        self.assertEqual(result.returncode, 2)
        self.assertIn("--limit-hours must be at least", result.stderr)
        plan = self.dry_run()
        self.assertGreaterEqual(plan["limit"], proof.MIN_LIMIT)
        self.assertIn(f'int(job["limit"]) < {proof.MIN_LIMIT}', proof.kernel_program(plan, 1, "n"))
        self.artifact(plan, 1, code=124)
        self.artifact(plan, 2)
        result = self.launcher("collect", "--local")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SHARD 01 FAIL exit 124: worker deadline (--limit-hours) reached", result.stdout)

    def test_m8_log_caps(self):
        output = io.BytesIO()
        dropped = body.copy_capped(io.BufferedReader(io.BytesIO(b"h" * 100 + b"m" * 1000 + b"t" * 50)), output,
                                   head=100, tail=50)
        self.assertEqual(dropped, 1000)
        text = output.getvalue()
        self.assertTrue(text.startswith(b"h" * 100 + b"\n[... 1000 bytes of output left out"))
        self.assertTrue(text.endswith(b"t" * 50))
        log = self.root / "big.log"
        with (patch.object(body, "LOG_HEAD", 1000), patch.object(body, "LOG_TAIL", 200),
              patch.object(body, "LOGGED", [0])):
            rc = body.log_command([sys.executable, "-c", "print('a' * 100000); print('LAST LINE')"], log)
            self.assertEqual(body.LOGGED[0], 1000)
        self.assertEqual(rc, 0)
        self.assertLess(log.stat().st_size, 1400)
        self.assertTrue(log.read_text().endswith("LAST LINE\n\nexit 0\n"))
        # Past the global budget only the tail of each log is kept.
        with patch.object(body, "LOGGED", [body.LOG_BUDGET]):
            body.log_command([sys.executable, "-c", "print('b' * (6 * 2**20))"], log)
        self.assertLess(log.stat().st_size, body.LOG_TAIL + 200)

    def test_m5_m6_disk_guard_and_cleanup(self):
        work = self.root / "work"
        work.mkdir()
        guard = body.DiskGuard()
        writer = ("import time, pathlib\n"
                  "with open(pathlib.Path(__import__('sys').argv[1]) / 'grow.bin', 'wb') as f:\n"
                  "    for _ in range(400):\n"
                  "        f.write(b'x' * 2**20); f.flush(); time.sleep(0.01)\n")
        with patch.object(body, "GUARD", guard):
            guard.start(work, 8 * 2**20, interval=0.05)
            try:
                started = time.monotonic()
                rc = body.log_command([sys.executable, "-c", writer, str(work)], self.root / "grow.log")
            finally:
                guard.close()
            self.assertNotEqual(rc, 0)
            self.assertLess(time.monotonic() - started, 3)
            self.assertLess((work / "grow.bin").stat().st_size, 100 * 2**20)
            # A writer below a shell (make below cmake, cppwrf below the suite) is killed too: its open pipe would
            # otherwise hold the log copy until it finished.
            (work / "grow.bin").unlink()
            guard.start(work, 8 * 2**20, interval=0.05)
            try:
                started = time.monotonic()
                rc = body.log_command(["sh", "-c", f"{sys.executable} -c \"$0\" {work}; echo after", writer],
                                      self.root / "grow.log")
            finally:
                guard.close()
            self.assertNotEqual(rc, 0)
            self.assertLess(time.monotonic() - started, 3)
            self.assertLess((work / "grow.bin").stat().st_size, 100 * 2**20)
            with self.assertRaisesRegex(RuntimeError, "SCRATCH_BUDGET_EXCEEDED before case"):
                guard.check("before case")
            with self.assertRaisesRegex(RuntimeError, "SCRATCH_BUDGET_EXCEEDED"):
                body.run_lane([{"name": "next", "mode": "dp"}], "GPU-0", self.root, work, self.root, {})
        # A case directory that cannot be removed stops the shard instead of eating the next case's room.
        stuck = work / "stuck"
        (stuck / "inner").mkdir(parents=True)
        (stuck / "inner" / "file").write_bytes(b"x")
        (stuck / "inner").chmod(0o555)
        self.addCleanup((stuck / "inner").chmod, 0o755)
        if os.geteuid() != 0:
            with self.assertRaisesRegex(RuntimeError, "CLEANUP_FAILED case dp x"):
                body.remove_tree(stuck, "case dp x")
        body.remove_tree(work / "absent", "nothing")

    def test_m5_m6_worker_budgets_builds_and_part(self):
        self.out.mkdir()
        job = {"commit": "0" * 40, "reserve": 3, "asset_limit": 7, "build_disk": 11, "session_disk": 1000,
               "shard": {"number": 1, "batches": [], "disk": 5}}
        job_path = self.root / "shard-01.json"
        proof.write_json(job_path, job)
        with (patch.object(body, "measured_scratch", side_effect=RuntimeError("stop")) as measured,
              self.assertRaisesRegex(RuntimeError, "stop")):
            body.main(job_path, self.out)
        self.assertEqual(measured.call_args.args[1], 5 + 3 + 11 + 7)
        # The planner refuses a session that cannot hold builds, data, reserve and a download part.
        result = self.launcher("--rev", "HEAD", "--plan", "--metadata-dir", str(self.root), "--disk-gib", "53",
                               "--reserve-gib", "12")
        self.assertEqual(result.returncode, 2)
        self.assertIn("GiB download part exceed --session-disk-gib", result.stderr)

    def test_incomplete_pass_evidence(self):
        case = {"name": "test", "kind": proof.KINDS[0]}
        result, _ = proof.read_case("PASS test [vs WRF tol 0]  (1 s)\nexit 0\n", case)
        self.assertEqual(result, "FAIL")
        result, _ = proof.read_case("PASS different_case [vs WRF tol 0]  (1 s)\nexit 0\n", case)
        self.assertIsNone(result)

    def test_scratch_probe_fails_fast(self):
        self.out.mkdir()
        good, locked = self.root / "good", self.root / "locked"
        good.mkdir()
        locked.mkdir()
        locked.chmod(0o555)
        self.addCleanup(locked.chmod, 0o755)
        self.assertIsNone(body.probe_scratch(good, 2**20 + 3))
        self.assertEqual(list(good.iterdir()), [])
        self.assertRegex(body.probe_scratch(locked), "EACCES|EROFS")
        with patch.object(body, "SCRATCH_PATHS", (str(self.root / "missing"), str(locked))):
            with self.assertRaisesRegex(RuntimeError, "SCRATCH_NOT_WRITABLE"):
                body.measured_scratch(self.out, 0)
        with patch.object(body, "SCRATCH_PATHS", (str(locked), str(good))):
            self.assertEqual(body.measured_scratch(self.out, 2**20), good)
            with self.assertRaisesRegex(RuntimeError, "the session allows 0.50 GiB"):
                body.measured_scratch(self.out, 2**30, budget=2**29)
        self.assertIn(f"probe {locked}: E", (self.out / "disk.txt").read_text())
        with self.assertRaisesRegex(RuntimeError, "SCRATCH_NOT_WRITABLE .* before batch 1"):
            body.require_writable(locked, "before batch 1")

    def test_worker_dispatches_two_gpus_and_cleans_scratch(self):
        self.out.mkdir()
        scratch = self.root / "scratch"
        scratch.mkdir()
        commit = "0" * 40
        suite = '''\
import os
from pathlib import Path
import sys
import time

gpu = os.environ["CUDA_VISIBLE_DEVICES"]
name = sys.argv[sys.argv.index("--only") + 1]
assert gpu == f"GPU-{name}"
assert (Path(os.environ["CPPWRF_WRF_RUNS"]) / "reference").read_bytes() == b"checked data"
work = Path(sys.argv[sys.argv.index("--out") + 1]).parent
(work / gpu).touch()
for _ in range(100):
    if (work / f"GPU-{1-int(name)}").is_file():
        break
    time.sleep(0.02)
else:
    sys.exit("other worker never began")
print(f"worker {name} got {gpu}")
'''
        with tarfile.open(self.root / "src.tgz.dat", "w:gz") as archive:
            for name, content in (("src/cases/commit.txt", commit), ("tests/verify/wrf_suite.py", suite)):
                payload = content.encode()
                item = tarfile.TarInfo(name)
                item.size = len(payload)
                archive.addfile(item, io.BytesIO(payload))
        data = self.archive_bytes()
        (self.root / "suite_data.tar").write_bytes(data)
        digest = hashlib.sha256(data).hexdigest()
        spec = {"name": "suite_data.tar", "bytes": len(data), "exact": True, "sha256": digest, "members": [],
                "links": None, "assets": [["suite_data.tar", digest]]}
        cases = [[{"name": str(i), "mode": "dp"}] for i in range(2)]
        batch = {"tars": ["suite_data.tar"], "lanes": cases, "ctest": False, "disk": len(data)}
        job = {"commit": commit, "shard": {"number": 2, "batches": [batch], "disk": len(data)}, "reserve": 0,
               "asset_limit": len(data), "data_url": self.root.as_uri(), "tars": {"suite_data.tar": spec}}
        job_path = self.root / "shard-02.json"
        proof.write_json(job_path, job)
        with (patch.object(body, "measured_scratch", return_value=scratch),
              patch.object(body, "get_gpus", return_value=["GPU-0", "GPU-1"]),
              patch.object(body, "setup_packages"), patch.object(body, "build_all") as builds):
            self.assertEqual(body.main(job_path, self.out), 0)
        builds.assert_called_once()
        self.assertEqual(list(scratch.iterdir()), [])
        for i in range(2):
            self.assertIn(f"worker {i} got GPU-{i}", (self.out / "suite" / "dp" / f"{i}.log").read_text())


if __name__ == "__main__":
    unittest.main()
