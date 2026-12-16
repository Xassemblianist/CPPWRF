# SPDX-License-Identifier: GPL-3.0-or-later
"""Regression and mutation tests for tests/verify/tile_nest_stress_test.py.

Covers GPU memory estimates (6/12/15/22.5/24/40/80/96 GB), cgroup v2/v1 and unified-memory
accounting, strict binary_build() parsing, CUDA/HIP visibility resolution, non-vacuous run/job
floors, real 2 x 2 tile proof in logs, signal-killed/timed-out runs, and child env scrubbing.
"""
from contextlib import redirect_stdout
import io
import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import tile_nest_stress_test as mod  # noqa: E402

SCRATCH = Path(os.environ.get("CPPWRF_MUTATION_SCRATCH", Path.home() / "cppwrf_scratch" / "cdx9_tmp"))
GIB = mod.GIB
MIB = 2 ** 20


def _cp(stdout="", stderr="", returncode=0):
    return subprocess.CompletedProcess(args=["stub"], returncode=returncode, stdout=stdout, stderr=stderr)


class TileNestStressMutations(unittest.TestCase):
    def setUp(self):
        SCRATCH.mkdir(parents=True, exist_ok=True)
        tmp = tempfile.TemporaryDirectory(prefix="tile-stress-mutations-", dir=SCRATCH)
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.addCleanup(patch.stopall)
        self.runs_dir = self.root / "wrf_runs"
        n3 = self.runs_dir / "run_N3s_r8"
        n3.mkdir(parents=True)
        (n3 / "wrfinput_d01").write_bytes(b"stub")
        self.work = self.root / "work"

    def _write_stub(self, name, body):
        p = self.root / name
        p.write_text("#!/usr/bin/env python3\n" + body)
        p.chmod(p.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
        return str(p)

    def _run_main(self, argv, env_extra=None):
        env = {k: v for k, v in os.environ.items()
               if k not in ("CUDA_VISIBLE_DEVICES", "HIP_VISIBLE_DEVICES", "ROCR_VISIBLE_DEVICES",
                            "TILE_STRESS_RUNS", "TILE_STRESS_JOBS", "TILE_STRESS_TIMEOUT",
                            "CPPWRF_TILES", "CPPWRF_TILE_DEVICES", "CPPWRF_TILE_CHECK")}
        env["CPPWRF_WRF_RUNS"] = str(self.runs_dir)
        if env_extra:
            env.update(env_extra)
        buf = io.StringIO()
        with patch.dict(os.environ, env, clear=True), redirect_stdout(buf):
            rc = mod.main(argv)
        return rc, buf.getvalue()

    def test_gpu_memory_estimates_across_gpu_classes(self):
        cases = [
            # (label, free_gib, total_gib, fp64_fit, fp32_fit)
            ("RTX 2060 6G", 5.65, 6.0, 0, 1),
            ("RTX 3060 12G", 11.7, 12.0, 1, 2),
            ("T4 15G", 14.74, 15.0, 2, 2),
            ("L4 22.5G", 22.17, 22.49, 2, 3),
            ("24G GPU", 23.7, 24.0, 2, 3),
            ("A100 40G", 39.5, 40.0, 3, 4),
            ("A100 80G", 79.2, 80.0, 6, 7),
            ("G4 96G", 94.7, 95.59, 7, 9),
            ("Busy G4 96G (22.3G free)", 22.3, 95.59, 1, 2),
            ("Busy L4 22.5G (12.2G free)", 12.2, 22.49, 1, 1),
        ]
        for label, free_g, total_g, want_dp, want_sp in cases:
            with self.subTest(gpu=label):
                with patch.object(mod, "gpu_memory_bytes",
                                  return_value=(int(free_g * GIB), int(total_g * GIB), False)):
                    dp_fit, _, dp_run, dp_uni = mod.gpu_memory_jobs("cuda", "float64")
                    sp_fit, _, sp_run, sp_uni = mod.gpu_memory_jobs("cuda", "float32")
                self.assertFalse(dp_uni)
                self.assertFalse(sp_uni)
                self.assertEqual(dp_fit, want_dp, f"{label} FP64 run={dp_run / GIB:.2f} GiB")
                self.assertEqual(sp_fit, want_sp, f"{label} FP32 run={sp_run / GIB:.2f} GiB")
        # 80/96 GB FP64 estimate must exceed G4's ~11.4 GiB 2x2 peak.
        self.assertGreaterEqual(mod.gpu_run_bytes("float64", 95.59 * GIB), 12.0 * GIB)

    def test_cgroup_v2_v1_and_meminfo_bounds(self):
        meminfo = self.root / "meminfo"
        proc_cg = self.root / "self_cgroup"
        cg_root = self.root / "cgroup"

        # Cgroup v2: memory.max - (memory.current - inactive_file), min with MemAvailable.
        sub = cg_root / "job" / "task"
        sub.mkdir(parents=True)
        (cg_root / "job" / "memory.max").write_text(str(int(16 * GIB)))
        (cg_root / "job" / "memory.current").write_text(str(int(10 * GIB)))
        (cg_root / "job" / "memory.stat").write_text(f"anon {int(2 * GIB)}\ninactive_file {int(8 * GIB)}\n")
        (sub / "memory.max").write_text("max\n")
        proc_cg.write_text("0::/job/task\n")
        meminfo.write_text(f"MemTotal: {int(64 * GIB // 1024)} kB\nMemAvailable: {int(50 * GIB // 1024)} kB\n")
        with patch.object(mod, "_PROC_MEMINFO", str(meminfo)), \
                patch.object(mod, "_PROC_CGROUP", str(proc_cg)), \
                patch.object(mod, "_CGROUP_ROOT", str(cg_root)):
            avail, total = mod._host_memory_bounds()
        self.assertEqual(avail, int(14 * GIB))
        self.assertEqual(total, int(16 * GIB))

        # Busy cgroup v2 with non-reclaimable anon usage (no memory.stat file): 16 - 10 = 6 GiB.
        (cg_root / "job" / "memory.stat").unlink()
        with patch.object(mod, "_PROC_MEMINFO", str(meminfo)), \
                patch.object(mod, "_PROC_CGROUP", str(proc_cg)), \
                patch.object(mod, "_CGROUP_ROOT", str(cg_root)):
            avail, total = mod._host_memory_bounds()
        self.assertEqual(avail, int(6 * GIB))
        self.assertEqual(total, int(16 * GIB))

        # Host MemAvailable tighter than container headroom: min wins.
        meminfo.write_text(f"MemTotal: {int(64 * GIB // 1024)} kB\nMemAvailable: {int(4 * GIB // 1024)} kB\n")
        with patch.object(mod, "_PROC_MEMINFO", str(meminfo)), \
                patch.object(mod, "_PROC_CGROUP", str(proc_cg)), \
                patch.object(mod, "_CGROUP_ROOT", str(cg_root)):
            avail, _ = mod._host_memory_bounds()
        self.assertEqual(avail, int(4 * GIB))

        # Cgroup v1 with total_inactive_file and unlimited sentinel ignored.
        cg_v1 = self.root / "cgroup_v1"
        mem_v1 = cg_v1 / "memory"
        mem_v1.mkdir(parents=True)
        (mem_v1 / "memory.limit_in_bytes").write_text(str(int(12 * GIB)))
        (mem_v1 / "memory.usage_in_bytes").write_text(str(int(5 * GIB)))
        (mem_v1 / "memory.stat").write_text(f"inactive_file {int(1 * GIB)}\ntotal_inactive_file {int(3 * GIB)}\n")
        proc_cg.write_text("4:memory:/docker/abc\n")
        meminfo.write_text(f"MemTotal: {int(64 * GIB // 1024)} kB\nMemAvailable: {int(40 * GIB // 1024)} kB\n")
        with patch.object(mod, "_PROC_MEMINFO", str(meminfo)), \
                patch.object(mod, "_PROC_CGROUP", str(proc_cg)), \
                patch.object(mod, "_CGROUP_ROOT", str(cg_v1)):
            avail, total = mod._host_memory_bounds()
        self.assertEqual(avail, int(10 * GIB))
        self.assertEqual(total, int(12 * GIB))

        (mem_v1 / "memory.limit_in_bytes").write_text("9223372036854771712\n")
        with patch.object(mod, "_PROC_MEMINFO", str(meminfo)), \
                patch.object(mod, "_PROC_CGROUP", str(proc_cg)), \
                patch.object(mod, "_CGROUP_ROOT", str(cg_v1)):
            avail, total = mod._host_memory_bounds()
        self.assertEqual(avail, int(40 * GIB))
        self.assertEqual(total, int(64 * GIB))

    def test_unified_memory_gpu_shares_host_and_device_footprint(self):
        for na_out in ("[N/A], [N/A]\n", "[Not Supported], [Not Supported]\n"):
            with self.subTest(na=na_out.strip()):
                with patch.object(mod.subprocess, "run", return_value=_cp(stdout=na_out)), \
                        patch.object(mod, "_host_memory_bounds", return_value=(int(20 * GIB), int(32 * GIB))):
                    fit, free_b, run_b, unified = mod.gpu_memory_jobs("cuda", "float64")
                self.assertTrue(unified)
                self.assertEqual(free_b, int(20 * GIB))
                # 5.1 + 32/8 + 4.5 = 13.6 GiB/run -> 20 // 13.6 = 1 (FAIL), not 2.
                self.assertAlmostEqual(run_b / GIB, 13.6, places=2)
                self.assertEqual(fit, 1)

                with patch.object(mod.subprocess, "run", return_value=_cp(stdout=na_out)), \
                        patch.object(mod, "_host_memory_bounds", return_value=(int(28 * GIB), int(32 * GIB))):
                    fit, _, _, unified = mod.gpu_memory_jobs("cuda", "float64")
                self.assertTrue(unified)
                self.assertEqual(fit, 2)

    def test_binary_build_strict_parsing(self):
        banner = "WARNING: driver notice\ncppwrf 1.8.4 commit d63f2297 backend cuda precision float64 build cuda_dp\n"
        with patch.object(mod.subprocess, "run", return_value=_cp(stdout=banner)):
            self.assertEqual(mod.binary_build("cppwrf"), ("cuda", "float64"))

        for bad in (
            _cp(stdout="", returncode=1),
            _cp(stdout="cppwrf 1.8.4 broken\n", returncode=0),
            _cp(stdout="cppwrf 1.8.4 commit abc backend opencl precision float64 build x\n", returncode=0),
            _cp(stdout="cppwrf 1.8.4 commit abc backend cuda precision float16 build x\n", returncode=0),
        ):
            with self.subTest(stdout=bad.stdout.strip(), rc=bad.returncode):
                with patch.object(mod.subprocess, "run", return_value=bad):
                    rc, out = self._run_main(["stub_bin", str(self.work), "2", "2"])
                self.assertEqual(rc, 1)
                self.assertIn("FAIL tile_nest_stress:", out)

    def test_cuda_and_hip_visible_device_resolution(self):
        # CUDA hidden tokens including leading-empty ",0".
        for val in ("", "  ", ",0", "-1", "-2", "NoDevFiles", "none", "void"):
            with self.subTest(cuda_vis=val), patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": val}, clear=True):
                self.assertIsNone(mod._cuda_visible_gpu())
                self.assertEqual(mod.gpu_memory_bytes("cuda"), (0, 0, False))

        # CUDA first visible token and trailing sentinel.
        for val, want in (("1,0", "1"), ("0,-1", "0"), ("GPU-abc,GPU-def", "GPU-abc")):
            with self.subTest(cuda_vis=val), patch.dict(os.environ, {"CUDA_VISIBLE_DEVICES": val}, clear=True):
                self.assertEqual(mod._cuda_visible_gpu(), want)
                seen = []

                def fake_smi(cmd, **_kw):
                    seen.append(cmd)
                    return _cp(stdout="22699, 23034\n")

                with patch.object(mod.subprocess, "run", side_effect=fake_smi):
                    mem = mod.gpu_memory_bytes("cuda")
                self.assertEqual(seen[0][:3], ["nvidia-smi", "-i", want])
                self.assertEqual(mem, (22699 * MIB, 23034 * MIB, False))

        # HIP: amd_run.sh passes relative HIP_VISIBLE_DEVICES alongside physical ROCR_VISIBLE_DEVICES.
        hip_cases = [
            ({"ROCR_VISIBLE_DEVICES": "2,3", "HIP_VISIBLE_DEVICES": "0"}, "2"),
            ({"ROCR_VISIBLE_DEVICES": "2,3", "HIP_VISIBLE_DEVICES": "1"}, "3"),
            ({"ROCR_VISIBLE_DEVICES": "2,3"}, "2"),
            ({"HIP_VISIBLE_DEVICES": "1,0"}, "1"),
            ({}, ""),
        ]
        for env, want_dev in hip_cases:
            with self.subTest(hip_env=env), patch.dict(os.environ, env, clear=True):
                self.assertEqual(mod._hip_visible_gpu(), want_dev)
                seen = []

                def fake_rocm(cmd, **_kw):
                    seen.append(cmd)
                    return _cp(stdout="device,VRAM Total Memory (B),VRAM Total Used Memory (B)\n"
                                      f"card{want_dev or '0'},{64 * GIB},{1 * GIB}\n")

                with patch.object(mod.subprocess, "run", side_effect=fake_rocm):
                    mem = mod.gpu_memory_bytes("hip")
                if want_dev:
                    self.assertEqual(seen[0][:3], ["rocm-smi", "-d", want_dev])
                else:
                    self.assertEqual(seen[0][:2], ["rocm-smi", "--showmeminfo"])
                self.assertEqual(mem, (63 * GIB, 64 * GIB, False))

        # HIP out-of-range index or hidden list -> (0, 0, False).
        for env in (
            {"ROCR_VISIBLE_DEVICES": "2,3", "HIP_VISIBLE_DEVICES": "2"},
            {"ROCR_VISIBLE_DEVICES": "", "HIP_VISIBLE_DEVICES": "0"},
            {"ROCR_VISIBLE_DEVICES": "2,3", "HIP_VISIBLE_DEVICES": ",0"},
        ):
            with self.subTest(hip_hidden=env), patch.dict(os.environ, env, clear=True):
                self.assertIsNone(mod._hip_visible_gpu())
                self.assertEqual(mod.gpu_memory_bytes("hip"), (0, 0, False))

        # HIP non-numeric device token must fail (return None), NEVER silently drop -d.
        for env in (
            {"HIP_VISIBLE_DEVICES": "GPU-abc"},
            {"ROCR_VISIBLE_DEVICES": "GPU-abc", "HIP_VISIBLE_DEVICES": "0"},
            {"ROCR_VISIBLE_DEVICES": "2,3", "HIP_VISIBLE_DEVICES": "GPU-abc"},
        ):
            with self.subTest(hip_non_numeric=env), patch.dict(os.environ, env, clear=True):
                self.assertIs(mod._hip_visible_gpu(), False)
                with patch.object(mod.subprocess, "run") as mock_run:
                    self.assertIsNone(mod.gpu_memory_bytes("hip"))
                    mock_run.assert_not_called()

    def test_non_vacuous_floors_and_missing_data_skip(self):
        # Vacuous runs/jobs/timeout fail loudly (exit 1).
        for argv, env in (
            (["stub", str(self.work), "0", "2"], {}),
            (["stub", str(self.work), "1", "2"], {}),
            (["stub", str(self.work), "-3", "2"], {}),
            (["stub", str(self.work), "2", "0"], {}),
            (["stub", str(self.work), "2", "-1"], {}),
            (["stub", str(self.work), "2", "2"], {"TILE_STRESS_TIMEOUT": "0"}),
            (["stub", str(self.work), "2", "2"], {"TILE_STRESS_TIMEOUT": "nan"}),
        ):
            with self.subTest(argv=argv, env=env):
                rc, out = self._run_main(argv, env)
                self.assertEqual(rc, 1)
                self.assertIn("FAIL tile_nest_stress:", out)

        # Missing wrfinput_d01 skips cleanly with 77 even without a working GPU query.
        rc, out = self._run_main(["stub", str(self.work), "2", "2"], {"CPPWRF_WRF_RUNS": str(self.root / "missing")})
        self.assertEqual(rc, 77)
        self.assertIn("skip:", out)

        # GPU build with host RAM < 9 GiB (fits 1) must FAIL when requested jobs >= 2 (no silent serial run).
        with patch.object(mod, "binary_build", return_value=("cuda", "float64")), \
                patch.object(mod, "gpu_memory_jobs", return_value=(4, int(80 * GIB), int(12.1 * GIB), False)), \
                patch.object(mod, "host_memory_bytes", return_value=int(7 * GIB)):
            rc, out = self._run_main(["stub", str(self.work), "2", "4"])
        self.assertEqual(rc, 1)
        self.assertIn("fewer than 2 runs fit in available host memory", out)

        # GPU build with gfit < 2 must FAIL (never skip 77, never floor to 1), even if TILE_STRESS_JOBS=1.
        for req_jobs in ("4", "1"):
            with self.subTest(req_jobs=req_jobs), \
                    patch.object(mod, "binary_build", return_value=("cuda", "float64")), \
                    patch.object(mod, "gpu_memory_jobs", return_value=(1, int(12 * GIB), int(7.9 * GIB), False)), \
                    patch.object(mod, "host_memory_bytes", return_value=int(64 * GIB)):
                rc, out = self._run_main(["stub", str(self.work), "2", req_jobs])
            self.assertEqual(rc, 1)
            self.assertIn("fewer than 2 runs fit in free GPU memory", out)

        # L4 FP64 lowers default jobs=4 to 2 (mocked child execution).
        seen_workers = []

        def fake_run(cmd, **_kw):
            if cmd[1:] == ["--version"]:
                return _cp(stdout="cppwrf 1.8.4 commit stub backend cuda precision float64 build cuda_dp\n")
            return _cp(stdout="cppwrf: 2 x 2 tiles, 1 OpenMP threads each\n")

        real_pool = mod.cf.ThreadPoolExecutor

        def cap_pool(max_workers=None, *a, **kw):
            seen_workers.append(max_workers)
            return real_pool(max_workers=min(max_workers, 2), *a, **kw)

        with patch.object(mod, "gpu_memory_bytes", return_value=(22699 * MIB, 23034 * MIB, False)), \
                patch.object(mod, "host_memory_bytes", return_value=int(53 * GIB)), \
                patch.object(mod.subprocess, "run", side_effect=fake_run), \
                patch.object(mod.cf, "ThreadPoolExecutor", side_effect=cap_pool):
            rc, out = self._run_main(["stub", str(self.work), "4", "4"])
        self.assertEqual(rc, 0, out)
        self.assertEqual(seen_workers, [2])
        self.assertIn("2 runs at once instead of 4", out)
        self.assertIn("4/4 runs ended cleanly (4/4 with 2 x 2 tiles, 2 at once)", out)

    def test_env_scrubbing_real_tiling_and_killed_runs_with_subprocesses(self):
        # 1. Valid stub proves tile env overrides are scrubbed and real 2 x 2 tiles appear in log.
        ok_stub = self._write_stub(
            "stub_ok.py",
            "import os, sys\n"
            "if sys.argv[1:] == ['--version']:\n"
            "    print('cppwrf 1.8.4 commit stub backend cuda precision float64 build cuda_dp')\n"
            "    sys.exit(0)\n"
            "leaked = [k for k in ('CPPWRF_TILES', 'CPPWRF_TILE_DEVICES', 'CPPWRF_TILE_CHECK') if k in os.environ]\n"
            "if leaked:\n"
            "    print('LEAKED:', leaked, file=sys.stderr)\n"
            "    sys.exit(9)\n"
            "if os.environ.get('OMP_NUM_THREADS') != '1' or os.environ.get('OMP_WAIT_POLICY') != 'passive':\n"
            "    sys.exit(8)\n"
            "print('cppwrf: 2 x 2 tiles, 1 OpenMP threads each')\n",
        )
        with patch.object(mod, "gpu_memory_bytes", return_value=(22699 * MIB, 23034 * MIB, False)), \
                patch.object(mod, "host_memory_bytes", return_value=int(32 * GIB)):
            rc, out = self._run_main(
                [ok_stub, str(self.work), "2", "4"],
                {"CPPWRF_TILES": "1x1", "CPPWRF_TILE_DEVICES": "0,1", "CPPWRF_TILE_CHECK": "1"},
            )
        self.assertEqual(rc, 0, out)
        self.assertIn("cppwrf: 2 x 2 tiles, 1 OpenMP threads each", out)
        self.assertIn("2/2 runs ended cleanly (2/2 with 2 x 2 tiles, 2 at once)", out)

        # 2. Missing or wrong tiling line fails.
        for label, line in (
            ("missing", "cppwrf: done"),
            ("1x1", "cppwrf: 1 x 1 tiles, 1 OpenMP threads each"),
            ("check_mode", "cppwrf: 2 x 2 tiles and the check's reference run, 1 OpenMP threads each"),
        ):
            stub = self._write_stub(
                f"stub_{label}.py",
                "import sys\n"
                "if sys.argv[1:] == ['--version']:\n"
                "    print('cppwrf 1.8.4 commit stub backend cpu precision float64 build cpu_dp')\n"
                "    sys.exit(0)\n"
                f"print({line!r})\n",
            )
            with self.subTest(tiling=label), patch.object(mod, "host_memory_bytes", return_value=int(32 * GIB)):
                rc, out = self._run_main([stub, str(self.work), "2", "2"])
            self.assertEqual(rc, 1)
            self.assertIn("no 2 x 2 tiles line", out)

        # 3. Signal-killed child (even after printing 2 x 2 tiles) MUST fail.
        kill_stub = self._write_stub(
            "stub_kill.py",
            "import os, signal, sys\n"
            "if sys.argv[1:] == ['--version']:\n"
            "    print('cppwrf 1.8.4 commit stub backend cpu precision float64 build cpu_dp')\n"
            "    sys.exit(0)\n"
            "print('cppwrf: 2 x 2 tiles, 1 OpenMP threads each', flush=True)\n"
            "os.kill(os.getpid(), signal.SIGKILL)\n",
        )
        with patch.object(mod, "host_memory_bytes", return_value=int(32 * GIB)):
            rc, out = self._run_main([kill_stub, str(self.work), "2", "2"])
        self.assertEqual(rc, 1)
        self.assertIn("killed by signal 9", out)
        self.assertIn("0/2 runs ended cleanly (0/2 with 2 x 2 tiles", out)

        # 4. Timed-out child MUST fail.
        hang_stub = self._write_stub(
            "stub_hang.py",
            "import sys, time\n"
            "if sys.argv[1:] == ['--version']:\n"
            "    print('cppwrf 1.8.4 commit stub backend cpu precision float64 build cpu_dp')\n"
            "    sys.exit(0)\n"
            "time.sleep(5)\n",
        )
        with patch.object(mod, "host_memory_bytes", return_value=int(32 * GIB)):
            rc, out = self._run_main([hang_stub, str(self.work), "2", "2"], {"TILE_STRESS_TIMEOUT": "0.2"})
        self.assertEqual(rc, 1)
        self.assertIn("TIMEOUT (hang)", out)

        # 5. CPU build ignores hidden/broken GPU and passes.
        cpu_stub = self._write_stub(
            "stub_cpu.py",
            "import sys\n"
            "if sys.argv[1:] == ['--version']:\n"
            "    print('cppwrf 1.8.4 commit stub backend cpu precision float64 build cpu_dp')\n"
            "    sys.exit(0)\n"
            "print('cppwrf: 2 x 2 tiles, 1 OpenMP threads each')\n",
        )
        with patch.object(mod, "host_memory_bytes", return_value=int(32 * GIB)):
            rc, out = self._run_main([cpu_stub, str(self.work), "2", "2"], {"CUDA_VISIBLE_DEVICES": ""})
        self.assertEqual(rc, 0, out)
        self.assertIn("2/2 runs ended cleanly (2/2 with 2 x 2 tiles, 2 at once)", out)


if __name__ == "__main__":
    unittest.main()
