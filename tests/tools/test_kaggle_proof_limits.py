#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/kaggle/kaggle_proof.py, the limits of a Kaggle 2xT4 FP64 proof (offline, no Kaggle, no network):
- tars of the later data releases (data-v3: epssm32_data.tar of the N3E5 FP64 twins) are planned and fetched from
  their release, a tar from the first release that lists it;
- the default --disk-gib plans the largest FP64 batch (suite_data + v05 files, 47 GiB) within the 86 GiB session;
- the default CTest skip allowlist lets the four skips of the GPU proofs pass and fails any other skip.
Run: python3 -m unittest discover -s tests/tools -p test_kaggle_proof_limits.py"""
import hashlib
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch

REPO = Path(__file__).resolve().parent.parent.parent
KAGGLE = REPO / "tools" / "kaggle"
sys.path.insert(0, str(KAGGLE))
import kaggle_proof as proof  # noqa: E402
import kg_proof_body as body  # noqa: E402

GIB = 2**30
DIGEST = "a" * 64
# The CTest log rows of the four skips of the v1.8.2 L4 FP32 identity proof (ctest_id.log, 103 tests).
L4_SKIPS = ("test_libm_special", "restart_alarm", "restart_guard", "test_wrf_readers")


def ctest_log(skips, total=103):
    rows = "".join(f"{i}/{total} Test  #{i}: {name} ....................***Skipped   0.07 sec\n"
                   for i, name in enumerate(skips, 1))
    listed = "".join(f"\t {i} - {name} (Skipped)\n" for i, name in enumerate(skips, 1))
    return (f"{rows}\n100% tests passed, 0 tests failed out of {total}\n\nTotal Test time (real) = 900.00 sec\n\n"
            f"The following tests did not run:\n{listed}\nexit 0\n")


def write_release(directory, tars, index=()):
    """TARS.txt, SHA256SUMS (one asset NAME.part000 per tar, or NAME.partNNN for `parts`) and INDEX.tsv."""
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "TARS.txt").write_text("".join(f"{n} {size} {DIGEST} {parts}\n" for n, (size, parts) in tars.items()))
    (directory / "SHA256SUMS").write_text("".join(f"{DIGEST}  {n}.part{i:03d}\n" for n, (_, parts) in tars.items()
                                                  for i in range(parts)))
    (directory / "INDEX.tsv").write_text("".join(f"{n}\t0\t./{p}\t1\n" for n, p in index))


class Fixture(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(dir=os.environ.get("CPPWRF_TEST_DIR"))
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def plan(self, dp_case, tars, *extra):
        """kaggle_proof.py run --plan of one FP64 case at the repository's HEAD, data-v1 metadata in meta/ and the
        data-v3 metadata in meta/data-v3/ (tars: {tag: {tar: (bytes, parts)}})."""
        cases = self.root / "cases"
        cases.mkdir()
        (cases / "dp_cases.txt").write_text(dp_case + "\n")
        meta = self.root / "meta"
        write_release(meta, tars.get("data-v1", {}))
        write_release(meta / "data-v3", tars.get("data-v3", {}))
        out = self.root / "out"
        result = subprocess.run([sys.executable, "-B", str(KAGGLE / "kaggle_proof.py"), "run", "--plan", "--rev", "HEAD",
                                 "--modes", "dp", "--no-ctest", "--cases-dir", str(cases), "--metadata-dir", str(meta),
                                 "--out", str(out), *extra], text=True, capture_output=True,
                                env=dict(os.environ, PATH=f"{self.root}:{os.environ['PATH']}"))  # no kaggle CLI
        plan = json.loads((out / "plan.json").read_text()) if result.returncode == 0 else None
        return result, plan


class DataReleases(Fixture):
    def test_first_release_listing_a_tar_wins(self):
        v1, v3 = self.root / "v1", self.root / "v3"
        write_release(v1, {"suite_data.tar": (1000, 1), "both.tar": (1000, 1)}, [("suite_data.tar", "a/x")])
        write_release(v3, {"epssm32_data.tar": (4000, 4), "both.tar": (2000, 1)}, [("epssm32_data.tar", "b/y")])
        release = proof.ReleaseData(v1, self.root, [("data-v3", v3)])
        spec = release.tar("epssm32_data.tar")
        self.assertEqual(spec["url"], f"{proof.DATA_RELEASES}/data-v3")
        self.assertEqual([a for a, _ in spec["assets"]], [f"epssm32_data.tar.part{i:03d}" for i in range(4)])
        self.assertEqual(spec["bytes"], 4000)
        self.assertEqual(release.tar("suite_data.tar")["url"], proof.DATA_URL)
        self.assertEqual(release.tar("both.tar")["url"], proof.DATA_URL)
        self.assertEqual(release.tar("both.tar")["bytes"], 1000)
        self.assertEqual(release.index["epssm32_data.tar"], {"b/y"})
        # data-v1 alone (the old tool): the twins' tar is not there.
        with self.assertRaisesRegex(ValueError, "missing or noncontiguous assets for epssm32_data.tar"):
            proof.ReleaseData(v1, self.root).tar("epssm32_data.tar")

    def test_body_fetches_from_the_tars_release(self):
        stream = io.BytesIO()
        with tarfile.open(fileobj=stream, mode="w") as archive:
            member = tarfile.TarInfo("epssm32/run_N3E5/wrfout")
            member.size = 5
            archive.addfile(member, io.BytesIO(b"n3e5\n"))
        raw = stream.getvalue()
        v1, v3 = self.root / "data-v1", self.root / "data-v3"
        v1.mkdir()  # the job's default release: does not have the tar
        v3.mkdir()
        (v3 / "epssm32_data.tar.part000").write_bytes(raw)
        spec = {"name": "epssm32_data.tar", "url": v3.as_uri(), "bytes": len(raw), "exact": True,
                "sha256": hashlib.sha256(raw).hexdigest(), "disk": len(raw), "members": [], "links": None,
                "assets": [["epssm32_data.tar.part000", hashlib.sha256(raw).hexdigest()]]}
        dest = self.root / "d"
        dest.mkdir()
        job = {"data_url": v1.as_uri(), "asset_limit": proof.ASSET_LIMIT}
        with patch.object(body.time, "sleep"):  # no waits between the retries of a failing fetch
            body.fetch_tar(job, spec, self.root, dest, self.root / "data.log")
        self.assertEqual((dest / "epssm32/run_N3E5/wrfout").read_bytes(), b"n3e5\n")

    def test_plan_of_the_n3e5_fp64_twin(self):
        tars = {"data-v1": {"suite_data.tar": (8247562240, 16)}, "data-v3": {"epssm32_data.tar": (1733734400, 4)}}
        result, plan = self.plan("real_n3e5_r8_fp64_cuda", tars)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(plan["tars"]["epssm32_data.tar"]["url"], f"{proof.DATA_RELEASES}/data-v3")
        self.assertEqual(len(plan["tars"]["epssm32_data.tar"]["assets"]), 4)
        # The shard manifest the kernel reads carries the tar's release.
        manifest = json.loads(proof.shard_manifest(plan, plan["shards"][0]))
        self.assertEqual(manifest["tars"]["epssm32_data.tar"]["url"], f"{proof.DATA_RELEASES}/data-v3")
        # A missing data-v3 metadata directory is an error, not a silent data-v1-only plan.
        result = subprocess.run([sys.executable, "-B", str(KAGGLE / "kaggle_proof.py"), "run", "--plan", "--modes", "dp",
                                 "--no-ctest", "--cases-dir", str(self.root / "cases"), "--metadata-dir",
                                 str(self.root / "cases"), "--out", str(self.root / "out2")],
                                text=True, capture_output=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn("--extra-tags data-v3", result.stderr)


class DiskDefault(Fixture):
    def test_default_plans_the_47_gib_batch(self):
        # real_a01v_r8_fp64_cuda_1h reads suite_data.tar, port_a01_data.tar and v05_files_links.tar: sizes as large
        # as the suite_data + v05_files_data batch of the FP64 list (47 GiB extracted).
        names = proof.capture(sys.executable, "-B", str(REPO / "tests/verify/wrf_suite.py"), "--data-for",
                              "real_a01v_r8_fp64_cuda_1h", cwd=REPO).split(",")
        sizes = dict(zip(sorted(names), (8 * GIB, 38 * GIB, GIB)))
        result, plan = self.plan("real_a01v_r8_fp64_cuda_1h",
                                 {"data-v1": {n: (s, 1 + s // proof.ASSET_LIMIT) for n, s in sizes.items()}})
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(plan["shards"][0]["disk"], sum(sizes.values()))
        self.assertGreaterEqual(proof.DISK_GIB, 47)
        self.assertLessEqual(proof.DISK_GIB + 12 + proof.BUILD_GIB + proof.ASSET_LIMIT / GIB, proof.SESSION_DISK_GIB)


class SkipAllowlist(unittest.TestCase):
    def test_the_four_known_skips_pass_and_others_fail(self):
        allowed = proof.read_skip_allow(proof.HERE / "ctest_skip_allow.txt")
        self.assertEqual(set(allowed), set(L4_SKIPS))
        ok, lines = proof.read_ctest(ctest_log(L4_SKIPS), 103, allowed)
        self.assertTrue(ok, lines)
        for name in L4_SKIPS:
            self.assertTrue(any(line.startswith(f"allowed Skipped {name}: ") for line in lines), lines)
        ok, lines = proof.read_ctest(ctest_log(L4_SKIPS + ("test_netcdf_io",)), 103, allowed)
        self.assertFalse(ok)
        self.assertIn("FAIL Skipped test_netcdf_io (not on the CTest skip allowlist)", lines)
        ok, lines = proof.read_ctest(ctest_log(("test_netcdf_io",)), 103, allowed)
        self.assertFalse(ok)


if __name__ == "__main__":
    unittest.main()
