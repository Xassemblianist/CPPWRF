# SPDX-License-Identifier: GPL-3.0-or-later
"""Check the six standalone GPU routes and generated *_gpu_cases.txt manifests."""
import os
from pathlib import Path
import unittest

import case_data
import wrf_suite

FORBIDDEN = {"v05_files_data.tar", "v05_files_links.tar"}
CONUS = ("real_su2_r8_fp64_cuda", "real_d0v_r8_fp64_cuda_t3x2", "real_d0_r8_fp64_cuda_chain")
MYNN = ("restart_mynn_fp64_cuda", "restart_mynnsf1_fp64_cuda", "restart_mynnsf2_fp64_cuda")
BUILDS = {c[0]: c[1] for c in wrf_suite.CASES}
BUILDS.update({n: "cuda_dp" for n in wrf_suite.SPECIAL if n.endswith("_fp64_cuda")})
BUILDS["restart_p1_fp32_cuda"] = "cuda"


class GPUData(unittest.TestCase):
    def check_row(self, name, build, data):
        self.assertTrue(build.startswith("cuda"), name)
        self.assertEqual(BUILDS[name], build, name)
        self.assertFalse(FORBIDDEN.intersection(data.split(",")), name)
        self.assertEqual(wrf_suite.DATA[name], data, name)

    def test_standalone(self):
        for names, archive, count in ((CONUS, "v05_conus6_data.tar", 49), (MYNN, "v05_mynn6_data.tar", 41)):
            self.assertIn(archive, case_data.order())
            members = set()
            for name in names:
                with self.subTest(name=name):
                    self.check_row(name, "cuda_dp", wrf_suite.DATA[name])
                    self.assertEqual(wrf_suite.DATA[name], archive)
                    files, dirs = case_data.needs(name)
                    self.assertFalse(dirs)
                    self.assertTrue(all(files.values()))
                    members.update(files)
                    listing = dict.fromkeys(files, (1, "same"))
                    lists = {t: listing.copy() for t in sorted(FORBIDDEN | {archive})}
                    self.assertEqual(case_data.derive(name, lists, list(lists)), ([archive], []))
                    missing = min(files)
                    del lists[archive][missing]
                    self.assertIn(missing + ": in no tar", case_data.derive(name, lists, list(lists))[1])
            self.assertEqual(len(members), count)

    def test_gpu_lists(self):
        # Always exercise the parser, including on a clean checkout without generated files.
        rows = [f"{n}\tcuda_dp\t{wrf_suite.DATA[n]}\tRRTMG" for n in CONUS + MYNN]
        manifests = list((Path(wrf_suite.REPO) / "test_out").rglob("*_gpu_cases.txt"))
        if "CPPWRF_GPU_CASES" in os.environ:
            manifests.append(Path(os.environ["CPPWRF_GPU_CASES"]))
        for path in set(manifests):
            lines = [s for s in path.read_text().splitlines() if s.strip() and not s.startswith("#")]
            self.assertTrue(lines, path)
            rows.extend(lines)
        for row in rows:
            with self.subTest(row=row):
                name, build, data, _ = row.split("\t", 3)
                self.check_row(name, build, data)


if __name__ == "__main__":
    unittest.main()
