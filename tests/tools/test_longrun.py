# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/gcp/wrf_ref_run.py run.segment + run.parts (a long reference in several CI jobs) and tools/longrun/assemble.py,
with a stand-in wrf.exe (tests/tools/fake_wrf_exe.py): a 24 h run in 4 parts of 6 h made by two "jobs" (parts 0-1,
then 2-3 from the first job's wrfrst) and assembled equals the straight 24 h run frame for frame; a restart that is
not bit-reproducible (FAKE_RESTART_BUG) fails the overlap and the comparison; wrong run.parts are refused. Workflow:
the week's stage B / C prep scripts as tools/longrun/dispatch.sh fills them, on "release assets" in a local directory
(file:// URLs, parts of 40 kB), the 14 parts of 12 h in three dispatches (0, 1-4, 5-13) and the assembly with the
check against a straight 72 h run."""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

try:
    import netCDF4
    import numpy as np
except ImportError:  # ctest: skipped (SKIP_RETURN_CODE 77)
    print("python3 netCDF4 / numpy not found")
    sys.exit(77)

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
REF_RUN = os.path.join(REPO, "tools", "gcp", "wrf_ref_run.py")
ASSEMBLE = os.path.join(REPO, "tools", "longrun", "assemble.py")
FAKE = os.path.join(REPO, "tests", "tools", "fake_wrf_exe.py")
NL = """&time_control
 run_seconds = 3600,
 start_year = 2026,
 start_month = 10,
 start_day = 12,
 start_hour = 00,
 start_minute = 00,
 start_second = 00,
 interval_seconds = 21600,
 restart = .false.,
 restart_interval = 1440,
 history_interval_s = 3600,
/

&domains
 time_step = 600,
 max_dom = 1,
/
"""
SETS = ["time_control.run_seconds=86400", "time_control.history_interval_s=10800",
        "time_control.restart_interval=360", "run.steps=0"]


class LongRun(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp(prefix="longrun_test_")
        self.base = os.path.join(self.d, "base")
        os.makedirs(self.base)
        with open(os.path.join(self.base, "namelist.input"), "w") as f:
            f.write(NL)
        with open(os.path.join(self.base, "TABLE.TBL"), "w") as f:
            f.write("table\n")
        with netCDF4.Dataset(os.path.join(self.base, "wrfinput_d01"), "w") as ds:
            ds.createDimension("Time", None)
            ds.createDimension("south_north", 3)
            ds.createDimension("west_east", 4)
            ds.createVariable("X", "f8", ("Time", "south_north", "west_east"))[0] = np.arange(12.0).reshape(3, 4)

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def ref(self, dest, base, sets, env=None):
        return subprocess.run([sys.executable, REF_RUN, self.d, dest, FAKE, "LR", base] + SETS + sets,
                              capture_output=True, text=True, env=dict(os.environ, **(env or {})))

    def chain(self, env=None):
        """straight run, job 1 (parts 0-1), job 2 (parts 2-3, from job 1's wrfrst at 12 h)."""
        r = self.ref(os.path.join(self.d, "straight"), self.base, [], env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        r = self.ref(os.path.join(self.d, "j1"), self.base, ["run.segment=21600", "run.parts=0-1"], env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        j1 = os.path.join(self.d, "j1", "run_LR")
        self.assertEqual(sorted(f for f in os.listdir(j1) if f.startswith("wrfrst")),
                         ["wrfrst_d01_2026-10-12_06:00:00", "wrfrst_d01_2026-10-12_12:00:00"])
        b2 = os.path.join(self.d, "base2")
        shutil.copytree(self.base, b2)
        shutil.copyfile(os.path.join(j1, "wrfrst_d01_2026-10-12_12:00:00"), os.path.join(b2, "wrfrst_d01_2026-10-12_12:00:00"))
        r = self.ref(os.path.join(self.d, "j2"), b2, ["run.segment=21600", "run.parts=2-3"], env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        j2 = os.path.join(self.d, "j2", "run_LR")
        self.assertFalse(any(os.path.islink(os.path.join(j2, f)) for f in os.listdir(j2) if f.startswith("wrfrst")))
        out = os.path.join(self.d, "out")
        straight = os.path.join(self.d, "straight", "run_LR", "wrfout_d01_2026-10-12_00:00:00")
        return subprocess.run([sys.executable, ASSEMBLE, out, self.base, j2, j1, "--check", straight],
                              capture_output=True, text=True), out

    def test_chain_equals_straight(self):
        r, out = self.chain()
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("ASSEMBLE OK", r.stdout)
        self.assertEqual(r.stdout.count("OVERLAP d01"), 3, r.stdout)  # at 6, 12 and 18 h (+3 h overlap frames)
        self.assertIn("CHECK d01", r.stdout)
        self.assertIn("9/9 frames identical", r.stdout)
        with netCDF4.Dataset(os.path.join(out, "wrfout_d01_2026-10-12_00:00:00")) as ds:
            self.assertEqual(len(ds["Times"]), 9)
        self.assertTrue(os.path.exists(os.path.join(out, "wrfrst_d01_2026-10-12_18:00:00")))
        self.assertTrue(os.path.exists(os.path.join(out, "TABLE.TBL")))

    def test_restart_bug_fails(self):
        r, _ = self.chain({"FAKE_RESTART_BUG": "1"})
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("FAIL OVERLAP", r.stdout)
        self.assertIn("ASSEMBLE FAILED", r.stdout)

    def test_bad_parts_refused(self):
        r = self.ref(os.path.join(self.d, "x"), self.base, ["run.segment=21600", "run.parts=3-4"])
        self.assertEqual(r.returncode, 1)
        self.assertIn("outside parts 0-3", r.stdout)
        r = self.ref(os.path.join(self.d, "y"), self.base, ["run.segment=21600", "run.parts=1-1"])  # no wrfrst at 6 h
        self.assertEqual(r.returncode, 1)
        self.assertIn("BASE has 0 wrfrst files", r.stdout)
        r = self.ref(os.path.join(self.d, "z"), self.base, ["run.parts=0-1"])
        self.assertEqual(r.returncode, 1)
        self.assertIn("run.parts needs run.segment", r.stdout)


DISPATCH = os.path.join(REPO, "tools", "longrun", "dispatch.sh")


@unittest.skipUnless(shutil.which("curl") and shutil.which("split"), "curl / split not found")
class Workflow(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp(prefix="longrun_wf_")
        self.rel = os.path.join(self.d, "release")
        os.makedirs(self.rel)
        self.sets = subprocess.run(["bash", DISPATCH, "text", "sets"], capture_output=True, text=True,
                                   check=True).stdout.split()
        a = os.path.join(self.d, "a")
        for fl, off in (("r8", 0.0), ("r4", 0.25)):  # stage A's base_LR7_FL: inputs, a table, the full-run namelist
            b = os.path.join(a, f"base_LR7_{fl}")
            os.makedirs(b)
            with open(os.path.join(b, "namelist.input"), "w") as f:
                f.write(NL.replace("run_seconds = 3600", "run_seconds = 604800").replace("time_step = 600",
                                                                                         "time_step = 1800"))
            with open(os.path.join(b, "TABLE.TBL"), "w") as f:
                f.write(fl + "\n")
            with netCDF4.Dataset(os.path.join(b, "wrfinput_d01"), "w") as ds:
                ds.createDimension("Time", None)
                ds.createDimension("south_north", 3)
                ds.createDimension("west_east", 4)
                ds.createVariable("X", "f8", ("Time", "south_north", "west_east"))[0] = np.arange(12.0).reshape(3, 4) + off
        self.publish("lr7a", a, ["base_LR7_r8", "base_LR7_r4"])

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def publish(self, tag, d, dirs):  # the workflow's assets step: the directories' tar in parts
        tar = subprocess.run(["tar", "cf", "-", "-C", d] + dirs, capture_output=True, check=True).stdout
        subprocess.run(["split", "-b", "40k", "-d", "-a", "3", "-", os.path.join(self.rel, f"{tag}-refs.tar.part")],
                       input=tar, check=True)

    def prep(self, text, w, **env):
        return subprocess.run(["bash", "-e", "-c", text], cwd=w, capture_output=True, text=True,
                              env=dict(os.environ, LR_URL="file://" + self.rel, LR_W=w, **env))

    def dispatch(self, tag, a, b, prev, env=None):
        w = os.path.join(self.d, tag, "wrf_runs")
        os.makedirs(w)
        text = subprocess.run(["bash", DISPATCH, "text", "b", str(a), prev], capture_output=True, text=True,
                              check=True).stdout
        r = self.prep(text, w)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        for fl in ("r8", "r4"):  # the refs lines (wrfref.yml: wrf_ref_run.py /w/data $W wrf_FL.exe NAME BASE SETS)
            r = subprocess.run([sys.executable, REF_RUN, w, w, FAKE, f"LR7_{fl}", os.path.join(w, f"in_LR7_{fl}")]
                               + self.sets + [f"run.parts={a}-{b}"], capture_output=True, text=True,
                               env=dict(os.environ, **(env or {})))
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.publish(tag, w, ["run_LR7_r8", "run_LR7_r4"])

    def week(self, bug_in=None):
        for tag, a, b, prev in (("lr7b1", 0, 0, "-"), ("lr7b2", 1, 4, "lr7b1"), ("lr7b3", 5, 13, "lr7b2")):
            self.dispatch(tag, a, b, prev, {"FAKE_RESTART_BUG": "1"} if tag == bug_in else None)
        data = os.path.join(self.d, "data", "wrf_runs")  # the straight 72 h reference (long72_data.tar's run)
        r = subprocess.run([sys.executable, REF_RUN, data, data, FAKE, "P4_72h_r8",
                            os.path.join(self.d, "a", "base_LR7_r8"), "time_control.run_seconds=259200",
                            "time_control.history_interval_s=10800", "run.steps=0"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        w = os.path.join(self.d, "c", "wrf_runs")
        os.makedirs(w)
        text = subprocess.run(["bash", DISPATCH, "text", "c", "lr7b3 lr7b1 lr7b2"], capture_output=True, text=True,
                              check=True).stdout
        return self.prep(text, w, LR_C=os.path.join(self.d, "c", "lrc"), LR_SRC=REPO,
                         LR_DATA=os.path.join(self.d, "data")), w

    def test_week(self):
        r, w = self.week()
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(r.stdout.count("ASSEMBLE OK"), 2, r.stdout)
        self.assertEqual(r.stdout.count("OVERLAP d01"), 26, r.stdout)  # 13 part boundaries in each precision
        self.assertIn("25/25 frames identical", r.stdout)
        for fl in ("R8", "R4"):
            o = os.path.join(w, f"base_LR7{fl}")
            with netCDF4.Dataset(os.path.join(o, "wrfout_d01_2026-10-12_00:00:00")) as ds:
                self.assertEqual(len(ds["Times"]), 57)
            self.assertEqual(len([f for f in os.listdir(o) if f.startswith("wrfrst_d01_")]), 14)
            with open(os.path.join(o, "namelist.input")) as f:
                self.assertIn("run_seconds = 604800", f.read())

    def test_week_restart_bug(self):
        r, _ = self.week(bug_in="lr7b2")
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("FAIL OVERLAP", r.stdout)
        self.assertIn("FAIL CHECK", r.stdout)


if __name__ == "__main__":
    unittest.main()
