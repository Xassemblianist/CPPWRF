# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/gcp/wrf_ref_run.py run.segment + run.parts (a long reference in several CI jobs) and tools/longrun/assemble.py,
with a stand-in wrf.exe (tests/tools/fake_wrf_exe.py): a 24 h run in 4 parts of 6 h made by two "jobs" (parts 0-1,
then 2-3 from the first job's wrfrst) and assembled equals the straight 24 h run frame for frame; each check of
assemble.py, of wrf_ref_run.py's failure detection and manifest, of the prep scripts and of the staging scripts has
a mutant here that it fails. Workflow: the week's stage B / C prep scripts as tools/longrun/dispatch.sh fills them,
on "release assets" in a local directory (file:// URLs, parts of 40 kB), the 14 parts of 12 h in three dispatches
(0, 1-4, 5-13) and the assembly with the check against a straight 72 h run. Staging: stage_local_tars.sh with a
stand-in gh (a local "release") and scan; make_data_tar.py."""
import atexit
import hashlib
import http.server
import io
import json
import os
import tarfile
import threading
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

SRC_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FIXED_HEAD = "1f2e3d4c5b6a79881f2e3d4c5b6a79881f2e3d4c"


def checkout_fixture():
    """The tools under test in a temporary checkout of their own, whose .git holds only a detached HEAD at FIXED_HEAD
    (what lrcommon.head reads): the tests need neither git nor this source tree's .git, which CI's `git archive`
    copies do not have; the tools' requirement of a readable commit is unchanged (test_commit_without_git)."""
    d = tempfile.mkdtemp(prefix="longrun_checkout_")
    atexit.register(shutil.rmtree, d, True)
    shutil.copytree(os.path.join(SRC_REPO, "tools", "longrun"), os.path.join(d, "tools", "longrun"),
                    ignore=shutil.ignore_patterns("__pycache__"))
    for rel in (("tools", "gcp", "wrf_ref_run.py"), ("tests", "tools", "fake_wrf_exe.py")):
        os.makedirs(os.path.join(d, *rel[:-1]), exist_ok=True)
        shutil.copy2(os.path.join(SRC_REPO, *rel), os.path.join(d, *rel))
    os.makedirs(os.path.join(d, ".git"))
    with open(os.path.join(d, ".git", "HEAD"), "w") as f:
        f.write(FIXED_HEAD + "\n")
    return d


REPO = checkout_fixture()
sys.path.insert(0, os.path.join(REPO, "tools", "longrun"))
import lrcommon  # noqa: E402


def times(ds):
    return [bytes(np.asarray(t)).decode() for t in ds["Times"][:]]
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

    STRAIGHT = "straight/run_LR/wrfout_d01_2026-10-12_00:00:00"

    def jobs(self, env=None, straight_env=None, seed=None, env2=None):
        """the straight run and job 1 (parts 0-1), job 2 (parts 2-3, from job 1's wrfrst at 12 h; `seed(path)` may
        change that copy first): j1, j2."""
        r = self.ref(os.path.join(self.d, "straight"), self.base, [], straight_env if straight_env is not None else env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        r = self.ref(os.path.join(self.d, "j1"), self.base, ["run.segment=21600", "run.parts=0-1"], env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        j1 = os.path.join(self.d, "j1", "run_LR")
        self.assertEqual(sorted(f for f in os.listdir(j1) if f.startswith("wrfrst")),
                         ["wrfrst_d01_2026-10-12_06:00:00", "wrfrst_d01_2026-10-12_12:00:00"])
        b2 = os.path.join(self.d, "base2")
        shutil.copytree(self.base, b2)
        s = os.path.join(b2, "wrfrst_d01_2026-10-12_12:00:00")
        shutil.copyfile(os.path.join(j1, "wrfrst_d01_2026-10-12_12:00:00"), s)
        if seed:
            seed(s)
        r = self.ref(os.path.join(self.d, "j2"), b2, ["run.segment=21600", "run.parts=2-3"], env2 or env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        j2 = os.path.join(self.d, "j2", "run_LR")
        self.assertFalse(any(os.path.islink(os.path.join(j2, f)) for f in os.listdir(j2) if f.startswith("wrfrst")))
        return j1, j2

    def assemble(self, dirs, *opts):
        out = os.path.join(self.d, "out")
        return subprocess.run([sys.executable, ASSEMBLE, out, self.base] + dirs + list(opts),
                              capture_output=True, text=True), out

    def chain(self, env=None, **kw):
        j1, j2 = self.jobs(env, **kw)
        return self.assemble([j2, j1], "--check", os.path.join(self.d, self.STRAIGHT))

    def failed(self, r, out, *lines):
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("ASSEMBLE FAILED", r.stdout)
        self.assertFalse(os.path.exists(out), "a failed assembly left its output")
        for x in lines:
            self.assertIn(x, r.stdout)

    def forge(self, d, name, change):  # change an output file and record it in the manifest (a forger's edit)
        p = os.path.join(d, name)
        if change:
            change(p)
        with open(os.path.join(d, "longrun_manifest.json")) as f:
            m = json.load(f)
        if os.path.exists(p):
            with open(p, "rb") as f:
                m["outputs"][name] = hashlib.sha256(f.read()).hexdigest()
        else:
            del m["outputs"][name]
        with open(os.path.join(d, "longrun_manifest.json"), "w") as f:
            json.dump(m, f)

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
        cmp = [sys.executable, os.path.join(REPO, "tools", "longrun", "compare_straight.py"),
               os.path.join(self.d, self.STRAIGHT), os.path.join(out, "wrfout_d01_2026-10-12_00:00:00")]
        r = subprocess.run(cmp + ["--frames", "9"], capture_output=True, text=True)  # (kaggle_straight.sh's check)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        r = subprocess.run(cmp + ["--frames", "17"], capture_output=True, text=True)  # a shorter straight run
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("9 frames, 17 due", r.stdout)
        with netCDF4.Dataset(os.path.join(out, "wrfout_d01_2026-10-12_00:00:00"), "a") as ds:
            ds["X"][8] = ds["X"][8] + 1e-12
        r = subprocess.run(cmp + ["--frames", "9"], capture_output=True, text=True)
        self.assertIn("FAIL 2026-10-13_00:00:00: DIFFERS X", r.stdout)

    def test_restart_bug_fails(self):
        r, out = self.chain({"FAKE_RESTART_BUG": "1"})
        self.failed(r, out, "FAIL OVERLAP")

    def test_delayed_divergence(self):  # only H differs after the restart at 12 h: the overlap frame (15 h) agrees,
        r, out = self.chain(None, env2={"FAKE_DELAYED_BUG": "12"})  # the straight run's 24 h frame does not
        self.failed(r, out, "FAIL CHECK d01 2026-10-13_00:00:00")
        self.assertNotIn("FAIL OVERLAP", r.stdout)

    def test_manifests(self):
        j1, j2 = self.jobs()
        ref = os.path.join(self.d, self.STRAIGHT)
        r, out = self.assemble([j1], "--check", ref)  # a missing job (the last dispatch left out)
        self.failed(r, out, "FAIL MANIFEST parts [0, 1] cover 0..3")
        os.rename(os.path.join(j2, "longrun_manifest.json"), os.path.join(self.d, "m2"))  # a failed job: no manifest
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "FAIL MANIFEST " + j2 + ": missing")
        os.rename(os.path.join(self.d, "m2"), os.path.join(j2, "longrun_manifest.json"))
        with open(os.path.join(j2, "wrfout_d01_2026-10-12_15:00:00"), "r+b") as f:  # an output changed after the job
            f.seek(-1, 2)
            f.write(b"\x01")
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "FAIL MANIFEST " + j2 + ": parts 2-3")
        self.forge(j2, "wrfout_d01_2026-10-12_15:00:00", None)
        shutil.copyfile(os.path.join(j1, "wrfrst_d01_2026-10-12_06:00:00"), os.path.join(j2, "wrfrst_d01_2026-10-12_09:00:00"))
        r, out = self.assemble([j1, j2])  # a file the job did not write
        self.failed(r, out, "DIFFER (missing, extra or changed: wrfrst_d01_2026-10-12_09:00:00")

    def test_chain_seed(self):  # job 2 resumed from a wrfrst file job 1 did not write
        def seed(p):
            with netCDF4.Dataset(p, "a") as ds:
                ds["X"][0] = ds["X"][0]  # the same values: the run agrees, the file's bytes do not
                ds.NOTE = "changed"
        j1, j2 = self.jobs(seed=seed)
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "FAIL MANIFEST chain")

    def test_parts_schedule(self):
        j1, j2 = self.jobs()

        def xtime(p):
            with netCDF4.Dataset(p, "a") as ds:
                ds["XTIME"][1] = ds["XTIME"][1] + 1
        self.forge(j1, "wrfout_d01_2026-10-12_00:00:00", xtime)
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "FAIL PARTS d01 part 0 wrfout_d01_2026-10-12_00:00:00: XTIME")

    def test_parts_origin_and_frames(self):
        j1, j2 = self.jobs()

        def origin(p):
            with netCDF4.Dataset(p, "a") as ds:
                ds.SIMULATION_START_DATE = "2026-10-12_12:00:00"

        def frame(p):
            with netCDF4.Dataset(p, "a") as ds:
                ds["Times"][2] = np.frombuffer(b"2026-10-13_01:00:00", dtype="S1")
        self.forge(j2, "wrfout_d01_2026-10-12_15:00:00", origin)
        self.forge(j2, "wrfout_d01_2026-10-12_21:00:00", frame)
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "part 2 wrfout_d01_2026-10-12_15:00:00: SIMULATION_START_DATE 2026-10-12_12:00:00",
                    "part 3 wrfout_d01_2026-10-12_21:00:00: frames")

    def test_rst_inventory_and_precision(self):
        j1, j2 = self.jobs()
        r, out = self.assemble([j1, j2], "--precision", "4")  # a real*8 run checked as real*4
        self.failed(r, out, "FAIL RST wrfrst_d01_2026-10-12_06:00:00: floating variables not all 4-byte")
        self.forge(j1, "wrfrst_d01_2026-10-12_06:00:00", os.remove)
        r, out = self.assemble([j1, j2], "--precision", "8")
        self.failed(r, out, "FAIL RST 3 files, 4 due: missing ['wrfrst_d01_2026-10-12_06:00:00']")

    def test_checks_not_vacuous(self):
        j1, j2 = self.jobs()
        ref = os.path.join(self.d, self.STRAIGHT)
        r, out = self.assemble([j1, j2], "--check", ref, "--check-frames", "9")
        self.assertEqual(r.returncode, 0, r.stdout)
        shutil.rmtree(out)
        r, out = self.assemble([j1, j2], "--check", ref, "--check-frames", "25")  # a shorter reference
        self.failed(r, out, "FAIL CHECK d01 " + ref + ": 9 frames, 25 due")
        empty = os.path.join(self.d, "e", "wrfout_d01_2026-10-12_00:00:00")
        os.makedirs(os.path.dirname(empty))
        with netCDF4.Dataset(ref) as a, netCDF4.Dataset(empty, "w") as b:  # no frame
            for k, v in a.dimensions.items():
                b.createDimension(k, None if v.isunlimited() else len(v))
            for k, v in a.variables.items():
                b.createVariable(k, v.dtype, v.dimensions)
        r, out = self.assemble([j1, j2], "--check", empty)
        self.failed(r, out, "FAIL CHECK d01 " + empty + ": 0 frames")
        other = os.path.join(self.d, "e", "wrfout_d02_2026-10-12_00:00:00")
        shutil.copyfile(ref, other)
        r, out = self.assemble([j1, j2], "--check", other)  # a domain the run does not have: not skipped
        self.failed(r, out, "FAIL CHECK " + other + ": no domain d01..d01")

    def test_fields_inventory(self):  # Y left out of every part's history: the parts agree with each other
        j1, j2 = self.jobs({"FAKE_NO_Y": "1"}, straight_env={})
        ref = os.path.join(self.d, self.STRAIGHT)
        r, out = self.assemble([j1, j2], "--check", ref)
        self.failed(r, out, "FAIL CHECK d01 " + ref + ": model fields DIFFER ['Y']")
        r, out = self.assemble([j1, j2], "--same-vars-as", ref)
        self.failed(r, out, "FAIL VARS d01: 1 model fields DIFFER from " + ref)

    def test_wrf_failures(self):  # wrf.exe's exit status and log: no manifest, the reference run fails
        for env, line in (({"FAKE_FAIL": "1"}, "exit status 1"), ({"FAKE_SILENT": "1"}, "empty, no SUCCESS"),
                          ({"FAKE_EXIT": "3"}, "exit status 3")):
            dest = os.path.join(self.d, "f" + "".join(env))
            r = self.ref(dest, self.base, ["run.segment=21600", "run.parts=0-1"], env)
            self.assertEqual(r.returncode, 1, (env, r.stdout))
            self.assertIn(line, r.stdout)
            self.assertFalse(os.path.exists(os.path.join(dest, "run_LR", "longrun_manifest.json")))
            r = self.ref(os.path.join(self.d, "s" + "".join(env)), self.base, [], env)  # a straight run too
            self.assertEqual(r.returncode, 1, (env, r.stdout))
            self.assertIn(line, r.stdout)

    def test_output_dir_safe(self):  # an existing OUT, or a directory named like an old temporary one, is not removed
        j1, j2 = self.jobs()
        out = os.path.join(self.d, "out")
        for d in (out, out + ".partial"):
            os.makedirs(d)
            with open(os.path.join(d, "keep.txt"), "w") as f:
                f.write("unrelated\n")
        r, _ = self.assemble([j1, j2])
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("exists (--replace to replace it)", r.stdout)
        r, _ = self.assemble([j1, j2], "--precision", "4", "--replace")  # fails: OUT kept as it was
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertTrue(os.path.exists(os.path.join(out, "keep.txt")))
        r, _ = self.assemble([j1, j2], "--replace")
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertFalse(os.path.exists(os.path.join(out, "keep.txt")))
        self.assertTrue(os.path.exists(os.path.join(out + ".partial", "keep.txt")))
        self.assertEqual([f for f in os.listdir(self.d) if ".assemble-" in f or ".old-" in f], [])

    def test_expected_schedule_and_provenance(self):  # a consistent run of another length is not the one asked for
        j1, j2 = self.jobs()
        for opts, line in ((["--expect-run", "172800"], "FAIL MANIFEST run 86400 s, 172800 s expected"),
                           (["--expect-segment", "43200"], "FAIL MANIFEST segment 21600 s, 43200 s expected"),
                           (["--expect-history", "3600"], "FAIL MANIFEST history 10800 s, 3600 s expected"),
                           (["--expect-restart", "43200"], "FAIL MANIFEST restart 21600 s, 43200 s expected"),
                           (["--src", "0" * 40], "FAIL MANIFEST tools commit"),
                           (["--require-preload"], "FAIL MANIFEST LD_PRELOAD none"),
                           (["--stage-a"], "FAIL MANIFEST BASE")):
            r, out = self.assemble([j1, j2], *opts)
            self.failed(r, out, line)
        r, out = self.assemble([j1, j2], "--expect-run", "86400", "--expect-segment", "21600", "--expect-history",
                               "10800", "--expect-restart", "21600", "--src", lrcommon.head(REPO))
        self.assertEqual(r.returncode, 0, r.stdout)

    def test_inputs_include_tables(self):  # job 2 ran with another table than BASE's: its inputs differ
        def seed(p):
            with open(os.path.join(os.path.dirname(p), "TABLE.TBL"), "a") as f:
                f.write("changed\n")
        j1, j2 = self.jobs(seed=seed)
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "FAIL MANIFEST inputs: DIFFERS between jobs")

    def test_rst_contents(self):
        j1, j2 = self.jobs()

        def clock(p):  # a wrfrst file named 06:00 holding another time
            with netCDF4.Dataset(p, "a") as ds:
                ds["Times"][0] = np.frombuffer(b"2026-10-12_05:00:00", dtype="S1")
                ds["XTIME"][0] = 300
        self.forge(j1, "wrfrst_d01_2026-10-12_06:00:00", clock)
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "FAIL RST wrfrst_d01_2026-10-12_06:00:00: Times ['2026-10-12_05:00:00']; XTIME [300.0]")

    def test_rst_without_floats(self):  # --precision with no floating variable at all is not a pass
        j1, j2 = self.jobs()

        def ints(p):
            with netCDF4.Dataset(p) as a:
                t, x, sim = times(a), float(a["XTIME"][0]), a.SIMULATION_START_DATE
            os.remove(p)
            with netCDF4.Dataset(p, "w") as b:
                b.createDimension("Time", None)
                b.createDimension("DateStrLen", 19)
                b.createVariable("Times", "S1", ("Time", "DateStrLen"))[0] = np.frombuffer(t[0].encode(), dtype="S1")
                b.createVariable("XTIME", "i4", ("Time",))[0] = int(x)
                b.SIMULATION_START_DATE = sim
        self.forge(j2, "wrfrst_d01_2026-10-13_00:00:00", ints)
        r, out = self.assemble([j1, j2], "--precision", "8")
        self.failed(r, out, "FAIL RST wrfrst_d01_2026-10-13_00:00:00: floating variables not all 8-byte: none")

    def test_extra_domain(self):  # a d02 history file in a job (and its manifest), with --domains 1
        j1, j2 = self.jobs()
        shutil.copyfile(os.path.join(j2, "wrfout_d01_2026-10-12_15:00:00"), os.path.join(j2, "wrfout_d02_2026-10-12_15:00:00"))
        self.forge(j2, "wrfout_d02_2026-10-12_15:00:00", None)
        r, out = self.assemble([j1, j2])
        self.failed(r, out, "DIFFER (missing, extra or changed: wrfout_d02_2026-10-12_15:00:00")

    def test_reference_schedule(self):  # a reference of 9 copies of the first frame: 9 frames, each "identical"
        j1, j2 = self.jobs()
        ref = os.path.join(self.d, self.STRAIGHT)
        dup = os.path.join(self.d, "e", "wrfout_d01_2026-10-12_00:00:00")
        os.makedirs(os.path.dirname(dup))
        with netCDF4.Dataset(ref) as a, netCDF4.Dataset(dup, "w") as b:
            a.set_auto_maskandscale(False)
            for k, v in a.dimensions.items():
                b.createDimension(k, None if v.isunlimited() else len(v))
            for k, v in a.variables.items():
                b.createVariable(k, v.dtype, v.dimensions)
                for i in range(9):
                    b[k][i] = a[k][0]
        r, out = self.assemble([j1, j2], "--check", dup, "--check-frames", "9")
        self.failed(r, out, "NOT the run's first 9")
        r, out = self.assemble([j1, j2])
        self.assertEqual(r.returncode, 0, r.stdout)
        cmp = [sys.executable, os.path.join(REPO, "tools", "longrun", "compare_straight.py"), dup,
               os.path.join(out, "wrfout_d01_2026-10-12_00:00:00"), "--frames", "9"]
        r = subprocess.run(cmp, capture_output=True, text=True)
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("not " + os.path.join(out, "wrfout_d01_2026-10-12_00:00:00") + "'s first 9 in order", r.stdout)

    def test_same_vars_as(self):
        j1, j2 = self.jobs({"FAKE_HIST_F4": "1"}, straight_env={})  # history X float32, the straight run's float64
        ref = os.path.join(self.d, self.STRAIGHT)
        r, out = self.assemble([j1, j2], "--same-vars-as", ref)
        self.failed(r, out, "FAIL VARS d01: 2 model fields DIFFER from " + ref + ": ['X']")
        other = os.path.join(self.d, "e", "wrfout_d02_2026-10-12_00:00:00")
        os.makedirs(os.path.dirname(other))
        shutil.copyfile(ref, other)
        r, out = self.assemble([j1, j2], "--same-vars-as", other)  # a domain the run does not have: not skipped
        self.failed(r, out, "FAIL VARS " + other + ": no domain d01..d01")

    def test_commit_without_git(self):  # the workflow's container: no git program
        bin_ = os.path.join(self.d, "bin")  # PATH: /usr/bin without git
        os.makedirs(bin_)
        for f in os.listdir("/usr/bin"):
            if not f.startswith("git"):
                os.symlink(os.path.join("/usr/bin", f), os.path.join(bin_, f))
        self.assertIsNone(shutil.which("git", path=bin_))
        dest = os.path.join(self.d, "ng")
        r = self.ref(dest, self.base, ["run.segment=21600", "run.parts=0-1"], {"PATH": bin_})
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        with open(os.path.join(dest, "run_LR", "longrun_manifest.json")) as f:
            self.assertEqual(json.load(f)["src"], lrcommon.head(REPO))
        tools = os.path.join(self.d, "copy", "tools")  # the tools outside a checkout: no commit, no manifest
        os.makedirs(os.path.join(tools, "gcp"))
        shutil.copytree(os.path.join(REPO, "tools", "longrun"), os.path.join(tools, "longrun"))
        shutil.copyfile(REF_RUN, os.path.join(tools, "gcp", "wrf_ref_run.py"))
        dest = os.path.join(self.d, "nc")
        r = subprocess.run([sys.executable, os.path.join(tools, "gcp", "wrf_ref_run.py"), self.d, dest, FAKE, "LR",
                            self.base] + SETS + ["run.segment=21600", "run.parts=0-1"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("the tools' commit cannot be read", r.stdout)
        self.assertFalse(os.path.exists(os.path.join(dest, "run_LR", "longrun_manifest.json")))

    def test_upto(self):  # the early check: parts 0-1 of 0-3, the straight run's first frames
        r = self.ref(os.path.join(self.d, "straight"), self.base, [])
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        r = self.ref(os.path.join(self.d, "j1"), self.base, ["run.segment=21600", "run.parts=0-1"])
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("run_LR PART 0: 32400 s simulated", r.stdout)  # 6 h + the 3 h overlap
        j1 = os.path.join(self.d, "j1", "run_LR")
        with open(os.path.join(j1, "longrun_manifest.json")) as f:
            self.assertEqual(sorted(json.load(f)["part_wall_s"]), ["0", "1"])
        ref = os.path.join(self.d, self.STRAIGHT)
        r, out = self.assemble([j1], "--upto", "1", "--check", ref, "--check-frames", "9")
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn("OVERLAP d01 2026-10-12_09:00:00", r.stdout)
        self.assertIn("RST 2 files, 2 due", r.stdout)
        self.assertIn("STEP d01 6 frames 2026-10-12_00:00:00 .. 2026-10-12_15:00:00", r.stdout)
        self.assertIn("6/6 frames identical (4 variables), the first 6 of its 9 (parts 0-1)", r.stdout)
        self.assertIn("(parts 0-1 of 0-3: the early check)", r.stdout)
        shutil.rmtree(out)
        r, out = self.assemble([j1], "--check", ref)  # without --upto: the whole run is due
        self.failed(r, out, "FAIL MANIFEST parts [0, 1] cover 0..3")
        r, out = self.assemble([j1], "--upto", "3")  # the last part is no early check
        self.failed(r, out, "FAIL MANIFEST --upto 3: not within 0-2")
        r, out = self.assemble([j1], "--upto", "2")  # part 2 missing
        self.failed(r, out, "FAIL MANIFEST parts [0, 1] cover 0..2")
        bug = os.path.join(self.d, "jb")  # a restart that changes the state: the overlap fails within parts 0-1
        r = self.ref(bug, self.base, ["run.segment=21600", "run.parts=0-1"], {"FAKE_RESTART_BUG": "1"})
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        r, out = self.assemble([os.path.join(bug, "run_LR")], "--upto", "1", "--check", ref)
        self.failed(r, out, "FAIL OVERLAP d01 2026-10-12_09:00:00", "FAIL CHECK")

    def test_contents_recursive(self):  # lrcommon contents / verify: subdirectories (base_LRKAGGLE/lib) included
        d = os.path.join(self.d, "k")
        os.makedirs(os.path.join(d, "lib"))
        for f in ("wrf_r8.exe", "lib/libm.so.6"):
            with open(os.path.join(d, f), "w") as g:
                g.write(f)
        self.assertEqual(sorted(lrcommon.contents(d)), ["lib/libm.so.6", "wrf_r8.exe"])
        self.assertEqual(lrcommon.verify(d), [])
        with open(os.path.join(d, "lib", "libm.so.6"), "a") as g:
            g.write("x")
        self.assertEqual(lrcommon.verify(d), [f"{d}: changed lib/libm.so.6"])
        os.remove(os.path.join(d, "lib", "libm.so.6"))
        os.symlink("/etc/hostname", os.path.join(d, "lib", "libm.so.6"))  # a link in its place
        self.assertEqual(lrcommon.verify(d), [f"{d}: changed lib/libm.so.6"])
        with open(os.path.join(d, "lib", "extra.so"), "w") as g:
            g.write("x")
        self.assertIn(f"{d}: extra lib/extra.so", lrcommon.verify(d))

    def test_preload_missing(self):  # LD_PRELOAD naming a missing library (ld.so would only warn)
        r = self.ref(os.path.join(self.d, "p"), self.base, ["run.segment=21600", "run.parts=0-1"],
                     {"LD_PRELOAD": os.path.join(self.d, "libmvec_intel.so")})
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("libmvec_intel.so']: missing", r.stdout)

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
        r = self.ref(os.path.join(self.d, "e"), self.base, ["run.segment=21600", "run.parts="])
        self.assertEqual(r.returncode, 1)
        self.assertIn("run.parts=: not A or A-B", r.stdout)


DISPATCH = os.path.join(REPO, "tools", "longrun", "dispatch.sh")
HEAD = lrcommon.head(REPO)
assert HEAD == FIXED_HEAD
LIBM = next((p for p in ("/lib/x86_64-linux-gnu/libm.so.6", "/usr/lib/x86_64-linux-gnu/libm.so.6", "/lib64/libm.so.6",
                         "/usr/lib64/libm.so.6") if os.path.exists(p)), None)  # a harmless LD_PRELOAD library
DISPATCH_GH = r'''#!/usr/bin/env python3
import os, sys
a, mode = sys.argv[1:], os.environ.get("FAKE_GH_MODE", "")
with open(os.environ["FAKE_GH_LOG"], "a") as f:
    f.write(" ".join(a) + "\n")
if a[0] == "api" and "/commits/" in a[1]:
    sys.exit(1) if mode == "nocommit" else print(a[1].rsplit("/", 1)[1])
elif a[0] == "api" and "/releases/tags/" in a[1]:
    print(7)
elif a[0] == "api":
    if mode == "listfail":
        sys.exit(1)
    print("lr7a-refs.tar.part000")
    if mode == "exists":
        print("lr7b1-refs.tar.part000")
'''


@unittest.skipUnless(shutil.which("curl") and shutil.which("split") and LIBM, "curl / split / libm")
class Workflow(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp(prefix="longrun_wf_")
        self.rel = os.path.join(self.d, "release")
        os.makedirs(self.rel)
        ci = os.path.join(self.d, "ci", ".github", "workflows")  # the gated wrfref workflow's checkout (/w/ci)
        os.makedirs(ci)
        with open(os.path.join(ci, "wrfref.yml"), "w") as f:
            f.write("name: wrfref\n# wrfref-gate: 2\n")
        wrf = os.path.join(self.d, "wrf")  # /w/wrf/wrf_FL.exe
        os.makedirs(wrf)
        for fl in ("r8", "r4"):
            os.symlink(FAKE, os.path.join(wrf, f"wrf_{fl}.exe"))
        self.env = dict(os.environ, LD_PRELOAD=LIBM, SRC=HEAD, LR_SRC=REPO, LR_CI=os.path.join(self.d, "ci"),
                        LR_WRF=wrf)
        self.sets = self.text("sets").split()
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
            with open(os.path.join(b, "stage_a.json"), "w") as f:  # prep_stage_a.sh's record (its keys used here)
                json.dump({"flavor": fl, "src": HEAD, "wrf_exe": lrcommon.sha256(os.path.realpath(FAKE)),
                           "preload": lrcommon.sha256(LIBM)}, f)
            lrcommon.contents(b)
        self.publish("lr7a", a, ["base_LR7_r8", "base_LR7_r4"])

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def text(self, *args, src=None):
        return subprocess.run(["bash", DISPATCH, "text"] + [str(x) for x in args], capture_output=True, text=True,
                              check=True, env=dict(self.env, SRC=src or HEAD)).stdout

    def publish(self, tag, d, dirs, size="40k", inventory=True):
        """the workflow's assets step: the directories' tar in parts, then (last) the completion inventory"""
        tar = subprocess.run(["tar", "cf", "-", "-C", d] + dirs, capture_output=True, check=True).stdout
        subprocess.run(["split", "-b", size, "-d", "-a", "3", "-", os.path.join(self.rel, f"{tag}-refs.tar.part")],
                       input=tar, check=True)
        if inventory:
            with open(os.path.join(self.rel, f"{tag}-refs_parts.txt"), "w") as f:
                for n in sorted(x for x in os.listdir(self.rel) if x.startswith(f"{tag}-refs.tar.part")):
                    f.write(f"{n} {os.path.getsize(os.path.join(self.rel, n))} "
                            f"{lrcommon.sha256(os.path.join(self.rel, n))}\n")

    def prep(self, text, w, **env):
        e = dict(self.env, LR_URL="file://" + self.rel, LR_W=w)
        e.update(env)
        return subprocess.run(["bash", "-e", "-c", text], cwd=w, capture_output=True, text=True, env=e)

    def prep_b(self, tag, a, prev, text=None, **env):
        w = os.path.join(self.d, tag, "wrf_runs")
        os.makedirs(w)
        return self.prep(text or self.text("b", a, prev), w, **env), w

    def dispatch(self, tag, a, b, prev, env=None, ok=True, fl_env=None):
        r, w = self.prep_b(tag, a, prev)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        for fl in ("r8", "r4"):  # the refs lines (wrfref.yml: wrf_ref_run.py /w/data $W wrf_FL.exe NAME BASE SETS)
            r = subprocess.run([sys.executable, REF_RUN, w, w, FAKE, f"LR7_{fl}", os.path.join(w, f"in_LR7_{fl}")]
                               + self.sets + [f"run.parts={a}-{b}"], capture_output=True, text=True,
                               env=dict(self.env, FAKE_PRECISION=fl[1], **(env or {}), **((fl_env or {}).get(fl, {}))))
            self.assertEqual(r.returncode, 0 if ok else 1, r.stdout + r.stderr)
        self.publish(tag, w, ["run_LR7_r8", "run_LR7_r4"])  # (wrfref.yml publishes a failed job's run dirs too)
        return w

    PLAN = (("lr7b1", 0, 0, "-"), ("lr7b2", 1, 4, "lr7b1"), ("lr7b3", 5, 13, "lr7b2"))

    def ref72(self):  # the straight 72 h reference (long72_data.tar's run_P4_72h_r8)
        data = os.path.join(self.d, "data", "wrf_runs")
        r = subprocess.run([sys.executable, REF_RUN, data, data, FAKE, "P4_72h_r8",
                            os.path.join(self.d, "a", "base_LR7_r8"), "time_control.run_seconds=259200",
                            "time_control.history_interval_s=10800", "run.steps=0"], capture_output=True, text=True,
                           env=self.env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def week(self, tags="lr7b3 lr7b1 lr7b2", plan=PLAN, **kw):
        for tag, a, b, prev in plan:
            self.dispatch(tag, a, b, prev, **kw.get(tag, {}))
        self.ref72()
        w = os.path.join(self.d, "c", "wrf_runs")
        os.makedirs(w)
        return self.prep(self.text("c", tags), w, LR_C=os.path.join(self.d, "c", "lrc"),
                         LR_DATA=os.path.join(self.d, "data")), w

    def early(self, **kw):  # parts 0 and 1 alone (lr7b1, lr7b2), then the early check of both precisions
        for tag, a, prev in (("lr7b1", 0, "-"), ("lr7b2", 1, "lr7b1")):
            self.dispatch(tag, a, a, prev, **kw.get(tag, {}))
        self.ref72()
        w = os.path.join(self.d, "e", "wrf_runs")
        os.makedirs(w)
        return self.prep(self.text("e", "lr7b1 lr7b2", 1), w, LR_C=os.path.join(self.d, "e", "lrc"),
                         LR_DATA=os.path.join(self.d, "data")), w

    def test_early_check(self):
        r, w = self.early()
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(r.stdout.count("ASSEMBLE OK"), 2, r.stdout)
        self.assertEqual(r.stdout.count("OVERLAP d01 2026-10-12_15:00:00"), 2, r.stdout)  # the one boundary, r8 and r4
        self.assertIn("10/10 frames identical (4 variables), the first 10 of its 25 (parts 0-1)", r.stdout)
        self.assertIn("VARS d01", r.stdout)
        self.assertIn("EARLY CHECK OK: parts 0-1", r.stdout)
        self.assertEqual(os.listdir(w), [])  # nothing to publish

    def test_early_check_catches_restart_bug(self):  # caught after 2 dispatches, not after the week
        r, w = self.early(lr7b2={"env": {"FAKE_RESTART_BUG": "1"}})
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("FAIL OVERLAP d01 2026-10-12_15:00:00", r.stdout)
        self.assertIn("FAIL CHECK", r.stdout)
        self.assertNotIn("EARLY CHECK OK", r.stdout)

    def test_early_check_r4_only(self):  # real*4's boundary alone differs: the early check fails too
        r, w = self.early(lr7b2={"fl_env": {"r4": {"FAKE_RESTART_BUG": "1e-3"}}})
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertEqual(r.stdout.count("ASSEMBLE OK"), 1, r.stdout)
        self.assertNotIn("EARLY CHECK OK", r.stdout)

    def test_budget(self):
        b = lambda *a: subprocess.run(["bash", DISPATCH, "budget"] + [str(x) for x in a], capture_output=True,
                                      text=True, env=self.env)
        r = b(6500, 20)  # 7.2 min per simulated hour: two parts per dispatch
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("dispatch.sh b lr7b3 2 3 lr7b2 --run", r.stdout)
        self.assertIn("dispatch.sh b lr7b8 12 13 lr7b7 --run", r.stdout)
        self.assertIn('dispatch.sh c lr7c "lr7b1 lr7b2 lr7b3 lr7b4 lr7b5 lr7b6 lr7b7 lr7b8" --run', r.stdout)
        self.assertIn("207 simulated h", r.stdout)
        r = b(9000)  # 10 min per simulated hour: one part per dispatch
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("dispatch.sh b lr7b3 2 2 lr7b2 --run", r.stdout)
        self.assertNotIn("lr7b3 2 3", r.stdout)
        r = b(18000)  # 20 min per simulated hour: a 15 h part does not fit a job
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("does not fit", r.stderr)

    def test_week(self):
        r, w = self.week()
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertEqual(r.stdout.count("ASSEMBLE OK"), 2, r.stdout)
        self.assertEqual(r.stdout.count("OVERLAP d01"), 26, r.stdout)  # 13 part boundaries in each precision
        self.assertIn("25/25 frames identical", r.stdout)
        self.assertIn(f"MANIFEST tools commit {HEAD}", r.stdout)
        self.assertIn("MANIFEST wrf.exe and tools commit those of stage A's record", r.stdout)
        for fl in ("R8", "R4"):
            o = os.path.join(w, f"base_LR7{fl}")
            with netCDF4.Dataset(os.path.join(o, "wrfout_d01_2026-10-12_00:00:00")) as ds:
                self.assertEqual(len(ds["Times"]), 57)
            self.assertEqual(len([f for f in os.listdir(o) if f.startswith("wrfrst_d01_")]), 14)
            with open(os.path.join(o, "namelist.input")) as f:
                self.assertIn("run_seconds = 604800", f.read())
            self.assertEqual(lrcommon.verify(o), [])  # its contents.json (make_data_tar.py checks against it)

    def test_week_restart_bug(self):
        r, w = self.week(lr7b2={"env": {"FAKE_RESTART_BUG": "1"}})
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("FAIL OVERLAP", r.stdout)
        self.assertIn("FAIL CHECK", r.stdout)
        self.assertEqual(os.listdir(w), [])  # nothing for the workflow to publish

    def test_week_r4_only_failure(self):  # real*8 assembles; real*4 does not: neither is published
        r, w = self.week(lr7b2={"fl_env": {"r4": {"FAKE_RESTART_BUG": "1e-3"}}})  # (seen in single precision)
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertEqual(r.stdout.count("ASSEMBLE OK"), 1, r.stdout)
        self.assertEqual(os.listdir(w), [])

    def test_week_missing_last_dispatch(self):  # parts 0..12 present (through hour 159 with the overlap), 13 left out
        plan = self.PLAN[:2] + (("lr7b3", 5, 12, "lr7b2"), ("lr7b4", 13, 13, "lr7b3"))
        r, w = self.week("lr7b1 lr7b2 lr7b3", plan)
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("FAIL MANIFEST parts [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12] cover 0..13", r.stdout)
        self.assertEqual(os.listdir(w), [])

    def test_failed_dispatch_not_chained(self):  # lr7b1's wrf.exe printed SUCCESS, then exited 3: seed, no manifest
        w = self.dispatch("lr7b1", 0, 0, "-", {"FAKE_EXIT": "3"}, ok=False)
        self.assertTrue(os.path.exists(os.path.join(w, "run_LR7_r8", "wrfrst_d01_2026-10-12_12:00:00")))
        self.assertFalse(os.path.exists(os.path.join(w, "run_LR7_r8", "longrun_manifest.json")))
        r, _ = self.prep_b("lr7b2", 1, "lr7b1")
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("longrun_manifest.json", r.stdout + r.stderr)

    def test_prev_checked(self):
        w = self.dispatch("lr7b1", 0, 1, "-")  # parts 0-1: wrfrst files at 12 h and 24 h
        r, _ = self.prep_b("lr7b2", 1, "lr7b1")  # its 12 h seed exists, but lr7b1 ran part 1 too
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("PREV's parts [0, 1] do not end at 0", r.stdout)
        f = os.path.join(w, "run_LR7_r8", "wrfrst_d01_2026-10-13_00:00:00")
        with netCDF4.Dataset(f, "a") as ds:  # another run's wrfrst file of the same time
            ds.NOTE = "another run"
        self.publish("lr7bx", w, ["run_LR7_r8", "run_LR7_r4"])
        r, _ = self.prep_b("lr7b3", 2, "lr7bx")
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("wrfrst_d01_2026-10-13_00:00:00 is not the one PREV wrote", r.stdout)
        r, _ = self.prep_b("lr7b4", 1, "-")  # part 1 without PREV
        self.assertIn("A=1 without PREV", r.stdout)
        r, _ = self.prep_b("lr7b5", 0, "lr7b1")  # part 0 with one
        self.assertIn("A=0 with PREV=lr7b1", r.stdout)
        r, _ = self.prep_b("lr7b6", 2, "lr7b1")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("commit, inputs and wrfrst_d01_2026-10-13_00:00:00 verified", r.stdout)

    def test_prep_gates(self):  # stage B / C refuse to start (nothing made) after these
        setup = os.path.join(self.d, "setup.out")
        with open(setup, "w") as f:
            f.write("SETUP libmvec_intel.so\n")
        r, w = self.prep_b("lr7g1", 0, "-", LR_SETUP=setup)  # the workflow's libmvec_intel.so build failed
        self.assertIn("workflow setup failed", r.stdout)
        self.assertEqual(os.listdir(w), [])
        r, w = self.prep_b("lr7g2", 0, "-", LD_PRELOAD="")  # no preload
        self.assertIn("LD_PRELOAD unset: missing", r.stdout)
        other = "0" * 40
        r, w = self.prep_b("lr7g3", 0, "-", text=self.text("b", 0, "-", src=other))  # a checkout that is not SRC
        self.assertIn(f"not {other}", r.stdout)
        self.assertEqual(os.listdir(w), [])
        c = os.path.join(self.d, "g", "wrf_runs")
        os.makedirs(c)
        r = self.prep(self.text("c", "lr7b1"), c, LR_SETUP=setup, LR_C=os.path.join(self.d, "g", "lrc"))
        self.assertIn("workflow setup failed", r.stdout)
        t = os.path.join(self.d, "t")  # stage A's directories changed after its record (contents.json)
        shutil.copytree(os.path.join(self.d, "a"), t)
        with open(os.path.join(t, "base_LR7_r4", "TABLE.TBL"), "a") as f:
            f.write("changed\n")
        self.publish("lr7t", t, ["base_LR7_r8", "base_LR7_r4"])
        r, w = self.prep_b("lr7g4", 0, "-", text=self.text("b", 0, "-").replace("STAGEA=lr7a", "STAGEA=lr7t"))
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("changed TABLE.TBL", r.stdout)
        self.assertEqual([f for f in os.listdir(w) if f.startswith("in_")], [])  # r8 passed, r4 did not: neither
        # input directory (no reference line can start)
        ungated = os.path.join(self.d, "ci0", ".github", "workflows")  # the default branch's workflow (no --ref)
        os.makedirs(ungated)
        with open(os.path.join(ungated, "wrfref.yml"), "w") as f:
            f.write("name: wrfref\n")
        r, w = self.prep_b("lr7g5", 0, "-", LR_CI=os.path.join(self.d, "ci0"))
        self.assertIn("is not the gated one (wrfref-gate: 2): dispatched without --ref?", r.stdout)
        self.assertEqual(os.listdir(w), [])
        r = self.prep(self.text("c", "lr7b1"), c, LR_CI=os.path.join(self.d, "ci0"), LR_C=os.path.join(self.d, "g", "lrc"))
        self.assertIn("is not the gated one", r.stdout)
        other = os.path.join(self.d, "wrf2")  # this job's wrf.exe is not the one stage A recorded
        os.makedirs(other)
        for fl in ("r8", "r4"):
            shutil.copyfile(LIBM, os.path.join(other, f"wrf_{fl}.exe"))
        r, w = self.prep_b("lr7g6", 0, "-", LR_WRF=other)
        self.assertIn("STAGE A r8: wrf_exe", r.stdout)
        self.assertEqual([f for f in os.listdir(w) if f.startswith("in_")], [])
        pre = os.path.join(self.d, "pre.so")  # another preload library
        with open(pre, "w") as f:
            f.write("x")
        r, w = self.prep_b("lr7g7", 0, "-", LD_PRELOAD=pre)
        self.assertIn("STAGE A r8: preload", r.stdout)
        self.assertEqual([f for f in os.listdir(w) if f.startswith("in_")], [])

    def test_fetch_errors_fail(self):  # HTTP errors, missing or changed parts, no completion inventory
        self.publish("lr7h", os.path.join(self.d, "a"), ["base_LR7_r8", "base_LR7_r4"], size="4k")
        self.assertTrue(os.path.exists(os.path.join(self.rel, "lr7h-refs.tar.part002")))
        for p in sorted(os.listdir(self.rel)):
            if p.startswith("lr7h-"):
                shutil.copyfile(os.path.join(self.rel, p), os.path.join(self.rel, p.replace("lr7h", "lr7m")))
        os.remove(os.path.join(self.rel, "lr7m-refs.tar.part001"))
        with open(os.path.join(self.rel, "lr7m-refs_parts.txt")) as f:  # (lr7h's inventory names lr7h's parts)
            inv = f.read().replace("lr7h-", "lr7m-")
        with open(os.path.join(self.rel, "lr7m-refs_parts.txt"), "w") as f:
            f.write(inv)
        for p in sorted(os.listdir(self.rel)):  # lr7n: a part's byte changed, its size kept (an upload gone wrong)
            if p.startswith("lr7m-"):
                shutil.copyfile(os.path.join(self.rel, p), os.path.join(self.rel, p.replace("lr7m", "lr7n")))
        shutil.copyfile(os.path.join(self.rel, "lr7h-refs.tar.part001"), os.path.join(self.rel, "lr7n-refs.tar.part001"))
        with open(os.path.join(self.rel, "lr7n-refs_parts.txt"), "w") as f:
            f.write(inv.replace("lr7m-", "lr7n-"))
        with open(os.path.join(self.rel, "lr7n-refs.tar.part002"), "r+b") as f:
            b = f.read(1)
            f.seek(0)
            f.write(bytes([b[0] ^ 1]))
        self.publish("lr7u", os.path.join(self.d, "a"), ["base_LR7_r8", "base_LR7_r4"], inventory=False)  # stopped
        rel, fail = self.rel, []

        class H(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *a, **k):
                super().__init__(*a, directory=rel, **k)

            def do_GET(self):
                if any(self.path.endswith(x) for x in fail):
                    self.send_error(500)
                else:
                    super().do_GET()

            def log_message(self, *a):
                pass
        srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            url = f"http://127.0.0.1:{srv.server_address[1]}"
            for name, stage, f, line in (("ok", "lr7h", [], None), ("bad", "lr7h", ["lr7h-refs.tar.part001"],
                                                                   "fetch lr7h part001: 500"),
                                         ("gap", "lr7m", [], "fetch lr7m part001: 404"),
                                         ("flip", "lr7n", [], "fetch lr7n part002: not the inventory's size and sha256"),
                                         ("noinv", "lr7u", [], "fetch lr7u: no completion inventory lr7u-refs_parts.txt (404)")):
                fail[:] = f
                text = self.text("b", 0, "-").replace("STAGEA=lr7a", f"STAGEA={stage}")
                r, w = self.prep_b("h" + name, 0, "-", text=text, LR_URL=url)
                if line is None:
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
                else:
                    self.assertNotEqual(r.returncode, 0, r.stdout)
                    self.assertIn(line, r.stdout)
                    self.assertFalse(os.path.exists(os.path.join(w, "in_LR7_r8")))
        finally:
            srv.shutdown()

    def kaggle(self, tag, change=None):
        k = os.path.join(self.d, tag, "base_LRKAGGLE")  # stage A's bundle: wrf.exe, ld.so (a stand-in), lib/
        os.makedirs(os.path.join(k, "lib"))
        shutil.copyfile(FAKE, os.path.join(k, "wrf_r8.exe"))
        shutil.copyfile(LIBM, os.path.join(k, "lib", "libmvec_intel.so"))
        shutil.copyfile(LIBM, os.path.join(k, "lib", "libm.so.6"))
        with open(os.path.join(k, "ld-linux-x86-64.so.2"), "w") as f:
            f.write("#!/bin/sh\necho SUCCESS COMPLETE WRF\ntouch wrfout_d01_x wrfrst_d01_x\n")
        os.chmod(os.path.join(k, "ld-linux-x86-64.so.2"), 0o755)
        lrcommon.contents(k)
        if change:
            change(k)
        shutil.copytree(os.path.join(self.d, "a", "base_LR7_r8"), os.path.join(self.d, tag, "base_LR7_r8"))
        self.publish(tag, os.path.join(self.d, tag), ["base_LR7_r8", "base_LRKAGGLE"])
        out = os.path.join(self.d, tag, "out")
        return subprocess.run(["bash", os.path.join(REPO, "tools", "longrun", "kaggle_straight.sh"), "r8", "3", out],
                              capture_output=True, text=True,
                              env=dict(self.env, LR_URL="file://" + self.rel, STAGEA=tag))

    @unittest.skipUnless(shutil.which("lscpu"), "lscpu")
    def test_kaggle_bundle(self):
        r = self.kaggle("lr7k")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("bundle and inputs as stage A recorded them", r.stdout)

        def lib(k):  # a library below lib/ changed after stage A's record
            with open(os.path.join(k, "lib", "libm.so.6"), "ab") as f:
                f.write(b"x")
        r = self.kaggle("lr7kl", lib)
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("base_LRKAGGLE: lib/libm.so.6", r.stdout)

        def exe(k):  # another wrf.exe, recorded in contents.json, but not stage A's
            shutil.copyfile(LIBM, os.path.join(k, "wrf_r8.exe"))
            lrcommon.contents(k)
        r = self.kaggle("lr7ke", exe)
        self.assertNotEqual(r.returncode, 0, r.stdout)
        self.assertIn("base_LRKAGGLE/wrf_r8.exe: not stage A's wrf_exe", r.stdout)

    def test_dispatch_run_gates(self):  # dispatch.sh --run with a stand-in gh: nothing sent unless every check passes
        gh, log = os.path.join(self.d, "gh"), os.path.join(self.d, "gh.log")
        with open(gh, "w") as f:
            f.write(DISPATCH_GH)
        os.chmod(gh, 0o755)
        for mode, line in (("listfail", "the wrfref assets cannot be listed"), ("exists", "already has assets of lr7b1"),
                           ("nocommit", "not a commit of Xassemblianist/CPPWRF"), ("", None)):
            if os.path.exists(log):
                os.remove(log)
            r = subprocess.run(["bash", DISPATCH, "b", "lr7b1", "0", "0", "-", "--run"], capture_output=True, text=True,
                               env=dict(self.env, GH=gh, FAKE_GH_MODE=mode, FAKE_GH_LOG=log))
            with open(log) as f:
                calls = f.read()
            if line:
                self.assertEqual(r.returncode, 2, (mode, r.stdout))
                self.assertIn(line, r.stdout)
                self.assertNotIn("workflow run", calls)
            else:
                self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
                self.assertIn(f"src_ref={HEAD}", calls)
                self.assertIn("workflow run wrfref.yml -R Xassemblianist/cppwrf-data --ref tools/LONGRUN", calls)


STAGE = os.path.join(REPO, "tools", "longrun", "stage_local_tars.sh")
MAKE_TAR = os.path.join(REPO, "tools", "longrun", "make_data_tar.py")
FAKE_GH = r'''#!/usr/bin/env python3
import hashlib, os, shutil, sys
rel = os.environ["FAKE_GH_REL"]
a = sys.argv[1:]
with open(rel + ".calls", "a") as f:
    f.write(" ".join(a[:2]) + "\n")
sha = lambda p: hashlib.sha256(open(p, "rb").read()).hexdigest()
if a[0] == "api":
    if "/releases/tags/" in a[-3]:
        print(1)
    else:
        for n in sorted(os.listdir(rel)):
            print(n, os.path.getsize(os.path.join(rel, n)), "sha256:" + sha(os.path.join(rel, n)))
elif a[:2] == ["release", "download"]:
    if os.environ.get("FAKE_GH_FAIL_CHECK") and os.path.exists(rel + ".calls") and \
            sum(x.startswith("release download") for x in open(rel + ".calls")) > 1:
        sys.exit(1)  # the check download after the metadata upload
    d = a[a.index("-D") + 1]
    os.makedirs(d, exist_ok=True)
    for i, x in enumerate(a):
        if x == "-p":
            shutil.copyfile(os.path.join(rel, a[i + 1]), os.path.join(d, a[i + 1]))
elif a[:2] == ["release", "upload"]:
    files = [x for x in a[3:] if os.path.isfile(x)]
    for p in files:
        n = os.path.basename(p)
        if n == os.environ.get("FAKE_GH_FAIL"):
            sys.exit(1)
        if os.path.exists(os.path.join(rel, n)) and "--clobber" not in a:
            sys.exit(1)
        shutil.copyfile(p, os.path.join(rel, n))
        if n == os.environ.get("FAKE_GH_CORRUPT"):  # one byte changed, the size kept
            with open(os.path.join(rel, n), "r+b") as f:
                b = f.read(1)
                f.seek(0)
                f.write(bytes([b[0] ^ 1]))
'''
FAKE_SCAN = r'''import sys, tarfile, os
out = sys.argv[1]
t = tarfile.open(fileobj=sys.stdin.buffer, mode="r|")
names = [(m.name, m.uname + ":" + m.gname, m.linkname) for m in t]
hit = int(os.environ.get("FAKE_SCAN_HIT", "0"))
with open(out[:-4] + ".names", "w") as f:
    for n, _, l in names:
        f.write(f"0\tx\t{n}\t{l}\n")
own = ",".join(sorted({u for _, u, _ in names}))
with open(out, "w") as f:
    f.write(f"hits_text={hit} hits_binary=0 hits_netcdf=0 hits_symlink=0 hits_name=0 unames={own}\n")
'''


@unittest.skipUnless(shutil.which("flock") and shutil.which("split"), "flock / split not found")
class Staging(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp(prefix="longrun_stage_")
        self.rel, src = os.path.join(self.d, "rel"), os.path.join(self.d, "src")
        os.makedirs(self.rel)
        os.makedirs(os.path.join(src, "x", "wrf_runs", "run_A"))
        with open(os.path.join(src, "x", "wrf_runs", "run_A", "f.bin"), "wb") as f:
            f.write(os.urandom(5000))
        for t in ("one.tar", "two.tar"):
            subprocess.run(["tar", "cf", os.path.join(src, t), "-C", os.path.join(src, "x"), "wrf_runs"], check=True)
        with open(os.path.join(self.rel, "SHA256SUMS"), "w") as f:
            f.write("00  old.tar.part000\n")
        with open(os.path.join(self.rel, "TARS.txt"), "w") as f:
            f.write("old.tar 10 00 1\n")
        subprocess.run(f"printf 'old.tar\\t0\\tx\\t\\n' | gzip > {self.rel}/INDEX.tsv.gz", shell=True, check=True)
        with open(os.path.join(self.rel, "old.tar.part000"), "w") as f:
            f.write("old")
        self.gh, self.scan = os.path.join(self.d, "gh"), os.path.join(self.d, "scan.py")
        with open(self.gh, "w") as f:
            f.write(FAKE_GH)
        os.chmod(self.gh, 0o755)
        with open(self.scan, "w") as f:
            f.write(FAKE_SCAN)
        self.src = src

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def stage(self, work, *tars, **env):
        return subprocess.run(["bash", STAGE, self.src, work, self.scan] + list(tars) + ["--upload"],
                              capture_output=True, text=True,
                              env=dict(os.environ, GH=self.gh, FAKE_GH_REL=self.rel, LOCK_DIR=self.d,
                                       SCAN_WORDS="w1", STAGE_RETRY_SLEEP="0", **env))

    def uploads(self):
        if not os.path.exists(self.rel + ".calls"):
            return 0
        with open(self.rel + ".calls") as f:
            return sum(x.startswith("release upload") for x in f)

    def meta(self):
        return {f: open(os.path.join(self.rel, f), "rb").read() for f in ("SHA256SUMS", "TARS.txt", "INDEX.tsv.gz")}

    def test_upload(self):
        r = self.stage(os.path.join(self.d, "w"), "one.tar", "two.tar")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertTrue(os.path.exists(os.path.join(self.rel, "one.tar.part000")))
        with open(os.path.join(self.rel, "TARS.txt")) as f:
            self.assertEqual([x.split()[0] for x in f], ["old.tar", "one.tar", "two.tar"])
        with tarfile.open(os.path.join(self.rel, "one.tar.part000")) as t:
            self.assertEqual({m.uname for m in t}, {"root"})

    def test_stale_work_refused(self):  # a part left by an earlier invocation, not scanned by this one
        work = os.path.join(self.d, "w")
        os.makedirs(os.path.join(work, "parts"))
        with open(os.path.join(work, "parts", "stale.tar.part000"), "w") as f:
            f.write("not scanned")
        r = self.stage(work, "one.tar")
        self.assertEqual(r.returncode, 1)
        self.assertIn("is not new or empty", r.stdout)
        self.assertEqual(self.uploads(), 0)

    def test_scan_before_upload(self):
        r = self.stage(os.path.join(self.d, "w"), "one.tar", FAKE_SCAN_HIT="1")
        self.assertEqual(r.returncode, 1)
        self.assertIn("scan hits or owners", r.stdout)
        self.assertEqual(self.uploads(), 0)

    def test_collision_before_upload(self):
        with open(os.path.join(self.rel, "TARS.txt"), "a") as f:
            f.write("two.tar 1 00 1\n")
        before = self.meta()
        r = self.stage(os.path.join(self.d, "w"), "one.tar", "two.tar")
        self.assertEqual(r.returncode, 1)
        self.assertIn("already has: TARS.txt two.tar", r.stdout)
        self.assertEqual(self.uploads(), 0)
        self.assertEqual(self.meta(), before)

    def test_upload_failure_stops(self):
        before = self.meta()
        r = self.stage(os.path.join(self.d, "w"), "one.tar", FAKE_GH_FAIL="one.tar.part000")
        self.assertEqual(r.returncode, 1)
        self.assertIn("upload failed 3 times", r.stdout)
        self.assertEqual(self.meta(), before)

    def test_duplicate_tar_refused(self):  # the same tar named twice: duplicate metadata keys, nothing uploaded
        r = self.stage(os.path.join(self.d, "w"), "one.tar", "one.tar")
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("duplicate keys: TARS.txt one.tar", r.stdout)
        self.assertEqual(self.uploads(), 0)

    def test_check_download_failure(self):  # the re-download fails: the restore command is printed
        r = self.stage(os.path.join(self.d, "w"), "one.tar", FAKE_GH_FAIL_CHECK="1")
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("cannot be downloaded to check; to restore the old one:", r.stdout)
        self.assertIn("meta/live/old/SHA256SUMS", r.stdout)

    def test_repack_members_checked(self):  # unsafe member paths and dangling hard links stop before any scan
        for name, add in (("dotdot.tar", lambda t, i: (setattr(i, "name", "wrf_runs/../x"), t.addfile(i, io.BytesIO(b"x")))),
                          ("abs.tar", lambda t, i: (setattr(i, "name", "/etc/x"), t.addfile(i, io.BytesIO(b"x")))),
                          ("hard.tar", lambda t, i: (setattr(i, "type", tarfile.LNKTYPE), setattr(i, "linkname", "elsewhere"),
                                                     setattr(i, "size", 0), t.addfile(i))),
                          ("fifo.tar", lambda t, i: (setattr(i, "type", tarfile.FIFOTYPE), setattr(i, "size", 0), t.addfile(i)))):
            with tarfile.open(os.path.join(self.src, name), "w") as t:
                i = tarfile.TarInfo("wrf_runs/a")
                i.size = 1
                add(t, i)
            r = self.stage(os.path.join(self.d, "w" + name), name)
            self.assertEqual(r.returncode, 1, (name, r.stdout))
            self.assertIn(f"{name}: member", r.stdout + r.stderr)
            self.assertEqual(self.uploads(), 0)

    def test_pax_records_dropped(self):  # a source PAX record (an owner name) does not survive the repack
        with tarfile.open(os.path.join(self.src, "pax.tar"), "w", format=tarfile.PAX_FORMAT) as t:
            i = tarfile.TarInfo("wrf_runs/a")
            i.size = 1
            i.pax_headers = {"comment": "made by someone", "uname": "someone"}
            t.addfile(i, io.BytesIO(b"x"))
        r = self.stage(os.path.join(self.d, "w"), "pax.tar")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        with open(os.path.join(self.rel, "pax.tar.part000"), "rb") as f:
            self.assertNotIn(b"someone", f.read())

    def test_digest_checked(self):
        before = self.meta()
        r = self.stage(os.path.join(self.d, "w"), "one.tar", FAKE_GH_CORRUPT="one.tar.part000")
        self.assertEqual(r.returncode, 1)
        self.assertIn("one.tar.part000: not in data-v3 with its size and sha256", r.stdout)
        self.assertEqual(self.meta(), before)


class MakeDataTar(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp(prefix="longrun_tar_")

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def refs(self, tag, dirs, link=False, change=None, dup=False):
        x = os.path.join(self.d, "x" + tag)
        for n in dirs:
            os.makedirs(os.path.join(x, n))
            for f in ("wrfout_d01_t", "wrfrst_d01_t"):
                with open(os.path.join(x, n, f), "wb") as g:
                    g.write(os.urandom(3000))
            lrcommon.contents(os.path.join(x, n))
            if change:
                change(os.path.join(x, n))
            if link:
                os.symlink("/etc/passwd", os.path.join(x, n, "l"))
        tar = subprocess.run(["tar", "cf", "-", "-C", x] + dirs, capture_output=True, check=True).stdout
        if dup:  # the same member twice in one tar
            tar = subprocess.run(["tar", "cf", "-", "-C", x] + dirs + [os.path.join(dirs[0], "wrfout_d01_t")],
                                 capture_output=True, check=True).stdout
        subprocess.run(["split", "-b", "2k", "-d", "-a", "3", "-", os.path.join(self.d, f"{tag}-refs.tar.part")],
                       input=tar, check=True)
        return sorted(os.path.join(self.d, f) for f in os.listdir(self.d) if f.startswith(tag + "-refs"))

    def make(self, parts, *ren):
        out = os.path.join(self.d, "new_dir", "longrun7_data.tar")  # (a directory make_data_tar.py creates)
        return subprocess.run([sys.executable, MAKE_TAR, out] + list(ren) + ["--"] + parts,
                              capture_output=True, text=True), out

    def test_make(self):
        parts = self.refs("lr7c", ["base_LR7R8", "base_LR7R4", "base_LR7_r8", "run_x"])
        r, out = self.make(parts, "base_LR7R8=run_LR7_r8", "base_LR7R4=run_LR7_r4")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        with tarfile.open(out) as t:
            ms = t.getmembers()
        self.assertEqual(sorted(m.name for m in ms if m.isfile()),
                         [f"wrf_runs/run_LR7_{fl}/{f}" for fl in ("r4", "r8")
                          for f in ("contents.json", "wrfout_d01_t", "wrfrst_d01_t")])
        self.assertEqual({(m.uid, m.uname) for m in ms}, {(0, "root")})

    def test_refused(self):
        r, out = self.make(self.refs("lr7c", ["base_LR7R8"]), "base_LR7R8=a", "base_LR7R4=b")  # missing
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("no base_LR7R4", r.stderr)
        self.assertFalse(os.path.exists(out))
        r, out = self.make(self.refs("lr7d", ["base_LR7R8"]) + self.refs("lr7e", ["base_LR7R8"]), "base_LR7R8=a")
        self.assertIn("base_LR7R8 in lr7d and lr7e", r.stderr)  # found twice
        r, out = self.make(self.refs("lr7f", ["base_LR7R4"], link=True), "base_LR7R4=b")
        self.assertIn("a link or special member", r.stderr)
        self.assertFalse(os.path.exists(out))
        r, out = self.make(self.refs("lr7g", ["base_LR7R4"], dup=True), "base_LR7R4=b")
        self.assertIn("base_LR7R4/wrfout_d01_t twice", r.stderr)
        self.assertFalse(os.path.exists(out))

    def test_contents(self):  # each directory exactly as its contents.json
        def drop(d):
            os.remove(os.path.join(d, "wrfrst_d01_t"))

        def flip(d):
            with open(os.path.join(d, "wrfout_d01_t"), "r+b") as f:
                b = f.read(1)
                f.seek(0)
                f.write(bytes([b[0] ^ 1]))

        def none(d):
            os.remove(os.path.join(d, "contents.json"))
        for tag, change, line in (("lr7p", drop, "missing wrfrst_d01_t"), ("lr7q", flip, "changed wrfout_d01_t"),
                                  ("lr7r", none, "base_LR7R8: no contents.json")):
            r, out = self.make(self.refs(tag, ["base_LR7R8"], change=change), "base_LR7R8=a")
            self.assertNotEqual(r.returncode, 0, r.stdout)
            self.assertIn(line, r.stderr)
            self.assertFalse(os.path.exists(out))


if __name__ == "__main__":
    unittest.main()
