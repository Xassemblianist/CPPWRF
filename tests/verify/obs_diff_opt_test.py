#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Observation nudging reads the model's diff_opt (AUDFIX2 obs F1).

WRF's grid%z at the observation-nudging driver call is compute_diff_metrics' height with diff_opt 1 / 2 and phy_prep's
otherwise (module_fddaobs_driver.F; src/phys/driver/obs_nudging.hpp diff_z). A configuration without dyn.diff_opt and
with khdif / kvdif > 0 (older INIs) runs the dynamics with diff_opt 1 (src/cases/model.cpp); the nudging read
dyn.diff_opt with default 0 and took phy_prep's z. On P4 with OB1's observation nudging
(tests/data/obs/OBS_DOMAIN101_P4, three one-minute steps, km_opt 4 so khdif / kvdif enter no tendency) the run
without dyn.diff_opt and the run with dyn.diff_opt = 1 written out (both with khdif = kvdif = 1) must write the same
wrfout fields bit for bit.

Sensitivity control (PRETAG182 4.1): the run without dyn.diff_opt with the test hook CPPWRF_TEST_OBS_DIFF_Z=0 (the
nudging takes phy_prep's height, as the code before the fix did) must differ from the run with dyn.diff_opt = 1: the
comparison above can see the bug it guards against. Six one-minute steps (the nudging's height reaches the fields).

  obs_diff_opt_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01, without NetCDF or
                                                without python3-netCDF4)
"""
import glob
import os
import shutil
import subprocess
import sys

OB1 = ["fdda.obs_nudge_opt=1", "fdda.max_obs=1000", "fdda.fdda_end=360", "fdda.obs_nudge_wind=1",
       "fdda.obs_coef_wind=0.0006", "fdda.obs_nudge_temp=1", "fdda.obs_coef_temp=0.0006", "fdda.obs_nudge_mois=1",
       "fdda.obs_coef_mois=0.0006", "fdda.obs_rinxy=240", "fdda.obs_twindo=0.6666667", "fdda.obs_ionf=2"]


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    try:
        import netCDF4
    except ImportError:
        print("skip: no python3 netCDF4")
        return 77
    shutil.rmtree(work, ignore_errors=True)
    os.makedirs(work)
    with open("configs/real_p4_r8.ini") as f:
        text = f.read()
    assert "\ndiff_opt = 1\n" in text
    legacy = os.path.join(work, "p4_no_diff_opt.ini")
    with open(legacy, "w") as f:
        f.write(text.replace("\ndiff_opt = 1\n", "\n"))
    obs = os.path.abspath("tests/data/obs/OBS_DOMAIN101_P4")

    def run(name, ini, env_add=None):
        d = os.path.join(work, name)
        os.makedirs(d)
        cmd = [binary, ini, "--set", f"output.dir={d}", "--set", f"real.dir={data}", "--set", "run.run_time=360",
               "--set", "output.format=wrfout", "--set", "dyn.khdif=1", "--set", "dyn.kvdif=1",
               "--set", f"fdda.obs_file={obs}", "--set", "cppwrf.allow_unverified=true"]
        for s in OB1:
            cmd += ["--set", s]
        env = dict(os.environ)
        env.pop("CPPWRF_TEST_OBS_DIFF_Z", None)
        env.update(env_add or {})
        r = subprocess.run(cmd, capture_output=True, text=True, env=env)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        files = sorted(glob.glob(os.path.join(d, "**", "wrfout_d01_*"), recursive=True))
        print(f"{name}: exit {r.returncode}, {len(files)} wrfout files {out.strip().splitlines()[-1:]}")
        return r.returncode, files

    rc_a, fa = run("explicit", "configs/real_p4_r8.ini")
    rc_b, fb = run("legacy", legacy)
    rc_c, fc = run("legacy_phy_prep_z", legacy, {"CPPWRF_TEST_OBS_DIFF_Z": "0"})
    names = [os.path.basename(x) for x in fa]
    if rc_a or rc_b or rc_c or not fa or names != [os.path.basename(x) for x in fb] or \
            names != [os.path.basename(x) for x in fc]:
        print("FAIL: the runs did not all end with the same files")
        return 1

    def differing(f1, f2):
        out = []
        for x, y in zip(f1, f2):
            with netCDF4.Dataset(x) as a, netCDF4.Dataset(y) as b:
                a.set_auto_mask(False)
                b.set_auto_mask(False)
                for v in a.variables:
                    if v not in b.variables or a.variables[v][:].tobytes() != b.variables[v][:].tobytes():
                        out.append(f"{os.path.basename(x)}:{v}")
        return out

    differ = differing(fa, fb)
    print(f"{'ok  ' if not differ else 'FAIL'} legacy INI vs dyn.diff_opt = 1: {len(differ)} differing fields "
          f"{differ[:8]}")
    control = differing(fa, fc)
    print(f"{'ok  ' if control else 'FAIL'} sensitivity: phy_prep's height (the old code) vs dyn.diff_opt = 1: "
          f"{len(control)} differing fields {control[:8]}" +
          ("" if control else " (the test cannot see the bug: it needs a stronger probe)"))
    return 1 if differ or not control else 0


if __name__ == "__main__":
    sys.exit(main())
