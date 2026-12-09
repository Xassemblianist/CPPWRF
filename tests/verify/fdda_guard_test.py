#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Grid / spectral / surface analysis nudging values WRF stops on are refused by the model at start-up (AUDFIX2 grid
F2, F3), on P4's inputs (configs/real_p4_r8.ini; the checks run when the physics suite is built, before any wrffdda /
wrfsfdda file is read):
 - grid_sfdda = 1 with guv_sfc, gt_sfc or gq_sfc < 0 (fddagdinit, module_fdda_psufddagd.F:1461-1486:
   "In grid FDDA, Guv_sfc must be positive.");
 - grid_fdda = 2 (spectral nudging, FP32 builds; the FP64 build refuses grid_fdda = 2 itself) with dk_zfac_* < 1 where
   a no-PBL or zfac ramp uses it, the water vapour no-PBL branch testing dk_zfac_t as WRF's does, and ktrop > e_vert
   (fddaspnudginginit, module_fdda_spnudging.F:1228-1289); dk_zfac_t < 1 where no ramp uses it is not refused.

  fdda_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                              ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01 or without NetCDF)
"""
import os
import shutil
import subprocess
import sys

P4 = "configs/real_p4_r8.ini"
GRID = ["fdda.grid_fdda=1", "fdda.gfdda_interval_m=360", "fdda.gfdda_end_h=6", "fdda.guv=0.0003", "fdda.gt=0.0003",
        "fdda.gq=0.0003"]
SFC = ["fdda.grid_sfdda=1", "fdda.sgfdda_interval_m=360", "fdda.sgfdda_end_h=6", "fdda.rinblw=250",
       "fdda.guv_sfc=0.0005", "fdda.gt_sfc=0.0005", "fdda.gq_sfc=0.0005"]
SPEC = [s.replace("grid_fdda=1", "grid_fdda=2") for s in GRID] + ["fdda.gph=0.0003", "fdda.xwavenum=3",
                                                                    "fdda.ywavenum=3"]


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout
    fails = 0

    def run(name, sets):
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, P4, "--set", f"output.dir={d}", "--set", f"real.dir={data}", "--set", "run.run_time=60",
               "--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        return r.returncode, out

    def expect(name, sets, message, absent=None):
        """message: the run stops with it; absent: the run's output does not contain it and the run got past the
        start-up checks: it ends cleanly or stops reading wrffdda (read_wrffdda's "grid_fdda: " errors, which come after
        the physics suite's checks), not in an early crash or another error"""
        nonlocal fails
        rc, out = run(name, sets)
        ok = (rc != 0 and message in out) if message else \
            absent not in out and (rc == 0 or "cppwrf: error: grid_fdda: " in out)
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {rc} {out.strip().splitlines()[-1:]}")
        fails += not ok

    for k, name in (("guv_sfc", "Guv_sfc"), ("gt_sfc", "Gt_sfc"), ("gq_sfc", "Gq_sfc")):
        expect(f"sfdda_{k}_negative", GRID + SFC + [f"fdda.{k}=-0.0005"], f"In grid FDDA, {name} must be positive.")
    if not fp32:
        expect("spnudging_fp64", SPEC, "grid_fdda = 2 (spectral nudging) needs the FP32 build")
        return 1 if fails else 0
    expect("spnudging_dk_zfac_uv", SPEC + ["fdda.if_zfac_uv=1", "fdda.k_zfac_uv=5", "fdda.dk_zfac_uv=-1"],
           "In spectral nudging, dk_zfac_uv must be greater or equal than 1.")
    expect("spnudging_dk_zfac_ph", SPEC + ["fdda.if_no_pbl_nudging_ph=1", "fdda.dk_zfac_ph=0"],
           "In spectral nudging, dk_zfac_ph must be greater or equal than 1.")
    # WRF's water vapour no-PBL branch tests dk_zfac_t
    expect("spnudging_q_nopbl", SPEC + ["fdda.if_no_pbl_nudging_q=1", "fdda.dk_zfac_t=-2"],
           "In spectral nudging, dk_zfac_t must be greater or equal than 1.")
    expect("spnudging_ktrop", SPEC + ["fdda.ktrop=999"], "KTROP is set above the model top.")
    # no ramp uses dk_zfac_t: not refused for it (the run goes on to read wrffdda_d01, which P4 lacks)
    expect("spnudging_dk_unused", SPEC + ["fdda.dk_zfac_t=-2"], None, absent="must be greater or equal than 1")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
