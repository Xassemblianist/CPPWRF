#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Digital filter initialisation (dfi.opt, src/cases/dfi.cpp): configurations the model refuses as
tools/wrf2cppwrf.py's translate_dfi does, because phy_init_dfi has no stage-start initialisation for them.

On P4 (configs/real_p4_r8.ini, DFI3's TDFI windows): bl_pbl_physics / sf_sfclay_physics = 2 (MYJ / Eta:
myjpblinit, myjsfcinit), cu_physics = 6 and 16 (Tiedtke / New Tiedtke: tiedtkeinit, ntiedtkeinit), sst_skin,
cu_rad_feedback, p_lev_diags (the moving nests' check_phy_init_moved, which the DFI shares, accepts the schemes).
The FP64 build must stop with the refusal before any filtering stage; the FP32 build stops earlier ("supported in
FP64 only").

  dfi_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                             ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01 or without NetCDF)
"""
import os
import shutil
import subprocess
import sys

DFI = ["dfi.opt=3", "dfi.bckstop=2026-10-11_23:40:00", "dfi.fwdstop=2026-10-12_00:10:00", "dfi.nfilter=7",
       "dfi.cutoff_seconds=3600"]
FP32 = "supported in FP64 only (not identical to WRF real*4)"


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout
    os.makedirs(work, exist_ok=True)
    fails = 0

    def expect(name, sets, message):
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, "configs/real_p4_r8.ini", "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", "run.run_time=3600", "--set", "output.diag_interval=1000",
               # the specific refusals: the verified-combination gate (data/verified_combos.txt) only warns
               "--set", "cppwrf.allow_unverified=true"]
        for s in DFI + sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out or "needs NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        want = FP32 if fp32 else message
        ok = r.returncode != 0 and want in out and "digital filter initialisation dfi_opt" not in out
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name} ({'FP32' if fp32 else 'FP64'}): exit {r.returncode} {tail}")
        fails += not ok

    expect("myj", ["phys.bl_pbl_physics=2", "phys.sf_sfclay_physics=2"], "dfi.opt is ported for bl_pbl_physics 0 / 1")
    expect("eta_sfclay", ["phys.sf_sfclay_physics=2"], "dfi.opt is ported for sf_sfclay_physics 0 / 1")
    expect("tiedtke", ["phys.cu_physics=6"], "dfi.opt is ported for cu_physics 0 / 1")
    expect("ntiedtke", ["phys.cu_physics=16"], "dfi.opt is ported for cu_physics 0 / 1")
    expect("sst_skin", ["phys.sst_skin=1"], "dfi.opt with sst_skin is not supported")
    expect("cu_rad_feedback", ["phys.cu_rad_feedback=true"], "dfi.opt with cu_rad_feedback is not supported")
    expect("p_lev", ["diags.p_lev_diags=1"], "dfi.opt with p_lev_diags / z_lev_diags")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
