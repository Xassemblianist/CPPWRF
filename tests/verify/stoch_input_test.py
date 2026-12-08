#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""SPP's spectral coefficients from wrfinput at a cold start (FP32 builds; the FP64 build refuses &stoch).

WRF's SPFORCC2..4 / SPFORCS2..4 are input-stream fields (registry.stoch I/O irh): a cold start begins UPDATE_STOCH's
AR(1) recursion SPFORCC = (1 - ALPH) * SPFORCC + SP_AMP * noise from the wrfinput's values (real.exe writes zeros, a
wrfinput built from a wrfout carries them). On P4 (configs/real_p4_r8.ini, one step, spp = 1, history every step):
 - P4's wrfinput (no SPFORCC2 variable): runs, the start frame's SPFORCC2 / SPFORCS2 are 0;
 - the wrfinput with SPFORCC2 = 1e-3 and SPFORCS2 = -2e-3 added: the start frame carries them (CPPWRF started from
   0 before), SPFORCC3 stays 0 (absent from the file), and after one step SPFORCC2 differs from the first run's.

  stoch_input_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                               ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01, NetCDF, netCDF4
                                               or an FP32 build)
"""
import glob
import os
import shutil
import subprocess
import sys


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    if "float32" not in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout:
        print("skip: &stoch runs in the FP32 builds only")
        return 77
    try:
        import netCDF4
        import numpy as np
    except ImportError:
        print("skip: no netCDF4")
        return 77
    shutil.rmtree(work, ignore_errors=True)
    edited = os.path.join(work, "inputs")
    os.makedirs(edited)
    for f in os.listdir(data):
        if f == "wrfinput_d01":
            shutil.copyfile(os.path.join(data, f), os.path.join(edited, f))
        elif not f.startswith(("wrfout", "wrfrst")):
            os.symlink(os.path.join(data, f), os.path.join(edited, f))
    with netCDF4.Dataset(os.path.join(edited, "wrfinput_d01"), "a") as nc:
        we, sn = len(nc.dimensions["west_east_stag"]), len(nc.dimensions["south_north_stag"])
        for name, val in (("SPFORCC2", 1e-3), ("SPFORCS2", -2e-3)):
            v = nc.createVariable(name, "f4", ("Time", "south_north_stag", "west_east_stag"))
            v[0] = np.full((sn, we), val, dtype=np.float32)

    def run(name, inputs):
        d = os.path.join(work, name)
        os.makedirs(d)
        cmd = [binary, "configs/real_p4_r8.ini", "--set", f"output.dir={d}", "--set", f"real.dir={inputs}",
               "--set", "run.run_time=60", "--set", "output.format=wrfout", "--set", "stoch.spp=1",
               "--set", "cppwrf.allow_unverified=true"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        files = sorted(glob.glob(os.path.join(d, "**", "wrfout_d01_*"), recursive=True))
        frames = {}
        for f in files:
            with netCDF4.Dataset(f) as nc:
                for t in range(len(nc.dimensions["Time"])):
                    frames[len(frames)] = {k: np.asarray(nc[k][t]) for k in ("SPFORCC2", "SPFORCS2", "SPFORCC3")}
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        return r.returncode, frames, tail

    fails = 0
    rc0, f0, t0 = run("plain", data)
    ok = rc0 == 0 and len(f0) >= 2 and not f0[0]["SPFORCC2"].any() and not f0[0]["SPFORCS2"].any()
    print(f"{'ok  ' if ok else 'FAIL'} plain: exit {rc0}, {len(f0)} frames {t0 if rc0 else ''}")
    fails += not ok
    rc1, f1, t1 = run("edited", edited)
    ok = (rc1 == 0 and len(f1) >= 2 and bool(np.all(f1[0]["SPFORCC2"] == np.float32(1e-3)))
          and bool(np.all(f1[0]["SPFORCS2"] == np.float32(-2e-3))) and not f1[0]["SPFORCC3"].any()
          and len(f0) >= 2 and not np.array_equal(f1[1]["SPFORCC2"], f0[1]["SPFORCC2"]))
    print(f"{'ok  ' if ok else 'FAIL'} edited: exit {rc1}, {len(f1)} frames, start SPFORCC2 "
          f"{float(f1[0]['SPFORCC2'].max()) if f1 else None} {t1 if rc1 else ''}")
    fails += not ok
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
