#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Options the FP32 build refuses because they have no WRF real*4 reference (proven against WRF -r8 only).

On P4 (configs/real_p4_r8.ini, one step): the time series (output.tslist; suite cases TS1 / TS2), nwp_diagnostics = 1
with Thompson (mp_physics = 8; NWPT: calc_refl10cm and the graupel number of the hail diameter have no real*4
reference; WSM6 is proven by NWP1 FP32), the Pleim-Xiu LSM (sf_surface_physics = 7; PX1, PX1M: the FP32 build stops before it reads P4's Noah input), the Goddard
4-ice microphysics (mp_physics = 7; GOD1, GODR: likewise), lightning_option (LTN1, LTN2, LTN3, LTN11), BEP with the
BouLac PBL (sf_urban_physics = 2, bl_pbl_physics = 8; BPL4: the FP32 suite stops when it builds the suite); digital filter
initialisation (dfi.opt; DFI2, DFI3: the FP32 filtered state is not identical to WRF real*4's). (The Ferrier-Aligo
microphysics, mp_physics = 5, has real*4 references since FERN: FER1 / FEN3 in FP32.) The FP32 build must stop with
"... supported in FP64 only (no real*4 reference)" (DFI: "... supported in FP64 only (not identical to WRF real*4)");
the FP64 build must not print that refusal (a tslist run there writes the time series of the one station given).
do_radar_ref = 1 with Thompson (no real*4 reference) stops the FP32 build without cppwrf.allow_unverified ("... in FP32
is unverified") and runs with it; the FP64 build runs it.

  fp32_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                              ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01 or without NetCDF)
"""
import os
import shutil
import subprocess
import sys

REFUSAL = "supported in FP64 only (no real*4 reference)"
REFUSAL_DFI = "supported in FP64 only (not identical to WRF real*4)"


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout
    os.makedirs(work, exist_ok=True)
    tslist = os.path.join(work, "tslist.txt")
    with open(tslist, "w") as f:  # WRF's tslist: three header lines, then name, prefix, lat, lon
        f.write("#-----------------------------------------------#\n# 24 characters for name | pfx |  LAT  |   LON  |\n"
                "#-----------------------------------------------#\n")
        f.write(f"{'Station one':<25} st1  39.000  -98.000\n")
    fails = 0

    def expect(name, sets, option):
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, "configs/real_p4_r8.ini", "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000",
               # the specific refusals: the verified-combination gate (data/verified_combos.txt) only warns
               "--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        refused = (REFUSAL in out or REFUSAL_DFI in out) and option in out
        ok = (r.returncode != 0 and refused) if fp32 else not refused
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name} ({'FP32' if fp32 else 'FP64'}): exit {r.returncode} {tail}")
        fails += not ok

    expect("tslist", [f"output.tslist={tslist}"], "output.tslist")
    thompson = ["phys.mp_physics=8", "moist.species=qv,qc,qr,qi,qs,qg,qni,qnr", "phys.do_radar_ref=1"]
    expect("nwp_thompson", ["phys.nwp_diagnostics=1", "phys.nwp_history_interval=1"] + thompson,
           "phys.nwp_diagnostics")
    expect("px", ["phys.sf_surface_physics=7", "phys.sf_sfclay_physics=7", "phys.bl_pbl_physics=7",
                  "phys.num_soil_layers=2"], "sf_surface_physics=7")
    expect("god", ["phys.mp_physics=7", "moist.species=qv,qc,qr,qi,qs,qg,qh"], "mp_physics=7")
    expect("lightning", ["phys.lightning_option=3"], "phys.lightning_option")
    expect("bep_boulac", ["phys.sf_urban_physics=2", "phys.bl_pbl_physics=8"], "BouLac (bl_pbl_physics = 8)")
    # do_radar_ref = 1 with Thompson in FP32: refused without cppwrf.allow_unverified, a warning with it
    for allow in (False, True):
        d = os.path.join(work, f"radar_thompson_{int(allow)}")
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, "configs/real_p4_r8.ini", "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000"]
        cmd += [x for v in thompson for x in ("--set", v)]
        if allow:
            cmd += ["--set", "cppwrf.allow_unverified=true"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        msg = "phys.do_radar_ref = 1 with mp_physics = 8 in FP32 is unverified"
        if not fp32:
            ok = msg not in out
        elif allow:
            ok = msg in out and "run because cppwrf.allow_unverified is set" in out
        else:
            ok = r.returncode != 0 and msg in out and "set cppwrf.allow_unverified = true" in out
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} radar_thompson allow={allow} ({'FP32' if fp32 else 'FP64'}): "
              f"exit {r.returncode} {tail}")
        fails += not ok
    if fp32:  # the FP64 build would run the filtering (40 min of integration)
        expect("dfi", ["dfi.opt=3", "dfi.bckstop=2026-10-11_23:40:00", "dfi.fwdstop=2026-10-12_00:10:00",
                       "dfi.nfilter=7", "dfi.cutoff_seconds=3600"], "dfi.opt")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
