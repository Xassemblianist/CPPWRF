#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""NUDAPT urban morphology in the wrfinput is refused: the UCM's HGT_URB2D is the wrfinput variable BUILD_HEIGHT
(Registry.EM_COMMON: hgt_urb2d, i012rh, "BUILD_HEIGHT"). On P4's inputs (${CPPWRF_WRF_RUNS}/run_P4_r8/steps, one
minute, sf_urban_physics = 1 as U4) with a copy of the wrfinput whose attribute SF_URBAN_PHYSICS is 1 and that carries
BUILD_HEIGHT:
 - BUILD_HEIGHT = 10 m at the urban points (IVGTYP = ISURBAN): the run stops with the NUDAPT refusal
   (kFatalUrbanInput; before the fix the model read a variable HGT_URB2D that no wrfinput has and ran the table
   morphology where WRF runs the gridded one);
 - BUILD_HEIGHT = 0 everywhere (real.exe without NUDAPT data): the run ends with exit 0.

  urban_input_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                     ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01, without its
                                                     URBPARM.TBL, without NetCDF or without python3-netCDF4)
"""
import os
import shutil
import subprocess
import sys

P4 = "configs/real_p4_r8.ini"
REFUSAL = "urban morphology input (HGT_URB2D = wrfinput BUILD_HEIGHT > 0, NUDAPT"


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    for f in ("wrfinput_d01", "URBPARM.TBL"):
        if not os.path.isfile(os.path.join(data, f)):
            print(f"skip: no {data}/{f}")
            return 77
    try:
        import netCDF4
    except ImportError:
        print("skip: no python3 netCDF4")
        return 77
    os.makedirs(work, exist_ok=True)
    fails = 0

    def expect(name, height, message):
        """height: BUILD_HEIGHT at the urban points; message: the run must stop with it, None: exit 0."""
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(os.path.join(d, "in"))
        os.makedirs(os.path.join(d, "out"))
        for f in os.listdir(data):  # the inputs and tables by link, the wrfinput as a modified copy
            if f != "wrfinput_d01":
                os.symlink(os.path.realpath(os.path.join(data, f)), os.path.join(d, "in", f))
        wi = os.path.join(d, "in", "wrfinput_d01")
        shutil.copyfile(os.path.join(data, "wrfinput_d01"), wi)
        with netCDF4.Dataset(wi, "a") as nc:
            nc.setncattr("SF_URBAN_PHYSICS", 1)
            iv = nc["IVGTYP"][:]
            if "BUILD_HEIGHT" in nc.variables:  # an input that has it already: overwritten
                v = nc["BUILD_HEIGHT"]
            else:
                v = nc.createVariable("BUILD_HEIGHT", "f4", ("Time", "south_north", "west_east"))
                v.MemoryOrder, v.units, v.description, v.stagger = "XY ", "m", "Average building height", ""
            v[:] = (iv == int(nc.getncattr("ISURBAN"))) * height
            nurb = int((iv == int(nc.getncattr("ISURBAN"))).sum())
        cmd = [binary, P4, "--set", f"output.dir={os.path.join(d, 'out')}",
               "--set", f"real.dir={os.path.join(d, 'in')}", "--set", "phys.sf_urban_physics=1",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        ok = nurb > 0 and ((r.returncode != 0 and message in out) if message else r.returncode == 0)
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name} ({nurb} urban points): exit {r.returncode} {tail}")
        fails += not ok

    expect("nudapt_build_height", 10.0, REFUSAL)
    expect("zero_build_height", 0.0, None)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
