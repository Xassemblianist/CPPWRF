#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""grid_sfdda = 1 in a decomposed run is refused: surface analysis nudging exchanges its weights and PBL heights
between patches (fdda_driver.cpp), a path no WRF reference has checked (suite cases SF1 ... SFN run one patch).

On SF1 (configs/real_sf1_r8.ini): run.tiles = 2x2 must stop with "fdda.grid_sfdda = 1 with run.tiles or run.ranks is
not supported" before the first step; the same run in one patch must get past that check (one step, exit 0).

  sfdda_decomp_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                     ${CPPWRF_WRF_RUNS}/run_SF1_r8/steps/wrfinput_d01 or NetCDF)
"""
import os
import shutil
import subprocess
import sys

REFUSAL = "fdda.grid_sfdda = 1 with run.tiles or run.ranks is not supported"


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_SF1_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    fails = 0

    def expect(name, sets, refused):
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, "configs/real_sf1_r8.ini", "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000",
               # the specific refusal: the verified-combination gate (data/verified_combos.txt) only warns
               "--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        ok = (r.returncode != 0 and REFUSAL in out) if refused else (r.returncode == 0 and REFUSAL not in out)
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {tail}")
        fails += not ok

    expect("one_patch", [], False)
    expect("tiles_2x2", ["run.tiles=2x2"], True)
    expect("tiles_1x2", ["run.tiles=1x2"], True)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
