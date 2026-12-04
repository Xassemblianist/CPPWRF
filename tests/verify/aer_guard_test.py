#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Radiation options CPPWRF refuses with the adaptive time step (proven with the fixed time step only).

On B01 (configs/real_b01_r8.ini: P4 with use_adaptive_time_step, one minute): aer_opt = 1 (the Tegen climatology; AER1
is proven at a fixed step) and swint_opt = 1 (SWI1) must stop with "phys.aer_opt / phys.swint_opt with the adaptive
time step (use_adaptive_time_step) is not supported", as tools/wrf2cppwrf.py refuses these namelists; B01 itself
must run (the check is not a blanket refusal of the adaptive time step).

  aer_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                             ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01 or without NetCDF)
"""
import os
import shutil
import subprocess
import sys

REFUSAL = "with the adaptive time step (use_adaptive_time_step) is not supported"


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    os.makedirs(work, exist_ok=True)
    fails = 0

    def expect(name, sets, message):
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, "configs/real_b01_r8.ini", "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        ok = (r.returncode != 0 and message in out) if message else (r.returncode == 0 and REFUSAL not in out)
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {tail}")
        fails += not ok

    expect("aer_opt1", ["phys.aer_opt=1"], "phys.aer_opt " + REFUSAL)
    expect("swint_opt1", ["phys.swint_opt=1", "phys.radt=7"], "phys.swint_opt " + REFUSAL)
    expect("plain", [], None)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
