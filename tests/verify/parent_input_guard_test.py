#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""What CPPWRF refuses of a nest without an input file (d02.input_from_file = false) and of a wrfbdy_d01 whose land-use
attributes are not wrfinput_d01's, each next to an accepted neighbour: no WRF run has been compared for the refused ones.

  parent_input_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                       ${CPPWRF_WRF_RUNS}/run_N3s_r8/wrfinput_d01; needs netCDF4)"""
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

NEST = ["d02.input_from_file=false", "d02.e_we=13", "d02.e_sn=13"]


def main():
    binary, work = os.path.abspath(sys.argv[1]), sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    import netCDF4

    def edited(name, file, change):
        d = os.path.join(work, "in_" + name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        for f in ("wrfinput_d01", "wrfinput_d02", "wrfbdy_d01"):
            if f == file:
                shutil.copyfile(os.path.join(data, f), os.path.join(d, f))
            else:
                os.symlink(os.path.realpath(os.path.join(data, f)), os.path.join(d, f))
        with netCDF4.Dataset(os.path.join(d, file), "r+") as nc:
            change(nc)
        return d

    def ice(j, i):
        def change(nc):
            nc["SEAICE"][0, j - 1, i - 1] = 1.0
        return change

    def run(row):
        name, sets, message, inputs = row
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, "configs/real_n3_steps.ini"]
        for s in [f"output.dir={d}", f"real.dir={inputs or data}", f"phys.table_dir={data}", "run.run_time=60",
                  "output.diag_interval=1000"] + sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS="1"))
        out = r.stdout + r.stderr
        ok = r.returncode != 0 and message in out if message else r.returncode == 0
        return ok, f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {out.strip().splitlines()[-1:]}"

    edge = "the nest needs 2 parent cells between it and domain 1's edges"
    pbl = "(YSU, 1, on domain 1; 1 or 0 on the nest)"
    differ = "wrfbdy_d01 and "
    water = edited("water", "wrfbdy_d01", lambda nc: nc.setncattr("ISWATER", nc.getncattr("ISWATER") - 1))
    # the nest at (40, 30) covers 4 cells; the interpolation reads 4 more on the low side
    rows = [("plain", NEST, None, None),
            ("low_edge", NEST + ["d02.i_parent_start=3", "d02.j_parent_start=3"], None, None),
            ("low_i", NEST + ["d02.i_parent_start=2"], edge, None),
            ("low_j", NEST + ["d02.j_parent_start=2"], edge, None),
            ("high_edge", NEST + ["d02.i_parent_start=113", "d02.j_parent_start=83"], None, None),
            ("high_i", NEST + ["d02.i_parent_start=114"], edge, None),
            ("high_j", NEST + ["d02.j_parent_start=84"], edge, None),
            ("no_pbl", NEST + ["d02.phys_bl_pbl_physics=0"], None, None),
            ("no_pbl_d01", NEST + ["phys.bl_pbl_physics=0"], pbl, None),
            ("wsm5", NEST + ["phys.mp_physics=4"], "below the verified tier", None),
            ("wsm5_allowed", NEST + ["phys.mp_physics=4", "cppwrf.allow_unverified=true"], None, None),
            ("ice_under", NEST, "sea ice (SEAICE)", edited("ice", "wrfinput_d01", ice(31, 41))),
            ("ice_far", NEST, None, edited("ice_far", "wrfinput_d01", ice(80, 100))),
            ("water_noah", [], None, water),
            ("water_noahmp", ["phys.sf_surface_physics=4"], differ, water)]
    with ThreadPoolExecutor(int(os.environ.get("JOBS", "2"))) as ex:
        res = list(ex.map(run, rows))
    print("\n".join(t for _, t in res))
    return 0 if all(ok for ok, _ in res) else 1


if __name__ == "__main__":
    sys.exit(main())
