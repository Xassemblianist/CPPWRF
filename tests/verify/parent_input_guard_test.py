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

THREE = ["domains.max_dom=3", "d02.parent_id=1", "d03.parent_id=2", "d02.parent_grid_ratio=3", "d02.parent_time_step_ratio=3",
         "d03.parent_grid_ratio=3", "d03.parent_time_step_ratio=3", "d03.dt=6.666666666666667", "d03.i_parent_start=5",
         "d03.j_parent_start=5", "d03.e_we=13", "d03.e_sn=13", "d03.input_from_file=false", "d02.input_from_file=false",
         "d02.e_we=31", "d02.e_sn=31"]


def main():
    binary, work = os.path.abspath(sys.argv[1]), sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    import netCDF4
    import numpy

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

    def dateline(nc):  # the meridian through the nest becomes 180
        x = nc["XLONG"][:]
        x = x - x[0, 30, 41] + 180
        nc["XLONG"][:] = numpy.where(x > 180, x - 360, x)

    def pole(nc):
        nc["XLAT"][:] = nc["XLAT"][:] * 0 + 86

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
        if name == "ice_under" and "precision=float64" in out:  # compared in real*8 (QI), a stop in real*4
            ok = r.returncode == 0
        if ok and name == "land_cat":  # written back as WRF's default of the land-use table (input_wrf.F:639-661)
            f, = [os.path.join(p, x) for p, _, fs in os.walk(d) for x in fs if x.startswith("wrfout_d01_")]
            with netCDF4.Dataset(f) as nc:
                ok = int(nc.getncattr("NUM_LAND_CAT")) == netcat
        return ok, f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {out.strip().splitlines()[-1:]}"

    edge = "the nest needs 2 parent cells between it and its parent's west and south edges"
    pbl = "(YSU, 1, on domain 1; 1 or 0 on the nest)"
    differ = "wrfbdy_d01 and "
    with netCDF4.Dataset(os.path.join(data, "wrfinput_d01")) as nc:
        netcat = 20 if nc.getncattr("MMINLU").strip() == "MODIFIED_IGBP_MODIS_NOAH" else 24

    def no_thm(nc):
        nc["THM"][0, -1, 0, 0] = 0
    thm = edited("thm", "wrfinput_d01", no_thm)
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
            ("hypso", NEST + ["dyn.hypsometric_opt=1"], "below the verified tier", None),
            ("smooth", NEST + ["domains.smooth_option=1"], "below the verified tier", None),
            ("radiation", NEST + ["phys.ra_lw_physics=1", "phys.ra_sw_physics=1"], "below the verified tier", None),
            ("no_cumulus", NEST + ["phys.cu_physics=0"], "below the verified tier", None),
            ("three_one_way", THREE + ["domains.feedback=0"], "below the verified tier", None),
            ("three_ratio_5", THREE + ["d03.parent_grid_ratio=5", "d03.parent_time_step_ratio=5", "d03.dt=4", "d03.e_we=11",
                                       "d03.e_sn=11"], "below the verified tier", None),
            ("d01_three_wsm5", ["real.input_from_file=false", "phys.mp_physics=4"] + THREE[:12] +
             ["d02.input_from_file=true", "d03.input_from_file=true", "d03.wrfinput=wrfinput_d02"],
             "below the verified tier", None),
            ("d01_tiles", ["domains.max_dom=1", "real.input_from_file=false", "run.tiles=2x2"], "below the verified tier", None),
            ("dateline", NEST, "180 degrees", edited("dateline", "wrfinput_d01", dateline)),
            ("pole", NEST, "85 degrees", edited("pole", "wrfinput_d01", pole)),
            ("ice_under", NEST, "sea ice (SEAICE)", edited("ice", "wrfinput_d01", ice(31, 41))),
            ("ice_far", NEST, None, edited("ice_far", "wrfinput_d01", ice(80, 100))),
            ("water_noah", [], None, water),
            ("ratio_14", ["d02.input_from_file=false", "d02.e_we=15", "d02.e_sn=15", "domains.parent_grid_ratio=14",
                          "domains.parent_time_step_ratio=14", "d02.dt=4.285714285714286"], "are compared with WRF", None),
            ("ratio_0", NEST + ["domains.parent_grid_ratio=0"], "parent_grid_ratio", None),
            ("moving_d01", ["real.input_from_file=false", "domains.num_moves=1", "domains.move_id=2", "domains.move_interval=1",
                            "domains.move_cd_x=1", "domains.move_cd_y=0"], "domain 1 with input_from_file = .false.", None),
            ("thm", [], "THM", thm), ("thm_tiles", ["run.tiles=2x2"], "THM", thm),
            ("land_cat", ["output.format=wrfout"], None,
             edited("land_cat", "wrfinput_d01", lambda nc: nc.setncattr("NUM_LAND_CAT", nc.getncattr("NUM_LAND_CAT") * 0))),
            ("projection", [], "projection attributes TRUELAT1",
             edited("projection", "wrfbdy_d01", lambda nc: nc.setncattr("TRUELAT1", nc.getncattr("TRUELAT1") + 1))),
            ("name_settling", ["phys.grav_settling=2"], differ,
             edited("name", "wrfbdy_d01", lambda nc: nc.setncattr("MMINLU", "USGS"))),
            ("water_noahmp", ["phys.sf_surface_physics=4"], differ, water)]
    with ThreadPoolExecutor(int(os.environ.get("JOBS", "2"))) as ex:
        res = list(ex.map(run, rows))
    print("\n".join(t for _, t in res))
    return 0 if all(ok for ok, _ in res) else 1


if __name__ == "__main__":
    sys.exit(main())
