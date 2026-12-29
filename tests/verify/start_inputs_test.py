#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The input files of a real-data run by their times, names and attributes (P4, dt 60 s, 2 steps; the plain run's
wrfout file is the reference: suite case real_p4 compares that one with WRF).

- wrfbdy with a record 6 h before the start (other values in it): the same output (med_latbound_in takes the record by
  its time); a wrfbdy that begins after the start is refused;
- wrfinput without Times, or with dates of 20 characters: the run stops (wrf_io.F90:1081-1124);
- wrfinput and wrfbdy under other names by absolute paths: the same output;
- sst_update = 1 with wrfinput_alt_d01 beside wrflowinp_d01 and a warmer wrflowinp_alt_d01: wrflowinp_d01 is read;
- wrfinput without NUM_LAND_CAT: MODIFIED_IGBP_MODIS_NOAH with 20 categories (input_wrf.F:642-654).

  start_inputs_test.py CPPWRF_BINARY WORK_DIR [bdy|times|names|sst|landcat ...]   (from the repository root; exit 77 without
                                                 ${CPPWRF_WRF_RUNS}/run_P4_r8/steps or without NetCDF)
"""
import glob
import os
import shutil
import subprocess
import sys


def main():
    binary, work, only = sys.argv[1], os.path.abspath(sys.argv[2]), sys.argv[3:]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    import netCDF4
    import numpy as np
    fails = 0

    def check(what, ok, note=""):
        nonlocal fails
        print(f"{'ok  ' if ok else 'FAIL'} {what}{': ' + str(note) if note and not ok else ''}", flush=True)
        fails += not ok

    def on(part):
        return not only or part in only

    def raw(ds):
        ds.set_auto_maskandscale(False)
        ds.set_auto_chartostring(False)
        return ds

    def inputs(name, *own):  # a directory with links to P4's files, private copies of `own`
        d = os.path.join(work, name, "in")
        shutil.rmtree(os.path.dirname(d), ignore_errors=True)
        os.makedirs(d)
        for f in glob.glob(os.path.join(data, "*")):
            b = os.path.basename(f)
            if b in own:
                shutil.copy(os.path.realpath(f), os.path.join(d, b))
                os.chmod(os.path.join(d, b), 0o644)
            elif not b.startswith(("wrfout", "wrfrst")):
                os.symlink(os.path.realpath(f), os.path.join(d, b))
        return d

    def run(d, *sets):  # (exit code, log, wrfout file)
        out = os.path.join(os.path.dirname(d), "out")
        cmd = [binary, "configs/real_p4_r8.ini"]
        for s in ("run.run_time=120", f"output.dir={out}", f"real.dir={d}", "output.format=wrfout",
                  "output.out_interval=1", "output.diag_interval=1000", "cppwrf.allow_unverified=true", *sets):
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if "NetCDF" in r.stdout + r.stderr and "require" in r.stdout + r.stderr:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        f = sorted(glob.glob(os.path.join(out, "wrfout_d01_*")))
        return r.returncode, (r.stdout + r.stderr).strip()[-300:], f[0] if f else None

    def differing(a, b):
        with netCDF4.Dataset(a) as x, netCDF4.Dataset(b) as y:
            raw(x), raw(y)
            return [v for v in y.variables if v not in x.variables or x[v][:].tobytes() != y[v][:].tobytes()]

    def same(what, res, ref):
        rc, log, f = res
        check(what + ": runs", rc == 0 and f is not None, log)
        if rc == 0 and f:
            dif = differing(f, ref)
            check(what + ": the plain run's output", not dif, dif[:10])

    ref = None
    if on("bdy") or on("names"):
        rc, log, ref = run(inputs("plain"))
        check("the plain run", rc == 0, log)
        if rc:
            return 1
    if on("bdy"):
        meta = "md___{}bdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_"
        for name, first, second in (("bdy_before", "2026-10-11_18:00:00", "2026-10-12_00:00:00"),
                                    ("bdy_after", "2026-10-12_06:00:00", "2026-10-12_12:00:00")):
            d = inputs(name, "wrfbdy_d01")
            with netCDF4.Dataset(d + "/wrfbdy_d01", "a") as ds:
                raw(ds)

                def put(var, rec, text):
                    ds[var][rec] = np.array(list(text), "S1")
                n = ds.dimensions["Time"].size
                if name == "bdy_before":
                    for v in ds.variables.values():
                        if v.dimensions[0] == "Time":
                            for t in range(n, 0, -1):
                                v[t] = v[t - 1]
                    for v in ("T_BXS", "U_BXS", "T_BTXS"):
                        ds[v][0] = ds[v][0] * 1.05 + 1
                put("Times", 0, first)
                put(meta.format("this"), 0, first)
                put(meta.format("next"), 0, second)
                if name == "bdy_after" and n > 1:
                    for t in range(1, n):  # one record only counts: the first one's time is after the start
                        put(meta.format("this"), t, f"2026-10-{12 + (6 + 6 * t) // 24:02d}_{(6 + 6 * t) % 24:02d}:00:00")
                        put(meta.format("next"), t, f"2026-10-{12 + (12 + 6 * t) // 24:02d}_{(12 + 6 * t) % 24:02d}:00:00")
            if name == "bdy_before":
                same("wrfbdy with a record before the start", run(d), ref)
            else:
                rc, log, _ = run(d)
                check("wrfbdy that begins after the start: refused", rc != 0 and "after the simulation start" in log, log)
    if on("times"):
        for how in ("missing", "20 characters"):
            d = inputs("times_" + how[:2])
            src = os.path.realpath(d + "/wrfinput_d01")
            os.remove(d + "/wrfinput_d01")
            with netCDF4.Dataset(src) as x, netCDF4.Dataset(d + "/wrfinput_d01", "w", format="NETCDF3_64BIT_OFFSET") as y:
                raw(x)
                y.setncatts({k: x.getncattr(k) for k in x.ncattrs()})
                for k, m in x.dimensions.items():
                    y.createDimension(k, None if m.isunlimited() else 20 if k == "DateStrLen" and how[0] == "2" else m.size)
                for k, v in x.variables.items():
                    if k == "Times" and how == "missing":
                        continue
                    u = y.createVariable(k, v.dtype, v.dimensions)
                    u.setncatts({z: v.getncattr(z) for z in v.ncattrs()})
                    raw(u) if hasattr(u, "set_auto_chartostring") else None
                    for t in range(v.shape[0]):
                        u[t] = np.append(v[t], [b"0"]).astype("S1") if k == "Times" else v[t]
            rc, log, _ = run(d)
            check(f"wrfinput with Times {how}: stops", rc != 0 and "Times" in log, log)
    if on("names"):
        d = inputs("names")
        far = os.path.join(work, "names", "far")
        os.makedirs(far)
        for a, b in (("wrfinput_d01", "init_d01"), ("wrfbdy_d01", "sides_d01")):
            os.rename(f"{d}/{a}", f"{far}/{b}")
        same("absolute input names", run(d, f"real.wrfinput={far}/init_d01", f"real.wrfbdy={far}/sides_d01"), ref)
    if on("sst"):
        def low(path, add):
            with netCDF4.Dataset(data + "/wrfinput_d01") as x, netCDF4.Dataset(path, "w", format="NETCDF3_64BIT_OFFSET") as y:
                raw(x)
                y.setncatts({k: x.getncattr(k) for k in x.ncattrs()})
                for k in ("Time", "DateStrLen", "west_east", "south_north"):
                    y.createDimension(k, None if k == "Time" else x.dimensions[k].size)
                for k in ("Times", "SST", "SEAICE", "VEGFRA", "ALBBCK", "LAI", "UOCE", "VOCE"):
                    if k in x.variables and all(m in y.dimensions for m in x[k].dimensions):
                        y.createVariable(k, x[k].dtype, x[k].dimensions)[0:1] = x[k][0:1]
                y["SST"][0] = np.where(x["XLAND"][0] > 1.5, x["TSK"][0] + add, x["TSK"][0])
        sst = ("phys.sst_update=1", "phys.auxinput4_interval=360")
        d = inputs("sst")
        low(d + "/wrflowinp_d01", 2.0)
        rc, log, sref = run(d, *sst)
        check("sst_update with the default names", rc == 0, log)
        d = inputs("sst_alt")
        os.rename(d + "/wrfinput_d01", d + "/wrfinput_alt_d01")
        low(d + "/wrflowinp_d01", 2.0)
        low(d + "/wrflowinp_alt_d01", 5.0)
        if rc == 0:
            same("wrfinput_alt_d01 beside wrflowinp_d01 and wrflowinp_alt_d01", run(d, *sst, "real.wrfinput=wrfinput_alt_d01"), sref)
    if on("landcat"):
        d = inputs("landcat", "wrfinput_d01")
        with netCDF4.Dataset(d + "/wrfinput_d01", "a") as ds:
            mminlu = ds.MMINLU
            ds.delncattr("NUM_LAND_CAT")
        want = 20 if mminlu.strip() == "MODIFIED_IGBP_MODIS_NOAH" else 24
        rc, log, f = run(d, f"output.wrf_namelist={work}/no_namelist.input", f"real.num_land_cat={want}")
        check(f"wrfinput without NUM_LAND_CAT ({mminlu.strip()}), num_land_cat = {want}: runs", rc == 0 and f is not None, log)
        if rc == 0 and f:
            with netCDF4.Dataset(f) as ds:
                check(f"NUM_LAND_CAT = {want} in wrfout", int(ds.NUM_LAND_CAT) == want, int(ds.NUM_LAND_CAT))
    shutil.rmtree(work, ignore_errors=True)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
