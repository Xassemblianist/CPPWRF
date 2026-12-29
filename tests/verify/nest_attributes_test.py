#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""What a run takes from which file, on N3s's inputs (a few steps; the expected values follow from WRF's source, no WRF
output is read).

- restart: WRF opens no wrfinput on a restart (mediation_wrfmain.F:137-166, mediation_integrate.F:875-908). A run resumed
  from the wrfrst files alone, one with wrfinput files that have another RDX and no THM, and one with another centre in
  wrfinput_d02 write the same files; the restart files keep every byte. Nest from a file and nest without one.
- centre: a resumed nest without an input file gets CEN_LAT / CEN_LON from its XLAT / XLONG (start_em.F:373-519), not from
  the restart file's header; a nest with one keeps the header's.
- spacing: DX and RDX of a third domain at ratios 7 and 7 are dx(1) / REAL(49) and 1. / that in the build's REAL
  (module_check_a_mundo.F:3628-3640, nest_init_utils.F:19-20).
- root: a third domain without a file has domain 1's projection and land-use attributes (nest_init_utils.F:51-99), after
  domain 1's first boundary input wrfbdy_d01's; the second domain, opened before it, wrfinput_d01's.
- stored: ISLAKE = -9999 in wrfbdy_d01 is a value, not a missing attribute (input_wrf.F:842-848).
- refusals: TRUELAT2 in wrfbdy_d01 only; no MMINLU; HYPSOMETRIC_OPT missing in d01's input (option 1 for every domain: the
  tier of a nest without a file) or in the nest's only.

  nest_attributes_test.py CPPWRF_BINARY WORK_DIR [NAME ...]   (from the repository root; exit 77 without
                                                              ${CPPWRF_WRF_RUNS}/run_N3s_r8/wrfinput_d01; needs netCDF4)"""
import hashlib
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

INPUTS = ("wrfinput_d01", "wrfinput_d02", "wrfbdy_d01")
NOFILE = ["d02.input_from_file=false", "d02.e_we=13", "d02.e_sn=13"]
RST = "2026-10-12_00:02:00"


def chain(r2, n2, r3, n3, d02_file=False):
    """three domains, the third (and, without d02_file, the second) without an input file"""
    s = ["domains.max_dom=3", "d02.parent_id=1", "d03.parent_id=2", f"d02.parent_grid_ratio={r2}",
         f"d02.parent_time_step_ratio={r2}", f"d03.parent_grid_ratio={r3}", f"d03.parent_time_step_ratio={r3}",
         f"d02.dt={60 / r2!r}", f"d03.dt={60 / r2 / r3!r}", "d03.i_parent_start=5", "d03.j_parent_start=5",
         "d03.input_from_file=false", f"d03.e_we={n3}", f"d03.e_sn={n3}", f"d02.out_interval={r2}",
         f"d03.out_interval={r2 * r3}", f"d03.diag_interval={r2 * r3}", "real.dx=15000", "real.dy=15000"]
    return s + ([] if d02_file else ["d02.input_from_file=false", f"d02.e_we={n2}", f"d02.e_sn={n2}"])


def main():
    binary, work, only = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2]), sys.argv[3:]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    import netCDF4
    import numpy
    shutil.rmtree(work, ignore_errors=True)
    os.makedirs(work)
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout.split()
    real = numpy.float32 if fp32 else numpy.float64

    def inputs(name, edits, leave=()):
        d = os.path.join(work, "in_" + name)
        os.makedirs(d)
        for f in INPUTS:
            if f in edits:
                shutil.copyfile(os.path.join(data, f), os.path.join(d, f))
                with netCDF4.Dataset(os.path.join(d, f), "r+") as nc:
                    edits[f](nc)
            elif f not in leave:
                os.symlink(os.path.realpath(os.path.join(data, f)), os.path.join(d, f))
        return d

    def run(name, sets, real_dir=None, minutes=1, allow=True):
        d = os.path.join(work, name)
        os.makedirs(d)
        cmd = [binary, "configs/real_n3_steps.ini"]
        for s in [f"output.dir={d}/o", f"output.wrf_dir={d}", f"real.dir={real_dir or data}", f"phys.table_dir={data}",
                  f"run.run_time={60 * minutes}", "output.format=wrfout", "restart.native=false"] + sets + \
                (["cppwrf.allow_unverified=true"] if allow else []):
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS="1"))
        return r.returncode, r.stdout + r.stderr, d

    def ran(name, *a, **k):
        rc, out, d = run(name, *a, **k)
        if rc != 0:
            raise AssertionError(f"exit {rc}: " + " | ".join(out.strip().splitlines()[-3:]))
        return d

    def header(d, dom, date="2026-10-12_00:00:00"):
        with netCDF4.Dataset(os.path.join(d, f"wrfout_d{dom:02d}_{date}")) as nc:
            return {a: nc.getncattr(a) for a in nc.ncattrs()}

    def contents(path):
        """every variable's and attribute's bytes"""
        with netCDF4.Dataset(path) as nc:
            nc.set_auto_maskandscale(False)
            r = {"@" + a: repr(nc.getncattr(a)) for a in nc.ncattrs()}
            r.update({v: nc[v][:].tobytes() for v in nc.variables})
            return r

    def digest(path):
        with open(path, "rb") as f:
            return hashlib.sha256(f.read()).hexdigest()

    def restart(kind, nest):
        def bad_cold(nc):
            nc["RDX"][:] = nc["RDX"][:] * 1.01
            nc.renameVariable("THM", "THM_GONE")

        def centre(nc):
            nc.setncattr("CEN_LAT", nc.getncattr("CEN_LAT") + 1)
        first = ran(f"{kind}_first", nest + ["restart.interval=120"], minutes=2)
        rst = [os.path.join(first, f"wrfrst_d{d:02d}_{RST}") for d in (1, 2)]
        before = [digest(f) for f in rst]
        go = nest + [f"run.restart_file={rst[0]}", "restart.interval=60"]
        dirs = {"none": inputs(f"{kind}_none", {}, leave=("wrfinput_d01", "wrfinput_d02")),
                "cold": inputs(f"{kind}_cold", {"wrfinput_d01": bad_cold, "wrfinput_d02": bad_cold}),
                "centre": inputs(f"{kind}_centre", {"wrfinput_d02": centre})}
        got = {}
        for n, d in dirs.items():
            o = ran(f"{kind}_{n}", go, real_dir=d, minutes=3)
            files = sorted(f for f in os.listdir(o) if f.startswith(("wrfout_", "wrfrst_")))
            assert len(files) >= 4, f"files {files}"
            got[n] = {f: contents(os.path.join(o, f)) for f in files}
            shutil.rmtree(d)
        assert [digest(f) for f in rst] == before, "a restart file changed"
        for n in ("cold", "centre"):
            for f, want in got["none"].items():
                diff = [k for k in want if got[n].get(f, {}).get(k) != want[k]]
                assert not diff, f"{n}: {f} differs from the run without wrfinput files in {diff[:8]}"
        head = got["none"][next(f for f in got["none"] if f.startswith("wrfrst_d02"))]
        with netCDF4.Dataset(rst[1]) as nc:
            assert head["@SIMULATION_INITIALIZATION_TYPE"] == repr(nc.getncattr("SIMULATION_INITIALIZATION_TYPE"))
            assert head["@MMINLU"] == repr(nc.getncattr("MMINLU"))

        # the header's centre changed in the restart file
        moved = os.path.join(work, f"{kind}_moved")
        os.makedirs(moved)
        for f in rst:
            shutil.copyfile(f, os.path.join(moved, os.path.basename(f)))
        with netCDF4.Dataset(os.path.join(moved, os.path.basename(rst[1])), "r+") as nc:
            true = nc.getncattr("CEN_LAT")
            nc.setncattr("CEN_LAT", real(true + 1))
        o = ran(f"{kind}_recentred", nest + [f"run.restart_file={moved}/{os.path.basename(rst[0])}", "restart.interval=60"],
                minutes=3)
        f, = [x for x in os.listdir(o) if x.startswith("wrfrst_d02")]
        with netCDF4.Dataset(os.path.join(o, f)) as nc:
            want = true if nest else real(true + 1)
            assert nc.getncattr("CEN_LAT") == want, f"CEN_LAT {nc.getncattr('CEN_LAT')!r}, expected {want!r}"

    def spacing():
        o = ran("spacing", chain(7, 85, 7, 29))
        want = real(15000) / real(49)
        with netCDF4.Dataset(os.path.join(o, "wrfout_d03_2026-10-12_00:00:00")) as nc:
            got = (nc.getncattr("DX"), nc["RDX"][0])
        assert got == (want, real(1) / want), f"DX, RDX {got!r}, expected {(want, real(1) / want)!r}"

    def root():
        d = inputs("root", {"wrfinput_d02": lambda nc: nc.setncattr("TRUELAT1", nc.getncattr("TRUELAT1") + 1),
                            "wrfbdy_d01": lambda nc: nc.setncattr("ISICE", nc.getncattr("ISICE") + 1)})
        o = ran("root", chain(3, 0, 3, 13, d02_file=True), real_dir=d)
        h = [header(o, k) for k in (1, 2, 3)]
        assert h[1]["TRUELAT1"] == h[0]["TRUELAT1"] + 1, "d02 does not have its own file's TRUELAT1"
        assert h[2]["TRUELAT1"] == h[0]["TRUELAT1"], f"d03 TRUELAT1 {h[2]['TRUELAT1']}, d01 {h[0]['TRUELAT1']}"
        with netCDF4.Dataset(os.path.join(data, "wrfinput_d01")) as nc:
            ice = int(nc.getncattr("ISICE"))
        o = ran("root_bdy", chain(3, 31, 3, 13), real_dir=d)
        got = [int(header(o, k)["ISICE"]) for k in (2, 3)]
        assert got == [ice, ice + 1], f"ISICE of d02, d03: {got}, expected {[ice, ice + 1]}"

    def stored():
        d = inputs("stored", {"wrfbdy_d01": lambda nc: nc.setncattr("ISLAKE", numpy.int32(-9999))})
        nml = os.path.join(d, "namelist.input")  # a file per frame: the second has the attributes after the boundary input
        with open(nml, "w") as f:
            f.write("&time_control\n frames_per_outfile = 1,\n/\n")
        o = ran("stored", ["domains.max_dom=1", f"output.wrf_namelist={nml}"], real_dir=d)
        got = int(header(o, 1, "2026-10-12_00:01:00")["ISLAKE"])
        assert got == -9999, f"ISLAKE {got} after the first boundary input"

    def refusals():
        def drop(*names):
            def change(nc):
                for n in names:
                    nc.delncattr(n)
            return change
        rows = [("truelat2", {"wrfinput_d01": drop("TRUELAT2")}, [], True, "projection attributes TRUELAT2"),
                ("mminlu", {"wrfinput_d01": drop("MMINLU"), "wrfbdy_d01": drop("MMINLU")}, [], True, "(MMINLU)"),
                ("hypso_root", {"wrfinput_d01": drop("HYPSOMETRIC_OPT")}, NOFILE, False, "below the verified tier"),
                ("hypso_nest", {"wrfinput_d02": drop("HYPSOMETRIC_OPT")}, [], True, "no valid HYPSOMETRIC_OPT")]
        for name, edits, sets, allow, message in rows:
            rc, out, _ = run("no_" + name, sets, real_dir=inputs(name, edits), allow=allow)
            assert rc != 0 and message in out, f"{name}: exit {rc}, " + " | ".join(out.strip().splitlines()[-2:])

    tests = {"restart_file": lambda: restart("file", []), "restart_nofile": lambda: restart("nofile", NOFILE),
             "spacing": spacing, "root": root, "stored": stored, "refusals": refusals}

    def one(name):
        try:
            tests[name]()
            return True, f"ok   {name}"
        except AssertionError as e:
            return False, f"FAIL {name}: {e}"
    with ThreadPoolExecutor(int(os.environ.get("JOBS", "2"))) as ex:
        res = list(ex.map(one, only or tests))
    print("\n".join(t for _, t in res))
    if all(ok for ok, _ in res):
        shutil.rmtree(work, ignore_errors=True)
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
