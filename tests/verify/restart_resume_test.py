#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Runs resumed from restart files with changed output or physics intervals (P1, dt 60 s, a few steps).

- CPPWRF's own restart_<step>.nc continues the run that wrote it, also in WRF's files: the wrfrst files after the
  restart step are the uninterrupted run's (variables and global attributes, START_DATE and the alarms among them);
  with another output.out_interval the history alarm rings at the new interval counted from that run's start.
  With another restart.interval the restart alarm is that of a run resumed from WRF's file (RingTime = the restart
  time + WRF_ALARM_SECS_TIL_NEXT_RING_51, PrevRingTime = the restart time). Another phys.auxhist3_interval with
  output_diagnostics = 1 is refused (CLWRF's sums of the file's interval).
- A run resumed from a wrfrst file computes phy_init's step counts from its own options as wrf.exe does (bldt 2 min,
  radt 2 min: STEPBL = STEPRA = 2 in its next wrfrst file, not the file's 1).
- A run resumed from a wrfrst file with MYJ (bldt 3 min, resumed at 1 min) writes U10E = V10E = 0 before its next
  surface-layer call: they are not in the restart stream and phy_init sets them only when not restarting (P4,
  ${CPPWRF_WRF_RUNS}/run_P4_r8/steps). HAILNC, which WSM6 does not have, and I_RAINNC above 2**24 keep the file's values.
- A moving frame (U_FRAME / V_FRAME not 0) in the wrfrst file of a resumed run or in the wrfinput file is refused
  with the file and the value; so is a wrfinput UOCE on the staggered grid (the bounded read checks the shape).
- A wrfrst file whose ITIMESTEP x dt is not its Times (WRF resumes at the whole-second Times) and a resume with
  restart.override_restart_timers / restart.write_hist_at_0h_rst = true are refused, and run with
  cppwrf.allow_unverified with every wrfout file marked. So is Noah-MP with opt_snf = 4 when the file has frozen
  precipitation of the step that the microphysics does not set.
- Without microphysics a wrfrst file with rain in it, or with snow that prec_acc_dt reads, is refused; Kessler with
  prec_acc_dt adds the file's SNOWNCV.
- A CPPWRF restart file that goes back to a wrfrst file carries the fields only WRF's files show, also through a run
  with output.format = native, and is refused without them or without its origin.

  restart_resume_test.py CPPWRF_BINARY WORK_DIR [p1|rain|snf4|p4 ...]   (parts, default all; from the repository
                    root; exit 77 without ${CPPWRF_WRF_RUNS}/run_P1_r8/steps or without NetCDF)
"""
import glob
import os
import shutil
import subprocess
import sys
import tempfile


PARTS = ("p1", "rain", "snf4", "p4")


def main():
    binary, work = sys.argv[1], sys.argv[2]
    parts = sys.argv[3:] or list(PARTS)  # independent of each other: they can run at the same time
    if set(parts) - set(PARTS):
        print(f"unknown part: {sorted(set(parts) - set(PARTS))}, one of {PARTS}", file=sys.stderr)
        return 2
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P1_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    os.makedirs(work, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=os.path.abspath(work)) as private:
        return exercise(binary, private, data, parts)


def exercise(binary, work, data, parts):
    import netCDF4
    import numpy as np
    fails = 0

    def check(what, got, want):
        nonlocal fails
        print(f"{'ok  ' if got == want else 'FAIL'} {what}: {got}" + ("" if got == want else f", want {want}"))
        fails += got != want

    def run(name, sets, fail=False, ini="configs/real_p1_r8.ini", inputs=None):
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, ini, "--set", f"output.dir={d}", "--set", f"real.dir={inputs or data}",
               "--set", "output.format=both", "--set", "output.diag_interval=1000"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if fail:
            return r.returncode, r.stdout + r.stderr
        if r.returncode != 0:
            if "require NetCDF" in r.stdout + r.stderr:
                print("skip: no NetCDF in this build")
                sys.exit(77)
            print(f"FAIL {name}: exit {r.returncode}: {(r.stdout + r.stderr).strip().splitlines()[-1:]}")
            sys.exit(1)
        return d

    def same(fa, fb):
        with netCDF4.Dataset(fa) as a, netCDF4.Dataset(fb) as b:
            a.set_auto_maskandscale(False)
            b.set_auto_maskandscale(False)
            atts = sorted(k for k in set(a.ncattrs()) | set(b.ncattrs())
                          if k not in a.ncattrs() or k not in b.ncattrs() or str(a.getncattr(k)) != str(b.getncattr(k)))
            vs = sorted(n for n in a.variables if n not in b.variables or
                        a.variables[n][:].tobytes() != b.variables[n][:].tobytes())
        return atts, vs

    def times(d, kind):
        out = []
        for f in sorted(glob.glob(os.path.join(d, f"{kind}_d01_*"))):
            with netCDF4.Dataset(f) as ds:
                out += [bytes(t).decode()[11:] for t in ds["Times"][:]]
        return out

    if "p1" in parts:
        # 4 steps, restart files every 2 (native and wrfrst), resumed from restart_000002.nc
        full = run("full", ["run.run_time=240", "restart.interval=120"])
        rsm = run("native", ["run.run_time=240", "restart.interval=120", f"run.restart_file={full}/restart_000002.nc"])
        f = "wrfrst_d01_2026-10-12_00:04:00"
        check(f"{f} of the native resume: differing attributes, variables", same(f"{full}/{f}", f"{rsm}/{f}"), ([], []))
        # the same resumed with output.out_interval = 2: history at 4 min only (every 2 steps from the start)
        rsm2 = run("native_out2", ["run.run_time=240", "restart.interval=120", "output.out_interval=2",
                                   f"run.restart_file={full}/restart_000002.nc"])
        check("native resume with output.out_interval = 2: wrfout times", times(rsm2, "wrfout"), ["00:04:00"])
        for x in (full, rsm, rsm2):  # the restart files of P1 are large
            shutil.rmtree(x, ignore_errors=True)
        # 5 steps with restart.interval 3 min: native file at the last step (5 min, PrevRingTime 3 min, 1 min to the next
        # ring), resumed with restart.interval 1 min up to 8 min. WRF's rule from the restart time: rings at 6, 7, 8 min,
        # 60 s to the next ring each (not the 3-min PrevRingTime with a 1-min interval: -60 s)
        full5 = run("full5", ["run.run_time=300", "restart.interval=180"])
        rsm5 = run("native_iv60", ["run.run_time=480", "restart.interval=60", "restart.native=false",
                                   f"run.restart_file={full5}/restart_000005.nc"])
        got = []
        for f in sorted(glob.glob(os.path.join(rsm5, "wrfrst_d01_*"))):
            with netCDF4.Dataset(f) as ds:
                got.append((f[-8:], int(ds.getncattr("WRF_ALARM_SECS_TIL_NEXT_RING_51"))))
        check("native resume with restart.interval = 60 s: (wrfrst time, seconds to the next ring)", got,
              [(f"00:{m:02d}:00", 60) for m in range(6, 9)])
        for x in (full5, rsm5):
            shutil.rmtree(x, ignore_errors=True)
        # output_diagnostics = 1: another auxhist3_interval than the file's is refused (no FP32 case runs these values:
        # an FP32 build runs them with cppwrf.allow_unverified, data/verified_options.txt)
        diag = ["phys.output_diagnostics=1", "cppwrf.allow_unverified=true"]
        fd = run("full_diag", ["run.run_time=120", "restart.interval=120", "phys.auxhist3_interval=2"] + diag)
        rc, out = run("native_aux3", ["run.run_time=240", "restart.interval=120", "phys.auxhist3_interval=3",
                                      f"run.restart_file={fd}/restart_000002.nc"] + diag, fail=True)
        check("native resume with another auxhist3_interval, output_diagnostics = 1: refused",
              (rc != 0, "phys.auxhist3_interval differs" in out), (True, True))
        shutil.rmtree(fd, ignore_errors=True)
        # wrfrst resume at 1 min with bldt = radt = 2 min: STEPBL, STEPRA from the run's own options
        w = run("wrfrst", ["run.run_time=180", "restart.interval=60", "restart.native=false"])
        r = run("wrfrst_bldt2", ["run.run_time=180", "restart.interval=60", "restart.native=false", "phys.bldt=2",
                                 "phys.radt=2", f"run.restart_file={w}/wrfrst_d01_2026-10-12_00:01:00"])
        with netCDF4.Dataset(f"{r}/wrfrst_d01_2026-10-12_00:03:00") as ds:
            check("wrfrst resume with phys.bldt = phys.radt = 2: STEPBL, STEPRA of the next wrfrst file",
                  (int(ds["STEPBL"][0]), int(ds["STEPRA"][0])), (2, 2))
        # U_FRAME of the wrfrst file (Registry ir: a resumed wrf.exe takes the file's value; the drivers here take 0): a
        # moving frame in the restart file is refused with the file and the value, as in the wrfinput file
        wf = f"{w}/wrfrst_d01_2026-10-12_00:01:00"
        fr = os.path.join(work, "frame_rst", os.path.basename(wf))
        os.makedirs(os.path.dirname(fr), exist_ok=True)
        shutil.copy(wf, fr)
        with netCDF4.Dataset(fr, "a") as ds:
            ds["U_FRAME"][0] = 5.0
        rc, out = run("wrfrst_frame", ["run.run_time=180", "restart.native=false", f"run.restart_file={fr}"], fail=True)
        check("wrfrst resume with U_FRAME = 5: refused, naming the file and the value",
              (rc != 0, f"{fr}: U_FRAME = 5, not 0" in out), (True, True))
        def marks(d):
            """CPPWRF_UNVERIFIED_OPTIONS of every wrfout file below d"""
            out = []
            for f in sorted(glob.glob(os.path.join(d, "wrfout_d01_*"))):
                with netCDF4.Dataset(f) as ds:
                    out.append(str(getattr(ds, "CPPWRF_UNVERIFIED_OPTIONS", "")))
            return out

        # AUDFIX2 R-1: WRF resumes at the file's whole-second time (Times), CPPWRF's fixed-step clock at ITIMESTEP x dt; a
        # file whose ITIMESTEP x dt is not its Times (here ITIMESTEP 2 at 00:01:00, dt 60 s: as after a change of dt or a
        # restart time that is not whole seconds) is refused, run with cppwrf.allow_unverified and its files marked
        it2 = os.path.join(work, "itimestep2", os.path.basename(wf))
        os.makedirs(os.path.dirname(it2), exist_ok=True)
        shutil.copy(wf, it2)
        with netCDF4.Dataset(it2, "a") as ds:
            ds["ITIMESTEP"][0] = 2
        rc, out = run("wrfrst_itimestep2", ["run.run_time=180", "restart.native=false", f"run.restart_file={it2}"],
                      fail=True)
        check("wrfrst resume with ITIMESTEP x dt != Times: refused", (rc != 0, "is not ITIMESTEP (2) x dt" in out),
              (True, True))
        d = run("wrfrst_itimestep2_allowed", ["run.run_time=180", "restart.native=false", f"run.restart_file={it2}",
                                              "cppwrf.allow_unverified=true"])
        m = marks(d)
        check("... with cppwrf.allow_unverified: every wrfout file marked restart_clock=itimestep_x_dt:unverified",
              (len(m) > 0, all("restart_clock=itimestep_x_dt:unverified" in x for x in m)), (True, True))
        # the intact file (ITIMESTEP 1 at 00:01:00) is not refused (run above: wrfrst_bldt2) and carries no such mark
        check("the intact wrfrst resume carries no restart_clock mark",
              any("restart_clock" in x for x in marks(r)), False)
        # AUDFIX2 R-2: override_restart_timers / write_hist_at_0h_rst = true in a resumed run (WRF resets the file's alarms
        # / writes a history frame at the restart time; CPPWRF neither): refused, run with cppwrf.allow_unverified, marked
        for key in ("override_restart_timers", "write_hist_at_0h_rst"):
            rc, out = run(f"wrfrst_{key}", ["run.run_time=180", "restart.native=false", f"run.restart_file={wf}",
                                             f"restart.{key}=true"], fail=True)
            check(f"wrfrst resume with restart.{key} = true: refused",
                  (rc != 0, f"restart.{key} = true in a resumed run" in out), (True, True))
            d = run(f"wrfrst_{key}_allowed", ["run.run_time=180", "restart.native=false", f"run.restart_file={wf}",
                                              f"restart.{key}=true", "cppwrf.allow_unverified=true"])
            m = marks(d)
            check(f"... with cppwrf.allow_unverified: every wrfout file marked restart.{key}=true:unverified",
                  (len(m) > 0, all(f"restart.{key}=true:unverified" in x for x in m)), (True, True))
        # the wrfinput's U_FRAME, V_FRAME, UOCE (one record, mass grid) in another shape or with a frame: refused before
        # anything is read (a staggered copy of the currents, two records of the frame value)
        import numpy
        from restart_guard_test import copy_nc
        with netCDF4.Dataset(os.path.join(data, "wrfinput_d01")) as ds:
            nx, ny = len(ds.dimensions["west_east"]), len(ds.dimensions["south_north"])
        stage = os.path.join(work, "stage")
        for name, edit, want in (
                ("frame", lambda n: None, "wrfinput_d01: V_FRAME = -2.5, not 0"),
                ("uoce_stag", lambda n: (("Time", "south_north", "west_east_stag"), numpy.zeros((1, ny, nx + 1)))
                 if n == "UOCE" else None, "UOCE dimension 2 is west_east_stag, expected west_east")):
            shutil.rmtree(stage, ignore_errors=True)
            os.makedirs(stage)
            for f in os.listdir(data):
                if f != "wrfinput_d01":
                    os.symlink(os.path.abspath(os.path.join(data, f)), os.path.join(stage, f))
            copy_nc(os.path.join(data, "wrfinput_d01"), os.path.join(stage, "wrfinput_d01"), edit_var=edit)
            if name == "frame":
                with netCDF4.Dataset(os.path.join(stage, "wrfinput_d01"), "a") as ds:
                    ds["V_FRAME"][0] = -2.5
            rc, out = run(f"input_{name}", ["run.run_time=60", "restart.interval=0", f"real.dir={stage}"], fail=True)
            check(f"wrfinput with {name}: refused", (rc != 0, want in out), (True, True))
    if "rain" in parts:
        w = run("rain_seed", ["run.run_time=60", "restart.interval=60", "restart.native=false"])
        wf = f"{w}/wrfrst_d01_2026-10-12_00:01:00"
        # P1 has no microphysics: hail that nothing reads goes on; snow with prec_acc_dt and any rain are refused
        kz = os.path.join(work, "kz.nc")
        shutil.copy(wf, kz)
        acc = ["run.run_time=120", "restart.native=false", "phys.prec_acc_dt=2", "cppwrf.allow_unverified=true",
               f"run.restart_file={kz}"]
        for field in ("HAILNCV", "SNOWNCV", "RAINNCV", "RAINNC"):
            with netCDF4.Dataset(kz, "a") as ds:
                ds["HAILNCV"][:] = 0.25
                ds["SNOWNCV"][:] = 0.5 if field == "SNOWNCV" else 0.
                ds["RAINNCV"][:] = 0.5 if field == "RAINNCV" else 0.
                ds["RAINNC"][:] = 2.0 if field == "RAINNC" else 0.
            rc, log = run(f"acc_{field}", acc if field != "RAINNC" else [x for x in acc if "prec_acc" not in x], fail=True)
            if field == "HAILNCV":
                check("no microphysics, prec_acc_dt, only HAILNCV in the file: resumes", rc, 0)
            else:
                check(f"no microphysics and {field} in the file: refused",
                      (rc != 0, field + " is not 0" in log, "RAIN" not in field or "KZR" in log), (True, True, True))
        # With Kessler there is a field to carry. Check what diagnostic_output_calc
        # actually receives, with distinct values in the two other frozen fields.
        ks = ["phys.mp_physics=1", "moist.species=qv,qc,qr", "restart.native=false", "phys.prec_acc_dt=2",
              "cppwrf.allow_unverified=true", "restart.interval=60", f"output.wrf_namelist={work}/no_namelist.input"]
        cold = run("ks", ks + ["run.run_time=60"])
        ksfile = f"{cold}/wrfrst_d01_2026-10-12_00:01:00"
        with netCDF4.Dataset(ksfile, "a") as ds:
            for field, value in (("SNOWNCV", 0.5), ("GRAUPELNCV", 0.25), ("HAILNCV", 0.125), ("SNOW_ACC_NC", 0.)):
                ds[field][:] = value
        resumed = run("ks_acc", ks + ["run.run_time=120", "restart.native=true", f"run.restart_file={ksfile}"])
        with netCDF4.Dataset(f"{resumed}/wrfrst_d01_2026-10-12_00:02:00") as ds:
            check("Kessler prec_acc_dt receives SNOWNCV", float(ds["SNOW_ACC_NC"][0, 10, 10]), 0.5)

        ks_native = f"{resumed}/restart_000002.nc"
        with netCDF4.Dataset(ks_native, "a") as ds:
            ds.renameVariable("snowncv", "lost_snowncv")
        rc, log = run("ks_missing", ks + ["run.run_time=180", f"run.restart_file={ks_native}"], fail=True)
        check("missing active copy of PHYI_SNOWNCV", (rc != 0, "PHYI_SNOWNCV" in log), (True, True))
    if "snf4" in parts:
        # opt_snf = 4 reads the step's hail, which WSM6 (P4) does not set: an unverified resume, marked in its files
        p4 = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
        ini = "configs/real_p4_r8.ini"
        opts = ["phys.sf_surface_physics=4", "phys.opt_snf=4", "restart.native=false", "restart.interval=60",
                f"output.wrf_namelist={work}/no_namelist.input"]
        allow = ["cppwrf.allow_unverified=true"]
        seed = run("snf4_seed", opts + allow + ["run.run_time=60"], ini=ini, inputs=p4)
        rst = f"{seed}/wrfrst_d01_2026-10-12_00:01:00"
        resume = opts + ["run.run_time=120", f"run.restart_file={rst}"]
        mark = "restart.opt_snf4=HAILNCV:unverified"

        def marked(d):
            out = []
            for kind in ("wrfout", "wrfrst"):
                for f in glob.glob(f"{d}/{kind}_d01_*"):
                    with netCDF4.Dataset(f) as ds:
                        out.append((kind, mark in str(getattr(ds, "CPPWRF_UNVERIFIED_OPTIONS", ""))))
            return sorted(set(out))
        check("opt_snf = 4 without hail in the file: no mark", marked(run("snf4_plain", resume + allow, ini=ini, inputs=p4)),
              [("wrfout", False), ("wrfrst", False)])
        with netCDF4.Dataset(rst, "a") as ds:
            ds["HAILNCV"][:] = 0.25
        rc, out = run("snf4_refused", resume, fail=True, ini=ini, inputs=p4)
        check("opt_snf = 4 with HAILNCV in the file: refused", rc != 0, True)
        check("... with cppwrf.allow_unverified: every wrfout and wrfrst file marked " + mark,
              marked(run("snf4", resume + allow, ini=ini, inputs=p4)), [("wrfout", True), ("wrfrst", True)])
    if "p4" in parts:
        # phy_init's U10E = U10, V10E = V10 (MYJSFC, QNSESFC) is inside its .NOT. restart block (module_physics_init.F:
        # 1247-1439) and U10E / V10E are not in the restart stream: P4 with MYJ resumed from its wrfrst at 1 min with
        # bldt = 3 min (no surface-layer call at step 2) has U10E = V10E = 0 in the history frame at 2 min
        p4 = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
        if not os.path.isfile(os.path.join(p4, "wrfinput_d01")):
            check(f"MYJ wrfrst resume: {p4}/wrfinput_d01 present", False, True)
        else:
            # output.wrf_namelist names no file: the WRF files take the model's options (sf_sfclay_physics 2, package
            # myjsfcscheme: U10E / V10E in wrfout, Registry hdu), not P4's namelist.input (sf_sfclay_physics 1)
            myj = ["phys.sf_sfclay_physics=2", "phys.bl_pbl_physics=2", "restart.native=false", "output.out_interval=1",
                   "cppwrf.allow_unverified=true", "phys.bucket_mm=1", f"output.wrf_namelist={work}/no_namelist.input"]
            a = run("myj_wrfrst", myj + ["run.run_time=60", "restart.interval=60"], ini="configs/real_p4_r8.ini",
                    inputs=p4)
            with netCDF4.Dataset(f"{a}/wrfrst_d01_2026-10-12_00:01:00", "a") as ds:
                ds["HAILNC"][:] = 0.25
                ds["I_RAINNC"][:] = 2**24 + 1
            b = run("myj_resume_bldt3", myj + ["run.run_time=120", "restart.interval=60", "phys.bldt=3",
                                               f"run.restart_file={a}/wrfrst_d01_2026-10-12_00:01:00"],
                    ini="configs/real_p4_r8.ini", inputs=p4)
            with netCDF4.Dataset(f"{b}/wrfout_d01_2026-10-12_00:02:00") as ds:
                ds.set_auto_mask(False)
                uv = [float(abs(ds[x][0]).max()) for x in ("U10", "V10", "U10E", "V10E")]
            check("MYJ wrfrst resume, bldt = 3: U10E = V10E = 0 at 2 min (U10, V10 not 0)",
                  (uv[0] > 0, uv[1] > 0, uv[2], uv[3]), (True, True, 0.0, 0.0))
            for kind in ("wrfout", "wrfrst"):
                with netCDF4.Dataset(f"{b}/{kind}_d01_2026-10-12_00:02:00") as ds:
                    ds.set_auto_mask(False)
                    h, n = ds["HAILNC"][:], ds["I_RAINNC"][:]
                check(f"wrfrst resume: HAILNC and I_RAINNC of the file in {kind} at 2 min",
                      (float(h.min()), float(h.max()), int(n.min()), int(n.max())), (0.25, 0.25, 2**24 + 1, 2**24 + 1))
            # ... and through CPPWRF's own restart file: wrfrst (1 min) -> restart_000002.nc -> a second resume
            native = [x for x in myj if x != "restart.native=false"] + ["restart.interval=60", "phys.bldt=3"]
            c = run("myj_resume_native", native + ["run.run_time=120", f"run.restart_file={a}/wrfrst_d01_2026-10-12_00:01:00"],
                    ini="configs/real_p4_r8.ini", inputs=p4)
            e = run("myj_resume_twice", native + ["run.run_time=180", f"run.restart_file={c}/restart_000002.nc"],
                    ini="configs/real_p4_r8.ini", inputs=p4)
            for kind in ("wrfout", "wrfrst"):
                with netCDF4.Dataset(f"{e}/{kind}_d01_2026-10-12_00:03:00") as ds:
                    ds.set_auto_mask(False)
                    h, n = ds["HAILNC"][:], ds["I_RAINNC"][:]
                check(f"resumed from the resumed run's own restart file: HAILNC and I_RAINNC in {kind} at 3 min",
                      (float(h.min()), float(h.max()), int(n.min()), int(n.max())), (0.25, 0.25, 2**24 + 1, 2**24 + 1))
            # A native-only intermediate checkpoint must still carry the WRF fields.
            mid = run("native_only", native + ["output.format=native", "run.run_time=120",
                      f"run.restart_file={a}/wrfrst_d01_2026-10-12_00:01:00"], ini="configs/real_p4_r8.ini", inputs=p4)
            checkpoint = f"{mid}/restart_000002.nc"
            check("native only: no WRF histories", glob.glob(f"{mid}/wrfout*"), [])
            with netCDF4.Dataset(checkpoint) as ds:
                check("native origin with state", ds.SCALAR_FROM_WRFRST, 1)
                check("native HAILNC", np.all(ds["PHYI_HAILNC"][:] == 0.25), True)
            opts = native + ["run.run_time=180", f"run.restart_file={checkpoint}"]
            again = run("native_back", opts, ini="configs/real_p4_r8.ini", inputs=p4)
            for kind in ("wrfout", "wrfrst"):
                with netCDF4.Dataset(f"{again}/{kind}_d01_2026-10-12_00:03:00") as ds:
                    check(f"native-only chain: {kind} hail", np.all(ds["HAILNC"][:] == 0.25), True)
                    check(f"native-only chain: {kind} integer", np.all(ds["I_RAINNC"][:] == 2**24 + 1), True)
            for i, origin in enumerate((None, 2, 0, 1)):
                with netCDF4.Dataset(checkpoint, "a") as ds:
                    if origin is None:
                        ds.delncattr("SCALAR_FROM_WRFRST")
                    else:
                        ds.SCALAR_FROM_WRFRST = float(origin)
                    if origin == 1:
                        ds.renameVariable("PHYI_HAILNC", "lost_HAILNC")
                rc, log = run(f"broken_{i}", opts + ["output.format=native"], fail=True,
                              ini="configs/real_p4_r8.ini", inputs=p4)
                reason = "PHYI_HAILNC" if origin == 1 else "FROM_WRFRST"
                check(f"broken native state ({origin})", (rc != 0, reason in log), (True, True))

            with netCDF4.Dataset(checkpoint, "a") as ds:
                ds.createDimension("short_hail", 1)
                ds.createVariable("PHYI_HAILNC", "f8", ("short_hail",))[:] = 0.25
            rc, log = run("broken_length", opts, fail=True, ini="configs/real_p4_r8.ini", inputs=p4)
            check("wrong native field length", (rc != 0, "PHYI_HAILNC" in log), (True, True))

            # an auxhist23 file written at once (WRF_ALARM_ISRINGING_24 = 1 in the file): the file's HAILNC, not 0
            with netCDF4.Dataset(f"{a}/wrfrst_d01_2026-10-12_00:01:00", "a") as ds:
                for k, v in (("WRF_ALARM_ISRINGING_24", 1), ("WRF_ALARM_SECS_TIL_NEXT_RING_24", 60)):
                    ds.setncattr(k, np.int32(v))
            nml = f"{work}/aux23.input"
            with open(f"{work}/aux23.txt", "w") as f:
                f.write("+:h:23:HAILNC\n")
            with open(nml, "w") as f:
                f.write(f"&time_control\n iofields_filename = 'aux23.txt',\n auxhist23_interval = 1,\n"
                        " io_form_auxhist23 = 2,\n frames_per_auxhist23 = 1000,\n/\n&diags\n p_lev_diags = 1,\n"
                        " num_press_levels = 1,\n press_levels = 85000,\n/\n&domains\n/\n&physics\n/\n")
            g = run("myj_resume_aux23", [x for x in myj if "wrf_namelist" not in x] + [
                f"output.wrf_namelist={nml}", "run.run_time=120", "phys.bldt=3", "diags.p_lev_diags=1",
                "diags.press_levels=85000", "output.auxhist23=1", "output.auxhist23_interval=1",
                f"run.restart_file={a}/wrfrst_d01_2026-10-12_00:01:00"], ini="configs/real_p4_r8.ini", inputs=p4)
            frames = sorted(glob.glob(f"{g}/auxhist23_d01_*"))
            check("first file of the ringing alarm", frames[:1], [f"{g}/auxhist23_d01_2026-10-12_00:01:00"])
            if frames:
                with netCDF4.Dataset(frames[0]) as ds:
                    ds.set_auto_mask(False)
                    check("first auxiliary record time", bytes(ds["Times"][0]).decode(), "2026-10-12_00:01:00")
                    check("auxhist23 written at the restart time: HAILNC of the file", float(ds["HAILNC"][0].max()), 0.25)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
