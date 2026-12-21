#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The restart alarm of a resumed run, with a restart interval that is not a multiple of the time step.

WRF (external/esmf_time_f90/ESMF_Clock.F90, ESMF_ClockAdvance; share/input_wrf.F, restart_only):
 - an uninterrupted run rings at the first step with PrevRingTime + interval <= time, and then adds the interval to
   PrevRingTime (the rings stay on the multiples of the interval);
 - a run resumed from a restart file sets RingTime = restart time + WRF_ALARM_SECS_TIL_NEXT_RING_51 (output_wrf.F:
   interval - (time - PrevRingTime)); the first ring is the step with RingTime <= time < RingTime + dt, and it sets
   PrevRingTime to that step's time, so the later rings are counted from it, not from the multiples.
WRF 4.8.0 (em_real, time_step 50 s, restart_interval 2 min, 700 s): restart files at 150, 250, 400, 500, 600 s; the
run resumed from the file of 150 s: 250, 400, 500, 650 s (WRF_ALARM_SECS_TIL_NEXT_RING_51 = 120, 90, 110, 80); resumed
with restart_interval = 0: one file, of 250 s (1700000000: the forever interval).

The test runs em_quarter_ss (11 x 11 cells, dt 12 s, restart interval 20 s, 144 s), resumes it from its wrfrst file
of 24 s and compares the times of the wrfrst files, and the seconds to the next ring they carry, with that rule. The
run resumed from CPPWRF's own restart_000002.nc continues the uninterrupted run: the same rings and wrfrst files
(variables and global attributes); with another restart interval it rings as a run resumed from the wrfrst file.
A resumed interval shorter than the file's seconds to the next ring (12 s) rings first and writes interval - (time -
PrevRingTime). A resumed run dates its files from the wrfrst file's SIMULATION_START_DATE (run.start_date = the
restart time, the namelist start of WRF's resumed run, changes nothing), and STEPRA is ra_init's in the build's REAL.
CPPWRF's own file at a last step that does not ring carries the seconds to the alarm's next ring (the earlier of the
pending RingTime and PrevRingTime + interval) and the simulation start, so that a chain wrfrst -> restart_NNNNNN.nc ->
resumed run rings and dates its files as WRF's alarm and input_wrf do. A time step of 60 / 11 s takes the whole seconds
of the exact clock.

  restart_alarm_test.py CPPWRF_BINARY WORK_DIR     (from the repository root; exit 77 without
                                                    ${CPPWRF_WRF_REF}/run_qss/input_sounding or without NetCDF)
"""
import glob
import math
import os
import re
import shutil
import subprocess
import sys
from fractions import Fraction

import numpy as np


def wrf_rings(dt, iv, t_end, t0=0, secs_to_ring=None):
    """(time, seconds to the next ring written at that time) of WRF's restart alarm from t0 to t_end; secs_to_ring:
    the WRF_ALARM_SECS_TIL_NEXT_RING_51 of the restart file a resumed run starts from. dt may be a Fraction (a time
    step of time_step_fract): the times are then the whole seconds of the file names, and the seconds to the next ring
    the interval minus the whole seconds of time - PrevRingTime (WRFU_TimeIntervalGet's S)."""
    prev, cur, out = t0, t0, []
    ring_time = None if secs_to_ring is None else t0 + secs_to_ring
    while cur + dt <= t_end:
        cur += dt
        if ring_time is not None and ring_time <= cur < ring_time + dt:
            prev, ring_time = cur, None
        elif iv > 0 and prev + iv <= cur:
            prev += iv
        else:
            continue
        # restart_interval = 0: the forever interval (1700000000 s, written unchanged)
        out.append((math.floor(cur), iv - math.floor(cur - prev) if iv > 0 else 1700000000))
    return out


def main():
    binary, work = sys.argv[1], sys.argv[2]
    fails = 0

    def check(what, got, want):
        nonlocal fails
        if got == want:
            print(f"ok   {what}: {got}")
        else:
            fails += 1
            print(f"FAIL {what}: {got}, WRF: {want}")

    # the rule against WRF 4.8.0's own files
    check("rule, uninterrupted (WRF 4.8.0)", wrf_rings(50, 120, 700), [(150, 90), (250, 110), (400, 80), (500, 100), (600, 120)])
    check("rule, resumed (WRF 4.8.0)", wrf_rings(50, 120, 700, 150, 90), [(250, 120), (400, 90), (500, 110), (650, 80)])
    check("rule, resumed, restart_interval = 0 (WRF 4.8.0)", wrf_rings(50, 0, 700, 150, 90), [(250, 1700000000)])

    sounding = os.path.join(os.environ.get("CPPWRF_WRF_REF", ""), "run_qss", "input_sounding")
    if not os.path.isfile(sounding):
        print(f"skip: no {sounding}")
        return 77
    dt, iv, t_end = 12, 20, 144
    # an FP32 build: a value no suite case of the build runs (the first candidate without a row of the build, and for
    # cuda_fast of cuda_sp_id, in data/verified_options.txt; tke_adv_opt acts on no field with km_opt = 1, ifsnow,
    # kim_tofd and tofd_factor on none without the slab LSM / the revised MM5 surface layer), so that the
    # files carry an option=<build>:...:unverified entry (em_quarter_ss's own values have FP32 cases since FP32 parity 1)
    version = subprocess.run([binary, "--version"], capture_output=True, text=True).stdout.split()
    fp32_build = (version[version.index("build") + 1] if "build" in version[:-1] else "") if "float32" in version else ""
    fp64_only = []
    if fp32_build:
        lookup = {fp32_build, "cuda_sp_id"} if fp32_build == "cuda_fast" else {fp32_build}
        rows, keys = set(), {}
        with open(os.path.join("data", "verified_options.txt"), encoding="utf-8") as f:
            for ln in f:
                p = ln.split()
                if len(p) >= 4 and p[0] == "key":
                    keys[p[1]] = p[3]
                elif len(p) >= 3 and p[0] in lookup:
                    rows.add((p[1], p[2]))
        for key, value in (("dyn.tke_adv_opt", "2"), ("dyn.momentum_adv_opt", "3"), ("phys.ifsnow", "0"),
                           ("phys.kim_tofd", "1"), ("phys.tofd_factor", "0.004")):
            if key in keys and keys[key] != value and (key, value) not in rows:
                fp64_only = [f"{key}={value}"]
                break
        else:
            print(f"FAIL every FP64-only candidate has an FP32 case of {fp32_build}: add another")
            return 1
    # (a resumed Kessler run is no suite case: the verified-combination gate, data/verified_combos.txt, only warns)
    base = [binary, "configs/wrf_quarter_ss.ini", "--set", "domain.nx=11", "--set", "domain.ny=11",
            "--set", "cppwrf.allow_unverified=true",
            "--set", f"run.run_time={t_end}", "--set", f"restart.interval={iv}",
            "--set", "output.format=wrfout", "--set", "output.out_interval=1000", "--set", "output.diag_interval=1000"]
    for s in fp64_only:
        base += ["--set", s]

    def run(name, extra):
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(work, exist_ok=True)
        r = subprocess.run(base + ["--set", f"output.dir={d}"] + extra, capture_output=True, text=True)
        if r.returncode != 0:
            if "require NetCDF" in r.stdout + r.stderr:
                print("skip: no NetCDF in this build")
                sys.exit(77)
            print(f"FAIL {name}: exit {r.returncode}: {(r.stdout + r.stderr).strip().splitlines()[-1:]}")
            sys.exit(1)
        import netCDF4
        out = []
        for f in sorted(glob.glob(os.path.join(d, "wrfrst_d01_*"))):
            h, m, s = (int(x) for x in f[-8:].split(":"))
            with netCDF4.Dataset(f) as nc:
                out.append((h * 3600 + m * 60 + s, int(nc.getncattr("WRF_ALARM_SECS_TIL_NEXT_RING_51"))))
        return d, out

    d, got = run("uninterrupted", [])
    want = wrf_rings(dt, iv, t_end)
    check("uninterrupted run, (time, seconds to the next ring)", got, want)
    t0, secs = want[0]
    first = glob.glob(os.path.join(d, f"wrfrst_d01_*_00:00:{t0:02d}"))
    if not first:
        print(f"FAIL no restart file of {t0} s to resume from")
        return 1
    _, got = run("resumed", ["--set", f"run.restart_file={first[0]}"])
    check(f"run resumed from {t0} s, (time, seconds to the next ring)", got, wrf_rings(dt, iv, t_end, t0, secs))
    # a restart interval shorter than the file's seconds to the next ring (12 s < 16 s): the interval rings before the
    # pending RingTime (ESMF_ClockAdvance's PRED3: PrevRingTime += interval) and output_wrf writes interval - (time -
    # PrevRingTime), it does not read RingTime
    _, got = run("resumed_iv12", ["--set", f"run.restart_file={first[0]}", "--set", "restart.interval=12"])
    check(f"run resumed from {t0} s with restart.interval = 12", got, wrf_rings(dt, 12, t_end, t0, secs))
    # the namelist's start of a resumed run is the restart time: the files' dates count from the simulation start of
    # the wrfrst file (input_wrf), whatever run.start_date says
    d2, got = run("resumed_start", ["--set", f"run.restart_file={first[0]}",
                                    "--set", f"run.start_date=0001-01-01_00:00:{t0:02d}"])
    check(f"run resumed from {t0} s with run.start_date = the restart time", got, wrf_rings(dt, iv, t_end, t0, secs))
    import netCDF4
    starts = sorted({netCDF4.Dataset(f).getncattr("SIMULATION_START_DATE")
                     for f in glob.glob(os.path.join(d2, "wrf*_d01_*"))})
    check("its SIMULATION_START_DATE", starts, ["0001-01-01_00:00:00"])
    # ra_init's STEPRA = max(nint(radt*60./dt), 1) in WRF's REAL: radt = 2.1 min, dt = 12 s is 10.499999 in real*4
    # (10), 10.500000000000002 in real*8 (11)
    prec = subprocess.run([binary, "--version"], capture_output=True, text=True).stdout
    d3, _ = run("stepra", ["--set", "phys.radt=2.1", "--set", f"run.run_time={4 * dt}"])
    with netCDF4.Dataset(sorted(glob.glob(os.path.join(d3, "wrfrst_d01_*")))[0]) as nc:
        check("STEPRA of radt = 2.1 min, dt = 12 s", int(nc["STEPRA"][0]), 10 if "float32" in prec else 11)
    # restart_interval = 0 in the resumed run: the alarm keeps the file's RingTime and rings once (WRF 4.8.0: the run
    # resumed from 150 s with restart_interval = 0 writes one wrfrst file, of 250 s, with 1700000000 seconds to go)
    _, got = run("resumed_iv0", ["--set", f"run.restart_file={first[0]}", "--set", "restart.interval=0"])
    check(f"run resumed from {t0} s with restart.interval = 0", got, wrf_rings(dt, 0, t_end, t0, secs))
    # CPPWRF's own restart file of that time carries the alarm as the run has it (PrevRingTime): the resumed run
    # rings where the uninterrupted one rings, and its wrfrst files are the uninterrupted run's (every variable and
    # global attribute: START_DATE and alarm 55 count from the start of the run that wrote the file)
    native = os.path.join(d, f"restart_{t0 // dt:06d}.nc")
    dn, got = run("resumed_native", ["--set", f"run.restart_file={native}"])
    check(f"run resumed from {t0} s (CPPWRF's restart file), (time, seconds to the next ring)", got,
          [x for x in want if x[0] > t0])
    # with another restart.interval (30 s, 12 s, 0) the file's PrevRingTime is of no use: the alarm of a run resumed
    # from WRF's file, from the restart time and the file's seconds to the next ring
    for iv2 in (30, 12, 0):
        _, got = run(f"resumed_native_iv{iv2}", ["--set", f"run.restart_file={native}", "--set", f"restart.interval={iv2}"])
        check(f"run resumed from {t0} s (CPPWRF's restart file) with restart.interval = {iv2}", got,
              wrf_rings(dt, iv2, t_end, t0, secs))
    # (CPPWRF_UNVERIFIED_OPTIONS: the resumed run, a resumed Kessler run, is no suite case and carries the
    # combination's mark, the uninterrupted run is verified and has none; checked apart, the rest compared. An FP32
    # build's runs of em_quarter_ss also carry the option values no FP32 suite case runs (data/verified_options.txt:
    # option=<build>:KEY=VALUE:unverified; at least the value set above) in both runs, and the resumed run the pair
    # feature.restart=1,run.case=em_quarter_ss besides (no FP32 suite case resumes an ideal run); an FP64 build's none)
    mark = "CPPWRF_UNVERIFIED_OPTIONS"
    fp32 = "float32" in prec.split()
    for f in sorted(glob.glob(os.path.join(dn, "wrfrst_d01_*"))):
        with netCDF4.Dataset(f) as b, netCDF4.Dataset(os.path.join(d, os.path.basename(f))) as a:
            a.set_auto_maskandscale(False)
            b.set_auto_maskandscale(False)
            marks, opts = [], []
            for x in (a, b):
                parts = str(x.getncattr(mark)).split(";") if mark in x.ncattrs() else []
                opts.append([p for p in parts if p.startswith("option=")])
                marks.append(";".join(p for p in parts if not p.startswith("option=")) or None)
            if marks[1] is not None and re.fullmatch(r"combination=\w+:restart:1(\.0){9}:unverified", str(marks[1])):
                marks[1] = "combination=<build>:restart:1.0.0.0.0.0.0.0.0.0:unverified"
            check(f"{os.path.basename(f)} {mark} (uninterrupted, native resume)", marks,
                  [None, "combination=<build>:restart:1.0.0.0.0.0.0.0.0.0:unverified"])
            # the resumed run's own entry: an FP32 build has no suite case of a resumed em_quarter_ss (the paired
            # feature.restart / run.case row), so the native resume carries the uninterrupted run's entries plus
            # exactly that pair; an FP64 build neither
            resume_pair = [f"option={fp32_build}:feature.restart=1,run.case=em_quarter_ss:unverified"] if fp32 else []
            check(f"{os.path.basename(f)} {mark} option entries: the uninterrupted run's in both runs, plus the "
                  "resumed run's pair, present in FP32 builds only",
                  (sorted(opts[0] + resume_pair) == sorted(opts[1]), bool(opts[0]),
                   all(re.fullmatch(r"option=\w+:[\w.]+=.*:unverified", p) for p in opts[1]),
                   all(f"option={fp32_build}:{x}:unverified" in opts[0] for x in fp64_only)),
                  (True, fp32, True, True))
            atts = sorted(k for k in set(a.ncattrs()) | set(b.ncattrs()) if k != mark and
                          (k not in a.ncattrs() or k not in b.ncattrs() or str(a.getncattr(k)) != str(b.getncattr(k))))
            vs = sorted(n for n in a.variables if n not in b.variables or
                        a.variables[n][:].tobytes() != b.variables[n][:].tobytes())
            check(f"{os.path.basename(f)} of the native resume: differing attributes, variables", (atts, vs), ([], []))

    # a chain wrfrst -> CPPWRF's own file -> resumed run. The run resumed from the wrfrst file of 60 s (restart interval
    # 60 s: 60 s to the next ring, RingTime 120 s) with restart.interval = 24 rings by the interval at 84 s and ends at
    # 96 s, where its own restart file has the seconds to the alarm's next ring, 108 s (PrevRingTime 84 + 24, before
    # the pending RingTime 120 s: ESMF_ClockAdvance rings at either), and the simulation start of the wrfrst file
    # (run.start_date = the restart time, as the namelist start of WRF's resumed run). The run resumed from that file
    # with restart.interval = 36 rings first at 108 s and dates its files from the simulation start.
    d60, got = run("iv60", ["--set", "restart.interval=60"])
    check("restart.interval = 60, (time, seconds to the next ring)", got, wrf_rings(dt, 60, t_end))
    f60 = glob.glob(os.path.join(d60, "wrfrst_d01_*_00:01:00"))
    if not f60:
        print("FAIL no restart file of 60 s to resume from")
        return 1
    late = ["--set", "run.start_date=0001-01-01_00:01:00"]
    db, got = run("chain_b", ["--set", f"run.restart_file={f60[0]}", "--set", "restart.interval=24",
                              "--set", "run.run_time=96"] + late)
    check("run resumed from 60 s with restart.interval = 24 to 96 s", got, wrf_rings(dt, 24, 96, 60, 60))
    nb = os.path.join(db, f"restart_{96 // dt:06d}.nc")
    with netCDF4.Dataset(nb) as nc:
        check(f"{os.path.basename(nb)}: seconds to the next ring, simulation start",
              (int(nc.getncattr("WRF_ALARM_SECS_TIL_NEXT_RING_51")),
               nc.getncattr("SIMULATION_START_DATE") if "SIMULATION_START_DATE" in nc.ncattrs() else None),
              (12, "0001-01-01_00:00:00"))
    dc, got = run("chain_c", ["--set", f"run.restart_file={nb}", "--set", "restart.interval=36"] + late)
    check("run resumed from that file (96 s) with restart.interval = 36", got, wrf_rings(dt, 36, t_end, 96, 12))
    starts = sorted({netCDF4.Dataset(f).getncattr("SIMULATION_START_DATE")
                     for f in glob.glob(os.path.join(dc, "wrf*_d01_*"))})
    check("its SIMULATION_START_DATE", starts, ["0001-01-01_00:00:00"])

    # a time step of 60 / 11 s (time.dt_den = 11, as a nest's parent_dt / parent_time_step_ratio) and a restart
    # interval of 55 s: the alarm rings at 60 s (11 steps; 59.99999999999999 s in floating point) with PrevRingTime
    # 55 s, 55 - 5 = 50 s to the next ring, and at 114 6/11 s with 55 - 4 = 51 s
    fdt = Fraction(60, 11)
    _, got = run("dt60_11", ["--set", f"time.dt={float(fdt)!r}", "--set", "time.dt_den=11",
                             "--set", "restart.interval=55", "--set", "run.run_time=120"])
    check("time step 60 / 11 s, restart.interval = 55", got, wrf_rings(fdt, 55, 120))
    # and history every 60 s (11 steps): output_wrf's WRF_ALARM_SECS_TIL_NEXT_RING_01 = 60 - (time - PrevRingTime) in
    # whole seconds of the exact clock, truncated: 60 - 54 = 6 at 114 6/11 s (60 at 60 s, where it rang); WRF 4.8.0's
    # wrfrst files of N3s's d01 with time_step 5 + 5/11, history_interval_s 60, restart_interval_s 55: 60 and 6
    d, got = run("dt60_11_hist", ["--set", f"time.dt={float(fdt)!r}", "--set", "time.dt_den=11",
                                  "--set", "restart.interval=55", "--set", "run.run_time=120",
                                  "--set", "output.out_interval=11"])
    hist = []
    for f in sorted(glob.glob(os.path.join(d, "wrfrst_d01_*"))):
        with netCDF4.Dataset(f) as nc:
            hist.append(int(nc.getncattr("WRF_ALARM_SECS_TIL_NEXT_RING_01")))
    check("time step 60 / 11 s, history every 60 s: WRF_ALARM_SECS_TIL_NEXT_RING_01", hist,
          [60 - (math.floor(t - 60 * math.floor(t / 60)) if t % 60 else 0) for t, _ in wrf_rings(fdt, 55, 120)])

    # adjust_output_times (adjust_io_timestr, share/module_io_domain.F:446): the wrfout name and Times are the resumed
    # run's start + the whole history intervals (the namelist's 60 s, which input_wrf does not change) since then; the
    # alarm itself takes the file's 36 s to the next ring as its interval (24 s: frames at 60, 96, 132 s). XTIME stays
    # the clock's. A frame with the date of the record before it replaces that record (GetTimeIndex): 132 s after 96 s.
    def frames(d):
        """[(seconds of the file name, [(Times, XTIME) in s of its records])] of the wrfout files"""
        sec = lambda x: int(x[-5:-3]) * 60 + int(x[-2:])
        out = []
        for f in sorted(glob.glob(os.path.join(d, "wrfout_d01_*"))):
            with netCDF4.Dataset(f) as nc:
                out.append((sec(f), [(sec(b"".join(t.tolist()).decode()), round(float(x) * 60))
                                     for t, x in zip(nc["Times"][:], nc["XTIME"][:])]))
        return out

    adjust = ["--set", "output.adjust_output_times=true"]
    d, _ = run("adjust_seed", ["--set", "output.out_interval=5"] + adjust)
    check("adjust_output_times, uninterrupted: wrfout name, (Times, XTIME) in s", frames(d),
          [(0, [(0, 0), (60, 60), (120, 120)])])
    f24 = ["--set", "run.restart_file=" + glob.glob(os.path.join(d, "wrfrst_d01_*_00:00:24"))[0],
           "--set", "output.out_interval=5"]
    d, _ = run("adjust_on", f24 + adjust)
    check("resumed from 24 s, adjust_output_times = true", frames(d), [(24, [(24, 60), (84, 132)])])
    d, _ = run("adjust_off", f24)
    check("resumed from 24 s, adjust_output_times = false", frames(d), [(60, [(60, 60), (96, 96), (132, 132)])])

    # input_wrf takes the alarms of a restart file with the code's MAX_WRF_ALARMS (55) only: with 54 the resumed run
    # keeps set_timekeeping's, the namelist's intervals from the restart time (history 60 s: 84, 144 s, not the file's
    # 36 s; restart interval 50 s: 84, 132 s; 0: none, where the file's RingTime rings once)
    f54 = os.path.join(work, os.path.basename(f24[1].split("=")[1]))
    shutil.copy(f24[1].split("=")[1], f54)
    with netCDF4.Dataset(f54, "a") as nc:
        check("MAX_WRF_ALARMS of the wrfrst file", int(nc.getncattr("MAX_WRF_ALARMS")), 55)
        nc.setncattr("MAX_WRF_ALARMS", np.int32(54))
    r54 = ["--set", f"run.restart_file={f54}", "--set", "output.out_interval=5"]
    d, got = run("alarms54", r54 + ["--set", "restart.interval=50"])
    check("resumed from 24 s, MAX_WRF_ALARMS 54: restart files", got, wrf_rings(dt, 50, t_end, 24))
    check("resumed from 24 s, MAX_WRF_ALARMS 54: frames", frames(d), [(84, [(84, 84), (144, 144)])])
    _, got = run("alarms54_iv0", r54 + ["--set", "restart.interval=0"])
    check("resumed from 24 s, MAX_WRF_ALARMS 54, restart.interval = 0", got, [])

    # a run resumed from a wrfrst file of a time that is not a whole minute: input_wrf's RingTime counts from the
    # restart time (the resumed clock's start), not from XTIME (minutes, REAL: 516 s = 8.6 min, 8.6000004 in real*4,
    # 516.0000229 s, which missed the ring of 1032 s by more than the step's tolerance in the FP32 build)
    d, got = run("iv516", ["--set", "restart.interval=516", "--set", "run.run_time=1104"])
    check("restart.interval = 516, (time, seconds to the next ring)", got, wrf_rings(dt, 516, 1104))
    f516 = glob.glob(os.path.join(d, "wrfrst_d01_*_00:08:36"))
    if not f516:
        print("FAIL no restart file of 516 s to resume from")
        return 1
    _, got = run("resumed_516", ["--set", f"run.restart_file={f516[0]}", "--set", "restart.interval=120",
                                 "--set", "run.run_time=1104"])
    check("run resumed from 516 s with restart.interval = 120", got, wrf_rings(dt, 120, 1104, 516, 516))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
