#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""History windows and auxiliary history streams (output.stream_alarms) in a whole run: which records each stream's
files hold, uninterrupted and resumed, the alarms' attributes in the wrfrst files, and the records themselves against
the same variables of a plain every-step history. The expected times are worked out by hand from the WRF 4.8.0 source
(set_timekeeping_alarms.inc, ESMF_ClockAdvance, med_before_solve_io, input_wrf restart_only); NO WRF run is compared.

em_quarter_ss, 11 x 11 cells, dt 12 s, 240 s, restart files every 120 s:
  history  every 40 s from 20 s to 180 s         24 72 108 144
  stream 7  every 45 s from 25 s to 180 s         36 84 132 180   (two records per file)
  stream 8  begin 65 s, no interval               72
  stream 24 every 60 s                            0 60 120 180 240
  stream 9  every 300 s, io_form 0                no file, its alarm in the wrfrst files

  stream_alarms_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                  ${CPPWRF_WRF_REF}/run_qss/input_sounding or without NetCDF)
"""
import glob
import os
import shutil
import subprocess
import sys

SPEC = "0:40:20:180:1,7:45:25:180:1,8:0:65:-1:1,9:300:0:-1:0,24:60:0:-1:1"
FOREVER = 1700000000


def main():
    binary, work = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])
    if not os.path.isfile(os.path.join(os.environ.get("CPPWRF_WRF_REF", ""), "run_qss", "input_sounding")):
        print("skip: no ${CPPWRF_WRF_REF}/run_qss/input_sounding")
        return 77
    import netCDF4
    fails = 0

    def check(what, got, want):
        nonlocal fails
        print(f"{'ok  ' if got == want else 'FAIL'} {what}: {got}" + ("" if got == want else f", want {want}"))
        fails += got != want

    os.makedirs(work, exist_ok=True)
    nl = open("tests/verify/refs/fp32par1_qss_namelist.input").read()
    nl = nl.replace("&time_control", "&time_control\n iofields_filename = 'fields.txt',\n frames_per_auxhist7 = 2,\n"
                    " auxhist7_outname = 'seven_d<domain>_<date>',", 1)
    open(os.path.join(work, "namelist.input"), "w").write(nl)
    open(os.path.join(work, "fields.txt"), "w").write("+:h:7:U,W,MU,XTIME,LU_MASK,BN2,P_HYD,P,PB,T_PHY,U_PHY,V_PHY,RHO,P_HYD_W\n+:h:8:QVAPOR\n-:h:24:C1H\n+:h:24:U\n")
    base = [binary, "configs/wrf_quarter_ss.ini"]
    for s in ("domain.nx=11", "domain.ny=11", "run.run_time=240", "restart.interval=120", "output.format=wrfout",
              "output.diag_interval=1000", f"output.wrf_namelist={work}/namelist.input"):
        base += ["--set", s]

    def run(name, *sets, allow=True):
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        cmd = base + ["--set", f"output.dir={d}"] + [x for s in sets for x in ("--set", s)]
        if allow:
            cmd += ["--set", "cppwrf.allow_unverified=true"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        text = r.stdout + r.stderr
        if "require NetCDF" in text:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        if allow and r.returncode != 0:
            print(f"FAIL {name}: exit {r.returncode}: {text.strip().splitlines()[-2:]}")
            sys.exit(1)
        return d if allow else (r.returncode, text)

    def seconds(x):
        return int(x[-8:-6]) * 3600 + int(x[-5:-3]) * 60 + int(x[-2:])

    def files(d, pre):
        """[(seconds of the file name, [seconds of its records])]"""
        out = []
        for f in sorted(glob.glob(os.path.join(d, pre + "_d01_*"))):
            with netCDF4.Dataset(f) as nc:
                out.append((seconds(f), [seconds(b"".join(t.tolist()).decode()) for t in nc["Times"][:]]))
        return out

    def times(d):
        return {n: [t for _, r in files(d, pre) for t in r]
                for n, pre in ((0, "wrfout"), (7, "seven"), (8, "auxhist8"), (9, "auxhist9"), (24, "auxhist24"))}

    def alarms(d, at):
        with netCDF4.Dataset(glob.glob(os.path.join(d, f"wrfrst_d01_*_00:0{at // 60}:00"))[0]) as nc:
            return {n: (int(nc.getncattr(f"WRF_ALARM_SECS_TIL_NEXT_RING_{n + 1:02d}")),
                        int(nc.getncattr(f"WRF_ALARM_ISRINGING_{n + 1:02d}"))) for n in (0, 7, 8, 9, 24)}

    def records(d, pre, names):
        out = {}
        for f in sorted(glob.glob(os.path.join(d, pre + "_d01_*"))):
            with netCDF4.Dataset(f) as nc:
                nc.set_auto_maskandscale(False)
                for i, t in enumerate(nc["Times"][:]):
                    for v in names:
                        out[seconds(b"".join(t.tolist()).decode()), v] = nc[v][i].tobytes()
        return out

    rc, text = run("refused", f"output.stream_alarms={SPEC}", allow=False)
    check("refused without cppwrf.allow_unverified", (rc != 0, "output.stream_alarms" in text), (True, True))
    for key in ("output.history_alarm_s=6", "output.stream_alarms=0:6:0:-1:1"):
        rc, text = run("short_restart", key, "cppwrf.allow_unverified=true", allow=False)
        check(key + " with restart", (rc != 0, "shorter than a step" in text), (True, True))
    with open(os.path.join(work, "collision.input"), "w") as f:
        f.write(nl.replace("seven_d<domain>", "wrfout_d01"))
    rc, text = run("collision", f"output.wrf_namelist={work}/collision.input", f"output.stream_alarms={SPEC}",
                   "cppwrf.allow_unverified=true", allow=False)
    check("expanded collision", (rc != 0, "two streams in one file" in text), (True, True))
    every = run("every_step", "output.out_interval=1")
    a = run("straight", f"output.stream_alarms={SPEC}")
    check("uninterrupted run", times(a), {0: [24, 72, 108, 144], 7: [36, 84, 132, 180], 8: [72], 9: [],
                                          24: [0, 60, 120, 180, 240]})
    check("stream 7's files", files(a, "seven"), [(36, [36, 84]), (132, [132, 180])])
    with netCDF4.Dataset(glob.glob(os.path.join(a, "seven_d01_*"))[0]) as nc:
        check("the mark of the files", "output.stream_alarms" in str(getattr(nc, "CPPWRF_UNVERIFIED_OPTIONS", "")), True)
    for pre, names in (("wrfout", ("U", "W", "MU", "QVAPOR", "XTIME")), ("seven", ("U", "W", "MU", "XTIME")),
                       ("auxhist8", ("QVAPOR",)), ("auxhist24", ("U",))):
        got, ref = records(a, pre, names), records(every, "wrfout", names)
        check(f"{pre}: records that are not the every-step history's", [k for k in got if got[k] != ref.get(k)], [])
    with netCDF4.Dataset(glob.glob(os.path.join(a, "seven_d01_*"))[0]) as nc:  # a stream field no code of WRF sets
        check("LU_MASK of stream 7", (nc["LU_MASK"].shape, float(abs(nc["LU_MASK"][:]).max())), ((2, 11, 11), 0.0))
    # at 120 s: 40 - (120 - 104), 45 - (120 - 81); past the window negative; the ringers are off but at the last step
    check("alarms at 120 s", alarms(a, 120), {0: (24, 0), 7: (6, 0), 8: (FOREVER, 0), 9: (180, 0), 24: (60, 0)})
    check("alarms at 240 s", alarms(a, 240), {0: (-56, 0), 7: (-24, 0), 8: (FOREVER, 0), 9: (60, 0), 24: (60, 1)})

    rst = glob.glob(os.path.join(a, "wrfrst_d01_*_00:02:00"))[0]
    again = (f"output.stream_alarms={SPEC}", f"run.restart_file={rst}")
    # the seconds left are the new interval, no end of the window; a one-shot stream is over
    b = run("resumed", *again)
    late = {0: [144, 168, 192, 216, 240], 7: [132] + list(range(144, 241, 12)), 8: [], 9: [], 24: [180, 240]}
    check("resumed from the wrfrst file", times(b), late)
    # past 120 + 180 s, the end the namelist's window would have in the resumed run
    far = run("no_end", *again, "run.run_time=360")
    check("resumed, no end of the window", times(far)[0], list(range(144, 361, 24)))
    # streams the resumed run's namelist does not set keep the file's time left (input_wrf restores every alarm)
    lost = run("lost", again[1], "output.out_interval=2")
    kept = {n: alarms(lost, 240)[n] for n in (8, 9, 24)}
    check("alarms at 240 s of streams the namelist lost", kept, {8: (FOREVER, 0), 9: (60, 0), 24: (60, 1)})
    only = run("alarm_only", "output.alarm_only_streams=9:300:0:-1:0", "output.out_interval=2")
    rc, text = run("only_plain", "output.alarm_only_streams=9:300:0:-1:0", allow=False)
    check("a stream without files is no unverified option", (rc, "alarm_only_streams" in text), (0, False))
    check("its alarm at 120 and 240 s", (alarms(only, 120)[9], alarms(only, 240)[9]), ((180, 0), (60, 0)))
    # auxiliary inputs 8 and 10 (25 + N) that never read: 600 - (120 - 3600), no interval; ringing at the last step
    def inputs(d, at):
        with netCDF4.Dataset(glob.glob(os.path.join(d, f"wrfrst_d01_*_00:0{at // 60}:00"))[0]) as nc:
            return [(int(nc.getncattr(f"WRF_ALARM_SECS_TIL_NEXT_RING_{n}")), int(nc.getncattr(f"WRF_ALARM_ISRINGING_{n}")))
                    for n in (34, 36)]
    spec = "output.alarm_only_streams=33:600:3600:-1:0,35:0:240:-1:0"
    i = run("inputs", spec)
    check("auxiliary input alarms at 120 and 240 s", (inputs(i, 120), inputs(i, 240)),
          ([(4080, 0), (FOREVER, 0)], [(3960, 0), (FOREVER, 1)]))
    # resumed: the file's time left is the first ring; PrevRingTime is the new run's begin, 120 + 3600
    i = run("inputs_resumed", spec.replace(",35:0:240:-1:0", ""), "run.restart_file="
            + glob.glob(os.path.join(i, "wrfrst_d01_*_00:02:00"))[0])
    check("auxiliary input alarms of a resumed run at 240 s", inputs(i, 240), [(4080, 0), (FOREVER, 0)])
    # rings without a file (io_form_auxinput8 0) read nothing: 60 - 0 s; input 11's ringer (37) nobody turns off. Inputout's
    # every 50 s (53): 50 - (120 - 100), 50 - (240 - 200); the boundary alarm (52) has its interval and, with no
    # specified boundary, stays ringing
    def rung(d, at, alarms=(34, 37, 52, 53)):
        with netCDF4.Dataset(glob.glob(os.path.join(d, f"wrfrst_d01_*_00:0{at // 60}:00"))[0]) as nc:
            return [(int(nc.getncattr(f"WRF_ALARM_SECS_TIL_NEXT_RING_{n}")), int(nc.getncattr(f"WRF_ALARM_ISRINGING_{n}")))
                    for n in alarms]
    i = run("inputs_ring", "output.alarm_only_streams=33:60:0:-1:0,36:0:60:-1:0,52:50:0:-1:0")
    check("alarms that ring without a file", (rung(i, 120), rung(i, 240)),
          ([(60, 0), (FOREVER, 1), (30, 1), (30, 0)], [(60, 1), (FOREVER, 1), (10, 1), (10, 0)]))
    # solve_em sets the flag before history. A restart writer must neither set nor latch it.
    with open(os.path.join(work, "fields.txt"), "a") as f:
        f.write("+:h:0:WE_JUST_D01_LBC\n+:h:7:WE_JUST_D01_LBC\n")
    flags = run("flags", "output.out_interval=1", "output.stream_alarms=7:12:0:-1:1,52:60:0:-1:0", "restart.interval=60")
    for pre in ("wrfout", "seven"):
        got = records(flags, pre, ("WE_JUST_D01_LBC",))
        check(pre + " boundary flag", [int.from_bytes(x, sys.byteorder) for x in got.values()],
              [int(t > 0 and t % 60 == 0) for t in range(0, 241, 12)])
    rc, text = run("native_override", f"run.restart_file={a}/restart_000010.nc", "restart.override_restart_timers=true",
                   "cppwrf.allow_unverified=true", again[0], allow=False)
    check("override_restart_timers with CPPWRF's own restart file is refused", (rc != 0, "no effect" in text), (True, True))
    # the namelist's alarms from the restart time (ringers on at the start, but for the history's)
    o = run("override", *again, "restart.override_restart_timers=true")
    check("resumed, override_restart_timers", times(o), {0: [144, 192, 228], 7: [156, 204], 8: [192], 9: [],
                                                         24: [120, 180, 240]})
    w = run("at_0h", *again, "restart.write_hist_at_0h_rst=true")
    check("resumed, write_hist_at_0h_rst", times(w), {n: ([120] if n != 9 else []) + t for n, t in late.items()})
    with netCDF4.Dataset(rst) as nc:  # WRF reads BN2 back (Registry irh)
        nc.set_auto_maskandscale(False)
        check("BN2 of the frame at the restart time is the restart file's",
              (records(w, "seven", ("BN2",))[120, "BN2"] == nc["BN2"][0].tobytes(), bool(nc["BN2"][0].any())), (True, True))
    # without column physics too P_HYD is the file's (phy_prep of the step before), not start_em's P + PB of a first start
    with netCDF4.Dataset(rst) as nc:
        nc.set_auto_maskandscale(False)
        check("P_HYD of the frame at the restart time is the restart file's, which is not P + PB",
              (records(w, "seven", ("P_HYD",))[120, "P_HYD"] == nc["P_HYD"][0].tobytes(),
               bool((nc["P_HYD"][0] != nc["P"][0] + nc["PB"][0]).any())), (True, True))
    # and phy_prep's other restart fields (T_PHY, ...): the file's, not zeros
    with netCDF4.Dataset(rst) as nc:
        nc.set_auto_maskandscale(False)
        names = ("T_PHY", "U_PHY", "V_PHY", "RHO", "P_HYD_W")
        got = records(w, "seven", names)
        check("phy_prep's fields of the frame at the restart time are the restart file's",
              [(got[120, v] == nc[v][0].tobytes(), bool(nc[v][0].any())) for v in names], [(True, True)] * 5)
    # Poison a saved field that has a nonzero provider too, and an output-only reset.
    marked = os.path.join(work, "marked.nc")
    shutil.copyfile(rst, marked)
    with netCDF4.Dataset(marked, "a") as nc:
        nc["DTBC"][0] = 77
        nc["SAVE_TOPO_FROM_REAL"][0] = 1
        nc["DID_STOCH"][0] = 1
        nc["LANDUSE_ISICE"][0] = 99
        nc.setncattr("ISICE", 14)
        nc["FCX"][0, 0] = 7
    with open(os.path.join(work, "fields.txt"), "a") as f:
        f.write("+:h:7:DTBC,SAVE_TOPO_FROM_REAL,DID_STOCH,LANDUSE_ISICE,FCX\n")
    marked_run = run("marked", again[0], f"run.restart_file={marked}", "restart.write_hist_at_0h_rst=true")
    with netCDF4.Dataset(sorted(glob.glob(os.path.join(marked_run, "seven_d01_*")))[0]) as nc:
        check("forced frame ownership", (float(nc["DTBC"][0]), int(nc["SAVE_TOPO_FROM_REAL"][0]),
                                         int(nc["DID_STOCH"][0]), int(nc["LANDUSE_ISICE"][0]), float(nc["FCX"][0, 0])),
              (77., 0, 0, 14, 7.))
    with netCDF4.Dataset(marked, "a") as nc:
        nc.renameVariable("FCX", "NO_FCX")
    rc, text = run("missing_field", again[0], f"run.restart_file={marked}", "restart.write_hist_at_0h_rst=true",
                   "cppwrf.allow_unverified=true", allow=False)
    check("missing restart field refused", (rc != 0, "FCX" in text), (True, True))
    # a stream without a variable: refused before the first step
    rc, text = run("empty_stream", "output.stream_alarms=9:120:120:-1:1", "cppwrf.allow_unverified=true", allow=False)
    check("a stream with files and no variable is refused at the start",
          (rc != 0, "auxhist9 has an interval" in text, os.path.exists(os.path.join(work, "empty_stream", "wrfout_d01_0001-01-01_00:00:00"))),
          (True, True, False))
    # BN2 on the ordinary history alone: neither restart files nor another stream ask for it
    open(os.path.join(work, "bn2.txt"), "w").write("+:h:0:BN2\n")
    open(os.path.join(work, "bn2_namelist.input"), "w").write(nl.replace("'fields.txt'", "'bn2.txt'", 1))
    b0 = run("bn2_history", "output.out_interval=1", "restart.interval=0", f"output.wrf_namelist={work}/bn2_namelist.input")
    ref, got = records(a, "seven", ("BN2",)), records(b0, "wrfout", ("BN2",))
    check("BN2 of the plain history is the stream's", ([k for k in ref if got[k] != ref[k]], any(any(x) for x in ref.values())),
          ([], True))
    for label, line in (("fourth", b"+:h:0:BN2:extra\n"), ("crlf", b"+:h:0:BN2\r\n")):
        with open(os.path.join(work, "bn2.txt"), "wb") as f:
            f.write(line)
        d = run(label, "output.out_interval=1", "restart.interval=0", f"output.wrf_namelist={work}/bn2_namelist.input")
        other = records(d, "wrfout", ("BN2",))
        check(label + " BN2", (other == got, any(any(x) for x in other.values())), (True, True))
    # a history interval past 1.7e9 s: a frame at the start, its seconds in the restart file
    h = run("long_history", "output.out_interval=150000000")
    check("history every 1.8e9 s", (times(h)[0], alarms(h, 120)[0]), ([0], (1800000000, 0)))
    large = run("large", "output.alarm_only_streams=9:1800000000:0:-1:0,52:1800000000:0:-1:0")
    check("padding threshold for boundary and inputout", rung(large, 120, (52, 53)),
          [(1800000000, 1), (1800000000, 0)])
    seed = glob.glob(os.path.join(large, "wrfrst_d01_*_00:02:00"))[0]
    resumed = run("large_resume", f"run.restart_file={seed}")
    check("large omitted auxhist9", alarms(resumed, 240)[9], (1800000000, 0))
    # a history without begin: its ringer is on at the resumed start too, and med_before_solve_io turns it off unwritten
    p = run("override_plain", "output.stream_alarms=24:60:0:-1:1", "output.out_interval=5", again[1],
            "restart.override_restart_timers=true")
    check("resumed, override_restart_timers, plain history", (times(p)[0], times(p)[24]), ([180, 240], [120, 180, 240]))
    # a plain history (no switch) resumed where the time left is 0 (the window ended after its last ring at 60 s): a frame
    # at every step; or no multiple of the step (rings at 60 and 108 s, 50 - 20 = 30 s left): 150 -> 156, 186 -> 192, 216
    for what, spec, left, want in (("0", "0:60:0:60:1", 0, list(range(132, 241, 12))), ("30", "0:50:0:-1:1", 30, [156, 192, 216])):
        d = run(f"left{what}_seed", f"output.stream_alarms={spec}")
        check(f"history {spec}: its alarm at 120 s", alarms(d, 120)[0], (left, 0))
        d = run(f"left{what}", "output.out_interval=5",
                "run.restart_file=" + glob.glob(os.path.join(d, "wrfrst_d01_*_00:02:00"))[0])
        check(f"plain history resumed with {what} s left", times(d)[0], want)
    # a restart after the window's end: the negative seconds leave the namelist's alarm, its window from the restart time
    late_rst = glob.glob(os.path.join(a, "wrfrst_d01_*_00:04:00"))[0]
    e = run("after_window", again[0], f"run.restart_file={late_rst}", "run.run_time=360")
    check("resumed at 240 s, past the windows", (times(e)[0], times(e)[7]), ([264, 312, 348], [276, 324]))
    # CPPWRF's own restart file continues the run
    n = run("native", again[0], f"run.restart_file={a}/restart_000010.nc")
    check("resumed from CPPWRF's restart file", times(n), {k: [t for t in v if t > 120] for k, v in times(a).items()})
    check("its alarms at 240 s", alarms(n, 240), alarms(a, 240))
    check("native continuation schedule", times(n), {0: [144], 7: [132, 180], 8: [], 9: [], 24: [180, 240]})
    check("native final alarms", alarms(n, 240), {0: (-56, 0), 7: (-24, 0), 8: (FOREVER, 0), 9: (60, 0), 24: (60, 1)})
    # XTIME at the exact clock's fractional seconds: domain_clock_get's REAL arithmetic in the build's precision (in
    # real*4 not the rounded double at every step of 60 / 11 s)
    x = run("xtime", "output.out_interval=1", "restart.interval=0", f"time.dt={60 / 11!r}", "time.dt_den=11")
    got, want = [], []
    for f in sorted(glob.glob(os.path.join(x, "wrfout_d01_*"))):
        with netCDF4.Dataset(f) as nc:
            got += [float(v) for v in nc["XTIME"][:]]
            real = nc["XTIME"].dtype.type
    for k in range(len(got)):
        whole, part = divmod(60 * k, 11)
        want.append(float(real(whole) / real(60) + (real(part) / real(11)) / real(60)))
    check("XTIME of 60 / 11 s steps, frames that differ", (len(got), [k for k in range(len(got)) if got[k] != want[k]]), (45, []))
    print("FAILED" if fails else "PASSED (no WRF run compared)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
