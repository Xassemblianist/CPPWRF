#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""A stand-in wrf.exe for tests/tools/test_longrun.py: reads namelist.input's &time_control (start_*, run_seconds,
restart, history_interval_s, restart_interval) and &domains time_step, steps two small float64 fields X, Y and a
restart-only state H from wrfinput_d01 (or, restart = .true., from wrfrst_d01_<start>), writes history frames (Times,
XTIME in minutes since the simulation start 2026-10-12, X, Y; SIMULATION_START_DATE; no frame at the start of a
restarted run, as WRF's write_hist_at_0h_rst default) to wrfout_d01_<first frame> and wrfrst_d01_<t> every
restart_interval (X, Y, H in FAKE_PRECISION bytes, default 8), and prints WRF's success line. Mutants:
FAKE_RESTART_BUG=1 (or =DELTA) perturbs X read from a wrfrst file by 1e-12 (DELTA); FAKE_DELAYED_BUG=H perturbs only H when restarting at hour H
of the run (H reaches X at hour 23 of each day: the next history frame still agrees); FAKE_NO_Y=1 leaves Y out of the
history; FAKE_FAIL=1 exits 1 without the success line; FAKE_SILENT=1 exits 0 with no output (an empty log);
FAKE_EXIT=N prints the success line and then exits N; FAKE_HIST_F4=1 writes the history's X as float32."""
import datetime
import os
import re
import sys

import netCDF4
import numpy as np

nl = open("namelist.input").read()


def val(key, default=None):
    m = re.search(rf"^\s*{key}\s*=\s*([^,\n]+)", nl, re.M | re.I)
    return m.group(1).strip() if m else default


EPOCH = datetime.datetime(2026, 10, 12)
t0 = datetime.datetime(*(int(val(f"start_{k}", "0")) for k in ("year", "month", "day", "hour", "minute", "second")))
run_s, dt = int(val("run_seconds")), int(val("time_step"))
hist, rint = int(val("history_interval_s")), int(val("restart_interval")) * 60
restart = val("restart", ".false.").lower() == ".true."
prec = "f4" if os.environ.get("FAKE_PRECISION") == "4" else "f8"
tag = lambda t: t.strftime("%Y-%m-%d_%H:%M:%S")
if os.environ.get("FAKE_FAIL") == "1":
    sys.exit(1)
if os.environ.get("FAKE_SILENT") == "1":
    sys.exit(0)
src = f"wrfrst_d01_{tag(t0)}" if restart else "wrfinput_d01"
with netCDF4.Dataset(src) as ds:
    x = np.array(ds["X"][0], dtype=np.float64)
    y = np.array(ds["Y"][0], dtype=np.float64) if "Y" in ds.variables else x * 0.5
    h = float(ds["H"][0]) if "H" in ds.variables else 0.0
if restart and os.environ.get("FAKE_RESTART_BUG"):
    x = x + (1e-12 if os.environ["FAKE_RESTART_BUG"] == "1" else float(os.environ["FAKE_RESTART_BUG"]))
if restart and os.environ.get("FAKE_DELAYED_BUG") == str(int((t0 - EPOCH).total_seconds() // 3600)):
    h += 1.0


def write(name, t, rst):
    new = rst or not os.path.exists(name)
    with netCDF4.Dataset(name, "w" if new else "a") as ds:
        if new:
            ds.createDimension("Time", None)
            ds.createDimension("DateStrLen", 19)
            ds.createDimension("south_north", x.shape[0])
            ds.createDimension("west_east", x.shape[1])
            ds.createVariable("Times", "S1", ("Time", "DateStrLen"))
            ds.createVariable("XTIME", prec if rst else "f4", ("Time",))
            ds.createVariable("X", prec if rst else "f4" if os.environ.get("FAKE_HIST_F4") == "1" else "f8",
                              ("Time", "south_north", "west_east"))
            if rst or os.environ.get("FAKE_NO_Y") != "1":
                ds.createVariable("Y", prec if rst else "f8", ("Time", "south_north", "west_east"))
            if rst:
                ds.createVariable("H", prec, ("Time",))
            ds.START_DATE = tag(t0)
            ds.SIMULATION_START_DATE = tag(EPOCH)
        n = len(ds["Times"])
        ds["Times"][n] = np.frombuffer(tag(t).encode(), dtype="S1")
        ds["XTIME"][n] = (t - EPOCH).total_seconds() / 60
        ds["X"][n] = x
        if "Y" in ds.variables:
            ds["Y"][n] = y
        if rst:
            ds["H"][n] = h


hfile = None
for k in range(run_s // dt + 1):
    t = t0 + datetime.timedelta(seconds=k * dt)
    if k:
        g = (t - EPOCH).total_seconds()  # the run's time, not the part's
        x = x * 1.0001 + 0.5 * np.sin(g / 3600.0 + x) + (1e-9 * h if g % 86400 == 82800 else 0.0)
        y = y * 0.9999 + 0.1 * np.cos(g / 7200.0 + x)
        if prec == "f4":  # a real*4 build: the state is single precision, so its wrfrst files are exact
            x, y = x.astype(np.float32).astype(np.float64), y.astype(np.float32).astype(np.float64)
    s = k * dt
    if s % hist == 0 and (k or not restart):
        hfile = hfile or f"wrfout_d01_{tag(t)}"
        write(hfile, t, False)
    if k and s % rint == 0:
        write(f"wrfrst_d01_{tag(t)}", t, True)
print("d01 SUCCESS COMPLETE WRF")
sys.exit(int(os.environ.get("FAKE_EXIT", "0")))
