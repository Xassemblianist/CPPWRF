#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""A stand-in wrf.exe for tests/tools/test_longrun.py: reads namelist.input's &time_control (start_*, run_seconds,
restart, history_interval_s, restart_interval) and &domains time_step, steps a small float64 field X from
wrfinput_d01 (or, restart = .true., from wrfrst_d01_<start>), writes history frames (not at the start of a restarted
run, as WRF's write_hist_at_0h_rst default) to wrfout_d01_<first frame> and wrfrst_d01_<t> every restart_interval,
and prints WRF's success line. FAKE_RESTART_BUG=1 perturbs the state read from a wrfrst file (a restart that is not
bit-reproducible)."""
import datetime
import os
import re

import netCDF4
import numpy as np

nl = open("namelist.input").read()


def val(key, default=None):
    m = re.search(rf"^\s*{key}\s*=\s*([^,\n]+)", nl, re.M | re.I)
    return m.group(1).strip() if m else default


t0 = datetime.datetime(*(int(val(f"start_{k}", "0")) for k in ("year", "month", "day", "hour", "minute", "second")))
run_s, dt = int(val("run_seconds")), int(val("time_step"))
hist, rint = int(val("history_interval_s")), int(val("restart_interval")) * 60
restart = val("restart", ".false.").lower() == ".true."
tag = lambda t: t.strftime("%Y-%m-%d_%H:%M:%S")
src = f"wrfrst_d01_{tag(t0)}" if restart else "wrfinput_d01"
with netCDF4.Dataset(src) as ds:
    x = np.array(ds["X"][0], dtype=np.float64)
if restart and os.environ.get("FAKE_RESTART_BUG") == "1":
    x = x + 1e-12


def write(name, t, mode):
    new = not os.path.exists(name) or mode == "w"
    with netCDF4.Dataset(name, "w" if new else "a") as ds:
        if new:
            ds.createDimension("Time", None)
            ds.createDimension("DateStrLen", 19)
            ds.createDimension("south_north", x.shape[0])
            ds.createDimension("west_east", x.shape[1])
            ds.createVariable("Times", "S1", ("Time", "DateStrLen"))
            ds.createVariable("X", "f8", ("Time", "south_north", "west_east"))
            ds.START_DATE = tag(t0)
        n = len(ds["Times"])
        ds["Times"][n] = np.frombuffer(tag(t).encode(), dtype="S1")
        ds["X"][n] = x


EPOCH = datetime.datetime(2026, 10, 12)
hfile = None
for k in range(run_s // dt + 1):
    t = t0 + datetime.timedelta(seconds=k * dt)
    if k:
        x = x * 1.0001 + 0.5 * np.sin((t - EPOCH).total_seconds() / 3600.0 + x)  # the run's time, not the part's
    s = k * dt
    if s % hist == 0 and (k or not restart):
        hfile = hfile or f"wrfout_d01_{tag(t)}"
        write(hfile, t, "a")
    if k and s % rint == 0:
        write(f"wrfrst_d01_{tag(t)}", t, "w")
print("d01 SUCCESS COMPLETE WRF")
