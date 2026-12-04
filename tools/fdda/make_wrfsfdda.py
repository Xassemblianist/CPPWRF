#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""make_wrfsfdda.py WRFFDDA WRFINPUT OUT [--interval M] [--records N] [--float32 | --float64]

A synthetic surface analysis file for WRF's surface analysis nudging (grid_sfdda = 1) in the layout wrf.exe reads
through input stream 9 (auxinput9, sgfdda_inname, normally OBSGRID's wrfsfdda_d0N): one record per analysis time
(every M minutes from the start, N records), each with the Registry i9 fields of the record's time (*_NDG_OLD) and of
the next one (*_NDG_NEW): U10_NDG_* on the u points (west_east_stag), V10_NDG_* on the v points (south_north_stag),
T2, TH2, Q2, RH, PSL, PS, TOB, ODIS (distance to the nearest observation, km) and SN (snow water) on the mass points,
FieldType / MemoryOrder / stagger attributes as WRF's NetCDF output, the global attributes of WRFFDDA (the same
domain) with its TITLE replaced. wrf.exe reads it as it reads OBSGRID's file (share/input_wrf.F, med_auxinput_in), and
so does CPPWRF (src/cases/real_physics.cpp read_wrfsfdda).

The analyses come from real.exe's grid nudging file of the same domain (WRFFDDA, grid_fdda = 1: the 3-D analyses at
the start and one gfdda interval later) and its WRFINPUT: the lowest level's wind, theta and water vapour, interpolated
linearly in time, then altered by smooth deterministic patterns so that the surface analyses differ from the upper-air
ones (10-m wind 0.85 of the lowest level's plus waves, 2-m theta 0.8 K cooler plus waves, q2 4 % +/- 4 % moister,
which is supersaturated at some points of the levels sfddagd caps); PS from PSFC, PSL from PS and the terrain. ODIS
is the distance to pseudo stations on a 28-point lattice whose offset moves with the record, so that every branch of
sfddagd's observation density weight is used (within rinblw / 2, the linear part, beyond rinblw for rinblw <= 250 km
at dx = 15 km). No random numbers: the file is the same for the same inputs.

This is test data (the tests/verify/refs/sfdda_prep.sh references); for real cases use OBSGRID."""
import argparse
import datetime

import numpy as np
from netCDF4 import Dataset

FIELDS = ("U10", "V10", "T2", "TH2", "Q2", "RH", "PSL", "PS", "TOB", "ODIS", "SN")
UNITS = {"U10": "m s-1", "V10": "m s-1", "T2": "K", "TH2": "K", "Q2": "kg kg-1", "RH": "%", "PSL": "Pa", "PS": "Pa",
         "TOB": "", "ODIS": "km", "SN": "mm"}
DESC = {"SN": "Snow Water Equivalent"}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("wrffdda")
    ap.add_argument("wrfinput")
    ap.add_argument("out")
    ap.add_argument("--interval", type=int, default=30, help="minutes between the analyses (sgfdda_interval_m)")
    ap.add_argument("--records", type=int, default=7, help="analysis times from the start")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--float32", action="store_true", help="REAL fields (WRF's real*4 build)")
    g.add_argument("--float64", action="store_true", help="DOUBLE fields (WRF's -r8 build)")
    a = ap.parse_args()

    f = Dataset(a.wrffdda)
    w = Dataset(a.wrfinput)
    f.set_auto_maskandscale(False)
    w.set_auto_maskandscale(False)
    dt = np.float32 if a.float32 else np.float64 if a.float64 else f["U_NDG_OLD"].dtype
    start = f["Times"][0].tobytes().decode()
    t0 = datetime.datetime.strptime(start, "%Y-%m-%d_%H:%M:%S")
    span = float(f.getncattr("GFDDA_INTERVAL_M")) if "GFDDA_INTERVAL_M" in f.ncattrs() else 360.0
    u0, u6 = (np.asarray(f[v][0, 0], np.float64) for v in ("U_NDG_OLD", "U_NDG_NEW"))
    v0, v6 = (np.asarray(f[v][0, 0], np.float64) for v in ("V_NDG_OLD", "V_NDG_NEW"))
    th0, th6 = (np.asarray(f[v][0, 0], np.float64) + 300.0 for v in ("T_NDG_OLD", "T_NDG_NEW"))
    q0, q6 = (np.asarray(f[v][0, 0], np.float64) for v in ("Q_NDG_OLD", "Q_NDG_NEW"))
    ny, nx = th0.shape
    ps = np.asarray(w["PSFC"][0], np.float64)
    hgt = np.asarray(w["HGT"][0], np.float64)
    dx = float(f.getncattr("DX"))
    jj, ii = np.meshgrid(np.arange(ny, dtype=np.float64), np.arange(nx, dtype=np.float64), indexing="ij")

    def analysis(tm):
        """The analyses at tm minutes from the start (mass-grid arrays; u / v on their points without the last one)."""
        r = tm / span
        lin = lambda x0, x6: x0 * (1.0 - r) + x6 * r
        wave = np.sin(2.0 * np.pi * (ii / 37.0 + jj / 53.0 + tm / 180.0))
        u = 0.85 * lin(u0, u6) + 0.6 * wave
        v = 0.85 * lin(v0, v6) - 0.6 * np.cos(2.0 * np.pi * (ii / 41.0 - jj / 29.0 + tm / 150.0))
        th2 = lin(th0, th6) - 0.8 + 0.5 * wave
        t2 = th2 * (ps / 1.0e5) ** (287.0 / 1004.0)
        q2 = lin(q0, q6) * (1.04 + 0.04 * wave)
        rh = 70.0 + 10.0 * wave
        psl = ps + 1.2 * 9.81 * hgt
        # pseudo stations every 28 points, the lattice shifted by 3 points per record
        k = int(round(tm / a.interval))
        sx, sy = (5 + 3 * k) % 28, (9 + 2 * k) % 28
        di = np.abs(((ii - sx + 14.0) % 28.0) - 14.0)
        dj = np.abs(((jj - sy + 14.0) % 28.0) - 14.0)
        odis = np.sqrt(di * di + dj * dj) * dx / 1000.0
        tob = np.where(odis < 0.5 * dx / 1000.0, 1.0, 0.0)
        u10 = np.concatenate([u, u[:, -1:]], axis=1)      # west_east_stag: the east face repeats the last u point
        v10 = np.concatenate([v, v[-1:, :]], axis=0)      # south_north_stag
        return {"U10": u10, "V10": v10, "T2": t2, "TH2": th2, "Q2": q2, "RH": rh, "PSL": psl, "PS": ps.copy(),
                "TOB": tob, "ODIS": odis, "SN": np.zeros_like(ps)}

    o = Dataset(a.out, "w", format="NETCDF3_64BIT_OFFSET" if f.file_format.startswith("NETCDF3") else "NETCDF4")
    o.createDimension("Time", None)
    o.createDimension("DateStrLen", 19)
    o.createDimension("west_east", nx)
    o.createDimension("south_north", ny)
    o.createDimension("west_east_stag", nx + 1)
    o.createDimension("south_north_stag", ny + 1)
    for att in f.ncattrs():
        o.setncattr(att, f.getncattr(att))
    o.setncattr("TITLE", " OUTPUT FROM CPPWRF make_wrfsfdda.py V4.8.0 TEST SURFACE ANALYSES")
    times = o.createVariable("Times", "S1", ("Time", "DateStrLen"))
    ftype = np.int32(104 if dt == np.float32 else 105)
    var = {}
    for name in FIELDS:
        for age in ("OLD", "NEW"):
            vn = f"{name}_NDG_{age}"
            dims = ("Time", "south_north", "west_east_stag") if name == "U10" else \
                ("Time", "south_north_stag", "west_east") if name == "V10" else ("Time", "south_north", "west_east")
            x = o.createVariable(vn, dt, dims)
            x.FieldType = ftype
            x.MemoryOrder = "XY "
            x.description = (f"{age} " + DESC[name]) if name in DESC else f"{age} {name} FOR SURFACE FDDA GRID NUDGING"
            x.units = UNITS[name]
            x.stagger = "X" if name == "U10" else "Y" if name == "V10" else ""
            x.coordinates = "XLONG_U XLAT_U XTIME" if name == "U10" else \
                "XLONG_V XLAT_V XTIME" if name == "V10" else "XLONG XLAT XTIME"
            var[vn] = x
    for n in range(a.records):
        tm = float(n * a.interval)
        date = (t0 + datetime.timedelta(minutes=tm)).strftime("%Y-%m-%d_%H:%M:%S")
        times[n] = np.array(list(date), dtype="S1")
        old, new = analysis(tm), analysis(tm + a.interval)
        for name in FIELDS:
            var[f"{name}_NDG_OLD"][n] = old[name].astype(dt)
            var[f"{name}_NDG_NEW"][n] = new[name].astype(dt)
    o.close()
    print(f"{a.out}: {a.records} records every {a.interval} min from {start}, {nx} x {ny}, {np.dtype(dt).name}")


if __name__ == "__main__":
    main()
