#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""State that WRF writes or starts from by a rule of its source, on N3s's inputs (a few steps; no WRF output read).

- Z and Z_AT_W added to the history (iofields_filename): moist_physics_prep_em's (module_big_step_utilities_em.F:
  5469-5544), (PH + PHB) / g of the end of the step and the mean of two of its levels, except on the spec zone's ring
  (solve_em.F:3783-3800), which keeps the step's start: Z_AT_W phy_prep's, Z compute_diff_metrics' (diff_opt 1, 2;
  module_diffusion_em.F:7124: 0.5 * (ph + phb + ph + phb) / g).
- LOWLYR added to the history: 1 with Ferrier-Aligo (fer_hires_init) and with MYJ (myjsfcinit), 0 with neither.
- diags.p_lev_missing: one value for the below-ground points of the pressure-level fields and for the auxhist23
  files' global attribute P_LEV_MISSING (config_flags%p_lev_missing), whatever the namelist file says.
- The Pleim-Xiu LSM resumed from a wrfrst file whose SST differs from wrfinput's: the next wrfrst and wrfout files
  have the restart file's SST (Registry SST: i01245rh), and the water points' TSK is that SST.
- Digital filter: a run resumed from CPPWRF's own restart file, and one from a chain wrfrst -> own file, write the
  DFI_Q* fields (Registry dfi_moist, r) of the uninterrupted run (FP64; the FP32 build refuses dfi.opt).
- A nest whose wrfinput has no QCLOUD under a cloudy parent: med_interp_domain's values stay (mediation_integrate.F:685,
  723), the run is that of a nest whose file holds SINT's values; with a QCLOUD of 0 in the file the file's.
- HT_COARSE of three domains with terrain of its own on d03: the parent's terrain before the last feedback
  (mediation_feedback_domain.F:91): after d01's first step that of its first frame (d03 opened during the step and
  changed d02's terrain), after the second step the terrain of the first step's end.

  output_state_test.py CPPWRF_BINARY WORK_DIR [NAME ...]   (from the repository root; NAME: only these parts; exit 77
                                                 without ${CPPWRF_WRF_RUNS}/run_N3s_r8 or without NetCDF)
"""
import glob
import os
import re
import shutil
import subprocess
import sys

DATE = "2026-10-12_00:0%d:00"
P4 = "configs/real_p4_r8.ini"
N3 = "configs/real_n3_steps.ini"


class Skip(Exception):
    pass


class Test:
    def __init__(self, binary, work, data):
        self.binary, self.work, self.data, self.fails = binary, work, data, 0
        shutil.rmtree(work, ignore_errors=True)
        os.makedirs(work)
        version = subprocess.run([binary, "--version"], capture_output=True, text=True).stdout
        self.fp32 = "float32" in version.split()

    def note(self, ok, what, detail=""):
        print(f"{'ok  ' if ok else 'FAIL'} {what}" + ("" if ok else f": {detail}"))
        self.fails += not ok

    def inputs(self, name, own=()):
        """a run directory of links to the data's files, but for the names `own` (written by the caller)"""
        d = os.path.join(self.work, name)
        os.makedirs(d)
        for f in os.listdir(self.data):
            if f not in own and not f.startswith(("wrfout", "wrfrst", "rsl")):
                os.symlink(os.path.join(self.data, f), os.path.join(d, f))
        return d

    def run(self, name, cfg, real_dir, sets):
        out = os.path.join(self.work, "out_" + name)
        shutil.rmtree(out, ignore_errors=True)
        cmd = [self.binary, cfg]
        for s in [f"real.dir={real_dir}", f"phys.table_dir={real_dir}", f"output.dir={out}", "output.format=wrfout",
                  "cppwrf.allow_unverified=true", *sets]:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        log = r.stdout + r.stderr
        if r.returncode != 0:
            if "NetCDF support" in log:
                raise Skip("no NetCDF in this build")
            raise RuntimeError(f"{name}: exit {r.returncode}: {log.strip().splitlines()[-3:]}")
        return out


def read(path, *names, rec=0):
    import netCDF4
    with netCDF4.Dataset(path) as nc:
        nc.set_auto_mask(False)
        v = [nc[n][rec] for n in names]
    return v[0] if len(v) == 1 else v


def edit_namelist(src, dst, group, lines, values=None):
    """namelist.input src to dst with `lines` put at the top of &group (appended when src has no such group) and the
    `values` {key: text} of keys it has"""
    with open(src) as f:
        s = f.read()
    for key, v in (values or {}).items():
        s = re.sub(rf"(?mi)^\s*{key}\s*=.*$", f" {key} = {v},", s)
    add = "".join(f" {x},\n" for x in lines)
    s, n = re.subn(rf"(?mi)^\s*&{group}\s*\n", lambda m: m.group(0) + add, s, count=1)
    if n == 0:
        s += f"\n&{group}\n{add}/\n"
    with open(dst, "w") as f:
        f.write(s)


def history_fields(t):
    """Z, Z_AT_W, LOWLYR; P_LEV_MISSING"""
    import netCDF4
    import numpy as np
    d = t.inputs("hist", own=("namelist.input",))
    with open(os.path.join(d, "fields.txt"), "w") as f:
        f.write("+:h:0:Z,Z_AT_W,LOWLYR\n")
    nl = os.path.join(d, "namelist.input")
    edit_namelist(os.path.join(t.data, "namelist.input"), nl + ".1", "time_control",
                  [f"iofields_filename = '{d}/fields.txt', '{d}/fields.txt'", "auxhist23_interval = 2, 2",
                   "io_form_auxhist23 = 2"])
    edit_namelist(nl + ".1", nl, "diags", ["p_lev_diags = 1", "num_press_levels = 3",
                                           "press_levels = 101500, 85000, 50000"])
    base = [f"output.wrf_namelist={nl}", "run.run_time=120"]
    out = t.run("wsm6", P4, d, base + ["diags.p_lev_diags=1", "diags.press_levels=101500,85000,50000",
                                       "diags.p_lev_missing=-888", "output.auxhist23=true",
                                       "output.auxhist23_interval=2"])
    f = os.path.join(out, "wrfout_d01_" + DATE % 0)
    with netCDF4.Dataset(f) as nc:
        real = nc["PH"].dtype.type
    g = real(9.81)
    ph, phb, z, zw = read(f, "PH", "PHB", "Z", "Z_AT_W", rec=2)
    start = (read(f, "PH", rec=1) + phb) / g  # the step's start: the frame before
    end = (ph + phb) / g
    inner = (slice(None), slice(1, -1), slice(1, -1))
    ring = np.ones(zw.shape[1:], bool)
    ring[1:-1, 1:-1] = False
    t.note(np.array_equal(zw[inner], end[inner]), "Z_AT_W inside the spec zone: (PH + PHB) / g of the frame",
           np.abs(zw - end)[inner].max())
    t.note(not np.array_equal(end[inner], start[inner]), "(PH changed in the step)")
    t.note(np.array_equal(zw[:, ring], start[:, ring]), "Z_AT_W on the spec zone: the step's start",
           np.abs(zw - start)[:, ring].max())
    t.note(not np.array_equal(end[:, ring], start[:, ring]), "(PH changed on the spec zone)")
    mean = real(0.5) * (zw[1:] + zw[:-1])
    t.note(np.array_equal(z[inner], mean[inner]), "Z inside the spec zone: the mean of the two levels of Z_AT_W",
           np.abs(z - mean)[inner].max())
    ph0 = read(f, "PH", rec=1)
    metrics = real(0.5) * (ph0[:-1] + phb[:-1] + ph0[1:] + phb[1:]) / g
    t.note(np.array_equal(z[:, ring], metrics[:, ring]), "Z on the spec zone: compute_diff_metrics' of the step's start",
           np.abs(z - metrics)[:, ring].max())
    t.note(not np.array_equal(mean[:, ring], metrics[:, ring]), "(which rounds otherwise than the mean of Z_AT_W)")
    t.note(not read(f, "LOWLYR", rec=2).any(), "LOWLYR = 0 without Ferrier-Aligo, MYJ, QNSE, BMJ")
    with netCDF4.Dataset(os.path.join(out, "auxhist23_d01_" + DATE % 0)) as nc:
        nc.set_auto_mask(False)
        lowest = nc["T_PL"][-1, 0]
        t.note(float(nc.getncattr("P_LEV_MISSING")) == -888.0 and (lowest == -888.0).any() and
               not (lowest == -999.0).any(), "P_LEV_MISSING and the below-ground values: diags.p_lev_missing",
               (nc.getncattr("P_LEV_MISSING"), float(lowest.min())))
    plain = nl + ".plain"
    edit_namelist(os.path.join(t.data, "namelist.input"), plain, "time_control",
                  [f"iofields_filename = '{d}/fields.txt', '{d}/fields.txt'"])
    # without microphysics no moist_physics_prep_em: compute_diff_metrics' Z of the step's start everywhere
    out = t.run("nomp", P4, d, [f"output.wrf_namelist={plain}", "run.run_time=60", "phys.mp_physics=0",
                                "moist.species=qv"])
    f = os.path.join(out, "wrfout_d01_" + DATE % 0)
    ph0, z = read(f, "PH"), read(f, "Z", rec=1)
    metrics = real(0.5) * (ph0[:-1] + phb[:-1] + ph0[1:] + phb[1:]) / g
    t.note(np.array_equal(z, metrics), "Z without microphysics: compute_diff_metrics' of the step's start",
           np.abs(z - metrics).max())
    # (a stand-in for WRF's table with its records: LOWLYR does not depend on it)
    with open(os.path.join(d, "ETAMPNEW_DATA.expanded_rain"), "wb") as f:
        for size in [951] * 11 + [8 * 41]:
            marker = np.array([4 * size], ">i4").tobytes()
            f.write(marker + np.ones(size, ">f4").tobytes() + marker)
    for name, sets in (("fer", ["phys.mp_physics=5", "moist.species=qv,qc,qr,qi,qt"]),
                       ("myj", ["phys.bl_pbl_physics=2", "phys.sf_sfclay_physics=2"])):
        out = t.run(name, P4, d, [f"output.wrf_namelist={plain}", "run.run_time=60", *sets])
        f = os.path.join(out, "wrfout_d01_" + DATE % 0)
        got = [np.unique(read(f, "LOWLYR", rec=r)).tolist() for r in (0, 1)]
        t.note(got == [[1], [1]], f"LOWLYR = 1 with {name}", got)


def px_sst(t):
    """SST of a wrfrst file in a resumed Pleim-Xiu run"""
    import netCDF4
    import numpy as np
    d = t.inputs("px", own=("wrfinput_d01", "namelist.input"))
    edit_namelist(os.path.join(t.data, "namelist.input"), os.path.join(d, "namelist.input"), "physics", [],
                  {"sf_surface_physics": "7, 7", "sf_sfclay_physics": "7, 7", "bl_pbl_physics": "7, 7",
                   "num_soil_layers": "2"})
    with netCDF4.Dataset(os.path.join(t.data, "wrfinput_d01")) as a, \
            netCDF4.Dataset(os.path.join(d, "wrfinput_d01"), "w") as b:
        a.set_auto_maskandscale(False)
        for n, dim in a.dimensions.items():  # two soil layers, no impervious surface, no canopy
            b.createDimension(n, None if dim.isunlimited() else 2 if n == "soil_layers_stag" else len(dim))
        b.setncatts({k: a.getncattr(k) for k in a.ncattrs()})
        b.SF_SURFACE_PHYSICS = np.int32(7)
        for n, v in a.variables.items():
            w = b.createVariable(n, v.dtype, v.dimensions)
            w.setncatts({k: v.getncattr(k) for k in v.ncattrs()})
            w[:] = v[:][tuple(slice(0, 2) if x == "soil_layers_stag" else slice(None) for x in v.dimensions)]
        for n in ("IMPERV", "CANFRA"):
            if n not in b.variables:
                w = b.createVariable(n, a["SST"].dtype, a["SST"].dimensions)
                w.setncatts({k: a["SST"].getncattr(k) for k in a["SST"].ncattrs()})
                w[:] = 0
    px = ["phys.sf_surface_physics=7", "phys.sf_sfclay_physics=7", "phys.bl_pbl_physics=7", "phys.num_soil_layers=2",
          "restart.interval=60"]
    out = t.run("px", P4, d, px + ["run.run_time=60"])
    seed = os.path.join(t.work, "wrfrst_d01_" + DATE % 1)
    shutil.copy(os.path.join(out, os.path.basename(seed)), seed)
    with netCDF4.Dataset(seed, "a") as nc:
        water = nc["XLAND"][0] >= 1.5
        sst = np.where(water, nc["SST"][0] + 1, nc["SST"][0]).astype(nc["SST"].dtype)
        nc["SST"][0] = sst
    out = t.run("px_resumed", P4, d, px + ["run.run_time=120", f"run.restart_file={seed}"])
    for f in ("wrfrst_d01_" + DATE % 2, "wrfout_d01_" + DATE % 2):
        got, tsk = read(os.path.join(out, f), "SST", "TSK")
        t.note(np.array_equal(got, sst), f"{f[:6]} of the resumed run: the restart file's SST", np.abs(got - sst).max())
        t.note(water.any() and np.array_equal(tsk[water], sst[water]), f"{f[:6]}: TSK of the water points is that SST")


def dfi_restart(t):
    """DFI_Q* of runs resumed from CPPWRF's own restart file"""
    import numpy as np
    if t.fp32:
        print("ok   (FP32 build: dfi.opt is refused, dfi_guard)")
        return
    cfg = ["dfi.opt=3", "dfi.bckstop=2026-10-11_23:56:00", "dfi.fwdstop=2026-10-12_00:02:00", "dfi.nfilter=7",
           "dfi.cutoff_seconds=3600", "restart.interval=60"]
    q = ["DFI_" + x for x in ("QVAPOR", "QCLOUD", "QRAIN", "QICE", "QSNOW", "QGRAUP")]
    full = t.run("dfi", P4, t.data, cfg + ["run.run_time=180"])
    want = read(os.path.join(full, "wrfrst_d01_" + DATE % 3), *q)
    t.note(want[0].max() > 0, "DFI_QVAPOR of the uninterrupted run is not 0")
    half = t.run("dfi_wrfrst", P4, t.data, cfg + ["run.run_time=120", f"run.restart_file={full}/wrfrst_d01_" + DATE % 1])
    for name, rst in (("own restart file", f"{full}/restart_000002.nc"),
                      ("own restart file of a run resumed from wrfrst", f"{half}/restart_000002.nc")):
        out = t.run("dfi_resumed", P4, t.data, cfg + ["run.run_time=180", f"run.restart_file={rst}"])
        got = read(os.path.join(out, "wrfrst_d01_" + DATE % 3), *q)
        t.note(all(np.array_equal(a, b) for a, b in zip(got, want)), f"DFI_Q* resumed from CPPWRF's {name}",
               [n for n, a, b in zip(q, got, want) if not np.array_equal(a, b)])


def sint(c, i0, j0, ratio, ny, nx):
    """share/sint.F SINT of the coarse field c (k, j, i) at the unstaggered nest points (k, ny, nx) of an odd ratio, the
    nest's first cell at (i0, j0) from 1; c's own type, statement by statement"""
    import numpy as np
    r = c.dtype.type

    def tr4(ym1, y0, yp1, yp2, a):
        o12, o24 = r(1) / r(12), r(1) / r(24)
        a2 = a * a
        a3 = a2 * a
        a4 = a3 * a
        return (a * o12 * (r(7) * (yp1 + y0) - (yp2 + ym1)) - a2 * o24 * (r(15) * (yp1 - y0) - (yp2 - ym1)) -
                a3 * o12 * ((yp1 + y0) - (yp2 + ym1)) + a4 * o24 * (r(3) * (yp1 - y0) - (yp2 - ym1)))

    def donor(y1, y2, a):
        return y1 * a if a >= 0 else y2 * a

    def sweep(ym2, ym1, y0, yp1, yp2, a):
        fl0, fl1 = donor(ym1, y0, a), donor(y0, yp1, a)
        w = y0 - (fl1 - fl0)
        mxm = np.maximum(np.maximum(ym1, y0), np.maximum(yp1, w))
        mn = np.minimum(np.minimum(ym1, y0), np.minimum(yp1, w))
        f0, f1 = tr4(ym2, ym1, y0, yp1, a) - fl0, tr4(ym1, y0, yp1, yp2, a) - fl1
        z = r(0)
        ov = (mxm - w) / (-np.minimum(f1, z) + np.maximum(f0, z) + r(1e-10))
        un = (w - mn) / (np.maximum(f1, z) - np.minimum(f0, z) + r(1e-10))
        mo, mu = np.minimum(r(1), ov), np.minimum(r(1), un)
        f0 = np.maximum(f0, z) * mo + np.minimum(f0, z) * mu
        f1 = np.maximum(f1, z) * mu + np.minimum(f1, z) * mo
        return w - (f1 - f0)

    out = np.empty((c.shape[0], ny, nx), c.dtype)
    for jp in range(ratio):
        for ip in range(ratio):
            ax, ay = ((r(ratio) - r(1)) / (r(2) * r(ratio)) - r(p) / r(ratio) for p in (ip, jp))
            nj, ni = len(range(jp, ny, ratio)), len(range(ip, nx, ratio))
            z = []
            for dj in range(-2, 3):
                j = slice(j0 - 1 + dj, j0 - 1 + dj + nj)
                z.append(sweep(*(c[:, j, i0 - 1 + di:i0 - 1 + di + ni] for di in range(-2, 3)), ax))
            out[:, jp::ratio, ip::ratio] = sweep(*z, ay)
    return out


def nest_moisture(t):
    """QCLOUD absent from the nest's input"""
    import netCDF4
    import numpy as np
    d = t.inputs("cloud", own=("wrfinput_d01", "wrfinput_d02"))
    nodata = t.inputs("cloud_absent", own=("wrfinput_d01", "wrfinput_d02"))
    for x in ("d01", "d02"):
        shutil.copy(os.path.join(t.data, "wrfinput_" + x), d)
    with netCDF4.Dataset(os.path.join(d, "wrfinput_d01"), "a") as nc:
        v = nc["QCLOUD"]
        k, j, i = np.meshgrid(*(np.arange(n) for n in v.shape[1:]), indexing="ij")
        v[0] = 1e-4 * (1 + np.sin(0.7 * i) * np.cos(0.9 * j)) * (k < 20)
    os.symlink(os.path.join(d, "wrfinput_d01"), os.path.join(nodata, "wrfinput_d01"))
    with netCDF4.Dataset(os.path.join(d, "wrfinput_d02")) as a, \
            netCDF4.Dataset(os.path.join(nodata, "wrfinput_d02"), "w") as b:
        a.set_auto_maskandscale(False)
        for n, dim in a.dimensions.items():
            b.createDimension(n, None if dim.isunlimited() else len(dim))
        b.setncatts({k: a.getncattr(k) for k in a.ncattrs()})
        for n, v in a.variables.items():
            if n != "QCLOUD":
                w = b.createVariable(n, v.dtype, v.dimensions)
                w.setncatts({k: v.getncattr(k) for k in v.ncattrs()})
                w[:] = v[:]
    filled = t.inputs("cloud_filled", own=("wrfinput_d01", "wrfinput_d02"))
    os.symlink(os.path.join(d, "wrfinput_d01"), os.path.join(filled, "wrfinput_d01"))
    shutil.copy(os.path.join(d, "wrfinput_d02"), filled)
    with netCDF4.Dataset(os.path.join(filled, "wrfinput_d02"), "a") as nc:
        parent = read(os.path.join(d, "wrfinput_d01"), "QCLOUD").astype(np.float32 if t.fp32 else np.float64)
        nc["QCLOUD"][0] = sint(parent, 40, 30, 3, *nc["QCLOUD"].shape[2:])
    got = {}
    for name, real_dir in (("absent", nodata), ("filled", filled), ("zero", d)):
        out = t.run("cloud_" + name, N3, real_dir, ["run.run_time=60"])
        got[name] = [read(os.path.join(out, x, f"wrfout_{x}_" + DATE % 0), "QCLOUD", rec=r)
                     for x in ("d02", "d01") for r in (0, 1)]
    t.note(got["absent"][0].max() > 1e-5 and all(map(np.array_equal, got["absent"], got["filled"])),
           "QCLOUD absent from wrfinput_d02: the parent's by SINT (both domains, 0 and 60 s)",
           [float(np.abs(a - b).max()) for a, b in zip(got["absent"], got["filled"])])
    t.note(not got["zero"][0].any(), "QCLOUD = 0 in wrfinput_d02: the file's", float(got["zero"][0].max()))


def coarse_terrain(t):
    """HT_COARSE with a nest of a nest"""
    import netCDF4
    import numpy as np
    d = t.inputs("three")
    i0, j0, n = 50, 35, 15  # d03: n x n cells of d02 from (i0, j0), 3 x 3 cells each
    with netCDF4.Dataset(os.path.join(t.data, "wrfinput_d02")) as a, \
            netCDF4.Dataset(os.path.join(d, "wrfinput_d03"), "w") as b:
        a.set_auto_maskandscale(False)
        size = {"west_east": 3 * n, "south_north": 3 * n, "west_east_stag": 3 * n + 1, "south_north_stag": 3 * n + 1}
        cells = np.arange(3 * n) // 3
        pick = {"west_east": i0 - 1 + cells, "south_north": j0 - 1 + cells,
                "west_east_stag": i0 - 1 + np.arange(3 * n + 1) // 3, "south_north_stag": j0 - 1 + np.arange(3 * n + 1) // 3}
        for x, dim in a.dimensions.items():
            b.createDimension(x, None if dim.isunlimited() else size.get(x, len(dim)))
        atts = {k: a.getncattr(k) for k in a.ncattrs()}
        atts.update({"WEST-EAST_GRID_DIMENSION": np.int32(3 * n + 1), "SOUTH-NORTH_GRID_DIMENSION": np.int32(3 * n + 1),
                     "DX": atts["DX"] / 3, "DY": atts["DY"] / 3, "DT": atts["DT"] / 3, "GRID_ID": np.int32(3),
                     "PARENT_ID": np.int32(2), "I_PARENT_START": np.int32(i0), "J_PARENT_START": np.int32(j0)})
        b.setncatts(atts)
        for x, v in a.variables.items():
            w = b.createVariable(x, v.dtype, v.dimensions)
            w.setncatts({k: v.getncattr(k) for k in v.ncattrs()})
            val = v[:]
            for axis, dim in enumerate(v.dimensions):
                if dim in pick:
                    val = np.take(val, pick[dim], axis=axis)
            if x in ("RDX", "RDY"):
                val = val * 3
            if x == "HGT":  # terrain of its own: d02's within the blending zone gives another cell mean
                j, i = np.meshgrid(np.arange(3 * n), np.arange(3 * n), indexing="ij")
                val = val + 20 * (1 + np.sin(0.4 * i) * np.sin(0.5 * j))
            w[:] = val
    out = t.run("three", N3, d, ["domains.max_dom=3", "d03.parent_id=2", f"d03.i_parent_start={i0}",
                                 f"d03.j_parent_start={j0}", "d03.parent_grid_ratio=3", "d03.parent_time_step_ratio=3",
                                 "d03.wrfinput=wrfinput_d03", "d03.out_interval=9", "d03.diag_interval=9",
                                 "restart.interval=60", "run.run_time=120"])
    hgt0 = read(os.path.join(out, "d01", "wrfout_d01_" + DATE % 0), "HGT")
    (h1, c1), (h2, c2) = (read(os.path.join(out, "d01", "wrfrst_d01_" + DATE % m), "HGT", "HT_COARSE") for m in (1, 2))
    t.note(not np.array_equal(h1, hgt0), "d03's terrain reaches d01 in the first step")
    t.note(np.array_equal(c1, hgt0), "d01's HT_COARSE after the first step: the terrain before its feedback",
           np.abs(c1 - hgt0).max())
    t.note(np.array_equal(c2, h1) and np.array_equal(h2, h1), "after the second: the first step's terrain",
           np.abs(c2 - h1).max())


PARTS = {"history": history_fields, "px": px_sst, "dfi": dfi_restart, "moisture": nest_moisture,
         "terrain": coarse_terrain}


def main():
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d02")):
        print(f"skip: no {data}/wrfinput_d02")
        return 77
    t = Test(sys.argv[1], os.path.abspath(sys.argv[2]), os.path.abspath(data))
    for name in sys.argv[3:] or PARTS:
        try:
            PARTS[name](t)
        except Skip as e:
            print(f"skip: {e}")
            return 77
        except RuntimeError as e:
            t.note(False, name, e)
        for f in glob.glob(os.path.join(t.work, "*")):  # (up to 1 GB of files per part)
            shutil.rmtree(f, ignore_errors=True) if os.path.isdir(f) else os.remove(f)
    return 1 if t.fails else 0


if __name__ == "__main__":
    sys.exit(main())
