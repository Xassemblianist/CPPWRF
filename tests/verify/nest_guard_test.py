#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Nest combinations CPPWRF refuses with a clear error instead of writing output that differs from WRF's.

On N3s (configs/real_n3_steps.ini, d02 at (40, 30), ratio 3) with d02 moved one cell east after a minute:
 - observation nudging on the moving nest (d02.fdda_obs_nudge_opt = 1): WRF's should_not_move disables the nest's
   movement (mediation_nest_move.F, "Observation nudging can not be specified with moving nests"); CPPWRF moved it;
 - passive tracers (tracers.names): a move does not interpolate them onto the uncovered strip;
 - the same nest without either starts (the check is not a blanket refusal of moving nests);
 - the same nest writing restart files (cppwrf.allow_unverified): every wrfout / wrfrst file carries
   moving_nest_restart:unverified in CPPWRF_UNVERIFIED_OPTIONS; the interval given per domain ([d01] / [d02]
   restart_interval) is the same run;
 - a moving nest with a cumulus scheme whose moved-nest phy_init is not ported (cu_physics = 3) is refused; with New
   Tiedtke (cu_physics = 16, proven against WRF -r8 -fdefault-double-8 only: MNT) the FP32 build refuses it ("supported
   in FP64 only (no real*4 reference)") and the FP64 build starts;
 - moves no case proves: a moving nest whose cu_physics differs from domain 1's, New Tiedtke with cudt > 0, Noah with
   rdmaxalb = .false., vortex following with New Tiedtke (the FP32 build refuses New Tiedtke on a moving nest first).
With the adaptive time step: cudt is reset to 0 on every domain by domain 1's cu_physics (Tiedtke on d01, none on
d02: STEPCU = 1 in both wrfrst files; Kain-Fritsch on d01, none on d02: cudt kept), adaptation_domain 2, a one-way nest, d02 without use_adaptive_time_step and a decomposed
run (run.tiles) are refused, the plain two-way nest runs; a nested adaptive run as long as interval_seconds (over a
lateral boundary time) is refused. A nested run without [time] dt is refused (WRF's time_step has no fallback). A nest
from input stream 2 (d02.fine_input_stream = 2) with the adaptive time step, the Ferrier-Aligo microphysics, the ocean
mixed layer, a one-way nest, a third domain, MYJ / QNSE surface layers, an LSM other than Noah, cumulus other than
Kain-Fritsch, km_opt 2 / 3 or number-concentration scalars (WDM6) is refused, as is the Ferrier-Aligo microphysics with
the ocean mixed layer on nests. A domain's own feedback, smooth_option, spec_bdy_width or blend_width differing from
[domains] (domain 1's too) is refused, as is a nest's own value of a physics option WRF has once for the run
(ysu_topdown_pblmix, kfeta_trigger, morr_rimed_ice) or of phys.table_dir, and [moist] species out of WRF's order, as are Noah-MP on a nest in a decomposed run and the lake model on nests with
lake ice at a lake point whose LU_INDEX is not ISWATER (the nest's input edited). A nest of a nest whose time step rounds differently from WRF real*4's
(d01 dt 20 s, ratios 3, 3) passes the nest specification's time step checks in both builds (the FP32 build runs it with
WRF's grid%dt, time.dt_wrf; suite case N3T20 proves the run), also with d02's dt given as 6.666666667: the run goes on
to domain 3's input, here a file name no data holds, and stops there. A nest without PBL (bl_pbl_physics = 0) under
MYJSFC or QNSESFC (sf_sfclay_physics = 2 / 4, which read TKE_PBL) is refused. A nest's own time_dt_wrf / time_dt_den
(the derived step overridden) is refused.
A nest's own auxhist23 interval ([d02] auxhist23_interval, as tools/wrf2cppwrf.py writes for WRF's
namelist.input.diags) reaches the nest: d02 writes the pressure-level frames every minute, d01 every 3 minutes.
Spectral nudging (fdda.grid_fdda = 2, on every domain or on d02 only) with nests is refused, as is a resume from
NetCDF files named wrfrst_d0N_* that are not WRF restart files (no FLAG_RESTART and Times).
A run of zero length (run.run_time = 0) with the nest, in one patch and decomposed (run.tiles = 2x1), ends cleanly as
WRF's does (it segfaulted in med_nest_initial: no time integration is built for zero steps).
With d02 from its own configuration file (d02.config) whose namelist.input has convtrans_avglen_m = 10 (no FP32 case
runs it; an FP64 build applies cpu_sp's rule through CPPWRF_OPTION_RULE_AS): the run's cppwrf.allow_unverified lets
it run with the warning, the file's own allow_unverified does not.

  nest_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                              ${CPPWRF_WRF_RUNS}/run_N3s_r8/wrfinput_d01 or in a build without
                                              NetCDF; the rows that read or write files need python's netCDF4 and
                                              numpy and FAIL without them)
"""
import os
import re
import shutil
import subprocess
import sys

MOVE = ["domains.num_moves=1", "domains.move_id=2", "domains.move_interval=1", "domains.move_cd_x=1",
        "domains.move_cd_y=0"]


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    fails = 0

    def run(name, sets, ini="configs/real_n3_steps.ini", inputs=None, allow=True, env=None):
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, ini, "--set", f"output.dir={d}", "--set", f"real.dir={inputs or data}",
               "--set", f"phys.table_dir={data}", "--set", "run.run_time=60", "--set", "output.diag_interval=1000"]
        # the specific refusals of nested runs: the verified-combination gate (data/verified_combos.txt) only warns
        if allow:
            cmd += ["--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True, env=dict(os.environ, **(env or {})))
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        return r.returncode, out

    def expect(name, sets, message, ini="configs/real_n3_steps.ini", inputs=None):
        nonlocal fails
        rc, out = run(name, sets, ini, inputs)
        ok = (rc != 0 and message in out) if message else rc == 0
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {rc} {tail}")
        fails += not ok

    expect("move_obs", MOVE + ["d02.fdda_obs_nudge_opt=1", "fdda.max_obs=1000"],
           "moving nests with observation nudging (obs_nudge_opt = 1) are not supported")
    expect("move_tracer", MOVE + ["tracers.names=tr1"], "moving nests with passive tracers (tracers.names)")
    expect("move_plain", MOVE, None)
    expect("window_tiles", ["output.format=wrfout", "output.stream_alarms=0:60:60:120:1", "run.tiles=2x2"],
           "history with files with run.tiles")
    expect("adaptive_range", ["time.adaptive=true", "time.history_interval_s=2592000000"], "4-byte integer")
    # moving nests with restart files run with cppwrf.allow_unverified (the moved nest's wrfrst differs from WRF's in
    # restart-only fields): every wrfout / wrfrst file of the run carries moving_nest_restart:unverified in
    # CPPWRF_UNVERIFIED_OPTIONS, as the other unverified runs' files do
    rc, out = run("move_restart", MOVE + ["output.format=wrfout", "restart.interval=60", "run.run_time=120"])
    try:
        import glob
        import netCDF4
        files = sorted(glob.glob(os.path.join(work, "move_restart", "**", "wrf*_d0*"), recursive=True))
        rst = [f for f in files if os.path.basename(f).startswith("wrfrst_")]
        marks = []
        for f in files:
            with netCDF4.Dataset(f) as nc:
                marks.append(str(nc.getncattr("CPPWRF_UNVERIFIED_OPTIONS")) if "CPPWRF_UNVERIFIED_OPTIONS" in
                             nc.ncattrs() else "")
        ok = rc == 0 and "moving nests with restart files" in out and len(rst) >= 2 and \
            all("moving_nest_restart:unverified" in m for m in marks)
        print(f"{'ok  ' if ok else 'FAIL'} move_restart: exit {rc}, {len(files)} files ({len(rst)} wrfrst), marks "
              f"{sorted(set(marks))}")
        fails += not ok
    except ImportError:
        print("FAIL move_restart: no python netCDF4 to read the files' marks (a skipped check is not a pass)")
        fails += 1
    # AUDFIX2 MN-1: the restart interval given per domain ([d01] / [d02] restart_interval, no [restart] interval)
    # reaches the moving-nest restart checks too (they read the root's key only: the run wrote wrfrst unmarked)
    rc, out = run("move_restart_per_domain", MOVE + ["output.format=wrfout", "d01.restart_interval=60",
                                                     "d02.restart_interval=60", "run.run_time=120"])
    ok = rc == 0 and "moving nests with restart files" in out
    print(f"{'ok  ' if ok else 'FAIL'} move_restart_per_domain: exit {rc} {out.strip().splitlines()[-1:]}")
    fails += not ok
    # AUDFIX2 R-3: a nested run resumes from WRF restart files, decided by content, not by name: a NetCDF file named
    # wrfrst_d01_* / wrfrst_d02_* without FLAG_RESTART and Times (e.g. a renamed CPPWRF restart file) is refused
    try:
        import netCDF4
        fake = os.path.join(work, "fake_rst")
        os.makedirs(fake, exist_ok=True)
        for dom in ("d01", "d02"):
            with netCDF4.Dataset(os.path.join(fake, f"wrfrst_{dom}_2026-10-12_00:01:00"), "w") as nc:
                nc.CPPWRF_RESTART_VERSION = 9
        expect("resume_not_wrfrst", [f"run.restart_file={fake}/wrfrst_d01_2026-10-12_00:01:00"],
               "nested runs resume from WRF restart files: ")
    except ImportError:
        print("FAIL resume_not_wrfrst: no python netCDF4 to write the files (a skipped check is not a pass)")
        return 1
    # A parent restart saves DTBC after the last child solve. start_em and the first force reset it.
    import glob
    fields = os.path.join(work, "forced.txt")
    with open(fields, "w") as f:
        f.write("+:h:0:DTBC\n")
    nl = os.path.join(work, "forced.input")
    with open(os.path.join(data, "namelist.input")) as f, open(nl, "w") as out:
        out.write(re.sub(r"(?i)&time_control", "&time_control\n iofields_filename='forced.txt','forced.txt',", f.read(), count=1))
    opts = ["output.format=wrfout", "restart.interval=60", f"output.wrf_namelist={nl}"]
    expect("forced_seed", opts + ["run.run_time=120"], None)
    for dom in ("d01", "d02"):
        path, last = sorted(glob.glob(os.path.join(work, "forced_seed", "**", f"wrfrst_{dom}_*"), recursive=True))
        # Intermediate parent history cleared, child history pending. Final history leaves both ringing.
        with netCDF4.Dataset(path) as mid, netCDF4.Dataset(last) as end:
            ring = (mid.WRF_ALARM_ISRINGING_01, end.WRF_ALARM_ISRINGING_01)
            print(f"{dom} history ringer at intermediate and final restart {ring}")
            fails += ring != (int(dom != "d01"), 1)
        target = os.path.join(work, os.path.basename(path))
        shutil.copyfile(path, target)
        if dom == "d01":
            seed = target
        with netCDF4.Dataset(target) as nc:
            fails += float(nc["DTBC"][0]) != 60.0
    expect("forced_resume", opts + [f"run.restart_file={seed}", "restart.write_hist_at_0h_rst=true", "run.run_time=120"], None)
    for dom, want in (("d01", 60.0), ("d02", 0.0)):
        path = sorted(glob.glob(os.path.join(work, "forced_resume", "**", f"wrfout_{dom}_*"), recursive=True))[0]
        with netCDF4.Dataset(path) as nc:
            got = float(nc["DTBC"][0])
            print(f"{dom} forced DTBC {got}, expected {want}")
            fails += got != want

    rc, out = run("closed_window", ["output.format=wrfout", "output.stream_alarms=0:60:0:60:1",
                                    "d02.stream_alarms=0:60:0:60:1", "restart.interval=60", "run.run_time=180"],
                  env={"CPPWRF_IO_TIMING": "1"})
    counts = re.findall(r"wrfrst saved steps: (\d+)", out)
    print(f"closed window, retained steps per restart {counts}")
    fails += rc != 0 or counts != ["1"] * 6

    # AUDFIX2 grid F1: spectral nudging (grid_fdda = 2) in a nested run, from [fdda] (every domain) or a nest's own
    # [d02] fdda_grid_fdda: refused by the model as by tools/wrf2cppwrf.py (no case runs it with nests)
    expect("spnudging_nest", ["fdda.grid_fdda=2"], "fdda.grid_fdda = 2 (spectral nudging) with nests")
    expect("spnudging_d02", ["d02.fdda_grid_fdda=2"], "d02: fdda.grid_fdda = 2 (spectral nudging) with nests")
    expect("move_cu3", MOVE + ["phys.cu_physics=3"], "phy_init of a moved nest is ported for")
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout
    expect("move_ntiedtke", MOVE + ["phys.cu_physics=16"],
           "are supported in FP64 only (no real*4 reference)" if fp32 else None)

    # branches of the move no case reaches (MNC / MNT: prescribed moves, the same cumulus on both domains, cudt 0,
    # rdmaxalb .true.; VX1 / VX2: vortex following with the P4 physics); the FP32 build refuses New Tiedtke on a
    # moving nest before these checks
    ntd_fp32 = "are supported in FP64 only (no real*4 reference)"
    expect("move_cu_differs", MOVE + ["d02.phys_cu_physics=0"], "cu_physics = 0 differing from domain 1's (1)")
    expect("move_ntiedtke_cudt", MOVE + ["phys.cu_physics=16", "phys.cudt=5"],
           ntd_fp32 if fp32 else "Tiedtke / New Tiedtke (cu_physics 16) and cudt > 0")
    expect("move_rdmaxalb", MOVE + ["phys.rdmaxalb=false"], "Noah with rdmaxalb = .false.")
    expect("vortex_ntiedtke", ["domains.vortex_following=true", "phys.cu_physics=16"],
           ntd_fp32 if fp32 else "a moving nest with vortex following with Thompson (mp_physics 8), Tiedtke")

    # a nest without PBL (an LES nest) under a surface layer that reads TKE_PBL: MYJSFC (package myjsfcscheme allocates
    # it, no PBL scheme computes it there: not proven), QNSESFC (WRF does not allocate it without the QNSE PBL)
    les = ["d02.phys_bl_pbl_physics=0", "dyn.diff_opt=2", "d02.km_opt=3"]
    expect("les_myjsfc", les + ["phys.bl_pbl_physics=2", "phys.sf_sfclay_physics=2"],
           "phys.bl_pbl_physics = 0 with sf_sfclay_physics = 2 (MYJSFC) is not supported")
    expect("les_qnsesfc", les + ["phys.bl_pbl_physics=4", "phys.sf_sfclay_physics=4"],
           "phys.bl_pbl_physics = 0 with sf_sfclay_physics = 4 (QNSESFC) is not supported")

    # WRF has one feedback, smooth_option, spec_bdy_width and blend_width for the whole run (one Registry entry each):
    # a domain's own value ([d0N], domains.d0N_) differing from [domains] is refused, domain 1's too; an equal one runs
    expect("runwide_d02_feedback", ["d02.feedback=0"], "d02: feedback = 0 differs from [domains] feedback = 1")
    expect("runwide_d02_blend", ["domains.d02_blend_width=3"], "d02: blend_width = 3 differs from [domains] blend_width = 5")
    expect("runwide_d01_feedback", ["d01.feedback=0"], "d01: feedback = 0 differs from [domains] feedback = 1")
    expect("runwide_d01_smooth", ["domains.d01_smooth_option=1"],
           "d01: smooth_option = 1 differs from [domains] smooth_option = 2")
    expect("runwide_d01_spec_bdy", ["d01.spec_bdy_width=6"],
           "d01: spec_bdy_width = 6 differs from [domains] spec_bdy_width = 5")
    expect("runwide_d01_blend", ["d01.blend_width=3"], "d01: blend_width = 3 differs from [domains] blend_width = 5")
    # AUD185: the physics options WRF has once for the run (one Registry entry) and the table directory: a nest's own
    # value differing from d01's is refused (ysu_topdown_pblmix, kfeta_trigger, morr_rimed_ice, P3's tables); the same
    # value (the directory also with a trailing slash) runs (runwide_d01_same)
    expect("runwide_phys_ysu_topdown", ["d02.phys_ysu_topdown_pblmix=0"],
           "d02: phys.ysu_topdown_pblmix = 0 differs from d01's (unset): WRF has one ysu_topdown_pblmix")
    expect("runwide_phys_kfeta", ["phys.kfeta_trigger=1", "d02.phys_kfeta_trigger=3"],
           "d02: phys.kfeta_trigger = 3 differs from d01's 1")
    expect("runwide_phys_morr", ["domains.d02_phys_morr_rimed_ice=0", "phys.morr_rimed_ice=1"],
           "d02: phys.morr_rimed_ice = 0 differs from d01's 1")
    expect("runwide_phys_table_dir", [f"d02.phys_table_dir={work}"], "d02: phys.table_dir = ")
    # AUD2: a nest's time step is its parent's / parent_time_step_ratio: an override of WRF's step or the clock's is refused
    expect("nest_time_dt_wrf", ["d02.time_dt_wrf=15"], "d02.time_dt_wrf = 15: a nest's time step is its parent's")
    expect("nest_time_dt_den", ["d02.time_dt_den=7"], "d02.time_dt_den = 7: a nest's time step is its parent's")
    # [moist] species out of WRF's order (its moisture sums add them in that order)
    expect("moist_order", ["moist.species=qv,qc,qr,qs,qi,qg"], "moist species 'qi' after 'qs'")
    expect("runwide_d01_same", ["d01.feedback=1", "d01.smooth_option=2", "phys.ysu_topdown_pblmix=1",
                                "d02.phys_ysu_topdown_pblmix=1", f"d02.phys_table_dir={data}/"], None)
    # Noah-MP on a nest in a decomposed run (the nest's ZSNSO slots above its snow are set from the whole parent)
    expect("noahmp_nest_tiles", ["phys.sf_surface_physics=4", "run.tiles=2x1"],
           "d02: Noah-MP on a nest is not supported in a decomposed run")
    # the lake model on nests with lake ice (SEAICE > 0.5) at a lake point whose LU_INDEX is not ISWATER: the first
    # lakeini makes the point water (IVGTYP = ISWATER), which the second phy_init's NINT(LU_INDEX) undoes (not proven);
    # the nest's input edited at one lake point (LU_INDEX 10, SEAICE 0.9)
    try:
        import netCDF4
        import numpy as np
        lki = os.path.join(work, "lake_ice_inputs")
        shutil.rmtree(lki, ignore_errors=True)
        os.makedirs(lki)
        for f in os.listdir(data):
            if f == "wrfinput_d02":
                shutil.copyfile(os.path.join(data, f), os.path.join(lki, f))
            elif not f.startswith(("wrfout", "wrfrst")):
                os.symlink(os.path.join(data, f), os.path.join(lki, f))
        with netCDF4.Dataset(os.path.join(lki, "wrfinput_d02"), "a") as nc:
            lake = np.argwhere(np.asarray(nc["LAKEMASK"][0]) == 1)
            j, i = (int(x) for x in lake[len(lake) // 2])
            for name, val in (("LU_INDEX", 10.0), ("SEAICE", 0.9)):
                a = np.asarray(nc[name][0]).copy()
                a[j, i] = val
                nc[name][0] = a
        expect("lake_ice_lu", ["phys.sf_lake_physics=1", "phys.use_lakedepth=0"],
               "at a lake point whose LU_INDEX is not ISWATER is not supported", inputs=lki)
    except ImportError:
        print("FAIL lake_ice_lu: no python netCDF4 / numpy to edit the input (a skipped check is not a pass)")
        fails += 1

    # a nest's own auxhist23 interval (WRF's test/em_real/namelist.input.diags: auxhist23_interval = 30, 15):
    # tools/wrf2cppwrf.py writes [d02] auxhist23_interval (the nest driver's output.auxhist23_interval; a dotted
    # [d02] output.auxhist23_interval was refused by the INI reader); d01 every 3 min, d02 every minute over 3 min.
    # The run's namelist.input is the one WRF would run with: p_lev_diags / num_press_levels / press_levels are one
    # value for all domains (Registry registry.diags: &diags, 1 / max_plevs entries), auxhist23_interval per domain;
    # the model checks its [diags] against the namelist's (the P_PL ... variables and their level dimension)
    try:
        import glob
        import netCDF4
        pli = os.path.join(work, "plev_inputs")
        shutil.rmtree(pli, ignore_errors=True)
        os.makedirs(pli)
        for f in os.listdir(data):
            if f != "namelist.input" and not f.startswith(("wrfout", "wrfrst")):
                os.symlink(os.path.join(data, f), os.path.join(pli, f))
        with open(os.path.join(data, "namelist.input")) as f:
            nl = f.read()
        nl, n = re.subn(r"(&time_control[^/]*?)\n/", r"\1\n io_form_auxhist23 = 2,\n auxhist23_interval = 3, 1,\n/",
                        nl, count=1)
        assert n == 1, "no &time_control in the N3s namelist.input"
        nl += "\n&diags\n p_lev_diags = 1,\n num_press_levels = 2,\n press_levels = 85000, 50000,\n/\n"
        with open(os.path.join(pli, "namelist.input"), "w") as f:
            f.write(nl)
        plev = ["run.run_time=180", "output.format=wrfout", "diags.p_lev_diags=1", "diags.press_levels=85000,50000",
                "output.auxhist23=true", "output.auxhist23_interval=3", "d02.auxhist23_interval=1"]
        rc, out = run("plev_d02_interval", plev, inputs=pli)
        frames = {}
        for dom in ("d01", "d02"):
            n = 0
            for f in glob.glob(os.path.join(work, "plev_d02_interval", "**", f"auxhist23_{dom}_*"), recursive=True):
                with netCDF4.Dataset(f) as nc:
                    n += len(nc.dimensions["Time"])
            frames[dom] = n
        # d01 at 0 and 3 min, d02 at 0, 1, 2 and 3 min (with d01's interval d02 had d01's count); d01 >= 2: a run that
        # wrote only t = 0 ({d01: 1, d02: 1}) is not the per-domain interval
        ok = rc == 0 and frames["d01"] >= 2 and frames["d02"] in (3 * frames["d01"] - 2, 3 * frames["d01"])
        print(f"{'ok  ' if ok else 'FAIL'} plev_d02_interval: exit {rc}, auxhist23 frames {frames} "
              f"{out.strip().splitlines()[-1:] if rc and out.strip() else ''}")
        fails += not ok
    except ImportError:
        print("FAIL plev_d02_interval: no python netCDF4 to count the frames (a skipped check is not a pass)")
        fails += 1

    # zero length: initialised, no time stepping, exit 0 (as WRF's integrate with the stop time at the start); with
    # physics only with cppwrf.allow_unverified (AUD185: its t = 0 frame lacks phy_init's state), marked
    for name, sets in (("zero_length", []), ("zero_length_tiles", ["run.tiles=2x1"])):
        rc, out = run(name, ["run.run_time=0"] + sets)
        ok = rc == 0 and "no time stepping (run.run_time = 0)" in out and "a run of zero time steps with physics" in out
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {rc} {out.strip().splitlines()[-1:] if out.strip() else []}")
        fails += not ok
    rc, out = run("zero_length_refused", ["run.run_time=0"], allow=False)
    ok = rc != 0 and "a run of zero time steps with physics (its t = 0 frame lacks phy_init's state) is unverified" in out
    print(f"{'ok  ' if ok else 'FAIL'} zero_length_refused: exit {rc} {out.strip().splitlines()[-1:]}")
    fails += not ok

    # the adaptive time step on nests (use_adaptive_time_step, adaptation_domain 1): proven on two domains with
    # two-way feedback in one patch; the parent's step from the nest's (adaptation_domain > 1), a one-way nest, other
    # use_adaptive_time_step values per domain and a decomposed run are refused; the plain two-way nest runs
    ad = ["time.adaptive=true", "time.history_interval_s=60"]
    # AUD185: nwp_diagnostics with the adaptive time step (the maxima reset by time with the resolved max_time_step):
    # no reference, so only with cppwrf.allow_unverified
    rc, out = run("adapt_nwp_refused", ad + ["phys.nwp_diagnostics=1", "phys.nwp_history_interval=1"], allow=False)
    ok = rc != 0 and "phys.nwp_diagnostics = 1 with the adaptive time step is unverified" in out
    print(f"{'ok  ' if ok else 'FAIL'} adapt_nwp_refused: exit {rc} {out.strip().splitlines()[-1:]}")
    fails += not ok
    expect("adapt_domain2", ad + ["time.adaptation_domain=2"], "adaptation_domain = 1 only")
    expect("adapt_oneway", ad + ["domains.feedback=0"], "with a one-way nest (feedback = 0) is not supported")
    expect("adapt_mixed", ad + ["d02.time_adaptive=false"], "time.adaptive differs from domain 1's")
    expect("adapt_tiles", ad + ["run.tiles=2x1"], "with nests in a decomposed run")
    expect("adapt_plain", ad, None)
    # check_a_mundo's adaptive-step reset (module_check_a_mundo.F:2156-2172) tests cu_physics(1), domain 1's, and sets
    # cudt = 0 on every domain: with Tiedtke on d01 and none on d02, d02's wrfrst has STEPCU = 1 (CPPWRF tested each
    # domain's own cu_physics: nint(cudt * 60 / dt)); with Kain-Fritsch on d01 and none on d02 both keep cudt (STEPCU
    # > 1). (A nest's cu_physics is domain 1's or 0: "cu_physics must be equal for all domains (or = zero)")
    try:
        import glob
        import netCDF4
        for name, cu1, cu2, want in (("adapt_cudt_d01_tiedtke", 6, 0, lambda s1, s2: s1 == 1 and s2 == 1),
                                     ("adapt_cudt_d01_kf", 1, 0, lambda s1, s2: s1 > 1 and s2 > 1)):
            rc, out = run(name, ad + [f"phys.cu_physics={cu1}", f"d02.phys_cu_physics={cu2}", "phys.cudt=5",
                                      "output.format=wrfout", "restart.interval=60", "run.run_time=120"])
            step = {}
            for dom in ("d01", "d02"):
                rst = sorted(glob.glob(os.path.join(work, name, "**", f"wrfrst_{dom}_*"), recursive=True))
                if rst:
                    with netCDF4.Dataset(rst[-1]) as nc:
                        step[dom] = int(nc["STEPCU"][0])
            ok = rc == 0 and len(step) == 2 and want(step["d01"], step["d02"])
            print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {rc}, STEPCU {step} {out.strip().splitlines()[-1:]}")
            fails += not ok
    except ImportError:
        print("FAIL adapt_cudt: no python netCDF4 to read the wrfrst files (a skipped check is not a pass)")
        fails += 1
    # a nested adaptive run as long as interval_seconds reaches a lateral boundary time (the shortened step and the
    # nest's CEILING of it: no case); refused once the domains are built, before the first step
    expect("adapt_bdy_time", ad + ["run.run_time=21600"], "with nests over a lateral boundary time")

    # a nested run without [time] dt: WRF has no fallback for time_step (domain 1 alone takes the wrfinput's DT)
    no_dt = os.path.join(work, "real_n3_steps_no_dt.ini")
    with open("configs/real_n3_steps.ini") as f:
        lines = f.read().split("\n")
    sec, kept = "", []
    for ln in lines:
        if ln.strip().startswith("["):
            sec = ln.strip()
        if not (sec == "[time]" and ln.replace(" ", "").startswith("dt=")):
            kept.append(ln)
    with open(no_dt, "w") as f:
        f.write("\n".join(kept))
    expect("nest_no_dt", [], "d02: a nested run needs [time] dt", ini=no_dt)

    # a nest from input stream 2 (fine_input_stream = 2) is proven with the P4 physics at a fixed time step (FIS3): with
    # the adaptive time step, the Ferrier-Aligo microphysics or the ocean mixed layer it is refused before any domain
    # is built; the Ferrier-Aligo microphysics with the ocean mixed layer on nests (proven apart: FEN3, OMLN3) too
    fis = ["d02.fine_input_stream=2"]
    fer = ["phys.mp_physics=5", "moist.species=qv,qc,qr,qi,qt"]
    expect("fis_adapt", fis + ad, "fine_input_stream = 2 with the adaptive time step")
    expect("fis_ferrier", fis + fer, "fine_input_stream = 2 with the Ferrier-Aligo microphysics")
    expect("fis_ocean", fis + ["phys.sf_ocean_physics=1"], "fine_input_stream = 2 with the ocean mixed layer")
    # the branches of the stream-2 start FIS3 (P4, two domains, two-way) does not reach
    fis_no = "is not supported (not proven on a nest initialised from input stream 2)"
    expect("fis_oneway", fis + ["domains.feedback=0"], "fine_input_stream = 2 with a one-way nest (feedback = 0)")
    expect("fis_myj", fis + ["phys.sf_sfclay_physics=2", "phys.bl_pbl_physics=2"],
           "fine_input_stream = 2 with sf_sfclay_physics = 2 (MYJ / QNSE) " + fis_no)
    expect("fis_slab", fis + ["phys.sf_surface_physics=1"],
           "fine_input_stream = 2 with sf_surface_physics = 1 (Noah, 2, only)")
    expect("fis_cu0", fis + ["phys.cu_physics=0"], "fine_input_stream = 2 with cu_physics = 0 (Kain-Fritsch, 1, only)")
    expect("fis_km2", fis + ["dyn.diff_opt=2", "dyn.km_opt=2"], "fine_input_stream = 2 with km_opt = 2")
    expect("fis_wdm6", fis + ["phys.mp_physics=16", "moist.species=qv,qc,qr,qi,qs,qg,qnn,qnc,qnr"],
           "fine_input_stream = 2 with the scalar qnn")
    expect("ocean_ferrier", fer + ["phys.sf_ocean_physics=1"],
           "sf_ocean_physics = 1 with nests and the Ferrier-Aligo microphysics (mp_physics = 5) is not supported")

    # the time step checks (parse_nest_specs) need no domain-3 input: both builds pass them (the FP32 refusal of a
    # nest whose real*4 grid%dt differs from its exact step was lifted: the model runs with WRF's grid%dt) and stop
    # at domain 3's wrfinput, a name no data tar holds, so the check does not depend on the data
    absent = "nest_guard_absent_wrfinput_d03"
    deep = ["time.dt=20", "d02.dt=6.666666666666667", "domains.max_dom=3", "d03.parent_id=2",
            "d03.i_parent_start=10", "d03.j_parent_start=10", "d03.parent_grid_ratio=3",
            "d03.parent_time_step_ratio=3", f"d03.wrfinput={absent}"]
    rc, out = run("deep_dt", deep)
    # a nest from input stream 2 with a third domain: refused before any domain-3 input is read
    expect("fis_deep", deep + fis, "fine_input_stream = 2 with more than two domains (max_dom = 3)")
    # the adaptive time step with more than two domains is refused before any domain-3 input is read
    expect("adapt_deep", deep + ad, "with more than two domains is not supported")
    def past_dt_checks(rc, out):
        """the run stopped at the absent domain-3 input, not at a time step check"""
        return rc != 0 and "failed to open" in out and absent in out and "parent_time_step_ratio" not in out

    ok = past_dt_checks(rc, out)
    print(f"{'ok  ' if ok else 'FAIL'} deep_dt ({'FP32' if fp32 else 'FP64'}): exit {rc} "
          f"{out.strip().splitlines()[-1:] if out.strip() else []}")
    fails += not ok
    # a [d02] dt equal to 20 / 3 within rounding (6.666666667): the exact quotient is kept, so neither build
    # stops with a time step error (it did: d02's dt replaced the quotient and d03's differed)
    rc, out = run("deep_dt_rounded", [s if not s.startswith("d02.dt=") else "d02.dt=6.666666667" for s in deep])
    ok = past_dt_checks(rc, out)
    print(f"{'ok  ' if ok else 'FAIL'} deep_dt_rounded ({'FP32' if fp32 else 'FP64'}): exit {rc} "
          f"{out.strip().splitlines()[-1:] if out.strip() else []}")
    fails += not ok

    # REV181 M1: d02 from its own configuration file (d02.config) whose namelist.input has a convtrans_avglen_m no FP32
    # case runs (a value the model reads from the input files, checked when d02 is built): the run's own
    # cppwrf.allow_unverified decides, not the d02.config file's. An FP64 build applies cpu_sp's rule through the hook.
    hook = {} if fp32 else {"CPPWRF_OPTION_RULE_AS": "cpu_sp"}
    nl = os.path.join(work, "namelist_convtrans10.input")  # N3s's namelist.input with convtrans_avglen_m = 10
    with open(os.path.join(data, "namelist.input")) as f:
        wrf_nl = f.read()
    with open(nl, "w") as f:
        f.write(re.sub(r"^&physics *$", "&physics\n convtrans_avglen_m = 10,", wrf_nl, count=1, flags=re.M | re.I))
    with open("configs/real_n3_steps.ini") as f:
        text = f.read()
    # d02's own file: N3s's sections before [domains] ([d02]'s wrfinput and dt reach it from the run's [d02]), without
    # domain 1's boundary file, with that namelist.input
    own = text[:text.index("[domains]")].replace("wrfbdy = wrfbdy_d01\n", "").replace(
        "[output]\n", f"[output]\nwrf_namelist = {nl}\n")
    assert "wrf_namelist" in own and "wrfbdy" not in own
    for name, extra in (("d02_ini", ""), ("d02_allow_ini", "\n[cppwrf]\nallow_unverified = true\n")):
        with open(os.path.join(work, name), "w") as f:
            f.write(own + extra)
    marked = "phys.convtrans_avglen_m = 10"
    rc, out = run("config_d02_root_allow", [f"d02.config={os.path.join(work, 'd02_ini')}"], env=hook)
    ok = rc == 0 and marked in out and "run because cppwrf.allow_unverified = true is set" in out
    print(f"{'ok  ' if ok else 'FAIL'} config_d02_root_allow: exit {rc} {out.strip().splitlines()[-1:]}")
    fails += not ok
    rc, out = run("config_d02_file_allow", [f"d02.config={os.path.join(work, 'd02_allow_ini')}"], allow=False,
                  env=hook)
    ok = rc != 0 and marked in out and "values read from the input files" in out
    print(f"{'ok  ' if ok else 'FAIL'} config_d02_file_allow: exit {rc} {out.strip().splitlines()[-1:]}")
    fails += not ok
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
