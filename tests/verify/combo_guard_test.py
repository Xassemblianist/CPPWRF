#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Option combinations the model refuses as tools/wrf2cppwrf.py does (no WRF reference, or a WRF consumer that is not
ported), each on P4's inputs (${CPPWRF_WRF_RUNS}/run_P4_r8/steps, one minute):
 - B01 (configs/real_b01_r8.ini: P4 with use_adaptive_time_step) with aer_opt = 1 or swint_opt = 1 (AER1 / SWI1 are
   proven with the fixed time step): "phys.aer_opt / phys.swint_opt with the adaptive time step
   (use_adaptive_time_step) is not supported"; B01 itself runs (no blanket refusal of the adaptive time step);
 - P4 with spp_pbl (or spp) and gwd_opt = 3 (WRF's NOAA/GSL drag reads pattern_spp_pbl; not ported): refused before
   any input is read (P4's wrfinput has no GSL statistics), in the FP64 build before its own &stoch refusal.
 - TDFI (dfi.opt = 3) on P4 with SMS-3DTKE (km_opt = 5, diff_opt 2, no PBL scheme): refused (no WRF reference; the
   stages carry no TKE nor SMS's GAMU / GAMV);
 - TDFI on P4 with swint_opt = 1, aer_opt = 1 or icloud = 2 / 3 (proven with a plain start only): refused before the
   model reads its input or the aerosol tables;
 - P4 with the 3-D PWP ocean and Noah-MP (sf_ocean_physics = 2, sf_surface_physics = 4; the PWP cases run Noah).
 - BEP (configs/real_bp4_r8.ini) on a copy of the wrfinput with the attribute SF_URBAN_PHYSICS = 2 and NUDAPT
   morphology at the urban points (IVGTYP = ISURBAN) in one variable only: HEIGHT_HISTOGRAMS (HI_URB2D, 15 levels),
   BUILD_AREA_FRACTION (LP_URB2D), BUILD_SURF_RATIO (LB_URB2D) or BUILD_HEIGHT (HGT_URB2D): the run stops (BEP's
   NUDAPT branch, module_sf_bep.F icBEPHI_XY, is not ported); HEIGHT_HISTOGRAMS = 0 everywhere runs (exit 0); an
   URBPARM.TBL whose class 2 has other building heights or street widths than WRF 4.8.0's stops the run;
 - BEP in a decomposed run (run.tiles = 2x1), with fractional_seaice = 1 and with BouLac on the Eta surface layer
   (sf_sfclay_physics = 2; BP4, BPL4 and BM4 run sf_sfclay_physics = 1): refused;
 - the 1-D ocean mixed layer (sf_ocean_physics = 1) and the 3-D PWP ocean (2) with fractional_seaice = 1: refused; an
   ocean model without the column physics suite: refused;
 - MYNN-EDMF (bl_mynn_edmf 1: WRF's default, and set explicitly without Grell-Freitas) with ishallow = 1: refused with
   check_a_mundo's fatal message;
 - icloud_bl = 2 with YSU (WRF keeps it and takes CLDFRA_BL for the clouds): refused; with the MYNN PBL (three steps)
   icloud_bl = 2 writes icloud_bl = 1's wrfout fields (WRF tests icloud_bl > 0), icloud_bl = 0's differ;
 - IEVA (dyn.zadvect_implicit = 1, proven by IEV / IEVK with moist / scalar_adv_opt 1 and 2, km_opt 4 at a fixed
   step) with the adaptive time step, WENO scalar or momentum advection, moist_adv_opt 0, km_opt 3 or passive
   tracers: refused; km_opt 1: refused without cppwrf.allow_unverified, run with it; on P4 as it is (moist /
   scalar_adv_opt 1, km_opt 4) it runs.
 - IEVA with km_opt 1 (allowed) in an [ensemble] of two P4 members: each member's files carry the mark;
 - P4 with aer_opt = 2 run without namelist.input: its wrfout files carry AER_OPT = 2 and the configuration's
   AER_AOD550_VAL, its wrfrst the aer_opt package's AOD5502D ... AOD5503D (the model's options reach the WRF files);
 - P4 with $CPPWRF_VERIFIED_COMBOS_EXTRA set: a warning naming it, every file marked verified_combos_extra.
The FP32 build refuses digital filter initialisation altogether (src/main.cpp: "supported in FP64 only"), before
these checks: there the TDFI rows expect that refusal (as dfi_guard_test.py does).

  combo_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                               ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01, without its
                                               URBPARM.TBL, without NetCDF or without python3-netCDF4 / numpy)
"""
import os
import shutil
import subprocess
import sys

ADAPT = "with the adaptive time step (use_adaptive_time_step) is not supported"
DFI_FP32 = "dfi.opt (digital filter initialisation) is supported in FP64 only (not identical to WRF real*4)"
B01, P4, BP4 = "configs/real_b01_r8.ini", "configs/real_p4_r8.ini", "configs/real_bp4_r8.ini"
NUDAPT = "urban morphology input (NUDAPT: HEIGHT_HISTOGRAMS, BUILD_AREA_FRACTION"
NUM_URBAN_HI = 15  # Registry.EM_COMMON: num_urban_hi


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    for f in ("wrfinput_d01", "URBPARM.TBL"):
        if not os.path.isfile(os.path.join(data, f)):
            print(f"skip: no {data}/{f}")
            return 77
    try:
        import netCDF4
        import numpy
    except ImportError:
        print("skip: no python3 netCDF4 / numpy")
        return 77
    os.makedirs(work, exist_ok=True)
    fails = 0
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout

    def stage(d, var, value, urbparm=None):
        """d/in: P4's inputs by link, the wrfinput as a copy with SF_URBAN_PHYSICS = 2 and var = value at the urban
        points (var None: the attribute only); urbparm: (old, new) text replaced once in a copy of URBPARM.TBL.
        Returns the number of urban points."""
        os.makedirs(os.path.join(d, "in"))
        for f in os.listdir(data):
            if f != "wrfinput_d01":
                os.symlink(os.path.realpath(os.path.join(data, f)), os.path.join(d, "in", f))
        if urbparm:
            tbl = os.path.join(d, "in", "URBPARM.TBL")
            with open(os.path.realpath(tbl)) as f:
                text = f.read()
            if text.count(urbparm[0]) != 1:
                raise SystemExit(f"URBPARM.TBL: {urbparm[0]!r} not found once")
            os.remove(tbl)
            with open(tbl, "w") as f:
                f.write(text.replace(urbparm[0], urbparm[1]))
        wi = os.path.join(d, "in", "wrfinput_d01")
        shutil.copyfile(os.path.join(data, "wrfinput_d01"), wi)
        with netCDF4.Dataset(wi, "a") as nc:
            nc.setncattr("SF_URBAN_PHYSICS", 2)
            urb = nc["IVGTYP"][:] == int(nc.getncattr("ISURBAN"))
            if var == "HEIGHT_HISTOGRAMS":
                nc.createDimension("num_urban_hi", NUM_URBAN_HI)
                v = nc.createVariable(var, "f4", ("Time", "num_urban_hi", "south_north", "west_east"))
                v.MemoryOrder, v.stagger = "XZY", ""
                h = numpy.zeros((1, NUM_URBAN_HI) + urb.shape[-2:], dtype="f4")
                h[:, 3, :, :] = urb.reshape((-1,) + urb.shape[-2:])[:1] * value  # the fraction of buildings 15-20 m high (one bin)
                v[:] = h
            elif var is not None:
                v = nc.createVariable(var, "f4", ("Time", "south_north", "west_east"))
                v.MemoryOrder, v.stagger = "XY ", ""
                v[:] = urb * value
            return int(urb.sum())

    def expect(name, ini, sets, message, var=None, value=0.0, staged=False, allow=True, env=None, urbparm=None):
        """message: the run must stop with it (a list: with any of them); None: the run must end with exit 0.
        staged: on a copy of P4's inputs whose wrfinput carries SF_URBAN_PHYSICS = 2 and var = value (stage). allow:
        with cppwrf.allow_unverified = true. env: added to the environment. Returns (run directory, log)."""
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(os.path.join(d, "out"))
        nurb = stage(d, var, value, urbparm) if staged else 1
        cmd = [binary, ini, "--set", f"output.dir={os.path.join(d, 'out')}",
               "--set", f"real.dir={os.path.join(d, 'in') if staged else data}",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000"]
        # the specific refusals: the verified-combination gate (data/verified_combos.txt) only warns
        if allow:
            cmd += ["--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True, env=dict(os.environ, **(env or {})))
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        msgs = [message] if isinstance(message, str) else message
        ok = nurb > 0 and ((r.returncode != 0 and any(m in out for m in msgs)) if msgs else r.returncode == 0)
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {tail}")
        fails += not ok
        return d, out

    def wrf_files(d):
        """{file name: (global attributes, variable names)} of the wrfout / wrfrst files below d"""
        res = {}
        for root, _, names in os.walk(d):
            for n in sorted(names):
                if n.startswith(("wrfout_d01", "wrfrst_d01")):
                    with netCDF4.Dataset(os.path.join(root, n)) as nc:
                        res[n] = ({a: nc.getncattr(a) for a in nc.ncattrs()}, set(nc.variables))
        return res

    def check(name, ok, what):
        nonlocal fails
        print(f"{'ok  ' if ok else 'FAIL'} {name}: {what}")
        fails += not ok

    # radiation options proven with the fixed time step only
    expect("adapt_aer_opt1", B01, ["phys.aer_opt=1"], "phys.aer_opt " + ADAPT)
    expect("adapt_swint_opt1", B01, ["phys.swint_opt=1", "phys.radt=7"], "phys.swint_opt " + ADAPT)
    expect("adapt_plain", B01, [], None)
    # &stoch: spp_pbl (spp sets it) with the NOAA/GSL drag
    spp_gsl = "spp_pbl with MYNN (bl_pbl_physics / sf_sfclay_physics = 5) or gwd_opt = 3 is not ported"
    expect("spp_pbl_gwd3", P4, ["dyn.gwd_opt=3", "stoch.spp_pbl=1"], spp_gsl)
    expect("spp_gwd3", P4, ["dyn.gwd_opt=3", "stoch.spp=1"], spp_gsl)
    # digital filter initialisation (TDFI on P4, the windows of fp32_guard_test.py): refused before the filtering
    dfi = ["dfi.opt=3", "dfi.bckstop=2026-10-11_23:40:00", "dfi.fwdstop=2026-10-12_00:10:00", "dfi.nfilter=7",
           "dfi.cutoff_seconds=3600"]
    # (the FP32 build stops earlier: DFI in FP64 only)
    def dfi_msg(message):
        return DFI_FP32 if fp32 else message

    expect("dfi_km_opt5", P4, dfi + ["dyn.diff_opt=2", "dyn.km_opt=5", "phys.bl_pbl_physics=0"],
           dfi_msg("dfi.opt with km_opt = 5 (SMS-3DTKE) is not supported"))
    expect("dfi_swint_opt1", P4, dfi + ["phys.swint_opt=1"], dfi_msg("dfi.opt with swint_opt = 1 is not supported"))
    expect("dfi_aer_opt1", P4, dfi + ["phys.aer_opt=1"], dfi_msg("dfi.opt with aer_opt /= 0 is not supported"))
    expect("dfi_icloud2", P4, dfi + ["phys.icloud=2"], dfi_msg("dfi.opt with icloud = 2 or 3 is not supported"))
    expect("dfi_icloud3", P4, dfi + ["phys.icloud=3"], dfi_msg("dfi.opt with icloud = 2 or 3 is not supported"))
    # the 3-D PWP ocean with Noah-MP (PWP1, PWP2, PWPV: Noah): refused when the suite is built, before the OM_* fields
    expect("pwp_noahmp", P4, ["phys.sf_surface_physics=4", "phys.sf_ocean_physics=2"],
           "sf_ocean_physics = 2 (the 3-D PWP ocean) is supported with Noah (sf_surface_physics = 2) only")
    # BEP: NUDAPT morphology, one variable at a time; none (all zero) runs
    expect("bep_height_histograms", BP4, [], NUDAPT, "HEIGHT_HISTOGRAMS", 0.5, staged=True)
    expect("bep_build_area_fraction", BP4, [], NUDAPT, "BUILD_AREA_FRACTION", 0.3, staged=True)
    expect("bep_build_surf_ratio", BP4, [], NUDAPT, "BUILD_SURF_RATIO", 1.2, staged=True)
    expect("bep_build_height", BP4, [], NUDAPT, "BUILD_HEIGHT", 10.0, staged=True)
    expect("bep_zero_histograms", BP4, [], None, "HEIGHT_HISTOGRAMS", 0.0, staged=True)
    # URBPARM.TBL's class 2 (the urban points' class) other than WRF 4.8.0's: its building heights or street
    # directions set BEP's loop lengths (not proven): refused (BEP+BEM by the same check); WRF's table runs (above)
    tall = ("      20.0       20.0\nEND BUILDING HEIGHTS\n\nBUILDING HEIGHTS: 3",
            "      25.0       20.0\nEND BUILDING HEIGHTS\n\nBUILDING HEIGHTS: 3")
    expect("bep_class2_heights", BP4, [], "class 2 differs from WRF 4.8.0's (building height 25 m at 20 %",
           staged=True, urbparm=tall)
    expect("bep_class2_street", BP4, [], "class 2 differs from WRF 4.8.0's (street width 30 (verified: 25)",
           staged=True, urbparm=("    2         0.0          25.       17.", "    2         0.0          30.       17."))
    # BEP's unproven combinations (refused before the input is read)
    expect("bep_tiles", BP4, ["run.tiles=2x1"], "(BEP) with run.tiles or run.ranks is not supported", staged=True)
    expect("bep_seaice", BP4, ["phys.fractional_seaice=1"], "(BEP) with fractional_seaice = 1 is not supported",
           staged=True)
    # (the FP32 build may refuse BEP with BouLac first: no real*4 reference)
    expect("bep_boulac_eta", BP4, ["phys.bl_pbl_physics=8", "phys.sf_sfclay_physics=2"],
           ["(BEP) with sf_sfclay_physics = 2 is not supported", "supported in FP64 only (no real*4 reference)"],
           staged=True)
    # the ocean mixed layer with fractional sea ice
    expect("oml_seaice", P4, ["phys.sf_ocean_physics=1", "phys.fractional_seaice=1"],
           "sf_ocean_physics = 1 with fractional_seaice = 1 is not supported")
    # AUDFIX2: the 3-D PWP ocean with fractional sea ice (PWP1, PWP2, PWPV have none), as the OML
    expect("pwp_seaice", P4, ["phys.sf_ocean_physics=2", "phys.omdt=1", "phys.ocean_levels=30",
                              "phys.fractional_seaice=1"],
           "sf_ocean_physics = 2 with fractional_seaice = 1 is not supported")
    # an ocean model without the column physics suite (it runs in its surface driver): refused, not silently dropped
    expect("ocean_no_suite", P4, ["phys.sf_sfclay_physics=0", "phys.sf_surface_physics=0", "phys.bl_pbl_physics=0",
                                  "phys.cu_physics=0", "phys.ra_lw_physics=0", "phys.ra_sw_physics=0",
                                  "phys.sf_ocean_physics=1"],
           "phys.sf_ocean_physics = 1 without surface-layer, land-surface, PBL or cumulus physics is not supported")
    # icloud_bl > 1 without MYNN: WRF keeps it and takes CLDFRA_BL as the radiation's clouds (not ported): refused
    expect("icloud_bl2_ysu", P4, ["phys.icloud_bl=2"], "phys.icloud_bl = 2 with bl_pbl_physics = 1 is not supported")
    # icloud_bl > 1 with MYNN: WRF's radiation driver and MYNN test icloud_bl > 0, so 2 is 1 (CPPWRF tested == 1 and
    # dropped the BL clouds): P4 with the MYNN PBL, three steps, icloud_bl = 2 writes icloud_bl = 1's fields bit for bit,
    # and icloud_bl = 0's differ (the BL clouds reach the radiation in these runs)
    mynn = ["phys.bl_pbl_physics=5", "run.run_time=180", "output.format=wrfout"]
    fields = {}
    for v in (0, 1, 2):
        d, _ = expect(f"mynn_icloud_bl{v}", P4, mynn + [f"phys.icloud_bl={v}"], None)
        fields[v] = {}
        for root, _, names in os.walk(d):
            for n in sorted(names):
                if n.startswith("wrfout_d01"):
                    with netCDF4.Dataset(os.path.join(root, n)) as nc:
                        nc.set_auto_mask(False)
                        for k, var in nc.variables.items():
                            fields[v][f"{n}:{k}"] = var[:].tobytes()
    same12 = bool(fields[1]) and fields[1] == fields[2]
    differ01 = [k for k in fields[1] if fields[0].get(k) != fields[1][k]]
    ok = same12 and bool(differ01)
    print(f"{'ok  ' if ok else 'FAIL'} mynn_icloud_bl2_is_1: {len(fields[1])} fields, icloud_bl 2 == 1: {same12}, "
          f"icloud_bl 0 differs in {len(differ01)} ({differ01[:4]})")
    fails += not ok
    # MYNN-EDMF (bl_mynn_edmf, WRF's default 1) with Grell-Freitas's shallow convection (ishallow = 1): fatal in WRF's
    # check_a_mundo, refused (the model accepted it from a native configuration; the translator refuses it)
    edmf = "--- ERROR: bl_mynn_edmf > 0 requires both shcu_physics=0 & ishallow=0"
    expect("mynn_edmf_ishallow", P4, ["phys.bl_pbl_physics=5", "phys.cu_physics=3", "phys.ishallow=1"], edmf)
    # bl_mynn_edmf = 1 set explicitly, P4's cumulus: only the check_a_mundo refusal stops it (bl_mynn_edmf = 2 would stop
    # on the MYNN port's range check first, so a mutant without the refusal would still be caught by another check)
    expect("mynn_edmf1_ishallow", P4, ["phys.bl_pbl_physics=5", "phys.bl_mynn_edmf=1", "phys.ishallow=1"], edmf)
    # IEVA's unproven combinations (refused before the input is read); P4 itself with IEVA runs
    iev = "dyn.zadvect_implicit = 1 (IEVA) with "
    for name, sets, msg in (
            ("ieva_adaptive", ["time.adaptive=true"], "the adaptive time step"),
            ("ieva_weno_scalar", ["dyn.scalar_adv_opt=3"], "WENO advection"),
            ("ieva_weno_moist", ["dyn.moist_adv_opt=4"], "WENO advection"),
            ("ieva_weno_momentum", ["dyn.momentum_adv_opt=3"], "WENO advection"),
            ("ieva_moist0", ["dyn.moist_adv_opt=0"], "moist_adv_opt or scalar_adv_opt = 0"),
            ("ieva_km3", ["dyn.km_opt=3"], "km_opt = 3"),
            ("ieva_tracer", ["tracers.names=tr1"], "passive tracers")):
        expect(name, P4, ["dyn.zadvect_implicit=1"] + sets, iev + msg)
    expect("ieva_p4", P4, ["dyn.zadvect_implicit=1"], None)
    # km_opt other than 4 (no case): refused without cppwrf.allow_unverified, run with it
    expect("ieva_km1_refused", P4, ["dyn.zadvect_implicit=1", "dyn.km_opt=1"],
           iev + "km_opt = 1 is unverified", allow=False)
    expect("ieva_km1_allowed", P4, ["dyn.zadvect_implicit=1", "dyn.km_opt=1"], None)
    # ... and in an [ensemble]: every member's files carry the mark (each member's own CPPWRF_UNVERIFIED_OPTIONS entry,
    # in both modes)
    ens = os.path.join(work, "ieva_ensemble.ini")
    with open(P4) as f, open(ens, "w") as g:
        g.write(f.read() + "\n[ensemble]\nmembers = 2\nmember2 = dyn.dampcoef=0.1\n")
    for mode in ("threads", "sequential"):
        d, _ = expect(f"ieva_km1_ensemble_{mode}", ens, ["dyn.zadvect_implicit=1", "dyn.km_opt=1", "output.format=wrfout",
                                                         f"ensemble.mode={mode}"], None)
        marks = {m: [str(a.get("CPPWRF_UNVERIFIED_OPTIONS", "")) for a, _ in wrf_files(os.path.join(d, "out", m)).values()]
                 for m in ("member1", "member2")}
        check(f"ieva_km1_ensemble_{mode} files", all(v and all("zadvect_implicit:km_opt=1:unverified" in x for x in v)
                                                     for v in marks.values()), f"marks {marks}")
    # an INI run without namelist.input (output.wrf_namelist names no file): the WRF files take the model's options,
    # aer_opt 2 included (AER2: P4 with aer_opt = 2): AER_OPT / AER_* of output_wrf.F and the aer_opt package's
    # restart variables (AOD5502D ... AOD5503D in wrfrst)
    d, _ = expect("aer2_no_namelist", P4, ["phys.aer_opt=2", "phys.aer_aod550_val=0.3", "output.format=wrfout",
                                           "restart.interval=60", f"output.wrf_namelist={work}/no_namelist.input"],
                  None)
    files = wrf_files(d)
    rst = [f for f in files if f.startswith("wrfrst_")]
    hist = [f for f in files if f.startswith("wrfout_")]
    bad = [f"{f}: AER_OPT {files[f][0].get('AER_OPT')}" for f in hist if int(files[f][0].get("AER_OPT", -1)) != 2]
    bad += [f"{f}: AER_AOD550_VAL {files[f][0].get('AER_AOD550_VAL')}" for f in hist
            if abs(float(files[f][0].get("AER_AOD550_VAL", 0.0)) - 0.3) > 1e-6]
    bad += [f"{f}: no {v}" for f in rst for v in ("AOD5502D", "ANGEXP2D", "AERSSA2D", "AERASY2D", "AOD5503D")
            if v not in files[f][1]]
    check("aer2_no_namelist files", rst and hist and not bad, f"{len(hist)} wrfout, {len(rst)} wrfrst; {bad or 'AER_OPT 2, AER_AOD550_VAL 0.3, AOD5503D'}")
    # $CPPWRF_VERIFIED_COMBOS_EXTRA (a test hook whose rows count as verified): one warning line naming it, and the
    # files are marked verified_combos_extra (never presented as verified)
    extra = os.path.join(work, "combos_extra.txt")
    with open(extra, "w") as f:
        f.write("# no rows\n")
    d, out = expect("combos_extra", P4, ["output.format=wrfout"], None,
                    env={"CPPWRF_VERIFIED_COMBOS_EXTRA": extra})
    files = wrf_files(d)
    marks = [str(a.get("CPPWRF_UNVERIFIED_OPTIONS", "")) for a, _ in files.values()]
    check("combos_extra files", files and "CPPWRF_VERIFIED_COMBOS_EXTRA=" + extra in out and
          all("verified_combos_extra" in m for m in marks), f"{len(files)} files, marks {sorted(set(marks))}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
