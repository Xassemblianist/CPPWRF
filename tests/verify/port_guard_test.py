#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Urban, ocean and IEVA combinations without a WRF reference are refused (P4's inputs, ${CPPWRF_WRF_RUNS}/run_P4_r8/steps,
one minute):
 - BEP (configs/real_bp4_r8.ini) on a copy of the wrfinput with the attribute SF_URBAN_PHYSICS = 2 and NUDAPT
   morphology at the urban points (IVGTYP = ISURBAN) in one variable only: HEIGHT_HISTOGRAMS (HI_URB2D, 15 levels),
   BUILD_AREA_FRACTION (LP_URB2D), BUILD_SURF_RATIO (LB_URB2D) or BUILD_HEIGHT (HGT_URB2D): the run stops (BEP's
   NUDAPT branch, module_sf_bep.F icBEPHI_XY, is not ported); HEIGHT_HISTOGRAMS = 0 everywhere runs (exit 0);
 - BEP in a decomposed run (run.tiles = 2x1), with fractional_seaice = 1 and with BouLac on the Eta surface layer
   (sf_sfclay_physics = 2; BP4, BPL4 and BM4 run sf_sfclay_physics = 1): refused;
 - the 1-D ocean mixed layer (sf_ocean_physics = 1) with fractional_seaice = 1: refused;
 - IEVA (dyn.zadvect_implicit = 1, proven by IEV / IEVK with moist / scalar_adv_opt 1 and 2, km_opt 4 at a fixed
   step) with the adaptive time step, WENO scalar or momentum advection, moist_adv_opt 0, km_opt 3 or passive
   tracers: refused; on P4 as it is (moist / scalar_adv_opt 1, km_opt 4) it runs.

  port_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                 ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01, without its
                                                 URBPARM.TBL, without NetCDF or without python3-netCDF4)
"""
import os
import shutil
import subprocess
import sys

BP4 = "configs/real_bp4_r8.ini"
P4 = "configs/real_p4_r8.ini"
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

    def stage(d, var, value):
        """d/in: P4's inputs by link, the wrfinput as a copy with SF_URBAN_PHYSICS = 2 and var = value at the urban
        points (var None: the attribute only). Returns the number of urban points."""
        os.makedirs(os.path.join(d, "in"))
        for f in os.listdir(data):
            if f != "wrfinput_d01":
                os.symlink(os.path.realpath(os.path.join(data, f)), os.path.join(d, "in", f))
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

    def expect(name, cfg, sets, message, var=None, value=0.0, staged=False):
        """message: the run must stop with it (several: any of them); None: exit 0."""
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(os.path.join(d, "out"))
        nurb = stage(d, var, value) if staged else 1
        cmd = [binary, cfg, "--set", f"output.dir={os.path.join(d, 'out')}",
               "--set", f"real.dir={os.path.join(d, 'in') if staged else data}",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        msgs = [message] if isinstance(message, str) else message
        ok = nurb > 0 and ((r.returncode != 0 and any(m in out for m in msgs)) if msgs else r.returncode == 0)
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {tail}")
        fails += not ok

    # BEP: NUDAPT morphology, one variable at a time; none (all zero) runs
    expect("bep_height_histograms", BP4, [], NUDAPT, "HEIGHT_HISTOGRAMS", 0.5, staged=True)
    expect("bep_build_area_fraction", BP4, [], NUDAPT, "BUILD_AREA_FRACTION", 0.3, staged=True)
    expect("bep_build_surf_ratio", BP4, [], NUDAPT, "BUILD_SURF_RATIO", 1.2, staged=True)
    expect("bep_build_height", BP4, [], NUDAPT, "BUILD_HEIGHT", 10.0, staged=True)
    expect("bep_zero_histograms", BP4, [], None, "HEIGHT_HISTOGRAMS", 0.0, staged=True)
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
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
