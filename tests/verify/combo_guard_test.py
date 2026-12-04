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
The FP32 build refuses digital filter initialisation altogether (src/main.cpp: "supported in FP64 only"), before
these checks: there the TDFI rows expect that refusal (as dfi_guard_test.py does).

  combo_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                               ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01 or without NetCDF)
"""
import os
import shutil
import subprocess
import sys

ADAPT = "with the adaptive time step (use_adaptive_time_step) is not supported"
DFI_FP32 = "dfi.opt (digital filter initialisation) is supported in FP64 only (not identical to WRF real*4)"
B01, P4 = "configs/real_b01_r8.ini", "configs/real_p4_r8.ini"


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    os.makedirs(work, exist_ok=True)
    fails = 0
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout

    def expect(name, ini, sets, message):
        """message: the run must stop with it; None: the run must end with exit 0."""
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, ini, "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", "run.run_time=60", "--set", "output.diag_interval=1000"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        ok = (r.returncode != 0 and message in out) if message else r.returncode == 0
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {tail}")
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
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
