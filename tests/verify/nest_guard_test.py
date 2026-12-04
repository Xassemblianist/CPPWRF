#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Nest combinations CPPWRF refuses with a clear error instead of writing output that differs from WRF's.

On N3s (configs/real_n3_steps.ini, d02 at (40, 30), ratio 3) with d02 moved one cell east after a minute:
 - observation nudging on the moving nest (d02.fdda_obs_nudge_opt = 1): WRF's should_not_move disables the nest's
   movement (mediation_nest_move.F, "Observation nudging can not be specified with moving nests"); CPPWRF moved it;
 - passive tracers (tracers.names): a move does not interpolate them onto the uncovered strip;
 - the same nest without either starts (the check is not a blanket refusal of moving nests);
 - a moving nest with a cumulus scheme whose moved-nest phy_init is not ported (cu_physics = 3) is refused; with New
   Tiedtke (cu_physics = 16, proven against WRF -r8 -fdefault-double-8 only: MNT) the FP32 build refuses it ("supported
   in FP64 only (no real*4 reference)") and the FP64 build starts.
With the adaptive time step: adaptation_domain 2, a one-way nest, d02 without use_adaptive_time_step and a decomposed
run (run.tiles) are refused, the plain two-way nest runs. A nest from input stream 2 (d02.fine_input_stream = 2) with the
adaptive time step, the Ferrier-Aligo microphysics or the ocean mixed layer is refused, as is the Ferrier-Aligo
microphysics with the ocean mixed layer on nests. A nest of a nest whose time step rounds differently from WRF real*4's
(d01 dt 20 s, ratios 3, 3) passes the nest specification's time step checks in both builds (the FP32 build runs it with
WRF's grid%dt, time.dt_wrf; suite case N3T20 proves the run), also with d02's dt given as 6.666666667: the run goes on
to domain 3's input, here a file name no data holds, and stops there. A nest without PBL (bl_pbl_physics = 0) under
MYJSFC or QNSESFC (sf_sfclay_physics = 2 / 4, which read TKE_PBL) is refused.
A run of zero length (run.run_time = 0) with the nest, in one patch and decomposed (run.tiles = 2x1), ends cleanly as
WRF's does (it segfaulted in med_nest_initial: no time integration is built for zero steps).

  nest_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                              ${CPPWRF_WRF_RUNS}/run_N3s_r8/wrfinput_d01 or without NetCDF)
"""
import os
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

    def run(name, sets):
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, "configs/real_n3_steps.ini", "--set", f"output.dir={d}", "--set", f"real.dir={data}",
               "--set", f"phys.table_dir={data}", "--set", "run.run_time=60", "--set", "output.diag_interval=1000",
               # the specific refusals of nested runs: the verified-combination gate (data/verified_combos.txt) only warns
               "--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        return r.returncode, out

    def expect(name, sets, message):
        nonlocal fails
        rc, out = run(name, sets)
        ok = (rc != 0 and message in out) if message else rc == 0
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {rc} {tail}")
        fails += not ok

    expect("move_obs", MOVE + ["d02.fdda_obs_nudge_opt=1", "fdda.max_obs=1000"],
           "moving nests with observation nudging (obs_nudge_opt = 1) are not supported")
    expect("move_tracer", MOVE + ["tracers.names=tr1"], "moving nests with passive tracers (tracers.names)")
    expect("move_plain", MOVE, None)
    expect("move_cu3", MOVE + ["phys.cu_physics=3"], "phy_init of a moved nest is ported for")
    fp32 = "float32" in subprocess.run([binary, "--version"], capture_output=True, text=True).stdout
    expect("move_ntiedtke", MOVE + ["phys.cu_physics=16"],
           "are supported in FP64 only (no real*4 reference)" if fp32 else None)

    # a nest without PBL (an LES nest) under a surface layer that reads TKE_PBL: MYJSFC (package myjsfcscheme allocates
    # it, no PBL scheme computes it there: not proven), QNSESFC (WRF does not allocate it without the QNSE PBL)
    les = ["d02.phys_bl_pbl_physics=0", "dyn.diff_opt=2", "d02.km_opt=3"]
    expect("les_myjsfc", les + ["phys.bl_pbl_physics=2", "phys.sf_sfclay_physics=2"],
           "phys.bl_pbl_physics = 0 with sf_sfclay_physics = 2 (MYJSFC) is not supported")
    expect("les_qnsesfc", les + ["phys.bl_pbl_physics=4", "phys.sf_sfclay_physics=4"],
           "phys.bl_pbl_physics = 0 with sf_sfclay_physics = 4 (QNSESFC) is not supported")

    # zero length: initialised, no time stepping, exit 0 (as WRF's integrate with the stop time at the start)
    for name, sets in (("zero_length", []), ("zero_length_tiles", ["run.tiles=2x1"])):
        rc, out = run(name, ["run.run_time=0"] + sets)
        ok = rc == 0 and "no time stepping (run.run_time = 0)" in out
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {rc} {out.strip().splitlines()[-1:] if out.strip() else []}")
        fails += not ok

    # the adaptive time step on nests (use_adaptive_time_step, adaptation_domain 1): proven on two domains with
    # two-way feedback in one patch; the parent's step from the nest's (adaptation_domain > 1), a one-way nest, other
    # use_adaptive_time_step values per domain and a decomposed run are refused; the plain two-way nest runs
    ad = ["time.adaptive=true", "time.history_interval_s=60"]
    expect("adapt_domain2", ad + ["time.adaptation_domain=2"], "adaptation_domain = 1 only")
    expect("adapt_oneway", ad + ["domains.feedback=0"], "with a one-way nest (feedback = 0) is not supported")
    expect("adapt_mixed", ad + ["d02.time_adaptive=false"], "time.adaptive differs from domain 1's")
    expect("adapt_tiles", ad + ["run.tiles=2x1"], "with nests in a decomposed run")
    expect("adapt_plain", ad, None)

    # a nest from input stream 2 (fine_input_stream = 2) is proven with the P4 physics at a fixed time step (FIS3): with
    # the adaptive time step, the Ferrier-Aligo microphysics or the ocean mixed layer it is refused before any domain
    # is built; the Ferrier-Aligo microphysics with the ocean mixed layer on nests (proven apart: FEN3, OMLN3) too
    fis = ["d02.fine_input_stream=2"]
    fer = ["phys.mp_physics=5", "moist.species=qv,qc,qr,qi,qt"]
    expect("fis_adapt", fis + ad, "fine_input_stream = 2 with the adaptive time step")
    expect("fis_ferrier", fis + fer, "fine_input_stream = 2 with the Ferrier-Aligo microphysics")
    expect("fis_ocean", fis + ["phys.sf_ocean_physics=1"], "fine_input_stream = 2 with the ocean mixed layer")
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
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
