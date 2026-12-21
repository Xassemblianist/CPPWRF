#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The FP32 builds' gate of option values (data/verified_options.txt, src/io/verified_options.cpp) in whole runs, on
P4 (configs/real_p4_r8.ini, ${CPPWRF_WRF_RUNS}/run_P4_r8/steps, one minute, wrfout / wrfrst files written):
 - P4 as it is, and with an option at its default written out (phys.cldovrlp = 2) or at a value an FP32 case runs
   (phys.do_radar_ref = 1: NWP1 FP32): the run ends, its files carry no option mark;
 - P4's inputs with a wrfinput_d01 without the HYPSOMETRIC_OPT attribute (hypsometric_opt 1, also with
   dyn.hypsometric_opt = 2 set; on a table without the build's hypsometric_opt 1 rows while it has them, and accepted
   with the shipped table then) and a namelist.input with convtrans_avglen_m = 10: refused as values read from the
   input files;
 - P4 with a value no FP32 case runs (dyn.smdiv = 0.2; dyn.smdiv = 0.2 and dyn.emdiv = 0.02 together): the
   run stops at start-up, before any file, naming each option, its value, what the build's cases run and
   cppwrf.allow_unverified; with cppwrf.allow_unverified = true it runs, warns, and every wrfout / wrfrst file carries
   option=<build>:<key>=<value>:unverified in CPPWRF_UNVERIFIED_OPTIONS;
 - a specific refusal still comes first (BEP with BouLac in FP32: "supported in FP64 only");
 - an [ensemble] of two members, one with dyn.smdiv = 0.2: refused naming the member; allowed, only that member's
   files carry the mark;
 - $CPPWRF_VERIFIED_OPTIONS_FILE (a test hook that replaces the table): a warning naming it, every file marked
   verified_options_file; a mutant table without P4's phys.radt row refuses P4.
AUD2 rows: km_opt 2 with diff_opt 0, icloud 3 with Kessler, tmn_update 1 with lagday 1 in the ideal quarter-SS
(no column physics) and a negative k_zfac_t with grid nudging stop at start-up.
An FP32 build applies the rule of its own build. An FP64 build has no such rule: P4 with dyn.smdiv = 0.2 runs
there without a mark; the test then repeats the rows above with CPPWRF_OPTION_RULE_AS=cpu_sp (a test hook: the FP64
build applies cpu_sp's rule), so that the CPU FP64 ctest job covers the gate's whole path.

  option_guard_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                ${CPPWRF_WRF_RUNS}/run_P4_r8/steps/wrfinput_d01, without NetCDF or
                                                without python3-netCDF4)
"""
import os
import shutil
import subprocess
import sys

P4 = "configs/real_p4_r8.ini"
MARK = "CPPWRF_UNVERIFIED_OPTIONS"


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_P4_r8", "steps")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    try:
        import netCDF4
    except ImportError:
        print("skip: no python3 netCDF4")
        return 77
    os.makedirs(work, exist_ok=True)
    version = subprocess.run([binary, "--version"], capture_output=True, text=True).stdout.split()
    build = version[version.index("build") + 1] if "build" in version else ""
    fp32 = "float32" in version
    # the build whose rule runs, and the hook that makes an FP64 build apply it
    rule = build if fp32 else "cpu_sp"
    hook = {} if fp32 else {"CPPWRF_OPTION_RULE_AS": rule}
    fails = 0

    def run(name, sets, message, ini=P4, allow=False, env=None):
        """message: the run must stop with every text of it (a str or a list); None: it must end with exit 0.
        Returns (output directory, log)."""
        nonlocal fails
        d = os.path.join(work, name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        cmd = [binary, ini, "--set", f"output.dir={d}", "--set", f"real.dir={data}", "--set", "run.run_time=60",
               "--set", "output.diag_interval=1000", "--set", "output.format=wrfout", "--set", "restart.interval=60"]
        if allow:
            cmd += ["--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, capture_output=True, text=True, env=dict(os.environ, **(hook if env is None else env)))
        out = r.stdout + r.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        msgs = [message] if isinstance(message, str) else message
        ok = (r.returncode != 0 and all(m in out for m in msgs)) if msgs else r.returncode == 0
        tail = out.strip().splitlines()[-1:] if out.strip() else []
        print(f"{'ok  ' if ok else 'FAIL'} {name}: exit {r.returncode} {[t[-400:] for t in tail]}")
        fails += not ok
        return d, out

    def marks(d):
        """{file: its CPPWRF_UNVERIFIED_OPTIONS ("" without the attribute)} of the wrfout / wrfrst files below d"""
        res = {}
        for root, _, names in os.walk(d):
            for n in sorted(names):
                if n.startswith(("wrfout_d01", "wrfrst_d01")):
                    with netCDF4.Dataset(os.path.join(root, n)) as nc:
                        res[os.path.relpath(os.path.join(root, n), d)] = str(nc.getncattr(MARK)) if MARK in nc.ncattrs() else ""
        return res

    def check(name, ok, what):
        nonlocal fails
        print(f"{'ok  ' if ok else 'FAIL'} {name}: {what}")
        fails += not ok

    def files_ok(m):
        return any(f.startswith("wrfout_") for f in m) and any(f.startswith("wrfrst_") for f in m)

    refusal = f"this FP32 run sets option values that no suite case of the {rule} build compares with WRF real*4"
    how = ["cppwrf.allow_unverified = true", "&cppwrf allow_unverified = .true. /", "data/verified_options.txt"]

    # accepted: the case as it is, a default written out, a value an FP32 case runs
    for name, sets in (("p4", []), ("default_written", ["phys.cldovrlp=2", "dyn.diff_6th_opt=0", "phys.usemonalb=false"]),
                       ("proven_value", ["phys.do_radar_ref=1"])):
        d, out = run(name, sets, None)
        m = marks(d)
        check(f"{name} files", files_ok(m) and not any("option=" in v for v in m.values()) and refusal not in out,
              f"{len(m)} files, marks {sorted(set(m.values()))}")

    # refused: a value no FP32 case runs; nothing is written
    d, out = run("smdiv_refused", ["dyn.smdiv=0.2"],
                 [refusal, f"dyn.smdiv = 0.2 (the {rule} cases run 0.1 (the default))"] + how)
    check("smdiv_refused files", not marks(d), f"files {sorted(marks(d))}")
    d, out = run("two_options_refused", ["dyn.smdiv=0.2", "dyn.emdiv=0.02"],
                 [refusal, "dyn.smdiv = 0.2 (", "dyn.emdiv = 0.02 ("] + how)
    check("two_options_refused files", not marks(d), f"files {sorted(marks(d))}")
    # a default no FP32 case runs where it acts (a nodefault row: khdif 0 with constant K, km_opt 1), and a value the
    # model takes from namelist.input without a configuration key (convtrans_avglen_m), checked as if set
    d, out = run("khdif0_refused", ["dyn.km_opt=1"], [refusal, "dyn.khdif = 0 ("] + how)
    check("khdif0_refused files", not marks(d), f"files {sorted(marks(d))}")
    nl = os.path.join(work, "namelist_convtrans.input")
    with open(nl, "w") as f:
        f.write("&physics\n convtrans_avglen_m = 10,\n/\n")
    d, out = run("namelist_convtrans_refused", [f"output.wrf_namelist={nl}"],
                 [refusal, "values read from the input files", "phys.convtrans_avglen_m = 10 ("])
    check("namelist_convtrans_refused files", not marks(d), f"files {sorted(marks(d))}")
    # a wrfinput without the HYPSOMETRIC_OPT attribute runs hypsometric_opt 1 (input_wrf), whatever the configuration
    # sets: checked as 1 also when the configuration writes out the default 2 (REV181 H3)
    nohyp = os.path.join(work, "inputs_no_hypsometric")
    shutil.rmtree(nohyp, ignore_errors=True)
    os.makedirs(nohyp)
    for n in os.listdir(data):
        if n != "wrfinput_d01":
            os.symlink(os.path.join(data, n), os.path.join(nohyp, n))
    shutil.copyfile(os.path.join(data, "wrfinput_d01"), os.path.join(nohyp, "wrfinput_d01"))
    with netCDF4.Dataset(os.path.join(nohyp, "wrfinput_d01"), "a") as nc:
        if "HYPSOMETRIC_OPT" in nc.ncattrs():
            nc.delncattr("HYPSOMETRIC_OPT")
    # (hypsometric_opt 1 has FP32 cases since FP32 parity 1 (OPC): while the build's rows prove it, the check runs on a
    # table without those rows through $CPPWRF_VERIFIED_OPTIONS_FILE, so that the value read from the input is refused)
    lookup = (rule, "cuda_sp_id") if rule == "cuda_fast" else (rule,)
    with open(os.path.join("data", "verified_options.txt"), encoding="utf-8") as f:
        lines = f.read().splitlines(keepends=True)
    hyp1 = [[b, "dyn.hypsometric_opt", "1"] for b in lookup]
    hyp_env = None
    if any(ln.split()[:3] in hyp1 for ln in lines):
        hyp_table = os.path.join(work, "table_no_hypsometric1.txt")
        with open(hyp_table, "w") as f:
            f.writelines(ln for ln in lines if ln.split()[:3] not in hyp1)
        hyp_env = dict(hook, CPPWRF_VERIFIED_OPTIONS_FILE=hyp_table)
    for name, sets in (("hypsometric_attr_missing", []), ("hypsometric_attr_missing_set2", ["dyn.hypsometric_opt=2"])):
        d, out = run(name, [f"real.dir={nohyp}"] + sets,
                     [refusal, "values read from the input files", "dyn.hypsometric_opt = 1 ("], env=hyp_env)
        check(f"{name} files", not marks(d), f"files {sorted(marks(d))}")
    # ... and with the shipped table: accepted exactly when the build's rows prove hypsometric_opt 1
    if hyp_env:
        d, out = run("hypsometric_attr_missing_proven", [f"real.dir={nohyp}"], None)
        check("hypsometric_attr_missing_proven files", files_ok(marks(d)) and refusal not in out,
              f"files {sorted(marks(d))}")
    # ... and run with the switch: a warning, every file marked with each value
    d, out = run("smdiv_allowed", ["dyn.smdiv=0.2"], None, allow=True)
    m = marks(d)
    check("smdiv_allowed files", files_ok(m) and all(f"option={rule}:dyn.smdiv=0.2:unverified" in v for v in m.values())
          and "run because cppwrf.allow_unverified = true is set" in out and "dyn.smdiv = 0.2" in out,
          f"{len(m)} files, marks {sorted(set(m.values()))}")
    d, out = run("two_options_allowed", ["dyn.smdiv=0.2", "dyn.emdiv=0.02"], None, allow=True)
    m = marks(d)
    check("two_options_allowed files", files_ok(m) and
          all(f"option={rule}:dyn.smdiv=0.2:unverified" in v and f"option={rule}:dyn.emdiv=" in v
              for v in m.values()), f"{len(m)} files, marks {sorted(set(m.values()))}")

    # a specific refusal of the FP32 build comes before the gate's
    if fp32:
        run("bep_boulac_first", ["phys.sf_urban_physics=2", "phys.bl_pbl_physics=8"],
            "supported in FP64 only (no real*4 reference)")

    # an ensemble: the member with the value is named; allowed, its files alone carry the mark
    ens = os.path.join(work, "ensemble.ini")
    with open(P4) as f, open(ens, "w") as g:
        g.write(f.read() + "\n[ensemble]\nmembers = 2\nmode = sequential\nmember2 = dyn.smdiv=0.2\n")
    run("ensemble_refused", [], ["ensemble member 2: " + refusal, "dyn.smdiv = 0.2"], ini=ens)
    d, out = run("ensemble_allowed", [], None, ini=ens, allow=True)
    m1, m2 = marks(os.path.join(d, "member1")), marks(os.path.join(d, "member2"))
    check("ensemble_allowed files", m1 and m2 and not any("option=" in v for v in m1.values()) and
          all(f"option={rule}:dyn.smdiv=0.2:unverified" in v for v in m2.values()),
          f"member1 {sorted(set(m1.values()))}, member2 {sorted(set(m2.values()))}")

    # an FP64 build without the hook has no rule: the value runs, unmarked
    if not fp32:
        d, out = run("fp64_no_rule", ["dyn.smdiv=0.2"], None, env={})
        m = marks(d)
        check("fp64_no_rule files", files_ok(m) and not any(m.values()) and refusal not in out,
              f"{len(m)} files, marks {sorted(set(m.values()))}")
        run("hook_not_fp32", [], "CPPWRF_OPTION_RULE_AS=cuda_dp is not an FP32 build", env={"CPPWRF_OPTION_RULE_AS": "cuda_dp"})

    # $CPPWRF_VERIFIED_OPTIONS_FILE: the table as it is -> the run ends, warned and marked; a mutant without the
    # build's phys.radt row -> P4 (radt = 1) is refused
    with open(os.path.join("data", "verified_options.txt"), encoding="utf-8") as f:
        lines = f.read().splitlines(keepends=True)
    table = os.path.join(work, "table.txt")
    with open(table, "w") as f:
        f.writelines(lines)
    d, out = run("table_file", [], None, env=dict(hook, CPPWRF_VERIFIED_OPTIONS_FILE=table))
    m = marks(d)
    check("table_file files", files_ok(m) and "CPPWRF_VERIFIED_OPTIONS_FILE=" + table in out and
          all("verified_options_file" in v for v in m.values()), f"{len(m)} files, marks {sorted(set(m.values()))}")
    lookup = (rule, "cuda_sp_id") if rule == "cuda_fast" else (rule,)
    mutant = [ln for ln in lines if ln.split()[:2] not in [[b, "phys.radt"] for b in lookup]]
    check("table mutant", len(mutant) < len(lines), f"{len(lines) - len(mutant)} phys.radt rows of {lookup} removed")
    with open(table, "w") as f:
        f.writelines(mutant)
    run("table_mutant_refused", [], [refusal, "phys.radt = "], env=dict(hook, CPPWRF_VERIFIED_OPTIONS_FILE=table))

    # AUD2: model refusals of configurations wrf.exe stops on or CPPWRF cannot run as WRF does (any build; the
    # combination gate only warns with allow_unverified): km_opt 2 without diffusion, icloud 3 with Kessler,
    # tmn_update 1 with lagday 1 (also without column physics: the ideal quarter-SS), a negative k_zfac_t
    run("aud2_km2_nodiff", ["dyn.km_opt=2", "dyn.diff_opt=0"], "dyn.km_opt = 2 with diff_opt = 0", allow=True)
    run("aud2_icloud3_kessler", ["phys.mp_physics=1", "phys.icloud=3"], "QICE array for icloud = 3", allow=True)
    run("aud2_tmn_lagday_ideal", ["phys.tmn_update=1", "phys.lagday=1"], "requires lagday=150",
        ini="configs/wrf_quarter_ss.ini", allow=True)
    run("aud2_kzfac_negative", ["fdda.grid_fdda=1", "fdda.if_zfac_t=1", "fdda.k_zfac_t=-1"],
        "fdda.k_zfac_t = -1 (negative) with if_zfac_t = 1", allow=True)
    print("option_guard:", "FAIL" if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
