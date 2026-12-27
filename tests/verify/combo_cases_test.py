#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The verified-combination gate (data/verified_combos.txt, src/io/verified_combos.cpp) accepts every model run of
the suite, and agrees with tools/verified_combos.py:
- every suite run of every build (tools/verified_combos.py --legs: the cases' configurations and --set lists, the
  resumed leg of each restarted case, the decomposed leg of each layout_restart case, the restart checks; a drop-in
  case by its DROPIN_LIKE suite case) through the model's own reading (cppwrf --check-combination --list: each
  domain's configuration as parse_nest_specs builds it, the features) is verified;
- runs no suite case makes are refused (Kessler with the P1 physics, Goddard in FP32, a resumed Kessler run,
  Morrison decomposed in FP32, a HIP build, BEP with BouLac resumed, N3 as tiles one-way, with smooth_option 1 or with a
  third domain), by the model and by the Python rule, and the model's verdict equals the Python one on each leg with one
  selector changed.
The FP32 builds' option values (data/verified_options.txt, src/io/verified_options.cpp, tools/verified_options.py):
- every suite run of every build passes the model's check (cppwrf --check-combination --options --list; the FP64
  builds have no rule), except a run with cppwrf.allow_unverified: refused for exactly tools/verified_options.py's
  values, each of a key DATA_ACTIVE / DATA_INERT does not credit to the case;
- the model's verdict equals the Python one on each FP32 run with option values changed (on d01, and on a nest's
  [d0N] entries), value by value and domain by domain;
- option values no FP32 case runs are refused for an FP32 build and not looked at for an FP64 one;
  $CPPWRF_OPTION_RULE_AS makes this build apply an FP32 build's rule;
- mutants of the table ($CPPWRF_VERIFIED_OPTIONS_FILE): without a row, the suite run that needs it is refused; a
  malformed table stops the model.

  combo_cases_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; no data needed: no run is made)"""
import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "tools"))
import verified_combos as vc  # noqa: E402
import verified_options as vo  # noqa: E402


def check(binary, work, legs, name, options=False, env_add=None):
    """The model's verdicts of legs [(build, config, sets)]: [(verified, text)]; options: of their option values."""
    path = os.path.join(work, name + ".tsv")
    with open(path, "w") as f:
        for b, cfg, sets in legs:
            f.write("\t".join([b, cfg] + list(sets)) + "\n")
    env = dict(os.environ)
    env.setdefault("CPPWRF_WRF_RUNS", os.path.expanduser("~/wrf_real480"))
    env.setdefault("CPPWRF_WRF_REF", os.path.expanduser("~/wrf_ref480"))
    env.update(env_add or {})
    r = subprocess.run([binary, "--check-combination"] + (["--options"] if options else []) + ["--list", path],
                       cwd=REPO, env=env, capture_output=True, text=True)
    lines = [ln for ln in r.stdout.splitlines() if ln.split(" ", 1)[0].isdigit()]
    if len(lines) != len(legs):
        raise SystemExit(f"FAIL: {len(legs)} runs, {len(lines)} verdicts (exit {r.returncode}): {r.stderr[-2000:]}")
    return [(ln.split(" ", 1)[1].startswith("verified"), ln) for ln in lines]


def _cfg(cfg, sets):
    return vc.configuration(cfg, [s.replace("${CPPWRF_SCRATCH:-/nonexistent}", "/nonexistent") for s in sets])


def _tokens(text):
    """The model's list line "N not verified: <build> options: k=v@1,2 ..." as {(key, value, (domains))}."""
    if ": " not in text.split(" options", 1)[-1]:
        return set()
    out = set()
    for tok in text.split(" options: ", 1)[1].split():
        kv, _, ds = tok.rpartition("@")
        k, _, v = kv.partition("=")
        out.add((k, v, tuple(int(d) for d in ds.split(","))))
    return out


def suite_option_failures(verdicts, legs, table):
    """Check 5 on the model's verdicts [(verified, text)] of the suite legs [(build, case, config, sets, _)]: every run
    passes the option check, except a run with cppwrf.allow_unverified (it runs its reference's unproven values): that
    one is refused, for exactly the values tools/verified_options.py names, each a value the run does not prove
    (unproven_by_data: DATA_ACTIVE / DATA_INERT / acts). Returns (failures, the number of allow_unverified runs)."""
    bad, allowed = [], 0
    for (ok, text), (b, name, cfg, sets, _r) in zip(verdicts, legs):
        c = _cfg(cfg, sets)
        if b in vo.BUILDS and vo.canon(c.get("cppwrf.allow_unverified", "0")) == 1.0 and not vo.held_by_tier(c):
            allowed += 1
            want = {(k, v, tuple(ds)) for k, v, ds in vo.option_misses(table, b, vo.domain_configs(c))}
            if ok or not want or _tokens(text) != want:
                bad.append(f"options: {name} ({b}) with cppwrf.allow_unverified: {text} / {sorted(want)}")
            doms = vo.domain_configs(c)
            for k, _, _ in want:
                if not vo.unproven_by_data(k, name, doms, table[0]):
                    bad.append(f"options: {name} ({b}) runs {k} with cppwrf.allow_unverified, a key its data prove")
            continue
        if not ok:
            bad.append(f"options: {name} ({b}): {text}")
    return bad, allowed


def option_checks(binary, work, legs, runs):
    """The FP32 builds' option values (the module's text); returns the failures."""
    bad = []
    table = vo.load_table()
    keys, rows = table

    # 5. every suite run of every build passes the model's option check (suite_option_failures)
    fails, allowed = suite_option_failures(check(binary, work, runs, "options", options=True), legs, table)
    bad += fails
    print(f"{len(runs)} suite runs' options checked ({allowed} with cppwrf.allow_unverified)")

    # 6. the model's verdict is the Python one, each FP32 run with option values changed: a value an FP64 case runs
    # and no FP32 case does, a value of the build's own rows, a default, on d01 and (a nested run) in [d02]
    # the values no FP32 case runs: tools/verified_options.py --unproven's, and two that act in every run (none of
    # the builds may be left without one)
    un = vo.unproven()
    un = {b: un[b] + [("dyn.smdiv", "0.2", None), ("dyn.emdiv", "0.02", None)] for b in vo.BUILDS}
    fp32 = [(b, cfg, sets) for b, cfg, sets in runs if b in vo.BUILDS]
    mutated, seen = [], set()
    for n, (b, cfg, sets) in enumerate(fp32):
        c = _cfg(cfg, sets)
        nested = vc._int(c.get("domains.max_dom", 1), "domains.max_dom") > 1
        k1, v1, _ = un[b][n % len(un[b])]
        own = [r for r in rows if r[0] == b]
        _, k2, v2, _ = own[(7 * n) % len(own)]
        k3 = sorted(k for k, (_, d) in keys.items() if d is not None)[(11 * n) % sum(d is not None for _, d in keys.values())]

        def val(k, v):
            return {"*": "12345.5", "-*": "-12345.5"}.get(v, None) or vo.text(v)

        def where(k, dom):  # the [d02] entry of a key (parse_nest_specs map_key), or the run's
            sec, _, name = k.partition(".")
            if not dom or sec not in ("phys", "time", "fdda", "dyn"):
                return k
            return f"d02.{name}" if sec == "dyn" else f"d02.{sec}_{name}"
        adds = [f"{where(k1, nested and n % 2 == 0)}={val(k1, v1)}", f"{where(k2, nested and n % 3 == 0)}={val(k2, v2)}",
                f"{k3}={vo.text(keys[k3][1])}"]
        if nested:
            adds.append(f"d02.smooth_option={n % 3}")
        m = (b, cfg, tuple(sets) + tuple(adds))
        if m not in seen:
            seen.add(m)
            mutated.append(m)
    got = check(binary, work, mutated, "options_mutated", options=True)
    refused = 0
    for (b, cfg, sets), (ok, text) in zip(mutated, got):
        if " error: " in text:  # the configuration itself refused first (parse_nest_specs): not compared
            continue
        want = {(k, v, tuple(ds)) for k, v, ds in vo.option_misses(table, b, vo.domain_configs(_cfg(cfg, sets)))}
        refused += bool(want)
        if ok != (not want) or _tokens(text) != want:
            bad.append(f"options: model and tools/verified_options.py disagree on {(b, cfg, sets[-4:])}: {text} / {sorted(want)}")
            if len(bad) > 20:
                break
    print(f"{len(mutated)} changed FP32 runs' options compared ({refused} refused)")
    if refused < len(mutated) // 3:
        bad.append(f"options: only {refused} of {len(mutated)} changed runs refused (the changes are no test)")

    # 7. one run: an FP32 build refuses a value no FP32 case runs and names it; an FP64 build is not checked, unless
    # $CPPWRF_OPTION_RULE_AS names an FP32 build
    p4 = "configs/real_p4_r8.ini"

    def one(build, sets, env_add=None):
        cmd = [binary, "--check-combination", "--build", build, p4]
        for s in sets:
            cmd += ["--set", s]
        r = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, env=dict(os.environ, **(env_add or {})))
        return r.returncode, r.stdout + r.stderr
    for build, sets, env_add, status, want in (
            ("cpu_sp", [], None, 0, "options verified: cpu_sp options"),
            ("cpu_sp", ["dyn.smdiv=0.2"], None, 1, "options not verified: cpu_sp options: dyn.smdiv = 0.2 (the cpu_sp "
                                               "cases run 0.1 (the default))"),
            ("cuda_sp_id", ["phys.cldovrlp=2", "phys.sst_skin=1"], None, 0, "options verified: cuda_sp_id options"),
            ("cuda_sp_id", ["dyn.smdiv=0.2", "dyn.emdiv=0.02"], None, 1, "dyn.emdiv = 0.02 (the cuda_sp_id cases run 0.01 (the default)); dyn.smdiv = "),
            ("cuda_fast", ["dyn.smdiv=0.2"], None, 1, "options not verified: cuda_fast options: dyn.smdiv = 0.2"),
            ("cpu_dp", ["dyn.smdiv=0.2"], None, 0, "options not checked: cpu_dp options"),
            ("cuda_dp", ["dyn.smdiv=0.2"], None, 0, "options not checked: cuda_dp options"),
            ("cpu_dp", ["dyn.smdiv=0.2"], {"CPPWRF_OPTION_RULE_AS": "cpu_sp"}, 1, "options not verified: cpu_sp options: dyn.smdiv = 0.2"),
            ("cpu_dp", [], {"CPPWRF_OPTION_RULE_AS": "cpu_sp"}, 0, "options verified: cpu_sp options"),
            ("cpu_dp", [], {"CPPWRF_OPTION_RULE_AS": "cpu_dp"}, None, "CPPWRF_OPTION_RULE_AS=cpu_dp is not an FP32 build")):
        rc, out = one(build, sets, env_add)
        if (status is not None and rc != status) or (status is None and rc == 0) or want not in out:
            bad.append(f"options: {build} {sets} {env_add}: exit {rc}, expected {status} and {want!r}: {out[-600:]}")

    # an ensemble: each member is checked (member 2's value refused, member 1 verified)
    ens = os.path.join(work, "ensemble.ini")
    with open(os.path.join(REPO, p4)) as f, open(ens, "w") as g:
        g.write(f.read() + "\n[ensemble]\nmembers = 2\nmode = sequential\nmember2 = dyn.smdiv=0.2\n")
    r = subprocess.run([binary, "--check-combination", "--build", "cpu_sp", ens], cwd=REPO, capture_output=True,
                       text=True)
    out = r.stdout + r.stderr
    if (r.returncode != 1 or "member 1: options verified: cpu_sp options" not in out or
            "member 2: options not verified: cpu_sp options: dyn.smdiv = 0.2" not in out):
        bad.append(f"options: the ensemble's members: exit {r.returncode}: {out[-600:]}")

    # 8. mutants of the table ($CPPWRF_VERIFIED_OPTIONS_FILE): without a row, the first FP32 suite run that needs
    # it is refused with that key; with the table as it is, accepted; a malformed table stops the model
    with open(vo.TABLE, encoding="utf-8") as f:
        lines = f.read().splitlines(keepends=True)
    mut = os.path.join(work, "options_mutant.txt")
    with open(mut, "w") as f:
        f.writelines(lines)
    for (ok, text), (b, cfg, sets) in zip(check(binary, work, fp32[:50], "options_file", options=True,
                                                env_add={"CPPWRF_VERIFIED_OPTIONS_FILE": mut}), fp32):
        if not ok:
            bad.append(f"options: the table by $CPPWRF_VERIFIED_OPTIONS_FILE refuses {(b, cfg)}: {text}")
    row_lines = [i for i, ln in enumerate(lines) if ln.split()[:1] and ln.split()[0] in ("cpu_sp", "cuda_sp_id")]
    killed = 0
    for i in row_lines[::max(1, len(row_lines) // 24)]:
        b, k, v, _ = lines[i].split()
        need = next(((bb, cfg, sets) for bb, cfg, sets in fp32 if bb == b and any(
            vo.proven_value(kk, vv, keys) == (v if v in ("*", "-*") else vo.canon(v))
            for d in vo.domain_configs(_cfg(cfg, sets)) for kk, vv in d.items() if kk == k)), None)
        if need is None:
            bad.append(f"options: no {b} suite run has the row {k} {v}")
            continue
        with open(mut, "w") as f:
            f.writelines(lines[:i] + lines[i + 1:])
        (ok, text), = check(binary, work, [need], "options_killed", options=True,
                            env_add={"CPPWRF_VERIFIED_OPTIONS_FILE": mut})
        if ok or k not in {t[0] for t in _tokens(text)}:
            bad.append(f"options: the table without the row {b} {k} {v} still accepts {need[:2]}: {text}")
        else:
            killed += 1
    print(f"{killed} table mutants refused")
    with open(mut, "w") as f:
        f.write("cpu_sp phys.sst_skin 1\n")
    r = subprocess.run([binary, "--check-combination", "--build", "cpu_sp", p4], cwd=REPO, capture_output=True, text=True,
                       env=dict(os.environ, CPPWRF_VERIFIED_OPTIONS_FILE=mut))
    if r.returncode == 0 or "a row is key <key> <class> <default>, nodefault <build> <key> - or <build> <key> <value> <case>" not in r.stderr:
        bad.append(f"options: a malformed table is not refused: {r.stdout}{r.stderr}")
    return bad


def main():
    if len(sys.argv) != 3:
        sys.stderr.write(__doc__)
        return 2
    binary, work = os.path.abspath(sys.argv[1]), sys.argv[2]
    os.makedirs(work, exist_ok=True)
    bad = []

    # 1. every suite run of every build is verified
    legs, missing = vc.suite_legs()
    if missing:
        bad.append("drop-in cases without DROPIN_LIKE: " + ", ".join(missing))
    runs = [(b, cfg, sets) for b, _, cfg, sets, _ in legs]
    for (ok, text), (b, name, *_r) in zip(check(binary, work, runs, "suite"), legs):
        if not ok:
            bad.append(f"{name} ({b}): {text}")
    print(f"{len(runs)} suite runs checked")

    # 2. runs no suite case makes are refused
    p1, p4 = "configs/real_p1_r8.ini", "configs/real_p4_r8.ini"
    refused = [("cpu_dp", p1, ["phys.mp_physics=1"]),                      # never run together
               ("cpu_sp", p4, ["phys.mp_physics=7"]),                      # Goddard: no FP32 case
               ("cuda_dp", "configs/wrf_quarter_ss.ini", [vc._RST]),        # Kessler resumed
               ("cpu_sp", p4, ["run.tiles=2x2", "phys.mp_physics=10"]),     # no FP32 decomposed Morrison case
               ("hip_dp", p1, []),                                          # no suite case on an AMD GPU
               # BEP with BouLac resumed: BEP and BouLac each ran restarted, the pair did not (rule 4)
               ("cpu_dp", "configs/real_bp4_r8.ini", ["phys.bl_pbl_physics=8", vc._RST]),
               # a decomposed nest in another layout than the decomposed nest cases' (rule 5): one-way, smooth_option
               # 1, a nest of a nest (N3 itself as tiles is a suite run, verified above)
               ("cpu_dp", "configs/real_n3_steps.ini", ["run.tiles=2x2", "domains.feedback=0"]),
               ("cpu_dp", "configs/real_n3_steps.ini", ["run.tiles=2x2", "domains.smooth_option=1"]),
               ("cpu_sp", "configs/real_n3_steps.ini", ["run.tiles=2x2", "time.dt=20", "d02.dt=6.666666666666667",
                                                  "domains.max_dom=3", "d03.parent_id=2", "d03.i_parent_start=10",
                                                  "d03.j_parent_start=10", "d03.parent_grid_ratio=3",
                                                  "d03.parent_time_step_ratio=3", "d03.wrfinput=/nonexistent"])]
    for (ok, text), run in zip(check(binary, work, refused, "refused"), refused):
        if ok:
            bad.append(f"accepted {run}: {text}")
        if run[1] == "configs/real_bp4_r8.ini" and "urban=2 with pbl=8 has not run with feature restart" not in text:
            bad.append(f"{run}: no urban / pbl pair reason: {text}")
        if "run.tiles=2x2" in run[2] and "real_n3" in run[1] and "has not run decomposed" not in text:
            bad.append(f"{run}: no nest layout reason: {text}")
        c = _cfg(run[1], run[2])
        if vc.combination_verdict(vc.load_table(), run[0], frozenset(vc.run_features(c)), vc.domain_tuples(c),
                                  vc.nest_layout(c)) is None:
            bad.append(f"tools/verified_combos.py accepts {run}")

    # 3. the model's verdict is the Python one, each leg with one selector changed (the first domain's)
    rows = vc.load_table()
    mutated, expect, seen = [], [], set()
    values = {k: sorted({t[i] for r in rows for t in r[2]}) for i, (_, k) in enumerate(vc.SELECTORS)}
    for n, (b, cfg, sets) in enumerate(runs):
        i = n % len(vc.SELECTORS)
        key = vc.SELECTORS[i][1]
        cur = vc.domain_tuples(vc.configuration(cfg, sets))[0][i]
        alt = values[key][(values[key].index(cur) + 1 + n // len(vc.SELECTORS)) % len(values[key])]
        m = (b, cfg, tuple(sets) + (f"phys.{key}={alt}",))
        if m in seen:
            continue
        seen.add(m)
        c = vc.configuration(cfg, [s.replace("${CPPWRF_SCRATCH:-/nonexistent}", "/nonexistent") for s in m[2]])
        mutated.append(m)
        expect.append(vc.combination_verdict(rows, b, frozenset(vc.run_features(c)), vc.domain_tuples(c),
                                             vc.nest_layout(c)) is None)
    got = check(binary, work, mutated, "mutated")
    # (a change the model refuses for its own reason first, e.g. a nested Shin-Hong PBL: "N error: ...", not compared)
    differ = [(m, t) for m, e, (ok, t) in zip(mutated, expect, got) if ok != e and " error: " not in t]
    for m, t in differ[:20]:
        bad.append(f"model and tools/verified_combos.py disagree on {m}: {t}")
    print(f"{len(mutated)} changed runs compared ({sum(expect)} verified)")

    # 4. the table's parser and $CPPWRF_VERIFIED_COMBOS_EXTRA (rows added for a test): a malformed row stops the model;
    # a row of P1's physics with Kessler makes that run verified
    for text, want in (("cpu_dp - 1.0.1.1.2.0.0.0.0.0\n", "a row is <build> <features> <domains> <case>"),
                       ("cpu_dp nested 1.0.1.1.2.0.0.0.0.0 x\n", "unknown feature 'nested'"),
                       ("cpu_dp - 1.0.1.1.2.0.0.0.0 x\n", "a domain has 10 selectors"),
                       ("cpu_dp - 1.0.1.1.2.0.0.0.0.0 extra_row\n", None)):
        extra = os.path.join(work, "extra.txt")
        with open(extra, "w") as f:
            f.write(text)
        r = subprocess.run([binary, "--check-combination", "--build", "cpu_dp", p1, "--set", "phys.mp_physics=1"],
                           cwd=REPO, capture_output=True, text=True,
                           env=dict(os.environ, CPPWRF_VERIFIED_COMBOS_EXTRA=extra))
        if want is None and (r.returncode != 0 or not r.stdout.startswith("verified")):
            bad.append(f"CPPWRF_VERIFIED_COMBOS_EXTRA row not used: {r.stdout}{r.stderr}")
        if want is not None and (r.returncode == 0 or want not in r.stderr):
            bad.append(f"malformed row {text.strip()!r} not refused with {want!r}: {r.stdout}{r.stderr}")

    bad += option_checks(binary, work, legs, runs)

    for b in bad:
        print("FAIL:", b)
    print("combo_cases:", "FAIL" if bad else "PASS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
