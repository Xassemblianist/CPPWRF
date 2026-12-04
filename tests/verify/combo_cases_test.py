#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The verified-combination gate (data/verified_combos.txt, src/io/verified_combos.cpp) accepts every model run of
the suite, and agrees with tools/verified_combos.py:
- every suite run of every build (tools/verified_combos.py --legs: the cases' configurations and --set lists, the
  resumed leg of each restarted case, the decomposed leg of each layout_restart case, the restart checks; a drop-in
  case by its DROPIN_LIKE suite case) through the model's own reading (cppwrf --check-combination --list: each
  domain's configuration as parse_nest_specs builds it, the features) is verified;
- runs no suite case makes are refused (Kessler with the P1 physics, Pleim-Xiu in FP32, a resumed Kessler run,
  Morrison decomposed in FP32, a HIP build), and the model's verdict equals the Python one on each leg with one
  selector changed.

  combo_cases_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; no data needed: no run is made)"""
import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "tools"))
import verified_combos as vc  # noqa: E402


def check(binary, work, legs, name):
    """The model's verdicts of legs [(build, config, sets)]: [(verified, text)]."""
    path = os.path.join(work, name + ".tsv")
    with open(path, "w") as f:
        for b, cfg, sets in legs:
            f.write("\t".join([b, cfg] + list(sets)) + "\n")
    env = dict(os.environ)
    env.setdefault("CPPWRF_WRF_RUNS", os.path.expanduser("~/wrf_real480"))
    env.setdefault("CPPWRF_WRF_REF", os.path.expanduser("~/wrf_ref480"))
    r = subprocess.run([binary, "--check-combination", "--list", path], cwd=REPO, env=env, capture_output=True,
                       text=True)
    lines = [ln for ln in r.stdout.splitlines() if ln.split(" ", 1)[0].isdigit()]
    if len(lines) != len(legs):
        raise SystemExit(f"FAIL: {len(legs)} runs, {len(lines)} verdicts (exit {r.returncode}): {r.stderr[-2000:]}")
    return [(ln.split(" ", 1)[1].startswith("verified"), ln) for ln in lines]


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
               ("cpu_sp", p4, ["phys.sf_surface_physics=7", "phys.sf_sfclay_physics=7", "phys.bl_pbl_physics=7"]),
               ("cuda_dp", "configs/wrf_quarter_ss.ini", [vc._RST]),        # Kessler resumed
               ("cpu_sp", p4, ["run.tiles=2x2", "phys.mp_physics=10"]),     # no FP32 decomposed Morrison case
               ("hip_dp", p1, [])]                                          # no suite case on an AMD GPU
    for (ok, text), run in zip(check(binary, work, refused, "refused"), refused):
        if ok:
            bad.append(f"accepted {run}: {text}")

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
        expect.append(vc.combination_verdict(rows, b, frozenset(vc.run_features(c)), vc.domain_tuples(c)) is None)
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

    for b in bad:
        print("FAIL:", b)
    print("combo_cases:", "FAIL" if bad else "PASS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
