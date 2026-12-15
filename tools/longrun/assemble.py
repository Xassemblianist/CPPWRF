#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""assemble.py OUT BASE DIR... [--check REF]... [--check-frames N] [--precision 4|8] [--same-vars-as WRFOUT]
                  [--domains N] [--expect-run S] [--expect-segment S] [--expect-history S] [--expect-restart S]
                  [--src SHA] [--stage-a] [--require-preload] [--replace] [--upto K]

A long WRF reference made in parts (tools/gcp/wrf_ref_run.py run.segment + run.parts, one CI job per group of
parts; tools/longrun/README.md), assembled as the reference directory OUT: BASE's inputs and tables, the jobs'
namelist.input (the whole run's, as wrf_ref_run.py leaves it),
one history file per domain wrfout_dNN_<start> with every frame of the run, and the wrfrst files of all parts.
DIR...: the jobs' run directories (any order), each with the longrun_manifest.json wrf_ref_run.py writes only when
all of its parts succeeded. OUT is written only when every check passes: it is built in a new temporary directory
beside it and renamed at the end; an existing OUT is refused (--replace: replaced, at the end only). OUT gets a
contents.json (the sha256 of each file: tools/longrun/make_data_tar.py checks the data tar against it).

The schedule comes from the jobs' namelist.input (start, run_seconds, history_interval_s, restart_interval) and the
manifests' segment S; N = run_seconds / S parts. Every check prints a line; any FAIL exits 1:
  MANIFEST  each DIR's manifest: its output files and namelist.input exist with the recorded sha256, the DIR holds
            no other history or wrfrst file and none of a domain above N; segment, start, run_seconds, wrf.exe,
            LD_PRELOAD libraries, tools commit, namelist and BASE's inputs (sha256 of every file but outputs and
            records) the same in every job; --expect-*: run_seconds, segment, history_interval_s and restart
            interval (s) those given; --src: the tools commit that one; --stage-a: BASE as its contents.json and the
            jobs' wrf.exe, commit and LD_PRELOAD library (sha256) those of BASE's stage_a.json; --require-preload: an
            LD_PRELOAD library; the part ranges cover 0..N-1 exactly once; a job starting at part A > 0
            started from the wrfrst files (sha256) that the job ending at part A - 1 wrote (the chain);
  PARTS     exactly N history files per domain; part k's frames exactly t_k (k = 0) or t_k + h .. t_(k+1) + h (the
            overlap; the last part: .. the end) every h; SIMULATION_START_DATE the run's start and XTIME the minutes
            since it in every frame; the same non-empty set of model fields in every part;
  OVERLAP   the N - 1 overlap frames t_(k+1) + h of part k (straight WRF) byte-identical in every variable to part
            k + 1's (WRF resumed from part k's wrfrst files);
  STEP      the merged frames exactly the start .. end every h;
  RST       the wrfrst files exactly those at every restart_interval of the run (after the start), per domain, each
            with its one frame at its name's time (Times, XTIME) and the run's SIMULATION_START_DATE; one found in
            several jobs byte-identical; --precision P: floating variables present and every one P bytes;
  CHECK     --check REF (an uninterrupted WRF run of the configuration from the start, e.g. a shorter one): REF's
            domain one of the run's, its frames exactly the run's first ones in order (--check-frames N: N of them),
            the same model fields as the merged file, and every REF frame byte-identical to the merged file's;
            every --check used exactly once;
  VARS      --same-vars-as WRFOUT: the merged file's model fields exactly WRFOUT's, with the same dimensions and
            types (e.g. real*4's against real*8's); its domain one of the run's.
--upto K (the early check after the first dispatches, K < N - 1): only parts 0..K, which must be there exactly once,
and the run up to part K's end t_(K+1) + h (its overlap frame kept): the wrfrst files up to t_(K+1), K overlap
frames, the merged frames start .. t_(K+1) + h, and --check compares REF's frames within that span (REF may be longer:
its first frames; --check-frames still counts all of REF's). OUT is still written, but it is no reference.
Global attributes are not compared (a resumed part's START_DATE and a shorter run's END_DATE differ by design)."""
import argparse
import datetime
import filecmp
import json
import os
import re
import shutil
import sys
import tempfile

import netCDF4
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lrcommon import contents, input_hashes, sha256, verify  # noqa: E402

OUTPUTS = re.compile(r"(wrfout|wrfrst|auxhist\d+)_d\d\d_.*|rsl\..*|.*\.log|.*\.exe|met_em.*|longrun_manifest\.json"
                     r"|contents\.json")
CLOCK = ("Times", "XTIME")
FMT = "%Y-%m-%d_%H:%M:%S"


def nl_int(nl, key, default=None):
    m = re.search(rf"^\s*{key}\s*=\s*(\d+)", nl, re.M | re.I)
    if m is None and default is None:
        raise SystemExit(f"assemble.py: BASE's namelist.input sets no {key}")
    return int(m.group(1)) if m else default


def times(ds):
    return [bytes(np.asarray(t)).decode() for t in ds["Times"][:]]


def frame_vars(ds):
    return [v for v in ds.variables if ds[v].dimensions[:1] == ("Time",)]


def fields(ds):
    return {v for v in frame_vars(ds) if v not in CLOCK}


def schema(ds):
    """{model field: (dimensions after Time, sizes, dtype)}."""
    return {v: (ds[v].dimensions[1:], ds[v].shape[1:], str(ds[v].dtype)) for v in fields(ds)}


def same_frame(a, ia, b, ib, names):
    bad = []
    for v in names:
        if v not in b.variables:
            bad.append(f"{v} (missing)")
            continue
        x, y = np.asarray(a[v][ia]), np.asarray(b[v][ib])
        if x.dtype != y.dtype or x.shape != y.shape or x.tobytes() != y.tobytes():
            bad.append(v)
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("base")
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--check", action="append", default=[])
    ap.add_argument("--check-frames", type=int)
    ap.add_argument("--precision", type=int, choices=(4, 8))
    ap.add_argument("--same-vars-as")
    ap.add_argument("--domains", type=int, default=1)
    for k in ("run", "segment", "history", "restart"):
        ap.add_argument(f"--expect-{k}", type=int)
    ap.add_argument("--src")
    ap.add_argument("--stage-a", action="store_true")
    ap.add_argument("--require-preload", action="store_true")
    ap.add_argument("--replace", action="store_true")
    ap.add_argument("--upto", type=int)
    a = ap.parse_args(argv)
    fails = 0
    out = os.path.realpath(a.out)
    if os.path.lexists(out) and not a.replace:
        print(f"ASSEMBLE FAILED: {a.out} exists (--replace to replace it)", flush=True)
        return 1

    def say(ok, line):
        nonlocal fails
        fails += not ok
        print(("" if ok else "FAIL ") + line, flush=True)
        return ok

    if a.domains < 1:
        say(False, f"--domains {a.domains}")
        return 1
    # --- MANIFEST ---
    base_inputs = input_hashes(a.base)
    jobs = []
    for d in a.dirs:
        p = os.path.join(d, "longrun_manifest.json")
        if not say(os.path.isfile(p), f"MANIFEST {d}: " + ("present" if os.path.isfile(p)
                                                          else "missing (the job did not finish all its parts)")):
            continue
        with open(p) as f:
            m = json.load(f)
        found = {f for f in os.listdir(d)
                 if re.match(r"(wrfout|wrfrst)_d\d\d_", f) and not os.path.islink(os.path.join(d, f))}
        bad = sorted(found ^ set(m["outputs"]))
        bad += [f for f in sorted(found & set(m["outputs"])) if sha256(os.path.join(d, f)) != m["outputs"][f]]
        bad += [f for f in sorted(found) if int(re.match(r"\w+?_d(\d\d)_", f).group(1)) > a.domains]
        nlp = os.path.join(d, "namelist.input")
        bad += [] if os.path.isfile(nlp) and sha256(nlp) == m.get("namelist") else ["namelist.input"]
        say(not bad, f"MANIFEST {d}: parts {m['parts'][0]}-{m['parts'][1]}, {len(found)} output files "
            + ("match" if not bad else f"DIFFER (missing, extra or changed: {' '.join(bad[:8])})"))
        jobs.append((m["parts"][0], m["parts"][1], d, m))
    if fails or not jobs:
        print("ASSEMBLE FAILED (manifests)", flush=True)
        return 1
    jobs.sort()
    with open(os.path.join(jobs[0][2], "namelist.input")) as f:
        nl = f.read()
    t0 = datetime.datetime(*(nl_int(nl, f"start_{k}", 0 if k in ("minute", "second") else None)
                             for k in ("year", "month", "day", "hour", "minute", "second")))
    total, hist = nl_int(nl, "run_seconds"), nl_int(nl, "history_interval_s")
    ri = nl_int(nl, "restart_interval") * 60

    def at(s):
        return (t0 + datetime.timedelta(seconds=s)).strftime(FMT)

    def sched(s0, s1):
        return [at(s) for s in range(s0, s1 + 1, hist)]

    seg = jobs[0][3]["segment"]
    n = total // seg if seg > 0 and total % seg == 0 else 0
    say(n > 0, f"MANIFEST segment {seg} s, run {total} s: {n} parts")
    # --upto K (the early check): parts 0..K only (K < the last part), the last one's overlap frame kept
    m_parts = n if a.upto is None else a.upto + 1
    if a.upto is not None and not say(0 <= a.upto < n - 1, f"MANIFEST --upto {a.upto}: "
                                      + (f"parts 0-{a.upto} of 0-{n - 1}" if 0 <= a.upto < n - 1 else f"not within 0-{n - 2}")):
        print(f"ASSEMBLE FAILED ({fails})", flush=True)
        return 1
    end_s = total if a.upto is None else m_parts * seg + hist  # the last frame checked
    for key in ("segment", "start", "run_seconds", "wrf_exe", "preload", "src", "inputs", "namelist"):
        vals = {json.dumps(m[key], sort_keys=True) for _, _, _, m in jobs}
        say(len(vals) == 1, f"MANIFEST {key}: {'the same in every job' if len(vals) == 1 else 'DIFFERS between jobs'}")
    say(jobs[0][3]["start"] == [t0.year, t0.month, t0.day, t0.hour, t0.minute, t0.second]
        and jobs[0][3]["run_seconds"] == total, "MANIFEST start and run_seconds those of the jobs' namelist")
    same_in = jobs[0][3]["inputs"] == base_inputs
    say(same_in, "MANIFEST inputs (sha256) those of BASE"
        + ("" if same_in else f": DIFFER {sorted(set(base_inputs.items()) ^ set(jobs[0][3]['inputs'].items()))[:4]}"))
    m0 = jobs[0][3]
    for k, want, have in (("run", a.expect_run, total), ("segment", a.expect_segment, seg),
                          ("history", a.expect_history, hist), ("restart", a.expect_restart, ri)):
        if want is not None:
            say(want == have, f"MANIFEST {k} {have} s" + ("" if want == have else f", {want} s expected"))
    if a.src is not None:
        say(m0["src"] == a.src, f"MANIFEST tools commit {m0['src']}" + ("" if m0["src"] == a.src else f", not {a.src}"))
    if a.require_preload:
        say(bool(m0.get("preload")), f"MANIFEST LD_PRELOAD {sorted(m0.get('preload') or {}) or 'none'}")
    if a.stage_a:
        bad = verify(a.base)
        say(not bad, f"MANIFEST BASE {a.base} " + ("as its contents.json" if not bad else "; ".join(bad[:4])))
        sa_p = os.path.join(a.base, "stage_a.json")
        sa = json.load(open(sa_p)) if os.path.isfile(sa_p) else {}
        ok = sa.get("wrf_exe") == m0["wrf_exe"] and sa.get("src") == m0["src"]
        say(ok, "MANIFEST wrf.exe and tools commit those of stage A's record" + ("" if ok else f": {sa_p} {sa and {k: sa.get(k) for k in ('wrf_exe', 'src')}}"))
        ok = bool(sa.get("preload")) and sa.get("preload") in (m0.get("preload") or {}).values()
        say(ok, "MANIFEST LD_PRELOAD (sha256) stage A's" + ("" if ok else f": {sa.get('preload')} not in {m0.get('preload')}"))
    cover = [k for lo, hi, _, _ in jobs for k in range(lo, hi + 1)]
    say(cover == list(range(m_parts)), f"MANIFEST parts {cover} cover 0..{m_parts - 1} exactly once")
    say(not jobs[0][3]["seeds"] and jobs[0][0] == 0, "MANIFEST the first job starts the run (no seed)")
    for (lo0, hi0, d0, m0), (lo1, hi1, d1, m1) in zip(jobs, jobs[1:]):
        want = {f: m0["outputs"].get(f) for f in m1["seeds"]}
        ok = hi0 + 1 == lo1 and len(m1["seeds"]) == a.domains and all(
            f.endswith(at(lo1 * seg)) and want[f] == h for f, h in m1["seeds"].items())
        say(ok, f"MANIFEST chain: {d1} (from part {lo1}) started from the wrfrst files {d0} wrote"
            + ("" if ok else f": DOES NOT (seeds {m1['seeds']}, {d0} wrote {want})"))
    if fails:
        print(f"ASSEMBLE FAILED ({fails})", flush=True)
        return 1

    os.makedirs(os.path.dirname(out), exist_ok=True)
    part = tempfile.mkdtemp(prefix=f".{os.path.basename(out)}.assemble-", dir=os.path.dirname(out))
    for f in sorted(os.listdir(a.base)):  # the inputs and tables
        p = os.path.join(a.base, f)
        if os.path.isfile(p) and not OUTPUTS.fullmatch(f) and f != "namelist.input":
            shutil.copyfile(p, os.path.join(part, f))
    shutil.copyfile(os.path.join(jobs[0][2], "namelist.input"), os.path.join(part, "namelist.input"))

    # --- RST ---
    rst = {}
    for _, _, d, m in jobs:
        for f in sorted(m["outputs"]):
            if not f.startswith("wrfrst_"):
                continue
            p = os.path.join(d, f)
            if f in rst:
                same = filecmp.cmp(rst[f], p, False)
                say(same, f"RST {f} {rst[f]} {p} {'identical' if same else 'DIFFERS'}")
            else:
                rst[f] = p
    due = {f"wrfrst_d{dom:02d}_{at(s)}" for dom in range(1, a.domains + 1)
           for s in range(ri, (total if a.upto is None else m_parts * seg) + 1, ri)}
    say(set(rst) == due, f"RST {len(rst)} files, {len(due)} due" + (
        "" if set(rst) == due else f": missing {sorted(due - set(rst))[:4]} extra {sorted(set(rst) - due)[:4]}"))
    for f, p in sorted(rst.items()):
        tf = f[-19:]
        with netCDF4.Dataset(p) as ds:
            t = times(ds) if "Times" in ds.variables else []
            xt = [float(x) for x in ds["XTIME"][:]] if "XTIME" in ds.variables else None
            mins = (datetime.datetime.strptime(tf, FMT) - t0).total_seconds() / 60
            bad = ([] if t == [tf] else [f"Times {t}"]) + ([] if xt == [mins] else [f"XTIME {xt}, {mins:g} due"])
            bad += [] if getattr(ds, "SIMULATION_START_DATE", None) == at(0) else ["SIMULATION_START_DATE"]
            if a.precision:
                fl = [v for v in ds.variables if ds[v].dtype.kind == "f"]
                wrong = [v for v in fl if ds[v].dtype.itemsize != a.precision]
                bad += [] if fl and not wrong else [f"floating variables not all {a.precision}-byte: {wrong[:6] or 'none'}"]
        say(not bad, f"RST {f}: " + ("its time, origin" + (f", {a.precision}-byte" if a.precision else "")
                                     if not bad else "; ".join(bad)))
        shutil.copyfile(p, os.path.join(part, f))

    checks = list(a.check)
    for dom in range(1, a.domains + 1):
        # --- PARTS ---
        info = []
        for _, _, d, m in jobs:
            for f in sorted(m["outputs"]):
                if not f.startswith(f"wrfout_d{dom:02d}_"):
                    continue
                p = os.path.join(d, f)
                with netCDF4.Dataset(p) as ds:
                    ds.set_auto_maskandscale(False)
                    t = times(ds)
                    xt = list(np.asarray(ds["XTIME"][:], dtype=np.float64)) if "XTIME" in ds.variables else None
                    info.append((t[0] if t else "", p, t, xt, getattr(ds, "SIMULATION_START_DATE", None), fields(ds)))
        info.sort()
        mine = [r for r in checks if f"_d{dom:02d}_" in os.path.basename(r)]

        def skipped(why):
            for r in mine:
                checks.remove(r)
                say(False, f"CHECK d{dom:02d} {r}: not compared ({why})")
        if not say(len(info) == m_parts, f"PARTS d{dom:02d}: {len(info)} history files, {m_parts} parts"):
            skipped("the parts are incomplete")
            continue
        ok_parts = True
        for k, (_, p, t, xt, sim, flds) in enumerate(info):
            want = sched(0 if k == 0 else k * seg + hist, total if k == n - 1 else (k + 1) * seg + hist)
            secs = [(datetime.datetime.strptime(x, FMT) - t0).total_seconds() for x in t]
            bad = ([] if t == want else [f"frames {t[:1]}..{t[-1:]} ({len(t)}), due {want[0]}..{want[-1]} ({len(want)})"])
            bad += [] if sim == at(0) else [f"SIMULATION_START_DATE {sim}"]
            bad += [] if xt is not None and [x * 60 for x in xt] == secs else ["XTIME"]
            bad += [] if flds and flds == info[0][5] else [f"model fields ({len(flds)}) differ from part 0's"]
            ok_parts &= say(not bad, f"PARTS d{dom:02d} part {k} {os.path.basename(p)}: "
                            + ("as due" if not bad else "; ".join(bad)))
        if not ok_parts:
            skipped("the parts are not as due")
            continue
        # --- OVERLAP ---
        for k in range(m_parts - 1):
            p, t, q, u = info[k][1], info[k][2], info[k + 1][1], info[k + 1][2]
            x = at((k + 1) * seg + hist)
            with netCDF4.Dataset(p) as A, netCDF4.Dataset(q) as B:
                A.set_auto_maskandscale(False)
                B.set_auto_maskandscale(False)
                names = frame_vars(A)
                bad = same_frame(A, t.index(x), B, u.index(x), names)
            say(not bad, f"OVERLAP d{dom:02d} {x} {p} = {q}: "
                + (f"identical ({len(names)} variables)" if not bad else f"DIFFERS {' '.join(bad[:20])}"))
        # --- merge, STEP ---
        keep = [(p, t[:len(t) - (1 if k < m_parts - 1 else 0)]) for k, (_, p, t, _, _, _) in enumerate(info)]
        merged = [x for _, ts in keep for x in ts]
        say(merged == sched(0, end_s), f"STEP d{dom:02d} {len(merged)} frames {merged[0]} .. {merged[-1]} every {hist} s")
        main_f = os.path.join(part, f"wrfout_d{dom:02d}_{at(0)}")
        shutil.copyfile(keep[0][0], main_f)
        with netCDF4.Dataset(main_f, "a") as M:
            M.set_auto_maskandscale(False)
            n0 = len(keep[0][1])  # the first part's overlap frame is overwritten by the next part's
            for p, ts in keep[1:]:
                with netCDF4.Dataset(p) as B:
                    B.set_auto_maskandscale(False)
                    for v in B.variables:
                        if B[v].dimensions[:1] == ("Time",):
                            M[v][n0:n0 + len(ts)] = B[v][:len(ts)]
                n0 += len(ts)
            say(times(M) == merged, f"MERGED d{dom:02d} {len(merged)} frames")
            mf = fields(M)
        # --- CHECK, VARS ---
        for ref in [r for r in checks if f"_d{dom:02d}_" in os.path.basename(r)]:
            checks.remove(ref)
            with netCDF4.Dataset(ref) as R, netCDF4.Dataset(main_f) as M:
                R.set_auto_maskandscale(False)
                M.set_auto_maskandscale(False)
                rt, mt, names = times(R), times(M), frame_vars(R)
                if not say(len(rt) > 0 and (a.check_frames is None or len(rt) == a.check_frames),
                           f"CHECK d{dom:02d} {ref}: {len(rt)} frames"
                           + ("" if a.check_frames is None else f", {a.check_frames} due")):
                    continue
                # the early check (--upto): REF's frames within the parts so far (all of them when REF is shorter)
                nc = len(rt) if a.upto is None else min(len(rt), len(mt))
                if not say(rt[:nc] == mt[:nc], f"CHECK d{dom:02d} {ref}: frames "
                           + ("the run's first ones in order" if rt[:nc] == mt[:nc] else f"{rt[:3]}... NOT the run's first {nc}")):
                    continue
                say(fields(R) == mf, f"CHECK d{dom:02d} {ref}: model fields "
                    + ("the merged file's" if fields(R) == mf else f"DIFFER {sorted(fields(R) ^ mf)[:8]}"))
                ok_n = 0
                for j, x in enumerate(rt[:nc]):
                    if x not in mt:
                        say(False, f"CHECK d{dom:02d} {x}: not in the merged run")
                        continue
                    bad = same_frame(R, j, M, mt.index(x), names)
                    ok_n += not bad
                    if bad:
                        say(False, f"CHECK d{dom:02d} {x} {ref}: DIFFERS {' '.join(bad[:20])}")
                say(ok_n == nc, f"CHECK d{dom:02d} {ref}: {ok_n}/{nc} frames identical ({len(names)} variables)"
                    + ("" if nc == len(rt) else f", the first {nc} of its {len(rt)} (parts 0-{a.upto})"))
        if a.same_vars_as and f"_d{dom:02d}_" in os.path.basename(a.same_vars_as):
            with netCDF4.Dataset(a.same_vars_as) as O, netCDF4.Dataset(main_f) as M:
                of, ms = schema(O), schema(M)
            diff = sorted(v for v in set(of) | set(ms) if of.get(v) != ms.get(v))
            say(bool(ms) and not diff, f"VARS d{dom:02d}: {len(ms)} model fields "
                + (f"those of {a.same_vars_as} (names, dimensions, types)" if not diff
                   else f"DIFFER from {a.same_vars_as}: {diff[:8]}"))
            a.same_vars_as_used = True
    if a.same_vars_as and not getattr(a, "same_vars_as_used", False):
        say(False, f"VARS {a.same_vars_as}: no domain d01..d{a.domains:02d} of the run compared (not compared)")
    for ref in checks:
        say(False, f"CHECK {ref}: no domain d01..d{a.domains:02d} of the run in its name (not compared)")
    if fails:
        shutil.rmtree(part, ignore_errors=True)  # (its own new directory only)
        print(f"ASSEMBLE FAILED ({fails}): {a.out} not written", flush=True)
        return 1
    contents(part)
    if os.path.lexists(out):  # --replace
        old = tempfile.mkdtemp(prefix=f".{os.path.basename(out)}.old-", dir=os.path.dirname(out))
        os.rename(out, os.path.join(old, "x"))
        os.rename(part, out)
        shutil.rmtree(old)
    else:
        os.rename(part, out)
    print(f"ASSEMBLE OK {a.out}" + ("" if a.upto is None else f" (parts 0-{a.upto} of 0-{n - 1}: the early check)"), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
