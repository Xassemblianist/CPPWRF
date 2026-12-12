#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""assemble.py OUT BASE DIR... [--check REF_WRFOUT ...] [--domains N]

A long WRF reference made in parts (tools/gcp/wrf_ref_run.py run.segment + run.parts, one CI job per group of parts;
tools/longrun/README.md) assembled as the uninterrupted run's directory OUT: BASE's inputs, tables and namelist.input
(the reference's), one history file per domain wrfout_dNN_<first frame> with every frame of the run, and the wrfrst
files of all parts. DIR...: the parts' run directories (any order), each holding part history files
wrfout_dNN_* and wrfrst_dNN_* files.

Checks (each prints a line; exit 1 if any fails):
  OVERLAP  every frame of a part at or after the next part's first frame (the overlap that wrf_ref_run.py runs past
           a part's end, straight WRF) is byte-identical in every variable to the next part's frame at that time (WRF
           resumed from its own wrfrst files): the parts together are WRF's uninterrupted run;
  STEP     the merged frames are evenly spaced and strictly increasing;
  RST      a wrfrst file found in several directories is byte-identical in each;
  CHECK    (--check REF, a wrfout of an uninterrupted WRF run of the same configuration, e.g. a shorter one): every
           frame of REF is in the merged file and byte-identical in every variable REF has with a Time dimension.
Global attributes are not compared (a resumed part's START_DATE and a shorter run's END_DATE differ by design)."""
import argparse
import datetime
import filecmp
import glob
import os
import re
import shutil
import sys

import netCDF4
import numpy as np

OUTPUTS = re.compile(r"(wrfout|wrfrst|auxhist\d+)_d\d\d_.*|rsl\..*|.*\.log|.*\.exe|met_em.*")


def times(ds):
    return [bytes(np.asarray(t)).decode() for t in ds["Times"][:]]


def frame_vars(ds):
    return [v for v in ds.variables if ds[v].dimensions[:1] == ("Time",)]


def same_frame(a, ia, b, ib, names):
    """The variables of `names` that differ between frame ia of a and frame ib of b (or are missing in b)."""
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
    ap.add_argument("--domains", type=int, default=1)
    a = ap.parse_args(argv)
    fails = 0

    def say(ok, line):
        nonlocal fails
        fails += not ok
        print(("" if ok else "FAIL ") + line, flush=True)

    os.makedirs(a.out, exist_ok=True)
    for f in sorted(os.listdir(a.base)):  # the inputs, tables and the reference's namelist.input
        p = os.path.join(a.base, f)
        if os.path.isfile(p) and not OUTPUTS.fullmatch(f):
            shutil.copyfile(p, os.path.join(a.out, f))
    rst = {}
    for d in a.dirs:
        for p in sorted(glob.glob(os.path.join(d, "wrfrst_d??_*"))):
            if os.path.islink(p):
                continue
            n = os.path.basename(p)
            if n in rst:
                same = filecmp.cmp(rst[n], p, False)
                say(same, f"RST {n} {rst[n]} {p} {'identical' if same else 'DIFFERS'}")
            else:
                rst[n] = p
    for n, p in sorted(rst.items()):
        shutil.copyfile(p, os.path.join(a.out, n))
    print(f"RST {len(rst)} files", flush=True)
    for dom in range(1, a.domains + 1):
        parts = []
        for d in a.dirs:
            for p in glob.glob(os.path.join(d, f"wrfout_d{dom:02d}_*")):
                with netCDF4.Dataset(p) as ds:
                    t = times(ds)
                if t:
                    parts.append((t[0], p, t))
        parts.sort()
        if not parts:
            say(False, f"d{dom:02d}: no history files in {' '.join(a.dirs)}")
            continue
        firsts = [x[0] for x in parts]
        if len(set(firsts)) != len(firsts):
            say(False, f"d{dom:02d}: two part files start at the same time: {firsts}")
            continue
        keep = []  # (file, frames kept: those before the next part's first frame)
        for i, (t0, p, t) in enumerate(parts):
            nxt = parts[i + 1] if i + 1 < len(parts) else None
            n = sum(1 for x in t if nxt is None or x < nxt[0])
            keep.append((p, n, t[:n]))
            if nxt is None:
                continue
            over = [j for j, x in enumerate(t) if x >= nxt[0]]
            if not over:
                say(False, f"OVERLAP d{dom:02d} {os.path.basename(p)}: no frame at or after {nxt[0]} "
                    "(no overlap to check)")
                continue
            with netCDF4.Dataset(p) as A, netCDF4.Dataset(nxt[1]) as B:
                A.set_auto_maskandscale(False)
                B.set_auto_maskandscale(False)
                names = frame_vars(A)
                for j in over:
                    if t[j] not in nxt[2]:
                        say(False, f"OVERLAP d{dom:02d} {t[j]}: not in the next part {nxt[1]}")
                        continue
                    bad = same_frame(A, j, B, nxt[2].index(t[j]), names)
                    say(not bad, f"OVERLAP d{dom:02d} {t[j]} {p} = {nxt[1]}: "
                        + (f"identical ({len(names)} variables)" if not bad else f"DIFFERS {' '.join(bad[:20])}"))
        merged = [x for _, _, ts in keep for x in ts]
        st = [datetime.datetime.strptime(x, "%Y-%m-%d_%H:%M:%S") for x in merged]
        steps = {(b - c).total_seconds() for b, c in zip(st[1:], st)}
        say(len(steps) <= 1 and all(s > 0 for s in steps),
            f"STEP d{dom:02d} {len(merged)} frames {merged[0]} .. {merged[-1]}, spacing {sorted(steps)} s")
        main_f = os.path.join(a.out, f"wrfout_d{dom:02d}_{merged[0]}")
        shutil.copyfile(keep[0][0], main_f)
        with netCDF4.Dataset(main_f, "a") as M:
            M.set_auto_maskandscale(False)
            n0 = keep[0][1]  # the first part's overlap frames are overwritten by the next part's
            for p, n, _ in keep[1:]:
                with netCDF4.Dataset(p) as B:
                    B.set_auto_maskandscale(False)
                    for v in B.variables:
                        if B[v].dimensions[:1] == ("Time",):
                            M[v][n0:n0 + n] = B[v][:n]
                n0 += n
            got = len(M["Times"])
        if got != len(merged):  # (a record dimension cannot shrink: more overlap frames than later frames)
            say(False, f"MERGE d{dom:02d}: {got} frames written, {len(merged)} expected")
        print(f"MERGED d{dom:02d} {main_f} {len(merged)} frames", flush=True)
        for ref in a.check:
            if f"_d{dom:02d}_" not in os.path.basename(ref):
                continue
            with netCDF4.Dataset(ref) as R, netCDF4.Dataset(main_f) as M:
                R.set_auto_maskandscale(False)
                M.set_auto_maskandscale(False)
                rt, mt, names = times(R), times(M), frame_vars(R)
                ok_n = 0
                for j, x in enumerate(rt):
                    if x not in mt:
                        say(False, f"CHECK d{dom:02d} {x}: not in the merged run")
                        continue
                    bad = same_frame(R, j, M, mt.index(x), names)
                    ok_n += not bad
                    if bad:
                        say(False, f"CHECK d{dom:02d} {x} {ref}: DIFFERS {' '.join(bad[:20])}")
                say(ok_n == len(rt),
                    f"CHECK d{dom:02d} {ref}: {ok_n}/{len(rt)} frames identical ({len(names)} variables)")
    print(f"ASSEMBLE {'OK' if not fails else f'FAILED ({fails})'}", flush=True)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
