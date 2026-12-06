#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""UTYPE_URB of a two-way nest is fed back to its parent (Registry UTYPE_URB2D u=(copy_fcni)), also in a run resumed
from wrfrst files with feedback switched from 0 to 1.

A fresh two-way run hides a missing feedback of UTYPE_URB: the parent's second urban_var_init (start_domain after the
first feedback) recomputes it from the fed-back IVGTYP. A resumed run has no such call, so the parent's UTYPE_URB stays
its own until the feedback copies the nest's. Here (N3s inputs with SF_URBAN_PHYSICS = 1, the single-layer UCM on both
domains) the nest's land use is made urban (LU_INDEX = IVGTYP = ISURBAN) at the r x r points of a few coarse cells in
the nest's interior where the parent's is land and not urban; the run with feedback = 0 writes wrfrst files at 1 (and 2) min
(the parent's UTYPE_URB there is 0, the nest's centre points are not), and the run resumed from them with feedback = 1
writes wrfrst files at 2 and 3 min, in which the parent's IVGTYP and UTYPE_URB at those cells must be the nest's
centre point's (without the feedback UTYPE_URB stayed 0 while IVGTYP became urban: urban_point read the tables at
utype - 1 = -1).

  nest_urban_feedback_test.py CPPWRF_BINARY WORK_DIR   (from the repository root; exit 77 without
                                                       ${CPPWRF_WRF_RUNS}/run_N3s_r8/wrfinput_d01 or without NetCDF)
"""
import os
import shutil
import subprocess
import sys


def main():
    binary, work = sys.argv[1], sys.argv[2]
    data = os.path.join(os.environ.get("CPPWRF_WRF_RUNS", ""), "run_N3s_r8")
    if not os.path.isfile(os.path.join(data, "wrfinput_d01")):
        print(f"skip: no {data}/wrfinput_d01")
        return 77
    import netCDF4
    import numpy as np
    shutil.rmtree(work, ignore_errors=True)
    inp = os.path.join(work, "inputs")
    os.makedirs(inp)
    for f in os.listdir(data):  # the run directory's files as links, the two wrfinput files as copies (edited)
        if f.startswith("wrfinput_d0"):
            shutil.copyfile(os.path.join(data, f), os.path.join(inp, f))
        elif not f.startswith(("wrfout", "wrfrst")):
            os.symlink(os.path.join(data, f), os.path.join(inp, f))
    with netCDF4.Dataset(os.path.join(inp, "wrfinput_d01"), "a") as p, \
            netCDF4.Dataset(os.path.join(inp, "wrfinput_d02"), "a") as n:
        ip, jp, r = int(n.I_PARENT_START) - 1, int(n.J_PARENT_START) - 1, int(n.PARENT_GRID_RATIO)
        isurban = int(n.ISURBAN)
        ny, nx = n["LU_INDEX"].shape[1:]
        cy, cx = ny // r, nx // r
        plu = np.rint(np.asarray(p["LU_INDEX"][0])).astype(int)
        pland = np.asarray(p["LANDMASK"][0]) == 1
        nland = np.asarray(n["LANDMASK"][0]) == 1
        cells = []
        for cj in range(5, cy - 5, 3):
            for ci in range(5, cx - 5, 3):
                pj, pi = jp + cj, ip + ci
                block = nland[cj * r:(cj + 1) * r, ci * r:(ci + 1) * r]
                if pland[pj, pi] and plu[pj, pi] not in (isurban, int(p.ISWATER), int(p.ISICE)) and block.all():
                    cells.append((cj, ci))
        cells = cells[:6]
        if len(cells) < 3:
            print(f"FAIL setup: only {len(cells)} coarse land cells to make urban in the nest")
            return 1
        for name in ("LU_INDEX", "IVGTYP"):
            a = np.asarray(n[name][0]).copy()
            for cj, ci in cells:
                a[cj * r:(cj + 1) * r, ci * r:(ci + 1) * r] = isurban
            n[name][0] = a
        for f in (p, n):
            f.SF_URBAN_PHYSICS = np.int32(1)
    print("urban nest cells (coarse j, i in the nest):", cells)

    def run(name, sets):
        d = os.path.join(work, name)
        os.makedirs(d)
        cmd = [binary, "configs/real_n3_steps.ini", "--set", f"output.dir={d}", "--set", f"real.dir={inp}",
               "--set", f"phys.table_dir={data}", "--set", "phys.sf_urban_physics=1", "--set", "output.format=wrfout",
               "--set", "output.diag_interval=1000", "--set", "restart.interval=60",
               "--set", "cppwrf.allow_unverified=true"]
        for s in sets:
            cmd += ["--set", s]
        res = subprocess.run(cmd, capture_output=True, text=True)
        out = res.stdout + res.stderr
        if "require NetCDF" in out or "requires NetCDF" in out:
            print("skip: no NetCDF in this build")
            sys.exit(77)
        if res.returncode != 0:
            print(f"FAIL {name}: exit {res.returncode}: {out.strip().splitlines()[-3:]}")
            sys.exit(1)
        return d

    # each domain writes into its own directory (<output.dir>/d01, <output.dir>/d02), and a nested run resumes from the
    # wrfrst_d0N files beside run.restart_file's wrfrst_d01 (nest_driver): both 1 min files linked into one directory,
    # as wrf_suite's restart variants stage them. The first run goes on to 2 min, so the seed is not its last step.
    a = run("feedback0", ["run.run_time=120", "domains.feedback=0"])
    rst = os.path.join(work, "rst")
    os.makedirs(rst)
    for dom in ("d01", "d02"):
        f = os.path.join(a, dom, f"wrfrst_{dom}_2026-10-12_00:01:00")
        if not os.path.isfile(f):
            print(f"FAIL feedback0: no {f}")
            return 1
        os.symlink(f, os.path.join(rst, os.path.basename(f)))
    b = run("resumed_feedback1", ["run.run_time=180", "domains.feedback=1",
                                  f"run.restart_file={rst}/wrfrst_d01_2026-10-12_00:01:00"])
    fails = 0

    def fields(d, dom, t):
        with netCDF4.Dataset(os.path.join(d, dom, f"wrfrst_{dom}_2026-10-12_00:0{t}:00")) as f:
            return (np.asarray(f["UTYPE_URB"][0]).astype(int), np.rint(np.asarray(f["IVGTYP"][0])).astype(int))

    def check(what, ok, detail):
        nonlocal fails
        print(f"{'ok  ' if ok else 'FAIL'} {what}: {detail}")
        fails += not ok

    pu, _ = fields(a, "d01", 1)
    nu, _ = fields(a, "d02", 1)
    check("feedback 0 at 1 min: the parent's UTYPE_URB is 0 and the nest's centre points' are not",
          all(pu[jp + cj, ip + ci] == 0 and nu[cj * r + r // 2, ci * r + r // 2] > 0 for cj, ci in cells),
          [(int(pu[jp + cj, ip + ci]), int(nu[cj * r + r // 2, ci * r + r // 2])) for cj, ci in cells])
    for t in (2, 3):
        pu, pv = fields(b, "d01", t)
        nu, nv = fields(b, "d02", t)
        got = [(int(pv[jp + cj, ip + ci]), int(pu[jp + cj, ip + ci])) for cj, ci in cells]
        want = [(int(nv[cj * r + r // 2, ci * r + r // 2]), int(nu[cj * r + r // 2, ci * r + r // 2])) for cj, ci in cells]
        check(f"resumed with feedback 1, {t} min: the parent's (IVGTYP, UTYPE_URB) are the nest centre's", got == want,
              f"{got}" + ("" if got == want else f", want {want}"))
    print("PASS" if fails == 0 else f"{fails} FAILED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
