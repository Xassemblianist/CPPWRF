#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""compare.py WRF.bin CPP.bin --cols N --nz K [--fp32]: the GSL drag's outputs bit for bit (NaN equals only NaN, -0
differs from +0); exit 1 on any difference."""
import argparse
import sys
import numpy as np

N3 = ["rublten", "rvblten", "rthblten", "dtaux3d_ls", "dtauy3d_ls", "dtaux3d_bl", "dtauy3d_bl", "dtaux3d_ss",
      "dtauy3d_ss", "dtaux3d_fd", "dtauy3d_fd"]
N2 = ["dusfcg_ls", "dvsfcg_ls", "dusfcg_bl", "dvsfcg_bl", "dusfcg_ss", "dvsfcg_ss", "dusfcg_fd", "dvsfcg_fd"]
p = argparse.ArgumentParser()
p.add_argument("fortran")
p.add_argument("cpp")
p.add_argument("--cols", type=int, required=True)
p.add_argument("--nz", type=int, required=True)
p.add_argument("--fp32", action="store_true")
a = p.parse_args()
dt, it = ("<f4", "<u4") if a.fp32 else ("<f8", "<u8")
f = np.fromfile(a.fortran, dtype=dt)
c = np.fromfile(a.cpp, dtype=dt)
n3 = a.cols * a.nz
if f.size != c.size or f.size != len(N3) * n3 + len(N2) * a.cols:
    print(f"ERROR: sizes {f.size} / {c.size}, expected {len(N3) * n3 + len(N2) * a.cols}")
    sys.exit(1)
ok, lo = True, 0
for name in N3 + N2:
    hi = lo + (n3 if name in N3 else a.cols)
    x, y = f[lo:hi], c[lo:hi]
    lo = hi
    diff = x.view(it) != y.view(it)
    nd = int(diff.sum())
    mx = float(np.nanmax(np.abs(x[diff] - y[diff]))) if nd else 0.0
    nonzero = int((x != 0).sum())
    print(f"{name:<11} nonzero {nonzero:>8}  differing {nd:>8}  max|d| {mx:.3e}  {'PASS' if nd == 0 else 'FAIL'}")
    ok = ok and nd == 0
print("GSL drag column test", "PASSED" if ok else "FAILED")
sys.exit(0 if ok else 1)
