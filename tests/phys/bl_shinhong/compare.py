#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""compare.py WRF.bin CPP.bin --cols N --nz K [--fp32]: the Shin-Hong outputs (float32 with --fp32) at tolerance 0
(tests/phys/colcmp.py: NaN equals only NaN, -0 differs from +0)."""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import colcmp  # noqa: E402

V3 = ["rublten", "rvblten", "rthblten", "rqvblten", "rqcblten", "rqiblten", "exch_h", "exch_m", "tke_pbl", "el_pbl"]
V2 = ["pblh", "wstar", "delta", "kpbl", "u10", "v10"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("wrf")
    ap.add_argument("cpp")
    ap.add_argument("--cols", type=int, required=True)
    ap.add_argument("--nz", type=int, required=True)
    ap.add_argument("--fp32", action="store_true")
    a = ap.parse_args()
    n3, n2 = a.cols * a.nz, a.cols
    total = len(V3) * n3 + len(V2) * n2
    dt = "<f4" if a.fp32 else "<f8"
    f = colcmp.read_exact(a.wrf, dt, total)
    c = colcmp.read_exact(a.cpp, dt, total)
    ok, off = True, 0
    for names, m in ((V3, n3), (V2, n2)):
        for nm in names:
            x, y = f[off:off + m], c[off:off + m]
            good = colcmp.same(nm, x, y)
            if not good:
                bad = np.flatnonzero(~((x == y) | (np.isnan(x) & np.isnan(y))))
                print(f"  first differing values: {[(int(i), float(x[i]), float(y[i])) for i in bad[:5]]}"
                      f" (column {int(bad[0] % a.cols)}, level {int(bad[0] // a.cols) + 1})" if m == n3 else
                      f"  first differing columns: {[(int(i), float(x[i]), float(y[i])) for i in bad[:5]]}")
            ok = ok and good
            off += m
    pblflg_cols = int((f[len(V3) * n3 + 3 * n2:len(V3) * n3 + 4 * n2] > 1).sum())
    print(f"columns with kpbl > 1: {pblflg_cols} of {a.cols}")
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
