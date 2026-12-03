#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Compares the outputs of driver_sms.f90 and driver_sms.cpp (float64 streams, run_test.sh) bit for bit, per
output array; NaNs compare equal by their bits. usage: compare.py NX NY NZ WRF.bin CPP.bin"""
import sys

import numpy as np

nx, ny, nz = (int(x) for x in sys.argv[1:4])
a = np.fromfile(sys.argv[4], dtype="<f8").view("<u8")
b = np.fromfile(sys.argv[5], dtype="<f8").view("<u8")
m3, m2 = nx * nz * ny, nx * ny
names = [("nlflux", nx * (nz + 1) * ny), ("gamu", m2), ("gamv", m2), ("pblh", m2), ("kpbl", m2), ("elmin", m3),
         ("dlk", m3), ("bn2", m3), ("xkmh", m3), ("xkmv", m3), ("xkhh", m3), ("xkhv", m3), ("xkmv_meso", m3),
         ("tke_rhs", m3), ("l_diss", m3), ("ru_tendf", (nx + 1) * nz * ny), ("rv_tendf", nx * nz * (ny + 1)),
         ("rw_tendf", nx * (nz + 1) * ny), ("t_tendf", m3), ("tke_tendf", m3), ("qv_tendf", m3), ("qc_tendf", m3),
         ("qi_tendf", m3), ("hfx", m2)]
need = sum(n for _, n in names)
if a.size != need or b.size != need:
    sys.exit(f"FAIL: sizes {a.size} / {b.size}, expected {need}")
off, bad = 0, 0
for name, n in names:
    x, y = a[off:off + n], b[off:off + n]
    d = np.nonzero(x != y)[0]
    xs = x.view("<f8")
    nonzero = int(np.count_nonzero(xs))
    if d.size:
        bad += 1
        k = d[0]
        print(f"FAIL {name}: {d.size} of {n} differ (nonzero {nonzero}), first #{k}: WRF {xs[k]!r} CPPWRF {y.view('<f8')[k]!r}")
    else:
        print(f"ok   {name}: {n} values identical (nonzero {nonzero})")
    off += n
print("RESULT", "FAIL" if bad else "PASS")
sys.exit(1 if bad else 0)
