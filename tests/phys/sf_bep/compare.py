#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""compare.py INPUT WRF.bin CPP.bin [--r4] [--bem]: the BEP column outputs (driver_bep.f90 order; --bem: the BEP+BEM
outputs, driver_bem.f90 order), tolerance 0: every value identical bit for bit (NaN equals only NaN, -0 differs from
+0); an empty or truncated output fails."""
import struct
import sys

import numpy as np


def main():
    r4 = "--r4" in sys.argv
    bem = "--bem" in sys.argv
    inp, fa_, fb_ = [a for a in sys.argv[1:] if a not in ("--r4", "--bem")]
    npts, nz, nstep = struct.unpack("<3i", open(inp, "rb").read(12))
    fields = [(n, nz) for n in ("a_u", "a_v", "a_t", "a_e", "b_u", "b_v", "b_t", "b_e", "b_q", "dlg", "dl_u")]
    fields += [("sf", nz + 1), ("vl", nz), ("rl_up", 1), ("rs_abs", 1), ("emiss", 1), ("grdflx", 1)]
    if bem:
        fields += [(n, 1) for n in ("sf_ac", "lf_ac", "cm_ac", "sfvent", "lfvent", "ep_pv")]
        fields += [("trb", 360), ("tw1", 5400), ("tw2", 5400), ("tgb", 20), ("tlev", 270), ("qlev", 270),
                   ("tw1lev", 540), ("tw2lev", 540), ("tglev", 300), ("tflev", 5100), ("sfwin1", 540),
                   ("sfwin2", 540), ("sfw1", 540), ("sfw2", 540), ("sfr", 36), ("sfg", 2), ("t_pv", 36),
                   ("dgr", 36), ("dg", 2), ("lfr", 36), ("lfg", 2)]
    else:
        fields += [("trb", 360), ("tw1", 360), ("tw2", 360), ("tgb", 20), ("sfw1", 36), ("sfw2", 36),
                   ("sfr", 36), ("sfg", 2)]
    per = sum(n for _, n in fields) * npts
    ut, ft = ("<u4", "<f4") if r4 else ("<u8", "<f8")
    a = np.fromfile(fa_, dtype=ut)
    b = np.fromfile(fb_, dtype=ut)
    if a.size == 0 or a.size != b.size or a.size != per * nstep:
        print(f"FAIL: sizes {a.size} / {b.size} (expected {per * nstep})")
        return 1
    fa, fb = a.view(ft), b.view(ft)
    same = (a == b) | (np.isnan(fa) & np.isnan(fb))
    if same.all():
        print(f"PASS: {nstep} steps x {npts} points, {per} values per step, bit-identical")
        return 0
    bad = 0
    for s in range(nstep):
        off = s * per
        for name, n in fields:
            m = n * npts
            sl = slice(off, off + m)
            d = ~same[sl]
            if d.any():
                idx = np.argwhere(d)[:, 0]
                p, k = idx % npts, idx // npts
                diff = np.abs(fa[sl][idx] - fb[sl][idx])
                print(f"  step {s + 1} {name:7s} {idx.size:5d} differ, first point {p[0]} k {k[0]}: "
                      f"{fa[sl][idx[0]]!r} vs {fb[sl][idx[0]]!r}, max |d| {np.nanmax(diff):.3e}")
                bad += idx.size
            off += m
    print(f"FAIL: {bad} values differ")
    return 1


if __name__ == "__main__":
    sys.exit(main())
