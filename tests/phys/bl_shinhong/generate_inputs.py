#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Columns for the Shin-Hong column test: the YSU test's profiles and surface fields (tests/phys/bl_ysu, its regimes:
convective, stable, marine, neutral, edge cases; clouds, radiative cooling, sea-surface currents), plus the Shin-Hong
inputs: the grid size DX2D (250 m .. 30 km: the scale-aware functions over their range), the Coriolis parameter F,
CTOPO / CTOPO2 and the input TKE (tke_hv: 0, tiny and 0 .. 4 m2 s-2).
  generate_inputs.py --cols N --nz K --seed S --flags QC QI NONLOCAL SCU DISSIP --out FILE [--fp32]
The reals in float64, or with --fp32 in float32 (WRF real*4's REAL; the same values rounded to float)."""
import argparse
import os
import struct
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "bl_ysu"))
import generate_inputs as ysu  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cols", type=int, default=2500)
    ap.add_argument("--nz", type=int, default=44)
    ap.add_argument("--dt", type=float, default=60.0)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--flags", type=int, nargs=5, default=[1, 1, 1, 0, 0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--fp32", action="store_true")
    a = ap.parse_args()
    n, nz = a.cols, a.nz
    with tempfile.TemporaryDirectory(dir=os.path.dirname(os.path.abspath(a.out))) as d:
        tmp = os.path.join(d, "ysu.bin")
        ysu.generate_ysu_inputs(n, nz, a.dt, tmp, a.seed, 1, 1, 1)
        raw = open(tmp, "rb").read()
    off = 8 + 8 + 12
    cst = np.frombuffer(raw, dtype="<f8", count=10, offset=off)
    off += 80
    n3, n3w = n * nz, n * (nz + 1)
    arrs = []
    for m in (n3,) * 7 + (n3w,) + (n3,) * 3:  # u v t qv qc qi p p8w pi dz8w rthraten
        arrs.append(np.frombuffer(raw, dtype="<f8", count=m, offset=off))
        off += 8 * m
    s2 = []
    for _ in range(14):  # psfc znt ust psim psih xland hfx qfx wspd br u10 v10 uoce voce
        s2.append(np.frombuffer(raw, dtype="<f8", count=n, offset=off))
        off += 8 * n
    rng = np.random.default_rng(a.seed + 100)
    # the input TKE (wrapper's tke_hv): positive values, zeros and tiny ones (WRF clamps them to 0.0001 / 0.01)
    tke = rng.uniform(0.0, 4.0, n3)
    pick = rng.random(n3)
    tke[pick < 0.05] = 0.0
    tke[(pick >= 0.05) & (pick < 0.08)] = rng.uniform(0.0, 1e-4, int(((pick >= 0.05) & (pick < 0.08)).sum()))
    corf = rng.uniform(-1.4e-4, 1.4e-4, n)
    corf[rng.random(n) < 0.03] = 0.0
    dx = rng.choice(np.array([250., 500., 1000., 2000., 3000., 4000., 8000., 15000., 30000.]), n)
    ctopo = np.where(rng.random(n) < 0.7, 1.0, rng.uniform(0.3, 1.8, n))
    ctopo2 = np.where(rng.random(n) < 0.7, 1.0, rng.uniform(0.3, 1.8, n))
    ft = "<f4" if a.fp32 else "<f8"
    with open(a.out, "wb") as f:
        f.write(struct.pack("<ii", n, nz))
        f.write(np.asarray([a.dt], dtype=ft).tobytes())
        f.write(struct.pack("<5i", *a.flags))
        f.write(cst.astype(ft).tobytes())
        for x in arrs:
            f.write(x.astype(ft).tobytes())
        f.write(tke.astype(ft).tobytes())
        for x in s2 + [corf, dx, ctopo, ctopo2]:
            f.write(np.asarray(x, dtype="<f8").astype(ft).tobytes())


if __name__ == "__main__":
    main()
