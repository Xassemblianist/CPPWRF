#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""generate_inputs.py OUT [--r4] [--seed N] [--bem]: the inputs of the BEP column test (driver_bep.f90 /
driver_bep.cpp) or, with --bem, of the BEP+BEM column test (driver_bem.f90 / driver_bem.cpp).

A row of NPTS points (urban classes 1..3, urban fractions 0 .. 1, a few non-urban points with FRC_URB2D = 0) with
NZ mesoscale levels, run NSTEP steps; each step has its own atmospheric column, radiation and sun position (night,
low sun, high sun, the sun in every quarter). Stream file, little endian, the reals as float64 (float32 with --r4):
  int32 npts, nz, nstep; real dt
  per point: int32 utype; real frc, tsoil1          (tsoil1: TLAYER0_URB(1) of urban_var_init)
  per step: real declin; per point: real swdown, glw, cosz, omg, dz8w(nz), u(nz), v(nz), th(nz), rho(nz), p(nz)
--bem (BEM_NSTEP steps): per point also real xlat, tlev0, qlev0, dg0 after tsoil1 (the initial indoor temperature
and humidity of every floor and the road water depth), and per step and point real swddir, swddif, rainbl after
omg and qv(nz) after p
"""
import argparse
import struct

import numpy as np

NPTS, NZ, NSTEP = 24, 24, 4
BEM_NSTEP = 6


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--r4", action="store_true")
    ap.add_argument("--seed", type=int, default=20261203)
    ap.add_argument("--bem", action="store_true")
    a = ap.parse_args()
    nstep = BEM_NSTEP if a.bem else NSTEP
    rng = np.random.RandomState(a.seed)
    rf = "<f4" if a.r4 else "<f8"
    with open(a.out, "wb") as f:
        def reals(*v):
            f.write(np.asarray(v, dtype=rf).tobytes())

        f.write(struct.pack("<3i", NPTS, NZ, nstep))
        reals(60.0)
        utype = rng.randint(1, 4, size=NPTS)
        frc = rng.uniform(0.05, 1.0, size=NPTS)
        frc[[3, 11]] = 0.0     # non-urban points
        frc[[5, 17]] = 1.0     # fully urban
        frc[7] = 0.995         # FRC_URB2D >= 0.99
        tsoil1 = rng.uniform(270.0, 305.0, size=NPTS)
        if a.bem:  # latitudes of both hemispheres, indoor air below, inside and above the A/C band, wet roads
            xlat = rng.uniform(-60.0, 60.0, size=NPTS)
            tlev0 = rng.uniform(290.0, 305.0, size=NPTS)
            tlev0[[2, 13]] = 298.0
            qlev0 = rng.uniform(0.001, 0.02, size=NPTS)
            dg0 = np.where(rng.uniform(size=NPTS) < 0.5, 0.0, rng.uniform(0.0, 1.2, size=NPTS))
        for p in range(NPTS):
            f.write(struct.pack("<i", int(utype[p])))
            reals(frc[p], tsoil1[p])
            if a.bem:
                reals(xlat[p], tlev0[p], qlev0[p], dg0[p])
        # dz8w: thin lowest layers (several levels inside the urban canopy) to thick ones
        base = np.concatenate([np.linspace(6.0, 40.0, 10), np.linspace(50.0, 400.0, NZ - 10)])
        for s in range(nstep):
            reals(rng.uniform(-0.40, 0.40))  # declination
            for p in range(NPTS):
                night = (p + s) % 6 == 0
                cosz = 0.0 if night else rng.uniform(0.02, 1.0)
                if p % 9 == 4:
                    cosz = 1.0         # the sun at the zenith (sin(zr) = 0)
                omg = rng.uniform(-np.pi, np.pi)
                swdown = 0.0 if night else rng.uniform(20.0, 1000.0) * cosz
                glw = rng.uniform(250.0, 430.0)
                dz = base * rng.uniform(0.85, 1.15, size=NZ)
                z = np.concatenate([[0.0], np.cumsum(dz)])
                zm = 0.5 * (z[1:] + z[:-1])
                spd = rng.uniform(0.0, 12.0) * np.log1p(zm / 0.5) / np.log1p(zm[-1] / 0.5)
                ang = rng.uniform(0, 2 * np.pi) + 0.3 * np.sin(zm / 300.0)
                u = spd * np.cos(ang)
                v = spd * np.sin(ang)
                if p == 9:
                    u[:] = 0.0
                    v[:] = 0.0     # calm (utot clipped at 0.01)
                th0 = rng.uniform(285.0, 310.0)
                th = th0 + rng.uniform(-3.0, 3.0) * np.exp(-zm / 150.0) + 0.004 * zm
                pres = 101000.0 * np.exp(-zm / 8000.0)
                rho = pres / (287.0 * th * (pres / 1.0e5) ** (287.0 / 1004.0))
                reals(swdown, glw, cosz, omg)
                if a.bem:
                    fdir = rng.uniform(0.0, 0.9) if p % 7 else 0.0
                    rainbl = rng.uniform(0.0, 2.0) if (p + s) % 4 == 1 else 0.0
                    reals(swdown * fdir, swdown * (1.0 - fdir), rainbl)
                reals(*dz)
                reals(*u)
                reals(*v)
                reals(*th)
                reals(*rho)
                reals(*pres)
                if a.bem:
                    qv = rng.uniform(0.002, 0.018) * np.exp(-zm / 2500.0)
                    reals(*qv)


if __name__ == "__main__":
    main()
