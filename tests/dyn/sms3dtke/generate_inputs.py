#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Inputs of the SMS-3DTKE differential test (run_test.sh): one specified-boundary patch with real-data-like
columns, every array with its memory halo (Fortran ims:ime = 0:nx+2, jms:jme = 0:ny+2, kms:kme = 1:nz+1), float64,
Fortran order (i fastest, then k, then j). Columns mix the branches of nonlocal_flux (convective with a PBL top
inside the column, stable, br > 0, sflux <= 0), meso_length_scale (dthrdn of both signs, rmol of both signs, TKE 0)
and free_atmos_length (parcels that stop inside the column and ones that reach the top / bottom).

usage: generate_inputs.py OUT.bin [SEED]"""
import struct
import sys

import numpy as np

out = sys.argv[1]
seed = int(sys.argv[2]) if len(sys.argv) > 2 else 20261203
rng = np.random.default_rng(seed)
nx, ny, nz = 11, 9, 34
NI, NJ, NK = nx + 3, ny + 3, nz + 1  # i 0..nx+2, j 0..ny+2, k 1..nz+1
dx = dy = 3000.0
dt = 18.0

# vertical grid: dz from 40 m near the ground to 600 m aloft
dz = np.minimum(40.0 * 1.12 ** np.arange(nz), 600.0)
zw = np.concatenate([[0.0], np.cumsum(dz)])
zm = 0.5 * (zw[:-1] + zw[1:])
znw = 1.0 - zw / zw[-1]
dnw = np.zeros(NK); dnw[:nz] = znw[1:] - znw[:-1]
dn = np.zeros(NK); dn[1:nz] = 0.5 * (dnw[1:nz] + dnw[:nz - 1])
fnm = np.zeros(NK); fnp = np.zeros(NK)
fnm[1:nz] = 0.5 * dnw[:nz - 1] / dn[1:nz]
fnp[1:nz] = 0.5 * dnw[1:nz] / dn[1:nz]
c1h = np.zeros(NK); c2h = np.zeros(NK); c1f = np.zeros(NK); c2f = np.zeros(NK)
c1h[:nz] = 1.0 - 0.05 * np.arange(nz) / nz; c2h[:nz] = 50.0 * np.arange(nz)
c1f[:nz + 1] = 1.0 - 0.05 * np.arange(nz + 1) / nz; c2f[:nz + 1] = 50.0 * np.arange(nz + 1)
t_base = np.zeros(NK); t_base[:nz] = 290.0 + 0.003 * zm
qv_base = np.zeros(NK); qv_base[:nz] = 0.012 * np.exp(-zm / 2500.0)

def f3(levels=NK):
    return np.zeros((NJ, levels, NI))  # [j][k][i]

def f2():
    return np.zeros((NJ, NI))

# per column
rdzw = f3(); rdz = f3(); th = f3(); tphy = f3(); pphy = f3(); p8w = f3(); t8w = f3(); rho = f3()
uphy = f3(); vphy = f3(); u2 = f3(); v2 = f3(); w2 = f3(); t2 = f3(); qv = f3(); qc = f3(); qi = f3(); tke = f3()
zx = f3(); zy = f3()
d11 = f3(); d22 = f3(); d33 = f3(); d12 = f3(); d13 = f3(); d23 = f3(); div = f3()
mut = f2(); msftx = f2(); msfty = f2(); ust = f2(); ustm = f2(); hfx = f2(); qfx = f2(); br = f2(); wspd = f2()
rmol = f2(); pblh = f2(); u10 = f2(); v10 = f2(); gamu = f2(); gamv = f2()
for j in range(NJ):
    for i in range(NI):
        s = dz * (1.0 + 0.03 * rng.standard_normal(nz))
        rdzw[j, :nz, i] = 1.0 / s
        zwc = np.concatenate([[0.0], np.cumsum(s)])
        zmc = 0.5 * (zwc[:-1] + zwc[1:])
        rdz[j, 1:nz, i] = 1.0 / (zmc[1:] - zmc[:-1])
        rdz[j, 0, i] = 2.0 / s[0]
        kind = rng.integers(0, 4)
        zi = rng.uniform(300.0, 2500.0)
        lapse = np.where(zmc < zi, -0.0005 if kind == 0 else 0.0002, 0.0045)
        if kind == 3:
            lapse = np.full(nz, 0.006)  # stable throughout
        thc = 292.0 + np.cumsum(lapse * s) + 0.05 * rng.standard_normal(nz)
        if kind == 0:
            thc[:3] += np.array([1.2, 0.6, 0.2])  # superadiabatic surface layer
        th[j, :nz, i] = thc
        pc = 100000.0 * np.exp(-zmc / 8000.0)
        pphy[j, :nz, i] = pc
        tphy[j, :nz, i] = thc * (pc / 100000.0) ** (287.0 / 1004.5)
        pw = 100000.0 * np.exp(-zwc / 8000.0)
        p8w[j, :, i] = pw
        t8w[j, :, i] = np.concatenate([[tphy[j, 0, i] + rng.uniform(-1, 3)],
                                       0.5 * (tphy[j, :nz - 1, i] + tphy[j, 1:nz, i]), [tphy[j, nz - 1, i] - 2.0]])
        rho[j, :nz, i] = pc / (287.0 * tphy[j, :nz, i])
        qv[j, :nz, i] = 0.012 * np.exp(-zmc / 2500.0) * (1.0 + 0.1 * rng.standard_normal(nz))
        qc[j, :nz, i] = np.where(rng.random(nz) < 0.1, rng.uniform(0, 2e-4, nz), 0.0)
        qi[j, :nz, i] = np.where((rng.random(nz) < 0.1) & (zmc > 5000), rng.uniform(0, 1e-4, nz), 0.0)
        tk = rng.uniform(0.0, 2.5, nz) * np.exp(-zmc / zi)
        tk[rng.random(nz) < 0.15] = 0.0
        tke[j, :nz, i] = tk
        uu = 3.0 + 8.0 * (1 - np.exp(-zmc / 800.0)) + rng.standard_normal(nz)
        vv = -1.0 + 4.0 * (1 - np.exp(-zmc / 1500.0)) + rng.standard_normal(nz)
        uphy[j, :nz, i] = uu; vphy[j, :nz, i] = vv
        u2[j, :nz, i] = uu + 0.3 * rng.standard_normal(nz)
        v2[j, :nz, i] = vv + 0.3 * rng.standard_normal(nz)
        w2[j, :, i] = 0.05 * rng.standard_normal(nz + 1); w2[j, 0, i] = 0.0
        t2[j, :nz, i] = thc - 300.0
        zx[j, :, i] = 0.01 * rng.standard_normal(nz + 1)
        zy[j, :, i] = 0.01 * rng.standard_normal(nz + 1)
        for a in (d11, d22, d33, d12, div):
            a[j, :nz, i] = 2e-3 * rng.standard_normal(nz)
        for a in (d13, d23):
            a[j, :, i] = 3e-3 * rng.standard_normal(nz + 1)
        mut[j, i] = rng.uniform(85000.0, 95000.0)
        msftx[j, i] = rng.uniform(0.98, 1.03); msfty[j, i] = msftx[j, i]
        ust[j, i] = rng.uniform(0.05, 0.7); ustm[j, i] = ust[j, i] * rng.uniform(0.9, 1.1)
        hfx[j, i] = {0: rng.uniform(50, 400), 1: rng.uniform(5, 150), 2: rng.uniform(-50, 30), 3: rng.uniform(-60, -1)}[int(kind)]
        qfx[j, i] = rng.uniform(-1e-5, 2e-4)
        br[j, i] = -abs(rng.normal(0, 0.5)) if kind in (0, 1) else abs(rng.normal(0, 0.3))
        if rng.random() < 0.1:
            br[j, i] = -br[j, i]
        wspd[j, i] = rng.uniform(0.5, 9.0)
        rmol[j, i] = -abs(rng.normal(0, 0.01)) if kind in (0, 1) else abs(rng.normal(0, 0.01))
        pblh[j, i] = rng.uniform(0, 2000)
        u10[j, i] = uu[0]; v10[j, i] = vv[0]
        gamu[j, i] = 1e-4 * rng.standard_normal(); gamv[j, i] = 1e-4 * rng.standard_normal()
# tendencies the routines add to
tends = [f3() for _ in range(8)]  # ru, rv, rw, rt, tke, qv, qc, qi
for a in tends:
    a[:, :, :] = 1e-3 * rng.standard_normal(a.shape)

with open(out, "wb") as f:
    f.write(struct.pack("<3i", nx, ny, nz))
    f.write(struct.pack("<2d", dx, dy))
    f.write(struct.pack("<d", dt))
    for a in (dn, dnw, fnm, fnp, c1h, c2h, c1f, c2f, t_base, qv_base):
        f.write(a.astype("<f8").tobytes())
    for a in (mut, msftx, msfty, ust, ustm, hfx, qfx, br, wspd, rmol, pblh, u10, v10, gamu, gamv):
        f.write(a.astype("<f8").tobytes())
    for a in (rdzw, rdz, th, tphy, pphy, p8w, t8w, rho, uphy, vphy, u2, v2, w2, t2, qv, qc, qi, tke, zx, zy,
              d11, d22, d33, d12, d13, d23, div):
        f.write(a.astype("<f8").tobytes())
    for a in tends:
        f.write(a.astype("<f8").tobytes())
