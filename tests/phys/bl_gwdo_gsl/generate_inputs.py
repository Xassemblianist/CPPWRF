#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""generate_inputs.py --cols N --nz K --dx DX --dt DT --out FILE [--seed S] [--fp32]: random columns for the GSL drag
(gwd_opt = 3): stable, neutral and convective profiles, low-level winds from calm to 25 m/s with turning and reversal
aloft, subgrid orography statistics on both sides of the small-scale limits (varmax_ss 35 m, varmax_fd 160 m), land and
water, PBL heights with their KPBL, bulk Richardson numbers of both signs. Stream layout of driver_gsl.f90 /
driver_gsl.cpp: int32 n, nz; reals (float64, or float32 with --fp32) dx, dt, cp, g, rd, rv, ep1, pi; znu (nz);
3D arrays (i fastest) u, v, t, qv, p, pi3d, z, dz (nz levels), p8w (nz + 1 levels), rublten, rvblten, rthblten; 2D xland, br, pblh, sina, cosa,
var, oc1, oa1..oa4, ol1..ol4, varss, ocss, oa1ss..oa4ss, ol1ss..ol4ss; int32 kpbl."""
import argparse
import numpy as np

p = argparse.ArgumentParser()
p.add_argument("--cols", type=int, default=2000)
p.add_argument("--nz", type=int, default=44)
p.add_argument("--dx", type=float, default=15000.0)
p.add_argument("--dt", type=float, default=60.0)
p.add_argument("--seed", type=int, default=1)
p.add_argument("--fp32", action="store_true")
p.add_argument("--out", required=True)
a = p.parse_args()
rng = np.random.default_rng(a.seed)
n, nz = a.cols, a.nz
ft = np.float32 if a.fp32 else np.float64
cp, g, rd, rv = 7.0 * 287.0 / 2.0, 9.81, 287.0, 461.6
ep1 = rv / rd - 1.0
pi = 3.141592653

# eta levels (znu at mid levels) from the surface to the top
znw = np.linspace(1.0, 0.0, nz + 1) ** 1.4
znu = 0.5 * (znw[:-1] + znw[1:])
hgt = rng.uniform(0.0, 2500.0, n) * (rng.uniform(size=n) < 0.8)
dz = np.empty((nz, n))
dz0 = rng.uniform(20.0, 70.0, n)
for k in range(nz):
    dz[k] = dz0 * (1.0 + 0.11 * k) * rng.uniform(0.95, 1.05, n)
zw = np.vstack([np.zeros(n), np.cumsum(dz, axis=0)])  # interfaces above ground
zm = 0.5 * (zw[:-1] + zw[1:])
z = zm + hgt
kind = rng.integers(0, 4, n)  # 0 convective, 1 stable, 2 neutral, 3 noisy
th0 = rng.uniform(275.0, 305.0, n)
zi = rng.uniform(150.0, 2500.0, n)
th = np.empty((nz, n))
for k in range(nz):
    above = np.maximum(zm[k] - zi, 0.0)
    th[k] = th0 + 0.004 * above
    th[k] += np.where(kind == 0, -1.5 * np.exp(-zm[k] / 80.0), 0.0)
    th[k] += np.where(kind == 1, 6.0 * (1.0 - np.exp(-zm[k] / 300.0)), 0.0)
    th[k] += np.where(kind == 3, rng.normal(0.0, 0.6, n), 0.0)
th += 0.02 * (zm - 8000.0).clip(0.0)  # stratosphere
qv = np.empty((nz, n))
q0 = rng.uniform(0.001, 0.018, n)
for k in range(nz):
    qv[k] = q0 * np.exp(-zm[k] / 2500.0)
# hydrostatic pressure (interfaces) from psfc
psfc = 101325.0 * np.exp(-hgt / 8000.0) * rng.uniform(0.98, 1.02, n)
p8w = np.empty((nz + 1, n))
p8w[0] = psfc
t = np.empty((nz, n))
pm = np.empty((nz, n))
for k in range(nz):
    pex = (p8w[k] / 1e5) ** (rd / cp)
    tv = th[k] * pex * (1.0 + ep1 * qv[k])
    p8w[k + 1] = p8w[k] * np.exp(-g * dz[k] / (rd * tv))
    pm[k] = 0.5 * (p8w[k] + p8w[k + 1])
    t[k] = th[k] * (pm[k] / 1e5) ** (rd / cp)
pi3d = (pm / 1e5) ** (rd / cp)
# winds: low-level wind of 0 .. 25 m/s, turning with height, reversal aloft in some columns
spd = rng.uniform(0.0, 25.0, n) * np.where(rng.uniform(size=n) < 0.05, 0.02, 1.0)
dirn = rng.uniform(0.0, 2.0 * np.pi, n)
u = np.empty((nz, n))
v = np.empty((nz, n))
rev = rng.uniform(size=n) < 0.2
for k in range(nz):
    s = spd * (0.4 + 0.6 * np.minimum(zm[k] / 1000.0, 1.0)) + 0.002 * zm[k]
    s = np.where(rev & (zm[k] > 4000.0), -0.5 * s, s)
    d = dirn + 0.0004 * zm[k] * rng.uniform(0.5, 1.5, n)
    u[k] = s * np.sin(d) + rng.normal(0.0, 0.3, n)
    v[k] = s * np.cos(d) + rng.normal(0.0, 0.3, n)
xland = np.where(rng.uniform(size=n) < 0.8, 1.0, 2.0)
br = rng.uniform(-2.0, 1.0, n) + np.where(kind == 1, 0.8, 0.0)
pblh = np.where(kind == 1, rng.uniform(30.0, 400.0, n), zi * rng.uniform(0.8, 1.1, n))
kpbl = np.ones(n, dtype=np.int32)
for i in range(n):
    kk = np.nonzero(zw[1:, i] >= pblh[i])[0]
    kpbl[i] = max(1, int(kk[0]) + 1) if kk.size else nz
kpbl = np.where(rng.uniform(size=n) < 0.05, 1, kpbl).astype(np.int32)
ang = rng.uniform(-0.3, 0.3, n)
sina, cosa = np.sin(ang), np.cos(ang)
var = rng.uniform(0.0, 450.0, n) * (rng.uniform(size=n) < 0.9)
oc1 = rng.uniform(0.0, 12.0, n)
oa = [rng.uniform(-1.0, 1.0, n) for _ in range(4)]
ol = [rng.uniform(0.0, 1.0, n) * (rng.uniform(size=n) < 0.95) for _ in range(4)]
varss = rng.uniform(0.0, 300.0, n) * (rng.uniform(size=n) < 0.9)
ocss = rng.uniform(0.0, 12.0, n)
oass = [rng.uniform(-1.0, 1.0, n) for _ in range(4)]
olss = [rng.uniform(0.0, 1.0, n) for _ in range(4)]

# PBL tendencies to which the drag is added
rub = rng.normal(0.0, 1e-4, (nz, n))
rvb = rng.normal(0.0, 1e-4, (nz, n))
rthb = rng.normal(0.0, 1e-5, (nz, n))

with open(a.out, "wb") as f:
    np.array([n, nz], dtype="<i4").tofile(f)
    np.array([a.dx, a.dt, cp, g, rd, rv, ep1, pi], dtype=ft).tofile(f)
    np.asarray(znu, dtype=ft).tofile(f)
    for arr in (u, v, t, qv, pm, pi3d, z, dz, p8w, rub, rvb, rthb):
        np.asarray(arr, dtype=ft).tofile(f)
    for arr in [xland, br, pblh, sina, cosa, var, oc1] + oa + ol + [varss, ocss] + oass + olss:
        np.asarray(arr, dtype=ft).tofile(f)
    kpbl.astype("<i4").tofile(f)
