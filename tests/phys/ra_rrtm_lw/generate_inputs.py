#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Synthetic columns for the RRTM longwave column test (driver_rrtm.cpp, then harness.f90): soundings with a
troposphere of up to 8.5 K/km to a 10-16 km tropopause of 195-225 K and an isothermal / warming stratosphere to p_top, relative humidity
20-95 %, liquid / ice / rain / snow clouds in random layers with cloud fractions 0-1, surface skin temperatures
265-320 K (one column above RRTM's 340 K table limit), emissivities 0.85-1.
Layout (little endian): int32 ncol nz yr icloud warm_rain has_qi has_qs ghg_input; float64 p_top julian; float64,
(k, column) order (column fastest): p8w t8w (nz+1 levels), p t dz pi qv qc qr qi qs cldfra (nz); (column): tsk emiss;
then the outputs, zero here: rth rthc (nz), glw olr."""
import argparse

import numpy as np

RD, CP, G = 287.0, 7.0 * 287.0 / 2.0, 9.81


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ncol", type=int, default=200)
    ap.add_argument("--nz", type=int, default=44)
    ap.add_argument("--ptop", type=float, default=5000.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--yr", type=int, default=2026)
    ap.add_argument("--julian", type=float, default=284.5)
    ap.add_argument("--icloud", type=int, default=1)
    ap.add_argument("--warm-rain", type=int, default=0)
    ap.add_argument("--has-qi", type=int, default=1)
    ap.add_argument("--has-qs", type=int, default=1)
    ap.add_argument("--ghg", type=int, default=0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    n, nz = a.ncol, a.nz
    u = lambda lo, hi: rng.uniform(lo, hi, n)  # noqa: E731
    psfc = u(70000.0, 103000.0)
    eta_w = np.linspace(1.0, 0.0, nz + 1)[:, None] ** u(1.2, 1.6)[None, :]
    p8w = a.ptop + (psfc[None] - a.ptop) * eta_w  # (nz+1, n)
    p = 0.5 * (p8w[:-1] + p8w[1:])
    tsfc = u(255.0, 310.0)
    ztrop = u(10000.0, 16000.0)
    # tropopause 195-225 K: every temperature, the buffer layers' included, inside RRTM's Planck table (160-340 K;
    # WRF reads outside its rows beyond them)
    lapse = np.clip((tsfc - u(195.0, 225.0)) / ztrop, 0.002, 0.0085)
    strat = u(0.0, 0.002)

    def temp(z):
        zt = np.minimum(z, ztrop)
        return tsfc - lapse * zt + strat * np.maximum(z - ztrop, 0.0)

    # heights by the hypsometric equation on the w levels (dry, first guess temperature)
    zw = np.zeros((nz + 1, n))
    for k in range(nz):
        tm = temp(zw[k] + 300.0)
        zw[k + 1] = zw[k] + RD * tm / G * np.log(p8w[k] / p8w[k + 1])
    dz = zw[1:] - zw[:-1]
    zm = 0.5 * (zw[1:] + zw[:-1])
    t = temp(zm) + 0.5 * rng.standard_normal((nz, n))
    t8w = np.empty((nz + 1, n))
    t8w[1:-1] = 0.5 * (t[1:] + t[:-1])
    t8w[0] = tsfc + rng.uniform(-1.0, 1.0, n)
    t8w[-1] = t[-1] + (t[-1] - t[-2]) * 0.5
    pi = (p / 1.0e5) ** (RD / CP)
    es = 611.2 * np.exp(17.67 * (t - 273.15) / (t - 29.65))
    qs_ = 0.622 * es / np.maximum(p - es, 1.0)
    rh = np.clip(u(0.2, 0.95)[None, :] * np.exp(-zm / 9000.0) + 0.05 * rng.standard_normal((nz, n)), 0.01, 1.0)
    qv = rh * qs_
    qv[rng.random((nz, n)) < 0.01] = -1.0e-9  # negative mixing ratios: max(0., .) in RRTMLWRAD
    cl = (rng.random((nz, n)) < 0.25) & (rh > 0.5)
    qc = np.where(cl & (t > 250.0), rng.uniform(0.0, 1.0e-3, (nz, n)), 0.0)
    qi = np.where(cl & (t < 268.0), rng.uniform(0.0, 3.0e-4, (nz, n)), 0.0)
    qr = np.where(cl & (rng.random((nz, n)) < 0.4), rng.uniform(0.0, 5.0e-4, (nz, n)), 0.0)
    qsn = np.where(cl & (t < 275.0) & (rng.random((nz, n)) < 0.5), rng.uniform(0.0, 4.0e-4, (nz, n)), 0.0)
    cf = np.where(cl, np.where(rng.random((nz, n)) < 0.5, 1.0, rng.uniform(0.0, 1.0, (nz, n))), 0.0)
    qc[rng.random((nz, n)) < 0.005] = -1.0e-10
    tsk = t8w[0] + rng.uniform(-3.0, 8.0, n)
    tsk[0] = 341.5  # TBOUND above the table limit: reset to 339.99
    emiss = u(0.85, 1.0)
    if not a.has_qi:
        qi[:] = 0.0  # moist slot 1: a scheme without ice passes 0
    with open(a.out, "wb") as f:
        np.array([n, nz, a.yr, a.icloud, a.warm_rain, a.has_qi, a.has_qs, a.ghg], "<i4").tofile(f)
        np.array([a.ptop, a.julian], "<f8").tofile(f)
        for v in (p8w, t8w, p, t, dz, pi, qv, qc, qr, qi, qsn, cf):
            np.ascontiguousarray(v, "<f8").tofile(f)
        for v in (tsk, emiss):
            np.ascontiguousarray(v, "<f8").tofile(f)
        np.zeros(2 * nz * n + 2 * n, "<f8").tofile(f)


if __name__ == "__main__":
    main()
