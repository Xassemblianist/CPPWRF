// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Shin-Hong scale-aware PBL (bl_pbl_physics = 11): WRF 4.8.0 phys/physics_mmm/bl_shinhong.F90 bl_shinhong_run for
// one column, as phys/module_bl_shinhong.F (shinhong, NEED_B4B_DURING_CCPP_TESTING = 1) calls it from
// module_pbl_driver.F: nmix = 0, the sea-surface currents uox / vox and ctopo / ctopo2 present, no BEP urban forcing
// (flag_bep = .false.: bepswitch = 0, the a_* / b_* terms 0, sfk = vlk = 1), dusfc .. dqsfc absent, if_scale_aware
// and if_tke_diag (the module's parameters) .true. Level arrays use the Fortran 1-based index k = 1 (lowest) .. kte,
// interfaces 1 .. kte + 1. Every statement follows the Fortran in order; x**2 and x**2. are x*x, x**real is pow
// (scalar libm), but the zfacentk loop of vdifq, which WRF's build vectorises (libmvec pow: vm::, lanes from
// k = kts+1). The temperature tendency is divided by pi as the wrapper does.
#include <cmath>
#include <cstddef>

#include "core/backend.hpp"
#include "core/column_work.hpp"
#include "core/libm.hpp"

namespace cppwrf::phys::bl_shinhong {

inline constexpr int kMaxLevels = 100;
inline constexpr int KM = kMaxLevels + 2;

// the column: inputs ux .. rthraten (levels), p2di (interfaces 1 .. kte + 1), tke (in: TKE_PBL, the wrapper's tke_hv
// with the fix of wrf-model/WRF PR 2376; out: the new TKE), outputs utnp .. qitnp (ttnp: the theta tendency, divided
// by pi2d), exch_hx, exch_mx, el_pbl
#define CPPWRF_SHINHONG_COLUMN(X)                                                                                \
  X(T, ux, KM) X(T, vx, KM) X(T, tx, KM) X(T, qvx, KM) X(T, qcx, KM) X(T, qix, KM) X(T, p2d, KM) X(T, p2di, KM)  \
  X(T, pi2d, KM) X(T, dz8w2d, KM) X(T, rthraten, KM) X(T, tke, KM) X(T, utnp, KM) X(T, vtnp, KM) X(T, ttnp, KM)  \
  X(T, qvtnp, KM) X(T, qctnp, KM) X(T, qitnp, KM) X(T, exch_hx, KM) X(T, exch_mx, KM) X(T, el_pbl, KM)
// bl_shinhong_run's level arrays (the column's i; zq and dishxi to kte + 1)
#define CPPWRF_SHINHONG_RUN(X)                                                                                   \
  X(T, thx, KM) X(T, thvx, KM) X(T, thlix, KM) X(T, za, KM) X(T, del, KM) X(T, dza, KM) X(T, xkzh, KM)           \
  X(T, xkzm, KM) X(T, xkzq, KM) X(T, xkzml, KM) X(T, xkzhl, KM) X(T, f1, KM) X(T, f2, KM) X(T, r1, KM)            \
  X(T, r2, KM) X(T, ad, KM) X(T, au, KM) X(T, cu, KM) X(T, al, KM) X(T, ad1, KM) X(T, adv, KM) X(T, xkzom, KM)    \
  X(T, xkzoh, KM) X(T, zfacent, KM) X(T, entfac, KM) X(T, rhox2, KM) X(T, qci, KM) X(T, qcxl, KM) X(T, qixl, KM) \
  X(T, mf, KM) X(T, zfacmf, KM) X(T, entfacmf, KM) X(T, q2x, KM) X(T, hgame2d, KM) X(T, tflux_e, KM)              \
  X(T, qflux_e, KM) X(T, tvflux_e, KM) X(T, zq, KM) X(T, dishxi, KM) X(T, uflux, KM) X(T, vflux, KM)
// the TKE diagnostic's arrays (its column copies and mixlen / prodq2 / vdifq's)
#define CPPWRF_SHINHONG_TKE(X)                                                                                   \
  X(T, q2xk, KM) X(T, ptke1, KM) X(T, s2, KM) X(T, gh, KM) X(T, rig, KM) X(T, el, KM) X(T, akmk, KM)             \
  X(T, akhk, KM) X(T, mfk, KM) X(T, ufxpblk, KM) X(T, vfxpblk, KM) X(T, qfxpblk, KM) X(T, q1, KM) X(T, en2, KM)  \
  X(T, dth, KM) X(T, elm, KM) X(T, rel, KM) X(T, zfacentk, KM) X(T, akq, KM) X(T, cm, KM) X(T, cr, KM)            \
  X(T, dtoz, KM) X(T, rsq2, KM)
template <typename T>
inline constexpr std::size_t kWorkBytes =
    0 CPPWRF_SHINHONG_COLUMN(CPPWRF_COLUMN_BYTES) CPPWRF_SHINHONG_RUN(CPPWRF_COLUMN_BYTES)
        CPPWRF_SHINHONG_TKE(CPPWRF_COLUMN_BYTES);

template <typename T>
struct ShinHongColumn {
  CPPWRF_SHINHONG_COLUMN(CPPWRF_COLUMN_MEMBER)
  T psfcpa, znt, ust, psim, psih, xland, hfx, qfx, wspd, br, corf, dxmeter, uox, vox, ctopo, ctopo2;
  T u10, v10;           // in / out
  T hpbl, wstar, delta;  // out
  int kpbl;              // out (Fortran level)
};

// the options and constants of the call
template <typename T>
struct ShinHongParams {
  T dt, cp, g, rovcp, rd, ep1, ep2, karman, xlv, rv;
  bool f_qc, f_qi, nonlocal_flux, scu_mixing, dissipative_heating;
};

// tridin_ysu / tridi2n of bl_shinhong.F90 (cl(k) of the Fortran, k = kts+1 .. kte, is al(k-1)); the column arrays
// are T[] on the host and ColArray<T> (work buffer) on the GPU
template <typename T, class CL, class CM, class CU, class R2, class AU, class F2>
CPPWRF_HD inline void sh_tridin(const CL& cl, const CM& cm, const CU& cu, const R2& r2, AU&& aul, F2&& f2, int n) {
  for (int k = 1; k <= n; ++k) aul[k] = T(0.);
  T fk = T(1.) / cm[1];
  aul[1] = fk * cu[1];
  f2[1] = fk * r2[1];
  for (int k = 2; k <= n - 1; ++k) {
    fk = T(1.) / (cm[k] - cl[k - 1] * aul[k - 1]);
    aul[k] = fk * cu[k];
    f2[k] = fk * (r2[k] - cl[k - 1] * f2[k - 1]);
  }
  fk = T(1.) / (cm[n] - cl[n - 1] * aul[n - 1]);
  f2[n] = fk * (r2[n] - cl[n - 1] * f2[n - 1]);
  for (int k = n - 1; k >= 1; --k) f2[k] = f2[k] - aul[k] * f2[k + 1];
}

template <typename T, class CL, class CM, class CM1, class CU, class R1, class R2, class AU, class F1, class F2>
CPPWRF_HD inline void sh_tridi2n(const CL& cl, const CM& cm, const CM1& cm1, const CU& cu, const R1& r1, const R2& r2,
                                 AU&& au, F1&& f1, F2&& f2, int n) {
  T fk = T(1.) / cm[1];
  au[1] = fk * cu[1];
  f1[1] = fk * r1[1];
  fk = T(1.) / cm1[1];
  f2[1] = fk * r2[1];
  for (int k = 2; k <= n - 1; ++k) {
    fk = T(1.) / (cm[k] - cl[k - 1] * au[k - 1]);
    au[k] = fk * cu[k];
    f1[k] = fk * (r1[k] - cl[k - 1] * f1[k - 1]);
  }
  for (int k = 2; k <= n - 1; ++k) {
    fk = T(1.) / (cm1[k] - cl[k - 1] * au[k - 1]);
    f2[k] = fk * (r2[k] - cl[k - 1] * f2[k - 1]);
  }
  fk = T(1.) / (cm[n] - cl[n - 1] * au[n - 1]);
  f1[n] = fk * (r1[n] - cl[n - 1] * f1[n - 1]);
  fk = T(1.) / (cm1[n] - cl[n - 1] * au[n - 1]);
  f2[n] = fk * (r2[n] - cl[n - 1] * f2[n - 1]);
  for (int k = n - 1; k >= 1; --k) f1[k] = f1[k] - au[k] * f1[k + 1];
  for (int k = n - 1; k >= 1; --k) f2[k] = f2[k] - au[k] * f2[k + 1];
}

// the scale-dependency functions pu, pq, pthnl, pthl, ptke (d: the grid size, h: the length scale)
template <typename T>
CPPWRF_HD inline T sh_pu(T d, T h) {
  // b1 = 2.0: doh**b1 = doh * doh
  const T a1 = T(1.0), a2 = T(0.070), a3 = T(1.0), a4 = T(0.142), b2 = T(0.6666667), a5 = T(0.071);
  T p;
  if (h != T(0)) {
    const T doh = d / h;
    const T num = a1 * (doh * doh) + a2 * libm::pow(doh, b2);
    const T den = a3 * (doh * doh) + a4 * libm::pow(doh, b2) + a5;
    p = num / den;
  } else {
    p = T(1.);
  }
  p = c_max(p, T(0.0));
  p = c_min(p, T(1.0));
  return p;
}
template <typename T>
CPPWRF_HD inline T sh_pq(T d, T h) {
  const T a1 = T(1.0), a2 = T(-0.098), a3 = T(1.0), a4 = T(0.106), a5 = T(0.5);
  T p;
  if (h != T(0)) {
    const T doh = d / h;
    const T num = a1 * (doh * doh) + a2;
    const T den = a3 * (doh * doh) + a4;
    p = a5 * num / den + (T(1.) - a5);
  } else {
    p = T(1.);
  }
  p = c_max(p, T(0.0));
  p = c_min(p, T(1.0));
  return p;
}
template <typename T>
CPPWRF_HD inline T sh_pthnl(T d, T h) {
  const T a1 = T(1.000), a2 = T(0.936), a3 = T(-1.110), a4 = T(1.000), a5 = T(0.312), a6 = T(0.329), a7 = T(0.243);
  const T b2 = T(0.875);
  T p;
  if (h != T(0)) {
    const T doh = d / h;
    const T num = a1 * (doh * doh) + a2 * libm::pow(doh, b2) + a3;
    const T den = a4 * (doh * doh) + a5 * libm::pow(doh, b2) + a6;
    p = a7 * num / den + (T(1.) - a7);
  } else {
    p = T(1.);
  }
  p = c_max(p, T(0.0));
  p = c_min(p, T(1.0));
  return p;
}
template <typename T>
CPPWRF_HD inline T sh_pthl(T d, T h) {
  const T a1 = T(1.000), a2 = T(0.870), a3 = T(-0.913), a4 = T(1.000), a5 = T(0.153), a6 = T(0.278), a7 = T(0.280);
  const T b2 = T(0.5);
  T p;
  if (h != T(0)) {
    const T doh = d / h;
    const T num = a1 * (doh * doh) + a2 * libm::pow(doh, b2) + a3;
    const T den = a4 * (doh * doh) + a5 * libm::pow(doh, b2) + a6;
    p = a7 * num / den + (T(1.) - a7);
  } else {
    p = T(1.);
  }
  p = c_max(p, T(0.0));
  p = c_min(p, T(1.0));
  return p;
}
template <typename T>
CPPWRF_HD inline T sh_ptke(T d, T h) {
  const T a1 = T(1.000), a2 = T(0.070), a3 = T(1.000), a4 = T(0.142), a5 = T(0.071), b2 = T(0.6666667);
  T p;
  if (h != T(0)) {
    const T doh = d / h;
    const T num = a1 * (doh * doh) + a2 * libm::pow(doh, b2);
    const T den = a3 * (doh * doh) + a4 * libm::pow(doh, b2) + a5;
    p = num / den;
  } else {
    p = T(1.);
  }
  p = c_max(p, T(0.0));
  p = c_min(p, T(1.0));
  return p;
}

// bl_shinhong_run for one column (kte = nz >= 3)
template <typename T>
CPPWRF_HD inline void shinhong_run(ShinHongColumn<T>& c, int kte, const ShinHongParams<T>& p, CPPWRF_COLUMN_CURSOR) {
  using std::abs;
  using std::sqrt;
  constexpr int kts = 1;
  const T xkzminm = T(0.1), xkzminh = T(0.01), xkzmax = T(1000.), rimin = T(-100.), rlam = T(30.),
          prmin = T(0.25), prmax = T(4.), brcr_ub = T(0.0), brcr_sb = T(0.25), cori = T(1.e-4), afac = T(6.8),
          bfac = T(6.8), pfac = T(2.0), pfac_q = T(2.0), phifac = T(8.), sfcfrac = T(0.1), d1 = T(0.02),
          d2 = T(0.05), d3 = T(0.001), h1 = T(0.333333), h2 = T(0.666666), zfmin = T(1.e-8), aphi5 = T(5.),
          aphi16 = T(16.), tmin = T(1.e-2), gamcrt = T(3.), gamcrq = T(2.e-3), qci_cr = T(0.01e-3), rcl = T(1.0);
  const T mltop = T(1.0), sfcfracn1 = T(0.075), entfracn1 = T(0.87), fent = T(2.0), cent = T(-0.2),
          nlfrac = T(0.7), a11 = T(1.0), a12 = T(-1.15), scu_ent_max = T(0.4);
  const T epsq2l = T(0.01), c_1 = T(1.0), gamcre = T(0.224);
  const T dt = p.dt, cp = p.cp, g = p.g, rovcp = p.rovcp, rd = p.rd, ep1 = p.ep1, ep2 = p.ep2, karman = p.karman,
          xlv = p.xlv, rv = p.rv;
  // no BEP forcing: bepswitch = 0, a_* = b_* = 0, sfk = vlk = 1, frc_urb = 0
  const T bepswitch = T(0.0), a0 = T(0.0), b0 = T(0.0), sfk = T(1.0), vlk = T(1.0), frc_urb1d = T(0.0);
  CPPWRF_SHINHONG_RUN(CPPWRF_COLUMN_ARRAY)
  CPPWRF_SHINHONG_TKE(CPPWRF_COLUMN_ARRAY)

  const int klpbl = kte;
  constexpr int lmh = 1;
  const T cont = cp / g;
  const T conw = T(1.) / g;
  const T conwrc = conw * sqrt(rcl);
  const T conpr = bfac * karman * sfcfrac;

  for (int k = kts; k <= kte; ++k) {
    qcxl[k] = p.f_qc ? c.qcx[k] : T(0.);
    qixl[k] = p.f_qi ? c.qix[k] : T(0.);
  }
  for (int k = kts; k <= kte; ++k) {
    thx[k] = c.tx[k] / c.pi2d[k];
    thlix[k] = (c.tx[k] - xlv * qcxl[k] / cp - T(2.834E6) * qixl[k] / cp) / c.pi2d[k];
    qci[k] = qcxl[k] + qixl[k];
  }
  for (int k = kts; k <= kte; ++k) {
    const T tvcon = (T(1.) + ep1 * c.qvx[k]);
    thvx[k] = thx[k] * tvcon;
  }
  const T uoxl = c.uox, voxl = c.vox;
  T rhox, govrth;
  {
    const T tvcon = (T(1.) + ep1 * c.qvx[1]);
    rhox = c.psfcpa / (rd * c.tx[1] * tvcon);
    govrth = g / thx[1];
  }
  const T dxy = c.dxmeter;  // if_scale_aware

  zq[1] = T(0.);
  for (int k = kts; k <= kte; ++k) {
    zq[k + 1] = c.dz8w2d[k] + zq[k];
    const T tvcon = (T(1.) + ep1 * c.qvx[k]);
    rhox2[k] = c.p2d[k] / (rd * c.tx[k] * tvcon);
  }
  for (int k = kts; k <= kte; ++k) {
    za[k] = T(0.5) * (zq[k] + zq[k + 1]);
    del[k] = c.p2di[k] - c.p2di[k + 1];
  }
  dza[1] = za[1];
  for (int k = kts + 1; k <= kte; ++k) dza[k] = za[k] - za[k - 1];

  for (int k = kts; k <= kte; ++k) {
    c.utnp[k] = T(0.);
    c.vtnp[k] = T(0.);
    c.ttnp[k] = T(0.);
    c.qvtnp[k] = T(0.);
    c.qctnp[k] = T(0.);
    c.qitnp[k] = T(0.);
  }
  for (int k = kts; k <= kte; ++k) {
    c.exch_hx[k] = T(0.);
    c.exch_mx[k] = T(0.);
    xkzh[k] = T(0.);
    xkzhl[k] = T(0.);
    xkzm[k] = T(0.);
    xkzml[k] = T(0.);
    xkzq[k] = T(0.);
  }
  const T wspd1 = sqrt((c.ux[1] - uoxl) * (c.ux[1] - uoxl) + (c.vx[1] - voxl) * (c.vx[1] - voxl)) + T(1.e-9);

  const T dtstep = dt;
  const T dt2 = T(2.) * dtstep;
  const T rdt = T(1.) / dt2;

  T bfxpbl = T(0.0), hfxpbl = T(0.0), qfxpbl = T(0.0), ufxpbl = T(0.0), vfxpbl = T(0.0), hgamu = T(0.0),
    hgamv = T(0.0), delta_sh = T(0.0), wstar3 = T(0.0), wstar3_2 = T(0.0), hfxpbl_sh = T(0.0);
  c.delta = T(0.0);
  for (int k = kts; k <= klpbl; ++k) {
    uflux[k] = T(0.0);
    vflux[k] = T(0.0);
  }
  for (int k = kts; k <= kte + 1; ++k) dishxi[k] = T(0.0);
  T efxpbl = T(0.0), epshol = T(0.0), ct = T(0.0);
  T deltaoh = T(0.0), entfrac = T(0.0), cslen = T(0.0);
  for (int k = kts; k <= kte; ++k) q2x[k] = T(2.) * c.tke[k];
  for (int k = kts; k <= kte; ++k) {
    c.el_pbl[k] = T(0.0);
    hgame2d[k] = T(0.0);
    tflux_e[k] = T(0.0);
    qflux_e[k] = T(0.0);
    tvflux_e[k] = T(0.0);
  }
  for (int k = kts; k <= kte; ++k) {
    mf[k] = T(0.0);
    zfacmf[k] = T(0.0);
    entfacmf[k] = T(0.0);
    zfacent[k] = T(0.0);  // WRF: set below the PBL top only (read there only)
  }
  for (int k = kts; k <= klpbl - 1; ++k) {
    xkzom[k] = xkzminm;
    xkzoh[k] = xkzminh;
  }

  T we = T(0.), hgamt = T(0.), hgamq = T(0.), wscale = T(0.);
  int kpbl = 1;
  c.hpbl = zq[1];
  const T zl1 = za[1];
  T thermal = thvx[1];
  T thermalli = thlix[1];
  bool pblflg = true, sfcflg = true;
  const T sflux = c.hfx / rhox / cp + c.qfx / rhox * ep1 * thx[1];
  if (c.br > T(0.0)) sfcflg = false;

  // the first guess of the PBL height
  bool stable = false;
  T brup = c.br, brdn = T(0.);
  T brcr = brcr_ub;
  for (int k = 2; k <= klpbl; ++k) {
    if (!stable) {
      brdn = brup;
      const T spdk2 = c_max(c.ux[k] * c.ux[k] + c.vx[k] * c.vx[k], T(1.));
      brup = (thvx[k] - thermal) * (g * za[k] / thvx[1]) / spdk2;
      kpbl = k;
      stable = brup > brcr;
    }
  }
  {
    const int k = kpbl;
    T brint;
    if (brdn >= brcr) {
      brint = T(0.);
    } else if (brup <= brcr) {
      brint = T(1.);
    } else {
      brint = (brcr - brdn) / (brup - brdn);
    }
    c.hpbl = za[k - 1] + brint * (za[k] - za[k - 1]);
    if (c.hpbl < zq[2]) kpbl = 1;
    if (kpbl <= 1) pblflg = false;
  }

  // convective velocity variables
  T zol1, phim, phih, wstar, ust3;
  {
    const T fm = c.psim, fh = c.psih;
    zol1 = c_max(c.br * fm * fm / fh, rimin);
    if (sfcflg) {
      zol1 = c_min(zol1, -zfmin);
    } else {
      zol1 = c_max(zol1, zfmin);
    }
    const T hol1 = zol1 * c.hpbl / zl1 * sfcfrac;
    epshol = hol1;
    if (sfcflg) {
      phim = libm::pow(T(1.) - aphi16 * hol1, T(-1. / 4.));
      phih = libm::pow(T(1.) - aphi16 * hol1, T(-1. / 2.));
      const T bfx0 = c_max(sflux, T(0.));
      wstar3 = (govrth * bfx0 * c.hpbl);
      wstar = libm::pow(wstar3, h1);
    } else {
      phim = (T(1.) + aphi5 * hol1);
      phih = phim;
      wstar = T(0.);
      wstar3 = T(0.);
    }
    ust3 = libm::pow(c.ust, T(3.));
    wscale = libm::pow(ust3 + phifac * karman * wstar3 * T(0.5), h1);
    wscale = c_min(c.ust * aphi16, wscale);
    wscale = c_max(c.ust / aphi5, wscale);
  }
  c.wstar = wstar;

  // the surface variables for the PBL height under unstable conditions
  if (sfcflg && sflux > T(0.0)) {
    const T gamfac = bfac / rhox / wscale;
    hgamt = c_min(gamfac * c.hfx / cp, gamcrt);
    hgamq = c_min(gamfac * c.qfx, gamcrq);
    const T vpert = (hgamt + ep1 * thx[1] * hgamq) / bfac * afac;
    thermal = thermal + c_max(vpert, T(0.)) * c_min(za[1] / (sfcfrac * c.hpbl), T(1.0));
    thermalli = thermalli + c_max(vpert, T(0.)) * c_min(za[1] / (sfcfrac * c.hpbl), T(1.0));
    hgamt = c_max(hgamt, T(0.0));
    hgamq = c_max(hgamq, T(0.0));
    const T brint = T(-15.9) * c.ust * c.ust / c.wspd * wstar3 / libm::pow(wscale, T(4.));
    hgamu = brint * c.ux[1];
    hgamv = brint * c.vx[1];
  } else {
    pblflg = false;
  }

  // enhance the PBL height by the thermal
  if (pblflg) {
    kpbl = 1;
    c.hpbl = zq[1];
  }
  if (pblflg) {
    stable = false;
    brup = c.br;
    brcr = brcr_ub;
  }
  for (int k = 2; k <= klpbl; ++k) {
    if (!stable && pblflg) {
      brdn = brup;
      const T spdk2 = c_max(c.ux[k] * c.ux[k] + c.vx[k] * c.vx[k], T(1.));
      brup = (thvx[k] - thermal) * (g * za[k] / thvx[1]) / spdk2;
      kpbl = k;
      stable = brup > brcr;
    }
  }

  // enhance the PBL by theta-li for the Scu top-down mixing
  if (p.scu_mixing) {
    const int kcld = kpbl;
    bool definebrup = false;
    for (int k = 2; k <= klpbl; ++k) {
      if (k >= kcld) {
        const T spdk2 = c_max(c.ux[k] * c.ux[k] + c.vx[k] * c.vx[k], T(1.));
        const T bruptmp = (thlix[k] - thermalli) * (g * za[k] / thlix[1]) / spdk2;
        stable = bruptmp >= brcr;
        if (definebrup) {
          kpbl = k;
          brup = bruptmp;
          definebrup = false;
        }
        if (!stable) {
          brdn = bruptmp;
          definebrup = true;
          pblflg = true;
        }
      }
    }
  }

  if (pblflg) {
    const int k = kpbl;
    T brint;
    if (brdn >= brcr) {
      brint = T(0.);
    } else if (brup <= brcr) {
      brint = T(1.);
    } else {
      brint = (brcr - brdn) / (brup - brdn);
    }
    c.hpbl = za[k - 1] + brint * (za[k] - za[k - 1]);
    if (c.hpbl < zq[2]) kpbl = 1;
    if (kpbl <= 1) pblflg = false;
    T csfac;
    if (wstar != T(0)) {
      const T uwst = abs(c.ust / wstar - T(0.5));
      const T uwstx = T(-80.) * uwst + T(14.);
      csfac = T(0.5) * (libm::tanh(uwstx) + T(3.));
    } else {
      csfac = T(1);
    }
    cslen = csfac * c.hpbl;
  }

  // stable boundary layer (Hong 2010)
  if ((!sfcflg) && c.hpbl < zq[2]) {
    brup = c.br;
    stable = false;
  } else {
    stable = true;
  }
  T brcr_sbro = T(0.);
  if ((!stable) && ((c.xland - T(1.5)) >= T(0))) {
    T wspd10 = c.u10 * c.u10 + c.v10 * c.v10;
    wspd10 = sqrt(wspd10);
    const T ross = wspd10 / (cori * c.znt);
    brcr_sbro = c_min(T(0.16) * libm::pow(T(1.e-7) * ross, T(-0.18)), T(.3));
  }
  if (!stable) {
    if ((c.xland - T(1.5)) >= T(0)) {
      brcr = brcr_sbro;
    } else {
      brcr = brcr_sb;
    }
  }
  for (int k = 2; k <= klpbl; ++k) {
    if (!stable) {
      brdn = brup;
      const T spdk2 = c_max(c.ux[k] * c.ux[k] + c.vx[k] * c.vx[k], T(1.));
      brup = (thvx[k] - thermal) * (g * za[k] / thvx[1]) / spdk2;
      kpbl = k;
      stable = brup > brcr;
    }
  }
  if ((!sfcflg) && c.hpbl < zq[2]) {
    const int k = kpbl;
    T brint;
    if (brdn >= brcr) {
      brint = T(0.);
    } else if (brup <= brcr) {
      brint = T(1.);
    } else {
      brint = (brcr - brdn) / (brup - brdn);
    }
    c.hpbl = za[k - 1] + brint * (za[k] - za[k - 1]);
    if (c.hpbl < zq[2]) kpbl = 1;
    if (kpbl <= 1) pblflg = false;
  }

  // scale dependency of the nonlocal momentum and moisture transport
  {
    const T pu1 = sh_pu(dxy, cslen);
    const T pq1 = sh_pq(dxy, cslen);
    if (pblflg) {
      hgamu = hgamu * pu1;
      hgamv = hgamv * pu1;
      hgamq = hgamq * pq1;
    }
  }

  // the entrainment fluxes of the bottom-up and top-down mixing
  bool cloudflg = false;
  T wm2 = T(0.), prpbl = T(0.);
  if (pblflg) {
    const int k = kpbl - 1;
    T wm3 = wstar3 + T(5.) * ust3;
    wm2 = libm::pow(wm3, h2);
    bfxpbl = T(-0.15) * thvx[1] / g * wm3 / c.hpbl;
    T dthvx = c_max(tmin, thvx[k + 1] - thvx[k]);
    we = c_max(bfxpbl / dthvx, -sqrt(wm2));
    if (qci[k] > qci_cr && p.scu_mixing) {
      if (kpbl >= 2) {
        cloudflg = true;
        const T tlix = thlix[k] * libm::pow(c.p2di[k + 1] / T(100000), rovcp);
        // rvls is ws at full level
        T rvls = T(100.) * T(6.112) * libm::exp(T(17.67) * (tlix - T(273.16)) / (tlix - T(29.65))) *
                 (ep2 / c.p2di[k + 1]);
        const T temps = tlix + ((c.qvx[k] + qcxl[k]) - rvls) / (cp / xlv + ep2 * xlv * rvls / (rd * (tlix * tlix)));
        rvls = T(100.) * T(6.112) * libm::exp(T(17.67) * (temps - T(273.15)) / (temps - T(29.65))) *
               (ep2 / c.p2di[k + 1]);
        const T rcldb = c_max((c.qvx[k] + qcxl[k]) - rvls, T(0.));
        // entrainment efficiency (WRF reads level k+2 unguarded, past the column when kpbl is kte: clamped here)
        const int k2 = k + 2 <= kte ? k + 2 : kte;
        dthvx = (thlix[k2] + thx[k2] * ep1 * (c.qvx[k2] + qcxl[k2])) - (thlix[k] + thx[k] * ep1 * (c.qvx[k] + qcxl[k]));
        dthvx = c_max(dthvx, T(0.1));
        const T evp_fac = xlv / cp * rcldb / (c.pi2d[k] * dthvx);
        const T ent_eff = c_min(T(0.2) * T(8.) * evp_fac, scu_ent_max);
        T radsum = T(0.);
        for (int kk = 1; kk <= k; ++kk) {
          T radflx = c.rthraten[kk] * c.pi2d[kk];
          radflx = radflx * cp / g * (c.p2di[kk] - c.p2di[kk + 1]);
          if (radflx < T(0.0)) radsum = abs(radflx) + radsum;
        }
        radsum = c_max(radsum, T(0.0));
        // recompute the entrainment from surface thermals
        T bfx0 = c_max(sflux, T(0.0));
        wm3 = (govrth * bfx0 * c.hpbl) + T(5.) * ust3;
        wm2 = libm::pow(wm3, h2);
        bfxpbl = T(-0.15) * thvx[1] / g * wm3 / c.hpbl;
        dthvx = c_max(thvx[k + 1] - thvx[k], tmin);
        we = c_max(bfxpbl / dthvx, -sqrt(wm2));
        // entrainment from PBL top thermals
        bfx0 = c_max(radsum / rhox2[k] / cp, T(0.));
        wm3 = (g / thvx[k] * bfx0 * c.hpbl);
        wm2 = wm2 + libm::pow(wm3, h2);
        bfxpbl = -ent_eff * bfx0;
        dthvx = c_max(thvx[k + 1] - thvx[k], T(0.1));
        we = we + c_max(bfxpbl / dthvx, -sqrt(libm::pow(wm3, h2)));
        wstar3_2 = (g / thvx[k] * bfx0 * c.hpbl);
        // recompute hgamt
        wscale = libm::pow(ust3 + phifac * karman * (wstar3 + wstar3_2) * T(0.5), h1);
        wscale = c_min(c.ust * aphi16, wscale);
        wscale = c_max(c.ust / aphi5, wscale);
        T gamfac = bfac / rhox / wscale;
        hgamt = c_min(gamfac * c.hfx / cp, gamcrt);
        hgamq = c_min(gamfac * c.qfx, gamcrq);
        gamfac = bfac / rhox2[k] / wscale;
        const T hgamt2 = c_min(gamfac * radsum / cp, gamcrt);
        hgamt = c_max(hgamt, T(0.0)) + c_max(hgamt2, T(0.0));
        const T brint = T(-15.9) * c.ust * c.ust / c.wspd * (wstar3 + wstar3_2) / libm::pow(wscale, T(4.));
        hgamu = brint * c.ux[1];
        hgamv = brint * c.vx[1];
      }
    }
    prpbl = T(1.0);
    const T dthx = c_max(thx[k + 1] - thx[k], tmin);
    const T dqx = c_min(c.qvx[k + 1] - c.qvx[k], T(0.0));
    hfxpbl = we * dthx;
    const T pq1 = sh_pq(dxy, cslen);
    qfxpbl = we * dqx * pq1;
    const T pu1 = sh_pu(dxy, cslen);
    const T dux = c.ux[k + 1] - c.ux[k];
    const T dvx = c.vx[k + 1] - c.vx[k];
    if (dux > tmin) {
      ufxpbl = c_max(prpbl * we * dux * pu1, -c.ust * c.ust);
    } else if (dux < -tmin) {
      ufxpbl = c_min(prpbl * we * dux * pu1, c.ust * c.ust);
    } else {
      ufxpbl = T(0.0);
    }
    if (dvx > tmin) {
      vfxpbl = c_max(prpbl * we * dvx * pu1, -c.ust * c.ust);
    } else if (dvx < -tmin) {
      vfxpbl = c_min(prpbl * we * dvx * pu1, c.ust * c.ust);
    } else {
      vfxpbl = T(0.0);
    }
    if (p.nonlocal_flux) {
      // the entrainment depth (delta_sh) of SH15 (fig. 2c); the entrainment ratio from the surface fluxes (Moeng
      // and Sullivan 1994)
      delta_sh = (mltop - entfracn1) * c.hpbl;
      deltaoh = delta_sh / c.hpbl;
      entfrac = cent * fent * c_min(wm3 / wstar3, T(2.));
    }
    const T delb = govrth * d3 * c.hpbl;
    c.delta = c_min(d1 * c.hpbl + d2 * wm2 / delb, T(100.));
  }

  for (int k = kts; k <= klpbl; ++k) {
    if (p.nonlocal_flux && pblflg) {
      const T x = (zq[k + 1] - c.hpbl) / delta_sh;
      entfacmf[k] = sqrt(x * x);
    }
    if (pblflg && k >= kpbl) {
      const T x = (zq[k + 1] - c.hpbl) / c.delta;
      entfac[k] = x * x;
    } else {
      entfac[k] = T(1.e30);
    }
  }

  // diffusion coefficients below the PBL
  for (int k = kts; k <= klpbl; ++k) {
    if (k < kpbl) {
      const T zfac = c_min(c_max((T(1.) - (zq[k + 1] - zl1) / (c.hpbl - zl1)), zfmin), T(1.));
      const T zfac2 = T(1.) - zfac;
      zfacent[k] = libm::pow(T(1.) - zfac, T(3.));
      T wscalek = libm::pow(ust3 + phifac * karman * wstar3 * (T(1.) - zfac), h1);
      const T wscalek2 = libm::pow(phifac * karman * wstar3_2 * (zfac), h1);
      T prfac, prfac2, prnumfac;
      if (sfcflg) {
        prfac = conpr;
        prfac2 = T(15.9) * (wstar3 + wstar3_2) / ust3 / (T(1.) + T(4.) * karman * (wstar3 + wstar3_2) / ust3);
        const T x = c_max(zq[k + 1] - sfcfrac * c.hpbl, T(0.));
        prnumfac = -(T(3.) * (x * x) / (c.hpbl * c.hpbl));
      } else {
        prfac = T(0.);
        prfac2 = T(0.);
        prnumfac = T(0.);
        const T phim8z = T(1.) + aphi5 * zol1 * zq[k + 1] / zl1;
        wscalek = c.ust / phim8z;
        wscalek = c_max(wscalek, T(0.001));
      }
      T prnum0 = (phih / phim + prfac);
      prnum0 = c_max(c_min(prnum0, prmax), prmin);
      // zfac**pfac with the parameter pfac = 2.0: zfac * zfac (rpow2c)
      xkzm[k] = wscalek * karman * zq[k + 1] * rpow2c(zfac) + wscalek2 * karman * (c.hpbl - zq[k + 1]) * rpow2c(zfac2);
      // xkzm at kpbl-1 is left out: it changes the entrainment
      if (k == kpbl - 1 && cloudflg && we < T(0.0)) xkzm[k] = T(0.0);
      T prnum = T(1.) + (prnum0 - T(1.)) * libm::exp(prnumfac);
      xkzq[k] = xkzm[k] / prnum * libm::pow(zfac, pfac_q - pfac);
      prnum0 = prnum0 / (T(1.) + prfac2 * karman * sfcfrac);
      prnum = T(1.) + (prnum0 - T(1.)) * libm::exp(prnumfac);
      xkzh[k] = xkzm[k] / prnum;
      xkzm[k] = xkzm[k] + xkzom[k];
      xkzh[k] = xkzh[k] + xkzoh[k];
      xkzq[k] = xkzq[k] + xkzoh[k];
      xkzm[k] = c_min(xkzm[k], xkzmax);
      xkzh[k] = c_min(xkzh[k], xkzmax);
      xkzq[k] = c_min(xkzq[k], xkzmax);
    }
  }

  // diffusion coefficients over the PBL (free atmosphere)
  for (int k = kts; k <= kte - 1; ++k) {
    if (k >= kpbl) {
      const T ss = ((c.ux[k + 1] - c.ux[k]) * (c.ux[k + 1] - c.ux[k]) + (c.vx[k + 1] - c.vx[k]) * (c.vx[k + 1] - c.vx[k])) /
                       (dza[k + 1] * dza[k + 1]) +
                   T(1.e-9);
      const T govrthv = g / (T(0.5) * (thvx[k + 1] + thvx[k]));
      T ri = govrthv * (thvx[k + 1] - thvx[k]) / (ss * dza[k + 1]);
      if (qci[k] > qci_cr && qci[k + 1] > qci_cr) {  // in cloud
        const T qmean = T(0.5) * (c.qvx[k] + c.qvx[k + 1]);
        const T tmean = T(0.5) * (c.tx[k] + c.tx[k + 1]);
        const T alpha = xlv * qmean / rd / tmean;
        const T chi = xlv * xlv * qmean / cp / rv / tmean / tmean;
        ri = (T(1.) + alpha) * (ri - g * g / ss / tmean / cp * ((chi - alpha) / (T(1.) + chi)));
      }
      const T zk = karman * zq[k + 1];
      T rlamdz = c_min(c_max(T(0.1) * dza[k + 1], rlam), T(300.));
      rlamdz = c_min(dza[k + 1], rlamdz);
      const T x = zk * rlamdz / (rlamdz + zk);
      const T rl2 = x * x;
      const T dk = rl2 * sqrt(ss);
      if (ri < T(0.)) {  // unstable regime
        ri = c_max(ri, rimin);
        const T sri = sqrt(-ri);
        xkzm[k] = dk * (T(1) + T(8.) * (-ri) / (T(1) + T(1.746) * sri));
        xkzh[k] = dk * (T(1) + T(8.) * (-ri) / (T(1) + T(1.286) * sri));
      } else {  // stable regime
        const T y = T(1) + T(5.) * ri;
        xkzh[k] = dk / (y * y);
        T prnum = T(1.0) + T(2.1) * ri;
        prnum = c_min(prnum, prmax);
        xkzm[k] = xkzh[k] * prnum;
      }
      xkzm[k] = xkzm[k] + xkzom[k];
      xkzh[k] = xkzh[k] + xkzoh[k];
      xkzm[k] = c_min(xkzm[k], xkzmax);
      xkzh[k] = c_min(xkzh[k], xkzmax);
      xkzml[k] = xkzm[k];
      xkzhl[k] = xkzh[k];
    }
  }

  // the prescribed nonlocal heat transport below the PBL (SH15). amf2 / bmf2 keep a former column's values in WRF
  // when pblflg holds without a positive surface flux (only with shinhong_scu_mixing, refused with nonlocal_flux)
  if (p.nonlocal_flux) {
    const T mlfrac = mltop - deltaoh;
    zfacmf[1] = c_min(c_max((zq[2] / c.hpbl), zfmin), T(1.));
    const T sfcfracn = c_max(zfacmf[1], sfcfracn1);
    const T sflux0 = (a11 + a12 * sfcfracn) * sflux;
    const T snlflux0 = nlfrac * sflux0;
    const T amf1 = snlflux0 / sfcfracn;
    T amf2 = T(0.), bmf2 = T(0.), amf3;
    if (pblflg && sflux > T(0.)) {
      amf2 = -snlflux0 / (mlfrac - sfcfracn);
      bmf2 = -mlfrac * amf2;
      amf3 = snlflux0 * entfrac / deltaoh;
    } else {
      amf3 = T(0.);
    }
    const T bmf3 = -amf3 * mlfrac;
    hfxpbl_sh = amf3 + bmf3;
    for (int k = kts; k <= klpbl; ++k) {
      zfacmf[k] = c_max((zq[k + 1] / c.hpbl), zfmin);
      if (pblflg && k < kpbl) {
        if (zfacmf[k] <= sfcfracn) {
          mf[k] = amf1 * zfacmf[k];
        } else if (zfacmf[k] <= mlfrac) {
          mf[k] = amf2 * zfacmf[k] + bmf2;
        }
        mf[k] = mf[k] + hfxpbl_sh * libm::exp(-entfacmf[k]);
      }
    }
  }

  // tridiagonal matrix elements for heat
  for (int k = kts; k <= kte; ++k) {
    au[k] = T(0.);
    al[k] = T(0.);
    ad[k] = T(0.);
    f1[k] = T(0.);
  }
  ad[1] = T(1.);
  f1[1] = thx[1] - T(300.) + (T(1.0) - bepswitch) * c.hfx / cont / del[1] * dt2;
  for (int k = kts; k <= kte - 1; ++k) {
    const T dtodsd = sfk * dt2 / del[k];
    const T dtodsu = sfk * dt2 / del[k + 1];
    const T dsig = c.p2d[k] - c.p2d[k + 1];
    const T rdz = T(1.) / dza[k + 1];
    T tem1 = dsig * xkzh[k] * rdz;
    if (pblflg && k < kpbl) {
      const T pth1 = sh_pthnl(dxy, cslen);
      T hvalue;
      if (p.nonlocal_flux) {
        hvalue = mf[k] / xkzh[k];
      } else {
        hvalue = hgamt / c.hpbl + hfxpbl * zfacent[k] / xkzh[k];
      }
      const T dsdzt = tem1 * (-hvalue * pth1);
      f1[k] = f1[k] + dtodsd * dsdzt;
      f1[k + 1] = thx[k + 1] - T(300.) - dtodsu * dsdzt;
    } else if (pblflg && k >= kpbl && entfac[k] < T(4.6)) {
      xkzh[k] = -we * dza[kpbl] * libm::exp(-entfac[k]);
      xkzh[k] = sqrt(xkzh[k] * xkzhl[k]);
      xkzh[k] = c_max(xkzh[k], xkzoh[k]);
      xkzh[k] = c_min(xkzh[k], xkzmax);
      f1[k + 1] = thx[k + 1] - T(300.);
    } else {
      f1[k + 1] = thx[k + 1] - T(300.);
    }
    tem1 = dsig * xkzh[k] * rdz;
    const T dsdz2 = tem1 * rdz;
    au[k] = -dtodsd * dsdz2 / vlk;
    al[k] = -dtodsu * dsdz2 / vlk;
    // scale dependency of the local heat transport
    const T zfacdx = T(0.2) * c.hpbl / zq[k + 1];
    const T delxy = dxy * c_max(zfacdx, T(1.0));
    const T pth1 = sh_pthl(delxy, c.hpbl);
    if (pblflg && k < kpbl) {
      au[k] = au[k] * pth1;
      al[k] = al[k] * pth1;
    }
    ad[k] = ad[k] - au[k];
    ad[k + 1] = T(1.) - al[k];
    c.exch_hx[k + 1] = xkzh[k];
  }
  // the BEP forcing (0)
  for (int k = kts; k <= kte; ++k) {
    ad[k] = ad[k] - a0 * dt2;
    f1[k] = f1[k] + b0 * dt2;
  }
  for (int k = kts; k <= kte; ++k) {
    cu[k] = au[k];
    r1[k] = f1[k];
  }
  sh_tridin<T>(al, ad, cu, r1, au, f1, kte);
  // tendencies of heat
  for (int k = kte; k >= kts; --k) {
    const T ttend = (f1[k] - thx[k] + T(300.)) * rdt * c.pi2d[k];
    c.ttnp[k] = c.ttnp[k] + ttend;
    if (k == kte) {
      tflux_e[k] = ttend * c.dz8w2d[k];
    } else {
      tflux_e[k] = tflux_e[k + 1] + ttend * c.dz8w2d[k];
    }
  }

  // tridiagonal matrix elements for moisture, clouds and gases
  for (int k = kts; k <= kte - 1; ++k)
    if (k >= kpbl) xkzq[k] = xkzh[k];
  for (int k = kts; k <= kte; ++k) {
    au[k] = T(0.);
    al[k] = T(0.);
    ad[k] = T(0.);
    f1[k] = T(0.);
    r1[k] = T(0.);
  }
  ad[1] = T(1.);
  f1[1] = c.qvx[1] + (T(1.0) - bepswitch) * c.qfx * g / del[1] * dt2;
  for (int k = kts; k <= kte - 1; ++k) {
    const T dtodsd = sfk * dt2 / del[k];
    const T dtodsu = sfk * dt2 / del[k + 1];
    const T dsig = c.p2d[k] - c.p2d[k + 1];
    const T rdz = T(1.) / dza[k + 1];
    T tem1 = dsig * xkzq[k] * rdz;
    if (pblflg && k < kpbl) {
      const T dsdzq = tem1 * (-qfxpbl * zfacent[k] / xkzq[k]);
      f1[k] = f1[k] + dtodsd * dsdzq;
      f1[k + 1] = c.qvx[k + 1] - dtodsu * dsdzq;
    } else if (pblflg && k >= kpbl && entfac[k] < T(4.6)) {
      xkzq[k] = -we * dza[kpbl] * libm::exp(-entfac[k]);
      xkzq[k] = sqrt(xkzq[k] * xkzhl[k]);
      xkzq[k] = c_max(xkzq[k], xkzoh[k]);
      xkzq[k] = c_min(xkzq[k], xkzmax);
      f1[k + 1] = c.qvx[k + 1];
    } else {
      f1[k + 1] = c.qvx[k + 1];
    }
    tem1 = dsig * xkzq[k] * rdz;
    const T dsdz2 = tem1 * rdz;
    au[k] = -dtodsd * dsdz2 / vlk;
    al[k] = -dtodsu * dsdz2 / vlk;
    // scale dependency of the local moisture transport
    const T zfacdx = T(0.2) * c.hpbl / zq[k + 1];
    const T delxy = dxy * c_max(zfacdx, T(1.0));
    const T pq1 = sh_pq(delxy, c.hpbl);
    if (pblflg && k < kpbl) {
      au[k] = au[k] * pq1;
      al[k] = al[k] * pq1;
    }
    ad[k] = ad[k] - au[k];
    ad[k + 1] = T(1.) - al[k];
  }
  for (int k = kts; k <= kte; ++k) {
    adv[k] = ad[k] - a0 * dt2;
    f1[k] = f1[k] + b0 * dt2;
  }
  for (int k = kts; k <= kte; ++k) {
    cu[k] = au[k];
    r1[k] = f1[k];
  }
  sh_tridin<T>(al, adv, cu, r1, au, f1, kte);
  for (int k = kte; k >= kts; --k) {
    const T qtend = (f1[k] - c.qvx[k]) * rdt;
    c.qvtnp[k] = qtend + c.qvtnp[k];
    if (k == kte) {
      qflux_e[k] = qtend * c.dz8w2d[k];
    } else {
      qflux_e[k] = qflux_e[k + 1] + qtend * c.dz8w2d[k];
    }
    tvflux_e[k] = tflux_e[k] + qflux_e[k] * ep1 * thx[k];
  }
  for (int k = kts; k <= kte; ++k) {
    if (pblflg && k < kpbl) {
      T hgame_c = c_1 * T(0.2) * T(2.5) * (g / thvx[k]) * wstar / c_max((T(0.25) * (q2x[k + 1] + q2x[k])), T(0.01));
      hgame_c = c_min(hgame_c, gamcre);
      if (k == kte) {
        hgame2d[k] = hgame_c * T(0.5) * tvflux_e[k] * c.hpbl;
        hgame2d[k] = c_max(hgame2d[k], T(0.0));
      } else {
        hgame2d[k] = hgame_c * T(0.5) * (tvflux_e[k] + tvflux_e[k + 1]) * c.hpbl;
        hgame2d[k] = c_max(hgame2d[k], T(0.0));
      }
    }
  }
  // cloud water
  if (p.f_qc) {
    for (int k = kts; k <= kte; ++k) {
      f1[k] = qcxl[k];
      r1[k] = f1[k];
    }
    sh_tridin<T>(al, ad, cu, r1, au, f1, kte);
    for (int k = kte; k >= kts; --k) {
      const T qtend = (f1[k] - qcxl[k]) * rdt;
      c.qctnp[k] = qtend + c.qctnp[k];
    }
  }
  // cloud ice
  if (p.f_qi) {
    for (int k = kts; k <= kte; ++k) {
      f1[k] = qixl[k];
      r1[k] = f1[k];
    }
    sh_tridin<T>(al, ad, cu, r1, au, f1, kte);
    for (int k = kte; k >= kts; --k) {
      const T qtend = (f1[k] - qixl[k]) * rdt;
      c.qitnp[k] = qtend + c.qitnp[k];
    }
  }

  // tridiagonal matrix elements for momentum
  for (int k = kts; k <= kte; ++k) {
    au[k] = T(0.);
    al[k] = T(0.);
    ad[k] = T(0.);
    f1[k] = T(0.);
    f2[k] = T(0.);
  }
  {
    const T r = wspd1 / c.wspd;
    const T tau0 = c.ust * c.ust / wspd1 * rhox * g / del[1] * dt2 * (r * r);
    // ctopo present: the Richardson-number dependent stability function (Hong)
    const T hvalue = c_min(c_max(T(1.) - c.br, T(0.)), T(1.0));
    ad[1] = T(1.) + tau0 * hvalue + c.ctopo * tau0 * (T(1) - hvalue);
    ad[1] = ad[1] - bepswitch * frc_urb1d * (tau0 * hvalue + c.ctopo * tau0 * (T(1) - hvalue));
    f1[1] = c.ux[1] + uoxl * tau0;
    f2[1] = c.vx[1] + voxl * tau0;
  }
  for (int k = kts; k <= kte - 1; ++k) {
    const T dtodsd = sfk * dt2 / del[k];
    const T dtodsu = sfk * dt2 / del[k + 1];
    const T dsig = c.p2d[k] - c.p2d[k + 1];
    const T rdz = T(1.) / dza[k + 1];
    T tem1 = dsig * xkzm[k] * rdz;
    if (pblflg && k < kpbl) {
      const T dsdzu = tem1 * (-hgamu / c.hpbl - ufxpbl * zfacent[k] / xkzm[k]);
      const T dsdzv = tem1 * (-hgamv / c.hpbl - vfxpbl * zfacent[k] / xkzm[k]);
      f1[k] = f1[k] + dtodsd * dsdzu;
      f1[k + 1] = c.ux[k + 1] - dtodsu * dsdzu;
      f2[k] = f2[k] + dtodsd * dsdzv;
      f2[k + 1] = c.vx[k + 1] - dtodsu * dsdzv;
    } else if (pblflg && k >= kpbl && entfac[k] < T(4.6)) {
      xkzm[k] = prpbl * xkzh[k];
      xkzm[k] = sqrt(xkzm[k] * xkzml[k]);
      xkzm[k] = c_max(xkzm[k], xkzom[k]);
      xkzm[k] = c_min(xkzm[k], xkzmax);
      f1[k + 1] = c.ux[k + 1];
      f2[k + 1] = c.vx[k + 1];
    } else {
      f1[k + 1] = c.ux[k + 1];
      f2[k + 1] = c.vx[k + 1];
    }
    tem1 = dsig * xkzm[k] * rdz;
    const T dsdz2 = tem1 * rdz;
    au[k] = -dtodsd * dsdz2 / vlk;
    al[k] = -dtodsu * dsdz2 / vlk;
    // scale dependency of the local momentum transport
    const T zfacdx = T(0.2) * c.hpbl / zq[k + 1];
    const T delxy = dxy * c_max(zfacdx, T(1.0));
    const T pu1 = sh_pu(delxy, c.hpbl);
    if (pblflg && k < kpbl) {
      au[k] = au[k] * pu1;
      al[k] = al[k] * pu1;
    }
    ad[k] = ad[k] - au[k];
    ad[k + 1] = T(1.) - al[k];
    c.exch_mx[k + 1] = xkzm[k];
  }
  for (int k = kts; k <= kte; ++k) ad1[k] = ad[k];
  for (int k = kts; k <= kte; ++k) {
    ad[k] = ad[k] - a0 * dt2;
    ad1[k] = ad1[k] - a0 * dt2;
    f1[k] = f1[k] + b0 * dt2;
    f2[k] = f2[k] + b0 * dt2;
  }
  for (int k = kts; k <= kte; ++k) {
    cu[k] = au[k];
    r1[k] = f1[k];
    r2[k] = f2[k];
  }
  sh_tridi2n<T>(al, ad, ad1, cu, r1, r2, au, f1, f2, kte);
  // tendencies of momentum
  for (int k = kte; k >= kts; --k) {
    const T utend = (f1[k] - c.ux[k]) * rdt;
    const T vtend = (f2[k] - c.vx[k]) * rdt;
    c.utnp[k] = c.utnp[k] + utend;
    c.vtnp[k] = c.vtnp[k] + vtend;
    if (k == kte) {
      uflux[k] = utend * conwrc * del[k];
      vflux[k] = vtend * conwrc * del[k];
    } else {
      uflux[k] = uflux[k + 1] + utend * del[k] * conwrc;
      vflux[k] = vflux[k + 1] + vtend * del[k] * conwrc;
    }
    if (p.dissipative_heating && k != kts) {
      dishxi[k] = g * (uflux[k] * (f1[k] - f1[k - 1]) / (c.p2d[k] - c.p2d[k - 1]) +
                       vflux[k] * (f2[k] - f2[k - 1]) / (c.p2d[k] - c.p2d[k - 1]));
      dishxi[k] = c_max(dishxi[k], T(0.0));
    }
  }
  if (p.dissipative_heating) {
    for (int k = kte; k >= kts; --k) {
      const T dishx = (dishxi[k] + dishxi[k + 1]) * T(0.5) / (cp - rd);  // cv = cp - rd
      c.ttnp[k] = c.ttnp[k] + dishx;
    }
  }
  c.kpbl = kpbl;
  // ctopo2 (topo_wind 0: 1)
  c.u10 = c.ctopo2 * c.u10 + (T(1) - c.ctopo2) * c.ux[1];
  c.v10 = c.ctopo2 * c.v10 + (T(1) - c.ctopo2) * c.vx[1];

  // ---- the sgs TKE consistent with the Shin-Hong algorithm (if_tke_diag)
  for (int k = kts + 1; k <= kte; ++k) {
    s2[k] = T(0.0);
    gh[k] = T(0.0);
    rig[k] = T(0.0);
    el[k] = T(0.0);
    akmk[k] = T(0.0);
    akhk[k] = T(0.0);
    mfk[k] = T(0.0);
    ufxpblk[k] = T(0.0);
    vfxpblk[k] = T(0.0);
    qfxpblk[k] = T(0.0);
  }
  for (int k = kts; k <= kte; ++k) {
    q2xk[k] = T(0.0);
    ptke1[k] = T(1.0);
  }
  // uxk .. thvxk, zqk, qv1d / qc1d: the column's ux .. thvx, zq, qvx / qcxl themselves (copies in WRF)
  for (int k = kts; k <= kte; ++k) q2xk[k] = c_max_r4first(T(0.0001), q2x[k]);
  for (int k = kts; k <= kte - 1; ++k) {
    if (pblflg && k <= kpbl) {
      const T zfacdx = T(0.2) * c.hpbl / za[k];
      const T delxy = dxy * c_max(zfacdx, T(1.0));
      ptke1[k + 1] = sh_ptke(delxy, c.hpbl);
    }
  }
  for (int k = kts + 1; k <= kte; ++k) {
    akmk[k] = xkzm[k - 1];
    akhk[k] = xkzh[k - 1];
    mfk[k] = mf[k - 1] / xkzh[k - 1];
    ufxpblk[k] = ufxpbl * zfacent[k - 1] / xkzm[k - 1];
    vfxpblk[k] = vfxpbl * zfacent[k - 1] / xkzm[k - 1];
    qfxpblk[k] = qfxpbl * zfacent[k - 1] / xkzq[k - 1];
  }
  if (pblflg) {
    const int k = kpbl - 1 < klpbl - 2 ? kpbl - 1 : klpbl - 2;
    const T dex = T(0.25) * (q2xk[k + 2] - q2xk[k]);
    efxpbl = we * dex;
  }

  // ---- mixlen: the mixing length
  {
    // QNSE model constants
    const T blckdr = T(0.0063), cn = T(0.75), eps1 = T(1.e-12), epsl = T(0.32), epsru = T(1.e-7), el0max = T(1000.),
            el0min = T(1.), elfc = T(0.23) * T(0.5), alph = T(0.30), gm = T(9.81);
    constexpr T beta = T(1.) / T(273.), g9 = T(9.81), btg = beta * g9;
    constexpr T a1 = T(0.659888514560862645), a2x = T(0.6574209922667784586), b1 = T(11.87799326209552761),
                b2 = T(7.226971804046074028), c1 = T(0.000830955950095854396);
    constexpr T adnh = T(9.) * a1 * a2x * a2x * (T(12.) * a1 + T(3.) * b2) * btg * btg;
    constexpr T adnm = T(18.) * a1 * a1 * a2x * (b2 - T(3.) * a2x) * btg;
    constexpr T bdnh = T(3.) * a2x * (T(7.) * a1 + b2) * btg, bdnm = T(6.) * a1 * a1;
    // the free term of the equilibrium equation for (l/q)**2
    constexpr T aeqh = T(9.) * a1 * a2x * a2x * b1 * btg * btg + T(9.) * a1 * a2x * a2x * (T(12.) * a1 + T(3.) * b2) * btg * btg;
    constexpr T aeqm = T(3.) * a1 * a2x * b1 * (T(3.) * a2x + T(3.) * b2 * c1 + T(18.) * a1 * c1 - b2) * btg +
                       T(18.) * a1 * a1 * a2x * (b2 - T(3.) * a2x) * btg;
    // the forbidden turbulence area
    constexpr T requ = -aeqh / aeqm;
    constexpr T epsgh = T(1.e-9), epsgm = requ * epsgh;
    // near isotropy for shear turbulence, the ww/q2 lower limit
    constexpr T ubryl = (T(18.) * requ * a1 * a1 * a2x * b2 * c1 * btg + T(9.) * a1 * a2x * a2x * b2 * btg * btg) /
                        (requ * adnm + adnh);
    constexpr T epsrs = T(1.e-7);
    constexpr T ubry = (T(1.) + epsrs) * ubryl, ubry3 = T(3.) * ubry;
    constexpr T aubh = T(27.) * a1 * a2x * a2x * b2 * btg * btg - adnh * ubry3;
    constexpr T aubm = T(54.) * a1 * a1 * a2x * b2 * c1 * btg - adnm * ubry3;
    constexpr T bubh = (T(9.) * a1 * a2x + T(3.) * a2x * b2) * btg - bdnh * ubry3;
    constexpr T bubm = T(18.) * a1 * a1 * c1 - bdnm * ubry3;
    constexpr T cubr = T(1.) - ubry3, rcubr = T(1.) / cubr;
    const T elcbl = T(0.77);
    const int lpbl = kpbl;
    const T elocp = T(2.72e6) / cp;
    ct = T(0.);
    for (int k = kts; k <= kte; ++k) q1[k] = T(0.);
    for (int k = kts + 1; k <= kte; ++k) dth[k] = thx[k] - thx[k - 1];
    for (int k = kts + 2; k <= kte; ++k) {
      if (dth[k] > T(0.) && dth[k - 1] <= T(0.)) {
        dth[k] = dth[k] + ct;
        break;
      }
    }
    // the local gradient Richardson number
    for (int k = kte; k >= kts + 1; --k) {
      const T rdz = T(2.) / (zq[k + 1] - zq[k - 1]);
      const T du = c.ux[k] - c.ux[k - 1], dv = c.vx[k] - c.vx[k - 1];
      T s2l = (du * du + dv * dv) * rdz * rdz;  // s**2
      if (pblflg && k <= lpbl) {
        const T suk = (c.ux[k] - c.ux[k - 1]) * rdz;
        const T svk = (c.vx[k] - c.vx[k - 1]) * rdz;
        s2l = (suk - hgamu / c.hpbl - ufxpblk[k]) * suk + (svk - hgamv / c.hpbl - vfxpblk[k]) * svk;
      }
      s2l = c_max(s2l, epsgm);
      s2[k] = s2l;
      const T tem = (c.tx[k] + c.tx[k - 1]) * T(0.5);
      const T thm = (thx[k] + thx[k - 1]) * T(0.5);
      const T a = thm * ep1;
      const T b = (elocp / tem - T(1.) - ep1) * thm;
      T ghl = (dth[k] * ((c.qvx[k] + c.qvx[k - 1] + qcxl[k] + qcxl[k - 1]) * (T(0.5) * ep1) + T(1.)) +
               (c.qvx[k] - c.qvx[k - 1] + qcxl[k] - qcxl[k - 1]) * a + (qcxl[k] - qcxl[k - 1]) * b) *
              rdz;  // dtheta/dz
      if (pblflg && k <= lpbl) ghl = ghl - mfk[k] - (hgamq / c.hpbl + qfxpblk[k]) * a;
      if (abs(ghl) <= epsgh) ghl = epsgh;
      en2[k] = ghl * gm / thm;  // n**2
      gh[k] = ghl;
      rig[k] = en2[k] / s2l;
    }
    // the maximum mixing lengths and the level of the PBL top
    for (int k = kte; k >= kts + 1; --k) {
      const T s2l = s2[k];
      const T ghl = gh[k];
      if (ghl >= epsgh) {
        if (s2l / ghl <= requ) {
          elm[k] = epsl;
        } else {
          const T aubr = (aubm * s2l + aubh * ghl) * ghl;
          const T bubr = bubm * s2l + bubh * ghl;
          const T qol2st = (-T(0.5) * bubr + sqrt(bubr * bubr * T(0.25) - aubr * cubr)) * rcubr;
          const T eloq2x = T(1.) / qol2st;
          elm[k] = c_max(sqrt(eloq2x * q2xk[k]), epsl);
        }
      } else {
        const T aden = (adnm * s2l + adnh * ghl) * ghl;
        const T bden = bdnm * s2l + bdnh * ghl;
        const T qol2un = -T(0.5) * bden + sqrt(bden * bden * T(0.25) - aden);
        const T eloq2x = T(1.) / (qol2un + epsru);  // repsr1/qol2un
        elm[k] = c_max(sqrt(eloq2x * q2xk[k]), epsl);
      }
    }
    for (int k = lpbl; k >= lmh; --k) q1[k] = sqrt(q2xk[k]);
    T szq = T(0.), sq = T(0.);
    for (int k = kte; k >= kts + 1; --k) {
      const T qdzl = (q1[k] + q1[k - 1]) * (zq[k] - zq[k - 1]);
      szq = (zq[k] + zq[k - 1] - zq[lmh] - zq[lmh]) * qdzl + szq;
      sq = qdzl + sq;
    }
    // the asymptotic l of the Blackadar formula
    T el0 = c_min(el0max, alph * szq * T(0.5) / sq);
    el0 = c_max(el0, el0min);
    // above the PBL top
    const int lpblm = lpbl + 1 < kte ? lpbl + 1 : kte;
    for (int k = kte; k >= lpblm; --k) {
      el[k] = (zq[k + 1] - zq[k - 1]) * elfc;
      rel[k] = el[k] / elm[k];
    }
    // inside the PBL
    epshol = c_min(T(0.0), epshol);
    const T ckp = elcbl * libm::pow(T(1.0) - T(8.0) * epshol, T(1.) / T(3.));
    if (lpbl > lmh) {
      for (int k = lpbl; k >= lmh + 1; --k) {
        T vkrmz = (zq[k] - zq[lmh]) * karman;
        if (pblflg) {
          vkrmz = ckp * (zq[k] - zq[lmh]) * karman;
          el[k] = vkrmz / (vkrmz / el0 + T(1.));
        } else {
          el[k] = vkrmz / (vkrmz / el0 + T(1.));
        }
        rel[k] = el[k] / elm[k];
      }
    }
    for (int k = lpbl - 1; k >= lmh + 2; --k) {
      const T srel = c_min(((rel[k - 1] + rel[k + 1]) * T(0.5) + rel[k]) * T(0.5), rel[k]);
      el[k] = c_max(srel * elm[k], epsl);
    }
    // the mixing length of the QNSE model in the stable case
    const T f = c_max(c.corf, eps1);
    const T rlambda = f / (blckdr * c.ust);
    for (int k = kte; k >= kts + 1; --k) {
      if (en2[k] >= T(0.0)) {  // stable case
        const T vkrmz = (zq[k] - zq[lmh]) * karman;
        const T rlb = rlambda + T(1.) / vkrmz;
        const T rln = sqrt(T(2.) * en2[k] / q2xk[k]) / cn;
        el[k] = T(1.) / (rlb + rln);
      }
    }
  }

  // ---- prodq2: the production / dissipation of the TKE
  {
    const T c0 = T(0.55), ceps = T(16.6), gm = T(9.81);
    const T rc02 = T(2.0) / (c0 * c0);
    for (int k = kts + 1; k <= kte; ++k) {
      const T deltaz = T(0.5) * (zq[k + 1] - zq[k - 1]);
      const T s2l = s2[k];
      T q2l = c_max(q2xk[k], epsq2l);
      const T suk = (c.ux[k] - c.ux[k - 1]) / deltaz;
      const T svk = (c.vx[k] - c.vx[k - 1]) / deltaz;
      const T gthvk = (thvx[k] - thvx[k - 1]) / deltaz;
      const T govrthvk = gm / (T(0.5) * (thvx[k] + thvx[k - 1]));
      const T akml = akmk[k];
      const T akhl = akhk[k];
      (void)s2l;
      const T thm = (thx[k] + thx[k - 1]) * T(0.5);
      T pru, prv;
      if (pblflg && k <= kpbl) {
        pru = (akml * (suk - hgamu / c.hpbl - ufxpblk[k])) * suk;
        prv = (akml * (svk - hgamv / c.hpbl - vfxpblk[k])) * svk;
      } else {
        pru = akml * suk * suk;
        prv = akml * svk * svk;
      }
      const T pr = pru + prv;
      T bpr;
      if (pblflg && k <= kpbl) {
        bpr = (akhl * (gthvk - mfk[k] - (hgamq / c.hpbl + qfxpblk[k]) * ep1 * thm)) * govrthvk;
      } else {
        bpr = akhl * gthvk * govrthvk;
      }
      // dissipation
      T disel = c_min(dxy, ceps * el[k]);
      disel = c_max(disel, T(0.01));
      const T dis = libm::pow(q2l, T(1.5)) / disel;
      q2l = q2l + T(2.0) * (pr - bpr - dis) * dt;
      q2xk[k] = c_max(q2l, epsq2l);
    }
    // the lower boundary condition for q2
    q2xk[kts] = c_max(rc02 * c.ust * c.ust, epsq2l);
  }

  // ---- vdifq: the vertical diffusion of the TKE
  {
    const T c_k = T(1.0);
    const T dtdif = dt;
    // vectorised in WRF's build: libmvec's pow in lanes from k = kts+1 (kte - 1 trips)
    for (int k = kts + 1; k <= kte; ++k) {
      const T zak = T(0.5) * (zq[k] + zq[k - 1]);  // zak of vdifq = za(k-1) of the scheme
      zfacentk[k] = vm::pow(zak / c.hpbl, T(3.0), k - (kts + 1), kte - kts);
    }
    for (int k = kte; k >= kts + 2; --k) {
      dtoz[k] = (dtdif + dtdif) / (zq[k + 1] - zq[k - 1]);
      akq[k] = c_k * (akhk[k] / (zq[k + 1] - zq[k - 1]) + akhk[k - 1] / (zq[k] - zq[k - 2]));
      akq[k] = akq[k] * ptke1[k];
      cr[k] = -dtoz[k] * akq[k];
    }
    T akqs = c_k * akhk[kts + 1] / (zq[kts + 2] - zq[kts]);
    akqs = akqs * ptke1[kts + 1];
    cm[kte] = dtoz[kte] * akq[kte] + T(1.);
    rsq2[kte] = q2xk[kte];
    for (int k = kte - 1; k >= kts + 2; --k) {
      const T cf = -dtoz[k] * akq[k + 1] / cm[k + 1];
      cm[k] = -cr[k + 1] * cf + (akq[k + 1] + akq[k]) * dtoz[k] + T(1.);
      rsq2[k] = -rsq2[k + 1] * cf + q2xk[k];
      if (pblflg && k < kpbl) {
        rsq2[k] = rsq2[k] - dtoz[k] * (T(2.0) * hgame2d[k] / c.hpbl) * akq[k + 1] * (zq[k + 1] - zq[k]) +
                  dtoz[k] * (T(2.0) * hgame2d[k - 1] / c.hpbl) * akq[k] * (zq[k] - zq[k - 1]);
        rsq2[k] = rsq2[k] - dtoz[k] * T(2.0) * efxpbl * zfacentk[k + 1] + dtoz[k] * T(2.0) * efxpbl * zfacentk[k];
      }
    }
    const T dtozs = (dtdif + dtdif) / (zq[kts + 2] - zq[kts]);
    const T cf = -dtozs * akq[lmh + 2] / cm[lmh + 2];
    if (pblflg && ((lmh + 1) < kpbl)) {
      q2xk[lmh + 1] = (dtozs * akqs * q2xk[lmh] - rsq2[lmh + 2] * cf + q2xk[lmh + 1] -
                       dtozs * (T(2.0) * hgame2d[lmh + 1] / c.hpbl) * akq[lmh + 2] * (zq[lmh + 2] - zq[lmh + 1]) +
                       dtozs * (T(2.0) * hgame2d[lmh] / c.hpbl) * akqs * (zq[lmh + 1] - zq[lmh]));
      q2xk[lmh + 1] = q2xk[lmh + 1] - dtozs * T(2.0) * efxpbl * zfacentk[lmh + 2] +
                      dtozs * T(2.0) * efxpbl * zfacentk[lmh + 1];
      q2xk[lmh + 1] = q2xk[lmh + 1] / ((akq[lmh + 2] + akqs) * dtozs - cr[lmh + 2] * cf + T(1.));
    } else {
      q2xk[lmh + 1] = (dtozs * akqs * q2xk[lmh] - rsq2[lmh + 2] * cf + q2xk[lmh + 1]) /
                      ((akq[lmh + 2] + akqs) * dtozs - cr[lmh + 2] * cf + T(1.));
    }
    for (int k = lmh + 2; k <= kte; ++k) q2xk[k] = (-cr[k] * q2xk[k - 1] + rsq2[k]) / cm[k];
  }

  // the new TKE and mixing length (el is not defined at kts)
  for (int k = kts; k <= kte; ++k) {
    q2x[k] = c_max(q2xk[k], epsq2l);
    c.tke[k] = T(0.5) * q2x[k];
    if (k != kts) c.el_pbl[k] = el[k];
  }

  // module_bl_shinhong.F (NEED_B4B_DURING_CCPP_TESTING = 1): rthblten = rthblten_hv / pi3d_hv
  for (int k = kts; k <= kte; ++k) c.ttnp[k] = c.ttnp[k] / c.pi2d[k];
}

}  // namespace cppwrf::phys::bl_shinhong
