// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>

#include "core/backend.hpp"
#include "core/field.hpp"
#include "phys/phys_constants.hpp"

namespace cppwrf::phys::ysu {

static constexpr int kMaxLevels = 128;

template <typename T>
CPPWRF_HD inline void tridin_ysu(
    const T* cl,
    const T* cm,
    const T* cu,
    const T* r2,
    T* au,
    T* f2,
    int nz) {
  for (int k = 0; k < nz; ++k) {
    au[k] = static_cast<T>(0.0);
  }

  T fk = static_cast<T>(1.0) / cm[0];
  au[0] = fk * cu[0];
  f2[0] = fk * r2[0];

  for (int k = 1; k < nz - 1; ++k) {
    fk = static_cast<T>(1.0) / (cm[k] - cl[k - 1] * au[k - 1]);
    au[k] = fk * cu[k];
    f2[k] = fk * (r2[k] - cl[k - 1] * f2[k - 1]);
  }

  fk = static_cast<T>(1.0) / (cm[nz - 1] - cl[nz - 2] * au[nz - 2]);
  f2[nz - 1] = fk * (r2[nz - 1] - cl[nz - 2] * f2[nz - 2]);

  for (int k = nz - 2; k >= 0; --k) {
    f2[k] = f2[k] - au[k] * f2[k + 1];
  }
}

template <typename T>
CPPWRF_HD inline void tridi2n(
    const T* cl,
    const T* cm,
    const T* cm1,
    const T* cu,
    const T* r1,
    const T* r2,
    T* au,
    T* f1,
    T* f2,
    int nz) {
  T fk = static_cast<T>(1.0) / cm[0];
  au[0] = fk * cu[0];
  f1[0] = fk * r1[0];

  fk = static_cast<T>(1.0) / cm1[0];
  f2[0] = fk * r2[0];

  for (int k = 1; k < nz - 1; ++k) {
    fk = static_cast<T>(1.0) / (cm[k] - cl[k - 1] * au[k - 1]);
    au[k] = fk * cu[k];
    f1[k] = fk * (r1[k] - cl[k - 1] * f1[k - 1]);
  }

  for (int k = 1; k < nz - 1; ++k) {
    fk = static_cast<T>(1.0) / (cm1[k] - cl[k - 1] * au[k - 1]);
    f2[k] = fk * (r2[k] - cl[k - 1] * f2[k - 1]);
  }

  fk = static_cast<T>(1.0) / (cm[nz - 1] - cl[nz - 2] * au[nz - 2]);
  f1[nz - 1] = fk * (r1[nz - 1] - cl[nz - 2] * f1[nz - 2]);

  fk = static_cast<T>(1.0) / (cm1[nz - 1] - cl[nz - 2] * au[nz - 2]);
  f2[nz - 1] = fk * (r2[nz - 1] - cl[nz - 2] * f2[nz - 2]);

  for (int k = nz - 2; k >= 0; --k) {
    f1[k] = f1[k] - au[k] * f1[k + 1];
    f2[k] = f2[k] - au[k] * f2[k + 1];
  }
}

template <typename T>
CPPWRF_HD inline void get_pblh(
    int nz,
    T& zi,
    const T* thetav1d,
    const T* qke1d,
    const T* zw1d,
    const T* dz1d,
    T landsea) {
  using std::tanh;

  constexpr T sbl_lim = static_cast<T>(200.0);
  constexpr T sbl_damp = static_cast<T>(400.0);

  int k = 1;
  int kthv = 0;
  int ktke = 0;
  T maxqke = static_cast<T>(0.0);
  T minthv = static_cast<T>(9.e9);

  while (k < nz && zw1d[k] <= static_cast<T>(500.0)) {
    T qtke = c_max(qke1d[k], static_cast<T>(0.0));
    if (maxqke < qtke) {
      maxqke = qtke;
      ktke = k;
    }
    if (minthv > thetav1d[k]) {
      minthv = thetav1d[k];
      kthv = k;
    }
    k++;
  }

  T tkeeps = maxqke / static_cast<T>(40.0);
  tkeeps = c_max(tkeeps, static_cast<T>(0.025));
  tkeeps = c_min(tkeeps, static_cast<T>(0.25));

  T delt_thv = ((landsea - static_cast<T>(1.5)) >= static_cast<T>(0.0)) ? static_cast<T>(0.75) : static_cast<T>(1.5);

  // bl_ysu.F90 get_pblh: the exit safeguard "if (k .eq. kte-1) zi = zw1d(kts+1)" (0-based k == nz-2) replaces
  // also a height found at that pass
  zi = static_cast<T>(0.0);
  k = kthv + 1;
  while (zi == static_cast<T>(0.0) && k < nz) {
    if (thetav1d[k] >= (minthv + delt_thv)) {
      zi = zw1d[k] - dz1d[k - 1] *
           c_min((thetav1d[k] - (minthv + delt_thv)) / c_max(thetav1d[k] - thetav1d[k - 1], static_cast<T>(1e-6)), static_cast<T>(1.0));
    }
    k++;
    if (k == nz - 2) zi = zw1d[1];
  }
  if (zi == static_cast<T>(0.0)) zi = zw1d[1];

  T pblh_tke = static_cast<T>(0.0);
  k = ktke + 1;
  while (pblh_tke == static_cast<T>(0.0) && k < nz) {
    T qtke = c_max(qke1d[k] / static_cast<T>(2.0), static_cast<T>(0.0));
    T qtkem1 = c_max(qke1d[k - 1] / static_cast<T>(2.0), static_cast<T>(0.0));
    if (qtke <= tkeeps) {
      pblh_tke = zw1d[k] - dz1d[k - 1] *
                 c_min((tkeeps - qtke) / c_max(qtkem1 - qtke, static_cast<T>(1e-6)), static_cast<T>(1.0));
      pblh_tke = c_max(pblh_tke, zw1d[1]);
    }
    k++;
    if (k == nz - 2) pblh_tke = zw1d[1];
  }
  if (pblh_tke == static_cast<T>(0.0)) pblh_tke = zw1d[1];

  T wt = static_cast<T>(0.5) * libm::tanh((zi - sbl_lim) / sbl_damp) + static_cast<T>(0.5);
  zi = pblh_tke * (static_cast<T>(1.0) - wt) + zi * wt;
}

// How YSUKernel::compute runs a column. ThreadPar: the whole column on the calling thread, every loop in order (the
// CPU builds and the HIP / fallback GPU kernel). WarpPar (CUDA): one warp per column, the column arrays in the block's
// shared memory. A loop whose iterations are independent in WRF (each element written from values computed before the
// loop) runs its iterations over the lanes; every order-dependent part (the zq sum, the tridiagonal set-ups and solves,
// the surface flux sums, the update of u10 / v10) runs on lane 0; the scalar code runs on every lane alike (the same
// values: every lane reads the same data) and keeps its results in lane-local scalars (hpbl, delta, wstar): every store
// to a 2D output (the surface sums, hpbl, delta, wstar, u10, v10, kpbl) is made by lane 0 inside serial. Each value is computed by the same expression from the same operands in
// either case. kYsuArrays: the column arrays (MaxLevels + 1 values each).
constexpr int kYsuArrays = 28;
struct ThreadPar {
  static constexpr bool kWarp = false;
  template <class F> CPPWRF_HD void loop(int k0, int k1, F&& f) const {
    for (int k = k0; k < k1; ++k) f(k);
  }
  template <class F> CPPWRF_HD void serial(F&& f) const { f(); }
};
#if defined(CPPWRF_USE_CUDA) && defined(__CUDACC__)
struct WarpPar {
  static constexpr bool kWarp = true;
  int lane;
  real* shared;  // kYsuArrays * (MaxLevels + 1) values of this warp's column
  template <class F> __device__ void loop(int k0, int k1, F&& f) const {
    for (int k = k0 + lane; k < k1; k += 32) f(k);
    __syncwarp();
  }
  template <class F> __device__ void serial(F&& f) const {
    if (lane == 0) f();
    __syncwarp();
  }
};
#endif

struct YSUKernel {
  // 3D atmosphere inputs
  View3<const real> ux;
  View3<const real> vx;
  View3<const real> tx;
  View3<const real> qvx;
  View3<const real> qcx;
  View3<const real> qix;
  View3<const real> p2d;
  View3<const real> p2di;
  View3<const real> pi2d;
  View3<const real> dz8w2d;
  View3<const real> rthraten;

  // 2D surface state
  View2<const real> psfcpa;
  View2<const real> znt;
  View2<const real> ust;
  View2<const real> psim;
  View2<const real> psih;
  View2<const real> xland;
  View2<const real> hfx;
  View2<const real> qfx;
  View2<const real> wspd;
  View2<const real> br;
  View2<real> u10;
  View2<real> v10;
  View2<const real> uox;
  View2<const real> vox;
  View2<const real> ctopo;
  View2<const real> ctopo2;

  // 3D tendencies and diagnostics output
  View3<real> utnp;
  View3<real> vtnp;
  View3<real> ttnp;
  View3<real> qvtnp;
  View3<real> qctnp;
  View3<real> qitnp;
  View3<real> exch_hx;
  View3<real> exch_mx;

  // 2D diagnostics output
  View2<real> hpbl;
  View2<int> kpbl1d;
  View2<real> wstar;
  View2<real> delta;
  View2<real> dusfc;
  View2<real> dvsfc;
  View2<real> dtsfc;
  View2<real> dqsfc;

  // Parameters
  real dt;
  int nz;
  bool f_qc;
  bool f_qi;
  bool ysu_topdown_pblmix;
  bool have_surface_diag;

  real cp;
  real g;
  real rovcp;
  real rd;
  real rovg;
  real ep1;
  real ep2;
  real karman;
  real xlv;
  real rv;

  CPPWRF_HD void operator()(int i, int j) const { compute<kMaxLevels>(i, j); }

  template <int MaxLevels = kMaxLevels, class P = ThreadPar>
  CPPWRF_HD void compute(int i, int j, const P& par = P{}) const {
    using std::abs;
    using std::exp;
    using std::pow;
    using std::sqrt;

    // Physical constants from WRF bl_ysu.F90 lines 141-155
    constexpr real xkzminm = real(0.1);
    constexpr real xkzminh = real(0.01);
    constexpr real xkzmax = real(1000.0);
    constexpr real rimin = real(-100.0);
    constexpr real rlam = real(30.0);
    constexpr real prmin = real(0.25);
    constexpr real prmax = real(4.0);
    constexpr real brcr_ub = real(0.0);
    constexpr real brcr_sb = real(0.25);
    constexpr real cori = real(1.e-4);
    constexpr real afac = real(6.8);
    constexpr real bfac = real(6.8);
    constexpr real pfac = real(2.0);
    constexpr real pfac_q = real(2.0);
    constexpr real phifac = real(8.0);
    constexpr real sfcfrac = real(0.1);
    constexpr real d1 = real(0.02);
    constexpr real d2 = real(0.05);
    constexpr real d3 = real(0.001);
    constexpr real h1 = real(0.33333335);
    constexpr real h2 = real(0.6666667);
    constexpr real zfmin = real(1.e-8);
    constexpr real aphi5 = real(5.0);
    constexpr real aphi16 = real(16.0);
    constexpr real tmin = real(1.e-2);
    constexpr real gamcrt = real(3.0);
    constexpr real gamcrq = real(2.e-3);
    constexpr int imvdif = 1;
    constexpr real rcl = real(1.0);

    const real cont = cp / g;
    const real conq = xlv / g;
    const real conw = real(1.0) / g;
    const real conwrc = conw * sqrt(rcl);
    const real conpr = bfac * karman * sfcfrac;
    const real dtstep = dt;
    const real dt2 = real(2.0) * dtstep;
    const real rdt = real(1.0) / dt2;

    // Local column scratch arrays: kYsuArrays of MaxLevels + 1 values, on the thread (ThreadPar) or in the warp's
    // shared memory (WarpPar)
    constexpr int ML1 = MaxLevels + 1;
    real local_buf[P::kWarp ? 1 : kYsuArrays * ML1];
    real* const buf = [&]() -> real* {
      if constexpr (P::kWarp) return par.shared;
      else return local_buf;
    }();
    real* const zq = buf + 0 * ML1;
    real* const za = buf + 1 * ML1;
    real* const dzq = buf + 2 * ML1;
    real* const del = buf + 3 * ML1;
    real* const dza = buf + 4 * ML1;
    real* const rhox2 = buf + 5 * ML1;
    real* const thx = buf + 6 * ML1;
    real* const thvx = buf + 7 * ML1;
    real* const thlix = buf + 8 * ML1;
    real* const qcxl = buf + 9 * ML1;
    real* const qixl = buf + 10 * ML1;
    real* const xkzm = buf + 11 * ML1;
    real* const xkzh = buf + 12 * ML1;
    real* const xkzq = buf + 13 * ML1;
    real* const xkzml = buf + 14 * ML1;
    real* const xkzhl = buf + 15 * ML1;
    real* const zfacent = buf + 16 * ML1;
    real* const entfac = buf + 17 * ML1;
    real* const au = buf + 18 * ML1;
    real* const al = buf + 19 * ML1;
    real* const ad = buf + 20 * ML1;
    real* const f1 = buf + 21 * ML1;
    real* const f2 = buf + 22 * ML1;
    real* const r1 = buf + 23 * ML1;
    real* const r2 = buf + 24 * ML1;
    real* const cu = buf + 25 * ML1;
    real* const ad1 = buf + 26 * ML1;
    real* const tke_ysu = buf + 27 * ML1;

    // Hydrometeor flags (WRF lines 390-416)
    par.loop(0, nz, [&](int k) {
      qcxl[k] = f_qc ? qcx(i, j, k) : real(0.0);
      qixl[k] = f_qi ? qix(i, j, k) : real(0.0);
      thx[k] = tx(i, j, k) / pi2d(i, j, k);
      thlix[k] = (tx(i, j, k) - xlv * qcxl[k] / cp - real(2.834e6) * qixl[k] / cp) / pi2d(i, j, k);
      real tvcon = real(1.0) + ep1 * qvx(i, j, k);
      thvx[k] = thx[k] * tvcon;
    });

    real uoxl = uox.p ? uox(i, j) : real(0.0);
    real voxl = vox.p ? vox(i, j) : real(0.0);

    real tvcon0 = real(1.0) + ep1 * qvx(i, j, 0);
    real rhox = psfcpa(i, j) / (rd * tx(i, j, 0) * tvcon0);
    real govrth = g / thx[0];

    // Height of levels (WRF lines 507-535)
    par.serial([&] {  // the running sum, in order
      zq[0] = real(0.0);
      for (int k = 0; k < nz; ++k) zq[k + 1] = dz8w2d(i, j, k) + zq[k];
    });
    par.loop(0, nz, [&](int k) {
      real tvcon = real(1.0) + ep1 * qvx(i, j, k);
      rhox2[k] = p2d(i, j, k) / (rd * tx(i, j, k) * tvcon);
      za[k] = real(0.5) * (zq[k] + zq[k + 1]);
      dzq[k] = zq[k + 1] - zq[k];
      del[k] = p2di(i, j, k) - p2di(i, j, k + 1);
    });

    par.loop(0, nz, [&](int k) { dza[k] = k == 0 ? za[0] : za[k] - za[k - 1]; });

    // Initialize exchange coefficients and scratch arrays (WRF lines 538-592)
    par.loop(0, nz, [&](int k) {
      exch_hx(i, j, k) = real(0.0);
      exch_mx(i, j, k) = real(0.0);
      xkzh[k] = real(0.0);
      xkzhl[k] = real(0.0);
      xkzm[k] = real(0.0);
      xkzml[k] = real(0.0);
      xkzq[k] = real(0.0);
    });

    real wspd1 = sqrt((ux(i, j, 0) - uoxl) * (ux(i, j, 0) - uoxl) + (vx(i, j, 0) - voxl) * (vx(i, j, 0) - voxl)) + real(1.e-9);

    real bfxpbl = real(0.0);
    real hfxpbl = real(0.0);
    real qfxpbl = real(0.0);
    real ufxpbl = real(0.0);
    real vfxpbl = real(0.0);
    real hgamu = real(0.0);
    real hgamv = real(0.0);
    real delta_c = real(0.0);  // delta, hpbl, wstar: on every lane, stored once at the end (lane 0)
    real wstar3_2 = real(0.0);

    if (have_surface_diag) {
      par.serial([&] {
        dusfc(i, j) = real(0.0);
        dvsfc(i, j) = real(0.0);
        dtsfc(i, j) = real(0.0);
        dqsfc(i, j) = real(0.0);
      });
    }

    real hgamt = real(0.0);
    real hgamq = real(0.0);
    real wscale = real(0.0);
    int kpbl = 0;  // 0-based in C++ (Fortran kpbl = 1)
    real hpbl_c = zq[0];
    real zl1 = za[0];
    real thermal = thvx[0];
    real thermalli = thlix[0];
    bool pblflg = true;
    bool sfcflg = true;
    real sflux = hfx(i, j) / rhox / cp + qfx(i, j) / rhox * ep1 * thx[0];
    if (br(i, j) > real(0.0)) sfcflg = false;

    // First guess of PBL height (WRF lines 618-649)
    bool stable = false;
    real brup = br(i, j);
    real brdn = brup;
    real brcr = brcr_ub;

    for (int k = 1; k < nz; ++k) {
      if (!stable) {
        brdn = brup;
        real spdk2 = c_max(ux(i, j, k) * ux(i, j, k) + vx(i, j, k) * vx(i, j, k), real(1.0));
        brup = (thvx[k] - thermal) * (g * za[k] / thvx[0]) / spdk2;
        kpbl = k;
        stable = (brup > brcr);
      }
    }

    real brint = real(0.0);
    if (brdn >= brcr) {
      brint = real(0.0);
    } else if (brup <= brcr) {
      brint = real(1.0);
    } else {
      brint = (brcr - brdn) / (brup - brdn);
    }
    hpbl_c = za[kpbl - 1] + brint * (za[kpbl] - za[kpbl - 1]);
    if (hpbl_c < zq[1]) kpbl = 0;
    if (kpbl <= 0) pblflg = false;

    // Similarity functions and scales (WRF lines 650-679)
    real fm_val = psim(i, j);
    real fh_val = psih(i, j);
    real zol1 = c_max(br(i, j) * fm_val * fm_val / fh_val, rimin);
    if (sfcflg) {
      zol1 = c_min(zol1, -zfmin);
    } else {
      zol1 = c_max(zol1, zfmin);
    }
    real hol1 = zol1 * hpbl_c / zl1 * sfcfrac;
    real phim, phih, wstar3, wstar_c;
    if (sfcflg) {
      phim = libm::pow(real(1.0) - aphi16 * hol1, real(-1.0 / 4.0));
      phih = libm::pow(real(1.0) - aphi16 * hol1, real(-1.0 / 2.0));
      real bfx0 = c_max(sflux, real(0.0));
      wstar3 = govrth * bfx0 * hpbl_c;
      wstar_c = libm::pow(wstar3, h1);
    } else {
      phim = real(1.0) + aphi5 * hol1;
      phih = phim;
      wstar_c = real(0.0);
      wstar3 = real(0.0);
    }
    real ust3 = libm::pow(ust(i, j), real(3.0));
    wscale = libm::pow(ust3 + phifac * karman * wstar3 * real(0.5), h1);
    wscale = c_min(wscale, ust(i, j) * aphi16);
    wscale = c_max(wscale, ust(i, j) / aphi5);

    // Thermal estimation under unstable conditions (WRF lines 683-700)
    if (sfcflg && sflux > real(0.0)) {
      real gamfac = bfac / rhox / wscale;
      hgamt = c_min(gamfac * hfx(i, j) / cp, gamcrt);
      hgamq = c_min(gamfac * qfx(i, j), gamcrq);
      real vpert = (hgamt + ep1 * thx[0] * hgamq) / bfac * afac;
      thermal = thermal + c_max(vpert, real(0.0)) * c_min(za[0] / (sfcfrac * hpbl_c), real(1.0));
      thermalli = thermalli + c_max(vpert, real(0.0)) * c_min(za[0] / (sfcfrac * hpbl_c), real(1.0));
      hgamt = c_max(hgamt, real(0.0));
      hgamq = c_max(hgamq, real(0.0));
      brint = real(-15.9) * ust(i, j) * ust(i, j) / wspd(i, j) * wstar3 / libm::pow(wscale, real(4.0));
      hgamu = brint * ux(i, j, 0);
      hgamv = brint * vx(i, j, 0);
    } else {
      pblflg = false;
    }

    // Enhance PBL height by considering thermal (WRF lines 703-729)
    if (pblflg) {
      kpbl = 0;
      hpbl_c = zq[0];
      stable = false;
      brup = br(i, j);
      brcr = brcr_ub;

      for (int k = 1; k < nz; ++k) {
        if (!stable && pblflg) {
          brdn = brup;
          real spdk2 = c_max(ux(i, j, k) * ux(i, j, k) + vx(i, j, k) * vx(i, j, k), real(1.0));
          brup = (thvx[k] - thermal) * (g * za[k] / thvx[0]) / spdk2;
          kpbl = k;
          stable = (brup > brcr);
        }
      }
    }

    // Enhance PBL by theta-li (WRF lines 732-753): for every column, also those with
    // pblflg = .false. (it can switch pblflg on), starting from the first-guess kpbl
    if (ysu_topdown_pblmix) {
      int kpblold = kpbl;
      bool definebrup = false;
      for (int k = kpblold; k < nz - 1; ++k) {
        real spdk2 = c_max(ux(i, j, k) * ux(i, j, k) + vx(i, j, k) * vx(i, j, k), real(1.0));
        real bruptmp = (thlix[k] - thermalli) * (g * za[k] / thlix[0]) / spdk2;
        stable = (bruptmp >= brcr);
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

    if (pblflg) {
      if (brdn >= brcr) {
        brint = real(0.0);
      } else if (brup <= brcr) {
        brint = real(1.0);
      } else {
        brint = (brcr - brdn) / (brup - brdn);
      }
      // kpbl = 0 (the first unstable level of the theta-li loop is its last, kte-1): WRF reads za(i, 0), below
      // its kts:kte array; the ground (0) instead, which gives hpbl < zq(2) and kpbl = 0 as below
      const real za_below = kpbl > 0 ? za[kpbl - 1] : real(0.0);
      hpbl_c = za_below + brint * (za[kpbl] - za_below);
      if (hpbl_c < zq[1]) kpbl = 0;
      if (kpbl <= 0) pblflg = false;
    }

    // Stable boundary layer (WRF lines 772-826)
    if (!sfcflg && hpbl_c < zq[1]) {
      brup = br(i, j);
      stable = false;
    } else {
      stable = true;
    }

    real brcr_sbro = real(0.0);
    if (!stable && (xland(i, j) - real(1.5)) >= real(0.0)) {
      real wspd10 = sqrt(u10(i, j) * u10(i, j) + v10(i, j) * v10(i, j));
      real ross = wspd10 / (cori * znt(i, j));
      brcr_sbro = c_min(real(0.16) * libm::pow(real(1.e-7) * ross, real(-0.18)), real(0.3));
    }

    if (!stable) {
      if ((xland(i, j) - real(1.5)) >= real(0.0)) {
        brcr = brcr_sbro;
      } else {
        brcr = brcr_sb;
      }

      for (int k = 1; k < nz; ++k) {
        if (!stable) {
          brdn = brup;
          real spdk2 = c_max(ux(i, j, k) * ux(i, j, k) + vx(i, j, k) * vx(i, j, k), real(1.0));
          brup = (thvx[k] - thermal) * (g * za[k] / thvx[0]) / spdk2;
          kpbl = k;
          stable = (brup > brcr);
        }
      }

      if (!sfcflg && hpbl_c < zq[1]) {
        if (brdn >= brcr) {
          brint = real(0.0);
        } else if (brup <= brcr) {
          brint = real(1.0);
        } else {
          brint = (brcr - brdn) / (brup - brdn);
        }
        hpbl_c = za[kpbl - 1] + brint * (za[kpbl] - za[kpbl - 1]);
        if (hpbl_c < zq[1]) kpbl = 0;
        if (kpbl <= 0) pblflg = false;
      }
    }

    // Entrainment parameters (WRF lines 830-925)
    bool cloudflg = false;
    real wm2 = real(0.0);
    real we = real(0.0);
    real dthvx = real(0.0);

    if (pblflg) {
      int k = kpbl - 1;
      real wm3 = wstar3 + real(5.0) * ust3;
      wm2 = libm::pow(wm3, h2);
      bfxpbl = real(-0.15) * thvx[0] / g * wm3 / hpbl_c;
      dthvx = c_max(thvx[k + 1] - thvx[k], tmin);
      we = c_max(bfxpbl / dthvx, -sqrt(wm2));

      if ((qcxl[k] + qixl[k]) > real(0.01e-3) && ysu_topdown_pblmix) {
        if (kpbl >= 1) {
          cloudflg = true;
          real templ = thlix[k] * libm::pow(p2di(i, j, k + 1) / real(100000.0), rovcp);
          real rvls = real(100.0) * real(6.112) * libm::exp(real(17.67) * (templ - real(273.16)) / (templ - real(29.65))) * (ep2 / p2di(i, j, k + 1));
          real temps = templ + ((qvx(i, j, k) + qcxl[k]) - rvls) / (cp / xlv + ep2 * xlv * rvls / (rd * (templ * templ)));  // rd*templ**2
          rvls = real(100.0) * real(6.112) * libm::exp(real(17.67) * (temps - real(273.15)) / (temps - real(29.65))) * (ep2 / p2di(i, j, k + 1));
          real rcldb = c_max((qvx(i, j, k) + qcxl[k]) - rvls, real(0.0));

          // WRF reads level k+2 unguarded (past the column when kpbl reaches the top); clamped here
          const int k2 = k + 2 < nz ? k + 2 : nz - 1;
          real dthvx_cloud = (thlix[k2] + thx[k2] * ep1 * (qvx(i, j, k2) + qcxl[k2])) -
                             (thlix[k] + thx[k] * ep1 * (qvx(i, j, k) + qcxl[k]));
          dthvx_cloud = c_max(dthvx_cloud, real(0.1));
          real tmp1 = xlv / cp * rcldb / (pi2d(i, j, k) * dthvx_cloud);
          real ent_eff = c_min(real(0.2) * real(8.0) * tmp1, real(0.4));

          real radsum = real(0.0);
          for (int kk = 0; kk <= kpbl - 1; ++kk) {
            real radflux = rthraten(i, j, kk) * pi2d(i, j, kk);
            radflux = radflux * cp / g * (p2di(i, j, kk) - p2di(i, j, kk + 1));
            if (radflux < real(0.0)) radsum = abs(radflux) + radsum;
          }
          radsum = c_max(radsum, real(0.0));

          real bfx0 = c_max(sflux, real(0.0));
          wm3 = (govrth * bfx0 * hpbl_c) + real(5.0) * ust3;
          wm2 = libm::pow(wm3, h2);
          bfxpbl = real(-0.15) * thvx[0] / g * wm3 / hpbl_c;
          dthvx = c_max(thvx[k + 1] - thvx[k], tmin);
          we = c_max(bfxpbl / dthvx, -sqrt(wm2));

          bfx0 = c_max(radsum / rhox2[k] / cp, real(0.0));
          wm3 = (g / thvx[k] * bfx0 * hpbl_c);
          wm2 = wm2 + libm::pow(wm3, h2);
          bfxpbl = -ent_eff * bfx0;
          dthvx = c_max(thvx[k + 1] - thvx[k], real(0.1));
          we = we + c_max(bfxpbl / dthvx, -sqrt(libm::pow(wm3, h2)));

          wstar3_2 = (g / thvx[k] * bfx0 * hpbl_c);
          wscale = libm::pow(ust3 + phifac * karman * (wstar3 + wstar3_2) * real(0.5), h1);
          wscale = c_min(wscale, ust(i, j) * aphi16);
          wscale = c_max(wscale, ust(i, j) / aphi5);
          real gamfac = bfac / rhox / wscale;
          hgamt = c_min(gamfac * hfx(i, j) / cp, gamcrt);
          hgamq = c_min(gamfac * qfx(i, j), gamcrq);
          gamfac = bfac / rhox2[k] / wscale;
          real hgamt2_k = c_min(gamfac * radsum / cp, gamcrt);
          hgamt = c_max(hgamt, real(0.0)) + c_max(hgamt2_k, real(0.0));
          brint = real(-15.9) * ust(i, j) * ust(i, j) / wspd(i, j) * (wstar3 + wstar3_2) / libm::pow(wscale, real(4.0));
          hgamu = brint * ux(i, j, 0);
          hgamv = brint * vx(i, j, 0);
        }
      }

      real prpbl = real(1.0);
      real dthx = c_max(thx[k + 1] - thx[k], tmin);
      real dqx = c_min(qvx(i, j, k + 1) - qvx(i, j, k), real(0.0));
      hfxpbl = we * dthx;
      qfxpbl = we * dqx;

      real dux = ux(i, j, k + 1) - ux(i, j, k);
      real dvx = vx(i, j, k + 1) - vx(i, j, k);
      if (dux > tmin) {
        ufxpbl = c_max(prpbl * we * dux, -ust(i, j) * ust(i, j));
      } else if (dux < -tmin) {
        ufxpbl = c_min(prpbl * we * dux, ust(i, j) * ust(i, j));
      } else {
        ufxpbl = real(0.0);
      }

      if (dvx > tmin) {
        vfxpbl = c_max(prpbl * we * dvx, -ust(i, j) * ust(i, j));
      } else if (dvx < -tmin) {
        vfxpbl = c_min(prpbl * we * dvx, ust(i, j) * ust(i, j));
      } else {
        vfxpbl = real(0.0);
      }

      real delb = govrth * d3 * hpbl_c;
      delta_c = c_min(d1 * hpbl_c + d2 * wm2 / delb, real(100.0));
    }

    // Entrainment factor entfac (WRF lines 927-935)
    par.loop(0, nz, [&](int k) {
      if (pblflg && k >= kpbl) {
        real ratio = (zq[k + 1] - hpbl_c) / delta_c;
        entfac[k] = ratio * ratio;
      } else {
        entfac[k] = real(1.e30);
      }
    });

    // Diffusion coefficients below PBL (WRF lines 939-979)
    par.loop(0, nz, [&](int k) {
      if (k < kpbl) {
        real zfac_k = c_min(c_max(real(1.0) - (zq[k + 1] - zl1) / (hpbl_c - zl1), zfmin), real(1.0));
        zfacent[k] = libm::pow(real(1.0) - zfac_k, real(3.0));
        real wscalek_k = libm::pow(ust3 + phifac * karman * wstar3 * (real(1.0) - zfac_k), h1);
        real wscalek2_k = libm::pow(phifac * karman * wstar3_2 * zfac_k, h1);

        real prfac, prfac2, prnumfac;
        if (sfcflg) {
          prfac = conpr;
          prfac2 = real(15.9) * (wstar3 + wstar3_2) / ust3 / (real(1.0) + real(4.0) * karman * (wstar3 + wstar3_2) / ust3);
          real term = c_max(zq[k + 1] - sfcfrac * hpbl_c, real(0.0));
          prnumfac = -(real(3.0) * (term * term) / (hpbl_c * hpbl_c));  // -3.*x**2./hpbl**2.
        } else {
          prfac = real(0.0);
          prfac2 = real(0.0);
          prnumfac = real(0.0);
          real phim8z = real(1.0) + aphi5 * zol1 * zq[k + 1] / zl1;
          wscalek_k = ust(i, j) / phim8z;
          wscalek_k = c_max(wscalek_k, real(0.001));
        }

        real prnum0 = (phih / phim + prfac);
        prnum0 = c_max(c_min(prnum0, prmax), prmin);
        // zfac**pfac and (1 - zfac)**pfac with the parameter pfac = 2.0: gfortran (and gcc for the CPU build) folds
        // pow(x, 2.0) into x * x, which the CUDA FP64 build computes too (rpow2c; device code has no constant folding)
        static_assert(pfac == real(2.0));
        xkzm[k] = wscalek_k * karman * zq[k + 1] * rpow2c(zfac_k) +
                  wscalek2_k * karman * (hpbl_c - zq[k + 1]) * rpow2c(real(1.0) - zfac_k);

        if (k == kpbl - 1 && cloudflg && we < real(0.0)) {
          xkzm[k] = real(0.0);
        }

        real prnum = real(1.0) + (prnum0 - real(1.0)) * libm::exp(prnumfac);
        xkzq[k] = xkzm[k] / prnum * libm::pow(zfac_k, pfac_q - pfac);
        prnum0 = prnum0 / (real(1.0) + prfac2 * karman * sfcfrac);
        prnum = real(1.0) + (prnum0 - real(1.0)) * libm::exp(prnumfac);
        xkzh[k] = xkzm[k] / prnum;
        xkzm[k] = xkzm[k] + xkzminm;
        xkzh[k] = xkzh[k] + xkzminh;
        xkzq[k] = xkzq[k] + xkzminh;
        xkzm[k] = c_min(xkzm[k], xkzmax);
        xkzh[k] = c_min(xkzh[k], xkzmax);
        xkzq[k] = c_min(xkzq[k], xkzmax);
      }
    });

    // Diffusion coefficients in free atmosphere over PBL (WRF lines 983-1029)
    par.loop(0, nz - 1, [&](int k) {
      if (k >= kpbl) {
        real du = ux(i, j, k + 1) - ux(i, j, k);
        real dv = vx(i, j, k + 1) - vx(i, j, k);
        real ss = (du * du + dv * dv) / (dza[k + 1] * dza[k + 1]) + real(1.e-9);
        real govrthv = g / (real(0.5) * (thvx[k + 1] + thvx[k]));
        real ri = govrthv * (thvx[k + 1] - thvx[k]) / (ss * dza[k + 1]);

        if (imvdif == 1) {
          if ((qcxl[k] + qixl[k]) > real(0.01e-3) && (qcxl[k + 1] + qixl[k + 1]) > real(0.01e-3)) {
            real qmean = real(0.5) * (qvx(i, j, k) + qvx(i, j, k + 1));
            real tmean = real(0.5) * (tx(i, j, k) + tx(i, j, k + 1));
            real alph = xlv * qmean / rd / tmean;
            real chi = xlv * xlv * qmean / cp / rv / tmean / tmean;
            ri = (real(1.0) + alph) * (ri - g * g / ss / tmean / cp * ((chi - alph) / (real(1.0) + chi)));
          }
        }

        real zk = karman * zq[k + 1];
        real rlamdz = c_min(c_max(real(0.1) * dza[k + 1], rlam), real(300.0));
        rlamdz = c_min(dza[k + 1], rlamdz);
        real rl2 = (zk * rlamdz / (rlamdz + zk)) * (zk * rlamdz / (rlamdz + zk));
        real dk = rl2 * sqrt(ss);

        if (ri < real(0.0)) {
          ri = c_max(ri, rimin);
          real sri = sqrt(-ri);
          xkzm[k] = dk * (real(1.0) + real(8.0) * (-ri) / (real(1.0) + real(1.746) * sri));
          xkzh[k] = dk * (real(1.0) + real(8.0) * (-ri) / (real(1.0) + real(1.286) * sri));
        } else {
          xkzh[k] = dk / ((real(1.0) + real(5.0) * ri) * (real(1.0) + real(5.0) * ri));
          real prnum = real(1.0) + real(2.1) * ri;
          prnum = c_min(prnum, prmax);
          xkzm[k] = xkzh[k] * prnum;
        }

        xkzm[k] = xkzm[k] + xkzminm;
        xkzh[k] = xkzh[k] + xkzminh;
        xkzm[k] = c_min(xkzm[k], xkzmax);
        xkzh[k] = c_min(xkzh[k], xkzmax);
        xkzml[k] = xkzm[k];
        xkzhl[k] = xkzh[k];
      }
    });

    // =========================================================================
    // Heat tridiagonal system (WRF lines 1033-1112)
    // =========================================================================
    par.loop(0, nz, [&](int k) {
      au[k] = real(0.0);
      al[k] = real(0.0);
      ad[k] = real(0.0);
      f1[k] = real(0.0);
    });

    par.serial([&] {  // f1 and ad of level k + 1 are set at k and changed at k + 1: in order
    ad[0] = real(1.0);
    f1[0] = thx[0] - real(300.0) + hfx(i, j) / cont / del[0] * dt2;

    for (int k = 0; k < nz - 1; ++k) {
      real dtodsd = dt2 / del[k];
      real dtodsu = dt2 / del[k + 1];
      real dsig = p2d(i, j, k) - p2d(i, j, k + 1);
      real rdz = real(1.0) / dza[k + 1];
      real tem1 = dsig * xkzh[k] * rdz;

      if (pblflg && k < kpbl) {
        real dsdzt = tem1 * (-hgamt / hpbl_c - hfxpbl * zfacent[k] / xkzh[k]);
        f1[k] = f1[k] + dtodsd * dsdzt;
        f1[k + 1] = thx[k + 1] - real(300.0) - dtodsu * dsdzt;
      } else if (pblflg && k >= kpbl && entfac[k] < real(4.6)) {
        xkzh[k] = -we * dza[kpbl] * libm::exp(-entfac[k]);
        xkzh[k] = sqrt(xkzh[k] * xkzhl[k]);
        xkzh[k] = c_max(xkzh[k], xkzminh);
        xkzh[k] = c_min(xkzh[k], xkzmax);
        f1[k + 1] = thx[k + 1] - real(300.0);
      } else {
        f1[k + 1] = thx[k + 1] - real(300.0);
      }

      tem1 = dsig * xkzh[k] * rdz;
      real dsdz2 = tem1 * rdz;
      au[k] = -dtodsd * dsdz2;
      al[k] = -dtodsu * dsdz2;
      ad[k] = ad[k] - au[k];
      ad[k + 1] = real(1.0) - al[k];
      exch_hx(i, j, k + 1) = xkzh[k];
    }
    });

    par.loop(0, nz, [&](int k) {
      cu[k] = au[k];
      r1[k] = f1[k];
    });

    par.serial([&] { tridin_ysu(al, ad, cu, r1, au, f1, nz); });

    // bl_ysu.F90 (NEED_B4B_DURING_CCPP_TESTING == 1): ttend = (f1-thx+300)*rdt*pi2d is a
    // temperature tendency; the module_bl_ysu.F wrapper divides it by pi3d again for RTHBLTEN.
    par.loop(0, nz, [&](int k) {
      real ttend = (f1[k] - thx[k] + real(300.0)) * rdt * pi2d(i, j, k);
      ttnp(i, j, k) = ttend / pi2d(i, j, k);
    });
    if (have_surface_diag) {
      par.serial([&] {  // the column sum, from the top down
        for (int k = nz - 1; k >= 0; --k) {
          real ttend = (f1[k] - thx[k] + real(300.0)) * rdt * pi2d(i, j, k);
          dtsfc(i, j) = dtsfc(i, j) + ttend * cont * del[k] / pi2d(i, j, k);
        }
      });
    }

    // =========================================================================
    // Moisture tridiagonal systems (WRF lines 1115-1239)
    // =========================================================================
    par.loop(0, nz - 1, [&](int k) {
      if (k >= kpbl) xkzq[k] = xkzh[k];
    });

    par.loop(0, nz, [&](int k) {
      au[k] = real(0.0);
      al[k] = real(0.0);
      ad[k] = real(0.0);
      f1[k] = real(0.0);
      r1[k] = real(0.0);
    });

    par.serial([&] {
    ad[0] = real(1.0);
    f1[0] = qvx(i, j, 0) + qfx(i, j) * g / del[0] * dt2;

    for (int k = 0; k < nz - 1; ++k) {
      real dtodsd = dt2 / del[k];
      real dtodsu = dt2 / del[k + 1];
      real dsig = p2d(i, j, k) - p2d(i, j, k + 1);
      real rdz = real(1.0) / dza[k + 1];
      real tem1 = dsig * xkzq[k] * rdz;

      if (pblflg && k < kpbl) {
        real dsdzq = tem1 * (-qfxpbl * zfacent[k] / xkzq[k]);
        f1[k] = f1[k] + dtodsd * dsdzq;
        f1[k + 1] = qvx(i, j, k + 1) - dtodsu * dsdzq;
      } else if (pblflg && k >= kpbl && entfac[k] < real(4.6)) {
        xkzq[k] = -we * dza[kpbl] * libm::exp(-entfac[k]);
        xkzq[k] = sqrt(xkzq[k] * xkzhl[k]);
        xkzq[k] = c_max(xkzq[k], xkzminh);
        xkzq[k] = c_min(xkzq[k], xkzmax);
        f1[k + 1] = qvx(i, j, k + 1);
      } else {
        f1[k + 1] = qvx(i, j, k + 1);
      }

      tem1 = dsig * xkzq[k] * rdz;
      real dsdz2 = tem1 * rdz;
      au[k] = -dtodsd * dsdz2;
      al[k] = -dtodsu * dsdz2;
      ad[k] = ad[k] - au[k];
      ad[k + 1] = real(1.0) - al[k];
    }
    });

    par.loop(0, nz, [&](int k) {
      ad1[k] = ad[k];
      cu[k] = au[k];
      r1[k] = f1[k];
    });

    par.serial([&] { tridin_ysu(al, ad1, cu, r1, au, f1, nz); });

    par.loop(0, nz, [&](int k) { qvtnp(i, j, k) = (f1[k] - qvx(i, j, k)) * rdt; });
    if (have_surface_diag) {
      par.serial([&] {
        for (int k = nz - 1; k >= 0; --k) {
          real qtend = (f1[k] - qvx(i, j, k)) * rdt;
          dqsfc(i, j) = dqsfc(i, j) + qtend * conq * del[k];
        }
      });
    }

    // Cloud water (qc)
    if (f_qc) {
      par.loop(0, nz, [&](int k) {
        f1[k] = qcxl[k];
        r1[k] = f1[k];
      });
      par.serial([&] { tridin_ysu(al, ad, cu, r1, au, f1, nz); });
      par.loop(0, nz, [&](int k) { qctnp(i, j, k) = (f1[k] - qcxl[k]) * rdt; });
    }

    // Cloud ice (qi)
    if (f_qi) {
      par.loop(0, nz, [&](int k) {
        f1[k] = qixl[k];
        r1[k] = f1[k];
      });
      par.serial([&] { tridin_ysu(al, ad, cu, r1, au, f1, nz); });
      par.loop(0, nz, [&](int k) { qitnp(i, j, k) = (f1[k] - qixl[k]) * rdt; });
    }

    // =========================================================================
    // Momentum tridiagonal system (WRF lines 1243-1408)
    // =========================================================================
    par.loop(0, nz, [&](int k) {
      au[k] = real(0.0);
      al[k] = real(0.0);
      ad[k] = real(0.0);
      f1[k] = real(0.0);
      f2[k] = real(0.0);
    });

    par.loop(0, nz - 1, [&](int k) {
      const real du = ux(i, j, k + 1) - ux(i, j, k), dv = vx(i, j, k + 1) - vx(i, j, k);
      real term_u = -hgamu / hpbl_c + du / dza[k + 1];
      real term_v = -hgamv / hpbl_c + dv / dza[k + 1];
      // WRF: (term)*(ux(k+1)-ux(k))/dza(k+1), i.e. (term*du)/dza
      real shear_ysu = xkzm[k] * (term_u * du / dza[k + 1] + term_v * dv / dza[k + 1]);
      real buoy_ysu = xkzh[k] * g * (real(1.0) / thx[k]) * (-hgamt / hpbl_c + (thx[k + 1] - thx[k]) / dza[k + 1]);

      real zk = karman * zq[k + 1];
      real rlamdz;
      if (k >= kpbl) {
        rlamdz = c_min(c_max(real(0.1) * dza[k + 1], rlam), real(300.0));
        rlamdz = c_min(dza[k + 1], rlamdz);
      } else {
        rlamdz = real(150.0);
      }
      real el_ysu = zk * rlamdz / (rlamdz + zk);
      real tke_val = real(16.6) * el_ysu * (shear_ysu - buoy_ysu);
      if (tke_val <= real(0.0)) {
        tke_ysu[k] = real(0.0);
      } else {
        tke_ysu[k] = libm::pow(tke_val, real(0.66));
      }
    });
    par.serial([&] { tke_ysu[nz - 1] = real(0.0); });

    real pblh_ysu = real(0.0);
    get_pblh(nz, pblh_ysu, thvx, tke_ysu, zq, dzq, xland(i, j));

    real vconv = real(0.0);
    if (xland(i, j) < real(1.5)) {
      real fluxc = c_max(sflux, real(0.0));
      vconv = libm::pow(g / thvx[0] * pblh_ysu * fluxc, real(0.33));
    }
    real vconvfx = vconv;

    real wspd_ratio = (wspd1 / wspd(i, j));
    real fric = ust(i, j) * ust(i, j) / wspd1 * rhox * g / del[0] * dt2 * (wspd_ratio * wspd_ratio);

    // module_bl_ysu.F always passes ctopo and ctopo2 (present() is true in bl_ysu_run)
    real vconvnew = real(0.9) * vconvfx + real(1.5) * (c_max((pblh_ysu - real(500.0)) / real(1000.0), real(0.0)));
    real vconvlim = c_min(vconvnew, real(1.0));
    par.serial([&] {
    ad[0] = real(1.0) + fric * vconvlim + ctopo(i, j) * fric * (real(1.0) - vconvlim);

    f1[0] = ux(i, j, 0) + uoxl * (ust(i, j) * ust(i, j)) * rhox * g / del[0] * dt2 / wspd1 * (wspd_ratio * wspd_ratio);
    f2[0] = vx(i, j, 0) + voxl * (ust(i, j) * ust(i, j)) * rhox * g / del[0] * dt2 / wspd1 * (wspd_ratio * wspd_ratio);

    for (int k = 0; k < nz - 1; ++k) {
      real dtodsd = dt2 / del[k];
      real dtodsu = dt2 / del[k + 1];
      real dsig = p2d(i, j, k) - p2d(i, j, k + 1);
      real rdz = real(1.0) / dza[k + 1];
      real tem1 = dsig * xkzm[k] * rdz;

      if (pblflg && k < kpbl) {
        real dsdzu = tem1 * (-hgamu / hpbl_c - ufxpbl * zfacent[k] / xkzm[k]);
        real dsdzv = tem1 * (-hgamv / hpbl_c - vfxpbl * zfacent[k] / xkzm[k]);
        f1[k] = f1[k] + dtodsd * dsdzu;
        f1[k + 1] = ux(i, j, k + 1) - dtodsu * dsdzu;
        f2[k] = f2[k] + dtodsd * dsdzv;
        f2[k + 1] = vx(i, j, k + 1) - dtodsu * dsdzv;
      } else if (pblflg && k >= kpbl && entfac[k] < real(4.6)) {
        xkzm[k] = real(1.0) * xkzh[k];
        xkzm[k] = sqrt(xkzm[k] * xkzml[k]);
        xkzm[k] = c_max(xkzm[k], xkzminm);
        xkzm[k] = c_min(xkzm[k], xkzmax);
        f1[k + 1] = ux(i, j, k + 1);
        f2[k + 1] = vx(i, j, k + 1);
      } else {
        f1[k + 1] = ux(i, j, k + 1);
        f2[k + 1] = vx(i, j, k + 1);
      }

      tem1 = dsig * xkzm[k] * rdz;
      real dsdz2 = tem1 * rdz;
      au[k] = -dtodsd * dsdz2;
      al[k] = -dtodsu * dsdz2;
      ad[k] = ad[k] - au[k];
      ad[k + 1] = real(1.0) - al[k];
      exch_mx(i, j, k + 1) = xkzm[k];
    }
    });

    par.loop(0, nz, [&](int k) {
      ad1[k] = ad[k];
      cu[k] = au[k];
      r1[k] = f1[k];
      r2[k] = f2[k];
    });

    par.serial([&] { tridi2n(al, ad, ad1, cu, r1, r2, au, f1, f2, nz); });

    par.loop(0, nz, [&](int k) {
      utnp(i, j, k) = (f1[k] - ux(i, j, k)) * rdt;
      vtnp(i, j, k) = (f2[k] - vx(i, j, k)) * rdt;
    });
    par.serial([&] {  // the column sums from the top down; u10, v10 read before they are written (every lane)
      if (have_surface_diag) {
        for (int k = nz - 1; k >= 0; --k) {
          real utend = (f1[k] - ux(i, j, k)) * rdt;
          real vtend = (f2[k] - vx(i, j, k)) * rdt;
          dusfc(i, j) = dusfc(i, j) + utend * conwrc * del[k];
          dvsfc(i, j) = dvsfc(i, j) + vtend * conwrc * del[k];
        }
      }
      u10(i, j) = ctopo2(i, j) * u10(i, j) + (real(1.0) - ctopo2(i, j)) * ux(i, j, 0);
      v10(i, j) = ctopo2(i, j) * v10(i, j) + (real(1.0) - ctopo2(i, j)) * vx(i, j, 0);
      kpbl1d(i, j) = kpbl + 1;  // Fortran 1-based index
      hpbl(i, j) = hpbl_c;
      wstar(i, j) = wstar_c;
      delta(i, j) = delta_c;
    });
  }
};

template <int MaxLevels>
struct YSURunner {
  YSUKernel k;
  CPPWRF_HD void operator()(int i, int j) const { k.template compute<MaxLevels>(i, j); }
};

void run_ysu(
    View3<const real> ux,
    View3<const real> vx,
    View3<const real> tx,
    View3<const real> qvx,
    View3<const real> qcx,
    View3<const real> qix,
    View3<const real> p2d,
    View3<const real> p2di,
    View3<const real> pi2d,
    View3<const real> dz8w2d,
    View3<const real> rthraten,
    View2<const real> psfcpa,
    View2<const real> znt,
    View2<const real> ust,
    View2<const real> psim,
    View2<const real> psih,
    View2<const real> xland,
    View2<const real> hfx,
    View2<const real> qfx,
    View2<const real> wspd,
    View2<const real> br,
    View2<real> u10,
    View2<real> v10,
    View2<const real> uox,
    View2<const real> vox,
    View2<const real> ctopo,
    View2<const real> ctopo2,
    View3<real> utnp,
    View3<real> vtnp,
    View3<real> ttnp,
    View3<real> qvtnp,
    View3<real> qctnp,
    View3<real> qitnp,
    View3<real> exch_hx,
    View3<real> exch_mx,
    View2<real> hpbl,
    View2<int> kpbl1d,
    View2<real> wstar,
    View2<real> delta,
    View2<real> dusfc,
    View2<real> dvsfc,
    View2<real> dtsfc,
    View2<real> dqsfc,
    real dt,
    const Range2D& range,
    int nz,
    bool f_qc = true,
    bool f_qi = true,
    bool ysu_topdown_pblmix = true,  // WRF's default (Registry ysu_topdown_pblmix = 1)
    bool have_surface_diag = true,
    real cp = real(cst::cp),
    real g = real(cst::g),
    real rovcp = real(cst::rcp),
    real rd = real(cst::r_d),
    real rovg = real(cst::r_d / cst::g),
    real ep1 = real(cst::ep_1),
    real ep2 = real(cst::ep_2),
    real karman = real(cst::karman),
    real xlv = real(cst::xlv),
    real rv = real(cst::r_v));

}  // namespace cppwrf::phys::ysu
