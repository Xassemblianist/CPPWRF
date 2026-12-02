// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// YSUKernel::compute_lean: YSUKernel::compute with 11 column arrays instead of 28 (the GPU builds' one thread per
// column keeps its arrays in local memory: 4.2 KB per thread in FP32 before, 2.1 KB now). Every value is computed by
// the same operations, in the same order, from the same operands as in compute(); only where a value is kept differs:
//   - za, dza, dzq and del are computed again from zq / p2di where compute() reads them back (the same expression);
//     rhox2, thlix, qcxl, qixl likewise from the 3D inputs, entfac from zq, hpbl and delta;
//   - xkzml / xkzhl (copies of xkzm / xkzh above the PBL) are the values xkzm[k] / xkzh[k] still hold when
//     compute() reads the copies;
//   - the moisture entrainment branch recomputes xkzq[k] = the heat branch's new xkzh[k] (the same expression of the
//     same operands): xkzq[k] already holds it (xkzq[k] = xkzh[k] for k >= kpbl just before);
//   - the tridiagonal solves run in place: cu, r1, r2 and ad1 were copies that tridin_ysu / tridi2n do not change.
//     Each solve keeps its pivots 1 / (cm[k] - cl[k-1] * au[k-1]) in ad (ad[k] is not read after its pivot): the qc
//     and qi solves of compute() recompute the qv solve's pivots and factored au from the same al, ad, cu, so they
//     reuse them; tridi2n's second pivot loop (cm1 = ad1 = ad) computes the first loop's pivots again;
//   - xkzq, then tke_ysu, then the momentum f2 share one array (disjoint lifetimes);
//   - the 2D values hpbl, delta, wstar stay in registers and are stored once (compute() stores and reads them back);
//   - dtodsd at level k + 1 is dtodsu at level k (dt2 / del[k + 1] in both).
// The surface diagnostics (have_surface_diag) keep compute()'s read-modify-write of dusfc ... dqsfc (the driver can
// pass one array for all four).

namespace cppwrf::phys::ysu {

template <typename T>
CPPWRF_HD inline void get_pblh_zq(int nz, T& zi, const T* thetav1d, const T* qke1d, const T* zw1d, T landsea) {
  // get_pblh with dz1d[k - 1] = zw1d[k] - zw1d[k - 1] (compute(): dzq[k] = zq[k + 1] - zq[k])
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

  zi = static_cast<T>(0.0);
  k = kthv + 1;
  while (zi == static_cast<T>(0.0) && k < nz) {
    if (thetav1d[k] >= (minthv + delt_thv)) {
      zi = zw1d[k] - (zw1d[k] - zw1d[k - 1]) *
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
      pblh_tke = zw1d[k] - (zw1d[k] - zw1d[k - 1]) *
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

template <int MaxLevels>
CPPWRF_HD void YSUKernel::compute_lean(int i, int j) const {
  using std::abs;
  using std::sqrt;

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

  real zq[MaxLevels + 1];
  real thx[MaxLevels];
  real thvx[MaxLevels];
  real xkzm[MaxLevels];
  real xkzh[MaxLevels];
  real xkzq[MaxLevels];  // also tke_ysu (after the moisture set-up) and the momentum f2 (after get_pblh)
  real zfacent[MaxLevels];
  real au[MaxLevels];
  real al[MaxLevels];
  real ad[MaxLevels];  // the pivots after each solve
  real f1[MaxLevels];
  real* const tke_ysu = xkzq;
  real* const f2 = xkzq;

  // compute()'s kept values, recomputed by the same expressions
  auto qcxl = [&](int k) { return f_qc ? qcx(i, j, k) : real(0.0); };
  auto qixl = [&](int k) { return f_qi ? qix(i, j, k) : real(0.0); };
  auto thlix = [&](int k) {
    return (tx(i, j, k) - xlv * qcxl(k) / cp - real(2.834e6) * qixl(k) / cp) / pi2d(i, j, k);
  };
  auto za = [&](int k) { return real(0.5) * (zq[k] + zq[k + 1]); };
  auto dza = [&](int k) { return k == 0 ? za(0) : za(k) - za(k - 1); };
  auto del = [&](int k) { return p2di(i, j, k) - p2di(i, j, k + 1); };

  for (int k = 0; k < nz; ++k) {
    thx[k] = tx(i, j, k) / pi2d(i, j, k);
    real tvcon = real(1.0) + ep1 * qvx(i, j, k);
    thvx[k] = thx[k] * tvcon;
  }

  real uoxl = uox.p ? uox(i, j) : real(0.0);
  real voxl = vox.p ? vox(i, j) : real(0.0);

  real tvcon0 = real(1.0) + ep1 * qvx(i, j, 0);
  real rhox = psfcpa(i, j) / (rd * tx(i, j, 0) * tvcon0);
  real govrth = g / thx[0];

  zq[0] = real(0.0);
  for (int k = 0; k < nz; ++k) zq[k + 1] = dz8w2d(i, j, k) + zq[k];

  for (int k = 0; k < nz; ++k) {
    exch_hx(i, j, k) = real(0.0);
    exch_mx(i, j, k) = real(0.0);
    xkzh[k] = real(0.0);
    xkzm[k] = real(0.0);
    xkzq[k] = real(0.0);
  }

  real wspd1 = sqrt((ux(i, j, 0) - uoxl) * (ux(i, j, 0) - uoxl) + (vx(i, j, 0) - voxl) * (vx(i, j, 0) - voxl)) + real(1.e-9);

  real bfxpbl = real(0.0);
  real hfxpbl = real(0.0);
  real qfxpbl = real(0.0);
  real ufxpbl = real(0.0);
  real vfxpbl = real(0.0);
  real hgamu = real(0.0);
  real hgamv = real(0.0);
  real delta_l = real(0.0);
  real wstar_l;
  real wstar3_2 = real(0.0);

  if (have_surface_diag) {
    dusfc(i, j) = real(0.0);
    dvsfc(i, j) = real(0.0);
    dtsfc(i, j) = real(0.0);
    dqsfc(i, j) = real(0.0);
  }

  real hgamt = real(0.0);
  real hgamq = real(0.0);
  real wscale = real(0.0);
  int kpbl = 0;
  real hpbl_l = zq[0];
  real zl1 = za(0);
  real thermal = thvx[0];
  real thermalli = thlix(0);
  bool pblflg = true;
  bool sfcflg = true;
  const real br_l = br(i, j);
  real sflux = hfx(i, j) / rhox / cp + qfx(i, j) / rhox * ep1 * thx[0];
  if (br_l > real(0.0)) sfcflg = false;

  bool stable = false;
  real brup = br_l;
  real brdn = brup;
  real brcr = brcr_ub;

  for (int k = 1; k < nz; ++k) {
    if (!stable) {
      brdn = brup;
      real spdk2 = c_max(ux(i, j, k) * ux(i, j, k) + vx(i, j, k) * vx(i, j, k), real(1.0));
      brup = (thvx[k] - thermal) * (g * za(k) / thvx[0]) / spdk2;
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
  hpbl_l = za(kpbl - 1) + brint * (za(kpbl) - za(kpbl - 1));
  if (hpbl_l < zq[1]) kpbl = 0;
  if (kpbl <= 0) pblflg = false;

  real fm_val = psim(i, j);
  real fh_val = psih(i, j);
  real zol1 = c_max(br_l * fm_val * fm_val / fh_val, rimin);
  if (sfcflg) {
    zol1 = c_min(zol1, -zfmin);
  } else {
    zol1 = c_max(zol1, zfmin);
  }
  real hol1 = zol1 * hpbl_l / zl1 * sfcfrac;
  real phim, phih, wstar3;
  const real ust_l = ust(i, j);
  if (sfcflg) {
    phim = libm::pow(real(1.0) - aphi16 * hol1, real(-1.0 / 4.0));
    phih = libm::pow(real(1.0) - aphi16 * hol1, real(-1.0 / 2.0));
    real bfx0 = c_max(real(0.0), sflux);  // varmax: F90 663
    wstar3 = govrth * bfx0 * hpbl_l;
    wstar_l = libm::pow(wstar3, h1);
  } else {
    phim = real(1.0) + aphi5 * hol1;
    phih = phim;
    wstar_l = real(0.0);
    wstar3 = real(0.0);
  }
  real ust3 = libm::pow(ust_l, real(3.0));
  wscale = libm::pow(ust3 + phifac * karman * wstar3 * real(0.5), h1);
  wscale = c_min(ust_l * aphi16, wscale);
  wscale = c_max(ust_l / aphi5, wscale);

  if (sfcflg && sflux > real(0.0)) {
    real gamfac = bfac / rhox / wscale;
    hgamt = c_min(gamfac * hfx(i, j) / cp, gamcrt);
    hgamq = c_min(gamfac * qfx(i, j), gamcrq);
    real vpert = (hgamt + ep1 * thx[0] * hgamq) / bfac * afac;
    thermal = thermal + c_max(vpert, real(0.0)) * c_min(za(0) / (sfcfrac * hpbl_l), real(1.0));
    thermalli = thermalli + c_max(vpert, real(0.0)) * c_min(za(0) / (sfcfrac * hpbl_l), real(1.0));
    hgamt = c_max(hgamt, real(0.0));
    hgamq = c_max(hgamq, real(0.0));
    brint = real(-15.9) * ust_l * ust_l / wspd(i, j) * wstar3 / libm::pow(wscale, real(4.0));
    hgamu = brint * ux(i, j, 0);
    hgamv = brint * vx(i, j, 0);
  } else {
    pblflg = false;
  }

  if (pblflg) {
    kpbl = 0;
    hpbl_l = zq[0];
    stable = false;
    brup = br_l;
    brcr = brcr_ub;

    for (int k = 1; k < nz; ++k) {
      if (!stable && pblflg) {
        brdn = brup;
        real spdk2 = c_max(ux(i, j, k) * ux(i, j, k) + vx(i, j, k) * vx(i, j, k), real(1.0));
        brup = (thvx[k] - thermal) * (g * za(k) / thvx[0]) / spdk2;
        kpbl = k;
        stable = (brup > brcr);
      }
    }
  }

  if (ysu_topdown_pblmix) {
    int kpblold = kpbl;
    bool definebrup = false;
    const real thlix0 = thlix(0);
    for (int k = kpblold; k < nz - 1; ++k) {
      real spdk2 = c_max(ux(i, j, k) * ux(i, j, k) + vx(i, j, k) * vx(i, j, k), real(1.0));
      real bruptmp = (thlix(k) - thermalli) * (g * za(k) / thlix0) / spdk2;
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
    const real za_below = kpbl > 0 ? za(kpbl - 1) : real(0.0);
    hpbl_l = za_below + brint * (za(kpbl) - za_below);
    if (hpbl_l < zq[1]) kpbl = 0;
    if (kpbl <= 0) pblflg = false;
  }

  if (!sfcflg && hpbl_l < zq[1]) {
    brup = br_l;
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
        brup = (thvx[k] - thermal) * (g * za(k) / thvx[0]) / spdk2;
        kpbl = k;
        stable = (brup > brcr);
      }
    }

    if (!sfcflg && hpbl_l < zq[1]) {
      if (brdn >= brcr) {
        brint = real(0.0);
      } else if (brup <= brcr) {
        brint = real(1.0);
      } else {
        brint = (brcr - brdn) / (brup - brdn);
      }
      hpbl_l = za(kpbl - 1) + brint * (za(kpbl) - za(kpbl - 1));
      if (hpbl_l < zq[1]) kpbl = 0;
      if (kpbl <= 0) pblflg = false;
    }
  }

  bool cloudflg = false;
  real wm2 = real(0.0);
  real we = real(0.0);
  real dthvx = real(0.0);

  if (pblflg) {
    int k = kpbl - 1;
    real wm3 = wstar3 + real(5.0) * ust3;
    wm2 = libm::pow(wm3, h2);
    bfxpbl = real(-0.15) * thvx[0] / g * wm3 / hpbl_l;
    dthvx = c_max_r4first(thvx[k + 1] - thvx[k], tmin);  // varmax: F90 837
    we = c_max(bfxpbl / dthvx, -sqrt(wm2));

    if ((qcxl(k) + qixl(k)) > real(0.01e-3) && ysu_topdown_pblmix) {
      if (kpbl >= 1) {
        cloudflg = true;
        real templ = thlix(k) * libm::pow(p2di(i, j, k + 1) / real(100000.0), rovcp);
        real rvls = real(100.0) * real(6.112) * libm::exp(real(17.67) * (templ - real(273.16)) / (templ - real(29.65))) * (ep2 / p2di(i, j, k + 1));
        real temps = templ + ((qvx(i, j, k) + qcxl(k)) - rvls) / (cp / xlv + ep2 * xlv * rvls / (rd * (templ * templ)));
        rvls = real(100.0) * real(6.112) * libm::exp(real(17.67) * (temps - real(273.15)) / (temps - real(29.65))) * (ep2 / p2di(i, j, k + 1));
        real rcldb = c_max((qvx(i, j, k) + qcxl(k)) - rvls, real(0.0));

        const int k2 = k + 2 < nz ? k + 2 : nz - 1;
        real dthvx_cloud = (thlix(k2) + thx[k2] * ep1 * (qvx(i, j, k2) + qcxl(k2))) -
                           (thlix(k) + thx[k] * ep1 * (qvx(i, j, k) + qcxl(k)));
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
        wm3 = (govrth * bfx0 * hpbl_l) + real(5.0) * ust3;
        wm2 = libm::pow(wm3, h2);
        bfxpbl = real(-0.15) * thvx[0] / g * wm3 / hpbl_l;
        dthvx = c_max_r4first(thvx[k + 1] - thvx[k], tmin);  // varmax: F90 837
        we = c_max(bfxpbl / dthvx, -sqrt(wm2));

        // compute()'s rhox2[k]
        const real rhox2k = p2d(i, j, k) / (rd * tx(i, j, k) * (real(1.0) + ep1 * qvx(i, j, k)));
        bfx0 = c_max(radsum / rhox2k / cp, real(0.0));
        wm3 = (g / thvx[k] * bfx0 * hpbl_l);
        wm2 = wm2 + libm::pow(wm3, h2);
        bfxpbl = -ent_eff * bfx0;
        dthvx = c_max(thvx[k + 1] - thvx[k], real(0.1));
        we = we + c_max(bfxpbl / dthvx, -sqrt(libm::pow(wm3, h2)));

        wstar3_2 = (g / thvx[k] * bfx0 * hpbl_l);
        wscale = libm::pow(ust3 + phifac * karman * (wstar3 + wstar3_2) * real(0.5), h1);
        wscale = c_min(ust_l * aphi16, wscale);
        wscale = c_max(ust_l / aphi5, wscale);
        real gamfac = bfac / rhox / wscale;
        hgamt = c_min(gamfac * hfx(i, j) / cp, gamcrt);
        hgamq = c_min(gamfac * qfx(i, j), gamcrq);
        gamfac = bfac / rhox2k / wscale;
        real hgamt2_k = c_min(gamfac * radsum / cp, gamcrt);
        hgamt = c_max(hgamt, real(0.0)) + c_max(hgamt2_k, real(0.0));
        brint = real(-15.9) * ust_l * ust_l / wspd(i, j) * (wstar3 + wstar3_2) / libm::pow(wscale, real(4.0));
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
      ufxpbl = c_max(prpbl * we * dux, -ust_l * ust_l);
    } else if (dux < -tmin) {
      ufxpbl = c_min(prpbl * we * dux, ust_l * ust_l);
    } else {
      ufxpbl = real(0.0);
    }

    if (dvx > tmin) {
      vfxpbl = c_max(prpbl * we * dvx, -ust_l * ust_l);
    } else if (dvx < -tmin) {
      vfxpbl = c_min(prpbl * we * dvx, ust_l * ust_l);
    } else {
      vfxpbl = real(0.0);
    }

    real delb = govrth * d3 * hpbl_l;
    delta_l = c_min(d1 * hpbl_l + d2 * wm2 / delb, real(100.0));
  }

  // compute()'s entfac[k]
  auto entfac = [&](int k) {
    if (pblflg && k >= kpbl) {
      real ratio = (zq[k + 1] - hpbl_l) / delta_l;
      return ratio * ratio;
    }
    return real(1.e30);
  };

  for (int k = 0; k < nz; ++k) {
    if (k < kpbl) {
      real zfac_k = c_min(c_max(real(1.0) - (zq[k + 1] - zl1) / (hpbl_l - zl1), zfmin), real(1.0));
      zfacent[k] = libm::pow(real(1.0) - zfac_k, real(3.0));
      real wscalek_k = libm::pow(ust3 + phifac * karman * wstar3 * (real(1.0) - zfac_k), h1);
      real wscalek2_k = libm::pow(phifac * karman * wstar3_2 * zfac_k, h1);

      real prfac, prfac2, prnumfac;
      if (sfcflg) {
        prfac = conpr;
        prfac2 = real(15.9) * (wstar3 + wstar3_2) / ust3 / (real(1.0) + real(4.0) * karman * (wstar3 + wstar3_2) / ust3);
        real term = c_max(zq[k + 1] - sfcfrac * hpbl_l, real(0.0));
        prnumfac = -(real(3.0) * (term * term) / (hpbl_l * hpbl_l));
      } else {
        prfac = real(0.0);
        prfac2 = real(0.0);
        prnumfac = real(0.0);
        real phim8z = real(1.0) + aphi5 * zol1 * zq[k + 1] / zl1;
        wscalek_k = ust_l / phim8z;
        wscalek_k = c_max(wscalek_k, real(0.001));
      }

      real prnum0 = (phih / phim + prfac);
      prnum0 = c_max(c_min(prnum0, prmax), prmin);
      static_assert(pfac == real(2.0));
      xkzm[k] = wscalek_k * karman * zq[k + 1] * rpow2c(zfac_k) +
                wscalek2_k * karman * (hpbl_l - zq[k + 1]) * rpow2c(real(1.0) - zfac_k);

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
      xkzh[k] = c_min(xkzmax, xkzh[k]);
      xkzq[k] = c_min(xkzq[k], xkzmax);
    }
  }

  for (int k = 0; k < nz - 1; ++k) {
    if (k >= kpbl) {
      const real dzak1 = dza(k + 1);
      real du = ux(i, j, k + 1) - ux(i, j, k);
      real dv = vx(i, j, k + 1) - vx(i, j, k);
      real ss = (du * du + dv * dv) / (dzak1 * dzak1) + real(1.e-9);
      real govrthv = g / (real(0.5) * (thvx[k + 1] + thvx[k]));
      real ri = govrthv * (thvx[k + 1] - thvx[k]) / (ss * dzak1);

      if (imvdif == 1) {
        if ((qcxl(k) + qixl(k)) > real(0.01e-3) && (qcxl(k + 1) + qixl(k + 1)) > real(0.01e-3)) {
          real qmean = real(0.5) * (qvx(i, j, k) + qvx(i, j, k + 1));
          real tmean = real(0.5) * (tx(i, j, k) + tx(i, j, k + 1));
          real alph = xlv * qmean / rd / tmean;
          real chi = xlv * xlv * qmean / cp / rv / tmean / tmean;
          ri = (real(1.0) + alph) * (ri - g * g / ss / tmean / cp * ((chi - alph) / (real(1.0) + chi)));
        }
      }

      real zk = karman * zq[k + 1];
      real rlamdz = c_min(c_max(real(0.1) * dzak1, rlam), real(300.0));
      rlamdz = c_min(dzak1, rlamdz);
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
      xkzh[k] = c_min(xkzh[k], xkzmax);  // varmax: F90 1024
    }
  }

  const real dza_kpbl = dza(kpbl);  // compute(): dza[kpbl] in the entrainment branches

  // Heat
  for (int k = 0; k < nz; ++k) {
    au[k] = real(0.0);
    al[k] = real(0.0);
    ad[k] = real(0.0);
    f1[k] = real(0.0);
  }

  ad[0] = real(1.0);
  f1[0] = thx[0] - real(300.0) + hfx(i, j) / cont / del(0) * dt2;

  {
    real dtodsu = dt2 / del(0);  // dtodsd of k = 0
    for (int k = 0; k < nz - 1; ++k) {
      real dtodsd = dtodsu;
      dtodsu = dt2 / del(k + 1);
      real dsig = p2d(i, j, k) - p2d(i, j, k + 1);
      real rdz = real(1.0) / dza(k + 1);
      real tem1 = dsig * xkzh[k] * rdz;

      if (pblflg && k < kpbl) {
        real dsdzt = tem1 * (-hgamt / hpbl_l - hfxpbl * zfacent[k] / xkzh[k]);
        f1[k] = f1[k] + dtodsd * dsdzt;
        f1[k + 1] = thx[k + 1] - real(300.0) - dtodsu * dsdzt;
      } else if (pblflg && k >= kpbl) {
        const real ef = entfac(k);
        if (ef < real(4.6)) {
          const real xkzhl = xkzh[k];
          real x = -we * dza_kpbl * libm::exp(-ef);
          x = sqrt(x * xkzhl);
          x = c_max(x, xkzminh);
          xkzh[k] = c_min(x, xkzmax);  // varmax: F90 1062
        }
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
  }

  // tridin_ysu in place: au (upper) becomes the factored au, ad the pivots fk, f1 the solution
  auto factor_solve = [&](real* f) {
    real fk = real(1.0) / ad[0];
    ad[0] = fk;
    au[0] = fk * au[0];
    f[0] = fk * f[0];
    for (int k = 1; k < nz - 1; ++k) {
      fk = real(1.0) / (ad[k] - al[k - 1] * au[k - 1]);
      ad[k] = fk;
      au[k] = fk * au[k];
      f[k] = fk * (f[k] - al[k - 1] * f[k - 1]);
    }
    fk = real(1.0) / (ad[nz - 1] - al[nz - 2] * au[nz - 2]);
    ad[nz - 1] = fk;
    f[nz - 1] = fk * (f[nz - 1] - al[nz - 2] * f[nz - 2]);
    for (int k = nz - 2; k >= 0; --k) f[k] = f[k] - au[k] * f[k + 1];
  };
  // the same matrix again: the pivots and factored au kept by factor_solve
  auto resolve = [&](real* f) {
    f[0] = ad[0] * f[0];
    for (int k = 1; k < nz - 1; ++k) f[k] = ad[k] * (f[k] - al[k - 1] * f[k - 1]);
    f[nz - 1] = ad[nz - 1] * (f[nz - 1] - al[nz - 2] * f[nz - 2]);
    for (int k = nz - 2; k >= 0; --k) f[k] = f[k] - au[k] * f[k + 1];
  };

  factor_solve(f1);

  for (int k = nz - 1; k >= 0; --k) {
    real ttend = (f1[k] - thx[k] + real(300.0)) * rdt * pi2d(i, j, k);
    ttnp(i, j, k) = ttend / pi2d(i, j, k);
    if (have_surface_diag) {
      dtsfc(i, j) = dtsfc(i, j) + ttend * cont * del(k) / pi2d(i, j, k);
    }
  }

  // Moisture
  for (int k = 0; k < nz - 1; ++k) {
    if (k >= kpbl) xkzq[k] = xkzh[k];
  }

  for (int k = 0; k < nz; ++k) {
    au[k] = real(0.0);
    al[k] = real(0.0);
    ad[k] = real(0.0);
    f1[k] = real(0.0);
  }

  ad[0] = real(1.0);
  f1[0] = qvx(i, j, 0) + qfx(i, j) * g / del(0) * dt2;

  {
    real dtodsu = dt2 / del(0);
    for (int k = 0; k < nz - 1; ++k) {
      real dtodsd = dtodsu;
      dtodsu = dt2 / del(k + 1);
      real dsig = p2d(i, j, k) - p2d(i, j, k + 1);
      real rdz = real(1.0) / dza(k + 1);
      real tem1 = dsig * xkzq[k] * rdz;

      if (pblflg && k < kpbl) {
        real dsdzq = tem1 * (-qfxpbl * zfacent[k] / xkzq[k]);
        f1[k] = f1[k] + dtodsd * dsdzq;
        f1[k + 1] = qvx(i, j, k + 1) - dtodsu * dsdzq;
      } else {
        // pblflg, k >= kpbl, entfac < 4.6: compute() sets xkzq[k] to the heat branch's xkzh[k] expression, the value
        // xkzq[k] = xkzh[k] holds already
        f1[k + 1] = qvx(i, j, k + 1);
      }

      tem1 = dsig * xkzq[k] * rdz;
      real dsdz2 = tem1 * rdz;
      au[k] = -dtodsd * dsdz2;
      al[k] = -dtodsu * dsdz2;
      ad[k] = ad[k] - au[k];
      ad[k + 1] = real(1.0) - al[k];
    }
  }

  factor_solve(f1);

  for (int k = nz - 1; k >= 0; --k) {
    real qtend = (f1[k] - qvx(i, j, k)) * rdt;
    qvtnp(i, j, k) = qtend;
    if (have_surface_diag) {
      dqsfc(i, j) = dqsfc(i, j) + qtend * conq * del(k);
    }
  }

  if (f_qc) {
    for (int k = 0; k < nz; ++k) f1[k] = qcx(i, j, k);
    resolve(f1);
    for (int k = nz - 1; k >= 0; --k) qctnp(i, j, k) = (f1[k] - qcx(i, j, k)) * rdt;
  }

  if (f_qi) {
    for (int k = 0; k < nz; ++k) f1[k] = qix(i, j, k);
    resolve(f1);
    for (int k = nz - 1; k >= 0; --k) qitnp(i, j, k) = (f1[k] - qix(i, j, k)) * rdt;
  }

  // Momentum: tke_ysu first (into xkzq's array: xkzq is not read after the moisture set-up)
  for (int k = 0; k < nz - 1; ++k) {
    const real dzak1 = dza(k + 1);
    const real du = ux(i, j, k + 1) - ux(i, j, k), dv = vx(i, j, k + 1) - vx(i, j, k);
    real term_u = -hgamu / hpbl_l + du / dzak1;
    real term_v = -hgamv / hpbl_l + dv / dzak1;
    real shear_ysu = xkzm[k] * (term_u * du / dzak1 + term_v * dv / dzak1);
    real buoy_ysu = xkzh[k] * g * (real(1.0) / thx[k]) * (-hgamt / hpbl_l + (thx[k + 1] - thx[k]) / dzak1);

    real zk = karman * zq[k + 1];
    real rlamdz;
    if (k >= kpbl) {
      rlamdz = c_min(c_max(real(0.1) * dzak1, rlam), real(300.0));
      rlamdz = c_min(dzak1, rlamdz);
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
  }
  tke_ysu[nz - 1] = real(0.0);

  real pblh_ysu = real(0.0);
  get_pblh_zq(nz, pblh_ysu, thvx, tke_ysu, zq, xland(i, j));

  for (int k = 0; k < nz; ++k) {
    au[k] = real(0.0);
    al[k] = real(0.0);
    ad[k] = real(0.0);
    f1[k] = real(0.0);
    f2[k] = real(0.0);
  }

  real vconv = real(0.0);
  if (xland(i, j) < real(1.5)) {
    real fluxc = c_max(real(0.0), sflux);
    vconv = libm::pow(g / thvx[0] * pblh_ysu * fluxc, real(0.33));
  }
  real vconvfx = vconv;

  const real del0 = del(0);
  real wspd_ratio = (wspd1 / wspd(i, j));
  real fric = ust_l * ust_l / wspd1 * rhox * g / del0 * dt2 * (wspd_ratio * wspd_ratio);

  real vconvnew = real(0.9) * vconvfx + real(1.5) * (c_max(real(0.0), (pblh_ysu - real(500.0)) / real(1000.0)));
  real vconvlim = c_min(vconvnew, real(1.0));
  ad[0] = real(1.0) + fric * vconvlim + ctopo(i, j) * fric * (real(1.0) - vconvlim);

  f1[0] = ux(i, j, 0) + uoxl * (ust_l * ust_l) * rhox * g / del0 * dt2 / wspd1 * (wspd_ratio * wspd_ratio);
  f2[0] = vx(i, j, 0) + voxl * (ust_l * ust_l) * rhox * g / del0 * dt2 / wspd1 * (wspd_ratio * wspd_ratio);

  {
    real dtodsu = dt2 / del0;
    for (int k = 0; k < nz - 1; ++k) {
      real dtodsd = dtodsu;
      dtodsu = dt2 / del(k + 1);
      real dsig = p2d(i, j, k) - p2d(i, j, k + 1);
      real rdz = real(1.0) / dza(k + 1);
      real tem1 = dsig * xkzm[k] * rdz;

      if (pblflg && k < kpbl) {
        real dsdzu = tem1 * (-hgamu / hpbl_l - ufxpbl * zfacent[k] / xkzm[k]);
        real dsdzv = tem1 * (-hgamv / hpbl_l - vfxpbl * zfacent[k] / xkzm[k]);
        f1[k] = f1[k] + dtodsd * dsdzu;
        f1[k + 1] = ux(i, j, k + 1) - dtodsu * dsdzu;
        f2[k] = f2[k] + dtodsd * dsdzv;
        f2[k + 1] = vx(i, j, k + 1) - dtodsu * dsdzv;
      } else {
        if (pblflg && k >= kpbl && entfac(k) < real(4.6)) {
          const real xkzml = xkzm[k];
          real x = real(1.0) * xkzh[k];
          x = sqrt(x * xkzml);
          x = c_max(x, xkzminm);
          xkzm[k] = c_min(x, xkzmax);
        }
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
  }

  // tridi2n (cm1 = cm): one pivot per level for f1 and f2
  {
    real fk = real(1.0) / ad[0];
    au[0] = fk * au[0];
    f1[0] = fk * f1[0];
    f2[0] = fk * f2[0];
    for (int k = 1; k < nz - 1; ++k) {
      fk = real(1.0) / (ad[k] - al[k - 1] * au[k - 1]);
      au[k] = fk * au[k];
      f1[k] = fk * (f1[k] - al[k - 1] * f1[k - 1]);
      f2[k] = fk * (f2[k] - al[k - 1] * f2[k - 1]);
    }
    fk = real(1.0) / (ad[nz - 1] - al[nz - 2] * au[nz - 2]);
    f1[nz - 1] = fk * (f1[nz - 1] - al[nz - 2] * f1[nz - 2]);
    f2[nz - 1] = fk * (f2[nz - 1] - al[nz - 2] * f2[nz - 2]);
    for (int k = nz - 2; k >= 0; --k) {
      f1[k] = f1[k] - au[k] * f1[k + 1];
      f2[k] = f2[k] - au[k] * f2[k + 1];
    }
  }

  for (int k = nz - 1; k >= 0; --k) {
    real utend = (f1[k] - ux(i, j, k)) * rdt;
    real vtend = (f2[k] - vx(i, j, k)) * rdt;
    utnp(i, j, k) = utend;
    vtnp(i, j, k) = vtend;
    if (have_surface_diag) {
      dusfc(i, j) = dusfc(i, j) + utend * conwrc * del(k);
      dvsfc(i, j) = dvsfc(i, j) + vtend * conwrc * del(k);
    }
  }

  u10(i, j) = ctopo2(i, j) * u10(i, j) + (real(1.0) - ctopo2(i, j)) * ux(i, j, 0);
  v10(i, j) = ctopo2(i, j) * v10(i, j) + (real(1.0) - ctopo2(i, j)) * vx(i, j, 0);

  hpbl(i, j) = hpbl_l;
  wstar(i, j) = wstar_l;
  delta(i, j) = delta_l;
  kpbl1d(i, j) = kpbl + 1;
}

}  // namespace cppwrf::phys::ysu
