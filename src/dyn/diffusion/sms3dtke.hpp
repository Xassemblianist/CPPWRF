// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cmath>
#include "core/backend.hpp"
#include "core/field.hpp"
#include "core/limits.hpp"
#include "dyn/diffusion/diffusion_params.hpp"
#include "dyn/diffusion/km_kh.hpp"

namespace cppwrf::dyn::diffusion {

// The scale-adaptive 3-D TKE scheme SMS-3DTKE (km_opt = 5; Zhang et al. 2018, MWR), ported from WRF v4.8.0
// dyn_em/module_diffusion_em.F:
//   tke_km, km_opt 5 branch    (lines 2253-2333): K from the deformation (Smagorinsky 2-D) and from the TKE with the
//                                LES and the mesoscale length scales, blended by the partial functions pthl / pu
//   meso_length_scale          (lines 2411-2662): the mesoscale length scale dlk (Nakanishi and Niino 2009)
//   free_atmos_length          (lines 2665-2860): elmin, BouLac's length scale of the free atmosphere
//   nonlocal_flux              (lines 4911-5239): the PBL height (theta method), the nonlocal heat flux nlflux and the
//                                nonlocal momentum terms gamu / gamv (Shin and Hong 2015)
//   pthnl, pthl, pu            (lines 5245-5326): the partial (grid-size dependence) functions
//   vertical_diffusion_implicit (lines 7616-8475) with tridiag (7583-7612): implicit vertical mixing of u, v, w, theta,
//                                TKE (with its dissipation), moist, scalar and tracer species
// tke_rhs's km_opt 5 terms (tke_buoyancy's nlflux, tke_dissip's l_diss) are in tke_rhs.hpp.
// The loops run over WRF's i / j ranges of each routine, the k loops of a column in WRF's order. The powers are as
// gfortran -O2 computes them (WRF's optimized GIMPLE): x**2. and x**n (n integer 2, 3, 4) multiplications
// (x**3 = x * (x * x), x**4 = (x * x) * (x * x)), every other real power glibc's scalar pow; the vectorised loops
// (thetasfc / thetatop in meso_length_scale: pow; the blending's tanh) through cppwrf::vm with the lane of the loop.

// the mass-point range of the SMS routines (i_start .. i_end, j_start .. j_end of each of them)
inline Range2D sms_mass_range(const DiffusionParams& p, int nx, int ny) {
  int i_start = (p.open_xs || p.specified || p.nested) ? 1 : 0;
  int i_end = (p.open_xe || p.specified || p.nested) ? nx - 1 : nx;
  const int j_start = (p.open_ys || p.specified || p.nested) ? 1 : 0;
  const int j_end = (p.open_ye || p.specified || p.nested) ? ny - 1 : ny;
  if (p.periodic_x) {
    i_start = 0;
    i_end = nx;
  }
  return Range2D{i_start, i_end, j_start, j_end};
}

// pthnl (5245-5271): partial function of the nonlocal heat flux
CPPWRF_HD inline real sms_pthnl(real d, real h) {
  real r;
  if (h != real(0)) {
    const real doh = d / h;
    const real p2 = doh * doh;                    // doh**2.0
    const real pb = rpow(doh, real(0.875));       // doh**0.875
    const real num = (pb * real(0.936) + p2) - real(1.110);
    const real den = (pb * real(0.312) + p2) + real(0.329);
    r = real(0.243) * num / den + (real(1.0) - real(0.243));
  } else {
    r = real(1.0);
  }
  r = c_max(r, real(0.0));  // varmax: F90 5269
  r = c_min(r, real(1.0));
  if (d <= real(100.)) r = real(0.0);
  return r;
}

// pthl (5274-5299): partial function of the local heat flux
CPPWRF_HD inline real sms_pthl(real d, real h) {
  real r;
  if (h != real(0)) {
    const real doh = d / h;
    const real p2 = doh * doh;
    const real pb = rpow(doh, real(0.5));
    const real num = (pb * real(0.870) + p2) - real(0.913);
    const real den = (pb * real(0.153) + p2) + real(0.278);
    r = real(0.280) * num / den + (real(1.0) - real(0.280));
  } else {
    r = real(1.0);
  }
  r = c_max(r, real(0.0));  // varmax: F90 5297
  r = c_min(r, real(1.0));
  if (d <= real(100.)) r = real(0.0);
  return r;
}

// pu (5302-5326): partial function of the momentum flux
CPPWRF_HD inline real sms_pu(real d, real h) {
  real r;
  if (h != real(0)) {
    const real doh = d / h;
    const real p2 = doh * doh;
    const real pb = rpow(doh, real(0.6666667));
    const real num = pb * real(0.070) + p2;
    const real den = (pb * real(0.142) + p2) + real(0.071);
    r = num / den;
  } else {
    r = real(1.0);
  }
  r = c_max(r, real(0.0));  // varmax: F90 5324
  r = c_min(r, real(1.0));
  if (d <= real(100.)) r = real(0.0);
  return r;
}

// sqrt(dx/msftx * dy/msfty) as WRF writes it: ((dx / msftx) * dy) / msfty
CPPWRF_HD inline real sms_delxy(real dx, real dy, real mx, real my) { return std::sqrt(dx / mx * dy / my); }

// -----------------------------------------------------------------------------
// nonlocal_flux (4911-5239)
// -----------------------------------------------------------------------------
struct KSmsNonlocalFlux {
  View3<const real> rdzw, th_phy, u_phy, v_phy, rho, qv;
  View2<real> hfx;
  View2<const real> br, ust, wspd;
  BView2<const real> msftx, msfty;
  View3<real> nlflux;
  View2<real> gamu, gamv, hpbl;
  View2<int> kpbl;
  real dx, dy, tke_heat_flux;
  int isfflx, nz;
  bool has_qv;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    constexpr real r_d = real(287.0);
    constexpr real cp = real(7.0) * r_d / real(2.0);
    constexpr real r_v = real(461.6);
    constexpr real ep1 = r_v / r_d - real(1.0);
    constexpr real karman = real(0.4);
    constexpr real phifac = real(8.), d1 = real(0.02), d2 = real(0.05), zfmin = real(1.e-8);
    constexpr real h1 = real(0.33333335), h2 = real(0.6666667), tmin = real(1.e-2);
    constexpr real mltop = real(1.0), sfcfracn1 = real(0.075), nlfrac = real(0.68), enlfrac = real(-0.15);
    constexpr real a11 = real(1.0), a12 = real(-1.15), ezfac = real(1.5);
    constexpr real cpent = real(-0.4), rigsmax = real(100.), rimin = real(-100.);
    constexpr real entfmin = real(1.0), entfmax = real(5.0), sm = real(10.9);
    (void)a11;

    real zq[kLScaleLevels + 1], za[kLScaleLevels], thv[kLScaleLevels], entfacmf[kLScaleLevels];
    zq[0] = real(0.0);
    for (int k = 0; k < nz; ++k) zq[k + 1] = real(1.0) / rdzw(i, j, k) + zq[k];
    for (int k = 0; k < nz; ++k) za[k] = real(0.5) * (zq[k] + zq[k + 1]);
    real deltaoh = real(0.0), enlfrac2 = real(0.0);
    for (int k = 0; k < nz; ++k) nlflux(i, j, k) = real(0.0);
    for (int k = 0; k < nz; ++k) {
      const real tvcon = real(1.) + ep1 * (has_qv ? qv(i, j, k) : real(0));
      thv[k] = th_phy(i, j, k) * tvcon;
    }
    const real govrth = g / th_phy(i, j, 0);
    const real qv0 = has_qv ? qv(i, j, 0) : real(0);
    if (isfflx == 0 || isfflx == 2) {
      const real cpm = cp * (real(1.) + real(0.8) * qv0);
      hfx(i, j) = tke_heat_flux * cpm * rho(i, j, 0);
    }
    int kp = 1;  // kpbl (Fortran level)
    real hp = zq[0];
    bool pblflg = true, sfcflg = true;
    const real cpm = cp * (real(1.) + real(0.8) * qv0);
    const real sflux = (hfx(i, j) / cpm) / rho(i, j, 0);
    if (br(i, j) > real(0.0)) sfcflg = false;
    // PBL height by the theta method
    {
      const real thsfc = thv[0] + real(0.5);
      for (int k = 1; k < nz; ++k) {
        if (thv[k] > thsfc) {
          hp = za[k - 1] + (thsfc - thv[k - 1]) / (c_max(thv[k] - thv[k - 1], real(0.01))) * (za[k] - za[k - 1]);
          kp = k + 1;
          break;
        }
      }
    }
    if (hp < zq[1]) kp = 1;
    if (kp <= 1) pblflg = false;
    real wstar3, wscale;
    const real u = ust(i, j);
    if (sfcflg) {
      const real bfx0 = c_max(real(0.), sflux);  // WRF's object code: sflux wins a tie (varmax const)
      wstar3 = (govrth * bfx0 * hp);
    } else {
      wstar3 = real(0.);
    }
    {
      const real ust3 = u * (u * u);
      wscale = rpow(ust3 + phifac * karman * wstar3 * real(0.5), h1);
      wscale = c_min(u * real(16.0), wscale);  // varmax: F90 5146
      wscale = c_max(wscale, u / real(5.0));
    }
    const real delxy = sms_delxy(dx, dy, msftx(i, j), msfty(i, j));
    const real pu1 = sms_pu(delxy, hp);
    if ((sfcflg && sflux > real(0.0)) && (hp > real(0))) {
      // nonlocal momentum flux based on Brown and Grant (1997)
      const real w2 = wscale * wscale;
      const real brint = -(sm * u * u * wstar3 / (hp * (w2 * w2)));
      gamu(i, j) = pu1 * brint * u_phy(i, j, 0) / wspd(i, j);
      gamv(i, j) = pu1 * brint * v_phy(i, j, 0) / wspd(i, j);
    } else {
      pblflg = false;
    }
    if (pblflg) {
      const int k = kp - 2;  // Fortran kpbl - 1
      const real wm3 = wstar3 + (u * (u * u)) * real(5.);
      const real wm2 = rpow(wm3, h2);
      const real dthv = c_max(thv[k + 1] - thv[k], tmin);
      const real du = u_phy(i, j, k + 1) - u_phy(i, j, k);
      const real dv = v_phy(i, j, k + 1) - v_phy(i, j, k);
      // bfxpbl, dtheta, we and hfxpbl = we * dtheta (5172-5180): hfxpbl is set again below before any use
      const real delb = govrth * dthv;
      deltaoh = d1 * hp + d2 * wm2 / delb;
      deltaoh = c_max(ezfac * deltaoh, hp - za[k] - real(1.));
      deltaoh = c_min(deltaoh, hp);  // varmax: F90 5185
      real rg;
      if ((du != real(0)) || (dv != real(0))) {
        rg = delb * deltaoh / (du * du + dv * dv);
        rg = c_max(c_min(rg, rigsmax), rimin);
      } else {
        rg = rigsmax;
      }
      enlfrac2 = c_max(c_min(wm3 / wstar3 / (real(1.) + cpent / rg), entfmax), entfmin);
      enlfrac2 = enlfrac2 * enlfrac;
      for (int kk = 0; kk < nz; ++kk) {
        const real x = (zq[kk + 1] - hp) / deltaoh;
        entfacmf[kk] = std::sqrt(x * x);
      }
      deltaoh = deltaoh / hp;
      const real mlf = mltop - deltaoh;
      real zf1 = c_min(c_max((zq[1] / hp), zfmin), real(1.));
      const real sfcfracn = c_max(zf1, sfcfracn1);  // varmax: F90 5217
      const real sflux0 = (a12 * sfcfracn + real(1.0)) * sflux;
      const real snlflux0 = nlfrac * sflux0;
      const real amf1 = snlflux0 / sfcfracn;
      const real amf2 = -(snlflux0 / (mlf - sfcfracn));
      const real bmf2 = -(mlf * amf2);
      const real amf3 = snlflux0 * enlfrac2 / deltaoh;
      const real bmf3 = -(amf3 * mlf);
      real hfxpbl = amf3 + bmf3;
      const real pth1 = sms_pthnl(delxy, hp);
      hfxpbl = hfxpbl * pth1;
      for (int kk = 0; kk < nz; ++kk) {
        const real zfacmf = c_max((zq[kk + 1] / hp), zfmin);
        if (kk + 1 < kp) {
          real nl = nlflux(i, j, kk);
          if (zfacmf <= sfcfracn) {
            nl = amf1 * zfacmf;
          } else if (zfacmf <= mlf) {
            nl = amf2 * zfacmf + bmf2;
          }
          nl = nl + hfxpbl * libm::exp(-entfacmf[kk]);
          nl = nl * pth1;
          nlflux(i, j, kk) = nl;
        }
      }
    }
    hpbl(i, j) = hp;
    kpbl(i, j) = kp;
  }
};

// -----------------------------------------------------------------------------
// free_atmos_length (2665-2860)
// -----------------------------------------------------------------------------
struct KSmsFreeAtmosLength {
  View3<const real> rdzw, tke, theta;
  View3<real> elmin;
  int nz;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    real zfull[kLScaleLevels + 1];
    zfull[0] = real(0.);
    for (int k = 0; k < nz; ++k) zfull[k + 1] = real(1.0) / rdzw(i, j, k) + zfull[k];
    const int ktf = nz - 1;  // C++ index of WRF's ktf
    for (int k = 0; k < nz; ++k) {
      real zup = real(0.);
      real dlu = zfull[ktf + 1] - zfull[k] - real(1.0) / rdzw(i, j, k) / real(2.);
      real zzz = real(0.);
      real zup_inf = real(0.);
      const real beta = g / real(300.);
      const real tk = tke(i, j, k), thk = theta(i, j, k);
      if (k < ktf) {
        for (int izz = k; izz < ktf; ++izz) {
          const real dzt = (real(1.0) / rdzw(i, j, izz + 1) + real(1.0) / rdzw(i, j, izz)) / real(2.);
          zup = zup - beta * thk * dzt;
          zup = zup + beta * (theta(i, j, izz + 1) + theta(i, j, izz)) * dzt / real(2.);
          zzz = zzz + dzt;
          if (tk < zup && tk >= zup_inf) {
            const real bbb = (theta(i, j, izz + 1) - theta(i, j, izz)) / dzt;
            real tl;
            if (bbb != real(0)) {
              const real b0 = beta * (theta(i, j, izz) - thk);
              tl = (-(beta * (theta(i, j, izz) - thk)) +
                    std::sqrt(c_max(b0 * b0 + real(2.) * bbb * beta * (tk - zup_inf), real(0.)))) /  // varmax: F90 2793
                   bbb / beta;
            } else {
              if (theta(i, j, izz) != thk) {
                tl = (tk - zup_inf) / (beta * (theta(i, j, izz) - thk));
              } else {
                tl = real(0.);
              }
            }
            dlu = zzz - dzt + tl;
            break;
          }
          zup_inf = zup;
        }
      }
      real zdo = real(0.), zdo_sup = real(0.);
      real dld = zfull[k] + real(1.0) / rdzw(i, j, k) / real(2.);
      zzz = real(0.);
      if (k > 0) {
        for (int izz = k; izz > 0; --izz) {
          const real dzt = (real(1.0) / rdzw(i, j, izz - 1) + real(1.0) / rdzw(i, j, izz)) / real(2.);
          zdo = zdo + beta * thk * dzt;
          zdo = zdo - beta * (theta(i, j, izz - 1) + theta(i, j, izz)) * dzt / real(2.);
          zzz = zzz + dzt;
          if (tk < zdo && tk >= zdo_sup) {
            const real bbb = (theta(i, j, izz) - theta(i, j, izz - 1)) / dzt;
            real tl;
            if (bbb != real(0.)) {
              const real b0 = beta * (theta(i, j, izz) - thk);
              tl = (beta * (theta(i, j, izz) - thk) +
                    std::sqrt(c_max(b0 * b0 + real(2.) * bbb * beta * (tk - zdo_sup), real(0.)))) /  // varmax: F90 2830
                   bbb / beta;
            } else {
              if (theta(i, j, izz) != thk) {
                tl = (tk - zdo_sup) / (beta * (theta(i, j, izz) - thk));
              } else {
                tl = real(0.);
              }
            }
            dld = zzz - dzt + tl;
            break;
          }
          zdo_sup = zdo;
        }
      }
      const real dlg = (zfull[k] + zfull[k + 1]) / real(2.0);
      dld = c_min(dlg, dld);       // varmax: F90 2854
      real em = c_min(dld, dlu);   // varmax: F90 2856
      em = em / (real(1.) + (em / real(2000.)));
      elmin(i, j, k) = em;
    }
  }
};

// -----------------------------------------------------------------------------
// meso_length_scale (2411-2662)
// -----------------------------------------------------------------------------
struct KSmsMesoLengthScale {
  View3<const real> rdzw, rdz, tke, p8w, t8w, theta, rho, qv, elmin;
  View2<real> hfx;
  View2<const real> rmol, hpbl;
  View3<real> dlk;
  real tke_heat_flux;
  int isfflx, i_start, ni, nz;
  bool has_qv;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    constexpr real r_d = real(287.0);
    constexpr real cp = real(7.0) * r_d / real(2.0);
    constexpr real p1000mb = real(100000.0);
    constexpr real karman = real(0.4);
    constexpr real alp1 = real(0.8), alp2 = real(1.0), alp3 = real(1.0), alp4 = real(100.0);
    constexpr real minzi = real(300.), maxdz = real(750.), mindz = real(300.);
    const int lane_i = i - i_start;

    real zfull[kLScaleLevels + 1], za[kLScaleLevels], dthrdn[kLScaleLevels], qtke[kLScaleLevels];
    zfull[0] = real(0.);
    for (int k = 0; k < nz; ++k) zfull[k + 1] = real(1.0) / rdzw(i, j, k) + zfull[k];
    for (int k = 0; k < nz; ++k) za[k] = (zfull[k] + zfull[k + 1]) / real(2.0);
    for (int k = 1; k < nz - 1; ++k) {
      const real tmpdz = real(1.0) / rdz(i, j, k + 1) + real(1.0) / rdz(i, j, k);
      dthrdn[k] = (theta(i, j, k + 1) - theta(i, j, k - 1)) / tmpdz;
    }
    {
      const int k = 0;
      const real tmpdz = real(1.0) / rdzw(i, j, k + 1) + real(1.0) / rdzw(i, j, k);
      const real thetasfc = t8w(i, j, 0) / cppwrf::vm::pow(p8w(i, j, k) / p1000mb, r_d / cp, lane_i, ni);
      dthrdn[0] = (theta(i, j, 1) - thetasfc) / tmpdz;
    }
    {
      const int k = nz - 1;
      const real tmpdz = real(1.0) / rdz(i, j, k) + real(0.5) / rdzw(i, j, k);
      const real thetatop = t8w(i, j, nz) / cppwrf::vm::pow(p8w(i, j, nz) / p1000mb, r_d / cp, lane_i, ni);
      dthrdn[k] = (thetatop - theta(i, j, k - 1)) / tmpdz;
    }
    for (int k = 0; k < nz; ++k) qtke[k] = std::sqrt(real(2.0) * tke(i, j, k));
    real elt = real(1.0e-5), vsc = real(1.0e-5);
    for (int k = 0; k < nz; ++k) {
      const real qdz = qtke[k] * (real(1.0) / rdzw(i, j, k));
      elt = elt + qdz * za[k];
      vsc = vsc + qdz;
    }
    elt = alp1 * elt / vsc;
    const real qv0 = has_qv ? qv(i, j, 0) : real(0);
    if (isfflx == 0 || isfflx == 2) {
      const real cpm = cp * (real(1.) + real(0.8) * qv0);
      hfx(i, j) = tke_heat_flux * cpm * rho(i, j, 0);
    }
    const real cpm = cp * (real(1.) + real(0.8) * qv0);
    const real sflux = (hfx(i, j) / cpm) / rho(i, j, 0);
    const real gtr = g / real(300.);
    const real rm = rmol(i, j);
    const real zi2 = c_max(hpbl(i, j), minzi);  // varmax: F90 2653
    real hh1 = c_max(real(0.3) * zi2, mindz);   // varmax: F90 2654
    hh1 = c_min(hh1, maxdz);                    // varmax: F90 2655
    const real hh2 = hh1 / real(2.0);
    for (int k = 0; k < nz; ++k) {
      real elb, elf;
      if (dthrdn[k] > real(0.0)) {
        const real n2 = gtr * dthrdn[k];
        const real qcv = rpow(gtr * c_max(sflux, real(0.0)) * elt, real(1.0) / real(3.0));
        elb = qtke[k] / std::sqrt(n2) * (alp2 + alp3 * std::sqrt(qcv / (elt * std::sqrt(n2))));
        elf = alp2 * qtke[k] / std::sqrt(n2);
      } else {
        elb = real(1.0e10);
        elf = elb;
      }
      real els;
      if (rm > real(0.0)) {
        els = karman * za[k] / (real(1.0) + real(2.7) * c_min(za[k] * rm, real(1.0)));
      } else {
        const real coe = rpow(real(1.0) - alp4 * za[k] * rm, real(0.2));
        els = real(1.0) * karman * za[k] * coe;
      }
      real dl = c_min(elb / (elb / elt + elb / els + real(1.0)), elf);
      // blending with BouLac's length scale of the free atmosphere above the PBL (zi) and the transition layer (h1)
      const real wt = real(.5) * cppwrf::vm::tanh((za[k] - (zi2 + hh1)) / hh2, lane_i, ni) + real(.5);
      dl = dl * (real(1.) - wt) + real(0.4) * elmin(i, j, k) * wt;
      dlk(i, j, k) = dl;
    }
  }
};

// -----------------------------------------------------------------------------
// tke_km, km_opt 5 (2049-2336: dthrdn 2163-2188, then 2253-2333)
// -----------------------------------------------------------------------------
struct KSmsTkeKm {
  View3<const real> tke, p8w, t8w, theta, rdz, rdzw, defor11, defor22, defor12, zx, zy, dlk;
  BView2<const real> msftx, msfty;
  View2<const real> hpbl;
  View3<real> xkmh, xkmv, xkhh, xkhv, xkmv_meso;
  real dx, dy, c_k, c_s, prandtl, tke_seed;
  int diff_opt, i_start, ni, nz;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    constexpr real r_d = real(287.0);
    constexpr real cp = real(7.0) * r_d / real(2.0);
    constexpr real p1000mb = real(100000.0);
    constexpr real xkmvo = real(0.0), xkhvo = real(0.0);
    const int lane_i = i - i_start;
    real dthrdn[kLScaleLevels];
    for (int k = 1; k < nz - 1; ++k) {
      const real tmpdz = real(1.0) / rdz(i, j, k + 1) + real(1.0) / rdz(i, j, k);
      dthrdn[k] = (theta(i, j, k + 1) - theta(i, j, k - 1)) / tmpdz;
    }
    {
      const int k = 0;
      const real tmpdz = real(1.0) / rdzw(i, j, k + 1) + real(1.0) / rdzw(i, j, k);
      const real thetasfc = t8w(i, j, 0) / cppwrf::vm::pow(p8w(i, j, k) / p1000mb, r_d / cp, lane_i, ni);
      dthrdn[0] = (theta(i, j, 1) - thetasfc) / tmpdz;
    }
    {
      const int k = nz - 1;
      const real tmpdz = real(1.0) / rdz(i, j, k) + real(0.5) / rdzw(i, j, k);
      const real thetatop = t8w(i, j, nz) / cppwrf::vm::pow(p8w(i, j, nz) / p1000mb, r_d / cp, lane_i, ni);
      dthrdn[k] = (thetatop - theta(i, j, k - 1)) / tmpdz;
    }
    const real pr = prandtl;
    const real mx = msftx(i, j), my = msfty(i, j);
    for (int k = 0; k < nz; ++k) {
      // smag_2d horizontal diffusivity
      real def2 = real(0.25) * ((defor11(i, j, k) - defor22(i, j, k)) * (defor11(i, j, k) - defor22(i, j, k)));
      const real t12 = real(0.25) * (defor12(i, j, k) + defor12(i, j + 1, k) + defor12(i + 1, j, k) +
                                     defor12(i + 1, j + 1, k));
      def2 = def2 + t12 * t12;
      real mlen_h = std::sqrt(dx / mx * dy / my);
      real tmp = std::sqrt(def2);
      real xkmh_s = c_s * c_s * mlen_h * mlen_h * tmp;
      xkmh_s = c_min(xkmh_s, real(10.) * mlen_h);
      real xkhh_s = xkmh_s / pr;
      if (diff_opt == 2) {
        const real dxm = dx / mx;
        const real dym = dy / my;
        const real tmpzx = (real(0.25) * (std::abs(zx(i, j, k)) + std::abs(zx(i + 1, j, k)) + std::abs(zx(i, j, k + 1)) +
                                          std::abs(zx(i + 1, j, k + 1))) *
                            rdzw(i, j, k) * dxm);
        const real tmpzy = (real(0.25) * (std::abs(zy(i, j, k)) + std::abs(zy(i, j + 1, k)) + std::abs(zy(i, j, k + 1)) +
                                          std::abs(zy(i, j + 1, k + 1))) *
                            rdzw(i, j, k) * dym);
        const real alpha = c_max(std::sqrt(tmpzx * tmpzx + tmpzy * tmpzy), real(1.0));
        const real def_limit = c_max(real(10.) / mlen_h, real(1.e-3));
        if (tmp > def_limit) {
          xkmh_s = xkmh_s / (alpha * alpha);
        } else {
          xkmh_s = xkmh_s / (alpha);
        }
        xkhh_s = xkmh_s / pr;
      }
      // diffusivity based on TKE
      mlen_h = std::sqrt(dx / mx * dy / my);
      tmp = std::sqrt(c_max(tke_seed, tke(i, j, k)));  // varmax: F90 2302
      const real deltas = real(1.0) / rdzw(i, j, k);
      real mlen_v = deltas;
      if (dthrdn[k] > real(0.)) {
        const real mlen_s = real(0.76) * tmp / rpow(std::abs(g / theta(i, j, k) * dthrdn[k]), real(0.5));
        mlen_v = c_min(mlen_s, mlen_v);  // varmax: F90 2307
      }
      // length scales multiplied by the partial functions of the grid-size dependency
      const real delxy = std::sqrt(dx / mx * dy / my);
      const real pth1 = sms_pthl(delxy, hpbl(i, j));
      const real pu1 = sms_pu(delxy, hpbl(i, j));
      const real xkmh_t = c_k * tmp * mlen_h;
      real meso = real(0.4) * tmp * dlk(i, j, k);  // diffusivity with the mesoscale length scale
      meso = meso + xkmvo;
      xkmv_meso(i, j, k) = meso;
      const real xkmv_les = c_k * tmp * mlen_v;  // diffusivity with the LES length scale
      real kmv = (real(1.0) - pu1) * xkmv_les + pu1 * meso;
      kmv = c_min(kmv, real(1000.));
      const real pr_inv_h = real(1.) / prandtl;
      const real pr_inv_v_les = real(1.0) + real(2.0) * mlen_v / deltas;
      const real pr_inv_v_meso = real(1.0);
      const real xkhh_t = xkmh_t * pr_inv_h;
      real khv = kmv * (real(1.0) - pth1) * pr_inv_v_les + pth1 * (pr_inv_v_meso * kmv + xkhvo);
      khv = c_min(khv, real(1000.));
      xkmv(i, j, k) = kmv;
      xkhv(i, j, k) = khv;
      // blending of the horizontal K of the deformation and of the TKE
      xkmh(i, j, k) = pth1 * xkmh_s + (real(1.0) - pth1) * xkmh_t;
      xkhh(i, j, k) = pth1 * xkhh_s + (real(1.0) - pth1) * xkhh_t;
    }
  }
};

// -----------------------------------------------------------------------------
// vertical_diffusion_implicit (7616-8475) and tridiag (7583-7612)
// -----------------------------------------------------------------------------
// tridiag(n, a, b, c, d): the system's solution in d (c(n) set to 0; a(1) unused), q the work column
CPPWRF_HD inline void sms_tridiag(int n, const real* a, const real* b, real* c, real* d, real* q) {
  c[n - 1] = real(0.);
  q[0] = -(c[0] / b[0]);
  d[0] = d[0] / b[0];
  for (int i = 1; i < n; ++i) {
    const real p = real(1.) / (b[i] + a[i] * q[i - 1]);
    q[i] = -(c[i] * p);
    d[i] = (d[i] - a[i] * d[i - 1]) * p;
  }
  for (int i = n - 2; i >= 0; --i) d[i] = d[i] + q[i] * d[i + 1];
}

// u (7759-7851): the u points i_start .. i_end of WRF's u ranges
struct KSmsImplU {
  View3<const real> u_2, v_2, rho, xkmv, xkmv_meso, rdz;
  View2<const real> mu, ust, gamu;
  View1<const real> fnm, fnp, dnw, c1h, c2h;
  View3<real> ru_tendf;
  real dt;
  int nz;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    constexpr real epsilon = real(1.E-15);
    const int ktf = nz - 1;
    real xm[kLScaleLevels + 1], xs[kLScaleLevels + 1];
    real a[kLScaleLevels], b[kLScaleLevels], c[kLScaleLevels], d[kLScaleLevels], q[kLScaleLevels];
    for (int k = 1; k <= ktf; ++k) {
      const real rhoavg_u = real(0.5) * (fnm(k) * (rho(i, j, k) + rho(i - 1, j, k)) +
                                         fnp(k) * (rho(i, j, k - 1) + rho(i - 1, j, k - 1)));
      xm[k] = real(0.5) * rhoavg_u * (fnm(k) * (xkmv_meso(i, j, k) + xkmv_meso(i - 1, j, k)) +
                                      fnp(k) * (xkmv_meso(i, j, k - 1) + xkmv_meso(i - 1, j, k - 1)));
      xs[k] = real(0.5) * rhoavg_u * (fnm(k) * (xkmv(i, j, k) + xkmv(i - 1, j, k)) +
                                      fnp(k) * (xkmv(i, j, k - 1) + xkmv(i - 1, j, k - 1)));
    }
    xm[0] = real(0.0);
    xm[ktf + 1] = real(0.0);
    xs[0] = real(0.0);
    xs[ktf + 1] = real(0.0);
    const real gamuavg = real(0.5) * (gamu(i, j) + gamu(i - 1, j));
    auto rdz_u = [&](int k) { return real(2.) / (real(1.) / rdz(i, j, k) + real(1.) / rdz(i - 1, j, k)); };
    auto muavg = [&](int k) {
      return real(0.5) * ((c1h(k) * mu(i, j) + c2h(k)) + (c1h(k) * mu(i - 1, j) + c2h(k)));
    };
    const real vavg = (v_2(i, j, 0) + v_2(i, j + 1, 0) + v_2(i - 1, j, 0) + v_2(i - 1, j + 1, 0)) / real(4);
    const real v0_u = std::sqrt((u_2(i, j, 0) * u_2(i, j, 0)) + (vavg * vavg)) + epsilon;
    const real ustar = real(0.5) * (ust(i, j) + ust(i - 1, j));
    const real tao_xz = ustar * ustar * (rho(i, j, 0) + rho(i - 1, j, 0)) / (real(2.) * v0_u);
    {
      const int k = 0;
      const real rdz_w = -g / (dnw(k)) / muavg(k);
      a[k] = real(0.);
      b[k] = real(1.) + rdz_w * (rdz_u(k + 1) * xs[k + 1] + tao_xz) * dt;
      c[k] = -(rdz_w * rdz_u(k + 1) * xs[k + 1] * dt);
      d[k] = u_2(i, j, 0);
    }
    for (int k = 1; k < ktf; ++k) {
      const real rdz_w = -g / (dnw(k)) / muavg(k);
      a[k] = -(rdz_w * rdz_u(k) * xs[k] * dt);
      b[k] = real(1) + rdz_w * (rdz_u(k + 1) * xs[k + 1] + rdz_u(k) * xs[k]) * dt;
      c[k] = -(rdz_w * rdz_u(k + 1) * xs[k + 1] * dt);
      d[k] = -(rdz_w * (xm[k + 1] - xm[k]) * dt * gamuavg) + u_2(i, j, k);
    }
    a[ktf] = real(0.);
    b[ktf] = real(1.);
    c[ktf] = real(0.);
    d[ktf] = u_2(i, j, ktf);
    sms_tridiag(nz, a, b, c, d, q);
    for (int k = 0; k <= ktf; ++k) ru_tendf(i, j, k) = ru_tendf(i, j, k) + muavg(k) * (d[k] - u_2(i, j, k)) / dt;
  }
};

// v (7853-7974)
struct KSmsImplV {
  View3<const real> u_2, v_2, rho, xkmv, xkmv_meso, rdz;
  View2<const real> mu, ust, gamv;
  View1<const real> fnm, fnp, dnw, c1h, c2h;
  View3<real> rv_tendf;
  real dt;
  int nz;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    constexpr real epsilon = real(1.E-15);
    const int ktf = nz - 1;
    real xm[kLScaleLevels + 1], xs[kLScaleLevels + 1];
    real a[kLScaleLevels], b[kLScaleLevels], c[kLScaleLevels], d[kLScaleLevels], q[kLScaleLevels];
    for (int k = 1; k <= ktf; ++k) {
      const real rhoavg_v = real(0.5) * (fnm(k) * (rho(i, j, k) + rho(i, j - 1, k)) +
                                         fnp(k) * (rho(i, j, k - 1) + rho(i, j - 1, k - 1)));
      xm[k] = real(0.5) * rhoavg_v * (fnm(k) * (xkmv_meso(i, j, k) + xkmv_meso(i, j - 1, k)) +
                                      fnp(k) * (xkmv_meso(i, j, k - 1) + xkmv_meso(i, j - 1, k - 1)));
      xs[k] = real(0.5) * rhoavg_v * (fnm(k) * (xkmv(i, j, k) + xkmv(i, j - 1, k)) +
                                      fnp(k) * (xkmv(i, j, k - 1) + xkmv(i, j - 1, k - 1)));
    }
    xm[0] = real(0.0);
    xm[ktf + 1] = real(0.0);
    xs[0] = real(0.0);
    xs[ktf + 1] = real(0.0);
    const real gamvavg = real(0.5) * (gamv(i, j) + gamv(i, j - 1));
    auto muavg = [&](int k) {
      return real(0.5) * ((c1h(k) * mu(i, j) + c2h(k)) + (c1h(k) * mu(i, j - 1) + c2h(k)));
    };
    auto rdz_v = [&](int k) { return real(2.) / (real(1.) / rdz(i, j, k) + real(1.) / rdz(i, j - 1, k)); };
    const real uavg = (u_2(i, j, 0) + u_2(i, j - 1, 0) + u_2(i + 1, j, 0) + u_2(i + 1, j - 1, 0)) / real(4);
    const real v0_v = std::sqrt((v_2(i, j, 0) * v_2(i, j, 0)) + (uavg * uavg)) + epsilon;
    const real ustar = real(0.5) * (ust(i, j) + ust(i, j - 1));
    const real tao_yz = ustar * ustar * (rho(i, j, 0) + rho(i, j - 1, 0)) / (real(2.) * v0_v);
    {
      const int k = 0;
      const real rdz_w = -g / (dnw(k)) / muavg(k);
      a[k] = real(0.);
      b[k] = real(1.) + rdz_w * (rdz_v(k + 1) * xs[k + 1] + tao_yz) * dt;
      c[k] = -(rdz_w * rdz_v(k + 1) * xs[k + 1] * dt);
      d[k] = v_2(i, j, 0);
    }
    for (int k = 1; k < ktf; ++k) {
      const real rdz_w = -g / (dnw(k)) / muavg(k);
      a[k] = -(rdz_w * rdz_v(k) * xs[k] * dt);
      b[k] = real(1.) + rdz_w * (rdz_v(k + 1) * xs[k + 1] + rdz_v(k) * xs[k]) * dt;
      c[k] = -(rdz_w * rdz_v(k + 1) * xs[k + 1] * dt);
      d[k] = -(rdz_w * (xm[k + 1] - xm[k]) * dt * gamvavg) + v_2(i, j, k);
    }
    a[ktf] = real(0.);
    b[ktf] = real(1.);
    c[ktf] = real(0.);
    d[ktf] = v_2(i, j, ktf);
    sms_tridiag(nz, a, b, c, d, q);
    for (int k = 0; k <= ktf; ++k) rv_tendf(i, j, k) = rv_tendf(i, j, k) + muavg(k) * (d[k] - v_2(i, j, k)) / dt;
  }
};

// w (7976-8021): w levels 2 .. ktf (C++ 1 .. nz - 1); WRF averages xkmh (not xkmv) times rho
struct KSmsImplW {
  View3<const real> w_2, rho, xkmh, rdzw;
  View2<const real> mu;
  View1<const real> dn, c1f, c2f;
  View3<real> rw_tendf;
  real dt;
  int nz;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    const int ktf = nz - 1;
    real a1[kLScaleLevels], b1[kLScaleLevels], c1[kLScaleLevels], d1[kLScaleLevels], q[kLScaleLevels];
    for (int k = 1; k <= ktf; ++k) {
      const real rdz_z = -g / dn(k) / (c1f(k) * mu(i, j) + c2f(k));
      const real xw0 = xkmh(i, j, k - 1) * rho(i, j, k - 1), xw1 = xkmh(i, j, k) * rho(i, j, k);
      a1[k - 1] = -(rdz_z * rdzw(i, j, k - 1) * xw0 * dt);
      b1[k - 1] = real(1.) + rdz_z * (rdzw(i, j, k) * xw1 + rdzw(i, j, k - 1) * xw0) * dt;
      c1[k - 1] = -(rdz_z * rdzw(i, j, k) * xw1 * dt);
      d1[k - 1] = w_2(i, j, k);
    }
    sms_tridiag(ktf, a1, b1, c1, d1, q);
    for (int k = 1; k <= ktf; ++k)
      rw_tendf(i, j, k) = rw_tendf(i, j, k) + (c1f(k) * mu(i, j) + c2f(k)) * (d1[k - 1] - w_2(i, j, k)) / dt;
  }
};

// theta (8023-8139), use_theta_m = 1: the nonlocal heat flux and the surface fluxes hfx / qfx
struct KSmsImplT {
  View3<const real> thp, theta, rho, xkhv, rdz, nlflux, qv;
  View1<const real> t_base, fnm, fnp, dnw, c1h, c2h;
  View2<const real> mu, hfx, qfx;
  View3<real> rt_tendf;
  real dt;
  int nz;
  bool mix_full_fields, has_qv;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    constexpr real r_d = real(287.0);
    constexpr real cp = real(7.0) * r_d / real(2.0);
    constexpr real rvovrd = real(461.6) / r_d;
    const int ktf = nz - 1;
    real xk[kLScaleLevels + 1], nr[kLScaleLevels + 1], vm[kLScaleLevels];
    real a[kLScaleLevels], b[kLScaleLevels], c[kLScaleLevels], d[kLScaleLevels], q[kLScaleLevels];
    for (int k = 0; k < nz; ++k) vm[k] = mix_full_fields ? thp(i, j, k) : thp(i, j, k) - t_base(k);
    for (int k = 1; k <= ktf; ++k) {
      xk[k] = (fnm(k) * xkhv(i, j, k) + fnp(k) * xkhv(i, j, k - 1)) * (fnm(k) * rho(i, j, k) + fnp(k) * rho(i, j, k - 1));
      nr[k] = nlflux(i, j, k) * (fnm(k) * rho(i, j, k) + fnp(k) * rho(i, j, k - 1));
    }
    xk[0] = real(0.0);
    xk[ktf + 1] = real(0.0);
    const real qv0 = has_qv ? qv(i, j, 0) : real(0);
    const real cpm = cp * (real(1.) + real(0.8) * qv0);
    {
      const int k = 0;
      const real rdz_w = -g / dnw(k) / (c1h(k) * mu(i, j) + c2h(k));
      a[k] = real(0.);
      b[k] = real(1.) + rdz_w * (rdz(i, j, k + 1) * xk[k + 1]) * dt;
      c[k] = -(rdz_w * rdz(i, j, k + 1) * xk[k + 1] * dt);
      const real qfac = real(1.) + rvovrd * qv0;
      d[k] = vm[0] - dt * rdz_w * nr[k + 1] * qfac +
             dt * rdz_w * (qfac * hfx(i, j) / cpm + real(1.61) * theta(i, j, 0) * qfx(i, j));
    }
    const real qfac = real(1.) + rvovrd * qv0;
    for (int k = 1; k < ktf; ++k) {
      const real rdz_w = -g / dnw(k) / (c1h(k) * mu(i, j) + c2h(k));
      a[k] = -(rdz_w * rdz(i, j, k) * xk[k] * dt);
      b[k] = real(1.) + rdz_w * (rdz(i, j, k + 1) * xk[k + 1] + rdz(i, j, k) * xk[k]) * dt;
      c[k] = -(rdz_w * rdz(i, j, k + 1) * xk[k + 1] * dt);
      d[k] = -(rdz_w * (nr[k + 1] - nr[k]) * qfac * dt) + vm[k];
    }
    a[ktf] = real(0.);
    b[ktf] = real(1.);
    c[ktf] = real(0.);
    d[ktf] = vm[ktf];
    sms_tridiag(nz, a, b, c, d, q);
    for (int k = 0; k <= ktf; ++k)
      rt_tendf(i, j, k) = rt_tendf(i, j, k) + (c1h(k) * mu(i, j) + c2h(k)) * (d[k] - vm[k]) / dt;
  }
};

// TKE (8141-8202): implicit vertical diffusion (2 xkmv) and dissipation (l_diss)
struct KSmsImplTke {
  View3<const real> tke, rho, xkmv, rdz, l_diss;
  View1<const real> fnm, fnp, dnw, c1h, c2h;
  View2<const real> mu;
  View3<real> tke_tendf;
  real dt;
  int nz;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    const int ktf = nz - 1;
    real xk[kLScaleLevels + 1];
    real a[kLScaleLevels], b[kLScaleLevels], c[kLScaleLevels], d[kLScaleLevels], q[kLScaleLevels];
    for (int k = 1; k <= ktf; ++k)
      xk[k] = (fnm(k) * real(2.) * xkmv(i, j, k) + fnp(k) * real(2.) * xkmv(i, j, k - 1)) *
              (fnm(k) * rho(i, j, k) + fnp(k) * rho(i, j, k - 1));
    xk[0] = real(0.0);
    xk[ktf + 1] = real(0.0);
    for (int k = 0; k < ktf; ++k) {
      const real rdz_w = -(g / dnw(k) / (c1h(k) * mu(i, j) + c2h(k)));
      const real ld = l_diss(i, j, k), tk = tke(i, j, k);
      real beta;
      if (ld != real(0)) {
        beta = real(1.5) * std::sqrt(tk) / ld;
      } else {
        beta = real(0.);
      }
      a[k] = -(real(2.0) * xk[k] * dt * rdz_w * rdz(i, j, k));
      b[k] = real(1.0) + real(2.0) * dt * rdz_w * (rdz(i, j, k) * xk[k] + rdz(i, j, k + 1) * xk[k + 1]) + dt * beta;
      c[k] = -(real(2.0) * xk[k + 1] * dt * rdz(i, j, k + 1) * rdz_w);
      d[k] = tk;
      if (ld != real(0)) d[k] = d[k] + real(0.5) * dt * rpow(tk, real(1.5)) / ld;
    }
    a[ktf] = real(0.);
    b[ktf] = real(1.);
    c[ktf] = real(0.);
    d[ktf] = real(0.);
    sms_tridiag(nz, a, b, c, d, q);
    for (int k = 0; k <= ktf; ++k)
      tke_tendf(i, j, k) = tke_tendf(i, j, k) + (c1h(k) * mu(i, j) + c2h(k)) * (d[k] - tke(i, j, k)) / dt;
  }
};

// moist (8204-8318), scalar (8320-8378), tracer (8380-8424) species: K = xkhv; base subtracted from qv
// (mix_full_fields = .false.), the surface moisture flux qfx into qv's bottom level
struct KSmsImplS {
  View3<const real> s, rho, xkhv, rdz;
  View1<const real> base, fnm, fnp, dnw, c1h, c2h;
  View2<const real> mu, qfx;
  View3<real> tendf;
  real dt;
  int nz;
  bool sub_base, is_qv;

  CPPWRF_HD void operator()(int i, int j) const {
    constexpr real g = real(9.81);
    const int ktf = nz - 1;
    real xk[kLScaleLevels + 1], vm[kLScaleLevels];
    real a[kLScaleLevels], b[kLScaleLevels], c[kLScaleLevels], d[kLScaleLevels], q[kLScaleLevels];
    for (int k = 0; k < nz; ++k) vm[k] = sub_base ? s(i, j, k) - base(k) : s(i, j, k);
    for (int k = 1; k <= ktf; ++k)
      xk[k] = (fnm(k) * xkhv(i, j, k) + fnp(k) * xkhv(i, j, k - 1)) * (fnm(k) * rho(i, j, k) + fnp(k) * rho(i, j, k - 1));
    xk[0] = real(0.0);
    xk[ktf + 1] = real(0.0);
    {
      const int k = 0;
      const real rdz_w = -g / dnw(k) / (c1h(k) * mu(i, j) + c2h(k));
      a[k] = real(0.);
      b[k] = real(1.) + rdz_w * (rdz(i, j, k + 1) * xk[k + 1]) * dt;
      c[k] = -(rdz_w * rdz(i, j, k + 1) * xk[k + 1] * dt);
      d[k] = is_qv ? vm[k] + dt * rdz_w * qfx(i, j) : vm[k];
    }
    for (int k = 1; k < ktf; ++k) {
      const real rdz_w = -g / dnw(k) / (c1h(k) * mu(i, j) + c2h(k));
      a[k] = -(rdz_w * rdz(i, j, k) * xk[k] * dt);
      b[k] = real(1.) + rdz_w * (rdz(i, j, k + 1) * xk[k + 1] + rdz(i, j, k) * xk[k]) * dt;
      c[k] = -(rdz_w * rdz(i, j, k + 1) * xk[k + 1] * dt);
      d[k] = vm[k];
    }
    a[ktf] = real(0.);
    b[ktf] = real(1.);
    c[ktf] = real(0.);
    d[ktf] = vm[ktf];
    sms_tridiag(nz, a, b, c, d, q);
    for (int k = 0; k <= ktf; ++k)
      tendf(i, j, k) = tendf(i, j, k) + (c1h(k) * mu(i, j) + c2h(k)) * (d[k] - vm[k]) / dt;
  }
};

}  // namespace cppwrf::dyn::diffusion
