// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Implicit-explicit vertical advection (IEVA, WRF namelist zadvect_implicit = 1; Shchepetkin 2015, Wicker and
// Skamarock 2020): WRF v4.8.0 dyn_em/module_ieva_em.F and its call sites in module_em.F (rk_tendency,
// rk_scalar_tend) and module_advect_em.F (advect_scalar_mono's ieva_corr). Active on the last RK stage only
// (CHK_IEVA: rk_step == rk_order). C++ k = Fortran k - 1.
//
// WW_SPLIT splits the eta velocity ww into an explicit part wwE (the usual advection routines) and an implicit part
// wwI (a first-order upwind vertical advection solved column by column with a tridiagonal system). Precision as
// WRF's object code in both builds:
//   WW_SPLIT's locals cr, cx, cy, cw_max2, cw_min, cw, cff are REAL(KIND=4) in WRF's -r8 build too, cw_max and wfrac
//   (implicitly typed) default REAL: the float roundings below are those of the real*8 WRF;
//   the tridiagonal systems (at, bt, ct, rt, bb, TRIDIAG2D) are REAL(KIND=8) in WRF's real*4 build too: the REAL
//   coefficients are formed in REAL and stored in double, the system is assembled and solved in double, and the
//   solution comes back with sngl(), which narrows to real*4 in the real*4 build and is a no-op in the -r8 build
//   (gfortran's SNGL returns the default real kind: real*8 under -fdefault-real-8).
// The coefficients are formed level by level during the forward sweep (the same values as WRF's coefficient loop
// before TRIDIAG2D); the sweep keeps gam and bb of a column in local arrays.
#include <cmath>

#include "core/backend.hpp"
#include "core/constants.hpp"
#include "core/field.hpp"
#include "dyn/large_step.hpp"

namespace cppwrf::dyn::ieva {

inline constexpr int kMaxLevels = 200;  // mass levels of a column (local sweep arrays); checked on the host

// module_ieva_em.F's REAL parameters, in the build's REAL (gfortran folds them in that kind, one rounding per
// operation): alpha_max = 1.1, alpha_min = 0.8, cmnx_ratio = alpha_min/alpha_max, cutoff = 2.0 - cmnx_ratio,
// r4cmx = 1.0/(4.0 - 4.0*cmnx_ratio), Ceps = 0.9
struct Consts {
  real alpha_max, cmnx, cutoff, r4cmx, ceps;
  static Consts make() {
    const real am = real(1.1), an = real(0.8);
    const real cm = an / am;
    return Consts{am, cm, real(2.0) - cm, real(1.0) / (real(4.0) - real(4.0) * cm), real(0.9)};
  }
};

// TRIDIAG2D for one column, levels ks..ke: coef(k, a, b, c, r) gives the k-th row (double)
template <class C>
CPPWRF_HD inline void tridiag(int ks, int ke, const C& coef, double* gam, double* bb) {
  double a, b, c, r;
  coef(ks, a, b, c, r);
  double bet = b;
  bb[ks] = r / bet;
  double cprev = c;
  for (int k = ks + 1; k <= ke; ++k) {
    coef(k, a, b, c, r);
    gam[k] = cprev / bet;
    bet = b - a * gam[k];
    bb[k] = (r - a * bb[k - 1]) / bet;
    cprev = c;
  }
  for (int k = ke - 1; k >= ks; --k) bb[k] = bb[k] - gam[k + 1] * bb[k + 1];
}

// the upwind coefficients of advect_{s,u,v,w}_implicit from wiL, wiR (REAL), stored in double:
// at = -dt_rk*max(wiL,0.0), ct = dt_rk*min(wiR,0.0), btmp = dt_rk*(max(wiR,0.0) - min(wiL,0.0)), bt = 1.0 + btmp
struct Upwind {
  double at, ct, btmp, bt;
  CPPWRF_HD static Upwind of(real wiL, real wiR, real dt) {
    Upwind u;
    u.at = double(-(dt * c_max(wiL, real(0))));
    u.ct = double(dt * c_min(wiR, real(0)));
    u.btmp = double(dt * (c_max(wiR, real(0)) - c_min(wiL, real(0))));
    u.bt = double(real(1)) + u.btmp;
    return u;
  }
};

// WW_SPLIT (the IEVA branch): wwE, wwI at the w levels of mass column (i, j). k = 0 and nz (WRF 1 and kte): wwE = ww,
// wwI = 0. u, v, ww, mut and dt are the caller's: rk_tendency passes u_2, v_2, ww, mut, grid%dt; rk_scalar_tend
// u_1, v_1, ww_m, muts and dt_rk * (rk_order - rk_step + 1) (= grid%dt on the last stage)
struct KWWSplit {
  View3<const real> u, v, ww; View2<const real> mut; VCoef c; Consts q;
  View3<real> wwE, wwI; real rdx, rdy, dt; int nz;
  CPPWRF_HD void operator()(int i, int j, int k) const {
    if (k == 0 || k == nz) {
      wwE(i, j, k) = ww(i, j, k);
      wwI(i, j, k) = real(0.0);
      return;
    }
    // REAL(KIND=4) cx, cy: the default-REAL expression rounded to float
    const float cx = float(real(0.25) * rdx * (((u(i + 1, j, k) + u(i, j, k)) + u(i + 1, j, k - 1)) + u(i, j, k - 1)));
    const float cy = float(real(0.25) * rdy * (((v(i, j + 1, k) + v(i, j, k)) + v(i, j + 1, k - 1)) + v(i, j, k - 1)));
    const float s = std::sqrt(cx * cx + cy * cy);  // sqrt(cx**2 + cy**2) in REAL(4)
    const real cw_max = c_max(q.alpha_max - dt * q.ceps * real(s), real(0.0));
    const float cr = float(ww(i, j, k) * dt * c.rdnw(k) / (c.c1f(k) * mut(i, j) + c.c2f(k)));
    const real wv = ww(i, j, k);
    if (cw_max > real(0.0)) {
      const float cw_max2 = float(cw_max * cw_max);
      const float cw_min = float(cw_max * q.cmnx);
      const float cw = std::fabs(cr);
      float cff;
      if (cw < cw_min) {
        cff = cw_max2;
      } else if (real(cw) < q.cutoff * real(cw_min)) {
        const float d = cw - cw_min;
        cff = float(real(cw_max2) + q.r4cmx * real(d * d));
      } else {
        cff = float(cw_max * real(cw));
      }
      real wfrac = real(cw_max2 / cff);
      wfrac = c_max(c_min(wfrac, real(1.0)), real(0.0));  // amax1(amin1(wfrac, 1.0), 0.0)
      wwE(i, j, k) = wv * wfrac;
      wwI(i, j, k) = wv * (real(1.0) - wfrac);
    } else {
      wwE(i, j, k) = real(0.0);
      wwI(i, j, k) = wv;
    }
  }
};

// CALC_MUT_NEW: mut_new = mut_old - dt * (sum over the levels, bottom to top, of the column's mass divergence);
// mut_old = mub + mu_1 (calculate_full), muu / muv the stage's (grid%muu, grid%muv)
struct KMutNew {
  View3<const real> u, v; View2<const real> mu1, muu, muv; BView2<const real> mub, msftx, msfuy, msfvx_inv;
  VCoef c; View2<real> mut_new; real rdx, rdy, dt; int nz;
  CPPWRF_HD void operator()(int i, int j) const {
    real dmdt = real(0.);
    for (int k = 0; k < nz; ++k) {
      const real divv =
          (msftx(i, j) / c.rdnw(k)) *
          (rdx * ((c.c1h(k) * muu(i + 1, j) + c.c2h(k)) * u(i + 1, j, k) / msfuy(i + 1, j) -
                  (c.c1h(k) * muu(i, j) + c.c2h(k)) * u(i, j, k) / msfuy(i, j)) +
           rdy * ((c.c1h(k) * muv(i, j + 1) + c.c2h(k)) * v(i, j + 1, k) * msfvx_inv(i, j + 1) -
                  (c.c1h(k) * muv(i, j) + c.c2h(k)) * v(i, j, k) * msfvx_inv(i, j)));
      dmdt = dmdt + divv;
    }
    mut_new(i, j) = (mub(i, j) + mu1(i, j)) - dt * dmdt;
  }
};

// advect_u_implicit (u faces i = 1..nx-1 of the specified domain: WRF's i_start = ids+1, i_end = ide-1): ru_tend
// (the explicit advection) -> the implicit one. muu_old / muu_new: calc_mu_uv_1 of mut_old (mub + mu_1) and mut_new
struct KImpU {
  View3<real> tend; View3<const real> u_old, wwI; View2<const real> mu1, mut_new; BView2<const real> mub, msfuy;
  VCoef c; real dt; int nz;
  CPPWRF_HD void operator()(int i, int j) const {
    const real muo = real(0.5) * ((mub(i, j) + mu1(i, j)) + (mub(i - 1, j) + mu1(i - 1, j)));
    const real mun = real(0.5) * (mut_new(i, j) + mut_new(i - 1, j));
    const real msf = msfuy(i, j);
    double gam[kMaxLevels + 1], bb[kMaxLevels + 1];
    auto coef = [&](int k, double& a, double& b, double& cc, double& r) {
      const int km1 = k == 0 ? 0 : k - 1, kp1 = k == nz - 1 ? nz - 1 : k + 1;
      const real wiL = real(0.5) * (wwI(i - 1, j, k) + wwI(i, j, k)) * c.rdnw(k) * msf / (c.c1h(k) * mun + c.c2h(k));
      const real wiR = real(0.5) * (wwI(i - 1, j, k + 1) + wwI(i, j, k + 1)) * c.rdnw(k) * msf / (c.c1h(k) * mun + c.c2h(k));
      const Upwind w = Upwind::of(wiL, wiR, dt);
      a = w.at; b = w.bt; cc = w.ct;
      r = double(dt * tend(i, j, k) * msf) - double(c.c1h(k) * muo + c.c2h(k)) *
          ((w.at * double(u_old(i, j, km1)) + w.btmp * double(u_old(i, j, k))) + w.ct * double(u_old(i, j, kp1)));
    };
    tridiag(0, nz - 1, coef, gam, bb);
    for (int k = 0; k < nz; ++k) tend(i, j, k) = real(bb[k]) / dt / msf;
  }
};

// advect_v_implicit (v faces j = 1..ny-1 of the specified domain); msfvx in the right-hand side and the result
struct KImpV {
  View3<real> tend; View3<const real> v_old, wwI; View2<const real> mu1, mut_new;
  BView2<const real> mub, msfvy, msfvx; VCoef c; real dt; int nz;
  CPPWRF_HD void operator()(int i, int j) const {
    const real muo = real(0.5) * ((mub(i, j) + mu1(i, j)) + (mub(i, j - 1) + mu1(i, j - 1)));
    const real mun = real(0.5) * (mut_new(i, j) + mut_new(i, j - 1));
    const real my = msfvy(i, j), mx = msfvx(i, j);
    double gam[kMaxLevels + 1], bb[kMaxLevels + 1];
    auto coef = [&](int k, double& a, double& b, double& cc, double& r) {
      const int km1 = k == 0 ? 0 : k - 1, kp1 = k == nz - 1 ? nz - 1 : k + 1;
      const real wiL = real(0.5) * (wwI(i, j - 1, k) + wwI(i, j, k)) * c.rdnw(k) * my / (c.c1h(k) * mun + c.c2h(k));
      const real wiR = real(0.5) * (wwI(i, j - 1, k + 1) + wwI(i, j, k + 1)) * c.rdnw(k) * my / (c.c1h(k) * mun + c.c2h(k));
      const Upwind w = Upwind::of(wiL, wiR, dt);
      a = w.at; b = w.bt; cc = w.ct;
      r = double(dt * tend(i, j, k) * mx) - double(c.c1h(k) * muo + c.c2h(k)) *
          ((w.at * double(v_old(i, j, km1)) + w.btmp * double(v_old(i, j, k))) + w.ct * double(v_old(i, j, kp1)));
    };
    tridiag(0, nz - 1, coef, gam, bb);
    for (int k = 0; k < nz; ++k) tend(i, j, k) = real(bb[k]) / dt / mx;
  }
};

// advect_s_implicit at mass column (i, j): adv(k) = the explicit advection tendency (read for all levels first) ->
// returns the implicit one through out(k). s_old = theta's t_1 / a scalar's old value (after rk_update_scalar_pd),
// muo = mut_old (mub + mu_1), mun = mut_new (theta: CALC_MUT_NEW; scalars: muts)
struct ImpS {
  View3<const real> s_old, wwI; VCoef c; real dt; int nz;
  template <class In, class Out>
  CPPWRF_HD void solve(int i, int j, real muo, real mun, const In& adv, const Out& out) const {
    double gam[kMaxLevels + 1], bb[kMaxLevels + 1];
    auto coef = [&](int k, double& a, double& b, double& cc, double& r) {
      const int km1 = k == 0 ? 0 : k - 1, kp1 = k == nz - 1 ? nz - 1 : k + 1;
      const real wiL = wwI(i, j, k) * c.rdnw(k) / (c.c1h(k) * mun + c.c2h(k));
      const real wiR = wwI(i, j, k + 1) * c.rdnw(k) / (c.c1h(k) * mun + c.c2h(k));
      const Upwind w = Upwind::of(wiL, wiR, dt);
      a = w.at; b = w.bt; cc = w.ct;
      r = double(dt * adv(k)) - double(c.c1h(k) * muo + c.c2h(k)) *
          ((w.at * double(s_old(i, j, km1)) + w.btmp * double(s_old(i, j, k))) + w.ct * double(s_old(i, j, kp1)));
    };
    tridiag(0, nz - 1, coef, gam, bb);
    for (int k = 0; k < nz; ++k) out(k, real(bb[k]) / dt);
  }
};

// advect_s_implicit for theta (rk_tendency): t_tend in place
struct KImpT {
  ImpS s; View3<real> tend; View2<const real> mu1, mut_new; BView2<const real> mub;
  CPPWRF_HD void operator()(int i, int j) const {
    const real muo = mub(i, j) + mu1(i, j);
    s.solve(i, j, muo, mut_new(i, j), [&](int k) { return tend(i, j, k); },
            [&](int k, real x) { tend(i, j, k) = x; });
  }
};

// advect_ph_implicit (w levels 1..nz-1): ph_tend (rhs_ph's, with wwE) -> the implicit one; phi' and phb of the old
// time level (ph_1) on the right-hand side, mut the stage's
struct KImpPh {
  View3<real> tend; View3<const real> pho, wwI; BView3<const real> phb; View2<const real> mut;
  BView2<const real> msfty; VCoef c; real dt; int nz;
  CPPWRF_HD void operator()(int i, int j) const {
    const real msf = msfty(i, j);
    double gam[kMaxLevels + 1], bb[kMaxLevels + 1];
    auto coef = [&](int k, double& a, double& b, double& cc, double& r) {
      const real wiC = real(0.5) * wwI(i, j, k) * (c.rdnw(k - 1) + c.rdnw(k)) * msf / (c.c1f(k) * mut(i, j) + c.c2f(k));
      const double at = double(-(dt * c_max(wiC, real(0))));
      const double ct = double(dt * c_min(wiC, real(0)));
      const double btmp = -at - ct;
      a = at; b = double(real(1)) + btmp; cc = ct;
      r = double(tend(i, j, k) * dt * msf / (c.c1f(k) * mut(i, j) + c.c2f(k))) - at * double(pho(i, j, k - 1)) -
          btmp * double(pho(i, j, k)) - ct * double(pho(i, j, k + 1)) - at * double(phb(i, j, k - 1)) -
          btmp * double(phb(i, j, k)) - ct * double(phb(i, j, k + 1));
    };
    tridiag(1, nz - 1, coef, gam, bb);
    for (int k = 1; k < nz; ++k) tend(i, j, k) = real(bb[k]) * (c.c1f(k) * mut(i, j) + c.c2f(k)) / dt / msf;
  }
};

// advect_w_implicit (w levels 1..nz-1): rw_tend (the explicit advection) -> the implicit one. Its lower boundary
// row adds the w increment of the surface from ru_tend / rv_tend (advection only, after advect_u/v_implicit) at the
// lowest three levels; ru_tend / rv_tend are zero on the domain's boundary faces (rk_tendency's zero_tend; WRF does
// not compute them there): fx0 / fx1, fy0 / fy1 are those faces. The upper boundary row the one from phi (ph_2 -
// ph_1) and ph_tend (advect_ph_implicit's) at the top.
struct KImpW {
  View3<real> tend; View3<const real> w_old, wwI, utend, vtend, ph_new, ph_old, ph_tend;
  View2<const real> mu1, mut, mut_new; BView2<const real> mub, msftx, msfty, ht;
  VCoef c; real cf1, cf2, cf3, rdx, rdy, dt; int nz; int fx0, fx1, fy0, fy1;
  CPPWRF_HD real ut(int i, int j, int k) const { return (i == fx0 || i == fx1) ? real(0.) : utend(i, j, k); }
  CPPWRF_HD real vt(int i, int j, int k) const { return (j == fy0 || j == fy1) ? real(0.) : vtend(i, j, k); }
  CPPWRF_HD void operator()(int i, int j) const {
    const real msf = msfty(i, j);
    const real muo = mub(i, j) + mu1(i, j), mun = mut_new(i, j), m = mut(i, j);
    constexpr real Gr = real(cst::g);
    double gam[kMaxLevels + 1], bb[kMaxLevels + 1];
    auto coef = [&](int k, double& a, double& b, double& cc, double& r) {
      const real wiL = real(0.5) * (wwI(i, j, k - 1) + wwI(i, j, k)) * c.rdn(k) * msf / (c.c1f(k) * mun + c.c2f(k));
      const real wiR = real(0.5) * (wwI(i, j, k + 1) + wwI(i, j, k)) * c.rdn(k) * msf / (c.c1f(k) * mun + c.c2f(k));
      const Upwind w = Upwind::of(wiL, wiR, dt);
      a = w.at; b = w.bt; cc = w.ct;
      r = double(dt * tend(i, j, k) * msf) - double(c.c1f(k) * muo + c.c2f(k)) *
          ((w.at * double(w_old(i, j, k - 1)) + w.btmp * double(w_old(i, j, k))) + w.ct * double(w_old(i, j, k + 1)));
      if (k == 1) {
        const real dw =
            msf * real(.5) * rdy *
                ((ht(i, j + 1) - ht(i, j)) * (cf1 * vt(i, j + 1, 0) + cf2 * vt(i, j + 1, 1) + cf3 * vt(i, j + 1, 2)) +
                 (ht(i, j) - ht(i, j - 1)) * (cf1 * vt(i, j, 0) + cf2 * vt(i, j, 1) + cf3 * vt(i, j, 2))) +
            msftx(i, j) * real(.5) * rdx *
                ((ht(i + 1, j) - ht(i, j)) * (cf1 * ut(i + 1, j, 0) + cf2 * ut(i + 1, j, 1) + cf3 * ut(i + 1, j, 2)) +
                 (ht(i, j) - ht(i - 1, j)) * (cf1 * ut(i, j, 0) + cf2 * ut(i, j, 1) + cf3 * ut(i, j, 2)));
        r = r - double(c.c1f(k) * m + c.c2f(k)) * w.at * double(dt) * double(dw);
      }
      if (k == nz - 1) {
        const real dw = msf * ((ph_new(i, j, k + 1) - ph_old(i, j, k + 1)) / dt -
                               ph_tend(i, j, k + 1) / (c.c1f(k) * m + c.c2f(k)) / Gr);
        r = r - double(c.c1f(k) * m + c.c2f(k)) * w.ct * double(dw - w_old(i, j, k + 1));
      }
    };
    tridiag(1, nz - 1, coef, gam, bb);
    for (int k = 1; k < nz; ++k) tend(i, j, k) = real(bb[k]) / dt / msf;
  }
};

}  // namespace cppwrf::dyn::ieva
