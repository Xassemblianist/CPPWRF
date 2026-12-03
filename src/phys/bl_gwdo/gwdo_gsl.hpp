// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// NOAA/GSL orographic drag (gwd_opt = 3): WRF 4.8.0 phys/module_bl_gwdo_gsl.F gwdo_gsl / gwdo2d for one column
// (gwdo2d takes the columns of a row; they are independent): large-scale gravity wave drag and flow blocking
// (scale-aware above dx 3 km), small-scale gravity wave drag of the stable boundary layer (Steeneveld et al. 2008)
// and topographic form drag (Beljaars et al. 2004), tapered between dx 1 and 12 km; gsl_gwd_ls = gsl_gwd_bl =
// gsl_gwd_ss = gsl_gwd_fd = 1, gsl_diss_ht_opt = 0 (RTHBLTEN unchanged), no SPP (rstoch = 0). Level arrays use the
// Fortran 1-based index k = 1 (lowest) .. kte, interfaces 1 .. kte + 1. Every statement follows the Fortran in
// order; x**2 and x**2. are x*x, x**real is pow, nint is lround. The form drag's k loop is vectorised in WRF's
// builds (libmvec pow / exp: vm::, its lanes from k = 1); the other pow calls are scalar.
#include <cmath>

#include "core/backend.hpp"
#include "core/column_work.hpp"
#include "core/libm.hpp"

namespace cppwrf::phys::bl_gwdo_gsl {

inline constexpr int kMaxLevels = 100;
inline constexpr int KM = kMaxLevels + 2;

// the column's level arrays: in uproj / vproj (u_phy, v_phy), t1, q1, prslk (pi_phy), zl (z), prsl (p_phy),
// prsi (p8w, 1 .. kte + 1), dz2 (dz8w); rublten, rvblten in: the PBL tendencies, out: + the drag; out the
// drag's parts (gwd_diags = 1, model grid)
#define CPPWRF_GSL_COLUMN(X)                                                                                     \
  X(T, uproj, KM) X(T, vproj, KM) X(T, t1, KM) X(T, q1, KM) X(T, prslk, KM) X(T, zl, KM) X(T, prsl, KM)          \
  X(T, prsi, KM) X(T, dz2, KM) X(T, rublten, KM) X(T, rvblten, KM) X(T, dtaux3d_ls, KM) X(T, dtauy3d_ls, KM)     \
  X(T, dtaux3d_bl, KM) X(T, dtauy3d_bl, KM) X(T, dtaux3d_ss, KM) X(T, dtauy3d_ss, KM) X(T, dtaux3d_fd, KM)       \
  X(T, dtauy3d_fd, KM)
// gwdo2d's level arrays
#define CPPWRF_GSL_RUN(X)                                                                                        \
  X(T, u1, KM) X(T, v1, KM) X(T, del, KM) X(T, dudt, KM) X(T, dvdt, KM) X(T, usqj, KM) X(T, bnv2, KM)            \
  X(T, vtj, KM) X(T, vtk, KM) X(T, ro, KM) X(T, taup, KM) X(T, taufb, KM) X(T, taud_ls, KM) X(T, taud_bl, KM)    \
  X(T, velco, KM) X(T, thvx, KM) X(T, zq, KM) X(T, za, KM) X(T, utendwave, KM) X(T, vtendwave, KM)              \
  X(T, utendform, KM) X(T, vtendform, KM) X(T, dtaux2d_ls, KM) X(T, dtauy2d_ls, KM) X(T, dtaux2d_bl, KM)        \
  X(T, dtauy2d_bl, KM) X(T, dtaux2d_ss, KM) X(T, dtauy2d_ss, KM) X(T, dtaux2d_fd, KM) X(T, dtauy2d_fd, KM)
template <typename T>
inline constexpr std::size_t kWorkBytes = 0 CPPWRF_GSL_COLUMN(CPPWRF_COLUMN_BYTES) CPPWRF_GSL_RUN(CPPWRF_COLUMN_BYTES);

template <typename T>
struct GslColumn {
  CPPWRF_GSL_COLUMN(CPPWRF_COLUMN_MEMBER)
  // var2dls, oc12dls, oa1ls .. oa4ls, ol1ls .. ol4ls; var2dss, oa1ss .. oa4ss, ol1ss .. ol4ss (oc12dss is not read)
  T var, oc1, oa2d1, oa2d2, oa2d3, oa2d4, ol2d1, ol2d2, ol2d3, ol2d4;
  T varss, oa2d1ss, oa2d2ss, oa2d3ss, oa2d4ss, ol2d1ss, ol2d2ss, ol2d3ss, ol2d4ss;
  T sina, cosa, xland, br, hpbl;
  int kpbl;  // the PBL scheme's KPBL (Fortran level)
  T dusfcg_ls, dvsfcg_ls, dusfcg_bl, dvsfcg_bl, dusfcg_ss, dvsfcg_ss, dusfcg_fd, dvsfcg_fd;
};

// gwdo_gsl for one column: kte = nz, kpblmax from znu (gwdo_gsl: the last k with znu(k) > 0.6, plus 1), dxmeter =
// the domain's dx, deltim = dtbl, diags = gwd_diags == 1
template <typename T>
CPPWRF_HD inline void gwdo_gsl_run(GslColumn<T>& c, int kte, int kpblmax, T dxmeter, T deltim, T g, T cp, T rd, T fv,
                                   T pi, bool diags, CPPWRF_COLUMN_CURSOR) {
  constexpr int kts = 1, kpblmin = 2, mdir = 8;
  const T rcl = T(1.0);
  const T dxmin_ss = T(1000.), dxmax_ss = T(12000.), dxmin_ls = T(3000.), dxmax_ls = T(13000.);
  const T ric = T(0.25), dw2min = T(1.), rimin = T(-100.), bnv2min = T(1.0e-5), efmin = T(0.0), efmax = T(10.0);
  const T xl = T(4.0e4), gmax = T(1.), veleps = T(1.0), factop = T(0.5), frc = T(1.0), ce = T(0.8), cg = T(0.5);
  const T varmax_ss = T(35.), varmax_fd = T(160.), beta_ss = T(0.1), beta_fd = T(0.2);
  const T frmax = T(10.), olmin = T(1.0e-5), odmin = T(0.1), odmax = T(10.);
  const T clf_coeff = T(3.4E+07), clf_coeff_ss = T(0.1), a1_coeff = T(0.00026615161), a2_coeff = T(0.005363);
  const T TOFD_coeff = T(0.0759), Hefold_nom = T(1500.);
  constexpr int nwdir[mdir] = {6, 7, 5, 8, 2, 3, 1, 4};
  CPPWRF_GSL_RUN(CPPWRF_COLUMN_ARRAY)

  // gwdo_gsl: pressure thickness, winds rotated to zonal / meridional
  for (int k = kts; k <= kte; ++k) {
    del[k] = c.prsi[k] - c.prsi[k + 1];
    u1[k] = c.uproj[k] * c.cosa - c.vproj[k] * c.sina;
    v1[k] = c.uproj[k] * c.sina + c.vproj[k] * c.cosa;
    dudt[k] = T(0.0);
    dvdt[k] = T(0.0);
  }
  T oa4[5], ol4[5], oa4ss[5], ol4ss[5];
  oa4[1] = c.oa2d1; oa4[2] = c.oa2d2; oa4[3] = c.oa2d3; oa4[4] = c.oa2d4;
  ol4[1] = c.ol2d1; ol4[2] = c.ol2d2; ol4[3] = c.ol2d3; ol4[4] = c.ol2d4;
  oa4ss[1] = c.oa2d1ss; oa4ss[2] = c.oa2d2ss; oa4ss[3] = c.oa2d3ss; oa4ss[4] = c.oa2d4ss;
  ol4ss[1] = c.ol2d1ss; ol4ss[2] = c.ol2d2ss; ol4ss[3] = c.ol2d3ss; ol4ss[4] = c.ol2d4ss;
  const T rstoch = T(0.0);

  // ---- gwdo2d: constants
  const T rcs = std::sqrt(rcl);
  const T cs = T(1.) / std::sqrt(rcl);
  const T csg = cs * g;
  const int lcap = kte;
  const T fdir = T(mdir) / (T(2.0) * pi);
  // scale-aware tapering factors
  T ls_taper, ss_taper;
  if (dxmeter >= dxmax_ls) {
    ls_taper = T(1.);
  } else {
    if (dxmeter <= dxmin_ls)
      ls_taper = T(0.);
    else
      ls_taper = T(0.5) * (libm::sin(pi * (dxmeter - T(0.5) * (dxmax_ls + dxmin_ls)) / (dxmax_ls - dxmin_ls)) + T(1.));
  }
  if (dxmeter >= dxmax_ss) {
    ss_taper = T(1.);
  } else {
    if (dxmeter <= dxmin_ss)
      ss_taper = T(0.);
    else
      ss_taper = dxmax_ss * (T(1.) - dxmin_ss / dxmeter) / (dxmax_ss - dxmin_ss);
  }
  // grid lengths for the flow-blocking drag
  const T delx = dxmeter, dely = dxmeter;
  T dxy4[5], dxy4p[5];
  dxy4[1] = delx;
  dxy4[2] = dely;
  dxy4[3] = std::sqrt(delx * delx + dely * dely);
  dxy4[4] = dxy4[3];
  dxy4p[1] = dxy4[2];
  dxy4p[2] = dxy4[1];
  dxy4p[3] = dxy4[4];
  dxy4p[4] = dxy4[3];
  // initialisation
  int klowtop = 0, kbl = 0;
  T xn = T(0.0), yn = T(0.0), ubar = T(0.0), vbar = T(0.0), roll = T(0.0), taub = T(0.0), oa = T(0.0), ol = T(0.0);
  T oass = T(0.0), olss = T(0.0), ulow = T(0.0), dtfac = T(1.0);
  bool ldrag = false, icrilv = false;
  for (int k = kts; k <= kte; ++k) {
    usqj[k] = T(0.0); bnv2[k] = T(0.0); vtj[k] = T(0.0); vtk[k] = T(0.0); taup[k] = T(0.0);
    taud_ls[k] = T(0.0); taud_bl[k] = T(0.0);
    dtaux2d_ls[k] = T(0.0); dtauy2d_ls[k] = T(0.0); dtaux2d_bl[k] = T(0.0); dtauy2d_bl[k] = T(0.0);
    dtaux2d_ss[k] = T(0.0); dtauy2d_ss[k] = T(0.0); dtaux2d_fd[k] = T(0.0); dtauy2d_fd[k] = T(0.0);
  }
  T dusfc_ls = T(0.0), dvsfc_ls = T(0.0), dusfc_bl = T(0.0), dvsfc_bl = T(0.0);
  T dusfc_ss = T(0.0), dvsfc_ss = T(0.0), dusfc_fd = T(0.0), dvsfc_fd = T(0.0);
  taup[kte + 1] = T(0.0);
  T xlinv = T(1.0) / xl;
  // SPP (rstoch = 0)
  const T var_stoch = c.var + c.var * T(0.666) * rstoch;
  const T varss_stoch = c.varss + c.varss * T(0.666) * rstoch;
  const T varmax_ss_stoch = varmax_ss + varmax_ss * T(0.5) * rstoch;
  const T varmax_fd_stoch = varmax_fd + varmax_fd * T(0.5) * rstoch;
  for (int k = kts; k <= kte + 1; ++k) taufb[k] = T(0.0);
  int komax = 0;
  for (int k = kts; k <= kte; ++k) {
    vtj[k] = c.t1[k] * (T(1.) + fv * c.q1[k]);
    vtk[k] = vtj[k] / c.prslk[k];
    ro[k] = T(1.) / rd * c.prsl[k] / vtj[k];  // density kg/m**3
  }
  // reference level: maximum of 2*var and the PBL height
  const T zlowtop = T(2.) * var_stoch;
  bool kloop1 = true;
  for (int k = kts + 1; k <= kte; ++k) {
    if (kloop1 && c.zl[k] - c.zl[1] >= zlowtop) {
      klowtop = k + 1;
      kloop1 = false;
    }
  }
  kbl = c_max(c.kpbl, klowtop);
  kbl = c_max(c_min(kbl, kpblmax), kpblmin);
  komax = klowtop - 1;  // level of maximum orographic height (NOAA/GSL March 2018)
  const T delks = T(1.0) / (c.prsi[1] - c.prsi[kbl]);
  const T delks1 = T(1.0) / (c.prsl[1] - c.prsl[kbl]);
  // low level averages within the PBL
  for (int k = kts; k <= kpblmax; ++k) {
    if (k < kbl) {
      const T rcsks = rcs * del[k] * delks;
      const T rdelks = del[k] * delks;
      ubar = ubar + rcsks * u1[k];
      vbar = vbar + rcsks * v1[k];
      roll = roll + rdelks * ro[k];
    }
  }
  // low-level horizontal wind direction
  T olp, od, dxy, dxyp;
  {
    const T wdir = libm::atan2(ubar, vbar) + pi;
    const int idir = int(std::lround(fdir * wdir) % mdir) + 1;
    const int nwd = nwdir[idir - 1];
    oa = T(1 - 2 * ((nwd - 1) / 4)) * oa4[(nwd - 1) % 4 + 1];
    ol = ol4[(nwd - 1) % 4 + 1];
    oass = T(1 - 2 * ((nwd - 1) / 4)) * oa4ss[(nwd - 1) % 4 + 1];
    olss = ol4ss[(nwd - 1) % 4 + 1];
    T ol4p[5];
    ol4p[1] = ol4[2];
    ol4p[2] = ol4[1];
    ol4p[3] = ol4[4];
    ol4p[4] = ol4[3];
    olp = ol4p[(nwd - 1) % 4 + 1];
    od = olp / c_max(ol, olmin);
    od = c_min(od, odmax);
    od = c_max(od, odmin);
    dxy = dxy4[(nwd - 1) % 4 + 1];
    dxyp = dxy4p[(nwd - 1) % 4 + 1];
  }
  T coefm = T(0.), bnv = T(0.), fr = T(0.), rulow = T(0.);
  // ==== large-scale gravity wave drag and blocking: base-level stress
  if (ls_taper > T(1.E-02)) {
    // Richardson number in usqj
    for (int k = kts; k <= kte - 1; ++k) {
      const T ti = T(2.0) / (c.t1[k] + c.t1[k + 1]);
      const T rdz = T(1.) / (c.zl[k + 1] - c.zl[k]);
      const T tem1 = u1[k] - u1[k + 1];
      const T tem2 = v1[k] - v1[k + 1];
      const T dw2 = rcl * (tem1 * tem1 + tem2 * tem2);
      const T shr2 = c_max(dw2, dw2min) * rdz * rdz;
      const T bvf2 = g * (g / cp + rdz * (vtj[k + 1] - vtj[k])) * ti;
      usqj[k] = c_max(bvf2 / shr2, rimin);
      bnv2[k] = T(2.0) * g * rdz * (vtk[k + 1] - vtk[k]) / (vtk[k + 1] + vtk[k]);
      bnv2[k] = c_max(bnv2[k], bnv2min);
    }
    // low level (1/3) wind magnitude
    ulow = c_max(std::sqrt(ubar * ubar + vbar * vbar), T(1.0));
    rulow = T(1.) / ulow;
    for (int k = kts; k <= kte - 1; ++k) {
      velco[k] = (T(0.5) * rcs) * ((u1[k] + u1[k + 1]) * ubar + (v1[k] + v1[k + 1]) * vbar);
      velco[k] = velco[k] * rulow;
      if ((velco[k] < veleps) && (velco[k] > T(0.))) velco[k] = veleps;
    }
    // no drag when critical level in the base layer, velco < 0 or bnv2 < 0
    ldrag = velco[1] <= T(0.);
    for (int k = kpblmin; k <= kpblmax; ++k)
      if (k < kbl) ldrag = ldrag || velco[k] <= T(0.);
    for (int k = kts; k <= kpblmax; ++k)
      if (k < kbl) ldrag = ldrag || bnv2[k] < T(0.);
    // low level weighted average ri (usqj(1)) and n**2 (bnv2(1))
    {
      const T wtkbj = (c.prsl[1] - c.prsl[2]) * delks1;
      bnv2[1] = wtkbj * bnv2[1];
      usqj[1] = wtkbj * usqj[1];
    }
    for (int k = kpblmin; k <= kpblmax; ++k) {
      if (k < kbl) {
        const T rdelks = (c.prsl[k] - c.prsl[k + 1]) * delks1;
        bnv2[1] = bnv2[1] + bnv2[k] * rdelks;
        usqj[1] = usqj[1] + usqj[k] * rdelks;
      }
    }
    ldrag = ldrag || bnv2[1] <= T(0.0);
    ldrag = ldrag || ulow == T(1.0);
    ldrag = ldrag || var_stoch <= T(0.0);
    for (int k = kpblmin; k <= kpblmax; ++k)
      if (k < kbl) usqj[k] = usqj[1];
    if (!ldrag) {
      bnv = std::sqrt(bnv2[1]);
      fr = bnv * rulow * T(2.) * var_stoch * od;
      fr = c_min(fr, frmax);
      xn = ubar * rulow;
      yn = vbar * rulow;
    }
    // base level stress
    if (!ldrag) {
      T efact = libm::pow(oa + T(2.), ce * fr / frc);
      efact = c_min(c_max(efact, efmin), efmax);
      const T cleff = clf_coeff / std::sqrt(dxmeter);  // effective grid length
      coefm = libm::pow(T(1.) + ol, oa + T(1.));
      xlinv = coefm / cleff;
      const T tem = fr * fr * c.oc1;
      const T gfobnv = gmax * tem / ((tem + cg) * bnv);
      taub = xlinv * roll * ulow * ulow * ulow * gfobnv * efact;  // gsl_gwd_ls = 1
    } else {
      taub = T(0.0);
      xn = T(0.0);
      yn = T(0.0);
    }
  }
  // ==== small-scale gravity wave drag of the stable boundary layer
  for (int k = kts; k <= kte; ++k) {
    utendwave[k] = T(0.);
    vtendwave[k] = T(0.);
  }
  for (int k = kts; k <= kte + 1; ++k) zq[k] = T(0.);
  if (ss_taper > T(1.E-02)) {
    for (int k = kts; k <= kte; ++k) {
      const T thx = c.t1[k] / c.prslk[k];
      const T tvcon = T(1.) + fv * c.q1[k];
      thvx[k] = thx * tvcon;
    }
    for (int k = kts; k <= kte; ++k) zq[k + 1] = c.dz2[k] + zq[k];
    for (int k = kts; k <= kte; ++k) za[k] = T(0.5) * (zq[k] + zq[k + 1]);
    {
      T hpbl2 = c.hpbl + T(10.);
      int kpbl2 = c.kpbl;
      const int kvar = 1;
      for (int k = kts + 1; k <= c_max(c.kpbl, kts + 1); ++k) {
        if (za[k] > T(300.)) {
          kpbl2 = k;
          if (k == c.kpbl)
            hpbl2 = c.hpbl + T(10.);
          else
            hpbl2 = za[k] + T(10.);
          break;
        }
      }
      if ((c.xland - T(1.5)) <= T(0.) && T(2.) * varss_stoch <= c.hpbl) {
        if (c.br > T(0.) && thvx[kpbl2] - thvx[kts] > T(0.)) {
          T cleff_ss = std::sqrt(dxy * dxy + dxyp * dxyp);
          cleff_ss = clf_coeff_ss * c_max(cleff_ss, dxmax_ss);
          const T coefm_ss = libm::pow(T(1.) + olss, oass + T(1.));
          xlinv = coefm_ss / cleff_ss;
          const T govrth = g / (T(0.5) * (thvx[kpbl2] + thvx[kts]));
          const T xnbv = std::sqrt(govrth * (thvx[kpbl2] - thvx[kts]) / hpbl2);
          T tauwavex0, tauwavey0;
          if (std::fabs(xnbv / u1[kpbl2]) > xlinv) {
            const T var_temp = c_min(varmax_ss_stoch, varss_stoch) +
                               c_max(beta_ss * (varss_stoch - varmax_ss_stoch), T(0.));
            const T v2 = T(2.) * var_temp;
            tauwavex0 = T(0.5) * xnbv * xlinv * (v2 * v2) * ro[kvar] * u1[kvar];
            tauwavex0 = tauwavex0 * ss_taper;  // scale awareness
          } else {
            tauwavex0 = T(0.);
          }
          if (std::fabs(xnbv / v1[kpbl2]) > xlinv) {
            const T var_temp = c_min(varmax_ss_stoch, varss_stoch) +
                               c_max(beta_ss * (varss_stoch - varmax_ss_stoch), T(0.));
            const T v2 = T(2.) * var_temp;
            tauwavey0 = T(0.5) * xnbv * xlinv * (v2 * v2) * ro[kvar] * v1[kvar];
            tauwavey0 = tauwavey0 * ss_taper;
          } else {
            tauwavey0 = T(0.);
          }
          for (int k = kts; k <= c.kpbl; ++k) {
            utendwave[k] = -T(1.) * tauwavex0 * T(2.) * c_max(T(1.) - za[k] / hpbl2, T(0.)) / hpbl2;
            vtendwave[k] = -T(1.) * tauwavey0 * T(2.) * c_max(T(1.) - za[k] / hpbl2, T(0.)) / hpbl2;
          }
        }
      }
    }
    for (int k = kts; k <= kte; ++k) {
      dudt[k] = dudt[k] + utendwave[k];
      dvdt[k] = dvdt[k] + vtendwave[k];
      dtaux2d_ss[k] = utendwave[k];
      dtauy2d_ss[k] = vtendwave[k];
      dusfc_ss = dusfc_ss + utendwave[k] * del[k];
      dvsfc_ss = dvsfc_ss + vtendwave[k] * del[k];
    }
  }
  // ==== topographic form drag (Beljaars et al. 2004, eq. 16)
  if (ss_taper > T(1.E-02)) {
    for (int k = kts; k <= kte; ++k) {
      utendform[k] = T(0.);
      vtendform[k] = T(0.);
    }
    if ((c.xland - T(1.5)) <= T(0.)) {
      const T var_temp = c_min(varmax_fd_stoch, varss_stoch) + c_max(beta_fd * (varss_stoch - varmax_fd_stoch), T(0.));
      const T a1 = a1_coeff * (var_temp * var_temp);
      const T a2 = a1 * a2_coeff;
      T H_efold = c_max(T(2) * varss_stoch, c.hpbl);
      H_efold = c_min(H_efold, Hefold_nom);
      // vectorised in WRF's builds: libmvec's pow / exp in lanes from k = kts
      const int n = kte - kts + 1;
      for (int k = kts; k <= kte; ++k) {
        const int l = k - kts;
        const T wsp = std::sqrt(u1[k] * u1[k] + v1[k] * v1[k]);
        const T e = vm::exp(-vm::pow(za[k] / H_efold, T(1.5), l, n), l, n);
        const T p = vm::pow(za[k], T(-1.2), l, n);
        utendform[k] = -(TOFD_coeff * wsp * u1[k] * e * a2 * p * ss_taper);
        vtendform[k] = -(TOFD_coeff * wsp * v1[k] * e * a2 * p * ss_taper);
      }
    }
    for (int k = kts; k <= kte; ++k) {
      dudt[k] = dudt[k] + utendform[k];
      dvdt[k] = dvdt[k] + vtendform[k];
      dtaux2d_fd[k] = utendform[k];
      dtauy2d_fd[k] = vtendform[k];
      dusfc_fd = dusfc_fd + utendform[k] * del[k];
      dvsfc_fd = dvsfc_fd + vtendform[k] * del[k];
    }
  }
  // ==== large-scale gwd: vertical structure of the stress
  if (ls_taper > T(1.E-02)) {
    for (int k = kts; k <= kpblmax; ++k)
      if (k <= kbl) taup[k] = taub;
    T brvf = T(0.);
    for (int k = kpblmin; k <= kte - 1; ++k) {
      const int kp1 = k + 1;
      if (k >= kbl) {
        icrilv = icrilv || (usqj[k] < ric) || (velco[k] <= T(0.0));
        brvf = c_max(bnv2[k], bnv2min);  // Brunt-Vaisala frequency squared
        brvf = std::sqrt(brvf);
      }
      if (k >= kbl && !ldrag) {
        if (!icrilv && taup[k] > T(0.0)) {
          const T temv = T(1.0) / velco[k];
          const T tem1 = coefm / dxy * (ro[kp1] + ro[k]) * brvf * velco[k] * T(0.5);
          T hd = std::sqrt(taup[k] / tem1);
          const T fro = brvf * hd * temv;
          // minimum Richardson number (Shutts 1985)
          const T tem2 = std::sqrt(usqj[k]);
          const T tem = T(1.) + tem2 * fro;
          const T rim = usqj[k] * (T(1.) - fro) / (tem * tem);
          if (rim <= ric) {  // saturation hypothesis (Lindzen 1981)
            if ((oa <= T(0.)) || (kp1 >= kpblmin)) {
              const T temc = T(2.0) + T(1.0) / tem2;
              hd = velco[k] * (T(2.) * std::sqrt(temc) - temc) / brvf;
              taup[kp1] = tem1 * hd * hd;
            }
          } else {  // no wave breaking
            taup[kp1] = taup[k];
          }
        }
      }
    }
    if (lcap < kte) {
      for (int klcap = lcap + 1; klcap <= kte; ++klcap) taup[klcap] = c.prsi[klcap] / c.prsi[lcap] * taup[lcap];
    }
  }
  // ==== blocking
  if (ls_taper > T(1.E-02)) {
    if (!ldrag) {
      // height of the flow-blocking layer
      int kblk = 0;
      T pe = T(0.0), zblk = T(0.);
      for (int k = kte; k >= kpblmin; --k) {
        if (kblk == 0 && k <= komax) {
          pe = pe + bnv2[k] * (c.zl[komax] - c.zl[k]) * del[k] / g / ro[k];
          const T ru = rcs * u1[k], rv = rcs * v1[k];
          const T ke = T(0.5) * (ru * ru + rv * rv);
          if (pe >= ke) {  // flow-blocking drag when pe >= ke
            kblk = k;
            kblk = c_min(kblk, kbl);
            zblk = c.zl[kblk] - c.zl[kts];
          }
        }
      }
      if (kblk != 0) {
        const T cd = c_max(T(2.0) - T(1.0) / od, T(0.0));
        const T m = c_max_r4first(dxmax_ls, dxy);
        taufb[kts] = T(0.5) * roll * coefm / (m * m) * cd * dxyp * olp * zblk * (ulow * ulow);
        const T tautem = taufb[kts] / T(kblk - kts);
        for (int k = kts + 1; k <= kblk; ++k) taufb[k] = taufb[k - 1] - tautem;
      }
    }
  }
  // ==== - g d(tau)/d(pressure), deceleration
  if (ls_taper > T(1.E-02)) {
    for (int k = kts; k <= kte; ++k) {
      taud_ls[k] = T(1.) * (taup[k + 1] - taup[k]) * csg / del[k];
      taud_bl[k] = T(1.) * (taufb[k + 1] - taufb[k]) * csg / del[k];
    }
    // limit the deceleration at the top to 1/2
    for (int klcap = lcap; klcap <= kte; ++klcap) {
      taud_ls[klcap] = taud_ls[klcap] * factop;
      taud_bl[klcap] = taud_bl[klcap] * factop;
    }
    // apply the drag only until a critical line is reached in the lower layers
    for (int k = kts; k <= kpblmax - 1; ++k) {
      if (k <= kbl) {
        if ((taud_ls[k] + taud_bl[k]) != T(0.))
          dtfac = c_min(std::fabs(velco[k] / (deltim * rcs * (taud_ls[k] + taud_bl[k]))), dtfac);
      }
    }
    for (int k = kts; k <= kte; ++k) {
      taud_ls[k] = taud_ls[k] * dtfac * ls_taper;
      taud_bl[k] = taud_bl[k] * dtfac * ls_taper;
      dtaux2d_ls[k] = taud_ls[k] * xn;
      dtauy2d_ls[k] = taud_ls[k] * yn;
      dtaux2d_bl[k] = taud_bl[k] * xn;
      dtauy2d_bl[k] = taud_bl[k] * yn;
      dudt[k] = dtaux2d_ls[k] + dtaux2d_bl[k] + dudt[k];
      dvdt[k] = dtauy2d_ls[k] + dtauy2d_bl[k] + dvdt[k];
      dusfc_ls = dusfc_ls + dtaux2d_ls[k] * del[k];
      dvsfc_ls = dvsfc_ls + dtauy2d_ls[k] * del[k];
      dusfc_bl = dusfc_bl + dtaux2d_bl[k] * del[k];
      dvsfc_bl = dvsfc_bl + dtauy2d_bl[k] * del[k];
    }
  }
  // finalise dusfc and dvsfc
  const T fac = -(T(1.) / g * rcs);
  dusfc_ls = fac * dusfc_ls;
  dvsfc_ls = fac * dvsfc_ls;
  dusfc_bl = fac * dusfc_bl;
  dvsfc_bl = fac * dvsfc_bl;
  dusfc_ss = fac * dusfc_ss;
  dvsfc_ss = fac * dvsfc_ss;
  dusfc_fd = fac * dusfc_fd;
  dvsfc_fd = fac * dvsfc_fd;

  // ---- gwdo_gsl: rotate the tendencies from zonal / meridional to the model grid
  for (int k = kts; k <= kte; ++k) {
    c.rublten[k] = c.rublten[k] + dudt[k] * c.cosa + dvdt[k] * c.sina;
    c.rvblten[k] = c.rvblten[k] - dudt[k] * c.sina + dvdt[k] * c.cosa;
  }
  if (diags) {  // gwd_diags = 1 (research mode)
    for (int k = kts; k <= kte; ++k) {
      c.dtaux3d_ls[k] = dtaux2d_ls[k] * c.cosa + dtauy2d_ls[k] * c.sina;
      c.dtaux3d_bl[k] = dtaux2d_bl[k] * c.cosa + dtauy2d_bl[k] * c.sina;
      c.dtaux3d_ss[k] = dtaux2d_ss[k] * c.cosa + dtauy2d_ss[k] * c.sina;
      c.dtaux3d_fd[k] = dtaux2d_fd[k] * c.cosa + dtauy2d_fd[k] * c.sina;
      c.dtauy3d_ls[k] = -(dtaux2d_ls[k] * c.sina) + dtauy2d_ls[k] * c.cosa;
      c.dtauy3d_bl[k] = -(dtaux2d_bl[k] * c.sina) + dtauy2d_bl[k] * c.cosa;
      c.dtauy3d_ss[k] = -(dtaux2d_ss[k] * c.sina) + dtauy2d_ss[k] * c.cosa;
      c.dtauy3d_fd[k] = -(dtaux2d_fd[k] * c.sina) + dtauy2d_fd[k] * c.cosa;
    }
    c.dusfcg_ls = dusfc_ls * c.cosa + dvsfc_ls * c.sina;
    c.dusfcg_bl = dusfc_bl * c.cosa + dvsfc_bl * c.sina;
    c.dusfcg_ss = dusfc_ss * c.cosa + dvsfc_ss * c.sina;
    c.dusfcg_fd = dusfc_fd * c.cosa + dvsfc_fd * c.sina;
    c.dvsfcg_ls = -(dusfc_ls * c.sina) + dvsfc_ls * c.cosa;
    c.dvsfcg_bl = -(dusfc_bl * c.sina) + dvsfc_bl * c.cosa;
    c.dvsfcg_ss = -(dusfc_ss * c.sina) + dvsfc_ss * c.cosa;
    c.dvsfcg_fd = -(dusfc_fd * c.sina) + dvsfc_fd * c.cosa;
  }
}

}  // namespace cppwrf::phys::bl_gwdo_gsl
