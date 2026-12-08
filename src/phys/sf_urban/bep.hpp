// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Multi-layer urban canopy model BEP (Building Effect Parameterization, sf_urban_physics = 2) of WRF v4.8.0
// phys/module_sf_bep.F (Martilli, Clappier and Rotach 2002): SUBROUTINE BEP's work at one urban point (FRC_URB2D > 0)
// with BEP1D and the routines it calls (interpol, modif_rad = shadow_mas / shade_wall / long_rad / short_rad / gaussj,
// upward_rad, surf_temp = soil_temp / invert, buildings = flux_flat / flux_wall, urban_meso, interp_length).
//
// The class parameters (init_para, icBEP, param and the view factors of icBEP_XY / view_factors / fprls / fnrms) depend
// only on the urban class without NUDAPT morphology (HI_URB2D = LP_URB2D = LB_URB2D = HGT_URB2D = 0, the only input
// this port takes: urban_var_init zeroes them), so they are computed once on the host (bep_classes, bep.cpp) with the
// same arithmetic WRF repeats at every point and step.
//
// Statement order, parenthesisation and constants as WRF's; a REAL ** REAL exponent is pow (gfortran calls pow for
// x**.5, x**3., x**4.; x**2. is x*x), an INTEGER exponent a product (powi). gfortran vectorises upward_rad's roof and
// wall loops (the -r8 build: _ZGVbN2vv_pow for tr**4. / tw**4.; the real*4 build: _ZGVbN4vv_powf): wall_pow below.
#include <string>
#include <vector>

#include "core/backend.hpp"
#include "core/precision.hpp"
#include "phys/sf_urban/urban.hpp"

namespace cppwrf::phys::bep {

// module_sf_bep.F dimensions (parameters)
static constexpr int kNdm = 2;       // ndm: street directions
static constexpr int kNz = 18;       // nz_um: urban grid levels
static constexpr int kNg = 10;       // ng_u: ground layers
static constexpr int kNwr = 10;      // nwr_u: wall / roof layers
static constexpr int kNurbMax = 11;  // nurbmax
static constexpr int kMaxLev = 128;  // mesoscale levels (kte) of a column
// the collapsed indices of the state arrays (BEP's ind_zwd, ind_gd, ind_zd; 0-based): urban_map_zrd = urban_map_zwd
// = kNz * kNwr * kNdm, urban_map_gd = kNg * kNdm, urban_map_zd = urban_map_zdf = kNz * kNdm
static constexpr int kMapZwd = kNz * kNwr * kNdm, kMapGd = kNg * kNdm, kMapZd = kNz * kNdm;
CPPWRF_HD inline int ind_zwd(int iz, int iw, int id) { return (iz * kNwr + iw) * kNdm + id; }
CPPWRF_HD inline int ind_gd(int ig, int id) { return ig * kNdm + id; }
CPPWRF_HD inline int ind_zd(int iz, int id) { return iz * kNdm + id; }

// module_sf_bep.F constants (parameters of the default REAL kind; rcp_u = r / cp_u folded)
struct C {
  static constexpr real dz_u = real(5.);
  static constexpr real vk = real(0.40), g_u = real(9.81), pi = real(3.141592653), r = real(287.), cp_u = real(1004.);
  static constexpr real rcp_u = r / cp_u, sigma = real(5.67e-08), p0 = real(1.e+5), cdrag = real(0.4);
};

// The parameters of one urban class (index UTYPE - 1): init_para's table values, icBEP's levels, param's street and
// building values and icBEP_XY's view factors (fww(iz, jz) = fww[id][iz][jz], WRF's fww(iz, jz, id, iurb))
struct BepClass {
  int nd = 0;   // nd_u(iurb)
  int nzu = 0;  // nzurban (= nz_u(iurb) without NUDAPT)
  real z_u[kNz];
  real ss[kNz], pb[kNz];
  real z0[kNdm][kNz];
  real csg, alag, csr, alar, csw, alaw;  // the same at every layer (param)
  real albg, albw, albr, emg, emw, emr;
  real ws[kNdm], bs[kNdm], strd[kNdm], drst[kNdm];
  real fww[kNdm][kNz][kNz], fwg[kNdm][kNz], fgw[kNdm][kNz], fsw[kNdm][kNz], fws[kNdm][kNz], fsg[kNdm];
};

// The state of one urban point (BEP's tw1D, tg1D, tr1D, sfw1D, sfg1D, sfr1D): tw[2*id] / tw[2*id+1] are the walls
// of street direction id (WRF's 2*id-1 / 2*id)
struct BepState {
  real tw[2 * kNdm][kNz][kNwr];
  real tg[kNdm][kNg];
  real tr[kNdm][kNz][kNwr];
  real sfw[2 * kNdm][kNz];
  real sfg[kNdm];
  real sfr[kNdm][kNz];
};

// The outputs of BEP1D on the mesoscale levels k = 0 .. nz - 1 (sf: 0 .. nz)
struct BepOut {
  real a_u[kMaxLev], a_v[kMaxLev], a_t[kMaxLev], a_e[kMaxLev], b_u[kMaxLev], b_v[kMaxLev], b_t[kMaxLev],
      b_e[kMaxLev], dlg[kMaxLev], dl_u[kMaxLev], sf[kMaxLev + 1], vl[kMaxLev];
  real rl_up, rs_abs, emiss, grdflx_urb;
};

// WRF's x**4. in upward_rad's roof (iz = 2 .. nzu) and wall (iz = 1 .. nzu) loops: gfortran vectorises both over
// iz with a stride of ndm reals and peels for the gap, so iteration i (0-based) of an n-trip loop goes through
// libmvec when n > VF and i < VF * ((n - 1) / VF), VF = 2 doubles in the -r8 build (_ZGVbN2vv_pow) and 4 floats in
// the real*4 build (_ZGVbN4vv_powf), the scalar pow / powf otherwise (objdump of module_sf_bep.o: -r8 0x1413 roofs,
// 0x19c2 / 0x19da walls; real*4 0x12e4 roofs, 0x1b54 / 0x1b6a walls; the loop counts from nzu - 2 and nzu - 1)
CPPWRF_HD inline real loop_pow(real x, real y, int i, int n) {
#if defined(CPPWRF_DOUBLE)
  constexpr int vf = 2;
#else
  constexpr int vf = 4;
#endif
  const bool lane = n > vf && i < vf * ((n - 1) / vf);
  return vm::pow(x, y, 0, lane ? vf : 1);
}

// ---- interpol (module_sf_bep.F:1080-1128) ----
CPPWRF_HD inline void interpol(int nz, const real* z, int nzu, const real* z_u, const real* c, real* c_u) {
  for (int iu = 0; iu < nzu; ++iu) {
    real ctot = real(0.);
    for (int iz = 0; iz < nz; ++iz) {
      const real dz = c_max(c_min(z[iz + 1], z_u[iu + 1]) - c_max(z[iz], z_u[iu]), real(0.));
      ctot = ctot + c[iz] * dz;
    }
    c_u[iu] = ctot / (z_u[iu + 1] - z_u[iu]);
  }
}

// ---- shade_wall (1896-1946) ----
CPPWRF_HD inline real shade_wall(real z1, real z2, real hu, real phix, real aa, real ws) {
  const real tp = libm::tan(phix), sa = libm::sin(aa);
  const real x1 = c_min((hu - z1) * tp, c_max(ws / sa, real(0.)));
  const real x2 = c_max((hu - z2) * tp, real(0.));
  return c_max(sa * (c_max(x1 - x2, real(0.))) / (z2 - z1), real(0.));
}

// ---- shadow_mas (1774-1891) ----
CPPWRF_HD inline void shadow_mas(int nd, int nzu, real zr, real deltar, real ah, const real* drst, const real* ws,
                                 const real* ss, const real* pb, const real* z, real rs, real rsw[][kNz], real* rsg) {
  constexpr real pi = C::pi;
  const real szr = libm::sin(zr);
  if (rs == real(0) || szr == real(1)) {
    for (int id = 0; id < nd; ++id) {
      rsg[id] = real(0.);
      for (int iz = 0; iz < nzu; ++iz) {
        rsw[2 * id][iz] = real(0.);
        rsw[2 * id + 1][iz] = real(0.);
      }
    }
    return;
  }
  real bbb = real(0);
  const real cdsa = libm::cos(deltar) * libm::sin(ah);
  if (std::abs(szr) > real(1.e-10)) {
    if (cdsa / szr >= real(1)) {
      bbb = pi / real(2.);
    } else if (cdsa / szr <= real(-1)) {
      bbb = -pi / real(2.);
    } else {
      bbb = libm::asin(cdsa / szr);
    }
  } else {
    if (cdsa >= real(0)) {
      bbb = pi / real(2.);
    } else if (cdsa < real(0)) {
      bbb = -pi / real(2.);
    }
  }
  const real phix = zr;
  for (int id = 0; id < nd; ++id) {
    rsg[id] = real(0.);
    const real aae = bbb - drst[id];
    const real aaw = bbb - drst[id] + pi;
    const bool e_ok = std::abs(libm::sin(aae)) > real(1.e-10), w_ok = std::abs(libm::sin(aaw)) > real(1.e-10);
    for (int iz = 0; iz < nzu; ++iz) {
      rsw[2 * id][iz] = real(0.);
      rsw[2 * id + 1][iz] = real(0.);
      if (pb[iz + 1] > real(0.)) {
        for (int jz = 0; jz < nzu; ++jz) {
          if (e_ok) {
            const real rd = shade_wall(z[iz], z[iz + 1], z[jz + 1], phix, aae, ws[id]);
            rsw[2 * id][iz] = rsw[2 * id][iz] + rs * rd * ss[jz + 1] / pb[iz + 1];
          }
          if (w_ok) {
            const real rd = shade_wall(z[iz], z[iz + 1], z[jz + 1], phix, aaw, ws[id]);
            rsw[2 * id + 1][iz] = rsw[2 * id + 1][iz] + rs * rd * ss[jz + 1] / pb[iz + 1];
          }
        }
      }
    }
    if (e_ok) {
      const real wsd = std::abs(ws[id] / libm::sin(aae));
      for (int jz = 0; jz < nzu; ++jz) {
        const real rd = c_max(wsd - z[jz + 1] * libm::tan(phix), real(0.));
        rsg[id] = rsg[id] + rs * rd * ss[jz + 1] / wsd;
      }
    } else {
      rsg[id] = rs;
    }
  }
}

// ---- gaussj (2211-2313): a[row][col] of the leading n x n block, b replaced by the solution. Returns false where
// WRF stops ('singular matrix in gaussj') ----
static constexpr int kNp = 2 * kNz + 1;
CPPWRF_HD inline bool gaussj(real a[][kNp], int n, real* b) {
  int ipiv[kNp];
  for (int j = 0; j < n; ++j) ipiv[j] = 0;
  int irow = 0, icol = 0;
  for (int i = 0; i < n; ++i) {
    real big = real(0.);
    for (int j = 0; j < n; ++j) {
      if (ipiv[j] != 1) {
        for (int k = 0; k < n; ++k) {
          if (ipiv[k] == 0) {
            if (std::abs(a[j][k]) >= big) {
              big = std::abs(a[j][k]);
              irow = j;
              icol = k;
            }
          } else if (ipiv[k] > 1) {
            return false;
          }
        }
      }
    }
    ipiv[icol] = ipiv[icol] + 1;
    if (irow != icol) {
      for (int l = 0; l < n; ++l) {
        const real dum = a[irow][l];
        a[irow][l] = a[icol][l];
        a[icol][l] = dum;
      }
      const real dum = b[irow];
      b[irow] = b[icol];
      b[icol] = dum;
    }
    if (a[icol][icol] == real(0)) return false;
    const real pivinv = real(1.) / a[icol][icol];
    a[icol][icol] = real(1);
    for (int l = 0; l < n; ++l) a[icol][l] = a[icol][l] * pivinv;
    b[icol] = b[icol] * pivinv;
    for (int ll = 0; ll < n; ++ll) {
      if (ll != icol) {
        const real dum = a[ll][icol];
        a[ll][icol] = real(0.);
        for (int l = 0; l < n; ++l) a[ll][l] = a[ll][l] - a[icol][l] * dum;
        b[ll] = b[ll] - b[icol] * dum;
      }
    }
  }
  return true;
}

// ---- long_rad (1951-2092) for street direction id ----
CPPWRF_HD inline bool long_rad(const BepClass& c, int nzu, int id, real emw, real emg, const BepState& s,
                               real* rlg, real rlw[][kNz], real rl) {
  constexpr real sigma = C::sigma;
  const real* pb = c.pb;
  real aaa[kNp][kNp];
  real bbb[kNp];
  const int n2 = 2 * nzu;
  const real tg4 = powi(s.tg[id][kNg - 1], 4);
  // west wall
  for (int i = 0; i < nzu; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    for (int j = nzu; j < n2; ++j) aaa[i][j] = -(real(1.) - emw) * c.fww[id][j - nzu][i] * pb[j - nzu + 1];
    aaa[i][n2] = -(real(1.) - emg) * c.fgw[id][i];
    bbb[i] = c.fsw[id][i] * rl + emg * c.fgw[id][i] * sigma * tg4;
    for (int j = 0; j < nzu; ++j)
      bbb[i] = bbb[i] + pb[j + 1] * emw * sigma * c.fww[id][j][i] * powi(s.tw[2 * id + 1][j][kNwr - 1], 4) +
               c.fww[id][j][i] * rl * (real(1.) - pb[j + 1]);
  }
  // east wall
  for (int i = nzu; i < n2; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = -(real(1.) - emw) * c.fww[id][j][i - nzu] * pb[j + 1];
    for (int j = nzu; j < n2; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    aaa[i][n2] = -(real(1.) - emg) * c.fgw[id][i - nzu];
    bbb[i] = c.fsw[id][i - nzu] * rl + emg * c.fgw[id][i - nzu] * sigma * tg4;
    for (int j = 0; j < nzu; ++j)
      bbb[i] = bbb[i] + pb[j + 1] * emw * sigma * c.fww[id][j][i - nzu] * powi(s.tw[2 * id][j][kNwr - 1], 4) +
               c.fww[id][j][i - nzu] * rl * (real(1.) - pb[j + 1]);
  }
  // ground
  for (int j = 0; j < nzu; ++j) aaa[n2][j] = -(real(1.) - emw) * c.fwg[id][j] * pb[j + 1];
  for (int j = nzu; j < n2; ++j) aaa[n2][j] = -(real(1.) - emw) * c.fwg[id][j - nzu] * pb[j - nzu + 1];
  aaa[n2][n2] = real(1.);
  bbb[n2] = c.fsg[id] * rl;
  for (int i = 0; i < nzu; ++i)
    bbb[n2] = bbb[n2] + emw * sigma * c.fwg[id][i] * pb[i + 1] *
                            (powi(s.tw[2 * id][i][kNwr - 1], 4) + powi(s.tw[2 * id + 1][i][kNwr - 1], 4)) +
              real(2.) * c.fwg[id][i] * (real(1.) - pb[i + 1]) * rl;
  if (!gaussj(aaa, n2 + 1, bbb)) return false;
  for (int i = 0; i < nzu; ++i) rlw[2 * id][i] = bbb[i];
  for (int i = nzu; i < n2; ++i) rlw[2 * id + 1][i - nzu] = bbb[i];
  rlg[id] = bbb[n2];
  return true;
}

// ---- short_rad (2097-2205) for street direction id ----
CPPWRF_HD inline bool short_rad(const BepClass& c, int nzu, int id, real albw, real albg, real* rsg,
                                real rsw[][kNz]) {
  const real* pb = c.pb;
  real aaa[kNp][kNp];
  real bbb[kNp];
  const int n2 = 2 * nzu;
  for (int i = 0; i < nzu; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    for (int j = nzu; j < n2; ++j) aaa[i][j] = -albw * c.fww[id][j - nzu][i] * pb[j - nzu + 1];
    aaa[i][n2] = -albg * c.fgw[id][i];
    bbb[i] = rsw[2 * id][i];
  }
  for (int i = nzu; i < n2; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = -albw * c.fww[id][j][i - nzu] * pb[j + 1];
    for (int j = nzu; j < n2; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    aaa[i][n2] = -albg * c.fgw[id][i - nzu];
    bbb[i] = rsw[2 * id + 1][i - nzu];
  }
  for (int j = 0; j < nzu; ++j) aaa[n2][j] = -albw * c.fwg[id][j] * pb[j + 1];
  for (int j = nzu; j < n2; ++j) aaa[n2][j] = -albw * c.fwg[id][j - nzu] * pb[j - nzu + 1];
  aaa[n2][n2] = real(1.);
  bbb[n2] = rsg[id];
  if (!gaussj(aaa, n2 + 1, bbb)) return false;
  for (int i = 0; i < nzu; ++i) rsw[2 * id][i] = bbb[i];
  for (int i = nzu; i < n2; ++i) rsw[2 * id + 1][i - nzu] = bbb[i];
  rsg[id] = bbb[n2];
  return true;
}

// ---- upward_rad (3194-3314). Returns false where WRF stops (a surface layer below 100 K) ----
CPPWRF_HD inline bool upward_rad(const BepClass& c, const BepState& s, const real* rlg, const real* rsg,
                                 const real rlw[][kNz], const real rsw[][kNz], real rld, real rs, real& rs_abs,
                                 real& rl_up, real& emiss, real& grdflx_urb) {
  constexpr real sigma = C::sigma, dz_u = C::dz_u;
  const int ndu = c.nd, nzu = c.nzu;
  const real emg = c.emg, emw = c.emw, emr = c.emr, albg = c.albg, albw = c.albw, albr = c.albr;
  bool wrong = false;
  for (int iz = 0; iz <= nzu; ++iz)
    for (int id = 0; id < ndu; ++id)
      for (int iw = 0; iw < kNwr; ++iw) {
        if (s.tr[id][iz][iw] < real(100.)) wrong = true;
        if (s.tw[2 * id][iz][iw] < real(100.)) wrong = true;
        if (s.tw[2 * id + 1][iz][iw] < real(100.)) wrong = true;
      }
  for (int id = 0; id < ndu; ++id)
    for (int iw = 0; iw < kNg; ++iw)
      if (s.tg[id][iw] < real(100.)) wrong = true;
  if (wrong) return false;
  rl_up = real(0.);
  rs_abs = real(0.);
  real rl_inc = real(0.);
  emiss = real(0.);
  real rl_emit = real(0.);
  grdflx_urb = real(0.);
  const real rndu = real(ndu);
  for (int id = 0; id < ndu; ++id) {
    const real ws = c.ws[id], bs = c.bs[id];
    const real tg4 = libm::pow(s.tg[id][kNg - 1], real(4.));
    rl_emit = rl_emit - (emg * sigma * tg4 + (real(1) - emg) * rlg[id]) * ws / (ws + bs) / rndu;
    rl_inc = rl_inc + rlg[id] * ws / (ws + bs) / rndu;
    rs_abs = rs_abs + (real(1.) - albg) * rsg[id] * ws / (ws + bs) / rndu;
    real gfl = (real(1.) - albg) * rsg[id] + emg * rlg[id] - emg * sigma * tg4 + s.sfg[id];
    grdflx_urb = grdflx_urb - gfl * ws / (ws + bs) / rndu;
    for (int iz = 1; iz < nzu; ++iz) {  // roofs: WRF's iz = 2 .. nzu
      const real tr4 = loop_pow(s.tr[id][iz][kNwr - 1], real(4.), iz - 1, nzu - 1);
      rl_emit = rl_emit - (emr * sigma * tr4 + (real(1) - emr) * rld) * c.ss[iz] * bs / (ws + bs) / rndu;
      rl_inc = rl_inc + rld * c.ss[iz] * bs / (ws + bs) / rndu;
      rs_abs = rs_abs + (real(1.) - albr) * rs * c.ss[iz] * bs / (ws + bs) / rndu;
      gfl = (real(1.) - albr) * rs + emr * rld - emr * sigma * tr4 + s.sfr[id][iz];
      grdflx_urb = grdflx_urb - gfl * c.ss[iz] * bs / (ws + bs) / rndu;
    }
    for (int iz = 0; iz < nzu; ++iz) {  // walls: WRF's iz = 1 .. nzu
      const real tw1 = loop_pow(s.tw[2 * id][iz][kNwr - 1], real(4.), iz, nzu);
      const real tw2 = loop_pow(s.tw[2 * id + 1][iz][kNwr - 1], real(4.), iz, nzu);
      const real rlw2 = rlw[2 * id][iz] + rlw[2 * id + 1][iz];
      const real rsw2 = rsw[2 * id][iz] + rsw[2 * id + 1][iz];
      rl_emit = rl_emit - (emw * sigma * (tw1 + tw2) + (real(1) - emw) * rlw2) * dz_u * c.pb[iz + 1] / (ws + bs) / rndu;
      rl_inc = rl_inc + (rlw2) * dz_u * c.pb[iz + 1] / (ws + bs) / rndu;
      rs_abs = rs_abs + ((real(1.) - albw) * rsw2) * dz_u * c.pb[iz + 1] / (ws + bs) / rndu;
      gfl = (real(1.) - albw) * rsw2 + emw * rlw2 - emw * sigma * (tw1 + tw2) + (s.sfw[2 * id][iz] + s.sfw[2 * id + 1][iz]);
      grdflx_urb = grdflx_urb - gfl * dz_u * c.pb[iz + 1] / (ws + bs) / rndu;
    }
  }
  emiss = (emg + emw + emr) / real(3.);
  rl_up = (rl_inc + rl_emit) - rld;
  return true;
}

// ---- invert (2414-2460): tridiagonal a (n x 3) x = c ----
CPPWRF_HD inline void invert(int n, real a[][3], real* c, real* x) {
  for (int i = n - 2; i >= 0; --i) {
    c[i] = c[i] - a[i][2] * c[i + 1] / a[i + 1][1];
    a[i][1] = a[i][1] - a[i][2] * a[i + 1][0] / a[i + 1][1];
  }
  for (int i = 1; i < n; ++i) c[i] = c[i] - a[i][0] * c[i - 1] / a[i - 1][1];
  for (int i = 0; i < n; ++i) x[i] = c[i] / a[i][1];
}

// ---- soil_temp (2318-2409): nz layers of size dz, ala and cs the same at every layer ----
CPPWRF_HD inline void soil_temp(int nz, const real* dz, real* temp, real& pt, real ala, real cs, real rs, real rl,
                                real press, real dt, real em, real alb, real& rt, real sf, real& gf) {
  constexpr real sigma = C::sigma;
  real a[kNwr][3], c[kNwr], cddz[kNwr + 2];
  const real tsig = temp[nz - 1];
  const real tsig4 = powi(tsig, 4);
  const real alpha = (real(1.) - alb) * rs + em * rl - em * sigma * tsig4 + sf;
  cddz[0] = ala / dz[0];
  for (int iz = 1; iz < nz; ++iz) cddz[iz] = real(2.) * ala / (dz[iz] + dz[iz - 1]);
  a[0][0] = real(0.);
  a[0][1] = real(1.);
  a[0][2] = real(0.);
  c[0] = temp[0];
  for (int iz = 1; iz < nz - 1; ++iz) {
    a[iz][0] = -cddz[iz] * dt / dz[iz];
    a[iz][1] = real(1) + dt * (cddz[iz] + cddz[iz + 1]) / dz[iz];
    a[iz][2] = -cddz[iz + 1] * dt / dz[iz];
    c[iz] = temp[iz];
  }
  a[nz - 1][0] = -dt * cddz[nz - 1] / dz[nz - 1];
  a[nz - 1][1] = real(1.) + dt * cddz[nz - 1] / dz[nz - 1];
  a[nz - 1][2] = real(0.);
  c[nz - 1] = temp[nz - 1] + dt * alpha / cs / dz[nz - 1];
  invert(nz, a, c, temp);
  pt = temp[nz - 1] * libm::pow(press / real(1.e+5), -C::rcp_u);
  rt = (real(1.) - alb) * rs + em * rl - em * sigma * tsig4;
  gf = (real(1.) - alb) * rs + em * rl - em * sigma * tsig4 + sf;
}

// surf_temp's layer sizes (DATA dzg_u, dzr_u, dzw_u)
struct Layers {
  real g[kNg] = {real(0.2), real(0.12), real(0.08), real(0.05), real(0.03), real(0.02), real(0.02), real(0.01),
                 real(0.005), real(0.0025)};
  real rw[kNwr] = {real(0.02), real(0.02), real(0.02), real(0.02), real(0.02), real(0.02), real(0.02), real(0.01),
                   real(0.005), real(0.0025)};
};

// ---- flux_wall (2466-2538) ----
CPPWRF_HD inline void flux_wall(real ua, real va, real pt, real da, real ptw, real& uva, real& vva, real& uvb,
                                real& vvb, real& tva, real& tvb, real& evb, real drst, real dt) {
  constexpr real cdrag = C::cdrag, cp_u = C::cp_u;
  const real vett = libm::pow(ua * ua + va * va, real(.5));
  const real cd = libm::cos(drst), sd = libm::sin(drst);
  const real u_ort = std::abs((cd * ua - sd * va));
  uva = -(cdrag * u_ort / real(2.) * cd * cd);
  vva = -(cdrag * u_ort / real(2.) * sd * sd);
  uvb = cdrag * u_ort / real(2.) * sd * cd * va;
  vvb = cdrag * u_ort / real(2.) * sd * cd * ua;
  real hc = real(5.678) * (real(1.09) + real(0.23) * (vett / real(0.3048)));
  if (hc > da * cp_u / dt) hc = da * cp_u / dt;
  tvb = hc * ptw / da / cp_u - hc / da / cp_u * pt;
  tva = real(0.);
  evb = cdrag * (libm::pow(std::abs(u_ort), real(3.))) / real(2.);
}

// ---- flux_flat (2544-2663) ----
CPPWRF_HD inline void flux_flat(real dz, real z0, real ua, real va, real pt, real pt0, real ptg, real& uhb, real& vhb,
                                real& thb, real& ehb) {
  constexpr real b = real(9.4), cm = real(7.4), ch = real(5.3), rr = real(0.74);
  constexpr real vk = C::vk, g_u = C::g_u;
  real utot = libm::pow(ua * ua + va * va, real(.5));
  const real zz = dz / real(2.);
  utot = c_max(utot, real(0.01));
  const real ric = real(2.) * g_u * zz * (pt - ptg) / ((pt + ptg) * (utot * utot));
  const real aa = vk / libm::log(zz / z0);
  real fm, fh;
  if (ric > real(0)) {
    const real t = real(1) + real(0.5) * b * ric;
    fm = real(1) / (t * t);
    fh = fm;
  } else {
    real c = b * cm * aa * aa * libm::pow(zz / z0, real(.5));
    const real sric = libm::pow(-ric, real(.5));
    fm = real(1) - b * ric / (real(1) + c * sric);
    c = c * ch / cm;
    fh = real(1) - b * ric / (real(1) + c * sric);
  }
  const real fbuw = -(aa * aa * utot * utot * fm);
  const real fbpt = -(aa * aa * utot * (pt - ptg) * fh / rr);
  const real ustar = libm::pow(-fbuw, real(.5));
  const real tstar = -fbpt / ustar;
  const real buu = -(g_u / pt0 * ustar * tstar);
  uhb = -(ustar * ustar * ua / utot);
  vhb = -(ustar * ustar * va / utot);
  thb = -(ustar * tstar);
  ehb = buu;
}

// ---- urban_meso (1487-1683) ----
CPPWRF_HD inline void urban_meso(const BepClass& c, int nz, const real* z, const real* dz, const real uva[][kNz],
                                 const real vva[][kNz], const real uvb[][kNz], const real vvb[][kNz],
                                 const real tva[][kNz], const real tvb[][kNz], const real evb[][kNz],
                                 const real uhb[][kNz], const real vhb[][kNz], const real thb[][kNz],
                                 const real ehb[][kNz], BepOut& o) {
  const int nd = c.nd, nzu = c.nzu;
  const real* z_u = c.z_u;
  const real* pb = c.pb;
  const real* ss = c.ss;
  const real rnd = real(nd);
  for (int iz = 0; iz < nz; ++iz) {
    o.a_u[iz] = real(0.);
    o.a_v[iz] = real(0.);
    o.a_t[iz] = real(0.);
    o.a_e[iz] = real(0.);
    o.b_u[iz] = real(0.);
    o.b_v[iz] = real(0.);
    o.b_e[iz] = real(0.);
    o.b_t[iz] = real(0.);
  }
  for (int iz = 0; iz < nz; ++iz) {
    o.sf[iz] = real(0.);
    o.vl[iz] = real(0.);
  }
  o.sf[nz] = real(0.);
  for (int id = 0; id < nd; ++id) {
    const real ws = c.ws[id], bs = c.bs[id];
    for (int iz = 1; iz <= nz; ++iz) {
      real sr = real(0.);
      for (int iu = 1; iu < nzu; ++iu)
        if (z[iz] < z_u[iu] && z[iz] >= z_u[iu - 1]) sr = pb[iu];
      o.sf[iz] = o.sf[iz] + ((ws + (real(1.) - sr) * bs) / (ws + bs)) / rnd;
    }
  }
  for (int iz = 0; iz < nz; ++iz) {
    for (int id = 0; id < nd; ++id) {
      const real ws = c.ws[id], bs = c.bs[id];
      real vtot = real(0.);
      for (int iu = 0; iu < nzu; ++iu) {
        const real dzz = c_max(c_min(z_u[iu + 1], z[iz + 1]) - c_max(z_u[iu], z[iz]), real(0.));
        vtot = vtot + pb[iu + 1] * dzz;
      }
      vtot = vtot / (z[iz + 1] - z[iz]);
      o.vl[iz] = o.vl[iz] + (real(1.) - vtot * bs / (ws + bs)) / rnd;
    }
  }
  for (int id = 0; id < nd; ++id) {
    const real ws = c.ws[id], bs = c.bs[id];
    real fact = real(1.) / o.vl[0] / dz[0] * ws / (ws + bs) / rnd;
    o.b_t[0] = o.b_t[0] + thb[id][0] * fact;
    o.b_u[0] = o.b_u[0] + uhb[id][0] * fact;
    o.b_v[0] = o.b_v[0] + vhb[id][0] * fact;
    o.b_e[0] = o.b_e[0] + ehb[id][0] * fact * (z_u[1] - z_u[0]);
    for (int iz = 0; iz < nz; ++iz) {
      real st = real(0.), su = real(0.), sv = real(0.), se = real(0.);
      for (int iu = 1; iu < nzu; ++iu) {
        if (z[iz] <= z_u[iu] && z[iz + 1] > z_u[iu]) {
          st = st + ss[iu] * thb[id][iu];
          su = su + ss[iu] * uhb[id][iu];
          sv = sv + ss[iu] * vhb[id][iu];
          se = se + ss[iu] * ehb[id][iu] * (z_u[iu + 1] - z_u[iu]);
        }
      }
      fact = bs / (ws + bs) / o.vl[iz] / dz[iz] / rnd;
      o.b_t[iz] = o.b_t[iz] + st * fact;
      o.b_u[iz] = o.b_u[iz] + su * fact;
      o.b_v[iz] = o.b_v[iz] + sv * fact;
      o.b_e[iz] = o.b_e[iz] + se * fact;
    }
  }
  for (int iz = 0; iz < nz; ++iz) {
    for (int id = 0; id < nd; ++id) {
      const real ws = c.ws[id], bs = c.bs[id];
      real vtb = real(0.), vta = real(0.), vua = real(0.), vub = real(0.), vva2 = real(0.), vvb2 = real(0.),
           veb = real(0.);
      for (int iu = 0; iu < nzu; ++iu) {
        const real dzz = c_max(c_min(z_u[iu + 1], z[iz + 1]) - c_max(z_u[iu], z[iz]), real(0.));
        const real fact = dzz / (ws + bs);
        vtb = vtb + pb[iu + 1] * (tvb[2 * id][iu] + tvb[2 * id + 1][iu]) * fact;
        vta = vta + pb[iu + 1] * (tva[2 * id][iu] + tva[2 * id + 1][iu]) * fact;
        vua = vua + pb[iu + 1] * (uva[2 * id][iu] + uva[2 * id + 1][iu]) * fact;
        vva2 = vva2 + pb[iu + 1] * (vva[2 * id][iu] + vva[2 * id + 1][iu]) * fact;
        vub = vub + pb[iu + 1] * (uvb[2 * id][iu] + uvb[2 * id + 1][iu]) * fact;
        vvb2 = vvb2 + pb[iu + 1] * (vvb[2 * id][iu] + vvb[2 * id + 1][iu]) * fact;
        veb = veb + pb[iu + 1] * (evb[2 * id][iu] + evb[2 * id + 1][iu]) * fact;
      }
      const real fact = real(1.) / o.vl[iz] / dz[iz] / rnd;
      o.b_t[iz] = o.b_t[iz] + vtb * fact;
      o.a_t[iz] = o.a_t[iz] + vta * fact;
      o.a_u[iz] = o.a_u[iz] + vua * fact;
      o.a_v[iz] = o.a_v[iz] + vva2 * fact;
      o.b_u[iz] = o.b_u[iz] + vub * fact;
      o.b_v[iz] = o.b_v[iz] + vvb2 * fact;
      o.b_e[iz] = o.b_e[iz] + veb * fact;
    }
  }
}

// ---- interp_length (1689-1769) ----
CPPWRF_HD inline void interp_length(const BepClass& c, int nz, const real* z, real* dlg, real* dl_u) {
  const int nd = c.nd, nzu = c.nzu;
  const real* z_u = c.z_u;
  const real* ss = c.ss;
  const real rnd = real(nd);
  for (int iz = 0; iz < nz; ++iz) {
    real ulu = real(0.), ssl = real(0.);
    for (int id = 0; id < nd; ++id)
      for (int iu = 1; iu < nzu; ++iu)
        if (z_u[iu] > z[iz]) {
          ulu = ulu + ss[iu] / z_u[iu] / rnd;
          ssl = ssl + ss[iu] / rnd;
        }
    dl_u[iz] = ulu != real(0) ? ssl / ulu : real(0.);
  }
  for (int iz = 0; iz < nz; ++iz) {
    dlg[iz] = real(0.);
    for (int id = 0; id < nd; ++id) {
      real sftot = c.ws[id];
      const real zm = (z[iz] + z[iz + 1]) / real(2.);
      real dlgtmp = c.ws[id] / zm;
      for (int iu = 0; iu < nzu; ++iu) {
        if (zm > z_u[iu]) {
          dlgtmp = dlgtmp + ss[iu] * c.bs[id] / (zm - z_u[iu]);
          sftot = sftot + ss[iu] * c.bs[id];
        }
      }
      dlg[iz] = dlg[iz] + dlgtmp / sftot / rnd;
    }
    dlg[iz] = real(1.) / dlg[iz];
  }
}

// ---- BEP1D (589-905) at one urban point. z: the cell interfaces (0 .. nz) above the ground; ua .. pr the mesoscale
// values (pt0 = 300); zr the zenith angle, deltar the declination, ah the hour angle, rs / rld the shortwave /
// longwave down. Returns 0, or the code of WRF's stop (gaussj: singular matrix; upward_rad: a layer below 100 K).
CPPWRF_HD inline int bep1d(const BepClass& c, int nz, const real* z, real dt, const real* ua, const real* va,
                            const real* pt, const real* da, const real* pr, real zr, real deltar, real ah, real rs,
                            real rld, BepState& s, BepOut& o) {
  constexpr real cp_u = C::cp_u;
  const int ndu = c.nd, nzu = c.nzu;
  real dz[kMaxLev];
  for (int iz = 0; iz < nz; ++iz) dz[iz] = z[iz + 1] - z[iz];
  real pt0[kMaxLev];
  for (int iz = 0; iz < nz; ++iz) pt0[iz] = real(300.);
  real ua_u[kNz], va_u[kNz], pt_u[kNz], da_u[kNz], pt0_u[kNz], pr_u[kNz];
  interpol(nz, z, nzu, c.z_u, ua, ua_u);
  interpol(nz, z, nzu, c.z_u, va, va_u);
  interpol(nz, z, nzu, c.z_u, pt, pt_u);
  interpol(nz, z, nzu, c.z_u, pt0, pt0_u);
  interpol(nz, z, nzu, c.z_u, pr, pr_u);
  interpol(nz, z, nzu, c.z_u, da, da_u);

  // modif_rad
  real rsg[kNdm], rsw[2 * kNdm][kNz], rlg[kNdm], rlw[2 * kNdm][kNz];
  shadow_mas(ndu, nzu, zr, deltar, ah, c.drst, c.ws, c.ss, c.pb, c.z_u, rs, rsw, rsg);
  for (int id = 0; id < ndu; ++id) {
    if (!long_rad(c, nzu, id, c.emw, c.emg, s, rlg, rlw, rld)) return kFatalBepGaussj;
    if (!short_rad(c, nzu, id, c.albw, c.albg, rsg, rsw)) return kFatalBepGaussj;
  }
  if (!upward_rad(c, s, rlg, rsg, rlw, rsw, rld, rs, o.rs_abs, o.rl_up, o.emiss, o.grdflx_urb))
    return kFatalBepTemperature;

  // surf_temp
  const Layers lay;
  real ptg[kNdm], ptr[kNdm][kNz], ptw[2 * kNdm][kNz];
  for (int id = 0; id < ndu; ++id) {
    real rt, gf;
    soil_temp(kNg, lay.g, s.tg[id], ptg[id], c.alag, c.csg, rsg[id], rlg[id], pr_u[0], dt, c.emg, c.albg, rt,
              s.sfg[id], gf);
    for (int iz = 1; iz < nzu; ++iz)
      if (c.ss[iz] > real(0.))
        soil_temp(kNwr, lay.rw, s.tr[id][iz], ptr[id][iz], c.alar, c.csr, rs, rld, pr_u[iz], dt, c.emr, c.albr, rt,
                  s.sfr[id][iz], gf);
    for (int iz = 0; iz < nzu; ++iz) {
      soil_temp(kNwr, lay.rw, s.tw[2 * id][iz], ptw[2 * id][iz], c.alaw, c.csw, rsw[2 * id][iz], rlw[2 * id][iz],
                pr_u[iz], dt, c.emw, c.albw, rt, s.sfw[2 * id][iz], gf);
      soil_temp(kNwr, lay.rw, s.tw[2 * id + 1][iz], ptw[2 * id + 1][iz], c.alaw, c.csw, rsw[2 * id + 1][iz],
                rlw[2 * id + 1][iz], pr_u[iz], dt, c.emw, c.albw, rt, s.sfw[2 * id + 1][iz], gf);
    }
  }

  // buildings
  real uva[2 * kNdm][kNz], vva[2 * kNdm][kNz], uvb[2 * kNdm][kNz], vvb[2 * kNdm][kNz], tva[2 * kNdm][kNz],
      tvb[2 * kNdm][kNz], evb[2 * kNdm][kNz];
  real uhb[kNdm][kNz], vhb[kNdm][kNz], thb[kNdm][kNz], ehb[kNdm][kNz];
  for (int id = 0; id < ndu; ++id) {
    flux_flat(C::dz_u, c.z0[id][0], ua_u[0], va_u[0], pt_u[0], pt0_u[0], ptg[id], uhb[id][0], vhb[id][0], thb[id][0],
              ehb[id][0]);
    for (int iz = 1; iz < nzu; ++iz) {
      if (c.ss[iz] > real(0)) {
        flux_flat(C::dz_u, c.z0[id][iz], ua_u[iz], va_u[iz], pt_u[iz], pt0_u[iz], ptr[id][iz], uhb[id][iz],
                  vhb[id][iz], thb[id][iz], ehb[id][iz]);
      } else {
        uhb[id][iz] = real(0.0);
        vhb[id][iz] = real(0.0);
        thb[id][iz] = real(0.0);
        ehb[id][iz] = real(0.0);
      }
    }
    for (int iz = 0; iz < nzu; ++iz) {
      for (int w = 2 * id; w <= 2 * id + 1; ++w)
        flux_wall(ua_u[iz], va_u[iz], pt_u[iz], da_u[iz], ptw[w][iz], uva[w][iz], vva[w][iz], uvb[w][iz], vvb[w][iz],
                  tva[w][iz], tvb[w][iz], evb[w][iz], c.drst[id], dt);
    }
  }

  // the sensible heat fluxes of the ground, roofs and walls
  for (int id = 0; id < ndu; ++id) {
    s.sfg[id] = -(da_u[0] * cp_u * thb[id][0]);
    for (int iz = 1; iz < nzu; ++iz) s.sfr[id][iz] = -(da_u[iz] * cp_u * thb[id][iz]);
    for (int iz = 0; iz < nzu; ++iz) {
      s.sfw[2 * id][iz] = -(da_u[iz] * cp_u * (tvb[2 * id][iz] + tva[2 * id][iz] * pt_u[iz]));
      s.sfw[2 * id + 1][iz] = -(da_u[iz] * cp_u * (tvb[2 * id + 1][iz] + tva[2 * id + 1][iz] * pt_u[iz]));
    }
  }

  urban_meso(c, nz, z, dz, uva, vva, uvb, vvb, tva, tvb, evb, uhb, vhb, thb, ehb, o);
  interp_length(c, nz, z, o.dlg, o.dl_u);
  return 0;
}

// The BEP entries of the URBPARM table (urban_param_init: STREET PARAMETERS and BUILDING HEIGHTS), per category
static constexpr int kMaxDirs = 3, kMaxHgts = 50;  // MAXDIRS, MAXHGTS
struct BepTable {
  int numdir[urban::kMaxUrbCat] = {};
  real street_direction[urban::kMaxUrbCat][kMaxDirs] = {}, street_width[urban::kMaxUrbCat][kMaxDirs] = {},
       building_width[urban::kMaxUrbCat][kMaxDirs] = {};
  int numhgt[urban::kMaxUrbCat] = {};
  real height_bin[urban::kMaxUrbCat][kMaxHgts] = {}, hpercent_bin[urban::kMaxUrbCat][kMaxHgts] = {};
  // BEM's entries (sf_urban_physics = 3): COP ... PV_FRAC_ROOF per category, HSEQUIP and IRHO per hour, GR_FLAG,
  // GR_TYPE; has_bem: every one of them was in the table
  real cop[urban::kMaxUrbCat] = {}, bldac_frc[urban::kMaxUrbCat] = {}, cooled_frc[urban::kMaxUrbCat] = {},
       pwin[urban::kMaxUrbCat] = {}, beta[urban::kMaxUrbCat] = {}, time_on[urban::kMaxUrbCat] = {},
       time_off[urban::kMaxUrbCat] = {}, targtemp[urban::kMaxUrbCat] = {}, gaptemp[urban::kMaxUrbCat] = {},
       targhum[urban::kMaxUrbCat] = {}, gaphum[urban::kMaxUrbCat] = {}, perflo[urban::kMaxUrbCat] = {},
       hsesf[urban::kMaxUrbCat] = {}, pv_frac_roof[urban::kMaxUrbCat] = {}, gr_frac_roof[urban::kMaxUrbCat] = {};
  int sw_cond[urban::kMaxUrbCat] = {};
  real hsequip[24] = {}, irho[24] = {};
  int gr_flag = 0, gr_type = 0;
  bool has_bem = false;
};

// The class parameters (init_para, icBEP, param, icBEP_XY) of the nurbm classes of the table (host). Throws where WRF
// stops and where the class is beyond this port (the URBPARM categories other than nurbm)
std::vector<BepClass> bep_classes(const urban::UrbanTables& t, const BepTable& bt, int nurbm);

// The urban class the suite cases verify, class 2 of WRF 4.8.0's run/URBPARM.TBL: its street directions (2: 0 and 90
// degrees, street width 25 m, building width 17 m) and building heights (5, 10, 15, 20 m at 0, 20, 60, 20 %). These
// set BEP's trip counts (nd, nz_u: the vectorised loops' lanes, bep.hpp loop_pow) and BEM's floors. Returns the first
// entry of bt's class 2 that differs ("" when none does).
std::string verified_class2_difference(const BepTable& bt);

}  // namespace cppwrf::phys::bep
