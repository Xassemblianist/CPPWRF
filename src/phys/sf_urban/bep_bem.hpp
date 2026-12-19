// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Multi-layer urban canopy model with the building energy model, BEP+BEM (sf_urban_physics = 3), of WRF v4.8.0
// phys/module_sf_bep_bem.F (Salamanca and Martilli 2009): SUBROUTINE BEP_BEM's work at one urban point (FRC_URB2D > 0)
// with BEP1D and the routines it calls (interpol, averaging_temp, modif_rad = shadow_mas / shade_wall / long_rad /
// short_rad_dd / gaussj, upward_rad, surf_temp = soil_temp / invert, BEM per building type (bem.hpp), buildings =
// flux_flat / flux_wall, urban_meso, interp_length).
//
// The class parameters are BEP's (bep::bep_classes: init_para, icBEP, param and the view factors are the same
// routines in module_sf_bep_bem.F) with BEM's entries of the URBPARM table (bem_classes, bep.cpp). Without NUDAPT
// morphology (HI_URB2D = 0) the building types of a point are the urban levels with ss > 0 (nbui of them, floors
// nlev = the level index), the same at every point of a class. Green roofs (GR_FLAG = 1), roof photovoltaic panels
// (PV_FRAC_ROOF not 0) and irrigation (only used by the green roofs) are not ported (refused by bem_classes); their
// state stays as urban_var_init sets it and their terms enter as WRF computes them with those values.
//
// Statement order, parenthesisation and constants as WRF's. The REAL ** REAL exponents are pow, INTEGER ones products
// (powi). gfortran vectorises three loops with libmvec (objdump of module_sf_bep_bem.o, -r8 _ZGVbN2vv_pow, real*4
// _ZGVbN4vv_powf): BEP1D's tr_av loop (iz = 1 .. nz_um: lanes 0 .. 15, the last two scalar: bep::loop_pow over 18),
// BEP1D's tmp_u loop (iz = 1 .. nzu: vm::pow's plain-loop lanes) and upward_rad's roof (iz = 2 .. nzu) and wall
// (iz = 1 .. nzu) loops (bep::loop_pow, as module_sf_bep.F's upward_rad).
#include <vector>

#include "core/backend.hpp"
#include "core/field.hpp"
#include "core/precision.hpp"
#include "phys/sf_urban/bem.hpp"
#include "phys/sf_urban/bep.hpp"

namespace cppwrf::phys::bepbem {

using bep::kNdm;
using bep::kNg;
using bep::kNwr;
using bep::kNz;
static constexpr int kNbui = 15;  // nbui_max
static constexpr int kNf = 10, kNgb = 10, kNgr = 10;  // nf_u, ngb_u, ngr_u
static constexpr int kMaxLev = bep::kMaxLev;
// module_sf_bep_bem.F constants (latent: latent heat of vaporisation; dgmax / drmax: water holding of road and roof)
struct C {
  static constexpr real dz_u = real(5.), vk = real(0.40), g_u = real(9.81), pi = real(3.141592653), r = real(287.),
                        cp_u = real(1004.), rcp_u = r / cp_u, sigma = real(5.67e-08), p0 = real(1.e+5),
                        latent = real(2.45e+06), dgmax = real(1.), drmax = real(1.);
};

// The collapsed state indices of BEP_BEM (0-based, the order of its index loops) and the extents of the Registry's
// urban dimensions with sf_urban_physics = 3 (module_check_a_mundo.F)
CPPWRF_HD inline int ind_zwd(int ib, int iz, int iw, int id) { return ((ib * kNz + iz) * kNwr + iw) * kNdm + id; }
CPPWRF_HD inline int ind_gd(int ig, int id) { return ig * kNdm + id; }
CPPWRF_HD inline int ind_zd(int ib, int iz, int id) { return (ib * kNz + iz) * kNdm + id; }
CPPWRF_HD inline int ind_zrd(int iz, int iw, int id) { return (iz * kNwr + iw) * kNdm + id; }
CPPWRF_HD inline int ind_zdf(int iz, int id) { return iz * kNdm + id; }
CPPWRF_HD inline int ind_bd(int ib, int iz) { return ib * kNz + iz; }
CPPWRF_HD inline int ind_wd(int ib, int iz, int id) { return (ib * kNz + iz) * kNdm + id; }
CPPWRF_HD inline int ind_gbd(int ib, int iw, int id) { return (ib * kNgb + iw) * kNdm + id; }
CPPWRF_HD inline int ind_fbd(int ib, int iw, int iz, int id) { return ((ib * kNf + iw) * (kNz - 1) + iz) * kNdm + id; }
static constexpr int kMapZrd = kNdm * kNwr * kNz, kMapZwd = kMapZrd * kNbui, kMapGd = kNdm * kNg,
                     kMapZd = kNdm * kNz * kNbui, kMapZdf = kNdm * kNz, kMapBd = kNz * kNbui, kMapWd = kMapZd,
                     kMapGbd = kNdm * kNgb * kNbui, kMapFbd = kNdm * (kNz - 1) * kNf * kNbui,
                     kMapZgrd = kNdm * kNgr * kNz;

// The parameters of one urban class: BEP's and BEM's
struct BemClass {
  bep::BepClass c;
  bem::BemParams p;
  real gr_frac_roof, pv_frac_roof, bldac_frc, cooled_frc;
};

// The state of one point in the Registry arrays (grid% names), indexed as BEP_BEM collapses them; w = 2*id (WRF's
// 2*id-1: the *1 arrays) or 2*id+1 (2*id: the *2 arrays)
struct BemState {
  View3<real> trb, tw1, tw2, tgb, tlev, qlev, tw1lev, tw2lev, tglev, tflev, sfwin1, sfwin2, sfw1, sfw2, sfr, sfg,
      t_pv, lfr, lfg, dg, dgr;
  int i = 0, j = 0;
  CPPWRF_HD real& tw(int w, int iz, int iw, int ib) const {
    const int m = ind_zwd(ib, iz, iw, w >> 1);
    return (w & 1) ? tw2(i, j, m) : tw1(i, j, m);
  }
  CPPWRF_HD real& tg(int id, int ig) const { return tgb(i, j, ind_gd(ig, id)); }
  CPPWRF_HD real& tr(int id, int iz, int iw) const { return trb(i, j, ind_zrd(iz, iw, id)); }
  CPPWRF_HD real& sfw(int w, int iz, int ib) const {
    const int m = ind_zd(ib, iz, w >> 1);
    return (w & 1) ? sfw2(i, j, m) : sfw1(i, j, m);
  }
  CPPWRF_HD real& sfg_(int id) const { return sfg(i, j, id); }
  CPPWRF_HD real& lfg_(int id) const { return lfg(i, j, id); }
  CPPWRF_HD real& dg_(int id) const { return dg(i, j, id); }
  CPPWRF_HD real& sfr_(int id, int iz) const { return sfr(i, j, ind_zdf(iz, id)); }
  CPPWRF_HD real& lfr_(int id, int iz) const { return lfr(i, j, ind_zdf(iz, id)); }
  CPPWRF_HD real& dgr_(int id, int iz) const { return dgr(i, j, ind_zdf(iz, id)); }
  CPPWRF_HD real& tpv(int id, int iz) const { return t_pv(i, j, ind_zdf(iz, id)); }
  CPPWRF_HD real& tlev_(int iz, int ib) const { return tlev(i, j, ind_bd(ib, iz)); }
  CPPWRF_HD real& qlev_(int iz, int ib) const { return qlev(i, j, ind_bd(ib, iz)); }
  CPPWRF_HD real& twlev(int w, int iz, int ib) const {
    const int m = ind_wd(ib, iz, w >> 1);
    return (w & 1) ? tw2lev(i, j, m) : tw1lev(i, j, m);
  }
  CPPWRF_HD real& sfwin(int w, int iz, int ib) const {
    const int m = ind_wd(ib, iz, w >> 1);
    return (w & 1) ? sfwin2(i, j, m) : sfwin1(i, j, m);
  }
  CPPWRF_HD real& tglev_(int id, int ig, int ib) const { return tglev(i, j, ind_gbd(ib, ig, id)); }
  CPPWRF_HD real& tflev_(int id, int il, int iz, int ib) const { return tflev(i, j, ind_fbd(ib, il, iz, id)); }
};

// The outputs of BEP1D on the mesoscale levels k = 0 .. nz - 1 (sf: 0 .. nz) and BEP_BEM's diagnostics of the point
struct BemOut {
  real a_u[kMaxLev], a_v[kMaxLev], a_t[kMaxLev], a_e[kMaxLev], b_u[kMaxLev], b_v[kMaxLev], b_t[kMaxLev],
      b_e[kMaxLev], b_q[kMaxLev], dlg[kMaxLev], dl_u[kMaxLev], sf[kMaxLev + 1], vl[kMaxLev];
  real rl_up, rs_abs, emiss, grdflx_urb;
  real sf_ac, lf_ac, cm_ac, ep_pv, sfvent, lfvent;  // SF_AC_URB3D, ... (W m-2 of the grid cell)
};

// the building types of a class: the urban levels with ss > 0 (nlev floors, fraction d_urb)
struct Buildings {
  int nbui = 0;
  int nlev[kNz];
  real d_urb[kNz];
};
CPPWRF_HD inline void buildings_of(const real* ss, Buildings& b) {
  b.nbui = 0;
  for (int iz = 0; iz < kNz; ++iz) {
    b.nlev[iz] = 0;
    b.d_urb[iz] = real(0.);
  }
  for (int iz = 0; iz < kNz; ++iz)
    if (ss[iz] > real(0)) {
      b.nlev[b.nbui] = iz;  // nlev(ibui) = iz - 1 (1-based iz)
      b.d_urb[b.nbui] = ss[iz];
      ++b.nbui;
    }
}

// ---- averaging_temp (module_sf_bep_bem.F:2153-2228) ----
template <class S>
CPPWRF_HD inline void averaging_temp(const S& s, const real* ss, const real* pb, real tw_av[][kNz],
                                     real twlev_av[][kNz], real sfw_av[][kNz], real sfwind_av[][kNz]) {
  for (int w = 0; w < 2 * kNdm; ++w)
    for (int iz = 0; iz < kNz; ++iz) {
      tw_av[w][iz] = real(0.);
      twlev_av[w][iz] = real(0.);
      sfw_av[w][iz] = real(0.);
      sfwind_av[w][iz] = real(0.);
    }
  Buildings b;
  buildings_of(ss, b);
  for (int id = 0; id < kNdm; ++id) {
    for (int iz = 0; iz < kNz - 1; ++iz) {
      if (pb[iz + 1] > real(0)) {
        for (int ib = 0; ib < b.nbui; ++ib) {
          if (iz + 1 <= b.nlev[ib]) {
            for (int w = 2 * id; w <= 2 * id + 1; ++w) {
              tw_av[w][iz] = tw_av[w][iz] + (b.d_urb[ib] / pb[iz + 1]) * powi(s.tw(w, iz, kNwr - 1, ib), 4);
            }
            for (int w = 2 * id; w <= 2 * id + 1; ++w)
              twlev_av[w][iz] = twlev_av[w][iz] + (b.d_urb[ib] / pb[iz + 1]) * powi(s.twlev(w, iz, ib), 4);
            for (int w = 2 * id; w <= 2 * id + 1; ++w)
              sfw_av[w][iz] = sfw_av[w][iz] + (b.d_urb[ib] / pb[iz + 1]) * s.sfw(w, iz, ib);
            for (int w = 2 * id; w <= 2 * id + 1; ++w)
              sfwind_av[w][iz] = sfwind_av[w][iz] + (b.d_urb[ib] / pb[iz + 1]) * s.sfwin(w, iz, ib);
          }
        }
        for (int w = 2 * id; w <= 2 * id + 1; ++w) tw_av[w][iz] = libm::pow(tw_av[w][iz], real(1.) / real(4.));
        for (int w = 2 * id; w <= 2 * id + 1; ++w)
          twlev_av[w][iz] = libm::pow(twlev_av[w][iz], real(1.) / real(4.));
      }
    }
  }
}

// ---- shadow_mas (3205-3330): the direct radiation swddir on the walls and the road ----
CPPWRF_HD inline void shadow_mas(int nd, int nzu, real zr, real deltar, real ah, const real* drst, const real* ws,
                                 const real* ss, const real* pb, const real* z, real swddir, real rsw[][kNz],
                                 real* rsg, real xlat) {
  constexpr real pi = C::pi;
  const real xlat_r = xlat * pi / real(180);
  if (swddir == real(0) || libm::sin(zr) == real(1)) {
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
  const real szr = libm::sin(zr);
  const real cdsa = libm::cos(deltar) * libm::sin(ah);
  if (std::abs(szr) > real(1.e-10)) {
    if (cdsa / szr >= real(1)) {
      bbb = pi / real(2.);
    } else if (cdsa / szr <= real(-1)) {
      bbb = -pi / real(2.);
    } else {
      bbb = libm::asin(cdsa / szr);
      if (libm::sin(deltar) < (libm::cos(zr) * libm::sin(xlat_r))) bbb = pi - bbb;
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
            const real rd = bep::shade_wall(z[iz], z[iz + 1], z[jz + 1], phix, aae, ws[id]);
            rsw[2 * id][iz] = rsw[2 * id][iz] + swddir * rd * ss[jz + 1] / pb[iz + 1];
          }
          if (w_ok) {
            const real rd = bep::shade_wall(z[iz], z[iz + 1], z[jz + 1], phix, aaw, ws[id]);
            rsw[2 * id + 1][iz] = rsw[2 * id + 1][iz] + swddir * rd * ss[jz + 1] / pb[iz + 1];
          }
        }
      }
    }
    if (e_ok) {
      const real wsd = std::abs(ws[id] / libm::sin(aae));
      for (int jz = 0; jz < nzu; ++jz) {
        const real rd = c_max(wsd - z[jz + 1] * libm::tan(phix), real(0.));
        rsg[id] = rsg[id] + swddir * rd * ss[jz + 1] / wsd;
      }
    } else {
      rsg[id] = swddir;
    }
  }
}

// ---- long_rad (3394-3545) with windows, for street direction id ----
CPPWRF_HD inline bool long_rad(const bep::BepClass& c, int nzu, int id, real emw, real emg, real emwin, real pwin,
                               const real twlev[][kNz], const real* tg_av, const real tw[][kNz], real* rlg,
                               real rlw[][kNz], real rl) {
  constexpr real sigma = C::sigma;
  constexpr int kNp = 2 * kNz + 1;
  const real* pb = c.pb;
  real aaa[kNp][kNp];
  real bbb[kNp];
  const int n2 = 2 * nzu;
  const real em = real(1.) - emw * (real(1.) - pwin) - emwin * pwin;
  const real ew = emw * (real(1.) - pwin), ewin = emwin * pwin;
  const real tg4 = powi(tg_av[id], 4);
  for (int i = 0; i < nzu; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    for (int j = nzu; j < n2; ++j) aaa[i][j] = -em * c.fww[id][j - nzu][i] * pb[j - nzu + 1];
    aaa[i][n2] = -(real(1.) - emg) * c.fgw[id][i];
    bbb[i] = c.fsw[id][i] * rl + emg * c.fgw[id][i] * sigma * tg4;
    for (int j = 0; j < nzu; ++j)
      bbb[i] = bbb[i] + pb[j + 1] * sigma * c.fww[id][j][i] *
                            (ew * powi(tw[2 * id + 1][j], 4) + ewin * powi(twlev[2 * id + 1][j], 4)) +
               c.fww[id][j][i] * rl * (real(1.) - pb[j + 1]);
  }
  for (int i = nzu; i < n2; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = -em * c.fww[id][j][i - nzu] * pb[j + 1];
    for (int j = nzu; j < n2; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    aaa[i][n2] = -(real(1.) - emg) * c.fgw[id][i - nzu];
    bbb[i] = c.fsw[id][i - nzu] * rl + emg * c.fgw[id][i - nzu] * sigma * tg4;
    for (int j = 0; j < nzu; ++j)
      bbb[i] = bbb[i] + pb[j + 1] * sigma * c.fww[id][j][i - nzu] *
                            (ew * powi(tw[2 * id][j], 4) + ewin * powi(twlev[2 * id][j], 4)) +
               c.fww[id][j][i - nzu] * rl * (real(1.) - pb[j + 1]);
  }
  for (int j = 0; j < nzu; ++j) aaa[n2][j] = -em * c.fwg[id][j] * pb[j + 1];
  for (int j = nzu; j < n2; ++j) aaa[n2][j] = -em * c.fwg[id][j - nzu] * pb[j - nzu + 1];
  aaa[n2][n2] = real(1.);
  bbb[n2] = c.fsg[id] * rl;
  for (int i = 0; i < nzu; ++i)
    bbb[n2] = bbb[n2] + sigma * c.fwg[id][i] * pb[i + 1] *
                            (ew * (powi(tw[2 * id][i], 4) + powi(tw[2 * id + 1][i], 4)) +
                             ewin * (powi(twlev[2 * id][i], 4) + powi(twlev[2 * id + 1][i], 4))) +
              real(2.) * c.fwg[id][i] * (real(1.) - pb[i + 1]) * rl;
  if (!bep::gaussj(aaa, n2 + 1, bbb)) return false;
  for (int i = 0; i < nzu; ++i) rlw[2 * id][i] = bbb[i];
  for (int i = nzu; i < n2; ++i) rlw[2 * id + 1][i - nzu] = bbb[i];
  rlg[id] = bbb[n2];
  return true;
}

// ---- short_rad_dd (3551-3663) for street direction id: the diffuse radiation rsdif from the sky ----
CPPWRF_HD inline bool short_rad_dd(const bep::BepClass& c, int nzu, int id, real albw, real albg, real rsdif,
                                   real* rsg, real rsw[][kNz]) {
  constexpr int kNp = 2 * kNz + 1;
  const real* pb = c.pb;
  real aaa[kNp][kNp];
  real bbb[kNp];
  const int n2 = 2 * nzu;
  for (int i = 0; i < nzu; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    for (int j = nzu; j < n2; ++j) aaa[i][j] = -albw * c.fww[id][j - nzu][i] * pb[j - nzu + 1];
    aaa[i][n2] = -albg * c.fgw[id][i];
    bbb[i] = rsw[2 * id][i] + c.fsw[id][i] * rsdif;
  }
  for (int i = nzu; i < n2; ++i) {
    for (int j = 0; j < nzu; ++j) aaa[i][j] = -albw * c.fww[id][j][i - nzu] * pb[j + 1];
    for (int j = nzu; j < n2; ++j) aaa[i][j] = real(0.);
    aaa[i][i] = real(1.);
    aaa[i][n2] = -albg * c.fgw[id][i - nzu];
    bbb[i] = rsw[2 * id + 1][i - nzu] + c.fsw[id][i - nzu] * rsdif;
  }
  for (int j = 0; j < nzu; ++j) aaa[n2][j] = -albw * c.fwg[id][j] * pb[j + 1];
  for (int j = nzu; j < n2; ++j) aaa[n2][j] = -albw * c.fwg[id][j - nzu] * pb[j - nzu + 1];
  aaa[n2][n2] = real(1.);
  bbb[n2] = rsg[id] + c.fsg[id] * rsdif;
  if (!bep::gaussj(aaa, n2 + 1, bbb)) return false;
  for (int i = 0; i < nzu; ++i) rsw[2 * id][i] = bbb[i];
  for (int i = nzu; i < n2; ++i) rsw[2 * id + 1][i - nzu] = bbb[i];
  rsg[id] = bbb[n2];
  return true;
}

// ---- upward_rad (5218-5354). Returns false where WRF stops (a roof below 100 K) ----
CPPWRF_HD inline bool upward_rad(const BemClass& k, const real* tg_av, const real* rlg, const real* rsg,
                                 const real* sfg, const real* lfg, const real tw[][kNz], const real rlw[][kNz],
                                 const real rsw[][kNz], const real sfw[][kNz], const real tr_av[][kNz],
                                 const real twlev[][kNz], const real sfwind[][kNz], real rld, real rs, const real sfr[][kNz],
                                 const real sfrv[][kNz], const real lfr[][kNz], const real lfrv[][kNz],
                                 const real tpvlev[][kNz], real& rs_abs, real& rl_up, real& emiss, real& grdflx_urb) {
  const bep::BepClass& c = k.c;
  constexpr real sigma = C::sigma, dz_u = C::dz_u;
  const int ndu = c.nd, nzu = c.nzu;
  const real emg = c.emg, emw = c.emw, emr = c.emr, albg = c.albg, albw = c.albw, albr = c.albr;
  const real emwind = k.p.emwin, albwind = k.p.albwin, pwin = k.p.pwin, gr = k.gr_frac_roof, pv = k.pv_frac_roof;
  bool wrong = false;
  for (int iz = 0; iz <= nzu; ++iz)
    for (int id = 0; id < ndu; ++id)
      if (tr_av[id][iz] < real(100.)) wrong = true;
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
    const real tg4 = libm::pow(tg_av[id], real(4.));
    rl_emit = rl_emit - (emg * sigma * (tg4) + (real(1) - emg) * rlg[id]) * ws / (ws + bs) / rndu;
    rl_inc = rl_inc + rlg[id] * ws / (ws + bs) / rndu;
    rs_abs = rs_abs + (real(1.) - albg) * rsg[id] * ws / (ws + bs) / rndu;
    real gfl = (real(1.) - albg) * rsg[id] + emg * rlg[id] - emg * sigma * (tg4) + sfg[id] + lfg[id];
    grdflx_urb = grdflx_urb - gfl * ws / (ws + bs) / rndu;
    for (int iz = 1; iz < nzu; ++iz) {  // roofs: WRF's iz = 2 .. nzu
      const real tr4 = bep::loop_pow(tr_av[id][iz], real(4.), iz - 1, nzu - 1);
      const real tpv4 = powi(tpvlev[id][iz], 4);
      rl_emit = rl_emit - (emr * sigma * (real(1.) - pv) * tr4 + real(0.79) * sigma * pv * tpv4 +
                           (real(1) - emr) * rld * (real(1.) - pv) + (real(1) - real(0.79)) * pv * rld) *
                              c.ss[iz] * bs / (ws + bs) / rndu;
      rl_inc = rl_inc + rld * c.ss[iz] * bs / (ws + bs) / rndu;
      rs_abs = rs_abs + ((real(1.) - albr) * rs * (real(1.) - pv) + (real(1.) - real(0.11)) * rs * pv) * c.ss[iz] * bs /
                            (ws + bs) / rndu;
      gfl = (real(1.) - albr) * rs * (real(1) - pv) + emr * rld * (real(1) - pv) + pv * emr * sigma * tpv4 -
            emr * sigma * (tr4) + (real(1) - gr) * sfr[id][iz] + (sfrv[id][iz] + lfrv[id][iz]) * gr +
            (real(1.) - gr) * lfr[id][iz];
      grdflx_urb = grdflx_urb - gfl * c.ss[iz] * bs / (ws + bs) / rndu;
    }
    for (int iz = 0; iz < nzu; ++iz) {  // walls: WRF's iz = 1 .. nzu
      const real tw1 = bep::loop_pow(tw[2 * id][iz], real(4.), iz, nzu);
      const real tw2 = bep::loop_pow(tw[2 * id + 1][iz], real(4.), iz, nzu);
      const real tl1 = bep::loop_pow(twlev[2 * id][iz], real(4.), iz, nzu);
      const real tl2 = bep::loop_pow(twlev[2 * id + 1][iz], real(4.), iz, nzu);
      const real rlw2 = rlw[2 * id][iz] + rlw[2 * id + 1][iz];
      const real rsw2 = rsw[2 * id][iz] + rsw[2 * id + 1][iz];
      rl_emit = rl_emit - (emw * (real(1.) - pwin) * sigma * (tw1 + tw2) + (emwind * pwin * sigma * (tl1 + tl2)) +
                           ((real(1.) - emw) * (real(1.) - pwin) + pwin * (real(1.) - emwind)) * (rlw2)) *
                              dz_u * c.pb[iz + 1] / (ws + bs) / rndu;
      rl_inc = rl_inc + ((rlw2)) * dz_u * c.pb[iz + 1] / (ws + bs) / rndu;
      rs_abs = rs_abs + (((real(1.) - albw) * (real(1.) - pwin) + (real(1.) - albwind) * pwin) * (rsw2)) * dz_u *
                            c.pb[iz + 1] / (ws + bs) / rndu;
      gfl = (real(1.) - albw) * (rsw2) + emw * (rlw2) - emw * sigma * (tw1 + tw2) +
            (sfw[2 * id][iz] + sfw[2 * id + 1][iz]);
      const real gflwin = (real(1.) - albwind) * (rsw2) + emwind * (rlw2) - emwind * sigma * (tl1 + tl2) +
                          (sfwind[2 * id][iz] + sfwind[2 * id + 1][iz]);
      grdflx_urb = grdflx_urb - (gfl * (real(1.) - pwin) + pwin * gflwin) * dz_u * c.pb[iz + 1] / (ws + bs) / rndu;
    }
  }
  emiss = (emg + emw + emr) / real(3.);
  rl_up = (rl_inc + rl_emit) - rld;
  return true;
}

// ---- soil_temp (3964-4049) with the latent heat flux lf (the road): nz layers of size dz ----
CPPWRF_HD inline void soil_temp(int nz, const real* dz, real* temp, real& pt, real ala, real cs, real rs, real rl,
                                real press, real dt, real em, real alb, real sf, real lf) {
  constexpr real sigma = C::sigma;
  real a[kNg][3], c[kNg], cddz[kNg + 2];
  const real tsig = temp[nz - 1];
  const real alpha = (real(1.) - alb) * rs + em * rl - em * sigma * (powi(tsig, 4)) + sf + lf;
  cddz[0] = ala / dz[0];
  for (int iz = 1; iz < nz; ++iz) cddz[iz] = real(2.) * ala / (dz[iz] + dz[iz - 1]);
  a[0][0] = real(0.);
  a[0][1] = real(1.);
  a[0][2] = real(0.);
  c[0] = temp[0];
  for (int iz = 1; iz < nz - 1; ++iz) {
    a[iz][0] = -cddz[iz] * dt / dz[iz];
    a[iz][1] = real(1.) + dt * (cddz[iz] + cddz[iz + 1]) / dz[iz];
    a[iz][2] = -cddz[iz + 1] * dt / dz[iz];
    c[iz] = temp[iz];
  }
  a[nz - 1][0] = -dt * cddz[nz - 1] / dz[nz - 1];
  a[nz - 1][1] = real(1.) + dt * cddz[nz - 1] / dz[nz - 1];
  a[nz - 1][2] = real(0.);
  c[nz - 1] = temp[nz - 1] + dt * alpha / cs / dz[nz - 1];
  bep::invert(nz, a, c, temp);
  pt = temp[nz - 1] * libm::pow(press / real(1.e+5), -C::rcp_u);
}

// ---- flux_wall (4108-4199) with windows ----
CPPWRF_HD inline void flux_wall(real ua, real va, real pt, real da, real ptw, real ptwin, real& uva, real& vva,
                                real& uvb, real& vvb, real& sfw, real& sfwin, real& evb, real drst, real dt,
                                real cdrag) {
  constexpr real cp_u = C::cp_u;
  const real vett = libm::pow(ua * ua + va * va, real(.5));
  const real cd = libm::cos(drst), sd = libm::sin(drst);
  const real u_ort = std::abs((cd * ua - sd * va));
  uva = -(cdrag * u_ort / real(2.) * cd * cd);
  vva = -(cdrag * u_ort / real(2.) * sd * sd);
  uvb = cdrag * u_ort / real(2.) * sd * cd * va;
  vvb = cdrag * u_ort / real(2.) * sd * cd * ua;
  real hc;
  if (vett < real(4.88)) {
    hc = real(5.678) * (real(1.09) + real(0.23) * (vett / real(0.3048)));
  } else {
    hc = real(5.678) * real(0.53) * (libm::pow(vett / real(0.3048), real(0.78)));
  }
  if (hc > da * cp_u / dt) hc = da * cp_u / dt;
  real hcwin;
  if (vett < real(4.88)) {
    hcwin = real(5.678) * (real(0.99) + real(0.21) * (vett / real(0.3048)));
  } else {
    hcwin = real(5.678) * real(0.50) * (libm::pow(vett / real(0.3048), real(0.78)));
  }
  if (hcwin > da * cp_u / dt) hcwin = da * cp_u / dt;
  sfw = hc * (pt - ptw);
  sfwin = hcwin * (pt - ptwin);
  evb = cdrag * (libm::pow(std::abs(u_ort), real(3.))) / real(2.);
}

// ---- flux_flat (4596-4716) with the moisture flux ----
CPPWRF_HD inline void flux_flat(real dz, real z0, real ua, real va, real pt, real pt0, real ptg, real qv, real& uhb,
                                real& vhb, real& sf, real& lf, real& ehb, real da, real pr) {
  constexpr real b = real(9.4), cm = real(7.4), ch = real(5.3), rr = real(0.74);
  constexpr real vk = C::vk, g_u = C::g_u, cp_u = C::cp_u, latent = C::latent;
  real utot = libm::pow(ua * ua + va * va, real(.5));
  const real zz = dz / real(2.);
  utot = c_max(utot, real(0.01));
  const real ric = real(2.) * g_u * zz * (pt - ptg) / ((pt + ptg) * (utot * utot));
  const real aa = vk / libm::log(zz / z0);
  const real tmp = ptg * libm::pow(pr / (real(1.e+5)), C::rcp_u) - real(273.15);
  const real es = real(6.11) * (libm::pow(real(10), tmp * real(7.5) / (real(237.7) + tmp)));
  const real qvsg = real(0.62197) * es / (real(0.01) * pr - real(0.378) * es);
  real fm, fh;
  if (ric > real(0.)) {
    const real t = real(1.) + real(0.5) * b * ric;
    fm = real(1.) / (t * t);
    fh = fm;
  } else {
    real c = b * cm * aa * aa * libm::pow(zz / z0, real(.5));
    fm = real(1.) - b * ric / (real(1.) + c * libm::pow(-ric, real(.5)));
    c = c * ch / cm;
    fh = real(1.) - b * ric / (real(1.) + c * libm::pow(-ric, real(.5)));
  }
  const real resg = rr / (aa * aa * utot * fh);
  const real fbuw = -(aa * aa * utot * utot * fm);
  const real fbpt = -(aa * aa * utot * (pt - ptg) * fh / rr);
  const real fbqq = -(qv - qvsg) / (resg);
  const real ustar = libm::pow(-fbuw, real(.5));
  const real tstar = -fbpt / ustar;
  const real qstar = -fbqq / ustar;
  const real buu = -(g_u / pt0 * ustar * tstar);
  uhb = -(ustar * ustar * ua / utot);
  vhb = -(ustar * ustar * va / utot);
  sf = ustar * tstar * da * cp_u;
  lf = ustar * qstar * da * latent;
  ehb = buu;
}

// ---- urban_meso (2897-3115) with the moisture and air-conditioning terms ----
CPPWRF_HD inline void urban_meso(const bep::BepClass& c, int nz, const real* z, const real* dz, const real uva[][kNz],
                                 const real vva[][kNz], const real uvb[][kNz], const real vvb[][kNz],
                                 const real tva[][kNz], const real tvb[][kNz], const real evb[][kNz],
                                 const real uhb[][kNz], const real vhb[][kNz], const real thb[][kNz],
                                 const real ehb[][kNz], const real qhb[][kNz], const real qvb[][kNz],
                                 const real tvb_ac[][kNz], BemOut& o, real* b_ac) {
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
    b_ac[iz] = real(0.);
    o.b_q[iz] = real(0.);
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
    o.b_q[0] = o.b_q[0] + qhb[id][0] * fact;
    for (int iz = 0; iz < nz; ++iz) {
      real st = real(0.), su = real(0.), sv = real(0.), se = real(0.), sq = real(0.);
      for (int iu = 1; iu < nzu; ++iu) {
        if (z[iz] <= z_u[iu] && z[iz + 1] > z_u[iu]) {
          st = st + ss[iu] * thb[id][iu];
          su = su + ss[iu] * uhb[id][iu];
          sv = sv + ss[iu] * vhb[id][iu];
          se = se + ss[iu] * ehb[id][iu] * (z_u[iu + 1] - z_u[iu]);
          sq = sq + ss[iu] * qhb[id][iu];
        }
      }
      fact = bs / (ws + bs) / o.vl[iz] / dz[iz] / rnd;
      o.b_t[iz] = o.b_t[iz] + st * fact;
      o.b_u[iz] = o.b_u[iz] + su * fact;
      o.b_v[iz] = o.b_v[iz] + sv * fact;
      o.b_e[iz] = o.b_e[iz] + se * fact;
      o.b_q[iz] = o.b_q[iz] + sq * fact;
    }
  }
  for (int iz = 0; iz < nz; ++iz) {
    for (int id = 0; id < nd; ++id) {
      const real ws = c.ws[id], bs = c.bs[id];
      real vtb = real(0.), vtb_ac = real(0.), vta = real(0.), vua = real(0.), vub = real(0.), vva2 = real(0.),
           vvb2 = real(0.), veb = real(0.), vqb = real(0.);
      for (int iu = 0; iu < nzu; ++iu) {
        const real dzz = c_max(c_min(z_u[iu + 1], z[iz + 1]) - c_max(z_u[iu], z[iz]), real(0.));
        const real fact = dzz / (ws + bs);
        vtb = vtb + pb[iu + 1] * (tvb[2 * id][iu] + tvb[2 * id + 1][iu]) * fact;
        vtb_ac = vtb_ac + pb[iu + 1] * (tvb_ac[2 * id][iu] + tvb_ac[2 * id + 1][iu]) * fact;
        vta = vta + pb[iu + 1] * (tva[2 * id][iu] + tva[2 * id + 1][iu]) * fact;
        vua = vua + pb[iu + 1] * (uva[2 * id][iu] + uva[2 * id + 1][iu]) * fact;
        vva2 = vva2 + pb[iu + 1] * (vva[2 * id][iu] + vva[2 * id + 1][iu]) * fact;
        vub = vub + pb[iu + 1] * (uvb[2 * id][iu] + uvb[2 * id + 1][iu]) * fact;
        vvb2 = vvb2 + pb[iu + 1] * (vvb[2 * id][iu] + vvb[2 * id + 1][iu]) * fact;
        veb = veb + pb[iu + 1] * (evb[2 * id][iu] + evb[2 * id + 1][iu]) * fact;
        vqb = vqb + pb[iu + 1] * (qvb[2 * id][iu] + qvb[2 * id + 1][iu]) * fact;
      }
      const real fact = real(1.) / o.vl[iz] / dz[iz] / rnd;
      o.b_t[iz] = o.b_t[iz] + vtb * fact;
      b_ac[iz] = b_ac[iz] + vtb_ac * fact;
      o.a_t[iz] = o.a_t[iz] + vta * fact;
      o.a_u[iz] = o.a_u[iz] + vua * fact;
      o.a_v[iz] = o.a_v[iz] + vva2 * fact;
      o.b_u[iz] = o.b_u[iz] + vub * fact;
      o.b_v[iz] = o.b_v[iz] + vvb2 * fact;
      o.b_e[iz] = o.b_e[iz] + veb * fact;
      o.b_q[iz] = o.b_q[iz] + vqb * fact;
    }
  }
}

// ---- BEP_BEM's point work: BEP1D (1167-1870) at one urban point and the diagnostics of BEP_BEM (1063-1100).
// z: the cell interfaces (0 .. nz) above the ground; ua .. qv the mesoscale values (pt0 = 300); zr the zenith angle,
// deltar the declination, ah the hour angle; rs / rld the shortwave / longwave down, swddir / swddif the direct /
// diffuse shortwave, rainbl the rain of the step (mm), xlat the latitude, frc FRC_URB2D. Returns 0, or the code of
// WRF's stop (gaussj / gaussjbem: singular matrix; upward_rad: a roof layer below 100 K).
template <class S>
CPPWRF_HD inline int bep_bem1d(const BemClass& k, int nz, const real* z, real dt, const real* ua, const real* va,
                               const real* pt, const real* da, const real* pr, const real* qv, real zr, real deltar,
                               real ah, real rs, real rld, real xlat, real swddir, real swddif, real rainbl, real frc,
                               const S& s, BemOut& o) {
  const bep::BepClass& c = k.c;
  constexpr real cp_u = C::cp_u, p0 = C::p0, rcp_u = C::rcp_u, latent = C::latent, sigma = C::sigma,
                 dz_u = C::dz_u;
  const int ndu = c.nd, nzu = c.nzu;
  const real gr = k.gr_frac_roof, pv = k.pv_frac_roof, pwin = k.p.pwin;
  real nhourday = ah / C::pi * real(180.) / real(15.) + real(12.);
  if (nhourday >= real(24)) nhourday = nhourday - real(24);
  if (nhourday < real(0)) nhourday = nhourday + real(24);
  real dz[kMaxLev];
  for (int iz = 0; iz < nz; ++iz) dz[iz] = z[iz + 1] - z[iz];
  real pt0[kMaxLev];
  for (int iz = 0; iz < nz; ++iz) pt0[iz] = real(300.);
  real ua_u[kNz], va_u[kNz], pt_u[kNz], da_u[kNz], pt0_u[kNz], pr_u[kNz], qv_u[kNz];
  bep::interpol(nz, z, nzu, c.z_u, ua, ua_u);
  bep::interpol(nz, z, nzu, c.z_u, va, va_u);
  bep::interpol(nz, z, nzu, c.z_u, pt, pt_u);
  bep::interpol(nz, z, nzu, c.z_u, pt0, pt0_u);
  bep::interpol(nz, z, nzu, c.z_u, pr, pr_u);
  bep::interpol(nz, z, nzu, c.z_u, da, da_u);
  bep::interpol(nz, z, nzu, c.z_u, qv, qv_u);

  // the averaged wall / window temperatures and fluxes
  real tw_av[2 * kNdm][kNz], twlev_av[2 * kNdm][kNz], sfw_av[2 * kNdm][kNz], sfwind_av[2 * kNdm][kNz];
  averaging_temp(s, c.ss, c.pb, tw_av, twlev_av, sfw_av, sfwind_av);
  // the green-roof state (gr_flag = 0: zero) and the roof state of BEP_BEM's 1D copies
  real sfr[kNdm][kNz], lfr[kNdm][kNz], dgr[kNdm][kNz], tpvlev[kNdm][kNz], sfrv[kNdm][kNz], lfrv[kNdm][kNz];
  for (int id = 0; id < kNdm; ++id)
    for (int iz = 0; iz < kNz; ++iz) {
      sfr[id][iz] = s.sfr_(id, iz);
      lfr[id][iz] = s.lfr_(id, iz);
      dgr[id][iz] = s.dgr_(id, iz);
      tpvlev[id][iz] = s.tpv(id, iz);
      sfrv[id][iz] = real(0.);
      lfrv[id][iz] = real(0.);
    }
  real tg_av[kNdm], tr_av[kNdm][kNz];
  for (int id = 0; id < ndu; ++id) {
    tg_av[id] = s.tg(id, kNg - 1);
    for (int iz = 0; iz < kNz; ++iz) {
      // ((1-gr_frac_roof)*tr**4. + gr_frac_roof*trv**4.)**(1./4.), trv = 0 (gr_flag = 0)
      const real a4 = bep::loop_pow(s.tr(id, iz, kNwr - 1), real(4.), iz, kNz);
      const real b4 = bep::loop_pow(real(0.), real(4.), iz, kNz);
      tr_av[id][iz] = bep::loop_pow((real(1) - gr) * a4 + gr * b4, real(1.) / real(4.), iz, kNz);
    }
  }

  // modif_rad
  real rsg[kNdm], rsw[2 * kNdm][kNz], rlg[kNdm], rlw[2 * kNdm][kNz];
  shadow_mas(ndu, nzu, zr, deltar, ah, c.drst, c.ws, c.ss, c.pb, c.z_u, swddir, rsw, rsg, xlat);
  for (int id = 0; id < ndu; ++id) {
    if (!long_rad(c, nzu, id, c.emw, c.emg, k.p.emwin, pwin, twlev_av, tg_av, tw_av, rlg, rlw, rld))
      return kFatalBepGaussj;
    const real alb_av = pwin * k.p.albwin + (real(1.) - pwin) * c.albw;
    if (!short_rad_dd(c, nzu, id, alb_av, c.albg, swddif, rsg, rsw)) return kFatalBepGaussj;
  }

  // upward_rad
  real sfg[kNdm], lfg[kNdm], dg[kNdm];
  for (int id = 0; id < kNdm; ++id) {
    sfg[id] = s.sfg_(id);
    lfg[id] = s.lfg_(id);
    dg[id] = s.dg_(id);
  }
  if (!upward_rad(k, tg_av, rlg, rsg, sfg, lfg, tw_av, rlw, rsw, sfw_av, tr_av, twlev_av, sfwind_av, rld, rs, sfr,
                  sfrv, lfr, lfrv, tpvlev, o.rs_abs, o.rl_up, o.emiss, o.grdflx_urb))
    return kFatalBemTemperature;

  // the water depths of the road and the roofs
  for (int id = 0; id < ndu; ++id) {
    if (dg[id] <= C::dgmax) dg[id] = dg[id] + (rainbl + (lfg[id] * dt) / latent);
    if (dg[id] < real(0)) dg[id] = real(0);
    if (dg[id] > C::dgmax) dg[id] = C::dgmax;
    for (int iz = 1; iz < kNz; ++iz) {
      if (dgr[id][iz] <= C::drmax) dgr[id][iz] = dgr[id][iz] + (rainbl + (lfr[id][iz] * dt) / latent);
      if (dgr[id][iz] < real(0)) dgr[id][iz] = real(0);
      if (dgr[id][iz] > C::drmax) dgr[id][iz] = C::drmax;
    }
  }

  // surf_temp: the road
  const bep::Layers lay;
  real ptg[kNdm];
  for (int id = 0; id < ndu; ++id) {
    real tg_tmp[kNg];
    for (int ig = 0; ig < kNg; ++ig) tg_tmp[ig] = s.tg(id, ig);
    soil_temp(kNg, lay.g, tg_tmp, ptg[id], c.alag, c.csg, rsg[id], rlg[id], pr_u[0], dt, c.emg, c.albg, sfg[id],
              lfg[id]);
    for (int ig = 0; ig < kNg; ++ig) s.tg(id, ig) = tg_tmp[ig];
  }

  // the outdoor temperature
  real tmp_u[kNz];
  for (int iz = 0; iz < nzu; ++iz) tmp_u[iz] = pt_u[iz] * vm::pow(pr_u[iz] / p0, (rcp_u), iz, nzu);

  // the building types and their roofs
  Buildings b;
  buildings_of(c.ss, b);
  real sfrb[kNdm][kNbui], sfrbpv[kNdm][kNbui], lfrb[kNdm][kNbui], gfrb[kNdm][kNbui], sfr_avb[kNdm][kNbui],
      tr_avb[kNdm][kNbui], tpvlevb[kNdm][kNbui], trb[kNdm][kNwr][kNbui];
  for (int id = 0; id < kNdm; ++id)
    for (int ib = 0; ib < kNbui; ++ib) {
      sfrb[id][ib] = real(0.);
      sfrbpv[id][ib] = real(0.);
      lfrb[id][ib] = real(0.);
      gfrb[id][ib] = real(0.);
      sfr_avb[id][ib] = real(0.);
      tr_avb[id][ib] = real(0.);
      tpvlevb[id][ib] = real(0.);
      for (int il = 0; il < kNwr; ++il) trb[id][il][ib] = real(0.);
    }
  {
    int ib = 0;
    for (int iz = 0; iz < kNz; ++iz) {
      if (c.ss[iz] > real(0)) {
        for (int id = 0; id < kNdm; ++id) {
          tr_avb[id][ib] = tr_av[id][iz];
          tpvlevb[id][ib] = tpvlev[id][iz];
          sfrb[id][ib] = sfr[id][iz];
          lfrb[id][ib] = lfr[id][iz];
          sfr_avb[id][ib] = (real(1) - gr) * sfr[id][iz] + gr * (sfrv[id][iz]);
          for (int il = 0; il < kNwr; ++il) trb[id][il][ib] = s.tr(id, iz, il);
        }
        ++ib;
      }
    }
  }

  // BEM per building type
  real sflev[kNz][kNz], lflev[kNz][kNz], consumlev[kNz][kNz], sfvlev[kNz][kNz], lfvlev[kNz][kNz];  // [ibui][iz]
  real sflev1d[kNz], lflev1d[kNz], consumlev1d[kNz], sfvlev1d[kNz], lfvlev1d[kNz];
  for (int iz = 0; iz < kNz; ++iz) {
    sflev1d[iz] = real(0.);
    lflev1d[iz] = real(0.);
    consumlev1d[iz] = real(0.);
    sfvlev1d[iz] = real(0.);
    lfvlev1d[iz] = real(0.);
  }
  real tmp_u_full[kNz];
  for (int iz = 0; iz < kNz; ++iz) tmp_u_full[iz] = iz < nzu ? tmp_u[iz] : real(0.);
  for (int ib = 0; ib < b.nbui; ++ib) {
    real qlevb1d[kNz], tlevb1d[kNz];
    for (int iz = 0; iz < kNz; ++iz) {
      qlevb1d[iz] = s.qlev_(iz, ib);
      tlevb1d[iz] = s.tlev_(iz, ib);
    }
    real trb1d[kNwr], tglevb1d[kNgb], tflevb1d[kNf][kNz - 1];
    real sfwinb1d[2 * kNdm][kNz], twb1d[2 * kNdm][kNwr][kNz], sfwb1d[2 * kNdm][kNz], twlevb1d[2 * kNdm][kNz];
    for (int id = 0; id < kNdm; ++id) {  // trb1D, tglevb1D, tflevb1D: the last direction's
      for (int il = 0; il < kNwr; ++il) trb1d[il] = trb[id][il][ib];
      for (int il = 0; il < kNgb; ++il) tglevb1d[il] = s.tglev_(id, il, ib);
      for (int il = 0; il < kNf; ++il)
        for (int iz = 0; iz < kNz - 1; ++iz) tflevb1d[il][iz] = s.tflev_(id, il, iz, ib);
      for (int iz = 0; iz < kNz; ++iz)
        for (int w = 2 * id; w <= 2 * id + 1; ++w) sfwinb1d[w][iz] = s.sfwin(w, iz, ib);
      for (int iz = 0; iz < kNz; ++iz) {
        for (int w = 2 * id; w <= 2 * id + 1; ++w)
          for (int il = 0; il < kNwr; ++il) twb1d[w][il][iz] = s.tw(w, iz, il, ib);
        for (int w = 2 * id; w <= 2 * id + 1; ++w) {
          sfwb1d[w][iz] = s.sfw(w, iz, ib);
          twlevb1d[w][iz] = s.twlev(w, iz, ib);
        }
      }
    }
    real gfwb1d[2 * kNdm][kNz];
    real sfr_indoor = real(0.);
    if (!bem::bem(b.nlev[ib], nhourday, dt, dz_u, k.p, sfwb1d, gfwb1d, sfwinb1d, sfr_avb[0][ib], lfrb[0][ib],
                  gfrb[0][ib], latent, sigma, rsw, rlw, C::r, cp_u, da_u, tmp_u_full, qv_u, pr_u, rs, rld, tlevb1d,
                  qlevb1d, twb1d, twlevb1d, tflevb1d, tglevb1d, trb1d, sflev1d, lflev1d, consumlev1d, sfvlev1d,
                  lfvlev1d, tr_avb[0][ib], sfr_indoor))
      return kFatalBemGaussj;
    // "Temporal modifications": the second direction's roof takes the first one's
    tpvlevb[1][ib] = tpvlevb[0][ib];
    sfrb[1][ib] = sfrb[0][ib];
    lfrb[1][ib] = lfrb[0][ib];
    sfrbpv[1][ib] = sfrbpv[0][ib];
    gfrb[1][ib] = gfrb[0][ib];
    for (int iz = 0; iz < kNz; ++iz) {
      s.qlev_(iz, ib) = qlevb1d[iz];
      s.tlev_(iz, ib) = tlevb1d[iz];
      sflev[ib][iz] = sflev1d[iz];
      lflev[ib][iz] = lflev1d[iz];
      consumlev[ib][iz] = consumlev1d[iz];
      sfvlev[ib][iz] = sfvlev1d[iz];
      lfvlev[ib][iz] = lfvlev1d[iz];
    }
    for (int id = 0; id < kNdm; ++id) {
      for (int il = 0; il < kNwr; ++il) trb[id][il][ib] = trb1d[il];
      for (int il = 0; il < kNgb; ++il) s.tglev_(id, il, ib) = tglevb1d[il];
      for (int il = 0; il < kNf; ++il)
        for (int iz = 0; iz < kNz - 1; ++iz) s.tflev_(id, il, iz, ib) = tflevb1d[il][iz];
      for (int iz = 0; iz < kNz; ++iz)
        for (int w = 2 * id; w <= 2 * id + 1; ++w) {
          for (int il = 0; il < kNwr; ++il) s.tw(w, iz, il, ib) = twb1d[w][il][iz];
          s.twlev(w, iz, ib) = twlevb1d[w][iz];
        }
    }
  }

  // the roofs back on the urban levels
  real ptr[kNdm][kNz], sfrpv[kNdm][kNz];
  for (int id = 0; id < kNdm; ++id)
    for (int iz = 0; iz < kNz; ++iz) {
      ptr[id][iz] = real(0.);
      sfrpv[id][iz] = real(0.);
    }
  {
    int ib = 0;
    for (int iz = 0; iz < nzu; ++iz) {
      if (c.ss[iz] > real(0)) {
        for (int id = 0; id < kNdm; ++id) {
          tpvlev[id][iz] = tpvlevb[id][ib];
          sfr[id][iz] = sfrb[id][ib];
          sfrpv[id][iz] = -sfrbpv[id][ib];
          lfr[id][iz] = lfrb[id][ib];
          for (int il = 0; il < kNwr; ++il) s.tr(id, iz, il) = trb[id][il][ib];
          ptr[id][iz] = s.tr(id, iz, kNwr - 1) * libm::pow(pr_u[iz] / p0, -rcp_u);
        }
        ++ib;
      }
    }
  }
  // the potential temperatures of the walls and windows
  real ptw[2 * kNdm][kNz][kNbui], ptwin[2 * kNdm][kNz][kNbui];
  for (int id = 0; id < kNdm; ++id)
    for (int iz = 0; iz < nzu; ++iz)
      for (int ib = 0; ib < b.nbui; ++ib) {
        const real f = libm::pow(pr_u[iz] / p0, -rcp_u);
        for (int w = 2 * id; w <= 2 * id + 1; ++w) {
          ptw[w][iz][ib] = s.tw(w, iz, kNwr - 1, ib) * f;
          ptwin[w][iz][ib] = s.twlev(w, iz, ib) * f;
        }
      }
  // the drag coefficient of the buildings
  real cdrag[kNz];
  for (int iz = 0; iz < kNz; ++iz) {
    real alp = real(0.);
    for (int id = 0; id < ndu; ++id) alp = alp + c.bs[id] / (c.ws[id] + c.bs[id]) * c.pb[iz];
    alp = alp / real(ndu);
    if (alp < real(0.29)) {
      cdrag[iz] = real(3.32) * libm::pow(alp, real(0.47));
    } else {
      cdrag[iz] = real(1.85);
    }
  }

  // buildings
  real uva[2 * kNdm][kNz], vva[2 * kNdm][kNz], uvb[2 * kNdm][kNz], vvb[2 * kNdm][kNz], tva[2 * kNdm][kNz],
      tvb[2 * kNdm][kNz], evb[2 * kNdm][kNz], qvb[2 * kNdm][kNz], tvb_ac[2 * kNdm][kNz];
  real uhb_u[kNdm][kNz], vhb_u[kNdm][kNz], thb_u[kNdm][kNz], ehb_u[kNdm][kNz], qhb_u[kNdm][kNz];
  for (int w = 0; w < 2 * kNdm; ++w)
    for (int iz = 0; iz < kNz; ++iz) {
      uva[w][iz] = real(0.);
      uvb[w][iz] = real(0.);
      vva[w][iz] = real(0.);
      vvb[w][iz] = real(0.);
      tva[w][iz] = real(0.);
      tvb[w][iz] = real(0.);
      tvb_ac[w][iz] = real(0.);
      evb[w][iz] = real(0.);
      qvb[w][iz] = real(0.);
    }
  for (int id = 0; id < kNdm; ++id)
    for (int iz = 0; iz < kNz; ++iz) {
      uhb_u[id][iz] = real(0.);
      vhb_u[id][iz] = real(0.);
      thb_u[id][iz] = real(0.);
      ehb_u[id][iz] = real(0.);
      qhb_u[id][iz] = real(0.);
    }
  for (int id = 0; id < ndu; ++id) {
    real uhb, vhb, ehb;
    flux_flat(dz_u, c.z0[id][0], ua_u[0], va_u[0], pt_u[0], pt0_u[0], ptg[id], qv_u[0], uhb, vhb, sfg[id], lfg[id],
              ehb, da_u[0], pr_u[0]);
    if (dg[id] > real(0)) {
      const real wfg = dg[id] / C::dgmax;
      lfg[id] = -(da_u[0] * latent * (-(wfg * lfg[id]) / (da_u[0] * latent)));
    } else {
      qhb_u[id][0] = real(0.);
      lfg[id] = real(0.);
    }
    thb_u[id][0] = -(sfg[id]) / (da_u[0] * cp_u);
    vhb_u[id][0] = vhb;
    uhb_u[id][0] = uhb;
    ehb_u[id][0] = ehb;
    qhb_u[id][0] = -lfg[id] / (da_u[0] * latent);
    for (int iz = 1; iz < nzu; ++iz) {
      if (c.ss[iz] > real(0)) {
        flux_flat(dz_u, c.z0[id][iz], ua_u[iz], va_u[iz], pt_u[iz], pt0_u[iz], ptr[id][iz], qv_u[iz], uhb, vhb,
                  sfr[id][iz], lfr[id][iz], ehb, da_u[iz], pr_u[iz]);
        if (dgr[id][iz] > real(0)) {
          const real wfr = dgr[id][iz] / C::drmax;
          lfr[id][iz] = -(da_u[iz] * latent * (-(wfr * lfr[id][iz]) / (da_u[iz] * latent)));
        } else {
          lfr[id][iz] = real(0.);
        }
        sfr[id][iz] = sfr[id][iz] + pv * sfrpv[id][iz];
        thb_u[id][iz] = -sfr[id][iz] / (da_u[iz] * cp_u);
        vhb_u[id][iz] = vhb;
        uhb_u[id][iz] = uhb;
        ehb_u[id][iz] = ehb;
        qhb_u[id][iz] = -lfr[id][iz] / (da_u[iz] * latent);
        sfr[id][iz] = sfr[id][iz] - pv * sfrpv[id][iz];
      } else {
        uhb_u[id][iz] = real(0.0);
        vhb_u[id][iz] = real(0.0);
        thb_u[id][iz] = real(0.0);
        ehb_u[id][iz] = real(0.0);
        qhb_u[id][iz] = real(0.0);
      }
    }
    const real bsid = id == 0 ? k.p.bw : k.p.bl;  // bs_u(id, iurb)
    for (int ib = 0; ib < b.nbui; ++ib) {
      for (int iz = 0; iz < b.nlev[ib]; ++iz) {
        for (int w = 2 * id; w <= 2 * id + 1; ++w) {
          real uva_t, vva_t, uvb_t, vvb_t, evb_t;
          flux_wall(ua_u[iz], va_u[iz], pt_u[iz], da_u[iz], ptw[w][iz][ib], ptwin[w][iz][ib], uva_t, vva_t, uvb_t,
                    vvb_t, s.sfw(w, iz, ib), s.sfwin(w, iz, ib), evb_t, c.drst[id], dt, cdrag[iz]);
          if (c.pb[iz + 1] > real(0.)) {
            const real f = b.d_urb[ib] / c.pb[iz + 1];
            uva[w][iz] = uva[w][iz] + f * uva_t;
            vva[w][iz] = vva[w][iz] + f * vva_t;
            uvb[w][iz] = uvb[w][iz] + f * uvb_t;
            vvb[w][iz] = vvb[w][iz] + f * vvb_t;
            evb[w][iz] = evb[w][iz] + f * evb_t;
            tvb[w][iz] = tvb[w][iz] -
                         (f) * (s.sfw(w, iz, ib) * (real(1.) - pwin) + s.sfwin(w, iz, ib) * pwin) / da_u[iz] / cp_u -
                         real(0.25) * (f) * (sfvlev[ib][iz] - sflev[ib][iz]) / (dz_u * bsid) / da_u[iz] / cp_u;
            tvb_ac[w][iz] = tvb_ac[w][iz] - real(0.25) * (f) * (-sflev[ib][iz]) / (dz_u * bsid) / da_u[iz] / cp_u;
            qvb[w][iz] = qvb[w][iz] - real(0.25) * (f) * (lfvlev[ib][iz] - lflev[ib][iz]) / (dz_u * bsid) /
                                          da_u[iz] / latent;
          }
        }
      }
    }
  }

  // urban_meso and interp_length
  real b_ac[kMaxLev];
  urban_meso(c, nz, z, dz, uva, vva, uvb, vvb, tva, tvb, evb, uhb_u, vhb_u, thb_u, ehb_u, qhb_u, qvb, tvb_ac, o, b_ac);
  bep::interp_length(c, nz, z, o.dlg, o.dl_u);

  // the state back (the 1D copies of BEP_BEM)
  for (int id = 0; id < kNdm; ++id) {
    s.sfg_(id) = sfg[id];
    s.lfg_(id) = lfg[id];
    s.dg_(id) = dg[id];
    for (int iz = 0; iz < kNz; ++iz) {
      s.tpv(id, iz) = tpvlev[id][iz];
      s.sfr_(id, iz) = sfr[id][iz];
      s.dgr_(id, iz) = dgr[id][iz];
      s.lfr_(id, iz) = lfr[id][iz];
    }
  }
  // BEP_BEM's diagnostics of the air conditioning
  const real bs1 = k.p.bw, bs2 = k.p.bl, ws1 = c.ws[0], ws2 = c.nd > 1 ? c.ws[1] : real(0.);
  const real meso_urb = (real(1.) / real(4.)) * frc / ((bs1 + ws1) * bs2) + (real(1.) / real(4.)) * frc / ((bs2 + ws2) * bs1);
  const real meso_urb_ac = meso_urb * k.bldac_frc * k.cooled_frc;
  o.sf_ac = real(0.);
  o.lf_ac = real(0.);
  o.cm_ac = real(0.);
  o.ep_pv = real(0.);
  o.sfvent = real(0.);
  o.lfvent = real(0.);
  for (int ib = 0; ib < b.nbui; ++ib) {
    o.ep_pv = o.ep_pv + meso_urb_ac * b.d_urb[ib] * real(0.);  // eppvlev = 0 (no PV panels)
    for (int iz = 0; iz < b.nlev[ib]; ++iz) {
      o.sf_ac = o.sf_ac + meso_urb_ac * b.d_urb[ib] * sflev[ib][iz];
      o.lf_ac = o.lf_ac + meso_urb_ac * b.d_urb[ib] * lflev[ib][iz];
      o.cm_ac = o.cm_ac + meso_urb_ac * b.d_urb[ib] * consumlev[ib][iz];
      o.sfvent = o.sfvent + meso_urb_ac * b.d_urb[ib] * sfvlev[ib][iz];
      o.lfvent = o.lfvent + meso_urb_ac * b.d_urb[ib] * lfvlev[ib][iz];
    }
  }
  return 0;
}

// The class parameters of the nurbm classes of the table (host): bep::bep_classes and BEM's entries (init_para:
// albwindow's window albedo, emissivity 0.9; param's layers). Throws where WRF stops and for the options not ported
std::vector<BemClass> bem_classes(const urban::UrbanTables& t, const bep::BepTable& bt, int nurbm);

}  // namespace cppwrf::phys::bepbem
