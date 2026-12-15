// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#pragma once
// RRTMG_SWRAD (WRF module_ra_rrtmg_sw.F) for one column as independent stages on strided views
// (src/phys/ra_rrtmg_common/strided.hpp), as rrtmg_lw_stages.hpp for the longwave:
//   rrtmg_sw_prep     per column : RRTMG_SWRAD profiles, cloud properties, McICA subcolumns
//                                  (changeSeed = 1, maximum-random), inatm_sw, setcoef_sw, taumol_sw
//                                  (GPU batch: inatm_sw, setcoef_sw and taumol_sw left to the three stages below)
//   rrtmg_sw_setcoef_stage per layer: inatm_sw and setcoef_sw of one layer, laytrop counted
//   rrtmg_sw_solfr_stage   per column: taumol_sw_solfr (sfluxzen's zeros and band 26, the layer per band that writes)
//   rrtmg_sw_layer         per layer : taumol_sw of one layer
//   rrtmg_sw_gpoint   per g-point: spcvmc_sw for the g-point (cldprmc_sw of its subcolumn, delta
//                                  scaling, reftra_sw, vrtqdr_sw), its contributions to every level
//   rrtmg_sw_level    per level  : spcvmc_sw's flux sums over the g-points in WRF's order
//   rrtmg_sw_finish   per column : heating rates and the RRTMG_SWRAD outputs
// Night columns (coszen <= 0) skip the work and return zeros as RRTMG_SWRAD.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <type_traits>

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/kissvec.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_common/strided.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw_stages.hpp"  // RrtmgLwConsts (retab, inirad ozone)
#include "phys/ra_rrtmg_sw/rrtmg_sw_aer.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_cldprmc.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_reftra.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_setcoef.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_tables.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_taumol.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_vrtqdr.hpp"

namespace cppwrf::phys {

constexpr int RRTMG_SW_COL_MAX = 128;  // layers of one column (stack arrays of rrtmg_sw_gpoint)

struct RrtmgSwCallConfig {
  int num_levels, nlayers;  // nlayers = num_levels + 1
  int o3input;
  rb co2, n2o, ch4;
  rb g;                 // gravmks of the water paths
  rb heatfac;           // rrsw_con heatfac
  rb adjflux;           // adjes*scon/rrsw_scon (dyofyr = 0, adjes = 1)
  int icld, idcor, juldat;  // McICA overlap (cldovrlp), decorrelation length type, day of year
  int icloud;               // icloud = 0: RRTMG_SWRAD keeps CLDFRA1D = 0 (a clear column)
  int mcica_par;            // 1: the McICA subcolumns by rrtmg_sw_mcica_stage (mcica_par_env)
};

struct SwViews {
  SD pz, tz, pavel, tavel, coldry, pdp;
  SD cldfrac, clwpth, ciwpth, cswpth, reicmc, relqmc, resnmc;
  SD2 wkl;  // [7][nl]
  SI jp, jt, jt1, indself, indfor;
  SD colh2o, colco2, colo3, coln2o, colch4, colo2, colmol, co2mult, selffac, selffrac, forfac, forfrac;
  SD fac00, fac01, fac10, fac11;
  SD2 cldfmc;          // [nl][112]
  SD2 taug, taur;      // [nl][112]
  SD sfluxzen;         // [112]
  SD2 cfu, cfd, ccu, ccd, cfdd, ccdd;  // [nl + 1][112] g-point contributions (bottom-to-top levels)
  SD fu, fd, cu, cd, fddir, cddir, uvfd, uvfddir, nifd, nifddir;  // [nl + 1] fluxes
  SD swhr, swhrc;      // [nl]
  SI iscal;  // [0] day (coszen > 0), [1] laytrop, [2] inflag, [3] iceflag, [4] liqflag, [5] a cloudy subcolumn
  SI solfr;  // [14] taumol_sw_solfr: the layer that writes sfluxzen per band (-1: none)
  SI gcld;   // [112] 1: the g-point's subcolumn has a cloudy layer (cfu, cfd, cfdd written), 0: clear (they equal
             // ccu, ccd, ccdd, which rrtmg_sw_level reads in their place)
  SD dscal;  // [0] prmu0, [1..4] asdir, asdif, aldir, aldif
  // aer_opt = 1 (a layout with aer): rrtmg_sw's iaer = 6 ztaua, zomga, zasya [nl][14]; p == nullptr: no aerosols
  // (aer_opt = 0: ztaua = 0, zomga = 1, zasya = 0)
  SD2 aert, aerw, aerg;
  SD mcalpha;  // [nl] McICA exponential overlap alpha (icld 4 / 5; layers >= 1)
  SI mcst;     // [5] McICA (mcica_par): [0..3] the permuted KISS seed, [4] 1 = subcolumns to draw, | 2 = serial
               // checkpoints (kiss_jump_ok false)
};

struct SwLayout {
  int nl;
  bool aer = false;  // the aerosol optical properties' arrays (aer_opt = 1)
  // sfc (CPPWRF_SW_SFCDIR, the g-point and level stages with F & kSwSfcDir): ccdd and cfdd hold the surface level
  // only ([1][112]); fddir, cddir, uvfd, uvfddir, nifd, nifddir are then written at level 0 only
  bool sfc = false;
  std::size_t nd = 0, ni = 0;
  CPPWRF_HD explicit SwLayout(int nl_, bool aer_ = false, bool sfc_ = false) : nl(nl_), aer(aer_), sfc(sfc_) {
    views(nullptr, nullptr, 0, 1, &nd, &ni);
  }
  CPPWRF_FORCEINLINE SwViews views(rb* d, int* ip, int col, int ncol, std::size_t* nd_out = nullptr,
                                   std::size_t* ni_out = nullptr) const {
    return sfc ? views_t<true>(d, ip, col, ncol, nd_out, ni_out) : views_t<false>(d, ip, col, ncol, nd_out, ni_out);
  }
  // views with sfc known at compile time (SFC == sfc): the batch's kernels (their default forms: SFC false, the
  // offsets computed as before the sfc layout existed)
  template <bool SFC>
  CPPWRF_FORCEINLINE SwViews views_t(rb* d, int* ip, int col, int ncol, std::size_t* nd_out = nullptr,
                                     std::size_t* ni_out = nullptr) const {
    SwViews v{};
    const int L = nl, L1 = nl + 1, s = ncol;
    std::size_t od = 0, oi = 0;
    auto take = [&](std::size_t n) {
      rb* q = d ? d + od * std::size_t(s) + col : nullptr;
      od += n;
      return q;
    };
    auto v1 = [&](int n) { return SD{take(n), s}; };
    auto v2 = [&](int a, int b) { return SD2{take(std::size_t(a) * b), s, b}; };
    auto i1 = [&](int n) {
      int* q = ip ? ip + oi * std::size_t(s) + col : nullptr;
      oi += n;
      return SI{q, s};
    };
    v.pz = v1(L1); v.tz = v1(L1); v.pavel = v1(L1); v.tavel = v1(L1); v.coldry = v1(L1); v.pdp = v1(L1);
    v.cldfrac = v1(L1); v.clwpth = v1(L1); v.ciwpth = v1(L1); v.cswpth = v1(L1);
    v.reicmc = v1(L1); v.relqmc = v1(L1); v.resnmc = v1(L1);
    v.wkl = v2(7, L);
    v.colh2o = v1(L); v.colco2 = v1(L); v.colo3 = v1(L); v.coln2o = v1(L); v.colch4 = v1(L); v.colo2 = v1(L);
    v.colmol = v1(L); v.co2mult = v1(L); v.selffac = v1(L); v.selffrac = v1(L); v.forfac = v1(L);
    v.forfrac = v1(L); v.fac00 = v1(L); v.fac01 = v1(L); v.fac10 = v1(L); v.fac11 = v1(L);
    v.cldfmc = v2(L, 112); v.taug = v2(L, 112); v.taur = v2(L, 112); v.sfluxzen = v1(112);
    v.cfu = v2(L1, 112); v.cfd = v2(L1, 112); v.ccu = v2(L1, 112); v.ccd = v2(L1, 112);
    v.cfdd = v2(SFC ? 1 : L1, 112); v.ccdd = v2(SFC ? 1 : L1, 112);
    v.fu = v1(L1); v.fd = v1(L1); v.cu = v1(L1); v.cd = v1(L1); v.fddir = v1(L1); v.cddir = v1(L1);
    v.uvfd = v1(L1); v.uvfddir = v1(L1); v.nifd = v1(L1); v.nifddir = v1(L1);
    v.swhr = v1(L1); v.swhrc = v1(L1);
    v.dscal = v1(5);
    if (aer) {
      v.aert = v2(L, 14); v.aerw = v2(L, 14); v.aerg = v2(L, 14);
    } else {
      v.aert = v.aerw = v.aerg = SD2{nullptr, s, 14};
    }
    v.mcalpha = v1(L);
    v.jp = i1(L); v.jt = i1(L); v.jt1 = i1(L); v.indself = i1(L); v.indfor = i1(L); v.iscal = i1(6); v.solfr = i1(14); v.gcld = i1(112);
    v.mcst = i1(5);
    if (nd_out) *nd_out = od;
    if (ni_out) *ni_out = oi;
    return v;
  }
};

struct SwColumnIn {
  rb coszen, albedo, xland, xice, snow, xlat;
  SD p8w, t8w, p3d, pi3d, dz8w, t3d, qv3d, qc3d, qi3d, qs3d, cldfra3d, o33d;
  SD re_cloud, re_ice, re_snow;  // p == nullptr: has_req* = 0
  bool has_qc, has_qi, has_qs;
  // RRTMG_LWRAD / RRTMG_SWRAD "for MP option 3": without F_QI and warm_rain, below 273.15 K the cloud water is
  // ice and the rain snow (QI1D = QC1D, QS1D = QR1D, QC1D = 0)
  SD qr3d;
  bool split3;
  // aer_opt = 1: the six aerosol types' layer AODs at 0.55 um (aer_p_int's aerod), [ia * num_levels + k] bottom to
  // top (ecaer; the layer above the model top 0); p == nullptr: none
  SD ecaer;
  // aer_opt = 2 / 3: the layer optical properties of calc_aerosol_rrtmg_sw (rrtmg_sw iaer = 10), [(q * 14 + ib) *
  // num_levels + k] with q = 0 optical depth, 1 single scattering albedo, 2 asymmetry (aer_rrtmg_column); the layer
  // above the model top 0, 1, 0; p == nullptr: none
  SD aerp;
};

// CAM relcalc (module_ra_rrtmg_sw.F) for one layer
CPPWRF_HD inline rb rrtmg_sw_relcalc(rb t_lay, rb xland, rb snow, rb xice) {
  constexpr rb tmelt = rb(273.16), rliqocean = rb(14.0), rliqice = rb(14.0), rliqland = rb(8.0);
  rb landfrac = rb(2.0) - xland;
  rb landm = landfrac;
  rb snowh = rb(0.001) * snow;
  rb icefrac = xice;
  rb r = rliqland + (rliqocean - rliqland) * CPPWRF_STD_MIN(rb(1.0), CPPWRF_STD_MAX(rb(0.0), (tmelt - t_lay) * rb(0.05)));
  r += (rliqocean - r) * CPPWRF_STD_MIN(rb(1.0), CPPWRF_STD_MAX(rb(0.0), snowh * rb(10.0)));
  r += (rliqocean - r) * CPPWRF_STD_MIN(rb(1.0), CPPWRF_STD_MAX(rb(0.0), rb(1.0) - landm));
  r += (rliqice - r) * CPPWRF_STD_MIN(rb(1.0), CPPWRF_STD_MAX(rb(0.0), icefrac));
  return r;
}

// inatm_sw for layer l (wkl: vmr -> column amounts)
CPPWRF_HD inline void rrtmg_sw_inatm_layer(int l, const SwViews& v) {
  constexpr rb amd = rb(28.9660);
  constexpr rb amw = rb(18.0160);
  constexpr rb avogad = rb(6.02214199e23);
  constexpr rb grav = rb(9.8066);
  v.pdp[l] = v.pz[l] - v.pz[l + 1];
  rb amm = (rb(1.0) - v.wkl[0][l]) * amd + v.wkl[0][l] * amw;
  v.coldry[l] = (v.pz[l] - v.pz[l + 1]) * rb(1.0e3) * avogad / (rb(1.0e2) * grav * amm * (rb(1.0) + v.wkl[0][l]));
  for (int imol = 0; imol < 7; ++imol) v.wkl[imol][l] *= v.coldry[l];
}

// the cosine of the zenith angle and the band albedos (RRTMG_SWRAD: all four are the albedo)
CPPWRF_HD inline void rrtmg_sw_core_scalars(const SwViews& v, rb coszen, rb asdir, rb asdif, rb aldir, rb aldif) {
  rb prmu0 = coszen;
  if (prmu0 <= rb(1.e-10)) prmu0 = rb(1.e-10);  // zepzen
  v.dscal[0] = prmu0;
  v.dscal[1] = asdir;
  v.dscal[2] = asdif;
  v.dscal[3] = aldir;
  v.dscal[4] = aldif;
}

// rrtmg_sw core preparation: inatm_sw, setcoef_sw, taumol_sw, rrtmg_sw_core_scalars
CPPWRF_HD inline void rrtmg_sw_core_prep(int nlayers, const SwViews& v, const RrtmgSwTables& tables, rb coszen,
                                         rb asdir, rb asdif, rb aldir, rb aldif) {
  v.iscal[0] = 1;
  // 6. inatm_sw
  for (int l = 0; l < nlayers; ++l) rrtmg_sw_inatm_layer(l, v);
  // 7. setcoef_sw, taumol_sw
  int laytrop, layswtch, laylow;
  setcoef_sw(nlayers, v.pavel, v.tavel, v.coldry, v.wkl, laytrop, layswtch, laylow, v.jp, v.jt, v.jt1, v.colh2o,
             v.colco2, v.colo3, v.coln2o, v.colch4, v.colo2, v.colmol, v.co2mult, v.indself, v.indfor, v.selffac,
             v.selffrac, v.forfac, v.forfrac, v.fac00, v.fac01, v.fac10, v.fac11, tables);
  v.iscal[1] = laytrop;
  taumol_sw(nlayers, laytrop, v.jp, v.jt, v.jt1, v.colh2o, v.colco2, v.colch4, v.colo2, v.colo3, v.colmol, v.fac00,
            v.fac01, v.fac10, v.fac11, v.selffac, v.selffrac, v.indself, v.forfac, v.forfrac, v.indfor, v.taug,
            v.taur, v.sfluxzen, v.solfr, tables);
  rrtmg_sw_core_scalars(v, coszen, asdir, asdif, aldir, aldif);
}


// ---- stage 1: per column ------------------------------------------------------------------------
// core = false (GPU batch): inatm_sw, setcoef_sw and taumol_sw are left to rrtmg_sw_setcoef_stage (laytrop counted
// from 0 into iscal[1]), rrtmg_sw_solfr_stage and rrtmg_sw_layer
CPPWRF_HD inline void rrtmg_sw_prep(const RrtmgSwCallConfig& c, const SwColumnIn& in, const SwViews& v,
                                    const RrtmgSwTables& tables, const RrtmgLwConsts& kc, bool core = true) {
  v.iscal[0] = in.coszen > rb(0.0) ? 1 : 0;
  if (in.coszen <= rb(0.0)) return;  // the sun below the horizon
  const int num_levels = c.num_levels, nlayers = c.nlayers;
  const rb xland = in.xland;
  if (v.aert.p) {  // aer_opt = 1: rrtmg_sw's iaer = 6 properties from ecaer (0 above the model top); 2 / 3: aerp
    const rb zero6[6] = {rb(0.), rb(0.), rb(0.), rb(0.), rb(0.), rb(0.)};
    for (int ib = 0; ib < 14; ++ib)
      for (int l = 0; l < nlayers; ++l) {
        rb t, w, g;
        if (in.aerp.p) {  // aer_opt = 2 / 3 (iaer = 10)
          if (l < num_levels) {
            t = in.aerp[ib * num_levels + l];
            w = in.aerp[(14 + ib) * num_levels + l];
            g = in.aerp[(28 + ib) * num_levels + l];
          } else {
            t = rb(0.); w = rb(1.); g = rb(0.);
          }
        } else if (l < num_levels && in.ecaer.p) {
          rrtmg_sw_aer_layer(ib, in.ecaer.p + std::ptrdiff_t(l) * in.ecaer.s, num_levels * in.ecaer.s, t, w, g);
        } else {
          rrtmg_sw_aer_layer(ib, zero6, 1, t, w, g);
        }
        v.aert[l][ib] = t; v.aerw[l][ib] = w; v.aerg[l][ib] = g;
      }
  }
  auto qc_of = [&](int k) { return in.has_qc ? in.qc3d[k] : rb(0.0); };
  auto qi_of = [&](int k) { return in.has_qi ? in.qi3d[k] : rb(0.0); };
  auto qs_of = [&](int k) { return in.has_qs ? in.qs3d[k] : rb(0.0); };
  constexpr rb amdw = rb(1.607793);
  constexpr rb amdo = rb(0.603461);

  // 1. atmosphere (wkl = vmr until inatm_sw)
  v.pz[0] = in.p8w[0] / rb(100.0);  // Pa -> mb
  v.tz[0] = in.t8w[0];
  for (int k = 0; k < num_levels; ++k) {
    v.pavel[k] = in.p3d[k] / rb(100.0);
    v.pz[k + 1] = in.p8w[k + 1] / rb(100.0);
    v.tavel[k] = in.t3d[k];
    v.tz[k + 1] = in.t8w[k + 1];
    v.wkl[0][k] = CPPWRF_STD_MAX(in.qv3d[k], rb(1.0e-12)) * amdw;
    v.wkl[1][k] = c.co2;
    v.wkl[3][k] = c.n2o;
    v.wkl[4][k] = rb(0.0);
    v.wkl[5][k] = c.ch4;
    v.wkl[6][k] = rb(0.209488);
  }
  // 2. extra layer from the model top to the TOA (1e-5 mb)
  v.pavel[num_levels] = rb(0.5) * v.pz[num_levels];
  v.tavel[num_levels] = v.tz[num_levels];
  v.pz[num_levels + 1] = rb(1.0e-5);
  v.tz[num_levels + 1] = v.tz[num_levels];
  for (int m = 0; m < 7; ++m) v.wkl[m][num_levels] = v.wkl[m][num_levels - 1];
  // 3. ozone (inirad, CAM ozone on the model levels for o3input = 2)
  // o3input = 2 reads the climatology only at k = num_levels - 1 and num_levels (the loop below), as the LW prep:
  // the other layers' quadratures were never read (coldry is overwritten by inatm_sw before any other use)
  for (int k = 0; k < nlayers; ++k) {
    if (c.o3input == 2 && k < num_levels - 1) continue;
    rb o3 = rb(0.0);
    const rb pr_k = v.pz[k], pr_k1 = v.pz[k + 1];
    for (int jj = 0; jj < 31; ++jj) {
      rb pb1 = (pr_k > kc.ppwrkh[jj]) ? (pr_k - kc.ppwrkh[jj]) : rb(0.0);
      rb pb2 = (pr_k > kc.ppwrkh[jj + 1]) ? (pr_k - kc.ppwrkh[jj + 1]) : rb(0.0);
      rb pt1 = (pr_k1 > kc.ppwrkh[jj]) ? (pr_k1 - kc.ppwrkh[jj]) : rb(0.0);
      rb pt2 = (pr_k1 > kc.ppwrkh[jj + 1]) ? (pr_k1 - kc.ppwrkh[jj + 1]) : rb(0.0);
      o3 += (pb2 - pb1 - pt2 + pt1) * kc.o3ann[jj];
    }
    v.coldry[k] = o3 / (pr_k - pr_k1);  // o3mmr (coldry is set by inatm_sw below)
  }
  for (int k = 0; k < nlayers; ++k) {
    rb o3vmr;
    if (c.o3input == 2) {
      if (k < num_levels) {
        o3vmr = in.o33d[k];
      } else {
        o3vmr = in.o33d[num_levels - 1] - v.coldry[num_levels - 1] * amdo + v.coldry[k] * amdo;
        if (o3vmr <= rb(0.)) o3vmr = v.coldry[k] * amdo;
      }
    } else {
      o3vmr = v.coldry[k] * amdo;
    }
    v.wkl[2][k] = o3vmr;
  }
  // 4. cloud physical properties (RRTMG_SWRAD, icloud != 0; EM_CORE branches)
  int inflgsw = 2, iceflgsw = 3;
  const int liqflgsw = 1;
  const bool hrc = in.re_cloud.p != nullptr, hri = in.re_ice.p != nullptr, hrs = in.re_snow.p != nullptr;
  for (int k = 0; k < num_levels; ++k) {
    const rb pdel = v.pz[k] - v.pz[k + 1];
    // RRTMG_SWRAD reads CLDFRA3D only IF (ICLOUD .ne. 0) (module_ra_rrtmg_sw.F); bmj_rad_feedback sets CLDFRA with
    // icloud = 0 too
    const rb cldf = c.icloud != 0 ? in.cldfra3d[k] : rb(0.0);
    rb qc1 = CPPWRF_STD_MAX(rb(0.), qc_of(k)), qi1 = CPPWRF_STD_MAX(rb(0.), qi_of(k)), qs1 = CPPWRF_STD_MAX(rb(0.), qs_of(k));
    if (in.split3 && in.t3d[k] < rb(273.15)) {  // module_ra_rrtmg_sw.F "For MP option 3" (WSM3)
      qi1 = qc1;
      qs1 = CPPWRF_STD_MAX(rb(0.), in.qr3d[k]);
      qc1 = rb(0.);
    }
    rb recloud1d = rb(5.0), reice1d = rb(10.), resnow1d = rb(10.0);
    if (hrc) {
      recloud1d = CPPWRF_STD_MAX(rb(2.5), in.re_cloud[k] * rb(1.E6));
      if (recloud1d <= rb(2.5) && cldf > rb(0.) && (xland - rb(1.5)) > rb(0.)) recloud1d = rb(10.5);       // ocean
      else if (recloud1d <= rb(2.5) && cldf > rb(0.) && (xland - rb(1.5)) < rb(0.)) recloud1d = rb(7.5);   // land
      inflgsw = 3;
    }
    if (hri) {
      inflgsw = 4; iceflgsw = 4;
      reice1d = CPPWRF_STD_MAX(rb(5.), in.re_ice[k] * rb(1.E6));
      if (reice1d <= rb(5.) && cldf > rb(0.)) {
        int idx_rei = int(in.t3d[k] - rb(179.));
        idx_rei = CPPWRF_STD_MIN(CPPWRF_STD_MAX(idx_rei, 1), 75);
        const rb corr = in.t3d[k] - int(in.t3d[k]);
        reice1d = kc.retab[idx_rei - 1] * (rb(1.) - corr) + kc.retab[idx_rei] * corr;
        reice1d = CPPWRF_STD_MAX(reice1d, rb(5.0));
      }
    }
    if (hrs) {
      inflgsw = 5; iceflgsw = 5;
      resnow1d = CPPWRF_STD_MAX(rb(10.), in.re_snow[k] * rb(1.E6));
    }
    if (!hrs && hri && hrc) {  // P3: ice into the snow category for the optics
      inflgsw = 5; iceflgsw = 5;
      resnow1d = CPPWRF_STD_MAX(rb(10.), in.re_ice[k] * rb(1.E6));
      qs1 = qi_of(k);
      qi1 = rb(0.);
      reice1d = rb(10.);
    }
    v.cldfrac[k] = cldf;
    rb gicewp = (qi1 + qs1) * pdel * rb(100.0) / c.g * rb(1000.0);  // g/m2
    const rb gliqwp = qc1 * pdel * rb(100.0) / c.g * rb(1000.0);    // g/m2
    v.ciwpth[k] = gicewp / CPPWRF_STD_MAX(rb(0.01), cldf);
    v.clwpth[k] = gliqwp / CPPWRF_STD_MAX(rb(0.01), cldf);
    if (iceflgsw >= 4) {  // ice path without the snow
      gicewp = qi1 * pdel * rb(100.0) / c.g * rb(1000.0);
      v.ciwpth[k] = gicewp / CPPWRF_STD_MAX(rb(0.01), cldf);
    }
    rb csnowp = rb(0.0);
    if (iceflgsw == 5) {
      rb snow_mass_factor = rb(0.99);
      if (resnow1d > rb(130.)) {
        snow_mass_factor = CPPWRF_STD_MIN(snow_mass_factor, (rb(130.0) / resnow1d) * (rb(130.0) / resnow1d));
        resnow1d = rb(130.0);
      }
      const rb gsnowp = qs1 * snow_mass_factor * pdel * rb(100.0) / c.g * rb(1000.0);
      csnowp = gsnowp / CPPWRF_STD_MAX(rb(0.01), cldf);
    }
    v.relqmc[k] = inflgsw >= 3 ? recloud1d : rrtmg_sw_relcalc(v.tavel[k], xland, in.snow, in.xice);
    if (iceflgsw >= 4) {
      v.reicmc[k] = reice1d;
    } else {  // reicalc, Fu ice size conversion
      const rb t_lay = v.tavel[k];
      int idx = static_cast<int>(t_lay - rb(179.0));
      idx = CPPWRF_STD_MIN(CPPWRF_STD_MAX(idx, 1), 94);
      rb corr = t_lay - static_cast<int>(t_lay);
      const rb ri = kc.retab[idx - 1] * (rb(1.0) - corr) + kc.retab[idx] * corr;
      v.reicmc[k] = CPPWRF_STD_MIN(rb(140.0), ri * rb(1.0315));
    }
    if (inflgsw == 5) {
      v.cswpth[k] = csnowp;
      v.resnmc[k] = resnow1d;
    } else {
      v.cswpth[k] = rb(0.0);
      v.resnmc[k] = rb(10.0);
    }
  }
  v.cldfrac[num_levels] = rb(0.0);
  v.clwpth[num_levels] = rb(0.0);
  v.ciwpth[num_levels] = rb(0.0);
  v.cswpth[num_levels] = rb(0.0);
  v.relqmc[num_levels] = rb(10.0);
  v.reicmc[num_levels] = rb(10.0);
  v.resnmc[num_levels] = rb(10.0);
  v.iscal[2] = inflgsw;
  v.iscal[3] = iceflgsw;
  v.iscal[4] = liqflgsw;

  // 5. McICA subcolumns (KISS, permuteseed = 1, overlap icld), subcolumn by subcolumn; icld = 0: mcica_subcol_sw
  // returns at once and spcvmc_sw gets zcldfmc = 0, zomgcmc = 1 (rrtmg_sw), a clear column
  bool any_cloud = false;
  for (int ilev = 0; ilev < nlayers; ++ilev) {
    if (c.icld != 0 && RSD(v.cldfrac)[ilev] >= rb(1.0e-20)) any_cloud = true;
  }
  const bool par = c.mcica_par != 0;
  if (par) v.mcst[4] = 0;
  const bool run_mcica = par ? any_cloud : CPPWRF_WARP_ANY(any_cloud);
  int any_cld_subcol = 0;
  if (run_mcica && any_cloud) {
    KissRng rng;
    rng.init_from_pressure(RSD(v.pavel)[0] * rb(100.0), RSD(v.pavel)[1] * rb(100.0), RSD(v.pavel)[2] * rb(100.0),
                           RSD(v.pavel)[3] * rb(100.0));
    rng.permute(1);
    auto cldf_of = [&](int l) { const rb cf = RSD(v.cldfrac)[l]; return cf < rb(1.0e-20) ? rb(0.0) : cf; };
    // alpha (exponential overlaps) from the layer mid-point heights of dz8w: the buffer layer above the top gets the
    // top dz
    if (c.icld == 4 || c.icld == 5) {
      rb hgt[kMcicaMaxLayers];
      rb dzsum = rb(0.0), dz = rb(0.0);
      for (int k = 0; k < nlayers; ++k) {
        if (k < c.num_levels) dz = in.dz8w[k];
        hgt[k] = dzsum + rb(0.5) * dz;
        dzsum = dzsum + dz;
      }
      const rb zo_inv = rb(1.0) / mcica_decorr_len(c.idcor, c.juldat, in.xlat);
      for (int l = 1; l < nlayers; ++l) {
        const rb a = mcica_alpha_exp(c.icld, -(hgt[l] - hgt[l - 1]) * zo_inv, l, nlayers);
        v.mcalpha[l] = (c.icld == 5 && cldf_of(l) == rb(0.0) && cldf_of(l - 1) > rb(0.0)) ? rb(0.0) : a;
      }
    }
    if (par) {  // rrtmg_sw_mcica_stage draws the subcolumns from the checkpoints of this seed
      v.mcst[0] = int(rng.seed1); v.mcst[1] = int(rng.seed2); v.mcst[2] = int(rng.seed3); v.mcst[3] = int(rng.seed4);
      v.mcst[4] = kiss_jump_ok(rng) ? 1 : 3;
    } else {
      auto alpha_of = [&](int l) { return RSD(v.mcalpha)[l]; };
      mcica_subcolumns(c.icld, rng, 112, nlayers, cldf_of, alpha_of, [&](int isubcol, int ilev, bool cld) {
        v.cldfmc[ilev][isubcol] = cld ? rb(1.0) : rb(0.0);
        if (cld) any_cld_subcol = 1;
      });
    }
  }
  v.iscal[5] = any_cld_subcol;

  if (!core) {
    v.iscal[1] = 0;
    rrtmg_sw_core_scalars(v, in.coszen, in.albedo, in.albedo, in.albedo, in.albedo);
    return;
  }
  rrtmg_sw_core_prep(nlayers, v, tables, in.coszen, in.albedo, in.albedo, in.albedo, in.albedo);
}

// ---- stage 1m (mcica_par): McICA subcolumn isub of the column, from its generator checkpoint ----------------------
// cldfmc of every layer, as rrtmg_sw_prep's serial form; a cloudy layer sets iscal[5] (0 from the prep)
CPPWRF_FORCEINLINE void rrtmg_sw_mcica_stage(const RrtmgSwCallConfig& c, int isub, const SwViews& v,
                                             const McicaJumps& jumps) {
  // a night column (prep returned before it set mcst) draws nothing: its mcst is a previous column's
  if (CSI(v.iscal)[0] == 0) return;
  const int fl = CSI(v.mcst)[4];
  if (!(fl & 1)) return;
  KissRng s0;
  s0.seed1 = uint32_t(CSI(v.mcst)[0]); s0.seed2 = uint32_t(CSI(v.mcst)[1]);
  s0.seed3 = uint32_t(CSI(v.mcst)[2]); s0.seed4 = uint32_t(CSI(v.mcst)[3]);
  KissRng rng = mcica_checkpoint(s0, isub, jumps);
  auto cldf_of = [&](int l) { const rb cf = CSD(v.cldfrac)[l]; return cf < rb(1.0e-20) ? rb(0.0) : cf; };
  auto alpha_of = [&](int l) { return CSD(v.mcalpha)[l]; };
  bool any = false;
  mcica_subcolumn(c.icld, rng, isub, c.nlayers, cldf_of, alpha_of, [&](int, int ilev, bool cld) {
    v.cldfmc[ilev][isub] = cld ? rb(1.0) : rb(0.0);
    if (cld) any = true;
  });
  if (any) mcica_atomic_or(&v.iscal[5], 1);
}

// ---- stage 1b (GPU batch): inatm_sw and setcoef_sw of layer lay after rrtmg_sw_prep(..., false) -----------------
CPPWRF_FORCEINLINE void rrtmg_sw_setcoef_stage(int lay, const SwViews& v, const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if (CSI(v.iscal)[0] == 0) return;
  rrtmg_sw_inatm_layer(lay, v);
  const bool lower = setcoef_sw_layer(lay, v.pavel, v.tavel, v.coldry, v.wkl, v.jp, v.jt, v.jt1, v.colh2o, v.colco2,
                                      v.colo3, v.coln2o, v.colch4, v.colo2, v.colmol, v.co2mult, v.indself, v.indfor,
                                      v.selffac, v.selffrac, v.forfac, v.forfrac, v.fac00, v.fac01, v.fac10, v.fac11,
                                      tables);
  if (lower) {
#if defined(CPPWRF_DEVICE_CODE)
    atomicAdd(&v.iscal[1], 1);
#else
#pragma omp atomic
    v.iscal[1] += 1;
#endif
  }
}

// ---- stage 1c (GPU batch): per column, after every layer's setcoef ------------------------------------------------
CPPWRF_FORCEINLINE void rrtmg_sw_solfr_stage(int nlayers, const SwViews& v, const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if (CSI(v.iscal)[0] == 0) return;
  taumol_sw_solfr(nlayers, CSI(v.iscal)[1], CSI(v.jp), v.sfluxzen, v.solfr, tables);
}

// ---- stage 1d (GPU batch): taumol_sw of layer lay -----------------------------------------------------------------
CPPWRF_FORCEINLINE void rrtmg_sw_layer(int nlayers, int lay, const SwViews& v,
                                       const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if (CSI(v.iscal)[0] == 0) return;
  taumol_sw_layers(nlayers, CSI(v.iscal)[1], v.jp, v.jt, v.jt1, v.colh2o, v.colco2, v.colch4, v.colo2, v.colo3,
                   v.colmol, v.fac00, v.fac01, v.fac10, v.fac11, v.selffac, v.selffrac, v.indself, v.forfac, v.forfrac,
                   v.indfor, v.taug, v.taur, v.sfluxzen, v.solfr, tables, lay, lay + 1);
}

// ---- the g-point / level stages' optional forms (RrtmgSwBatch; F = 0: the default form) ----------------------
// kSwSfcDir (CPPWRF_SW_SFCDIR=1): the direct-beam contributions ccdd / cfdd only at the surface (a SwLayout made with
//   sfc): the running products ztdbtc_nodel / ztdbt_nodel are formed as before, layer by layer from the TOA, and only
//   the surface one is stored; rrtmg_sw_level<true> sums fu, fd, cu, cd at every level and the six direct / UV /
//   near-IR sums at level 0 only (rrtmg_sw_finish reads them at level 0 only). Same bits at every value read.
// kSwReuse (CPPWRF_SW_REUSE=1; no aerosols): each clear-sky layer whose inputs satisfy the conditions of
//   reftra_sw_g0 (taur >= 0, taug >= 0, ztauc > 0, prmu0 finite and > 0, ztauc / prmu0 <= 500) skips the
//   operations whose results are known: zgcc = +0 and the delta scaling (zf = zwf = +0: ztauc, zomcc unchanged),
//   so the scaled layer's ze1 and exponential are the unscaled ones, and reftra_sw_elem is reftra_sw_g0; a cloudy
//   layer of a cloudy subcolumn skips the clear-sky part's delta scaling likewise (ztauc finite), and when every layer
//   of the clear pass took that form the cloudy pass's clear layers take their exponential from zdbt. Any layer
//   outside the conditions runs the default statements. Only in the builds with CPPWRF_LOCAL_ROUNDING (the fast CUDA
//   FP32 build keeps the default form).
constexpr int kSwSfcDir = 1, kSwReuse = 2;
constexpr int kSwSpeedMaxLayers = 48;  // the optional forms are instantiated for the <48> stages only
CPPWRF_HD constexpr int rrtmg_sw_speed_flags(bool sfc, bool reuse, bool aer, int nlayers) {
  if (nlayers > kSwSpeedMaxLayers) return 0;
#if defined(CPPWRF_LOCAL_ROUNDING)
  const bool ru = reuse && !aer;
#else
  const bool ru = false;
  (void)reuse; (void)aer;
#endif
  return (sfc ? kSwSfcDir : 0) | (ru ? kSwReuse : 0);
}
CPPWRF_FORCEINLINE bool sw_finite(rb x) { return x - x == rb(0.0); }  // false for +-Inf and NaN
CPPWRF_FORCEINLINE rb sw_dbt_poly(rb ze1) { return rb(1.0) - ze1 + rb(0.5) * ze1 * ze1; }

// ---- stage 2: per g-point (spcvmc_sw with icpr = 1, no aerosols) --------------------------------
template <int ML, int F = 0>
CPPWRF_FORCEINLINE void rrtmg_sw_gpoint_impl(const RrtmgSwCallConfig& c, int iw, const SwViews& v,
                                             const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if (CSI(v.iscal)[0] == 0) return;
  constexpr rb tblint = rb(10000.0);
  constexpr rb od_lo = rb(0.06);
  constexpr rb pade = rb(0.278);
  constexpr rb bpade = rb(1.0) / pade;
  constexpr bool SFC = (F & kSwSfcDir) != 0, RU = (F & kSwReuse) != 0;
  // aer_opt = 1; else ztaua = 0, zasya = 0, zomga = 1 (kSwReuse: never aerosols)
  const bool aer = RU ? false : v.aert.p != nullptr;
  const int klev = c.nlayers;
  const rb prmu0 = CSD(v.dscal)[0];
  const int inflag = CSI(v.iscal)[2], iceflag = CSI(v.iscal)[3], liqflag = CSI(v.iscal)[4];
  const bool has_col_cld = CSI(v.iscal)[5] != 0;
  int ibm = 0, cum = tables.ngc[0];
  while (iw >= cum) cum += tables.ngc[++ibm];
  // band albedos: WRF bands 1-9 and 14 near-IR (al*), 10-13 UV/visible (as*)
  const bool uv = ibm >= 9 && ibm <= 12;
  const rb palbp = uv ? CSD(v.dscal)[1] : CSD(v.dscal)[3], palbd = uv ? CSD(v.dscal)[2] : CSD(v.dscal)[4];
  const bool mu_ok = prmu0 > rb(0.0) && sw_finite(prmu0);  // kSwReuse's condition on prmu0
  bool all_fast = RU;  // kSwReuse: every layer of the clear pass took reftra_sw_g0 (zdbt = the unscaled exponential)

  rb zref[ML + 1], zrefd[ML + 1], ztra[ML + 1], ztrad[ML + 1];
  rb zdbt[ML + 1];  // ztdbt (zdbt's running product from the TOA) is formed in vrtqdr_sw_direct

  const rb zincflx = c.adjflux * CSD(v.sfluxzen)[iw] * prmu0;

  // Clear-sky TOA direct beam and surface values
  zdbt[klev] = rb(0.0);
  ztra[klev] = rb(0.0);
  ztrad[klev] = rb(0.0);
  zref[klev] = palbp;
  zrefd[klev] = palbd;

  rb ztdbtc_nodel = rb(1.0);
  if constexpr (!SFC) v.ccdd[klev][iw] = zincflx;
  bool any_cld = false;

  for (int jk = 0; jk < klev; ++jk) {
    int ikl = klev - 1 - jk;  // top to bottom
    if (has_col_cld && CSD2(v.cldfmc)[ikl][iw] == rb(1.0)) any_cld = true;
    const rb taur_val = CSD2(v.taur)[ikl][iw];
    const rb taug_val = CSD2(v.taug)[ikl][iw];
    const rb ptaua = aer ? v.aert[ikl][ibm] : rb(0.0), pasya = aer ? v.aerg[ikl][ibm] : rb(0.0),
             pomga = aer ? v.aerw[ikl][ibm] : rb(1.0);
    rb ztauc = taur_val + taug_val + ptaua;
    rb zomcc = taur_val * rb(1.0) + ptaua * pomga;
    if constexpr (RU) {
      const rb ze0 = ztauc / prmu0;
      if (mu_ok && taur_val >= rb(0.0) && taug_val >= rb(0.0) && ztauc > rb(0.0) && ze0 <= rb(500.0)) {
        // zgcc = +0, zomcc in [0, 1], no delta scaling (reftra_sw_g0)
        zomcc = zomcc / ztauc;
        const rb zdbtmc = ze0 <= od_lo ? sw_dbt_poly(ze0) : tables.exp_tbl[reftra_sw_tblidx(ze0)];
        ztdbtc_nodel = zdbtmc * ztdbtc_nodel;
        if (!SFC || ikl == 0) v.ccdd[ikl][iw] = zincflx * ztdbtc_nodel;
        reftra_sw_g0(prmu0, ztauc, zomcc, zdbtmc, reftra_sw_g0_zrk(zomcc),
                     [&](rb ze) { return tables.exp_tbl[reftra_sw_tblidx(ze)]; }, zref[jk], zrefd[jk], ztra[jk],
                     ztrad[jk]);
        zdbt[jk] = zdbtmc;
        continue;
      }
      all_fast = false;
    }
    rb zgcc = (zomcc != rb(0.0)) ? pasya * pomga * ptaua / zomcc : rb(0.0);
    zomcc = (ztauc != rb(0.0)) ? zomcc / ztauc : rb(0.0);

    rb ze1 = ztauc / prmu0;
    rb zdbtmc;
    if (ze1 <= od_lo) {
      zdbtmc = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
    } else {
      rb tblind = ze1 / (bpade + ze1);
      int itind = static_cast<int>(tblint * tblind + rb(0.5));
      zdbtmc = tables.exp_tbl[itind];
    }
    ztdbtc_nodel = zdbtmc * ztdbtc_nodel;
    if (!SFC || ikl == 0) v.ccdd[ikl][iw] = zincflx * ztdbtc_nodel;

    // delta scaling, clear sky
    rb zf = zgcc * zgcc;
    rb zwf = zomcc * zf;
    ztauc = (rb(1.0) - zwf) * ztauc;
    zomcc = (zomcc - zwf) / (rb(1.0) - zwf);
    zgcc = (zgcc - zf) / (rb(1.0) - zf);

    reftra_sw_elem(true, zgcc, prmu0, ztauc, zomcc, zref[jk], zrefd[jk], ztra[jk], ztrad[jk], tables);

    ze1 = ztauc / prmu0;
    if (ze1 <= od_lo) {
      zdbtmc = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
    } else {
      rb tblind = ze1 / (bpade + ze1);
      int itind = static_cast<int>(tblint * tblind + rb(0.5));
      zdbtmc = tables.exp_tbl[itind];
    }
    zdbt[jk] = zdbtmc;
  }

  vrtqdr_sw_direct<ML>(klev, zref, zrefd, ztra, ztrad, zdbt, zincflx, v.ccd, v.ccu, iw);

  // a clear subcolumn: the total-sky fluxes are the clear-sky ones (spcvmc_sw copies them), rrtmg_sw_level reads
  // ccu, ccd, ccdd in place of cfu, cfd, cfdd
  v.gcld[iw] = any_cld ? 1 : 0;
  if (!any_cld) return;

  // Cloudy subcolumn: update only cloudy layers in zref/zrefd/ztra/ztrad/zdbt and run total-sky vrtqdr_sw
  rb ztdbt_nodel = rb(1.0);
  if constexpr (!SFC) v.cfdd[klev][iw] = zincflx;

  for (int jk = 0; jk < klev; ++jk) {
    int ikl = klev - 1 - jk;
    const rb cf = CSD2(v.cldfmc)[ikl][iw];
    if constexpr (RU) {
      if (all_fast && cf != rb(1.0)) {  // a clear layer: its exponential is the clear pass's (zdbt, unscaled)
        ztdbt_nodel = zdbt[jk] * ztdbt_nodel;
        if (!SFC || ikl == 0) v.cfdd[ikl][iw] = zincflx * ztdbt_nodel;
        continue;
      }
    }
    const rb taur_val = CSD2(v.taur)[ikl][iw];
    const rb taug_val = CSD2(v.taug)[ikl][iw];
    const rb ptaua = aer ? v.aert[ikl][ibm] : rb(0.0), pasya = aer ? v.aerg[ikl][ibm] : rb(0.0),
             pomga = aer ? v.aerw[ikl][ibm] : rb(1.0);
    rb ztauc = taur_val + taug_val + ptaua;

    if (cf == rb(1.0)) {
      rb taorm = rb(0.0), taucm = rb(0.0), ssacm = rb(1.0), asmcm = rb(0.0);
      cldprmc_sw_elem(inflag, iceflag, liqflag, iw, cf, CSD(v.ciwpth)[ikl], CSD(v.clwpth)[ikl],
                      CSD(v.cswpth)[ikl], CSD(v.reicmc)[ikl], CSD(v.relqmc)[ikl], CSD(v.resnmc)[ikl], rb(0.0),
                      taorm, taucm, ssacm, asmcm, tables);
      rb tauorig = ztauc + taorm;
      rb ze1 = tauorig / prmu0;
      rb zdbtmo;
      if (ze1 <= od_lo) {
        zdbtmo = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
      } else {
        rb tblind = ze1 / (bpade + ze1);
        int itind = static_cast<int>(tblint * tblind + rb(0.5));
        zdbtmo = tables.exp_tbl[itind];
      }
      ztdbt_nodel = zdbtmo * ztdbt_nodel;
      if (!SFC || ikl == 0) v.cfdd[ikl][iw] = zincflx * ztdbt_nodel;

      rb zomcc = taur_val * rb(1.0) + ptaua * pomga;
      rb zgcc;
      if (RU && taur_val >= rb(0.0) && taug_val >= rb(0.0) && ztauc > rb(0.0) && sw_finite(ztauc)) {
        // kSwReuse: zgcc = +0, zomcc in [0, 1]: no delta scaling
        zgcc = rb(0.0);
        zomcc = zomcc / ztauc;
      } else {
        zgcc = (zomcc != rb(0.0)) ? pasya * pomga * ptaua / zomcc : rb(0.0);
        zomcc = (ztauc != rb(0.0)) ? zomcc / ztauc : rb(0.0);
        rb zf = zgcc * zgcc;
        rb zwf = zomcc * zf;
        ztauc = (rb(1.0) - zwf) * ztauc;
        zomcc = (zomcc - zwf) / (rb(1.0) - zwf);
        zgcc = (zgcc - zf) / (rb(1.0) - zf);
      }

      rb ztauo = ztauc + taucm;
      rb zomco = ztauc * zomcc + taucm * ssacm;
      rb zgco = (taucm * ssacm * asmcm + ztauc * zomcc * zgcc) / zomco;
      zomco = zomco / ztauo;

      reftra_sw_elem(true, zgco, prmu0, ztauo, zomco, zref[jk], zrefd[jk], ztra[jk], ztrad[jk], tables);

      ze1 = ztauo / prmu0;
      if (ze1 <= od_lo) {
        zdbtmo = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
      } else {
        rb tblind = ze1 / (bpade + ze1);
        int itind = static_cast<int>(tblint * tblind + rb(0.5));
        zdbtmo = tables.exp_tbl[itind];
      }
      zdbt[jk] = zdbtmo;
    } else {
      rb ze1 = ztauc / prmu0;
      rb zdbtmc;
      if (ze1 <= od_lo) {
        zdbtmc = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
      } else {
        rb tblind = ze1 / (bpade + ze1);
        int itind = static_cast<int>(tblint * tblind + rb(0.5));
        zdbtmc = tables.exp_tbl[itind];
      }
      ztdbt_nodel = zdbtmc * ztdbt_nodel;
      if (!SFC || ikl == 0) v.cfdd[ikl][iw] = zincflx * ztdbt_nodel;
    }
  }

  vrtqdr_sw_direct<ML>(klev, zref, zrefd, ztra, ztrad, zdbt, zincflx, v.cfd, v.cfu, iw);
}

// kSwReuse's forms have no aerosol terms (rrtmg_sw_speed_flags never selects them with aerosols, so RrtmgSwBatch never
// launches them on a layout with aerosols). A direct call with aerosols (v.aert set): on the host the form without
// kSwReuse runs (F & kSwSfcDir: the same bits as F = 0 where finish reads them); in a device kernel the kernel stops
// (CPPWRF_TRAP: a launch error, not outputs without the aerosols)
#if defined(__CUDA_ARCH__) || defined(__HIP_DEVICE_COMPILE__)
#define CPPWRF_SW_REUSE_AER(call_without_reuse) CPPWRF_TRAP()
#else
#define CPPWRF_SW_REUSE_AER(call_without_reuse) call_without_reuse
#endif

template <int ML = RRTMG_SW_COL_MAX, int F = 0>
CPPWRF_FORCEINLINE void rrtmg_sw_gpoint(const RrtmgSwCallConfig& c, int iw, const SwViews& v,
                                        const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if constexpr ((F & kSwReuse) != 0) {
    if (v.aert.p != nullptr) {
      CPPWRF_SW_REUSE_AER((rrtmg_sw_gpoint_impl<ML, (F & ~kSwReuse)>(c, iw, v, tables)));
      return;
    }
  }
  rrtmg_sw_gpoint_impl<ML, F>(c, iw, v, tables);
}

// ---- stage 2 with layer-chunk gathers (CPPWRF_SW_GATHER=1; the GPU batch's KSwGpoint) ----------------------------
// rrtmg_sw_gpoint_impl (the same ccu / ccd / ccdd / cfu / cfd / cfdd / gcld, bit for bit) with each pass's layers in
// chunks of SW_GATHER_CH, in four phases per chunk: (1) the chunk's inputs loaded (cldfmc, taur, taug, the aerosol
// values), (2) each layer's statements up to its table reads (the direct-beam index of ztauc, the delta scaling,
// reftra_sw_index, the direct-beam index of the scaled ztauc; in the cloudy pass cldprmc_sw_elem of a cloudy layer,
// its own table reads in place), (3) the exp_tbl values at those indices loaded, (4) for the layers in order the
// running products (ztdbtc_nodel / ztdbt_nodel), the ccdd / cfdd stores, reftra_sw_tab and zdbt. The layers after the
// last whole chunk take chunks of one. Every value has gpoint_impl's operands and operations in its order (the layer
// terms do not depend on other layers; the running products and any_cld run in layer order); a chunk's loads read
// arrays the pass does not write. vrtqdr_sw_direct_gather in place of vrtqdr_sw_direct.
// F (kSwSfcDir, kSwReuse): as rrtmg_sw_gpoint_impl's; kSwReuse's layers also skip the table reads whose indices are
// known (the scaled direct beam's and reftra's zem2: the unscaled direct beam's) and compute zrk once.
constexpr int SW_GATHER_CH = 4;

template <int ML, int F = 0>
CPPWRF_FORCEINLINE void rrtmg_sw_gpoint_gather_impl(const RrtmgSwCallConfig& c, int iw, const SwViews& v,
                                                    const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if (CSI(v.iscal)[0] == 0) return;
  constexpr int CH = SW_GATHER_CH;
  constexpr rb od_lo = rb(0.06);
  constexpr bool SFC = (F & kSwSfcDir) != 0, RU = (F & kSwReuse) != 0;
  // aer_opt = 1; else ztaua = 0, zasya = 0, zomga = 1 (kSwReuse: never aerosols)
  const bool aer = RU ? false : v.aert.p != nullptr;
  const int klev = c.nlayers;
  const rb prmu0 = CSD(v.dscal)[0];
  const int inflag = CSI(v.iscal)[2], iceflag = CSI(v.iscal)[3], liqflag = CSI(v.iscal)[4];
  const bool has_col_cld = CSI(v.iscal)[5] != 0;
  int ibm = 0, cum = tables.ngc[0];
  while (iw >= cum) cum += tables.ngc[++ibm];
  // band albedos: WRF bands 1-9 and 14 near-IR (al*), 10-13 UV/visible (as*)
  const bool uv = ibm >= 9 && ibm <= 12;
  const rb palbp = uv ? CSD(v.dscal)[1] : CSD(v.dscal)[3], palbd = uv ? CSD(v.dscal)[2] : CSD(v.dscal)[4];
  const bool mu_ok = prmu0 > rb(0.0) && sw_finite(prmu0);  // kSwReuse's condition on prmu0
  bool all_fast = RU;  // kSwReuse: every layer of the clear pass took reftra_sw_g0 (zdbt = the unscaled exponential)

  rb zref[ML + 1], zrefd[ML + 1], ztra[ML + 1], ztrad[ML + 1];
  rb zdbt[ML + 1];  // ztdbt (zdbt's running product from the TOA) is formed in vrtqdr_sw_direct_gather

  const rb zincflx = c.adjflux * CSD(v.sfluxzen)[iw] * prmu0;

  // Clear-sky TOA direct beam and surface values
  zdbt[klev] = rb(0.0);
  ztra[klev] = rb(0.0);
  ztrad[klev] = rb(0.0);
  zref[klev] = palbp;
  zrefd[klev] = palbd;

  rb ztdbtc_nodel = rb(1.0);
  if constexpr (!SFC) v.ccdd[klev][iw] = zincflx;
  bool any_cld = false;

  // the clear pass over layers jk0 .. jk0 + NC - 1 (top to bottom)
  auto clear_chunk = [&](auto nc, int jk0) {
    constexpr int NC = decltype(nc)::value;
    rb cfv[NC], tr[NC], tg[NC], pta[NC], pas[NC], pom[NC];
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      const int ikl = klev - 1 - (jk0 + q);
      cfv[q] = has_col_cld ? CSD2(v.cldfmc)[ikl][iw] : rb(0.0);
      tr[q] = CSD2(v.taur)[ikl][iw];
      tg[q] = CSD2(v.taug)[ikl][iw];
    }
    if (aer) {
#pragma unroll
      for (int q = 0; q < NC; ++q) {
        const int ikl = klev - 1 - (jk0 + q);
        pta[q] = v.aert[ikl][ibm];
        pas[q] = v.aerg[ikl][ibm];
        pom[q] = v.aerw[ikl][ibm];
      }
    } else {
#pragma unroll
      for (int q = 0; q < NC; ++q) {
        pta[q] = rb(0.0);
        pas[q] = rb(0.0);
        pom[q] = rb(1.0);
      }
    }
    rb zea[NC], zeb[NC], zg[NC], zt[NC], zw[NC];
    int i0[NC], i1[NC], i2[NC], i3[NC];
    bool fast[NC];  // kSwReuse: the layer takes reftra_sw_g0
    rb zrk[NC];     // reftra_sw_g0's zrk (non-conservative fast layers)
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      const rb taur_val = tr[q], taug_val = tg[q], ptaua = pta[q], pasya = pas[q], pomga = pom[q];
      rb ztauc = taur_val + taug_val + ptaua;
      rb zomcc = taur_val * rb(1.0) + ptaua * pomga;
      fast[q] = false;
      if constexpr (RU) {
        const rb ze0 = ztauc / prmu0;
        if (mu_ok && taur_val >= rb(0.0) && taug_val >= rb(0.0) && ztauc > rb(0.0) && ze0 <= rb(500.0)) {
          fast[q] = true;
          zomcc = zomcc / ztauc;
          zea[q] = ze0;
          i0[q] = reftra_sw_tblidx(ze0);
          zg[q] = rb(0.0);
          zt[q] = ztauc;
          zw[q] = zomcc;
          zeb[q] = ze0;
          i2[q] = i3[q] = 0;
          if (reftra_sw_g0_conservative(zomcc)) {
            zrk[q] = rb(0.0);
            i1[q] = 0;
          } else {
            zrk[q] = reftra_sw_g0_zrk(zomcc);
            i1[q] = reftra_sw_tblidx(CPPWRF_STD_MIN(rb(500.0), zrk[q] * ztauc));
          }
          continue;
        }
      }
      rb zgcc = (zomcc != rb(0.0)) ? pasya * pomga * ptaua / zomcc : rb(0.0);
      zomcc = (ztauc != rb(0.0)) ? zomcc / ztauc : rb(0.0);

      zea[q] = ztauc / prmu0;
      i0[q] = reftra_sw_tblidx(zea[q]);

      // delta scaling, clear sky
      rb zf = zgcc * zgcc;
      rb zwf = zomcc * zf;
      ztauc = (rb(1.0) - zwf) * ztauc;
      zomcc = (zomcc - zwf) / (rb(1.0) - zwf);
      zgcc = (zgcc - zf) / (rb(1.0) - zf);
      zg[q] = zgcc;
      zt[q] = ztauc;
      zw[q] = zomcc;
      reftra_sw_index(zgcc, prmu0, ztauc, zomcc, i1[q], i2[q]);

      zeb[q] = ztauc / prmu0;
      i3[q] = reftra_sw_tblidx(zeb[q]);
    }
    rb e0[NC], e1[NC], e2[NC], e3[NC];
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      e0[q] = tables.exp_tbl[i0[q]];
      e1[q] = tables.exp_tbl[i1[q]];
      if (!RU || !fast[q]) {
        e2[q] = tables.exp_tbl[i2[q]];
        e3[q] = tables.exp_tbl[i3[q]];
      } else {
        e2[q] = e3[q] = rb(0.0);
      }
    }
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      const int jk = jk0 + q, ikl = klev - 1 - jk;
      if (has_col_cld && cfv[q] == rb(1.0)) any_cld = true;
      const rb zdbtmc = zea[q] <= od_lo ? sw_dbt_poly(zea[q]) : e0[q];
      ztdbtc_nodel = zdbtmc * ztdbtc_nodel;
      if (!SFC || ikl == 0) v.ccdd[ikl][iw] = zincflx * ztdbtc_nodel;
      if (RU && fast[q]) {
        const rb tb1 = e1[q];
        reftra_sw_g0(prmu0, zt[q], zw[q], zdbtmc, zrk[q], [&](rb) { return tb1; }, zref[jk], zrefd[jk], ztra[jk],
                     ztrad[jk]);
        zdbt[jk] = zdbtmc;
      } else {
        if constexpr (RU) all_fast = false;
        reftra_sw_tab(zg[q], prmu0, zt[q], zw[q], e1[q], e2[q], zref[jk], zrefd[jk], ztra[jk], ztrad[jk]);
        zdbt[jk] = zeb[q] <= od_lo ? sw_dbt_poly(zeb[q]) : e3[q];
      }
    }
  };
  {
    int jk0 = 0;
    for (; jk0 + CH <= klev; jk0 += CH) clear_chunk(std::integral_constant<int, CH>{}, jk0);
    for (; jk0 < klev; ++jk0) clear_chunk(std::integral_constant<int, 1>{}, jk0);
  }

  vrtqdr_sw_direct_gather<ML>(klev, zref, zrefd, ztra, ztrad, zdbt, zincflx, v.ccd, v.ccu, iw);

  // a clear subcolumn: the total-sky fluxes are the clear-sky ones (spcvmc_sw copies them), rrtmg_sw_level reads
  // ccu, ccd, ccdd in place of cfu, cfd, cfdd
  v.gcld[iw] = any_cld ? 1 : 0;
  if (!any_cld) return;

  // Cloudy subcolumn: update only cloudy layers in zref/zrefd/ztra/ztrad/zdbt and run total-sky vrtqdr_sw
  rb ztdbt_nodel = rb(1.0);
  if constexpr (!SFC) v.cfdd[klev][iw] = zincflx;
  // kSwReuse with every clear-pass layer fast: a clear layer's exponential is zdbt's (no taur / taug loads, no
  // divisions, no index; the chunk's four gathers still read exp_tbl[0] for it, unused)
  const bool clear_from_zdbt = RU && all_fast;

  auto cloudy_chunk = [&](auto nc, int jk0) {
    constexpr int NC = decltype(nc)::value;
    rb cfv[NC], tr[NC], tg[NC], pta[NC], pas[NC], pom[NC];
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      const int ikl = klev - 1 - (jk0 + q);
      cfv[q] = CSD2(v.cldfmc)[ikl][iw];
      if (!clear_from_zdbt || cfv[q] == rb(1.0)) {
        tr[q] = CSD2(v.taur)[ikl][iw];
        tg[q] = CSD2(v.taug)[ikl][iw];
      } else {
        tr[q] = tg[q] = rb(0.0);
      }
    }
    if (aer) {
#pragma unroll
      for (int q = 0; q < NC; ++q) {
        const int ikl = klev - 1 - (jk0 + q);
        pta[q] = v.aert[ikl][ibm];
        pas[q] = v.aerg[ikl][ibm];
        pom[q] = v.aerw[ikl][ibm];
      }
    } else {
#pragma unroll
      for (int q = 0; q < NC; ++q) {
        pta[q] = rb(0.0);
        pas[q] = rb(0.0);
        pom[q] = rb(1.0);
      }
    }
    rb zea[NC], zeb[NC], zg[NC], zt[NC], zw[NC];
    int i0[NC], i1[NC], i2[NC], i3[NC];
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      const int ikl = klev - 1 - (jk0 + q);
      const rb cf = cfv[q];
      const rb taur_val = tr[q], taug_val = tg[q], ptaua = pta[q], pasya = pas[q], pomga = pom[q];
      rb ztauc = taur_val + taug_val + ptaua;
      zeb[q] = zg[q] = zt[q] = zw[q] = rb(0.0);
      i1[q] = i2[q] = i3[q] = 0;
      if (cf == rb(1.0)) {
        rb taorm = rb(0.0), taucm = rb(0.0), ssacm = rb(1.0), asmcm = rb(0.0);
        cldprmc_sw_elem(inflag, iceflag, liqflag, iw, cf, CSD(v.ciwpth)[ikl], CSD(v.clwpth)[ikl],
                        CSD(v.cswpth)[ikl], CSD(v.reicmc)[ikl], CSD(v.relqmc)[ikl], CSD(v.resnmc)[ikl], rb(0.0),
                        taorm, taucm, ssacm, asmcm, tables);
        rb tauorig = ztauc + taorm;
        zea[q] = tauorig / prmu0;
        i0[q] = reftra_sw_tblidx(zea[q]);

        rb zomcc = taur_val * rb(1.0) + ptaua * pomga;
        rb zgcc;
        if (RU && taur_val >= rb(0.0) && taug_val >= rb(0.0) && ztauc > rb(0.0) && sw_finite(ztauc)) {
          // kSwReuse: zgcc = +0, zomcc in [0, 1]: no delta scaling
          zgcc = rb(0.0);
          zomcc = zomcc / ztauc;
        } else {
          zgcc = (zomcc != rb(0.0)) ? pasya * pomga * ptaua / zomcc : rb(0.0);
          zomcc = (ztauc != rb(0.0)) ? zomcc / ztauc : rb(0.0);
          rb zf = zgcc * zgcc;
          rb zwf = zomcc * zf;
          ztauc = (rb(1.0) - zwf) * ztauc;
          zomcc = (zomcc - zwf) / (rb(1.0) - zwf);
          zgcc = (zgcc - zf) / (rb(1.0) - zf);
        }

        rb ztauo = ztauc + taucm;
        rb zomco = ztauc * zomcc + taucm * ssacm;
        rb zgco = (taucm * ssacm * asmcm + ztauc * zomcc * zgcc) / zomco;
        zomco = zomco / ztauo;
        zg[q] = zgco;
        zt[q] = ztauo;
        zw[q] = zomco;
        reftra_sw_index(zgco, prmu0, ztauo, zomco, i1[q], i2[q]);

        zeb[q] = ztauo / prmu0;
        i3[q] = reftra_sw_tblidx(zeb[q]);
      } else if (clear_from_zdbt) {
        zea[q] = rb(0.0);
        i0[q] = 0;
      } else {
        zea[q] = ztauc / prmu0;
        i0[q] = reftra_sw_tblidx(zea[q]);
      }
    }
    rb e0[NC], e1[NC], e2[NC], e3[NC];
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      e0[q] = tables.exp_tbl[i0[q]];
      e1[q] = tables.exp_tbl[i1[q]];
      e2[q] = tables.exp_tbl[i2[q]];
      e3[q] = tables.exp_tbl[i3[q]];
    }
#pragma unroll
    for (int q = 0; q < NC; ++q) {
      const int jk = jk0 + q, ikl = klev - 1 - jk;
      const rb zdbtm = (clear_from_zdbt && cfv[q] != rb(1.0)) ? zdbt[jk]
                                                               : zea[q] <= od_lo ? sw_dbt_poly(zea[q]) : e0[q];
      ztdbt_nodel = zdbtm * ztdbt_nodel;
      if (!SFC || ikl == 0) v.cfdd[ikl][iw] = zincflx * ztdbt_nodel;
      if (cfv[q] == rb(1.0)) {
        reftra_sw_tab(zg[q], prmu0, zt[q], zw[q], e1[q], e2[q], zref[jk], zrefd[jk], ztra[jk], ztrad[jk]);
        zdbt[jk] = zeb[q] <= od_lo ? sw_dbt_poly(zeb[q]) : e3[q];
      }
    }
  };
  {
    int jk0 = 0;
    for (; jk0 + CH <= klev; jk0 += CH) cloudy_chunk(std::integral_constant<int, CH>{}, jk0);
    for (; jk0 < klev; ++jk0) cloudy_chunk(std::integral_constant<int, 1>{}, jk0);
  }
  vrtqdr_sw_direct_gather<ML>(klev, zref, zrefd, ztra, ztrad, zdbt, zincflx, v.cfd, v.cfu, iw);
}

template <int ML = RRTMG_SW_COL_MAX, int F = 0>
CPPWRF_FORCEINLINE void rrtmg_sw_gpoint_gather(const RrtmgSwCallConfig& c, int iw, const SwViews& v,
                                               const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if constexpr ((F & kSwReuse) != 0) {  // with aerosols: as rrtmg_sw_gpoint
    if (v.aert.p != nullptr) {
      CPPWRF_SW_REUSE_AER((rrtmg_sw_gpoint_gather_impl<ML, (F & ~kSwReuse)>(c, iw, v, tables)));
      return;
    }
  }
  rrtmg_sw_gpoint_gather_impl<ML, F>(c, iw, v, tables);
}
#undef CPPWRF_SW_REUSE_AER

// ---- stage 3: per level: spcvmc_sw's sums, g-points in order ------------------------------------
// SFC (kSwSfcDir, a SwLayout made with sfc): above the surface only fu, fd, cu, cd (the same sums); fddir, cddir,
// uvfd, uvfddir, nifd, nifddir are written at level 0 only
template <bool SFC = false>
CPPWRF_FORCEINLINE void rrtmg_sw_level(int lev, const SwViews& v, const RrtmgSwTables& CPPWRF_RESTRICT tables) {
  if (CSI(v.iscal)[0] == 0) return;
  if constexpr (SFC) {
    if (lev > 0) {
      rb fu = rb(0.0), fd = rb(0.0), cu = rb(0.0), cd = rb(0.0);
      for (int iw = 0; iw < 112; ++iw) {
        const bool cld = CSI(v.gcld)[iw] != 0;
        const rb ccu = CSD2(v.ccu)[lev][iw], ccd = CSD2(v.ccd)[lev][iw];
        fu += cld ? CSD2(v.cfu)[lev][iw] : ccu;
        fd += cld ? CSD2(v.cfd)[lev][iw] : ccd;
        cu += ccu;
        cd += ccd;
      }
      v.fu[lev] = fu; v.fd[lev] = fd; v.cu[lev] = cu; v.cd[lev] = cd;
      return;
    }
  }
  rb fu = rb(0.0), fd = rb(0.0), cu = rb(0.0), cd = rb(0.0), fddir = rb(0.0), cddir = rb(0.0), uvfd = rb(0.0), uvfddir = rb(0.0), nifd = rb(0.0),
         nifddir = rb(0.0);
  int iw = 0;
  for (int ibm = 0; ibm < 14; ++ibm) {
    const int igt = tables.ngc[ibm];
    for (int jg = 0; jg < igt; ++jg, ++iw) {
      const bool cld = CSI(v.gcld)[iw] != 0;
      const rb ccu = CSD2(v.ccu)[lev][iw], ccd = CSD2(v.ccd)[lev][iw], ccdd = CSD2(v.ccdd)[lev][iw];
      const rb cfu = cld ? CSD2(v.cfu)[lev][iw] : ccu, cfd = cld ? CSD2(v.cfd)[lev][iw] : ccd;
      const rb cfdd = cld ? CSD2(v.cfdd)[lev][iw] : ccdd;
      fu += cfu;
      fd += cfd;
      cu += ccu;
      cd += ccd;
      fddir += cfdd;
      cddir += ccdd;
      if (ibm >= 9 && ibm <= 12) {
        uvfd += cfd;
        uvfddir += cfdd;
      } else if (ibm == 13 || ibm <= 8) {
        nifd += cfd;
        nifddir += cfdd;
      }
    }
  }
  v.fu[lev] = fu; v.fd[lev] = fd; v.cu[lev] = cu; v.cd[lev] = cd; v.fddir[lev] = fddir; v.cddir[lev] = cddir;
  v.uvfd[lev] = uvfd; v.uvfddir[lev] = uvfddir; v.nifd[lev] = nifd; v.nifddir[lev] = nifddir;
}

// ---- stage 4: per column ------------------------------------------------------------------------
// surface direct / diffuse fluxes: rrtmg_sw's swdkdir, swdkdif, swdkdirc at level 1 (SWDDIR, SWDDIF, SWDDIRC)
struct SwColumnOut {
  rb gsw, swcf, swupt, swuptc, swdnt, swdntc, swupb, swupbc, swdnb, swdnbc, swvisdir, swvisdif, swnirdir,
      swnirdif, swddir, swddif, swddirc;
};
CPPWRF_FORCEINLINE SwColumnOut rrtmg_sw_finish(const RrtmgSwCallConfig& c, const SwViews& v, CSD pi3d,
                                               SD rthratensw, SD rthratenswc) {
  SwColumnOut o{};
  if (v.iscal[0] == 0) {
    for (int k = 0; k < c.num_levels; ++k) {
      rthratensw[k] = rb(0.0);
      if (rthratenswc.p) rthratenswc[k] = rb(0.0);
    }
    return o;
  }
  const int nlayers = c.nlayers;
  for (int i = 0; i < nlayers; ++i) {
    const rb zdpgcp = c.heatfac / v.pdp[i];
    v.swhrc[i] = ((v.cd[i + 1] - v.cu[i + 1]) - (v.cd[i] - v.cu[i])) * zdpgcp;
    v.swhr[i] = ((v.fd[i + 1] - v.fu[i + 1]) - (v.fd[i] - v.fu[i])) * zdpgcp;
  }
  v.swhrc[nlayers - 1] = rb(0.);
  v.swhr[nlayers - 1] = rb(0.);
  o.gsw = v.fd[0] - v.fu[0];
  o.swcf = (v.fd[nlayers] - v.fu[nlayers]) - (v.cd[nlayers] - v.cu[nlayers]);
  o.swupt = v.fu[nlayers];
  o.swuptc = v.cu[nlayers];
  o.swdnt = v.fd[nlayers];
  o.swdntc = v.cd[nlayers];
  o.swupb = v.fu[0];
  o.swupbc = v.cu[0];
  o.swdnb = v.fd[0];
  o.swdnbc = v.cd[0];
  o.swvisdir = v.uvfddir[0];
  o.swvisdif = v.uvfd[0] - v.uvfddir[0];
  o.swnirdir = v.nifddir[0];
  o.swnirdif = v.nifd[0] - v.nifddir[0];
  o.swddir = v.fddir[0];
  o.swddif = v.fd[0] - v.fddir[0];
  o.swddirc = v.cddir[0];
  for (int k = 0; k < c.num_levels; ++k) {
    rthratensw[k] = (v.swhr[k] / rb(86400.)) / pi3d[k];
    if (rthratenswc.p) rthratenswc[k] = (v.swhrc[k] / rb(86400.)) / pi3d[k];
  }
  return o;
}

}  // namespace cppwrf::phys
