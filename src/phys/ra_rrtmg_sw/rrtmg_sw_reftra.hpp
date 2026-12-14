// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#pragma once

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_tables.hpp"
#include <algorithm>
#include <cmath>

namespace cppwrf::phys {

CPPWRF_FORCEINLINE void reftra_sw_elem(
    bool chk,
    rb zg,
    rb prmuz,
    rb zto1,
    rb zw,
    rb& pref,
    rb& prefd,
    rb& ptra,
    rb& ptrad,
    const RrtmgSwTables& CPPWRF_RESTRICT tables
) {
  constexpr rb tblint = rb(10000.0);
  constexpr rb od_lo = rb(0.06);
  constexpr rb pade = rb(0.278);
  constexpr rb bpade = rb(1.0) / pade;
  constexpr rb zwcrit = rb(0.9999995);
  constexpr rb eps = rb(1.0e-8);

  if (!chk) {
    pref = rb(0.0);
    ptra = rb(1.0);
    prefd = rb(0.0);
    ptrad = rb(1.0);
    return;
  }

  rb zg3 = rb(3.0) * zg;
  // kmodts == 2
  rb zgamma1 = (rb(8.0) - zw * (rb(5.0) + zg3)) * rb(0.25);
  rb zgamma2 = rb(3.0) * (zw * (rb(1.0) - zg)) * rb(0.25);
  rb zgamma3 = (rb(2.0) - zg3 * prmuz) * rb(0.25);
  rb zgamma4 = rb(1.0) - zgamma3;

  rb zwo = rb(0.0);
  rb denom = rb(1.0);
  if (zg != rb(1.0)) {
    rb ratio = zg / (rb(1.0) - zg);
    denom = rb(1.0) - (rb(1.0) - zw) * (ratio * ratio);  // (zg/(1-zg))**2
  }
  if (zw > rb(0.0) && denom != rb(0.0)) {
    zwo = zw / denom;
  }

  if (zwo >= zwcrit) {
    // Conservative scattering
    rb za = zgamma1 * prmuz;
    rb za1 = za - zgamma3;
    rb zgt = zgamma1 * zto1;

    // The operand order of each min(.., 500) is WRF's object code's (gfortran 14.2 -O2 minss / minsd: a NaN returns
    // the source operand; tools/data/varmaxc_*.json.gz): here `minss 500, x`, so a NaN x wins, as std::min(x, 500)
    // returns it; the non-conservative branch's two compile to `minss x, 500`, where the constant wins, as in
    // std::min(500, x). The same in reftra_sw_index / reftra_sw_tab. CPPWRF_STD_MIN: std::min on the host, on the
    // device the same selection (nvcc would fold a plain std::min into PTX min, which drops a NaN operand).
    rb ze1 = CPPWRF_STD_MIN(zto1 / prmuz, rb(500.0));
    rb ze2;
    if (ze1 <= od_lo) {
      ze2 = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
    } else {
      rb tblind = ze1 / (bpade + ze1);
      int itind = static_cast<int>(tblint * tblind + rb(0.5));
      ze2 = tables.exp_tbl[itind];
    }

    pref = (zgt - za1 * (rb(1.0) - ze2)) / (rb(1.0) + zgt);
    ptra = rb(1.0) - pref;

    prefd = zgt / (rb(1.0) + zgt);
    ptrad = rb(1.0) - prefd;

    if (ze2 == rb(1.0)) {
      pref = rb(0.0);
      ptra = rb(1.0);
      prefd = rb(0.0);
      ptrad = rb(1.0);
    }
  } else {
    // Non-conservative scattering
    rb za1 = zgamma1 * zgamma4 + zgamma2 * zgamma3;
    rb za2 = zgamma1 * zgamma3 + zgamma2 * zgamma4;
    rb zrk = std::sqrt(zgamma1 * zgamma1 - zgamma2 * zgamma2);
    rb zrp = zrk * prmuz;
    rb zrp1 = rb(1.0) + zrp;
    rb zrm1 = rb(1.0) - zrp;
    rb zrk2 = rb(2.0) * zrk;
    rb zrpp = rb(1.0) - zrp * zrp;
    rb zrkg = zrk + zgamma1;
    rb zr1 = zrm1 * (za2 + zrk * zgamma3);
    rb zr2 = zrp1 * (za2 - zrk * zgamma3);
    rb zr3 = zrk2 * (zgamma3 - za2 * prmuz);
    rb zr4 = zrpp * zrkg;
    rb zr5 = zrpp * (zrk - zgamma1);
    rb zt1 = zrp1 * (za1 + zrk * zgamma4);
    rb zt2 = zrm1 * (za1 - zrk * zgamma4);
    rb zt3 = zrk2 * (zgamma4 + za1 * prmuz);
    rb zt4 = zr4;
    rb zt5 = zr5;

    rb zbeta = (zgamma1 - zrk) / zrkg;

    rb ze1 = CPPWRF_STD_MIN(rb(500.0), zrk * zto1);
    rb ze2 = CPPWRF_STD_MIN(rb(500.0), zto1 / prmuz);

    rb zem1, zep1, zem2, zep2;
    if (ze1 <= od_lo) {
      zem1 = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
      zep1 = rb(1.0) / zem1;
    } else {
      rb tblind = ze1 / (bpade + ze1);
      int itind = static_cast<int>(tblint * tblind + rb(0.5));
      zem1 = tables.exp_tbl[itind];
      zep1 = rb(1.0) / zem1;
    }

    if (ze2 <= od_lo) {
      zem2 = rb(1.0) - ze2 + rb(0.5) * ze2 * ze2;
      zep2 = rb(1.0) / zem2;
    } else {
      rb tblind = ze2 / (bpade + ze2);
      int itind = static_cast<int>(tblint * tblind + rb(0.5));
      zem2 = tables.exp_tbl[itind];
      zep2 = rb(1.0) / zem2;
    }

    rb zdenr = zr4 * zep1 + zr5 * zem1;
    rb zdent = zt4 * zep1 + zt5 * zem1;
    if (zdenr >= -eps && zdenr <= eps) {
      pref = eps;
      ptra = zem2;
    } else {
      pref = zw * (zr1 * zep1 - zr2 * zem1 - zr3 * zem2) / zdenr;
      ptra = zem2 - zem2 * zw * (zt1 * zep1 - zt2 * zem1 - zt3 * zep2) / zdent;
    }

    rb zemm = zem1 * zem1;
    rb zdend = rb(1.0) / ((rb(1.0) - zbeta * zemm) * zrkg);
    prefd = zgamma2 * (rb(1.0) - zemm) * zdend;
    ptrad = zrk2 * zem1 * zdend;
  }
}

// ---- reftra_sw_elem (chk true) in two parts, for the g-point kernel's layer chunks (CPPWRF_SW_GATHER) ----
// reftra_sw_index: the indices of the table values reftra_sw_elem reads (its statements up to each read; in the
// polynomial branch: index 0, read and not used). Conservative scattering reads at most one value (it1), else up to two (it1: zem1,
// it2: zem2). reftra_sw_tab: reftra_sw_elem's statements with the values read at those indices passed in (tb1 =
// exp_tbl[it1], tb2 = exp_tbl[it2]; ignored in the polynomial branches, which reftra_sw_tab decides again). Both run reftra_sw_elem's statements on the same
// operands (every operation rounded on its own: --fmad=false for the RRTMG batch files, -ffp-contract=off), so the
// indices are the ones reftra_sw_elem computes and reftra_sw_tab returns its bits.
CPPWRF_FORCEINLINE bool reftra_sw_conservative(rb zg, rb zw) {
  constexpr rb zwcrit = rb(0.9999995);
  rb zwo = rb(0.0);
  rb denom = rb(1.0);
  if (zg != rb(1.0)) {
    rb ratio = zg / (rb(1.0) - zg);
    denom = rb(1.0) - (rb(1.0) - zw) * (ratio * ratio);  // (zg/(1-zg))**2
  }
  if (zw > rb(0.0) && denom != rb(0.0)) {
    zwo = zw / denom;
  }
  return zwo >= zwcrit;
}

CPPWRF_FORCEINLINE int reftra_sw_tblidx(rb ze) {
  constexpr rb tblint = rb(10000.0);
  constexpr rb od_lo = rb(0.06);
  constexpr rb bpade = rb(1.0) / rb(0.278);
  if (ze <= od_lo) return 0;
  rb tblind = ze / (bpade + ze);
  return static_cast<int>(tblint * tblind + rb(0.5));
}

CPPWRF_FORCEINLINE void reftra_sw_index(rb zg, rb prmuz, rb zto1, rb zw, int& it1, int& it2) {
  if (reftra_sw_conservative(zg, zw)) {
    it1 = reftra_sw_tblidx(CPPWRF_STD_MIN(zto1 / prmuz, rb(500.0)));
    it2 = 0;
    return;
  }
  rb zg3 = rb(3.0) * zg;
  rb zgamma1 = (rb(8.0) - zw * (rb(5.0) + zg3)) * rb(0.25);
  rb zgamma2 = rb(3.0) * (zw * (rb(1.0) - zg)) * rb(0.25);
  rb zrk = std::sqrt(zgamma1 * zgamma1 - zgamma2 * zgamma2);
  it1 = reftra_sw_tblidx(CPPWRF_STD_MIN(rb(500.0), zrk * zto1));
  it2 = reftra_sw_tblidx(CPPWRF_STD_MIN(rb(500.0), zto1 / prmuz));
}

CPPWRF_FORCEINLINE void reftra_sw_tab(rb zg, rb prmuz, rb zto1, rb zw, rb tb1, rb tb2, rb& pref, rb& prefd, rb& ptra,
                                      rb& ptrad) {
  constexpr rb od_lo = rb(0.06);
  constexpr rb eps = rb(1.0e-8);

  rb zg3 = rb(3.0) * zg;
  // kmodts == 2
  rb zgamma1 = (rb(8.0) - zw * (rb(5.0) + zg3)) * rb(0.25);
  rb zgamma2 = rb(3.0) * (zw * (rb(1.0) - zg)) * rb(0.25);
  rb zgamma3 = (rb(2.0) - zg3 * prmuz) * rb(0.25);
  rb zgamma4 = rb(1.0) - zgamma3;

  if (reftra_sw_conservative(zg, zw)) {
    // Conservative scattering
    rb za = zgamma1 * prmuz;
    rb za1 = za - zgamma3;
    rb zgt = zgamma1 * zto1;

    rb ze1 = CPPWRF_STD_MIN(zto1 / prmuz, rb(500.0));
    rb ze2;
    if (ze1 <= od_lo) {
      ze2 = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
    } else {
      ze2 = tb1;
    }

    pref = (zgt - za1 * (rb(1.0) - ze2)) / (rb(1.0) + zgt);
    ptra = rb(1.0) - pref;

    prefd = zgt / (rb(1.0) + zgt);
    ptrad = rb(1.0) - prefd;

    if (ze2 == rb(1.0)) {
      pref = rb(0.0);
      ptra = rb(1.0);
      prefd = rb(0.0);
      ptrad = rb(1.0);
    }
  } else {
    // Non-conservative scattering
    rb za1 = zgamma1 * zgamma4 + zgamma2 * zgamma3;
    rb za2 = zgamma1 * zgamma3 + zgamma2 * zgamma4;
    rb zrk = std::sqrt(zgamma1 * zgamma1 - zgamma2 * zgamma2);
    rb zrp = zrk * prmuz;
    rb zrp1 = rb(1.0) + zrp;
    rb zrm1 = rb(1.0) - zrp;
    rb zrk2 = rb(2.0) * zrk;
    rb zrpp = rb(1.0) - zrp * zrp;
    rb zrkg = zrk + zgamma1;
    rb zr1 = zrm1 * (za2 + zrk * zgamma3);
    rb zr2 = zrp1 * (za2 - zrk * zgamma3);
    rb zr3 = zrk2 * (zgamma3 - za2 * prmuz);
    rb zr4 = zrpp * zrkg;
    rb zr5 = zrpp * (zrk - zgamma1);
    rb zt1 = zrp1 * (za1 + zrk * zgamma4);
    rb zt2 = zrm1 * (za1 - zrk * zgamma4);
    rb zt3 = zrk2 * (zgamma4 + za1 * prmuz);
    rb zt4 = zr4;
    rb zt5 = zr5;

    rb zbeta = (zgamma1 - zrk) / zrkg;

    rb ze1 = CPPWRF_STD_MIN(rb(500.0), zrk * zto1);
    rb ze2 = CPPWRF_STD_MIN(rb(500.0), zto1 / prmuz);

    rb zem1, zep1, zem2, zep2;
    if (ze1 <= od_lo) {
      zem1 = rb(1.0) - ze1 + rb(0.5) * ze1 * ze1;
      zep1 = rb(1.0) / zem1;
    } else {
      zem1 = tb1;
      zep1 = rb(1.0) / zem1;
    }

    if (ze2 <= od_lo) {
      zem2 = rb(1.0) - ze2 + rb(0.5) * ze2 * ze2;
      zep2 = rb(1.0) / zem2;
    } else {
      zem2 = tb2;
      zep2 = rb(1.0) / zem2;
    }

    rb zdenr = zr4 * zep1 + zr5 * zem1;
    rb zdent = zt4 * zep1 + zt5 * zem1;
    if (zdenr >= -eps && zdenr <= eps) {
      pref = eps;
      ptra = zem2;
    } else {
      pref = zw * (zr1 * zep1 - zr2 * zem1 - zr3 * zem2) / zdenr;
      ptra = zem2 - zem2 * zw * (zt1 * zep1 - zt2 * zem1 - zt3 * zep2) / zdent;
    }

    rb zemm = zem1 * zem1;
    rb zdend = rb(1.0) / ((rb(1.0) - zbeta * zemm) * zrkg);
    prefd = zgamma2 * (rb(1.0) - zemm) * zdend;
    ptrad = zrk2 * zem1 * zdend;
  }
}

}  // namespace cppwrf::phys
