// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#pragma once

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_common/strided.hpp"

namespace cppwrf::phys {

// vrtqdr_sw for one g-point. ptdbt (the direct beam transmittance from the TOA down to each level) is formed here
// as the callers did (ptdbt[0] = 1, ptdbt[jk + 1] = pdbt[jk] * ptdbt[jk]), and the downward pass and the level fluxes
// run as one loop over jk with ztdn[jk], prdnd[jk], ptdbt[jk] in registers: each value has the same operands and the
// same operations in the same order as WRF's three separate loops (only the stack arrays are gone).
template <int ML>
CPPWRF_FORCEINLINE void vrtqdr_sw_direct(
    int klev,
    const rb* pref,       // (klev+1)
    const rb* prefd,      // (klev+1)
    const rb* ptra,       // (klev+1)
    const rb* ptrad,      // (klev+1)
    const rb* pdbt,       // (klev+1)
    rb zincflx,
    SD2 pfd_out,
    SD2 pfu_out,
    int iw
) {
  rb prup[ML + 1], prupd[ML + 1];

  // Link lowest layer with surface
  rb zreflect = rb(1.0) / (rb(1.0) - prefd[klev] * prefd[klev - 1]);
  prup[klev - 1] = pref[klev - 1] + (ptrad[klev - 1] *
      ((ptra[klev - 1] - pdbt[klev - 1]) * prefd[klev] +
       pdbt[klev - 1] * pref[klev])) * zreflect;
  prupd[klev - 1] = prefd[klev - 1] + ptrad[klev - 1] * ptrad[klev - 1] *
      prefd[klev] * zreflect;

  // Pass from bottom to top
  for (int ikx = klev - 2; ikx >= 0; --ikx) {
    int ikp = ikx + 1;
    zreflect = rb(1.0) / (rb(1.0) - prupd[ikp] * prefd[ikx]);
    prup[ikx] = pref[ikx] + (ptrad[ikx] *
        ((ptra[ikx] - pdbt[ikx]) * prupd[ikp] +
         pdbt[ikx] * prup[ikp])) * zreflect;
    prupd[ikx] = prefd[ikx] + ptrad[ikx] * ptrad[ikx] *
        prupd[ikp] * zreflect;
  }
  prup[klev] = pref[klev];
  prupd[klev] = prefd[klev];

  // Upper boundary conditions: ztdn(1) = 1, prdnd(1) = 0, ptdbt(1) = 1
  rb ztdn = rb(1.0), prdnd = rb(0.0), ptdbt = rb(1.0);
  for (int jk = 0; jk <= klev; ++jk) {
    // Up- and down-welling fluxes at level jk
    const int ikl = klev - jk;
    const rb zrf = rb(1.0) / (rb(1.0) - prdnd * prupd[jk]);
    rb pfu = (ptdbt * prup[jk] +
        (ztdn - ptdbt) * prupd[jk]) * zrf;
    rb pfd = ptdbt + (ztdn - ptdbt +
        ptdbt * prup[jk] * prdnd) * zrf;
    pfu_out[ikl][iw] = zincflx * pfu;
    pfd_out[ikl][iw] = zincflx * pfd;
    if (jk == klev) break;
    // Pass from top to bottom: level jk + 1 (ztdn(2) = ptra(1), prdnd(2) = prefd(1))
    rb ztdn_n, prdnd_n;
    if (jk == 0) {
      ztdn_n = ptra[0];
      prdnd_n = prefd[0];
    } else {
      zreflect = rb(1.0) / (rb(1.0) - prefd[jk] * prdnd);
      ztdn_n = ptdbt * ptra[jk] +
          (ptrad[jk] * ((ztdn - ptdbt) +
           ptdbt * pref[jk] * prdnd)) * zreflect;
      prdnd_n = prefd[jk] + ptrad[jk] * ptrad[jk] *
          prdnd * zreflect;
    }
    ztdn = ztdn_n;
    prdnd = prdnd_n;
    ptdbt = pdbt[jk] * ptdbt;  // the callers' ztdbt(jk + 1) = zdbt(jk) * ztdbt(jk)
  }
}

// vrtqdr_sw_direct (the same pfd_out / pfu_out, bit for bit) with the levels in chunks of VRTQDR_CH: each chunk's
// inputs (the reflectances / transmittances of its levels, from the caller's stack arrays) are loaded first and kept in
// registers, then the chunk's levels run vrtqdr_sw_direct's statements in its order with the previous level's prup /
// prupd (bottom-up pass) or ztdn / prdnd / ptdbt (top-down pass) in registers; the levels after the last whole chunk
// run the same statements one at a time. Every value has the operands and operations of vrtqdr_sw_direct.
constexpr int VRTQDR_CH = 4;
template <int ML>
CPPWRF_FORCEINLINE void vrtqdr_sw_direct_gather(
    int klev,
    const rb* pref,       // (klev+1)
    const rb* prefd,      // (klev+1)
    const rb* ptra,       // (klev+1)
    const rb* ptrad,      // (klev+1)
    const rb* pdbt,       // (klev+1)
    rb zincflx,
    SD2 pfd_out,
    SD2 pfu_out,
    int iw
) {
  constexpr int CH = VRTQDR_CH;
  rb prup[ML + 1], prupd[ML + 1];

  // Link lowest layer with surface
  rb zreflect = rb(1.0) / (rb(1.0) - prefd[klev] * prefd[klev - 1]);
  rb up = pref[klev - 1] + (ptrad[klev - 1] *
      ((ptra[klev - 1] - pdbt[klev - 1]) * prefd[klev] +
       pdbt[klev - 1] * pref[klev])) * zreflect;
  rb upd = prefd[klev - 1] + ptrad[klev - 1] * ptrad[klev - 1] *
      prefd[klev] * zreflect;
  prup[klev - 1] = up;
  prupd[klev - 1] = upd;

  // Pass from bottom to top: levels ikx, ikx - 1, ..., ikx - CH + 1 per chunk
  int ikx = klev - 2;
  for (; ikx - (CH - 1) >= 0; ikx -= CH) {
    rb r[CH], rd[CH], t[CH], td[CH], db[CH];
#pragma unroll
    for (int q = 0; q < CH; ++q) {
      r[q] = pref[ikx - q];
      rd[q] = prefd[ikx - q];
      t[q] = ptra[ikx - q];
      td[q] = ptrad[ikx - q];
      db[q] = pdbt[ikx - q];
    }
#pragma unroll
    for (int q = 0; q < CH; ++q) {
      zreflect = rb(1.0) / (rb(1.0) - upd * rd[q]);
      const rb nu = r[q] + (td[q] *
          ((t[q] - db[q]) * upd +
           db[q] * up)) * zreflect;
      const rb nud = rd[q] + td[q] * td[q] *
          upd * zreflect;
      up = nu;
      upd = nud;
      prup[ikx - q] = up;
      prupd[ikx - q] = upd;
    }
  }
  for (; ikx >= 0; --ikx) {
    zreflect = rb(1.0) / (rb(1.0) - upd * prefd[ikx]);
    const rb nu = pref[ikx] + (ptrad[ikx] *
        ((ptra[ikx] - pdbt[ikx]) * upd +
         pdbt[ikx] * up)) * zreflect;
    const rb nud = prefd[ikx] + ptrad[ikx] * ptrad[ikx] *
        upd * zreflect;
    up = nu;
    upd = nud;
    prup[ikx] = up;
    prupd[ikx] = upd;
  }
  prup[klev] = pref[klev];
  prupd[klev] = prefd[klev];

  // Upper boundary conditions: ztdn(1) = 1, prdnd(1) = 0, ptdbt(1) = 1
  rb ztdn = rb(1.0), prdnd = rb(0.0), ptdbt = rb(1.0);
  // level jk: the fluxes, then (jk < klev) the pass from top to bottom to level jk + 1
  auto level = [&](int jk, rb pu, rb pud, rb r, rb rd, rb t, rb td, rb db) {
    const int ikl = klev - jk;
    const rb zrf = rb(1.0) / (rb(1.0) - prdnd * pud);
    rb pfu = (ptdbt * pu +
        (ztdn - ptdbt) * pud) * zrf;
    rb pfd = ptdbt + (ztdn - ptdbt +
        ptdbt * pu * prdnd) * zrf;
    pfu_out[ikl][iw] = zincflx * pfu;
    pfd_out[ikl][iw] = zincflx * pfd;
    if (jk == klev) return;
    rb ztdn_n, prdnd_n;
    if (jk == 0) {
      ztdn_n = t;
      prdnd_n = rd;
    } else {
      zreflect = rb(1.0) / (rb(1.0) - rd * prdnd);
      ztdn_n = ptdbt * t +
          (td * ((ztdn - ptdbt) +
           ptdbt * r * prdnd)) * zreflect;
      prdnd_n = rd + td * td *
          prdnd * zreflect;
    }
    ztdn = ztdn_n;
    prdnd = prdnd_n;
    ptdbt = db * ptdbt;  // the callers' ztdbt(jk + 1) = zdbt(jk) * ztdbt(jk)
  };
  int jk = 0;
  for (; jk + CH - 1 <= klev; jk += CH) {
    rb pu[CH], pud[CH], r[CH], rd[CH], t[CH], td[CH], db[CH];
#pragma unroll
    for (int q = 0; q < CH; ++q) {
      pu[q] = prup[jk + q];
      pud[q] = prupd[jk + q];
      r[q] = pref[jk + q];
      rd[q] = prefd[jk + q];
      t[q] = ptra[jk + q];
      td[q] = ptrad[jk + q];
      db[q] = pdbt[jk + q];
    }
#pragma unroll
    for (int q = 0; q < CH; ++q) level(jk + q, pu[q], pud[q], r[q], rd[q], t[q], td[q], db[q]);
  }
  for (; jk <= klev; ++jk) level(jk, prup[jk], prupd[jk], pref[jk], prefd[jk], ptra[jk], ptrad[jk], pdbt[jk]);
}

}  // namespace cppwrf::phys
