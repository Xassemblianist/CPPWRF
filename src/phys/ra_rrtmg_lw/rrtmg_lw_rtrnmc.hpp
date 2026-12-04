// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#pragma once
// WRF rrtmg_lw rtrnmc (McICA radiative transfer), split into independent pieces so that a GPU can
// run every band and every level of a column in parallel with the same arithmetic as WRF:
//   rrtmg_lw_secdiff        per column: diffusivity angles (16 bands) from pwvcm
//   rrtmg_lw_icldlyr        per layer : cloudy layer flag (any McICA subcolumn cloudy)
//   rrtmg_lw_band           per band  : rtrnmc's g-point loop of one band (sweeps, band sums per level)
//   rrtmg_lw_accum          per level : the band sums in band order
//   rrtmg_lw_heating        per column: heating rates from the net fluxes
// Composed in order for one column they reproduce rtrnmc bit for bit.
#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_common/strided.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw_tables.hpp"
#include <algorithm>
#include <cmath>

namespace cppwrf::phys {

constexpr int RRTMG_LW_SWEEP_MAX = 128;  // layers of one column (stack arrays of rrtmg_lw_sweep)

CPPWRF_HD inline void rrtmg_lw_secdiff(rb pwvcm, SD secdiff) {
  const rb a0[16] = {rb(1.66), rb(1.55), rb(1.58), rb(1.66), rb(1.54), rb(1.454), rb(1.89), rb(1.33),
                         rb(1.668), rb(1.66), rb(1.66), rb(1.66), rb(1.66), rb(1.66), rb(1.66), rb(1.66)};
  const rb a1[16] = {rb(0.00), rb(0.25), rb(0.22), rb(0.00), rb(0.13), rb(0.446), -rb(0.10), rb(0.40),
                         -rb(0.006), rb(0.00), rb(0.00), rb(0.00), rb(0.00), rb(0.00), rb(0.00), rb(0.00)};
  const rb a2[16] = {rb(0.00), -rb(12.0), -rb(11.7), rb(0.00), -rb(0.72), -rb(0.243), rb(0.19), -rb(0.062),
                         rb(0.414), rb(0.00), rb(0.00), rb(0.00), rb(0.00), rb(0.00), rb(0.00), rb(0.00)};
  for (int ibnd = 0; ibnd < 16; ++ibnd) {
    if (ibnd == 0 || ibnd == 3 || ibnd >= 9) {
      secdiff[ibnd] = rb(1.66);
    } else {
      rb s = a0[ibnd] + a1[ibnd] * libm::exp(a2[ibnd] * pwvcm);
      if (s > rb(1.80)) s = rb(1.80);
      if (s < rb(1.50)) s = rb(1.50);
      secdiff[ibnd] = s;
    }
  }
}

// icldlyr for layers [lay0, lay1)
CPPWRF_FORCEINLINE void rrtmg_lw_icldlyr(CSD2 cldfmc, SI icldlyr, int lay0, int lay1) {
  for (int lay = lay0; lay < lay1; ++lay) {
    int c = 0;
    for (int ig = 0; ig < 140; ++ig)
      if (cldfmc[ig][lay] == rb(1.0)) c = 1;
    icldlyr[lay] = c;
  }
}

// One g-point igc (of band iband) of rtrnmc: its down and up sweeps. The radiances the sweeps add to the band sums
// go to `out` per level, in the order of the sweeps:
//   out.down(l, radld, radclrd, iclddn)  the bottom of layer l (rtrnmc's lev - 1), iclddn after layer l
//   out.up(lev, radlu, radclru, iclddn)  level lev = 0..nlayers, iclddn at the end of the down sweep
// CLEAR_COL: a column without cloudy layers (rtrnmc's iclddn stays 0; radclrd = radld, radclru = radlu).
// A2 (CSD2 or SD2): the g-point's arrays; each element of fracs, taut is read once, at its layer of the down sweep,
// cldfmc's at its layer of each sweep, so `out` may overwrite them after (the GPU batch's in-place store).
template <int MAX_LAY, bool CLEAR_COL, class A2, class Out>
CPPWRF_FORCEINLINE void rrtmg_lw_gpoint(int nlayers, int iband, int igc, CSD secdiff, rb reflect, rb pbnd,
                                        A2 cldfmc, A2 taucmc, CSD2 planklay, CSD2 planklev, A2 fracs, A2 taut,
                                        CSI icldlyr, const RrtmgLwTables& CPPWRF_RESTRICT tables, Out& out) {
  constexpr rb rec_6 = rb(0.166667);
  constexpr rb bpade = rb(1.0) / rb(0.278);
  constexpr rb tblint = rb(10000.0);
  const rb sd = secdiff[iband];

  if constexpr (CLEAR_COL) {
    rb atrans[MAX_LAY], bbugas[MAX_LAY];
    {
      rb radld = rb(0.0);
      rb plfrac0 = rb(0.0);
      for (int lev = nlayers; lev >= 1; --lev) {
        int lay = lev - 1;
        rb plfrac = fracs[lay][igc];
        rb blay = planklay[lay][iband];
        rb dplankup = planklev[lev][iband] - blay;
        rb dplankdn = planklev[lev - 1][iband] - blay;
        rb odepth = sd * taut[lay][igc];
        if (odepth < rb(0.0)) odepth = rb(0.0);
        rb bbd = rb(0.0);
        if (odepth <= rb(0.06)) {
          atrans[lay] = odepth - rb(0.5) * odepth * odepth;
          rb odepth_rec = rec_6 * odepth;
          bbd = plfrac * (blay + dplankdn * odepth_rec);
          bbugas[lay] = plfrac * (blay + dplankup * odepth_rec);
        } else {
          rb tblind = odepth / (bpade + odepth);
          int itr = static_cast<int>(tblint * tblind + rb(0.5));
          rb transc = tables.exp_tbl[itr];
          atrans[lay] = rb(1.0) - transc;
          rb tausfac = tables.tfn_tbl[itr];
          bbd = plfrac * (blay + tausfac * dplankdn);
          bbugas[lay] = plfrac * (blay + tausfac * dplankup);
        }
        radld = radld + (bbd - radld) * atrans[lay];
        if (lay == 0) plfrac0 = plfrac;
        out.down(lev - 1, radld, radld, 0);
      }

      rb rad0 = plfrac0 * pbnd;  // fracs[0][igc] * pbnd
      rb radlu = rad0 + reflect * radld;
      out.up(0, radlu, radlu, 0);

      for (int lev = 1; lev <= nlayers; ++lev) {
        int lay = lev - 1;
        radlu = radlu + (bbugas[lay] - radlu) * atrans[lay];
        out.up(lev, radlu, radlu, 0);
      }
    }
  } else {
    rb atrans[MAX_LAY], bbugas[MAX_LAY], bbutot_atot[MAX_LAY], efcl[MAX_LAY];
    {
      rb radld = rb(0.0);
      rb radclrd = rb(0.0);
      rb plfrac0 = rb(0.0);
      int iclddn = 0;

      for (int lev = nlayers; lev >= 1; --lev) {
        int lay = lev - 1;
        rb plfrac = fracs[lay][igc];
        rb blay = planklay[lay][iband];
        rb dplankup = planklev[lev][iband] - blay;
        rb dplankdn = planklev[lev - 1][iband] - blay;
        rb odepth = sd * taut[lay][igc];
        if (odepth < rb(0.0)) odepth = rb(0.0);

        rb bbd = rb(0.0);

        if (icldlyr[lay] == 1) {
          iclddn = 1;
          rb odcld = rb(0.0);
          rb efcl_lay = rb(0.0);
          const rb cf = cldfmc[igc][lay];
          if (cf == rb(1.0)) {
            odcld = secdiff[tables.ngb[igc] - 1] * taucmc[igc][lay];
            rb transcld = libm::exp(-odcld);
            rb abscld = rb(1.0) - transcld;
            efcl_lay = abscld * cf;
          }
          efcl[lay] = efcl_lay;
          rb odtot = odepth + odcld;
          rb atot_lay, bbutot_lay;
          if (odtot < rb(0.06)) {
            atrans[lay] = odepth - rb(0.5) * odepth * odepth;
            rb odepth_rec = rec_6 * odepth;
            rb gassrc = plfrac * (blay + dplankdn * odepth_rec) * atrans[lay];

            atot_lay = odtot - rb(0.5) * odtot * odtot;
            rb odtot_rec = rec_6 * odtot;
            rb bbdtot = plfrac * (blay + dplankdn * odtot_rec);
            bbd = plfrac * (blay + dplankdn * odepth_rec);

            radld = radld - radld * (atrans[lay] + efcl_lay * (rb(1.0) - atrans[lay])) +
                    gassrc + cf * (bbdtot * atot_lay - gassrc);

            bbugas[lay] = plfrac * (blay + dplankup * odepth_rec);
            bbutot_lay = plfrac * (blay + dplankup * odtot_rec);
          } else if (odepth <= rb(0.06)) {
            atrans[lay] = odepth - rb(0.5) * odepth * odepth;
            rb odepth_rec = rec_6 * odepth;
            rb gassrc = plfrac * (blay + dplankdn * odepth_rec) * atrans[lay];

            rb tblind = odtot / (bpade + odtot);
            int ittot = static_cast<int>(tblint * tblind + rb(0.5));
            rb tfactot = tables.tfn_tbl[ittot];
            rb bbdtot = plfrac * (blay + tfactot * dplankdn);
            bbd = plfrac * (blay + dplankdn * odepth_rec);
            atot_lay = rb(1.0) - tables.exp_tbl[ittot];

            radld = radld - radld * (atrans[lay] + efcl_lay * (rb(1.0) - atrans[lay])) +
                    gassrc + cf * (bbdtot * atot_lay - gassrc);

            bbugas[lay] = plfrac * (blay + dplankup * odepth_rec);
            bbutot_lay = plfrac * (blay + tfactot * dplankup);
          } else {
            rb tblind = odepth / (bpade + odepth);
            int itgas = static_cast<int>(tblint * tblind + rb(0.5));
            odepth = tables.tau_tbl[itgas];
            atrans[lay] = rb(1.0) - tables.exp_tbl[itgas];
            rb tfacgas = tables.tfn_tbl[itgas];
            rb gassrc = atrans[lay] * plfrac * (blay + tfacgas * dplankdn);

            odtot = odepth + odcld;
            tblind = odtot / (bpade + odtot);
            int ittot = static_cast<int>(tblint * tblind + rb(0.5));
            rb tfactot = tables.tfn_tbl[ittot];
            rb bbdtot = plfrac * (blay + tfactot * dplankdn);
            bbd = plfrac * (blay + tfacgas * dplankdn);
            atot_lay = rb(1.0) - tables.exp_tbl[ittot];

            radld = radld - radld * (atrans[lay] + efcl_lay * (rb(1.0) - atrans[lay])) +
                    gassrc + cf * (bbdtot * atot_lay - gassrc);

            bbugas[lay] = plfrac * (blay + tfacgas * dplankup);
            bbutot_lay = plfrac * (blay + tfactot * dplankup);
          }
          bbutot_atot[lay] = bbutot_lay * atot_lay;
        } else {
          if (odepth <= rb(0.06)) {
            atrans[lay] = odepth - rb(0.5) * odepth * odepth;
            rb odepth_rec = rec_6 * odepth;
            bbd = plfrac * (blay + dplankdn * odepth_rec);
            bbugas[lay] = plfrac * (blay + dplankup * odepth_rec);
          } else {
            rb tblind = odepth / (bpade + odepth);
            int itr = static_cast<int>(tblint * tblind + rb(0.5));
            rb transc = tables.exp_tbl[itr];
            atrans[lay] = rb(1.0) - transc;
            rb tausfac = tables.tfn_tbl[itr];
            bbd = plfrac * (blay + tausfac * dplankdn);
            bbugas[lay] = plfrac * (blay + tausfac * dplankup);
          }
          radld = radld + (bbd - radld) * atrans[lay];
        }

        if (iclddn == 1) radclrd = radclrd + (bbd - radclrd) * atrans[lay];
        else radclrd = radld;
        if (lay == 0) plfrac0 = plfrac;
        out.down(lev - 1, radld, radclrd, iclddn);
      }

      rb rad0 = plfrac0 * pbnd;  // fracs[0][igc] * pbnd
      rb radlu = rad0 + reflect * radld;
      rb radclru = rad0 + reflect * radclrd;
      out.up(0, radlu, radclru, iclddn);

      for (int lev = 1; lev <= nlayers; ++lev) {
        int lay = lev - 1;
        if (icldlyr[lay] == 1) {
          rb gassrc = bbugas[lay] * atrans[lay];
          radlu = radlu - radlu * (atrans[lay] + efcl[lay] * (rb(1.0) - atrans[lay])) +
                  gassrc + cldfmc[igc][lay] * (bbutot_atot[lay] - gassrc);
        } else {
          radlu = radlu + (bbugas[lay] - radlu) * atrans[lay];
        }

        if (iclddn == 1) radclru = radclru + (bbugas[lay] - radclru) * atrans[lay];
        else radclru = radlu;
        out.up(lev, radlu, radclru, iclddn);
      }
    }
  }
}

// rtrnmc's band sums of one column (urad, drad, clrurad, clrdrad of one band): what each g-point's sweeps add,
// and below the first cloud (iclddn = 0) clrdrad = drad, clrurad = urad (level 0: clrurad adds radclru)
struct LwBandAcc {
  SD urad, drad, clrurad, clrdrad;
  CPPWRF_FORCEINLINE void down(int l, rb radld, rb radclrd, int iclddn) const {
    drad[l] += radld;
    if (iclddn == 1) clrdrad[l] += radclrd;
    else clrdrad[l] = drad[l];
  }
  CPPWRF_FORCEINLINE void up(int lev, rb radlu, rb radclru, int iclddn) const {
    urad[lev] += radlu;
    if (lev == 0 || iclddn == 1) clrurad[lev] += radclru;
    else clrurad[lev] = urad[lev];
  }
};
// the clear column's sums: the clear-sky sums are copied at the end (rtrnmc's clrdrad = drad, clrurad = urad)
struct LwBandAccClear {
  SD urad, drad;
  CPPWRF_FORCEINLINE void down(int l, rb radld, rb, int) const { drad[l] += radld; }
  CPPWRF_FORCEINLINE void up(int lev, rb radlu, rb, int) const { urad[lev] += radlu; }
};

template <int MAX_LAY, bool CLEAR_COL>
CPPWRF_FORCEINLINE void rrtmg_lw_band_impl(int nlayers, int iband, CSD secdiff, CSD semiss, CSD2 cldfmc, CSD2 taucmc,
                                           CSD2 planklay, CSD2 planklev, CSD plankbnd, CSD2 fracs, CSD2 taut,
                                           CSI icldlyr, SD2 bu, SD2 bd, SD2 bcu, SD2 bcd,
                                           const RrtmgLwTables& CPPWRF_RESTRICT tables) {
  const SD urad = bu[iband], drad = bd[iband], clrurad = bcu[iband], clrdrad = bcd[iband];
  for (int lev = 0; lev <= nlayers; ++lev) {
    urad[lev] = rb(0.0); drad[lev] = rb(0.0);
    if constexpr (!CLEAR_COL) {
      clrurad[lev] = rb(0.0); clrdrad[lev] = rb(0.0);
    }
  }
  const rb reflect = rb(1.0) - semiss[iband];
  const rb pbnd = plankbnd[iband];
  const int igc0 = iband == 0 ? 0 : tables.ngs[iband - 1];
  const int igc1 = tables.ngs[iband];

  if constexpr (CLEAR_COL) {
    LwBandAccClear acc{urad, drad};
    for (int igc = igc0; igc < igc1; ++igc)
      rrtmg_lw_gpoint<MAX_LAY, true, CSD2>(nlayers, iband, igc, secdiff, reflect, pbnd, cldfmc, taucmc, planklay, planklev,
                                     fracs, taut, icldlyr, tables, acc);
    for (int lev = 0; lev <= nlayers; ++lev) {
      clrdrad[lev] = drad[lev];
      clrurad[lev] = urad[lev];
    }
  } else {
    LwBandAcc acc{urad, drad, clrurad, clrdrad};
    for (int igc = igc0; igc < igc1; ++igc)
      rrtmg_lw_gpoint<MAX_LAY, false, CSD2>(nlayers, iband, igc, secdiff, reflect, pbnd, cldfmc, taucmc, planklay,
                                      planklev, fracs, taut, icldlyr, tables, acc);
  }
}

// One band of rtrnmc's band loop (iband 0..15): its g-points in order, down and up sweeps, the
// band sums urad/drad/clrurad/clrdrad of every level (bu/bd/bcu/bcd [16][nlayers + 1]) with WRF's
// clear-sky assignments (clrdrad = drad, clrurad = urad below the first cloud).
template <int MAX_LAY = RRTMG_LW_SWEEP_MAX>
CPPWRF_FORCEINLINE void rrtmg_lw_band(int nlayers, int iband, CSD secdiff, CSD semiss, CSD2 cldfmc, CSD2 taucmc,
                                      CSD2 planklay, CSD2 planklev, CSD plankbnd, CSD2 fracs, CSD2 taut, CSI icldlyr,
                                      SD2 bu, SD2 bd, SD2 bcu, SD2 bcd, const RrtmgLwTables& CPPWRF_RESTRICT tables,
                                      bool clear_col = false) {
  const bool fast_clear = CPPWRF_WARP_ALL(clear_col);
  if (fast_clear)
    rrtmg_lw_band_impl<MAX_LAY, true>(nlayers, iband, secdiff, semiss, cldfmc, taucmc, planklay, planklev, plankbnd,
                                      fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);
  else
    rrtmg_lw_band_impl<MAX_LAY, false>(nlayers, iband, secdiff, semiss, cldfmc, taucmc, planklay, planklev, plankbnd,
                                       fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);
}

// ---- rtrnmc per (column, band) with the levels outer (the GPU batch's CPPWRF_LW_BANDSWEEP form) ----
// The terms of layer lay for g-point igc, as rrtmg_lw_gpoint computes them (the same statements): atrans, bbd and
// bbugas of every layer; for a cloudy layer (icldlyr == 1) also gassrc (the down sweep's), bbdtot, atot, efcl, cf and
// bbutot_atot. A pure function of the inputs: both sweeps call it, and the second call returns the bits the first
// returned (every operation rounded on its own: -ffp-contract=off, --fmad=false for the RRTMG files).
struct LwLayerTerms {
  rb atrans, bbd, bbugas;
  rb gassrc, bbdtot, atot, efcl, cf, bbutot_atot;
};
CPPWRF_FORCEINLINE LwLayerTerms lw_layer_terms(bool cloudy, int lay, int igc, rb sd, rb plfrac, rb blay, rb dplankup,
                                               rb dplankdn, rb taut_v, CSD secdiff, CSD2 cldfmc, CSD2 taucmc,
                                               const RrtmgLwTables& CPPWRF_RESTRICT tables) {
  constexpr rb rec_6 = rb(0.166667);
  constexpr rb bpade = rb(1.0) / rb(0.278);
  constexpr rb tblint = rb(10000.0);
  LwLayerTerms t;
  rb odepth = sd * taut_v;
  if (odepth < rb(0.0)) odepth = rb(0.0);
  if (cloudy) {
    rb odcld = rb(0.0);
    rb efcl_lay = rb(0.0);
    const rb cf = cldfmc[igc][lay];
    if (cf == rb(1.0)) {
      odcld = secdiff[tables.ngb[igc] - 1] * taucmc[igc][lay];
      rb transcld = libm::exp(-odcld);
      rb abscld = rb(1.0) - transcld;
      efcl_lay = abscld * cf;
    }
    t.efcl = efcl_lay;
    t.cf = cf;
    rb odtot = odepth + odcld;
    rb atot_lay, bbutot_lay;
    if (odtot < rb(0.06)) {
      t.atrans = odepth - rb(0.5) * odepth * odepth;
      rb odepth_rec = rec_6 * odepth;
      t.gassrc = plfrac * (blay + dplankdn * odepth_rec) * t.atrans;

      atot_lay = odtot - rb(0.5) * odtot * odtot;
      rb odtot_rec = rec_6 * odtot;
      t.bbdtot = plfrac * (blay + dplankdn * odtot_rec);
      t.bbd = plfrac * (blay + dplankdn * odepth_rec);

      t.bbugas = plfrac * (blay + dplankup * odepth_rec);
      bbutot_lay = plfrac * (blay + dplankup * odtot_rec);
    } else if (odepth <= rb(0.06)) {
      t.atrans = odepth - rb(0.5) * odepth * odepth;
      rb odepth_rec = rec_6 * odepth;
      t.gassrc = plfrac * (blay + dplankdn * odepth_rec) * t.atrans;

      rb tblind = odtot / (bpade + odtot);
      int ittot = static_cast<int>(tblint * tblind + rb(0.5));
      rb tfactot = tables.tfn_tbl[ittot];
      t.bbdtot = plfrac * (blay + tfactot * dplankdn);
      t.bbd = plfrac * (blay + dplankdn * odepth_rec);
      atot_lay = rb(1.0) - tables.exp_tbl[ittot];

      t.bbugas = plfrac * (blay + dplankup * odepth_rec);
      bbutot_lay = plfrac * (blay + tfactot * dplankup);
    } else {
      rb tblind = odepth / (bpade + odepth);
      int itgas = static_cast<int>(tblint * tblind + rb(0.5));
      odepth = tables.tau_tbl[itgas];
      t.atrans = rb(1.0) - tables.exp_tbl[itgas];
      rb tfacgas = tables.tfn_tbl[itgas];
      t.gassrc = t.atrans * plfrac * (blay + tfacgas * dplankdn);

      odtot = odepth + odcld;
      tblind = odtot / (bpade + odtot);
      int ittot = static_cast<int>(tblint * tblind + rb(0.5));
      rb tfactot = tables.tfn_tbl[ittot];
      t.bbdtot = plfrac * (blay + tfactot * dplankdn);
      t.bbd = plfrac * (blay + tfacgas * dplankdn);
      atot_lay = rb(1.0) - tables.exp_tbl[ittot];

      t.bbugas = plfrac * (blay + tfacgas * dplankup);
      bbutot_lay = plfrac * (blay + tfactot * dplankup);
    }
    t.atot = atot_lay;
    t.bbutot_atot = bbutot_lay * atot_lay;
  } else {
    t.gassrc = t.bbdtot = t.atot = t.efcl = t.cf = t.bbutot_atot = rb(0.0);
    if (odepth <= rb(0.06)) {
      t.atrans = odepth - rb(0.5) * odepth * odepth;
      rb odepth_rec = rec_6 * odepth;
      t.bbd = plfrac * (blay + dplankdn * odepth_rec);
      t.bbugas = plfrac * (blay + dplankup * odepth_rec);
    } else {
      rb tblind = odepth / (bpade + odepth);
      int itr = static_cast<int>(tblint * tblind + rb(0.5));
      rb transc = tables.exp_tbl[itr];
      t.atrans = rb(1.0) - transc;
      rb tausfac = tables.tfn_tbl[itr];
      t.bbd = plfrac * (blay + tausfac * dplankdn);
      t.bbugas = plfrac * (blay + tausfac * dplankup);
    }
  }
  return t;
}

// One band of rtrnmc (what rrtmg_lw_band computes, bu / bd / bcu / bcd of the band, bit for bit) with the levels
// outer and the band's g-points inner: each g-point's radiances (radld, radclrd, then radlu, radclru) stay in rdn /
// rcdn, every layer's inputs are read in both sweeps and its terms computed again in the up sweep (lw_layer_terms)
// instead of kept per layer, and the band sums of a level are added in registers in g-point order with rtrnmc's
// clear-sky rule (LwBandAcc). iclddn (a cloudy layer at or above the layer) is the same for every g-point of the
// column, so it is tracked once. No stack array per layer. Nothing but bu / bd / bcu / bcd is written.
template <bool CLEAR_COL>
CPPWRF_FORCEINLINE void rrtmg_lw_bandsweep_impl(int nlayers, int iband, CSD secdiff, CSD semiss, CSD2 cldfmc,
                                                CSD2 taucmc, CSD2 planklay, CSD2 planklev, CSD plankbnd, CSD2 fracs,
                                                CSD2 taut, CSI icldlyr, SD2 bu, SD2 bd, SD2 bcu, SD2 bcd,
                                                const RrtmgLwTables& CPPWRF_RESTRICT tables) {
  const SD urad = bu[iband], drad = bd[iband], clrurad = bcu[iband], clrdrad = bcd[iband];
  const rb reflect = rb(1.0) - semiss[iband];
  const rb pbnd = plankbnd[iband];
  const int igc0 = iband == 0 ? 0 : tables.ngs[iband - 1];
  const int ng = tables.ngs[iband] - igc0;  // 2..16
  const rb sd = secdiff[iband];
  rb rdn[16], rcdn[16], pf0[16];
#pragma unroll 1
  for (int q = 0; q < ng; ++q) {
    rdn[q] = rb(0.0);
    rcdn[q] = rb(0.0);
    pf0[q] = rb(0.0);
  }
  int iclddn = 0;
  drad[nlayers] = rb(0.0);
  clrdrad[nlayers] = rb(0.0);
  for (int lev = nlayers; lev >= 1; --lev) {
    const int lay = lev - 1;
    const rb blay = planklay[lay][iband];
    const rb dplankup = planklev[lev][iband] - blay;
    const rb dplankdn = planklev[lev - 1][iband] - blay;
    const bool cloudy = !CLEAR_COL && icldlyr[lay] == 1;
    if (cloudy) iclddn = 1;
    rb d = rb(0.0), cd = rb(0.0);
#pragma unroll 1
    for (int q = 0; q < ng; ++q) {
      const int igc = igc0 + q;
      const rb plfrac = fracs[lay][igc];
      const LwLayerTerms t =
          lw_layer_terms(cloudy, lay, igc, sd, plfrac, blay, dplankup, dplankdn, taut[lay][igc], secdiff, cldfmc,
                         taucmc, tables);
      if (cloudy)
        rdn[q] = rdn[q] - rdn[q] * (t.atrans + t.efcl * (rb(1.0) - t.atrans)) + t.gassrc +
                 t.cf * (t.bbdtot * t.atot - t.gassrc);
      else
        rdn[q] = rdn[q] + (t.bbd - rdn[q]) * t.atrans;
      if (lay == 0) pf0[q] = plfrac;
      d += rdn[q];
      if constexpr (!CLEAR_COL) {
        if (iclddn == 1) rcdn[q] = rcdn[q] + (t.bbd - rcdn[q]) * t.atrans;
        else rcdn[q] = rdn[q];
        if (iclddn == 1) cd += rcdn[q];
        else cd = d;
      }
    }
    drad[lay] = d;
    clrdrad[lay] = CLEAR_COL ? d : cd;
  }
  {  // the surface: level 0 (clrurad adds the clear-sky radiance there whatever iclddn)
    rb u = rb(0.0), cu = rb(0.0);
#pragma unroll 1
    for (int q = 0; q < ng; ++q) {
      const rb rad0 = pf0[q] * pbnd;  // fracs[0][igc] * pbnd
      rdn[q] = rad0 + reflect * rdn[q];
      u += rdn[q];
      if constexpr (!CLEAR_COL) {
        rcdn[q] = rad0 + reflect * rcdn[q];
        cu += rcdn[q];
      }
    }
    urad[0] = u;
    clrurad[0] = CLEAR_COL ? u : cu;
  }
  for (int lev = 1; lev <= nlayers; ++lev) {
    const int lay = lev - 1;
    const rb blay = planklay[lay][iband];
    const rb dplankup = planklev[lev][iband] - blay;
    const rb dplankdn = planklev[lev - 1][iband] - blay;
    const bool cloudy = !CLEAR_COL && icldlyr[lay] == 1;
    rb u = rb(0.0), cu = rb(0.0);
#pragma unroll 1
    for (int q = 0; q < ng; ++q) {
      const int igc = igc0 + q;
      const LwLayerTerms t =
          lw_layer_terms(cloudy, lay, igc, sd, fracs[lay][igc], blay, dplankup, dplankdn, taut[lay][igc], secdiff,
                         cldfmc, taucmc, tables);
      if (cloudy) {
        rb gassrc = t.bbugas * t.atrans;
        rdn[q] = rdn[q] - rdn[q] * (t.atrans + t.efcl * (rb(1.0) - t.atrans)) + gassrc + t.cf * (t.bbutot_atot - gassrc);
      } else {
        rdn[q] = rdn[q] + (t.bbugas - rdn[q]) * t.atrans;
      }
      u += rdn[q];
      if constexpr (!CLEAR_COL) {
        if (iclddn == 1) rcdn[q] = rcdn[q] + (t.bbugas - rcdn[q]) * t.atrans;
        else rcdn[q] = rdn[q];
        if (iclddn == 1) cu += rcdn[q];
        else cu = u;
      }
    }
    urad[lev] = u;
    clrurad[lev] = CLEAR_COL ? u : cu;
  }
}

// rrtmg_lw_band's interface (clear_col: the column has no cloudy layer; a warp takes the clear form only when all
// its columns are clear, as rrtmg_lw_band)
CPPWRF_FORCEINLINE void rrtmg_lw_bandsweep(int nlayers, int iband, CSD secdiff, CSD semiss, CSD2 cldfmc, CSD2 taucmc,
                                           CSD2 planklay, CSD2 planklev, CSD plankbnd, CSD2 fracs, CSD2 taut,
                                           CSI icldlyr, SD2 bu, SD2 bd, SD2 bcu, SD2 bcd,
                                           const RrtmgLwTables& CPPWRF_RESTRICT tables, bool clear_col = false) {
  const bool fast_clear = CPPWRF_WARP_ALL(clear_col);
  if (fast_clear)
    rrtmg_lw_bandsweep_impl<true>(nlayers, iband, secdiff, semiss, cldfmc, taucmc, planklay, planklev, plankbnd,
                                  fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);
  else
    rrtmg_lw_bandsweep_impl<false>(nlayers, iband, secdiff, semiss, cldfmc, taucmc, planklay, planklev, plankbnd,
                                   fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);
}

// ---- the band sweep with the g-points in registers (CPPWRF_LW_BANDSWEEP=2) ----
// lw_layer_terms cut at its table reads: lw_terms_pre runs its statements up to the first table read (the optical
// depths, the cloud terms, the regime test and the first table index), lw_terms_post the rest from the table values
// read at that index (and, in regime 4, at the second index). The same statements on the same operands in the same
// order: the bits of lw_layer_terms. The cloud term's secdiff[ngb[igc] - 1] is passed in as sdc (the caller checks
// that ngb[igc] - 1 is the band, so it is secdiff[iband]).
// regime: 0 clear, odepth <= 0.06; 1 clear, table; 2 cloudy, odtot < 0.06; 3 cloudy, odepth <= 0.06; 4 cloudy, table
struct LwTermsPre {
  rb odepth, odcld, efcl, cf;
  int regime, it;
};
CPPWRF_FORCEINLINE LwTermsPre lw_terms_pre(bool cloudy, rb sd, rb taut_v, rb cf, rb sdc, rb taucmc_v) {
  constexpr rb bpade = rb(1.0) / rb(0.278);
  constexpr rb tblint = rb(10000.0);
  LwTermsPre p;
  rb odepth = sd * taut_v;
  if (odepth < rb(0.0)) odepth = rb(0.0);
  p.odcld = rb(0.0);
  p.efcl = rb(0.0);
  p.cf = rb(0.0);
  p.it = 0;
  if (cloudy) {
    rb odcld = rb(0.0);
    rb efcl_lay = rb(0.0);
    if (cf == rb(1.0)) {
      odcld = sdc * taucmc_v;
      rb transcld = libm::exp(-odcld);
      rb abscld = rb(1.0) - transcld;
      efcl_lay = abscld * cf;
    }
    p.odcld = odcld;
    p.efcl = efcl_lay;
    p.cf = cf;
    rb odtot = odepth + odcld;
    if (odtot < rb(0.06)) {
      p.regime = 2;
    } else if (odepth <= rb(0.06)) {
      p.regime = 3;
      rb tblind = odtot / (bpade + odtot);
      p.it = static_cast<int>(tblint * tblind + rb(0.5));
    } else {
      p.regime = 4;
      rb tblind = odepth / (bpade + odepth);
      p.it = static_cast<int>(tblint * tblind + rb(0.5));
    }
  } else if (odepth <= rb(0.06)) {
    p.regime = 0;
  } else {
    p.regime = 1;
    rb tblind = odepth / (bpade + odepth);
    p.it = static_cast<int>(tblint * tblind + rb(0.5));
  }
  p.odepth = odepth;
  return p;
}
// regime 4: the second index, from the table's optical depth (tau_tbl at the first index) and the cloud's
CPPWRF_FORCEINLINE int lw_terms_it2(const LwTermsPre& p, rb tb_tau) {
  constexpr rb bpade = rb(1.0) / rb(0.278);
  constexpr rb tblint = rb(10000.0);
  if (p.regime != 4) return 0;
  rb odtot = tb_tau + p.odcld;
  rb tblind = odtot / (bpade + odtot);
  return static_cast<int>(tblint * tblind + rb(0.5));
}
// tb_exp / tb_tfn / tb_tau: the tables at p.it; tb2_exp / tb2_tfn: at the second index (regime 4 only)
CPPWRF_FORCEINLINE LwLayerTerms lw_terms_post(const LwTermsPre& p, rb plfrac, rb blay, rb dplankup, rb dplankdn,
                                              rb tb_exp, rb tb_tfn, rb tb_tau, rb tb2_exp, rb tb2_tfn) {
  constexpr rb rec_6 = rb(0.166667);
  LwLayerTerms t;
  rb odepth = p.odepth;
  if (p.regime >= 2) {
    const rb odcld = p.odcld;
    t.efcl = p.efcl;
    t.cf = p.cf;
    rb odtot = odepth + odcld;
    rb atot_lay, bbutot_lay;
    if (p.regime == 2) {
      t.atrans = odepth - rb(0.5) * odepth * odepth;
      rb odepth_rec = rec_6 * odepth;
      t.gassrc = plfrac * (blay + dplankdn * odepth_rec) * t.atrans;

      atot_lay = odtot - rb(0.5) * odtot * odtot;
      rb odtot_rec = rec_6 * odtot;
      t.bbdtot = plfrac * (blay + dplankdn * odtot_rec);
      t.bbd = plfrac * (blay + dplankdn * odepth_rec);

      t.bbugas = plfrac * (blay + dplankup * odepth_rec);
      bbutot_lay = plfrac * (blay + dplankup * odtot_rec);
    } else if (p.regime == 3) {
      t.atrans = odepth - rb(0.5) * odepth * odepth;
      rb odepth_rec = rec_6 * odepth;
      t.gassrc = plfrac * (blay + dplankdn * odepth_rec) * t.atrans;

      rb tfactot = tb_tfn;
      t.bbdtot = plfrac * (blay + tfactot * dplankdn);
      t.bbd = plfrac * (blay + dplankdn * odepth_rec);
      atot_lay = rb(1.0) - tb_exp;

      t.bbugas = plfrac * (blay + dplankup * odepth_rec);
      bbutot_lay = plfrac * (blay + tfactot * dplankup);
    } else {
      odepth = tb_tau;
      t.atrans = rb(1.0) - tb_exp;
      rb tfacgas = tb_tfn;
      t.gassrc = t.atrans * plfrac * (blay + tfacgas * dplankdn);

      rb tfactot = tb2_tfn;
      t.bbdtot = plfrac * (blay + tfactot * dplankdn);
      t.bbd = plfrac * (blay + tfacgas * dplankdn);
      atot_lay = rb(1.0) - tb2_exp;

      t.bbugas = plfrac * (blay + tfacgas * dplankup);
      bbutot_lay = plfrac * (blay + tfactot * dplankup);
    }
    t.atot = atot_lay;
    t.bbutot_atot = bbutot_lay * atot_lay;
  } else {
    t.gassrc = t.bbdtot = t.atot = t.efcl = t.cf = t.bbutot_atot = rb(0.0);
    if (p.regime == 0) {
      t.atrans = odepth - rb(0.5) * odepth * odepth;
      rb odepth_rec = rec_6 * odepth;
      t.bbd = plfrac * (blay + dplankdn * odepth_rec);
      t.bbugas = plfrac * (blay + dplankup * odepth_rec);
    } else {
      rb transc = tb_exp;
      t.atrans = rb(1.0) - transc;
      rb tausfac = tb_tfn;
      t.bbd = plfrac * (blay + tausfac * dplankdn);
      t.bbugas = plfrac * (blay + tausfac * dplankup);
    }
  }
  return t;
}

// The terms of one layer for the NC g-points q0 .. q0 + NC - 1 of the band, in four phases: (1) the inputs of all NC
// g-points loaded (fracs, taut and, in a cloudy layer, cldfmc and taucmc), (2) lw_terms_pre of each, (3) the table
// values at the first indices loaded, (3b) in a cloudy layer the second indices and their table values, (4)
// lw_terms_post of each. Every value stays in registers, so the loads of a phase are in flight together.
template <int NC>
CPPWRF_FORCEINLINE void lw_terms_chunk(bool cloudy, int lay, int igc_q0, rb sd, rb blay, rb dplankup, rb dplankdn,
                                       CSD2 cldfmc, CSD2 taucmc, CSD2 fracs, CSD2 taut,
                                       const RrtmgLwTables& CPPWRF_RESTRICT tables, LwLayerTerms (&t)[NC]) {
  rb fr[NC], tt[NC], cf[NC], tc[NC];
#pragma unroll
  for (int j = 0; j < NC; ++j) {
    fr[j] = fracs[lay][igc_q0 + j];
    tt[j] = taut[lay][igc_q0 + j];
  }
  if (cloudy) {
#pragma unroll
    for (int j = 0; j < NC; ++j) {
      cf[j] = cldfmc[igc_q0 + j][lay];
      tc[j] = taucmc[igc_q0 + j][lay];
    }
  } else {
#pragma unroll
    for (int j = 0; j < NC; ++j) cf[j] = tc[j] = rb(0.0);
  }
  LwTermsPre p[NC];
#pragma unroll
  for (int j = 0; j < NC; ++j) p[j] = lw_terms_pre(cloudy, sd, tt[j], cf[j], sd, tc[j]);
  rb te[NC], tf[NC], ta[NC];
#pragma unroll
  for (int j = 0; j < NC; ++j) {
    te[j] = tables.exp_tbl[p[j].it];
    tf[j] = tables.tfn_tbl[p[j].it];
  }
  rb te2[NC], tf2[NC];
  if (cloudy) {
#pragma unroll
    for (int j = 0; j < NC; ++j) ta[j] = tables.tau_tbl[p[j].it];
    int it2[NC];
#pragma unroll
    for (int j = 0; j < NC; ++j) it2[j] = lw_terms_it2(p[j], ta[j]);
#pragma unroll
    for (int j = 0; j < NC; ++j) {
      te2[j] = tables.exp_tbl[it2[j]];
      tf2[j] = tables.tfn_tbl[it2[j]];
    }
  } else {
#pragma unroll
    for (int j = 0; j < NC; ++j) ta[j] = te2[j] = tf2[j] = rb(0.0);
  }
#pragma unroll
  for (int j = 0; j < NC; ++j)
    t[j] = lw_terms_post(p[j], fr[j], blay, dplankup, dplankdn, te[j], tf[j], ta[j], te2[j], tf2[j]);
}

// One level of the register band sweep: the chunk of g-points C0 .. C0 + NC - 1 (NC = min(LW_BANDSWEEP_CH, NG -
// C0)), its terms by lw_terms_chunk, then for q ascending the recurrence of rrtmg_lw_bandsweep_impl's down (DOWN) or
// up sweep and the band sums s (drad / urad) and cs (clrdrad / clrurad); then the next chunk.
// 8 g-points per chunk in FP32 (sm_120: 210 registers, no spill), 4 in FP64 (8 needs 255 registers and 784 B of
// stack on sm_75 / sm_120, 4: 512 / 560 B); the bits do not depend on the chunk size
constexpr int LW_BANDSWEEP_CH = sizeof(rb) == 4 ? 8 : 4;
template <int NG, int C0, bool CLEAR_COL, bool DOWN>
CPPWRF_FORCEINLINE void lw_bandsweep_level(bool cloudy, int iclddn, int lay, int igc0, rb sd, rb blay, rb dplankup,
                                           rb dplankdn, CSD2 cldfmc, CSD2 taucmc, CSD2 fracs, CSD2 taut,
                                           const RrtmgLwTables& CPPWRF_RESTRICT tables, rb (&rdn)[NG], rb (&rcdn)[NG],
                                           rb& s, rb& cs) {
  constexpr int NC = NG - C0 < LW_BANDSWEEP_CH ? NG - C0 : LW_BANDSWEEP_CH;
  LwLayerTerms t[NC];
  lw_terms_chunk<NC>(cloudy, lay, igc0 + C0, sd, blay, dplankup, dplankdn, cldfmc, taucmc, fracs, taut, tables, t);
#pragma unroll
  for (int j = 0; j < NC; ++j) {
    const int q = C0 + j;
    if constexpr (DOWN) {
      if (cloudy)
        rdn[q] = rdn[q] - rdn[q] * (t[j].atrans + t[j].efcl * (rb(1.0) - t[j].atrans)) + t[j].gassrc +
                 t[j].cf * (t[j].bbdtot * t[j].atot - t[j].gassrc);
      else
        rdn[q] = rdn[q] + (t[j].bbd - rdn[q]) * t[j].atrans;
      s += rdn[q];
      if constexpr (!CLEAR_COL) {
        if (iclddn == 1) rcdn[q] = rcdn[q] + (t[j].bbd - rcdn[q]) * t[j].atrans;
        else rcdn[q] = rdn[q];
        if (iclddn == 1) cs += rcdn[q];
        else cs = s;
      }
    } else {
      if (cloudy) {
        rb gassrc = t[j].bbugas * t[j].atrans;
        rdn[q] = rdn[q] - rdn[q] * (t[j].atrans + t[j].efcl * (rb(1.0) - t[j].atrans)) + gassrc +
                 t[j].cf * (t[j].bbutot_atot - gassrc);
      } else {
        rdn[q] = rdn[q] + (t[j].bbugas - rdn[q]) * t[j].atrans;
      }
      s += rdn[q];
      if constexpr (!CLEAR_COL) {
        if (iclddn == 1) rcdn[q] = rcdn[q] + (t[j].bbugas - rcdn[q]) * t[j].atrans;
        else rcdn[q] = rdn[q];
        if (iclddn == 1) cs += rcdn[q];
        else cs = s;
      }
    }
  }
  if constexpr (C0 + NC < NG)
    lw_bandsweep_level<NG, C0 + NC, CLEAR_COL, DOWN>(cloudy, iclddn, lay, igc0, sd, blay, dplankup, dplankdn, cldfmc,
                                                      taucmc, fracs, taut, tables, rdn, rcdn, s, cs);
}

// rrtmg_lw_bandsweep_impl (the same bu / bd / bcu / bcd, bit for bit) for a band of NG g-points (a compile-time
// count): the radiances rdn / rcdn of the NG g-points are registers (every loop over them unrolled), each level runs
// lw_bandsweep_level's chunks in order, so the recurrences and band sums run for q ascending: the g-point order of
// rrtmg_lw_bandsweep_impl. The surface reads fracs[0] again (rrtmg_lw_bandsweep_impl's pf0: the same stored value).
template <int NG, bool CLEAR_COL>
CPPWRF_FORCEINLINE void rrtmg_lw_bandsweep_reg(int nlayers, int iband, int igc0, CSD secdiff, CSD semiss, CSD2 cldfmc,
                                               CSD2 taucmc, CSD2 planklay, CSD2 planklev, CSD plankbnd, CSD2 fracs,
                                               CSD2 taut, CSI icldlyr, SD2 bu, SD2 bd, SD2 bcu, SD2 bcd,
                                               const RrtmgLwTables& CPPWRF_RESTRICT tables) {
  const SD urad = bu[iband], drad = bd[iband], clrurad = bcu[iband], clrdrad = bcd[iband];
  const rb reflect = rb(1.0) - semiss[iband];
  const rb pbnd = plankbnd[iband];
  const rb sd = secdiff[iband];
  rb rdn[NG], rcdn[NG];
#pragma unroll
  for (int q = 0; q < NG; ++q) {
    rdn[q] = rb(0.0);
    rcdn[q] = rb(0.0);
  }
  int iclddn = 0;
  drad[nlayers] = rb(0.0);
  clrdrad[nlayers] = rb(0.0);
  for (int lev = nlayers; lev >= 1; --lev) {
    const int lay = lev - 1;
    const rb blay = planklay[lay][iband];
    const rb dplankup = planklev[lev][iband] - blay;
    const rb dplankdn = planklev[lev - 1][iband] - blay;
    const bool cloudy = !CLEAR_COL && icldlyr[lay] == 1;
    if (cloudy) iclddn = 1;
    rb d = rb(0.0), cd = rb(0.0);
    lw_bandsweep_level<NG, 0, CLEAR_COL, true>(cloudy, iclddn, lay, igc0, sd, blay, dplankup, dplankdn, cldfmc, taucmc,
                                               fracs, taut, tables, rdn, rcdn, d, cd);
    drad[lay] = d;
    clrdrad[lay] = CLEAR_COL ? d : cd;
  }
  {  // the surface: level 0 (clrurad adds the clear-sky radiance there whatever iclddn)
    rb pf0[NG];
#pragma unroll
    for (int q = 0; q < NG; ++q) pf0[q] = fracs[0][igc0 + q];
    rb u = rb(0.0), cu = rb(0.0);
#pragma unroll
    for (int q = 0; q < NG; ++q) {
      const rb rad0 = pf0[q] * pbnd;  // fracs[0][igc] * pbnd
      rdn[q] = rad0 + reflect * rdn[q];
      u += rdn[q];
      if constexpr (!CLEAR_COL) {
        rcdn[q] = rad0 + reflect * rcdn[q];
        cu += rcdn[q];
      }
    }
    urad[0] = u;
    clrurad[0] = CLEAR_COL ? u : cu;
  }
  for (int lev = 1; lev <= nlayers; ++lev) {
    const int lay = lev - 1;
    const rb blay = planklay[lay][iband];
    const rb dplankup = planklev[lev][iband] - blay;
    const rb dplankdn = planklev[lev - 1][iband] - blay;
    const bool cloudy = !CLEAR_COL && icldlyr[lay] == 1;
    rb u = rb(0.0), cu = rb(0.0);
    lw_bandsweep_level<NG, 0, CLEAR_COL, false>(cloudy, iclddn, lay, igc0, sd, blay, dplankup, dplankdn, cldfmc,
                                                taucmc, fracs, taut, tables, rdn, rcdn, u, cu);
    urad[lev] = u;
    clrurad[lev] = CLEAR_COL ? u : cu;
  }
}

template <bool CLEAR_COL>
CPPWRF_FORCEINLINE void rrtmg_lw_bandsweep2_impl(int nlayers, int iband, CSD secdiff, CSD semiss, CSD2 cldfmc,
                                                 CSD2 taucmc, CSD2 planklay, CSD2 planklev, CSD plankbnd, CSD2 fracs,
                                                 CSD2 taut, CSI icldlyr, SD2 bu, SD2 bd, SD2 bcu, SD2 bcd,
                                                 const RrtmgLwTables& CPPWRF_RESTRICT tables) {
  const int igc0 = iband == 0 ? 0 : tables.ngs[iband - 1];
  const int ng = tables.ngs[iband] - igc0;
  // the cloud term reads secdiff[ngb[igc] - 1]: the register form uses secdiff[iband], so it runs only when every
  // g-point of the band has ngb[igc] - 1 == iband (RRTMG's tables); otherwise the serial form
  bool own_band = true;
  for (int q = 0; q < ng; ++q)
    if (tables.ngb[igc0 + q] - 1 != iband) own_band = false;
#define CPPWRF_LW_BS2(NG)                                                                                             \
  case NG:                                                                                                          \
    rrtmg_lw_bandsweep_reg<NG, CLEAR_COL>(nlayers, iband, igc0, secdiff, semiss, cldfmc, taucmc, planklay, planklev, \
                                          plankbnd, fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);                 \
    return;
  if (own_band) {
    switch (ng) {
      CPPWRF_LW_BS2(2)
      CPPWRF_LW_BS2(4)
      CPPWRF_LW_BS2(6)
      CPPWRF_LW_BS2(8)
      CPPWRF_LW_BS2(10)
      CPPWRF_LW_BS2(12)
      CPPWRF_LW_BS2(14)
      CPPWRF_LW_BS2(16)
      default:
        break;
    }
  }
#undef CPPWRF_LW_BS2
  rrtmg_lw_bandsweep_impl<CLEAR_COL>(nlayers, iband, secdiff, semiss, cldfmc, taucmc, planklay, planklev, plankbnd,
                                     fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);
}

// rrtmg_lw_bandsweep's interface and bits, the g-points in registers (rrtmg_lw_bandsweep_reg); the GPU batch's
// CPPWRF_LW_BANDSWEEP=2 form
CPPWRF_FORCEINLINE void rrtmg_lw_bandsweep2(int nlayers, int iband, CSD secdiff, CSD semiss, CSD2 cldfmc, CSD2 taucmc,
                                            CSD2 planklay, CSD2 planklev, CSD plankbnd, CSD2 fracs, CSD2 taut,
                                            CSI icldlyr, SD2 bu, SD2 bd, SD2 bcu, SD2 bcd,
                                            const RrtmgLwTables& CPPWRF_RESTRICT tables, bool clear_col = false) {
  const bool fast_clear = CPPWRF_WARP_ALL(clear_col);
  if (fast_clear)
    rrtmg_lw_bandsweep2_impl<true>(nlayers, iband, secdiff, semiss, cldfmc, taucmc, planklay, planklev, plankbnd,
                                   fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);
  else
    rrtmg_lw_bandsweep2_impl<false>(nlayers, iband, secdiff, semiss, cldfmc, taucmc, planklay, planklev, plankbnd,
                                    fracs, taut, icldlyr, bu, bd, bcu, bcd, tables);
}

// Level lev (0..nlayers): rtrnmc's band sums in band order, scaled by fluxfac; fnet / fnetc.
// bu / bd / bcu / bcd: written by rrtmg_lw_band (the GPU batch adds the same sums in rrtmg_lw_bandsum_level)
CPPWRF_FORCEINLINE void rrtmg_lw_accum(int lev, RSD2 bu, RSD2 bd, RSD2 bcu, RSD2 bcd,
                                       const RrtmgLwTables& CPPWRF_RESTRICT tables, rb& totuflux, rb& totdflux,
                                       rb& totuclfl, rb& totdclfl, rb& fnet, rb& fnetc) {
  constexpr rb pi = rb(3.14159265358979323846);
  constexpr rb fluxfac = pi * rb(2.0e4);
  constexpr rb wtdiff = rb(0.5);
  rb tu = rb(0.0), td = rb(0.0), tuc = rb(0.0), tdc = rb(0.0);
  for (int iband = 0; iband < 16; ++iband) {
    const rb dw = tables.delwave[iband];
    rb uflux = bu[iband][lev] * wtdiff;
    rb dflux = bd[iband][lev] * wtdiff;
    tu += uflux * dw;
    td += dflux * dw;
    rb uclfl = bcu[iband][lev] * wtdiff;
    rb dclfl = bcd[iband][lev] * wtdiff;
    tuc += uclfl * dw;
    tdc += dclfl * dw;
  }
  tu *= fluxfac;
  td *= fluxfac;
  fnet = tu - td;
  tuc *= fluxfac;
  tdc *= fluxfac;
  fnetc = tuc - tdc;
  totuflux = tu; totdflux = td; totuclfl = tuc; totdclfl = tdc;
}

CPPWRF_FORCEINLINE void rrtmg_lw_heating(int nlayers, CSD pz, CSD fnet, CSD fnetc, SD htr, SD htrc, rb heatfac) {
  for (int lev = 1; lev <= nlayers; ++lev) {
    int l = lev - 1;
    htr[l] = heatfac * (fnet[l] - fnet[lev]) / (pz[l] - pz[lev]);
    htrc[l] = heatfac * (fnetc[l] - fnetc[lev]) / (pz[l] - pz[lev]);
  }
  htr[nlayers] = rb(0.0);
  htrc[nlayers] = rb(0.0);
}

}  // namespace cppwrf::phys
