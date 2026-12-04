// SPDX-License-Identifier: GPL-3.0-or-later
#include "phys/driver/radiation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>

#include "core/data_dir.hpp"
#include "core/tiles.hpp"
#include "phys/driver/cldfra.hpp"
#include "phys/phys_constants.hpp"
#include "phys/ra_rrtm_lw/rrtm_lw.hpp"
#include "phys/ra_rrtm_lw/rrtm_lw_tables.hpp"
#include "phys/ra_rrtmg_common/cam_gases.hpp"
#include "phys/ra_rrtmg_common/cam_ozone.hpp"
#include "phys/ra_rrtmg_common/aer_rrtmg.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_common/tegen_aerosol.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw_tables.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_tables.hpp"
#include "phys/ra_sw_dudhia/dudhia_sw.hpp"
#if defined(CPPWRF_USE_GPU)
#include "phys/ra_rrtmg_lw/rrtmg_lw_batch.hpp"
#include "phys/ra_rrtmg_sw/rrtmg_sw_batch.hpp"
#endif
#ifdef _OPENMP
#include <omp.h>
#endif

namespace cppwrf::phys::driver {

namespace {

// the inputs icloud = 2 / 3 need (radiation_driver: cal_cldfra3 stops without F_QC and F_QI; qs is its input)
void icloud_checks(int icloud, const RadiationInputs& in) {
  if (icloud == 3 && (!in.qc || !in.qi)) throw std::runtime_error("Can not use icloud = 3 option, missing QC or QI field.");
  if (icloud == 3 && !in.qs) throw std::runtime_error("radiation: icloud = 3 without snow (F_QS) is not ported");
  if (icloud >= 2 && !in.qc) throw std::runtime_error("radiation: icloud = 2 without cloud water (F_QC) is not ported");
  // WRF adds the MYNN subgrid clouds (icloud_bl) only with icloud = 1: unproven, refused
  if (icloud >= 2 && in.cldfra_bl) throw std::runtime_error("radiation: icloud = 2 or 3 with icloud_bl is not ported");
}

// swint_opt = 1 (module_radiation_driver.F, jararias): every step coszen_loc = calc_coszen at the step's time
// (radconst of the step: declin); on a radiation step update_swinterp_parameters (:3543-3611) fits SWDDIR / SWDOWN ~
// coszen**b from the new fluxes at coszen (xtime + radt/2), then interp_sw_radiation (:3613-3660) sets SWDDIR,
// SWDOWN, SWDDIF, SWDDNI and GSW at coszen_loc (every step, the radiation steps included)
struct KSwint {
  int cnx, ci0, cj0, gnx;
  rb julian, xtime, gmt, declin;
  const rb *xlat, *xlong;  // the worker's columns (col = (i - ci0) + cnx (j - cj0))
  bool zero, update;
  View2<real> bb, bx, gg, gx, czref, sdref, sddref, swddir, swdown, swddif, swddni, gsw;
  View2<const real> coszen, albedo;
  CPPWRF_HD static rb fit(rb flux, rb flux0, rb cz, rb cz0) {  // the exponent b of flux = X coszen**b
    rb b;
    if ((cz / cz0) < rb(1.))
      b = libm::log(c_max(flux, rb(1.)) / c_max(flux0, rb(1.))) / libm::log(c_min(cz / cz0, rb(1.) - rb(1e-4)));
    else if ((cz / cz0) > rb(1))
      b = libm::log(c_max(flux, rb(1.)) / c_max(flux0, rb(1.))) / libm::log(c_max(cz / cz0, rb(1.) + rb(1e-4)));
    else
      b = rb(0.);
    return c_max(c_min(b, rb(2.5)), rb(-.5));
  }
  CPPWRF_HD void operator()(int i, int j) const {
    const int col = (i - ci0) + cnx * (j - cj0);
    const rb czl = calc_coszen(julian, xtime, gmt, declin, xlong[col], xlat[col], i, gnx);  // coszen_loc
    constexpr rb coszen_min = rb(1e-4);
    if (zero) {  // itimestep = 1
      bx(i, j) = real(0.); bb(i, j) = real(0.); gx(i, j) = real(0.); gg(i, j) = real(0.);
    }
    if (update) {
      const rb cz = coszen(i, j);
      if (cz > coszen_min && czl > coszen_min) {
        rb f0, cz0;
        if (rb(bx(i, j)) <= rb(0)) {
          f0 = (czl / cz) * rb(swddir(i, j));  // linear first guess
          cz0 = czl;
        } else {
          f0 = sddref(i, j);
          cz0 = czref(i, j);
        }
        const rb b = fit(swddir(i, j), f0, cz, cz0);
        bb(i, j) = real(b);
        bx(i, j) = real(rb(swddir(i, j)) / libm::pow(cz, b));
        if (rb(gx(i, j)) <= rb(0)) {
          f0 = (czl / cz) * rb(swdown(i, j));
          cz0 = czl;
        } else {
          f0 = sdref(i, j);
          cz0 = czref(i, j);
        }
        const rb g = fit(swdown(i, j), f0, cz, cz0);
        gg(i, j) = real(g);
        gx(i, j) = real(rb(swdown(i, j)) / libm::pow(cz, g));
      } else {
        bx(i, j) = real(0.); bb(i, j) = real(0.); gx(i, j) = real(0.); gg(i, j) = real(0.);
      }
      czref(i, j) = coszen(i, j);  // the last SW run
      sdref(i, j) = swdown(i, j);
      sddref(i, j) = swddir(i, j);
    }
    const rb czr = czref(i, j);
    if (czr > coszen_min && czl > coszen_min) {
      const rb b = bb(i, j), g = gg(i, j);
      if (b == rb(-0.5) || b == rb(2.5) || b == rb(0.0)) swddir(i, j) = real((czl / czr) * rb(sddref(i, j)));
      else swddir(i, j) = real(rb(bx(i, j)) * libm::pow(czl, b));
      if (g == rb(-0.5) || g == rb(2.5) || g == rb(0.0)) swdown(i, j) = real((czl / czr) * rb(sdref(i, j)));
      else swdown(i, j) = real(rb(gx(i, j)) * libm::pow(czl, g));
      swddif(i, j) = real(rb(swdown(i, j)) - rb(swddir(i, j)));
      swddni(i, j) = real(rb(swddir(i, j)) / czl);
      gsw(i, j) = real(rb(swdown(i, j)) * (rb(1.) - rb(albedo(i, j))));
    } else {
      swddir(i, j) = real(0.); swdown(i, j) = real(0.); swddif(i, j) = real(0.); swddni(i, j) = real(0.);
      gsw(i, j) = real(0.);
    }
  }
};

#if defined(CPPWRF_USE_GPU)
// device path: model fields -> rb arrays with the column index fastest: the columns the worker owns (a
// decomposed run: its patch [ci0, ci0 + nx) x [cj0, ...); else the domain), col = (i - ci0) + nx (j - cj0)
struct KStageAll {
  int nx, nz, ncol, n3;
  View3<const real> f3w[2];
  rb* d3w[2];
  View3<const real> f3[13];
  rb* d3[13];
  View2<const real> f2[6];
  rb* d2[6];
  rb* dht = nullptr;  // Dudhia: the terrain height
  BView2<const real> ht;
  // a tile stages the whole rows of its patch (the batch's columns i + nx j are contiguous by row); a column it does
  // not own gets the inputs of its nearest own column in the row (valid values; its results are not used)
  int oi0 = -2147483647 - 1, oi1 = 2147483647;
  int ci0 = 0, cj0 = 0;
  CPPWRF_HD void operator()(int i, int j, int k) const {
    const int col = (i - ci0) + nx * (j - cj0);
    const std::size_t idx = std::size_t(k) * ncol + col;
    i = i < oi0 ? oi0 : (i >= oi1 ? oi1 - 1 : i);
    d3w[0][idx] = rb(f3w[0](i, j, k));
    d3w[1][idx] = rb(f3w[1](i, j, k));
    if (k < nz) {
      for (int m = 0; m < n3; ++m) d3[m][idx] = rb(f3[m](i, j, k));
    }
    if (k == 0) {
      for (int m = 0; m < 6; ++m) d2[m][col] = rb(f2[m](i, j));
      if (dht) dht[col] = rb(ht(i, j));
    }
  }
};
// RRTM LW on the staged arrays (rrtm_lw.cpp computes in double in every build): n device values of rb as double on
// the host, and host doubles stored on the device as rb (rounded once in the FP32 builds)
std::vector<double> staged_double(const rb* d, std::size_t n) {
  std::vector<rb> h(n);
  copy_to_host(h.data(), d, n * sizeof(rb));
  std::vector<double> w(n);
  std::copy(h.begin(), h.end(), w.begin());
  return w;
}
void store_staged(rb* d, const std::vector<double>& w) {
  std::vector<rb> h(w.size());
  std::transform(w.begin(), w.end(), h.begin(), [](double x) { return rb(x); });
  copy_to_dev(d, h.data(), h.size() * sizeof(rb));
}
// per column: calc_coszen at xtime + radt/2, CAM ozone (ozn_time_int, ozn_p_int), cal_cldfra1
struct KRadColumn {
  int nx, nz, ncol;
  rb julian, xtime_mid, gmt, declin;
  const rb *xlat, *xlong;
  int o3input;
  const rb *ozmixm, *pin;
  int nm, np;
  rb f1, f2;
  bool clouds, fer;  // fer: mp_physics = 5 (cal_cldfra1's Ferrier branch)
  const rb *p, *t, *qv, *qc, *qi, *qs;
  rb *o3, *cf, *cz;
  bool has_cldfra;
  View3<real> cldfra_out;
  View2<real> coszen_out;
  bool has_diag;
  View2<real> hrang_out;
  View3<real> o3_out;
  bool o3_field;  // a nest: o3rad as the parent forced it (WRF computes it on domain 1 only)
  View3<const real> o3_in;
  bool bl_clouds;  // icloud_bl: MYNN subgrid clouds into cf and the staged qc, qi
  long itimestep;
  View3<const real> cfbl, qcbl, qibl;
  rb *qcw, *qiw;
  int icloud_cu;  // cu_rad_feedback: the cumulus clouds into cf and the staged qc (qcw), qi (qiw)
  View3<const real> qccu, qicu, cfdp, cfsh;
  int ci0 = 0, cj0 = 0, gnx = 0;  // the patch's first column; the domain's nx (calc_coszen's lanes)
  bool bmj;  // bmj_rad_feedback: BMJ's clouds into the staged qc, qi and cf
  View3<const real> qcconv, qiconv, ccldfra;
  int icloud = 1;  // 1: cal_cldfra1, 2: cal_cldfra2, 3: cal_cldfra3 (on the staged qc, qi)
  rb gridkm = 0;
  const rb *xland = nullptr, *dz = nullptr;
  rb* scr = nullptr;  // icloud = 3: 3 nz values per column (qvs, rhoa, theta)
  CPPWRF_HD void operator()(int i, int j) const {
    const int col = (i - ci0) + nx * (j - cj0);
    rb hr = 0;
    // lane i of the nx-trip i loop, as the host path: gfortran's 2-lane sin / cos of calc_coszen
    const rb c = calc_coszen(julian, xtime_mid, gmt, declin, xlong[col], xlat[col], i, gnx, &hr);
    if (has_diag) hrang_out(i, j) = real(hr);
    cz[col] = c;
    coszen_out(i, j) = real(c);
    constexpr int per = CamOzone::nmon * CamOzone::levsiz;
    auto v = [&](const rb* a) { return SD{const_cast<rb*>(a) + col, ncol}; };
    if (o3input == 2 && o3_field)
      for (int k = 0; k < nz; ++k) o3[std::size_t(k) * ncol + col] = rb(o3_in(i, j, k));
    else if (o3input == 2)
      ozone_column(&ozmixm[std::size_t(col) * per + nm * CamOzone::levsiz],
                   &ozmixm[std::size_t(col) * per + np * CamOzone::levsiz], f1, f2, pin, nz, v(p), v(o3));
    if (icloud_cu == 1) {  // Grell schemes: qc = qc + qc_cu, qi = qi + qi_cu (F_QC / F_QI)
      for (int k = 0; k < nz; ++k) {
        const std::size_t q = std::size_t(k) * ncol + col;
        if (qcw) qcw[q] = qcw[q] + rb(qccu(i, j, k));
        if (qiw) qiw[q] = qiw[q] + rb(qicu(i, j, k));
      }
    }
    if (clouds && icloud == 1) {
      cal_cldfra1(nz, v(qv), v(qc), qi ? v(qi) : SD{nullptr, 0}, qs ? v(qs) : SD{nullptr, 0}, v(t), v(p), v(cf),
                  fer);
    } else if (clouds && icloud == 2) {
      cal_cldfra2(nz, v(qcw), qiw ? v(qiw) : SD{nullptr, 0}, v(cf));
    } else if (clouds && icloud == 3) {
      const std::size_t n3 = std::size_t(nz) * ncol;
      if (!cal_cldfra3(nz, v(cf), v(qv), v(qcw), v(qiw), v(qs), v(dz), v(p), v(t), xland[col], gridkm, v(scr),
                       v(scr + n3), v(scr + 2 * n3)))
        raise_fatal(kFatalCldfra3Temperature);
    } else {
      for (int k = 0; k < nz; ++k) cf[std::size_t(k) * ncol + col] = rb(0.0);
    }
    if (clouds && icloud == 1 && icloud_cu == 2) {  // KF: the convective cloud fraction over the resolved one
      for (int k = 0; k < nz; ++k) {
        const std::size_t q = std::size_t(k) * ncol + col;
        const rb cu = rb(cfdp(i, j, k) + cfsh(i, j, k));  // cldfra_cu
        cf[q] = (rb(1.) - cu) * cf[q];
        cf[q] = cf[q] + cu;
        cf[q] = CPPWRF_STD_MIN(rb(1.0), cf[q]);
        if (qcw) qcw[q] = qcw[q] + rb(qccu(i, j, k)) * cu;
        if (qiw) qiw[q] = qiw[q] + rb(qicu(i, j, k)) * cu;
      }
    }
    if (clouds && icloud == 1 && bl_clouds) {
      for (int k = 0; k < nz; ++k) {
        const std::size_t q = std::size_t(k) * ncol + col;
        const rb b = rb(cfbl(i, j, k));
        if (itimestep != 1) cf[q] = b;
        if (qcw[q] < rb(1.E-6) && b > rb(0.001)) qcw[q] = qcw[q] + rb(qcbl(i, j, k));
        // without F_QI WRF adds QI_BL to its placeholder, which no radiation scheme reads
        if (qiw && qiw[q] < rb(1.E-8) && b > rb(0.001)) qiw[q] = qiw[q] + rb(qibl(i, j, k));
      }
    }
    if (bmj) {  // module_radiation_driver.F:1578-1591 (PCC scheme)
      for (int k = 0; k < nz; ++k) {
        const std::size_t q = std::size_t(k) * ncol + col;
        qcw[q] = qcw[q] + rb(qcconv(i, j, k));
        qiw[q] = qiw[q] + rb(qiconv(i, j, k));
        const rb cc = rb(ccldfra(i, j, k));
        const rb itrmx = c_min(cf[q], cc);
        const rb itrmn = c_max(rb(0.), cf[q] + cc - rb(1.));
        cf[q] = cf[q] + cc - rb(0.5) * (itrmx + itrmn);
      }
    }
    if (has_cldfra)
      for (int k = 0; k < nz; ++k) cldfra_out(i, j, k) = real(cf[std::size_t(k) * ncol + col]);
    if (has_diag && o3input == 2 && !o3_field)
      for (int k = 0; k < nz; ++k) o3_out(i, j, k) = real(o3[std::size_t(k) * ncol + col]);
  }
};
// aer_opt = 1 per column: aer_time_int + aer_p_int (the layer AODs ecaer and AODTOT)
struct KTegen {
  int nx, nz, ncol, ci0, cj0;
  const rb *aerodm, *pin, *p, *pw;
  int nm, np;
  rb f1, f2;
  rb* ecaer;
  bool has_aod;
  View2<real> aod;
  CPPWRF_HD void operator()(int i, int j) const {
    const int col = (i - ci0) + nx * (j - cj0);
    const rb t = tegen_column(aerodm + std::size_t(col) * TegenAerosol::per_column, nm, np, f1, f2, pin, nz,
                              SD{const_cast<rb*>(p) + col, ncol}, SD{const_cast<rb*>(pw) + col, ncol},
                              SD{ecaer + col, ncol});
    if (has_aod) aod(i, j) = real(t);
  }
};
// aer_opt = 2 per column: calc_aerosol_rrtmg_sw on the staged p, t, qv, dz8w, ht (aerp: the layer properties) and the
// diagnostics AOD5502D, ANGEXP2D, AERSSA2D, AERASY2D, AOD5503D (each when not nullptr)
struct KAerRrtmg {
  int nx, nz, ncol, ci0, cj0;
  AerRrtmgParams P;
  const rb *p, *t, *qv, *dz, *ht;
  rb* aerp;
  bool has2[4], has3;
  View2<real> d2[4];
  View3<real> d3;
  // aer_opt = 3: QNWFA, QNIFA, gt_aod's layer AODs (scratch), TAOD5503D, TAOD5502D
  const rb *nwfa = nullptr, *nifa = nullptr;
  rb* taod = nullptr;
  bool has_t3 = false, has_t2 = false;
  View3<real> t3;
  View2<real> t2;
  CPPWRF_HD void operator()(int i, int j) const {
    const int col = (i - ci0) + nx * (j - cj0);
    rb o[4];
    const SD prop{aerp + col, ncol};
    const CSD cp{p + col, ncol}, ct{t + col, ncol}, cqv{qv + col, ncol}, cdz{dz + col, ncol};
    rb aod2 = rb(0);
    CSD aod3{};
    if (taod) {  // aer_opt = 3: gt_aod (TAOD5503D, TAOD5502D)
      const SD ta{taod + col, ncol};
      aod2 = gt_aod_column(nz, cp, ct, cqv, cdz, CSD{nwfa + col, ncol}, CSD{nifa + col, ncol}, ta);
      aod3 = CSD(ta);
      if (has_t3)
        for (int k = 0; k < nz; ++k) t3(i, j, k) = real(ta[k]);
      if (has_t2) t2(i, j) = real(aod2);
    }
    aer_rrtmg_column(P, nz, taod ? rb(0) : ht[col], cp, ct, cqv, cdz, aod3, aod2, rb(0), prop, o[0], o[1], o[2],
                     o[3]);
    for (int m = 0; m < 4; ++m)
      if (has2[m]) d2[m](i, j) = real(o[m]);
    if (has3)
      for (int k = 0; k < nz; ++k) d3(i, j, k) = real(prop[9 * nz + k]);
  }
};
// Dudhia SWRAD per column (module_ra_sw.F) on the staged inputs: rsw = TTEN1D(NK)/pi3D, gsw; rswc = 0
struct KDudhia {
  int nx, nz, ncol;
  const rb *t, *p, *dz, *pi, *qv, *qc, *qr, *qi, *qs, *qg, *cz, *alb;
  rb solcon, cssca;
  int icloud;
  bool warm_rain;
  rb *rsw, *rswc, *gsw;
  int ci0 = 0, cj0 = 0;
  CPPWRF_HD void operator()(int i, int j) const {
    const int col = (i - ci0) + nx * (j - cj0);
    auto v = [&](const rb* a) { return a ? CSD(a + col, ncol) : CSD(); };
    gsw[col] = dudhia_swpara(nz, v(t), v(p), v(dz), v(qv), v(qc), v(qr), v(qi), v(qs), v(qg), rb(real(cz[col])),
                             alb[col], solcon, icloud, cssca, warm_rain, SD{rsw + col, ncol});
    for (int k = 0; k < nz; ++k) {
      const std::size_t q = std::size_t(k) * ncol + col;
      rsw[q] = rsw[q] / pi[q];
      rswc[q] = rb(0.0);
    }
  }
};
// RTHRATEN = LW (+ SW in daytime), GLW, GSW, SWDOWN = GSW/(1 - ALBEDO)
struct KRadOut {
  int nx, ncol;
  const rb *rlw, *rsw, *glw, *gsw, *cz, *olr, *lwd, *swd, *rlwc, *rswc, *lwcf, *swcf;
  View3<real> rth;
  View2<real> glw_out, gsw_out, swdown_out;
  View2<const real> alb;
  bool diag;  // RTHRATLW/SW and the LW/SW flux diagnostics
  View3<real> rthlw, rthsw, rthlwc, rthswc;
  View2<real> lw[9], sw[8], lwcf_out, swcf_out;
  const rb* o3lw = nullptr;  // o3input != 2: RRTMG_LWRAD's ozone into O3RAD
  View3<real> o3_out;
  const rb* sws = nullptr;  // SwBatchOutput::sfc into RadiationOutputs::swsfc
  View2<real> swsfc[10];
  bool dudhia = false;  // Dudhia SW: added at night too, no SW diagnostics; the direct / diffuse split from ht
  const rb* ht = nullptr;
  rb solcon = 0;
  int ci0 = 0, cj0 = 0;
  CPPWRF_HD void operator()(int i, int j, int k) const {
    const int col = (i - ci0) + nx * (j - cj0);
    const std::size_t q = std::size_t(k) * ncol + col;
    const bool day = cz[col] > rb(0.0);
    rb r = rlw[q];
    if (dudhia || day) r = r + rsw[q];
    rth(i, j, k) = real(r);
    if (o3lw) o3_out(i, j, k) = real(o3lw[q]);
    if (diag) {
      rthlw(i, j, k) = real(rlw[q]);
      rthsw(i, j, k) = real(r) - real(rlw[q]);  // RTHRATENSW = RTHRATEN - RTHRATENLW
      rthlwc(i, j, k) = real(rlwc[q]);
      rthswc(i, j, k) = real(day && !dudhia ? rswc[q] : rb(0.0));
    }
    if (k == 0) {
      glw_out(i, j) = real(glw[col]);
      const real gs = real(day ? gsw[col] : rb(0.0));
      gsw_out(i, j) = gs;
      swdown_out(i, j) = real(rb(gs) / (rb(1.) - rb(alb(i, j))));
      if (diag) {
        for (int d = 0; d < 8; ++d) lw[d](i, j) = real(lwd[std::size_t(d) * ncol + col]);
        lw[8](i, j) = real(olr[col]);
        if (!dudhia)
          for (int d = 0; d < 8; ++d) sw[d](i, j) = real(day ? swd[std::size_t(d) * ncol + col] : rb(0.0));
        lwcf_out(i, j) = real(lwcf[col]);
        if (!dudhia) swcf_out(i, j) = real(day ? swcf[col] : rb(0.0));
      }
      if (sws) {  // RRTMG_SWRAD (0 at night): SWDDNI = SWDDIR / coszen, SWDDNIC = SWDDIRC / coszen
        for (int d = 0; d < 4; ++d) swsfc[d](i, j) = real(day ? sws[std::size_t(d) * ncol + col] : rb(0.0));
        const real dir = real(day ? sws[std::size_t(4) * ncol + col] : rb(0.0));
        const real dirc = real(day ? sws[std::size_t(6) * ncol + col] : rb(0.0));
        swsfc[4](i, j) = dir;
        swsfc[5](i, j) = real(day ? rb(dir) / cz[col] : rb(0.0));
        swsfc[6](i, j) = real(day ? sws[std::size_t(5) * ncol + col] : rb(0.0));
        swsfc[7](i, j) = dirc;
        swsfc[8](i, j) = real(day ? rb(dirc) / cz[col] : rb(0.0));
        const real dif = swsfc[6](i, j), sd = swdown_out(i, j);
        swsfc[9](i, j) = rb(sd) > rb(0.001) ? real(CPPWRF_STD_MIN(rb(dif) / rb(sd), rb(1.0))) : real(0);
      }
      if (dudhia && swsfc[0].p) {  // radiation_driver's direct / diffuse split (0 where coszen <= 1e-3)
        const real czr = real(cz[col]), sd = swdown_out(i, j);
        rb dif = 0, dir = 0;
        swsfc[4](i, j) = real(0);
        swsfc[5](i, j) = real(0);
        swsfc[6](i, j) = real(0);
        if (sw_diffuse_backup(rb(czr), rb(sd), solcon, ht[col], dif, dir)) {
          swsfc[6](i, j) = real(dif);
          swsfc[4](i, j) = real(dir);
          swsfc[5](i, j) = real(rb(swsfc[4](i, j)) / CPPWRF_STD_MAX(rb(czr), rb(1e-4)));
        }
        const real dsw = swsfc[6](i, j);
        swsfc[9](i, j) = rb(sd) > rb(0.001) ? real(CPPWRF_STD_MIN(rb(dsw) / rb(sd), rb(1.0))) : real(0);
      }
    }
  }
};
#endif

}  // namespace

struct RadiationDriver::Impl {
  std::unique_ptr<RrtmgLwTables> lw;
  std::unique_ptr<RrtmLwTables> rrtm;  // RRTM longwave (ra_lw_physics = 1)
  int rrtm_nlayers = 0;
  std::unique_ptr<RrtmgSwTables> sw;
  CamGases gases;
  CamOzone ozone;
  std::vector<rb> xlat, xlong, ozmixm;  // ozmixm: [the worker's column][month][level] (oznini)
  std::vector<rb> own_xlat, own_xlong;  // swint_opt = 1: the worker's columns, row by row
  TegenAerosol tegen;            // aer_opt = 1: the climatology's levels
  std::vector<rb> aerodm;        // aer_opt = 1: [the worker's column][s][m][k] (aerosol_in)
  AerRrtmgParams aer;            // aer_opt = 2: calc_aerosol_rrtmg_sw's options (lut: aer_lut, on the device aerlut_d)
  std::vector<rb> aer_lut;
  const rb *sw_xlat = nullptr, *sw_xlong = nullptr;  // their copies where the kernels run
#if defined(CPPWRF_USE_GPU)
  std::unique_ptr<RrtmgLwBatch> lwb;
  std::unique_ptr<RrtmgSwBatch> swb;
  std::vector<void*> bufs;
  rb* dev(std::size_t n) {
    void* q = dev_alloc(n * sizeof(rb));
    bufs.push_back(q);
    return static_cast<rb*>(q);
  }
  rb *xlat_d = nullptr, *xlong_d = nullptr, *oz_d = nullptr, *pin_d = nullptr;
  // staged inputs, outputs (column fastest)
  rb *dz = nullptr;
  rb *p8w, *t8w, *p3d, *pi3d, *t3d, *qv, *qc, *qi, *qs, *rec, *rei, *res, *cf, *o3;
  rb *qr = nullptr, *qg = nullptr, *ht = nullptr;  // Dudhia SW
  rb* cld3 = nullptr;  // icloud = 3: cal_cldfra3's scratch (3 nz values per column)
  rb *aerodm_d = nullptr, *pina_d = nullptr, *ecaer = nullptr;  // aer_opt = 1: aerosol_in, levels, layer AODs
  rb *aerlut_d = nullptr, *aerp = nullptr;  // aer_opt = 2 / 3: aer_type's tables, the layer properties (42 per level)
  rb *nwfa = nullptr, *nifa = nullptr, *taod = nullptr;  // aer_opt = 3: QNWFA, QNIFA, gt_aod's layer AODs
  rb *tsk, *emiss, *xland, *xice, *snow, *albedo, *cz;
  rb *rlw, *rsw, *glw, *gsw, *olr, *lwd, *swd, *rlwc, *rswc, *lwcf, *swcf, *sws;
  ~Impl() {
    for (void* q : bufs) dev_free(q);
  }
#endif
};

RadiationDriver::RadiationDriver(const Grid& g, const RadiationOptions& o, const std::vector<rb>& xlat,
                                 const std::vector<rb>& xlong)
    : p_(std::make_unique<Impl>()), g_(g), o_(o) {
  if ((o.ra_lw_physics != 4 && o.ra_lw_physics != 1) || (o.ra_sw_physics != 4 && o.ra_sw_physics != 1))
    throw std::runtime_error("radiation: only ra_lw_physics = 4 (RRTMG) or 1 (RRTM) with ra_sw_physics = 4 (RRTMG) or "
                             "1 (Dudhia) are ported");
  // aer_opt = 1 (the Tegen climatology into the RRTMG shortwave, domain 1 only in WRF), 2 (calc_aerosol_rrtmg_sw:
  // the namelist's AOD, Angstrom exponent, single scattering albedo and asymmetry, constant or from aer_type and the
  // relative humidity), 3 (gt_aod: the aerosol-aware Thompson's QNWFA / QNIFA as the layer AODs at 550 nm, then
  // calc_aerosol_rrtmg_sw with aer_type 1 and the spectral properties from the relative humidity)
  if (o.aer_opt < 0 || o.aer_opt > 3)
    throw std::runtime_error("radiation: aer_opt = " + std::to_string(o.aer_opt) + " is not ported (0 to 3)");
  if (o.aer_opt != 0 && o.ra_sw_physics != 4)
    throw std::runtime_error("radiation: aer_opt = " + std::to_string(o.aer_opt) +
                             " is ported with the RRTMG shortwave only");
  if (o.aer_opt == 1 && !o.oznini)
    throw std::runtime_error("radiation: aer_opt = 1 on a nest is not ported (WRF reads the climatology on domain 1)");
  if (o.aer_opt >= 2 && !o.oznini)
    throw std::runtime_error("radiation: aer_opt = " + std::to_string(o.aer_opt) + " on a nest is not ported");
  // aer_opt = 3 without the aerosol-aware Thompson (F_QNWFA) leaves the shortwave without aerosols in WRF: unproven
  if (o.aer_opt == 3 && !o.aer_qnwfa)
    throw std::runtime_error("radiation: aer_opt = 3 is ported with mp_physics = 28 (QNWFA, QNIFA) only");
  // aer_opt = 3 is proven against WRF r8d8 only (no real*4 reference of the aerosol-aware Thompson with it)
  if (o.aer_opt == 3 && sizeof(rb) == 4)
    throw std::runtime_error("radiation: aer_opt = 3 is not ported in the FP32 builds (FP64 only)");
  if (o.aer_opt >= 2)  // calc_aerosol_rrtmg_sw's checks; aod_rate and the tables of aer_type
    p_->aer = aer_rrtmg_params(o.aer_opt, o.aer_type, o.aer_aod550_opt, o.aer_angexp_opt, o.aer_ssa_opt,
                               o.aer_asy_opt, o.aer_aod550_val, o.aer_angexp_val, o.aer_ssa_val, o.aer_asy_val,
                               p_->aer_lut);
  p_->aer.lut = p_->aer_lut.data();
  if (o.o3input != 2 && o.o3input != 0) throw std::runtime_error("radiation: o3input must be 0 or 2");
  // cldovrlp 0 (clear sky only) and the McICA overlaps 1-5 (mcica_subcol_lw/_sw stop for any other icld)
  if (o.cldovrlp < 0 || o.cldovrlp > 5) throw std::runtime_error("radiation: cldovrlp must be 0 to 5");
  if (o.icloud_cu < 0 || o.icloud_cu > 2) throw std::runtime_error("radiation: icloud_cu must be 0, 1 or 2");
  if (o.icloud < 0 || o.icloud > 3) throw std::runtime_error("radiation: icloud must be 0, 1, 2 or 3");
  if (o.swint_opt != 0 && o.swint_opt != 1)
    throw std::runtime_error("radiation: swint_opt = " + std::to_string(o.swint_opt) + " is not ported (0 or 1)");
  if (o.swint_opt == 1 && o.ra_sw_physics != 4)
    throw std::runtime_error("radiation: swint_opt = 1 is ported with the RRTMG shortwave only");
  // icloud = 2 / 3 (cal_cldfra2 / cal_cldfra3) are proven with RRTMG LW and SW without cumulus or BMJ clouds
  if (o.icloud >= 2 && (o.ra_lw_physics != 4 || o.ra_sw_physics != 4))
    throw std::runtime_error("radiation: icloud = 2 or 3 is ported with RRTMG longwave and shortwave only");
  if (o.icloud >= 2 && (o.icloud_cu != 0 || o.bmj_feedback || o.fer_mp))
    throw std::runtime_error("radiation: icloud = 2 or 3 with cu_rad_feedback, bmj_rad_feedback or mp_physics = 5 is "
                             "not ported");
  if (o.fer_mp && o.icloud == 0 && (o.ra_lw_physics == 4 || o.ra_sw_physics == 4))
    throw std::runtime_error("radiation: mp_physics = 5 with icloud = 0 and RRTMG is not ported (RRTMG's FER_MP_HIRES "
                             "branch passes qc and qi outside its icloud test)");
  if (o.bmj_feedback && o.icloud_cu != 0) throw std::runtime_error("radiation: bmj_rad_feedback with icloud_cu");
  // wrf.exe writes NaN cloud fractions with the Dudhia shortwave and the Grell clouds (V1 inputs): not ported
  if (o.ra_sw_physics == 1 && o.icloud_cu == 1)
    throw std::runtime_error("radiation: cu_rad_feedback with a Grell scheme and the Dudhia shortwave is not supported");
  const bool rrtmg_lw = o.ra_lw_physics == 4;
  if (rrtmg_lw) {  // the LW column arrays hold RRTMG_LW_SWEEP_MAX layers: the model's and the buffer layers up to 0 hPa
    RrtmgLwConfig lc;
    lc.p_top = o.p_top;
    if (rrtmg_lw_call_config(g.nz, lc, false, false, false).nlayers > RRTMG_LW_SWEEP_MAX)
      throw std::runtime_error("radiation: RRTMG LW layers (nz + nint(p_top/400 Pa)) exceed " +
                               std::to_string(RRTMG_LW_SWEEP_MAX));
  }
  stepra_ = o.radt == 0 ? 1 : CPPWRF_STD_MAX(1, int(std::lround(rb(o.radt) * rb(60.) / rb(g.dt))));
  if (rrtmg_lw) p_->lw = std::make_unique<RrtmgLwTables>();
  const bool rrtmg_sw = o.ra_sw_physics == 4;
  if (rrtmg_sw) p_->sw = std::make_unique<RrtmgSwTables>();
  // RRTMG tables: phys.table_dir, then CPPWRF's copy (data/rrtmg of the data directory, core/data_dir.hpp)
  // WRF real*4 builds RRTMG's tables in single precision (rb = REAL): the FP32 builds read the dump of that build
  auto rrtmg_table_name = [](const char* band) {
    return std::string("rrtmg_") + band + (sizeof(rb) == 4 ? "_tables_r4.bin" : "_tables.bin");
  };
  auto table_file = [&](const std::string& name) {
    const std::string a = o.table_dir + "/" + name;
    if (std::ifstream(a).good()) return a;
    const std::string b = data_dir() + "/rrtmg/" + name;
    if (std::ifstream(b).good()) return b;
    throw std::runtime_error("radiation: cannot find " + name + " in " + o.table_dir + " or the data directory");
  };
  if (rrtmg_lw && !load_rrtmg_lw_tables(table_file(rrtmg_table_name("lw")), *p_->lw))
    throw std::runtime_error("radiation: cannot read rrtmg_lw_tables.bin");
  if (!rrtmg_lw) {  // rrtminit (phy_init): rrtm_lookuptable reads RRTM_DATA of the run directory
    p_->rrtm = std::make_unique<RrtmLwTables>();
    std::string err;
    if (!load_rrtm_lw_tables(o.table_dir + "/RRTM_DATA", *p_->rrtm, err)) throw std::runtime_error("radiation: " + err);
    p_->rrtm_nlayers = rrtm_lw_nlayers(g.nz, o.p_top);
    if (p_->rrtm_nlayers > 1022)  // o3data's level array (WRF: automatic arrays)
      throw std::runtime_error("radiation: ra_lw_physics = 1 (RRTM) holds at most 1022 layers (model and buffer "
                               "layers); this domain has " + std::to_string(p_->rrtm_nlayers));
  }
  if (rrtmg_sw && !load_rrtmg_sw_tables(table_file(rrtmg_table_name("sw")), *p_->sw))
    throw std::runtime_error("radiation: cannot read rrtmg_sw_tables.bin");
  // the SW column arrays (CPU and GPU) hold RRTMG_SW_COL_MAX layers: the model's and the one above the top (WRF:
  // mxlay = 203)
  if (rrtmg_sw && g.nz + 1 > RRTMG_SW_COL_MAX)
    throw std::runtime_error("radiation: RRTMG SW layers (nz + 1) exceed " + std::to_string(RRTMG_SW_COL_MAX));
  if (o.ghg_input == 1) p_->gases.load(o.table_dir + "/CAMtr_volume_mixing_ratio");
  p_->xlat = xlat;
  p_->xlong = xlong;
  if (o.swint_opt == 1) {  // calc_coszen's latitudes / longitudes of the worker's columns, row by row
    const tile::PatchBox ob = tile::own_box(g);
    for (int j = ob.j0; j < ob.j1; ++j)
      for (int i = ob.i0; i < ob.i1; ++i) {
        p_->own_xlat.push_back(xlat[std::size_t(i) + std::size_t(g.nx) * j]);
        p_->own_xlong.push_back(xlong[std::size_t(i) + std::size_t(g.nx) * j]);
      }
    p_->sw_xlat = p_->own_xlat.data();
    p_->sw_xlong = p_->own_xlong.data();
  }
  if (o.o3input == 2) {  // oznini (phy_init, domain 1 only)
    // the columns the worker owns (a decomposed run: its patch), row by row
    const tile::PatchBox ob = tile::own_box(g);
    const std::size_t onx = std::size_t(ob.i1 - ob.i0), nc = onx * std::size_t(ob.j1 - ob.j0);
    const std::size_t per = std::size_t(CamOzone::nmon) * CamOzone::levsiz;
    p_->ozmixm.assign(nc * per, rb(0.0));
    if (o.oznini) {
      p_->ozone.load(o.table_dir);
      for (int j = ob.j0; j < ob.j1; ++j)
        for (int i = ob.i0; i < ob.i1; ++i)
          p_->ozone.column(xlat[std::size_t(i) + std::size_t(g.nx) * j],
                           &p_->ozmixm[(std::size_t(i - ob.i0) + onx * std::size_t(j - ob.j0)) * per]);
    } else {
      p_->ozone.pin.assign(CamOzone::levsiz, rb(0.0));
    }
  }
  if (o.aer_opt == 1) {  // aerosol_in (phy_init, domain 1): the worker's columns, row by row
    const tile::PatchBox ob = tile::own_box(g);
    const std::size_t onx = std::size_t(ob.i1 - ob.i0), nc = onx * std::size_t(ob.j1 - ob.j0);
    p_->tegen.load(o.table_dir);
    p_->aerodm.assign(nc * TegenAerosol::per_column, rb(0.0));
    for (int j = ob.j0; j < ob.j1; ++j)
      for (int i = ob.i0; i < ob.i1; ++i) {
        const std::size_t c = std::size_t(i) + std::size_t(g.nx) * j;
        p_->tegen.column(xlat[c], xlong[c],
                         &p_->aerodm[(std::size_t(i - ob.i0) + onx * std::size_t(j - ob.j0)) * TegenAerosol::per_column]);
      }
  }
#if defined(CPPWRF_USE_GPU)
  {
    Impl& q = *p_;
    // the columns the worker owns (a decomposed run: its patch), row by row
    const tile::PatchBox ob = tile::own_box(g);
    const int cnx = ob.i1 - ob.i0;
    const std::size_t nc = std::size_t(cnx) * std::size_t(ob.j1 - ob.j0), n3 = nc * g.nz, n3w = nc * (g.nz + 1);
    auto up = [&](const std::vector<rb>& h) {
      rb* d = q.dev(std::max<std::size_t>(h.size(), 1));
      if (!h.empty()) copy_to_dev(d, h.data(), h.size() * sizeof(rb));
      return d;
    };
    auto own = [&](const std::vector<rb>& h, std::size_t per) {  // per values per column of the domain
      if (h.empty() || !g.patched()) return up(h);
      std::vector<rb> l(nc * per);
      for (int j = ob.j0; j < ob.j1; ++j)
        for (int i = ob.i0; i < ob.i1; ++i)
          std::copy_n(&h[(std::size_t(i) + std::size_t(g.nx) * j) * per], per,
                      &l[(std::size_t(i - ob.i0) + std::size_t(cnx) * (j - ob.j0)) * per]);
      return up(l);
    };
    q.xlat_d = own(xlat, 1);
    q.xlong_d = own(xlong, 1);
    if (o.swint_opt == 1) {
      q.sw_xlat = up(q.own_xlat);
      q.sw_xlong = up(q.own_xlong);
    }
    q.oz_d = up(q.ozmixm);  // the worker's columns already
    q.pin_d = up(q.ozone.pin);
    q.p8w = q.dev(n3w); q.t8w = q.dev(n3w);
    for (rb** a : {&q.p3d, &q.pi3d, &q.t3d, &q.qv, &q.qc, &q.qi, &q.qs, &q.rec, &q.rei, &q.res, &q.cf, &q.o3, &q.dz,
                       &q.rlw, &q.rsw, &q.rlwc, &q.rswc})
      *a = q.dev(n3);
    for (rb** a : {&q.tsk, &q.emiss, &q.xland, &q.xice, &q.snow, &q.albedo, &q.cz, &q.glw, &q.gsw, &q.olr, &q.lwcf, &q.swcf}) *a = q.dev(nc);
    q.lwd = q.dev(8 * nc);
    q.swd = q.dev(8 * nc);
    q.sws = q.dev(7 * nc);
    RrtmgLwConfig lc;
    lc.p_top = o.p_top;
    if (rrtmg_lw)
      q.lwb = std::make_unique<RrtmgLwBatch>(*q.lw, rrtmg_lw_call_config(g.nz, lc, false, false, false).nlayers,
                                             int(nc));
    if (rrtmg_sw) q.swb = std::make_unique<RrtmgSwBatch>(*q.sw, g.nz + 1, int(nc), o.aer_opt != 0);
    if (o.aer_opt == 1) {
      q.aerodm_d = up(q.aerodm);
      q.pina_d = up(q.tegen.pin);
      q.ecaer = q.dev(6 * n3);
    }
    if (o.aer_opt >= 2) {
      q.aerlut_d = up(q.aer_lut);
      q.aerp = q.dev(42 * n3);
    }
    if (o.aer_opt == 3) {
      q.nwfa = q.dev(n3);
      q.nifa = q.dev(n3);
      q.taod = q.dev(n3);
    }
    for (rb** a : {&q.qr, &q.qg}) *a = q.dev(n3);
    q.ht = q.dev(nc);
    if (o.icloud == 3) q.cld3 = q.dev(3 * n3);
  }
#endif
}

RadiationDriver::~RadiationDriver() = default;

void RadiationDriver::set_latlon(const std::vector<rb>& xlat, const std::vector<rb>& xlong) {
  if (xlat.size() != p_->xlat.size() || xlong.size() != p_->xlong.size())
    throw std::logic_error("RadiationDriver::set_latlon: the domain's columns differ");
  if (g_.patched()) throw std::logic_error("RadiationDriver::set_latlon: a decomposed run");
  if (o_.swint_opt == 1) throw std::logic_error("RadiationDriver::set_latlon: swint_opt = 1 (one domain only)");
  p_->xlat = xlat;
  p_->xlong = xlong;
#if defined(CPPWRF_USE_GPU)
  if (!xlat.empty()) copy_to_dev(p_->xlat_d, xlat.data(), xlat.size() * sizeof(rb));
  if (!xlong.empty()) copy_to_dev(p_->xlong_d, xlong.data(), xlong.size() * sizeof(rb));
#endif
}

bool RadiationDriver::run(long itimestep, rb xtime, rb julian, int yr, const RadiationInputs& in,
                          const RadiationOutputs& out, bool adapt_step_flag, real curr_secs, real* radtacttime) {
  // run decision (module_radiation_driver.F:1083-1138); the adaptive time step's first call sets the activation time
  const bool doing_adapt_dt = adapt_step_flag;
  if (doing_adapt_dt && *radtacttime == real(rb(0.))) *radtacttime = curr_secs + real(o_.radt) * real(rb(60.));
  bool run_param = itimestep == 1 || o_.radt == rb(0.) || stepra_ == 1;
  if (!run_param && !doing_adapt_dt) run_param = int(itimestep % stepra_) == 1 + o_.ra_call_offset;
  if (!run_param && doing_adapt_dt && curr_secs >= *radtacttime) {
    run_param = true;
    *radtacttime = curr_secs + real(o_.radt) * real(60);
  }
  if (run_param) run_radiation(itimestep, xtime, julian, yr, in, out);
  if (o_.swint_opt == 1) swint(itimestep, xtime, julian, in, out, run_param);
  return run_param;
}

void RadiationDriver::swint(long itimestep, rb xtime, rb julian, const RadiationInputs& in, const RadiationOutputs& out,
                            bool rad_step) {
  if (!out.swsfc[0] || !out.swint[0]) throw std::logic_error("radiation: swint_opt = 1 needs SWDDIR ... and its state");
  rb declin, solcon;
  radconst(julian, declin, solcon);  // the step's radconst and calc_coszen (coszen_loc, hrang_loc)
  const tile::PatchBox ob = tile::own_box(g_);
  KSwint k{};
  k.cnx = ob.i1 - ob.i0; k.ci0 = ob.i0; k.cj0 = ob.j0; k.gnx = g_.nx;
  k.julian = julian; k.xtime = xtime; k.gmt = o_.gmt; k.declin = declin;
  k.xlat = p_->sw_xlat; k.xlong = p_->sw_xlong;
  k.zero = itimestep == 1;
  k.update = rad_step;
  k.bb = out.swint[0]->view(); k.bx = out.swint[1]->view(); k.gg = out.swint[2]->view(); k.gx = out.swint[3]->view();
  k.czref = out.swint[4]->view(); k.sdref = out.swint[5]->view(); k.sddref = out.swint[6]->view();
  k.swddir = out.swsfc[4]->view(); k.swdown = out.swdown->view(); k.swddif = out.swsfc[6]->view();
  k.swddni = out.swsfc[5]->view(); k.gsw = out.gsw->view();
  k.coszen = out.coszen->cview(); k.albedo = in.albedo->cview();
  column_for(Range2D{ob.i0, ob.i1, ob.j0, ob.j1}, k);
}

void RadiationDriver::run_radiation(long itimestep, rb xtime, rb julian, int yr, const RadiationInputs& in,
                                    const RadiationOutputs& out) {
  rb declin, solcon;
  radconst(julian, declin, solcon);  // Solar_step (radconst before calc_coszen)
  declin_ = declin;
  solcon_ = solcon;
  RrtmgLwConfig lc;
  lc.icloud = o_.icloud; lc.cldovrlp = o_.cldovrlp; lc.idcor = o_.idcor; lc.p_top = o_.p_top;
  lc.yr = yr; lc.julian = julian; lc.o3input = o_.o3input;
  if (o_.ghg_input == 1) {
    // read_CAMgases' REAL(8) co2 .. cfc12, rounded to rb where RRTMG stores them (co2vmr(ncol,k) = co2)
    double g[5];
    p_->gases.interpolate(yr, julian, g[0], g[1], g[2], g[3], g[4]);
    lc.co2 = rb(g[0]); lc.n2o = rb(g[1]); lc.ch4 = rb(g[2]); lc.cfc11 = rb(g[3]); lc.cfc12 = rb(g[4]);
  } else {
    rrtmg_default_gases(lc);
  }
  RrtmgSwConfig sc;
  sc.icloud = o_.icloud; sc.cldovrlp = o_.cldovrlp; sc.idcor = o_.idcor; sc.p_top = o_.p_top; sc.yr = yr;
  sc.julian = julian; sc.solcon = solcon; sc.o3input = o_.o3input; sc.co2 = lc.co2; sc.n2o = lc.n2o; sc.ch4 = lc.ch4;
  int nm = 0, np = 0;
  rb f1 = 0, f2 = 0;
  if (o_.o3input == 2) ozone_time_weights(julian, nm, np, f1, f2);
  int anm = 0, anp = 0;  // aer_opt = 1: aer_time_int's months and weights (as ozn_time_int's)
  rb af1 = 0, af2 = 0;
  if (o_.aer_opt == 1) ozone_time_weights(julian, anm, anp, af1, af2);
  const std::size_t per = std::size_t(CamOzone::nmon) * CamOzone::levsiz;
#if defined(CPPWRF_USE_GPU)
  {
    (void)per;
    Impl& q = *p_;
    const int nz = g_.nz;
    const tile::PatchBox ob = tile::own_box(g_);  // the worker's columns (the domain without a decomposition)
    const int cnx = ob.i1 - ob.i0, ncol = cnx * (ob.j1 - ob.j0);
    const bool dudhia = o_.ra_sw_physics == 1, rrtm = o_.ra_lw_physics == 1;
    // bmj_rad_feedback adds QCCONV / QICONV to qc / qi: WRF's moist(P_QC) / moist(P_QI) without F_QC / F_QI is its
    // scalar placeholder, not ported
    if (o_.bmj_feedback && (!in.qc || !in.qi))
      throw std::runtime_error("radiation: bmj_rad_feedback needs a microphysics scheme with cloud water and ice");
    if (in.qc && !in.qi && in.qs) throw std::runtime_error("radiation: F_QC, F_QS without F_QI is not ported");
    const bool clouds = o_.icloud != 0 && in.qc != nullptr;
    icloud_checks(o_.icloud, in);
    KStageAll ks{};
    ks.nx = cnx; ks.nz = nz; ks.ncol = ncol; ks.n3 = 0;
    ks.ci0 = ob.i0; ks.cj0 = ob.j0;
    ks.f3w[0] = in.p_hyd_w->cview(); ks.d3w[0] = q.p8w;
    ks.f3w[1] = in.t8w->cview();     ks.d3w[1] = q.t8w;
    auto add3 = [&](const Field3* f, rb* d) {
      if (f) {
        ks.f3[ks.n3] = f->cview();
        ks.d3[ks.n3] = d;
        ++ks.n3;
      }
    };
    add3(in.p_hyd, q.p3d); add3(in.pi_phy, q.pi3d); add3(in.t_phy, q.t3d); add3(in.qv, q.qv);
    add3(in.qc, q.qc); add3(in.qi, q.qi); add3(in.qs, q.qs);
    add3(in.re_cloud, q.rec); add3(in.re_ice, q.rei); add3(in.re_snow, q.res);
    add3(in.dz8w, q.dz);
    // RRTMG's "MP option 3" (WSM3: qc without qi): below 273.15 K the cloud water is ice and the rain snow
    const bool split3 = in.qc && !in.qi && !o_.warm_rain;
    if (dudhia || rrtm || split3) add3(in.qr, q.qr);
    if (dudhia) add3(in.qg, q.qg);
    if (o_.aer_opt == 3) {  // gt_aod
      add3(in.qnwfa, q.nwfa);
      add3(in.qnifa, q.nifa);
    }
    if (dudhia || o_.aer_opt == 2) {  // Dudhia: the direct / diffuse split; aer_opt = 2: aod_profiler
      ks.ht = in.ht->view();
      ks.dht = q.ht;
    }
    ks.f2[0] = in.tsk->cview();    ks.d2[0] = q.tsk;
    ks.f2[1] = in.emiss->cview();  ks.d2[1] = q.emiss;
    ks.f2[2] = in.xland->cview();  ks.d2[2] = q.xland;
    ks.f2[3] = in.xice->cview();   ks.d2[3] = q.xice;
    ks.f2[4] = in.snow->cview();   ks.d2[4] = q.snow;
    ks.f2[5] = in.albedo->cview(); ks.d2[5] = q.albedo;
    parallel_for(Range3D{ob.i0, ob.i1, ob.j0, ob.j1, 0, nz + 1}, ks);
    KRadColumn kc{};
    kc.nx = cnx; kc.nz = nz; kc.ncol = ncol;
    kc.ci0 = ob.i0; kc.cj0 = ob.j0; kc.gnx = g_.nx;
    kc.julian = julian; kc.xtime_mid = xtime + o_.radt * rb(0.5); kc.gmt = o_.gmt; kc.declin = declin;
    kc.xlat = q.xlat_d; kc.xlong = q.xlong_d;
    kc.o3input = o_.o3input; kc.ozmixm = q.oz_d; kc.pin = q.pin_d; kc.nm = nm; kc.np = np; kc.f1 = f1; kc.f2 = f2;
    kc.clouds = clouds;
    kc.fer = o_.fer_mp;
    kc.p = q.p3d; kc.t = q.t3d; kc.qv = q.qv; kc.qc = in.qc ? q.qc : nullptr; kc.qi = in.qi ? q.qi : nullptr;
    kc.qs = in.qs ? q.qs : nullptr;
    kc.o3 = q.o3; kc.cf = q.cf; kc.cz = q.cz;
    kc.has_cldfra = out.cldfra != nullptr;
    if (out.cldfra) kc.cldfra_out = out.cldfra->view();
    kc.coszen_out = out.coszen->view();
    kc.has_diag = out.hrang != nullptr;
    if (kc.has_diag) { kc.hrang_out = out.hrang->view(); kc.o3_out = out.o3rad->view(); }
    kc.o3_field = !o_.oznini && out.o3rad;
    if (kc.o3_field) kc.o3_in = out.o3rad->cview();
    kc.bl_clouds = in.cldfra_bl != nullptr && in.qc;  // as the host path; with F_QC (clouds) only
    kc.itimestep = itimestep;
    kc.qcw = in.qc ? q.qc : nullptr; kc.qiw = in.qi ? q.qi : nullptr;
    if (kc.bl_clouds) {
      kc.cfbl = in.cldfra_bl->cview(); kc.qcbl = in.qc_bl->cview(); kc.qibl = in.qi_bl->cview();
    }
    kc.icloud_cu = o_.icloud_cu;
    if (o_.icloud_cu != 0) {
      kc.qccu = in.qc_cu->cview(); kc.qicu = in.qi_cu->cview();
      kc.cfdp = in.cldfra_dp->cview(); kc.cfsh = in.cldfra_sh->cview();
    }
    kc.bmj = o_.bmj_feedback;
    if (kc.bmj) { kc.qcconv = in.qcconv->cview(); kc.qiconv = in.qiconv->cview(); kc.ccldfra = in.ccldfra->cview(); }
    kc.icloud = o_.icloud; kc.gridkm = o_.gridkm; kc.xland = q.xland; kc.dz = q.dz; kc.scr = q.cld3;
    column_for(Range2D{ob.i0, ob.i1, ob.j0, ob.j1}, kc);
    if (o_.icloud == 3) fatal_check();  // cal_cldfra3: 'FATAL ERROR, problem in temperature profile.'
    if (o_.aer_opt == 1) {
      KTegen kt{cnx, nz, ncol, ob.i0, ob.j0, q.aerodm_d, q.pina_d, q.p3d, q.p8w, anm, anp, af1, af2, q.ecaer,
                out.aodtot != nullptr, {}};
      if (out.aodtot) kt.aod = out.aodtot->view();
      column_for(Range2D{ob.i0, ob.i1, ob.j0, ob.j1}, kt);
    }
    if (o_.aer_opt >= 2) {
      KAerRrtmg ka{};
      ka.nx = cnx; ka.nz = nz; ka.ncol = ncol; ka.ci0 = ob.i0; ka.cj0 = ob.j0;
      ka.P = q.aer;
      ka.P.lut = q.aerlut_d;
      ka.p = q.p3d; ka.t = q.t3d; ka.qv = q.qv; ka.dz = q.dz; ka.ht = q.ht; ka.aerp = q.aerp;
      if (o_.aer_opt == 3) {
        ka.nwfa = q.nwfa; ka.nifa = q.nifa; ka.taod = q.taod;
        ka.has_t3 = out.taod5503d != nullptr;
        if (ka.has_t3) ka.t3 = out.taod5503d->view();
        ka.has_t2 = out.taod5502d != nullptr;
        if (ka.has_t2) ka.t2 = out.taod5502d->view();
      }
      for (int m = 0; m < 4; ++m) {
        ka.has2[m] = out.aer2d[m] != nullptr;
        if (ka.has2[m]) ka.d2[m] = out.aer2d[m]->view();
      }
      ka.has3 = out.aod5503d != nullptr;
      if (ka.has3) ka.d3 = out.aod5503d->view();
      column_for(Range2D{ob.i0, ob.i1, ob.j0, ob.j1}, ka);
    }
    LwBatchInput li{};
    li.ncol = ncol;
    li.col_begin = 0;
    li.col_end = ncol;
    li.tsk = q.tsk; li.emiss = q.emiss; li.xland = q.xland; li.xice = q.xice; li.snow = q.snow;
    li.p8w = q.p8w; li.t8w = q.t8w; li.p3d = q.p3d; li.pi3d = q.pi3d; li.t3d = q.t3d; li.qv = q.qv; li.cldfra = q.cf;
    li.o3 = q.o3; li.xlat = q.xlat_d; li.dz8w = q.dz;
    li.qc = in.qc ? q.qc : nullptr; li.qi = in.qi ? q.qi : nullptr; li.qs = in.qs ? q.qs : nullptr;
    li.re_cloud = in.re_cloud ? q.rec : nullptr; li.re_ice = in.re_ice ? q.rei : nullptr;
    li.re_snow = in.re_snow ? q.res : nullptr;
    li.split3 = split3; li.qr = in.qr ? q.qr : nullptr;
    if (!in.qr) li.split3 = false;
    LwBatchOutput lo{q.rlw, q.glw, q.olr, q.lwd, q.rlwc, q.lwcf};
    // O3RAD from RRTMG_LWRAD (o33d is not read); RRTM leaves it to the driver's CAM ozone (o3input = 2)
    const bool o3lw = !rrtm && o_.o3input != 2 && out.o3rad != nullptr;
    if (o3lw) lo.o3 = q.o3;
    if (rrtm) {
      // RRTMLWRAD on the host from the staged columns (cloud fractions, BL and cumulus clouds included); no LW flux
      // diagnostics and LWCF (RRTMG only): 0. RRTM LW (rrtm_lw.cpp) is double in every build: the staged rb columns
      // are read back as double (widened in the FP32 builds), the tendencies and fluxes stored as rb (rounded once)
      const std::size_t nc = std::size_t(ncol), n3 = nc * nz, n3w = nc * (nz + 1);
      auto col3 = [&](const rb* d) { return staged_double(d, n3); };
      auto col2 = [&](const rb* d) { return staged_double(d, nc); };
      auto opt3 = [&](bool has, const rb* d) { return has ? col3(d) : std::vector<double>(); };
      const std::vector<double> wp8w = staged_double(q.p8w, n3w), wt8w = staged_double(q.t8w, n3w);
      const std::vector<double> wp = col3(q.p3d), wt = col3(q.t3d), wdz = col3(q.dz), wpi = col3(q.pi3d),
                                wqv = col3(q.qv), wcf = col3(q.cf), wtsk = col2(q.tsk), wem = col2(q.emiss);
      const std::vector<double> wqc = opt3(in.qc, q.qc), wqr = opt3(in.qr, q.qr), wqi = opt3(in.qi, q.qi),
                                wqs = opt3(in.qs, q.qs);
      const RrtmLwBatchInput bi{ncol, nz, wp8w.data(), wt8w.data(), wp.data(), wt.data(), wdz.data(), wpi.data(),
                                wqv.data(), in.qc ? wqc.data() : nullptr, in.qr ? wqr.data() : nullptr,
                                in.qi ? wqi.data() : nullptr, in.qs ? wqs.data() : nullptr, wcf.data(), wtsk.data(),
                                wem.data(), in.qi != nullptr, lc.co2, lc.n2o, lc.ch4, cst::r_d, cst::g, o_.icloud,
                                o_.warm_rain, li.col_begin, li.col_end};
      std::vector<double> wrlw(n3), wrlwc(n3), wglw(nc), wolr(nc);
      rrtm_lw_batch(*q.rrtm, bi, q.rrtm_nlayers, wrlw.data(), wrlwc.data(), wglw.data(), wolr.data());
      store_staged(q.rlw, wrlw);
      store_staged(q.rlwc, wrlwc);
      store_staged(q.glw, wglw);
      store_staged(q.olr, wolr);
      store_staged(q.lwd, std::vector<double>(8 * nc, 0.0));
      store_staged(q.lwcf, std::vector<double>(nc, 0.0));
    } else {
      q.lwb->run(rrtmg_lw_call_config(nz, lc, in.re_cloud, in.re_ice, in.re_snow), li, lo);
    }
    if (dudhia) {
      KDudhia kd{cnx, nz, ncol, q.t3d, q.p3d, q.dz, q.pi3d, q.qv, in.qc ? q.qc : nullptr, in.qr ? q.qr : nullptr,
                 in.qi ? q.qi : nullptr, in.qs ? q.qs : nullptr, in.qg ? q.qg : nullptr, q.cz, q.albedo, solcon,
                 dudhia_cssca(o_.swrad_scat), o_.icloud, o_.warm_rain, q.rsw, q.rswc, q.gsw};
      kd.ci0 = ob.i0; kd.cj0 = ob.j0;
      column_for(Range2D{ob.i0, ob.i1, ob.j0, ob.j1}, kd);
    } else {
      SwBatchInput si{};
      si.ncol = ncol; si.col_begin = li.col_begin; si.col_end = li.col_end; si.coszen = q.cz; si.albedo = q.albedo; si.xland = q.xland; si.xice = q.xice; si.snow = q.snow;
      si.p8w = q.p8w; si.t8w = q.t8w; si.p3d = q.p3d; si.pi3d = q.pi3d; si.t3d = q.t3d; si.qv = q.qv; si.cldfra = q.cf;
      si.o3 = q.o3; si.xlat = q.xlat_d; si.dz8w = q.dz; si.qc = li.qc; si.qi = li.qi; si.qs = li.qs;
      si.split3 = li.split3; si.qr = li.qr;
      si.re_cloud = li.re_cloud; si.re_ice = li.re_ice; si.re_snow = li.re_snow;
      si.ecaer = o_.aer_opt == 1 ? q.ecaer : nullptr;
      si.aerp = o_.aer_opt >= 2 ? q.aerp : nullptr;
      q.swb->run(rrtmg_sw_call_config(nz, sc), si,
                 SwBatchOutput{q.rsw, q.gsw, q.swd, q.rswc, q.swcf, out.swsfc[0] ? q.sws : nullptr});
    }
    KRadOut ko{cnx, ncol, q.rlw, q.rsw, q.glw, q.gsw, q.cz, q.olr, q.lwd, q.swd, q.rlwc, q.rswc, q.lwcf, q.swcf,
               out.rthraten->view(), out.glw->view(), out.gsw->view(), out.swdown->view(), in.albedo->cview(),
               out.rthratlw != nullptr};
    if (o3lw) {
      ko.o3lw = q.o3;
      ko.o3_out = out.o3rad->view();
    }
    if (ko.diag) {
      ko.rthlwc = out.rthratlwc->view();
      ko.rthswc = out.rthratswc->view();
      ko.lwcf_out = out.lwcf->view();
      ko.swcf_out = out.swcf->view();
      ko.rthlw = out.rthratlw->view();
      ko.rthsw = out.rthratsw->view();
      for (int d = 0; d < 9; ++d) ko.lw[d] = out.lw[d]->view();
      for (int d = 0; d < 8; ++d) ko.sw[d] = out.sw[d]->view();
    }
    if (out.swsfc[0]) {
      if (!dudhia) ko.sws = q.sws;
      for (int d = 0; d < 10; ++d) ko.swsfc[d] = out.swsfc[d]->view();
    }
    ko.dudhia = dudhia;
    ko.ht = q.ht;
    ko.solcon = solcon;
    ko.ci0 = ob.i0; ko.cj0 = ob.j0;
    parallel_for(Range3D{ob.i0, ob.i1, ob.j0, ob.j1, 0, nz}, ko);
    return;
  }
#else
  const int nx = g_.nx, ny = g_.ny, nz = g_.nz;
  // inputs to the host
  std::vector<real> t, p, pw, pi, rho, dz, tw, qv, qc, qi, qs, rec, rei, res, tsk, alb, ems, xland, xice, snow, cfbl,
      qcbl, qibl, qccu, qicu, cfdp, cfsh, qr, qg, ht;
  in.t_phy->download(t); in.p_hyd->download(p); in.p_hyd_w->download(pw); in.pi_phy->download(pi);
  in.rho->download(rho); in.dz8w->download(dz); in.t8w->download(tw); in.qv->download(qv);
  if (in.qc) in.qc->download(qc);
  if (in.qi) in.qi->download(qi);
  if (in.qs) in.qs->download(qs);
  const bool dudhia = o_.ra_sw_physics == 1, rrtm = o_.ra_lw_physics == 1;
  if ((dudhia || rrtm || (in.qc && !in.qi && !o_.warm_rain)) && in.qr) in.qr->download(qr);
  if (dudhia && in.qg) in.qg->download(qg);
  if (dudhia || o_.aer_opt == 2) in.ht->download(ht);
  std::vector<real> nwfa, nifa;  // aer_opt = 3: gt_aod
  if (o_.aer_opt == 3) {
    in.qnwfa->download(nwfa);
    in.qnifa->download(nifa);
  }
  if (in.re_cloud) in.re_cloud->download(rec);
  if (in.re_ice) in.re_ice->download(rei);
  if (in.re_snow) in.re_snow->download(res);
  const bool bl_clouds = in.cldfra_bl != nullptr;
  if (bl_clouds) { in.cldfra_bl->download(cfbl); in.qc_bl->download(qcbl); in.qi_bl->download(qibl); }
  if (o_.icloud_cu != 0) {
    in.qc_cu->download(qccu); in.qi_cu->download(qicu); in.cldfra_dp->download(cfdp); in.cldfra_sh->download(cfsh);
  }
  std::vector<real> qcconv, qiconv, ccldfra;
  if (o_.bmj_feedback) { in.qcconv->download(qcconv); in.qiconv->download(qiconv); in.ccldfra->download(ccldfra); }
  // icloud = 1 with F_QC or F_QI: cal_cldfra1 (else CLDFRA = 0); qc is required with qi (WSM/Kessler)
  const bool clouds = o_.icloud != 0 && in.qc != nullptr;
  icloud_checks(o_.icloud, in);
  // bmj_rad_feedback adds QCCONV / QICONV to qc / qi: WRF's moist(P_QC) / moist(P_QI) without F_QC / F_QI is its
  // scalar placeholder, not ported
  if (o_.bmj_feedback && (!in.qc || !in.qi))
    throw std::runtime_error("radiation: bmj_rad_feedback needs a microphysics scheme with cloud water and ice");
  if (in.qc && !in.qi && in.qs) throw std::runtime_error("radiation: F_QC, F_QS without F_QI is not ported");
  in.tsk->download(tsk); in.albedo->download(alb); in.emiss->download(ems); in.xland->download(xland);
  in.xice->download(xice); in.snow->download(snow);
  const Layout &Lm = in.t_phy->layout(), &Lw = in.p_hyd_w->layout(), &Lt8 = in.t8w->layout(),
               &L2 = in.tsk->layout();
  std::vector<real> rth(out.rthraten->layout().total, real(0)), glw(out.glw->layout().total, real(0)),
      gsw(out.gsw->layout().total, real(0)), swdown(out.swdown->layout().total, real(0)),
      coszen(out.coszen->layout().total, real(0)), cldfra(out.cldfra ? out.cldfra->layout().total : 0, real(0)),
      aodtot(out.aodtot ? out.aodtot->layout().total : 0, real(0));
  // aer_opt = 2: AOD5502D, ANGEXP2D, AERSSA2D, AERASY2D, AOD5503D
  std::vector<std::vector<real>> aer2(4);
  for (int m = 0; m < 4; ++m)
    if (out.aer2d[m]) aer2[std::size_t(m)].assign(out.aer2d[m]->layout().total, real(0));
  std::vector<real> aod3(out.aod5503d ? out.aod5503d->layout().total : 0, real(0));
  // aer_opt = 3: TAOD5503D, TAOD5502D
  std::vector<real> taod3(out.taod5503d ? out.taod5503d->layout().total : 0, real(0)),
      taod2(out.taod5502d ? out.taod5502d->layout().total : 0, real(0));
  const Layout &Lo3 = out.rthraten->layout(), &Lo2 = out.glw->layout();
  const bool diag = out.rthratlw != nullptr;
  const bool o3nest = !o_.oznini && out.o3rad;  // a nest: o3rad as the parent forced it
  std::vector<real> o3h;
  if (o3nest) out.o3rad->download(o3h);
  std::vector<real> rthlw(diag ? Lo3.total : 0, real(0)), rthsw(diag ? Lo3.total : 0, real(0)),
      rthlwc(diag ? Lo3.total : 0, real(0)), rthswc(diag ? Lo3.total : 0, real(0)),
      o3r(diag ? Lo3.total : 0, real(0));
  std::vector<real> lwcf2(diag ? Lo2.total : 0, real(0)), swcf2(diag ? Lo2.total : 0, real(0)),
      hrang2(diag ? Lo2.total : 0, real(0));
  std::vector<std::vector<real>> lwd(diag ? 9 : 0, std::vector<real>(Lo2.total, real(0))),
      swd(diag ? 8 : 0, std::vector<real>(Lo2.total, real(0))),
      swsfc(out.swsfc[0] ? 10 : 0, std::vector<real>(Lo2.total, real(0)));

  Range2D own{0, nx, 0, ny};
  tile::clip(own);  // a tile: its own columns (the others' inputs are not set)
  const int own_nx = own.i1 - own.i0, own_cols = own_nx * (own.j1 - own.j0);
#pragma omp parallel
  {
    auto lws = std::make_unique<RrtmgLwWorkspace>();
    std::unique_ptr<RrtmLwWorkspace> rws;
    if (rrtm) rws = std::make_unique<RrtmLwWorkspace>(nz, p_->rrtm_nlayers);
    std::string rmsg;
    auto sws = std::make_unique<RrtmgSwWorkspace>();
    std::vector<rb> cp8w(nz + 1), ct8w(nz + 1), cp(nz), cpi(nz), cdz(nz), ct(nz), crho(nz), cqv(nz),
        zero(nz, rb(0.0)), ccf(nz, rb(0.0)), co3(nz, rb(0.0)), rlw(nz), rlwc(nz), rsw(nz), rswc(nz), cqc(nz, rb(0.0)),
        cqi(nz, rb(0.0)), cqs(nz, rb(0.0)), crec(nz), crei(nz), cres(nz), cqr(nz, rb(0.0)), cqg(nz, rb(0.0)),
        sqc(nz), sqi(nz), sqs(nz), scr(o_.icloud == 3 ? 3 * nz : 0), caer(o_.aer_opt == 1 ? 6 * nz : 0),
        caerp(o_.aer_opt >= 2 ? 42 * nz : 0), cnwfa(o_.aer_opt == 3 ? nz : 0), cnifa(o_.aer_opt == 3 ? nz : 0),
        ctaod(o_.aer_opt == 3 ? nz : 0);
    // RRTMG_LWRAD / RRTMG_SWRAD "for MP option 3" (no F_QI, not warm_rain): QI1D = QC1D, QS1D = QR1D, QC1D = 0
    // below 273.15 K, on copies (cqc stays as cal_cldfra1 and Dudhia see it)
    const bool split3 = in.qc && !in.qi && !o_.warm_rain;
    auto split_mp3 = [&] {
      for (int k = 0; k < nz; ++k) {
        sqc[k] = cqc[k]; sqi[k] = cqi[k]; sqs[k] = cqs[k];
        if (split3 && ct[k] < rb(273.15)) {
          sqi[k] = CPPWRF_STD_MAX(rb(0.0), cqc[k]);
          sqs[k] = CPPWRF_STD_MAX(rb(0.0), cqr[k]);
          sqc[k] = rb(0.0);
        }
      }
    };
#pragma omp for schedule(dynamic, 16)
    for (int oc = 0; oc < own_cols; ++oc) {
      const int i = own.i0 + oc % own_nx, j = own.j0 + oc / own_nx, c = i + nx * j;
      for (int k = 0; k <= nz; ++k) { cp8w[k] = pw[Lw.index(i, j, k)]; ct8w[k] = tw[Lt8.index(i, j, k)]; }
      for (int k = 0; k < nz; ++k) {
        const std::size_t q = Lm.index(i, j, k);
        cp[k] = p[q]; cpi[k] = pi[q]; cdz[k] = dz[q]; ct[k] = t[q]; crho[k] = rho[q]; cqv[k] = qv[q];
        if (!qc.empty()) cqc[k] = qc[q];
        if (!qi.empty()) cqi[k] = qi[q];
        if (!qs.empty()) cqs[k] = qs[q];
        if (!rec.empty()) crec[k] = rec[q];
        if (!rei.empty()) crei[k] = rei[q];
        if (!res.empty()) cres[k] = res[q];
        if (!qr.empty()) cqr[k] = qr[q];
        if (!qg.empty()) cqg[k] = qg[q];
      }
      if (o_.icloud_cu == 1) {  // Grell schemes (module_radiation_driver.F:1264-1281): qc + qc_cu, qi + qi_cu
        for (int k = 0; k < nz; ++k) {
          const std::size_t q = Lm.index(i, j, k);
          if (!qc.empty()) cqc[k] = cqc[k] + qccu[q];
          if (!qi.empty()) cqi[k] = cqi[k] + qicu[q];
        }
      }
      if (clouds && o_.icloud == 1) {
        cal_cldfra1(nz, sd(cqv.data()), sd(cqc.data()), SD{qi.empty() ? nullptr : cqi.data(), 1},
                    SD{qs.empty() ? nullptr : cqs.data(), 1}, sd(ct.data()), sd(cp.data()), sd(ccf.data()), o_.fer_mp);
      } else if (clouds && o_.icloud == 2) {  // cal_cldfra2 (module_radiation_driver.F:1449-1456)
        cal_cldfra2(nz, sd(cqc.data()), SD{qi.empty() ? nullptr : cqi.data(), 1}, sd(ccf.data()));
      } else if (clouds && o_.icloud == 3) {  // cal_cldfra3 (:1462-1505) on the radiation's qc / qi copies
        if (!cal_cldfra3(nz, sd(ccf.data()), sd(cqv.data()), sd(cqc.data()), sd(cqi.data()), sd(cqs.data()),
                         sd(cdz.data()), sd(cp.data()), sd(ct.data()), rb(xland[L2.index(i, j, 0)]), o_.gridkm, sd(scr.data()),
                         sd(scr.data() + nz), sd(scr.data() + 2 * nz)))
          raise_fatal(kFatalCldfra3Temperature);
      }
      if (clouds && o_.icloud == 1 && o_.icloud_cu == 2) {  // KF (:1333-1347): cldfra_cu = cldfra_dp + cldfra_sh over CLDFRA
        for (int k = 0; k < nz; ++k) {
          const std::size_t q = Lm.index(i, j, k);
          const rb cu = rb(real(cfdp[q] + cfsh[q]));
          ccf[k] = (rb(1.) - cu) * ccf[k];
          ccf[k] = ccf[k] + cu;
          ccf[k] = CPPWRF_STD_MIN(rb(1.0), ccf[k]);
          if (!qc.empty()) cqc[k] = cqc[k] + qccu[q] * cu;
          if (!qi.empty()) cqi[k] = cqi[k] + qicu[q] * cu;
        }
      }
      if (clouds && o_.icloud == 1 && bl_clouds) {  // BL clouds (icloud_bl > 0)
        for (int k = 0; k < nz; ++k) {
          const std::size_t q = Lm.index(i, j, k);
          if (itimestep != 1) ccf[k] = cfbl[q];
          if (cqc[k] < rb(1.E-6) && cfbl[q] > rb(0.001)) cqc[k] = cqc[k] + qcbl[q];
          // without F_QI WRF adds QI_BL to its placeholder, which no radiation scheme reads
          if (!qi.empty() && cqi[k] < rb(1.E-8) && cfbl[q] > rb(0.001)) cqi[k] = cqi[k] + qibl[q];
        }
      }
      if (o_.bmj_feedback) {  // BMJ (module_radiation_driver.F:1578-1591, PCC scheme)
        if (!clouds) std::fill(ccf.begin(), ccf.end(), rb(0.0));  // CLDFRA = 0 (the column buffer is reused)
        for (int k = 0; k < nz; ++k) {
          const std::size_t q = Lm.index(i, j, k);
          cqc[k] = cqc[k] + rb(qcconv[q]);
          cqi[k] = cqi[k] + rb(qiconv[q]);
          const rb cc = rb(ccldfra[q]);
          const rb itrmx = c_min(ccf[k], cc);
          const rb itrmn = c_max(rb(0.), ccf[k] + cc - rb(1.));
          ccf[k] = ccf[k] + cc - rb(0.5) * (itrmx + itrmn);
        }
      }
      if (out.cldfra)
        for (int k = 0; k < nz; ++k) cldfra[out.cldfra->layout().index(i, j, k)] = real(ccf[k]);
      const rb* prc = rec.empty() ? nullptr : crec.data();
      const rb* pri = rei.empty() ? nullptr : crei.data();
      const rb* prs = res.empty() ? nullptr : cres.data();
      const std::size_t q2 = L2.index(i, j, 0), o2i = Lo2.index(i, j, 0);
      rb hr = 0;
      const rb cz = calc_coszen(julian, xtime + o_.radt * rb(0.5), o_.gmt, declin, p_->xlong[c], p_->xlat[c], i, nx, &hr);
      if (diag) hrang2[o2i] = real(hr);
      coszen[o2i] = real(cz);
      if (o_.o3input == 2 && o3nest)
        for (int k = 0; k < nz; ++k) co3[k] = rb(o3h[Lo3.index(i, j, k)]);
      else if (o_.o3input == 2)
        ozone_column(&p_->ozmixm[std::size_t(oc) * per + nm * CamOzone::levsiz],
                     &p_->ozmixm[std::size_t(oc) * per + np * CamOzone::levsiz], f1, f2,
                     p_->ozone.pin.data(), nz, sd(cp.data()), sd(co3.data()));
      if (o_.aer_opt == 1) {  // aer_time_int + aer_p_int (every column; AODTOT)
        const rb t = tegen_column(&p_->aerodm[std::size_t(oc) * TegenAerosol::per_column], anm, anp, af1, af2,
                                  p_->tegen.pin.data(), nz, sd(cp.data()), sd(cp8w.data()), sd(caer.data()));
        if (out.aodtot) aodtot[o2i] = real(t);
      }
      if (o_.aer_opt >= 2) {  // (aer_opt = 3: gt_aod, then) calc_aerosol_rrtmg_sw (every column)
        rb a2[4], aod2 = rb(0);
        if (o_.aer_opt == 3) {
          for (int k = 0; k < nz; ++k) {
            const std::size_t q = Lm.index(i, j, k);
            cnwfa[std::size_t(k)] = nwfa[q];
            cnifa[std::size_t(k)] = nifa[q];
          }
          aod2 = gt_aod_column(nz, CSD{cp.data(), 1}, CSD{ct.data(), 1}, CSD{cqv.data(), 1}, CSD{cdz.data(), 1},
                               CSD{cnwfa.data(), 1}, CSD{cnifa.data(), 1}, sd(ctaod.data()));
          if (out.taod5503d)
            for (int k = 0; k < nz; ++k) taod3[out.taod5503d->layout().index(i, j, k)] = real(ctaod[std::size_t(k)]);
          if (out.taod5502d) taod2[out.taod5502d->layout().index(i, j, 0)] = real(aod2);
        }
        const rb hgt = o_.aer_opt == 2 ? rb(ht[in.ht->layout().index(i, j, 0)]) : rb(0);
        aer_rrtmg_column(p_->aer, nz, hgt, CSD{cp.data(), 1}, CSD{ct.data(), 1}, CSD{cqv.data(), 1},
                         CSD{cdz.data(), 1}, o_.aer_opt == 3 ? CSD{ctaod.data(), 1} : CSD{}, aod2, rb(0),
                         sd(caerp.data()), a2[0], a2[1], a2[2], a2[3]);
        for (int m = 0; m < 4; ++m)
          if (out.aer2d[m]) aer2[std::size_t(m)][out.aer2d[m]->layout().index(i, j, 0)] = real(a2[m]);
        if (out.aod5503d)
          for (int k = 0; k < nz; ++k) aod3[out.aod5503d->layout().index(i, j, k)] = real(caerp[std::size_t(9 * nz + k)]);
      }
      rb g_lw, olr, lwcf = 0, a1 = 0, a2 = 0, a3 = 0, a4 = 0, a5 = 0, a6 = 0, a7 = 0, a8 = 0;
      if (rrtm) {  // RRTMLWRAD: no LW flux diagnostics, LWCF untouched (0)
        // RRTM LW is double in every build (rrtm_lw.cpp): the column as double, the results rounded once to rb
        auto wide = [](const std::vector<rb>& v) { return std::vector<double>(v.begin(), v.end()); };
        const std::vector<double> wp8w = wide(cp8w), wt8w = wide(ct8w), wp = wide(cp), wt = wide(ct), wdz = wide(cdz),
                                  wpi = wide(cpi), wqv = wide(cqv), wqc = wide(cqc), wqr = wide(cqr), wqi = wide(cqi),
                                  wqs = wide(cqs), wcf = wide(ccf);
        const RrtmLwColumn rc{wp8w.data(), wt8w.data(), wp.data(), wt.data(), wdz.data(), wpi.data(), wqv.data(),
                              in.qc ? wqc.data() : nullptr, in.qr ? wqr.data() : nullptr,
                              in.qi ? wqi.data() : nullptr, in.qs ? wqs.data() : nullptr, wcf.data(),
                              in.qi != nullptr, double(tsk[q2]), double(ems[q2]), lc.co2, lc.n2o, lc.ch4, cst::r_d,
                              cst::g, o_.icloud, o_.warm_rain};
        std::vector<double> wrlw(nz), wrlwc(nz);
        double wglw = 0, wolr = 0;
        rrtm_lw_column(*p_->rrtm, rc, *rws, wglw, wolr, wrlw.data(), wrlwc.data(), rmsg);
        g_lw = rb(wglw);
        olr = rb(wolr);
        std::transform(wrlw.begin(), wrlw.end(), rlw.begin(), [](double x) { return rb(x); });
        std::transform(wrlwc.begin(), wrlwc.end(), rlwc.begin(), [](double x) { return rb(x); });
        if (!rmsg.empty()) {
#pragma omp critical(rrtm_lw_message)
          std::fprintf(stderr, "%s\n", rmsg.c_str());
        }
      } else {
        split_mp3();
        rrtmg_lw_column(nz, lc, *p_->lw, tsk[q2], ems[q2], xland[q2], xice[q2], snow[q2], p_->xlat[c], cp8w.data(),
                        ct8w.data(), cp.data(), cpi.data(), cdz.data(), ct.data(), crho.data(), cqv.data(), sqc.data(),
                        zero.data(), sqi.data(), sqs.data(), zero.data(), ccf.data(), co3.data(), g_lw, olr, lwcf, a1,
                        a2, a3, a4, a5, a6, a7, a8, rlw.data(), rlwc.data(), *lws, prc, pri, prs,
                        o_.o3input != 2 && diag ? co3.data() : nullptr);
      }
      glw[o2i] = real(g_lw);
      if (diag) {
        const rb d[9] = {a1, a2, a3, a4, a5, a6, a7, a8, olr};
        for (int q = 0; q < 9; ++q) lwd[std::size_t(q)][o2i] = real(d[q]);
        lwcf2[o2i] = real(lwcf);
        // O3RAD: the CAM ozone (o3input = 2), else RRTMG_LWRAD's climatology ("output o3 for o3input=0"); RRTM
        // does not write it
        if (!rrtm || o_.o3input == 2)
          for (int k = 0; k < nz; ++k) o3r[Lo3.index(i, j, k)] = real(co3[k]);
      }
      rb g_sw = 0;
      std::fill(rsw.begin(), rsw.end(), rb(0.0));
      if (dudhia) {
        // SWRAD on every column (0 at night): RTHRATEN = RTHRATEN + TTEN1D(NK)/pi3D; the qc / qi the radiation
        // sees (BL clouds added); RTHRATENSWC stays 0
        auto opt = [](bool has, const std::vector<rb>& a) { return has ? CSD(a.data(), 1) : CSD(); };
        g_sw = dudhia_swpara(nz, CSD(ct.data(), 1), CSD(cp.data(), 1), CSD(cdz.data(), 1), CSD(cqv.data(), 1),
                             opt(in.qc, cqc), opt(in.qr, cqr), opt(in.qi, cqi), opt(in.qs, cqs), opt(in.qg, cqg),
                             rb(coszen[o2i]), rb(alb[q2]), solcon, o_.icloud, dudhia_cssca(o_.swrad_scat),
                             o_.warm_rain, sd(rsw.data()));
        for (int k = 0; k < nz; ++k) rsw[k] = rsw[k] / cpi[k];
        std::fill(rswc.begin(), rswc.end(), rb(0.0));
      } else if (cz > rb(0.0)) {
        SwColumnOut so{};
        split_mp3();
        rrtmg_sw_column(nz, sc, *p_->sw, cz, alb[q2], xland[q2], xice[q2], snow[q2], p_->xlat[c], cp8w.data(),
                        ct8w.data(), cp.data(), cpi.data(), cdz.data(), ct.data(), crho.data(), cqv.data(), sqc.data(),
                        zero.data(), sqi.data(), sqs.data(), zero.data(), ccf.data(), co3.data(), so, rsw.data(),
                        rswc.data(), *sws, prc, pri, prs, o_.aer_opt == 1 ? caer.data() : nullptr,
                        o_.aer_opt >= 2 ? caerp.data() : nullptr);
        g_sw = so.gsw;
        if (diag) {
          const rb d[8] = {so.swupt, so.swuptc, so.swdnt, so.swdntc, so.swupb, so.swupbc, so.swdnb, so.swdnbc};
          for (int q = 0; q < 8; ++q) swd[std::size_t(q)][o2i] = real(d[q]);
          swcf2[o2i] = real(so.swcf);
        }
        if (!swsfc.empty()) {  // RRTMG_SWRAD: SWDDNI = SWDDIR / coszen, SWDDNIC = SWDDIRC / coszen
          const real dir = real(so.swddir), dirc = real(so.swddirc);
          const real v[9] = {real(so.swvisdir), real(so.swvisdif), real(so.swnirdir), real(so.swnirdif), dir,
                             real(rb(dir) / cz), real(so.swddif), dirc, real(rb(dirc) / cz)};
          for (int q = 0; q < 9; ++q) swsfc[std::size_t(q)][o2i] = v[q];
        }
      }
      gsw[o2i] = real(g_sw);
      // SWDOWN = GSW/(1-ALBEDO) (all columns)
      swdown[o2i] = real(rb(gsw[o2i]) / (rb(1.) - rb(alb[q2])));
      // Dudhia: radiation_driver's direct / diffuse split (swddir, swddni, swddif: 0 where coszen <= 1e-3)
      if (dudhia && !swsfc.empty()) {
        rb dif = 0, dir = 0;
        const real czr = coszen[o2i];
        if (sw_diffuse_backup(rb(czr), rb(swdown[o2i]), solcon, rb(ht[in.ht->layout().index(i, j, 0)]),
                              dif, dir)) {
          swsfc[6][o2i] = real(dif);
          swsfc[4][o2i] = real(dir);
          swsfc[5][o2i] = real(rb(swsfc[4][o2i]) / CPPWRF_STD_MAX(rb(czr), rb(1e-4)));
        }
      }
      if (!swsfc.empty()) {  // DIFFUSE_FRAC (radiation_driver, after the schemes)
        const real dif = swsfc[6][o2i], sd = swdown[o2i];
        swsfc[9][o2i] = rb(sd) > rb(0.001) ? real(CPPWRF_STD_MIN(rb(dif) / rb(sd), rb(1.0))) : real(0);
      }
      for (int k = 0; k < nz; ++k) {
        rb r = rlw[k];  // RTHRATEN = LW, then RTHRATEN = RTHRATEN + RTHRATENSW (daytime; Dudhia: always)
        if (dudhia || cz > rb(0.0)) r = r + rsw[k];
        rth[Lo3.index(i, j, k)] = real(r);
        if (diag) {
          rthlw[Lo3.index(i, j, k)] = real(rlw[k]);
          rthsw[Lo3.index(i, j, k)] = real(r) - real(rlw[k]);  // RTHRATENSW = RTHRATEN - RTHRATENLW
          rthlwc[Lo3.index(i, j, k)] = real(rlwc[k]);
          rthswc[Lo3.index(i, j, k)] = real(!dudhia && cz > rb(0.0) ? rswc[k] : rb(0.0));
        }
      }
    }
  }
  if (o_.icloud == 3) fatal_check();  // cal_cldfra3: 'FATAL ERROR, problem in temperature profile.'
  copy_to_dev(out.rthraten->data() - Lo3.offset, rth.data(), rth.size() * sizeof(real));
  copy_to_dev(out.glw->data() - Lo2.offset, glw.data(), glw.size() * sizeof(real));
  copy_to_dev(out.gsw->data() - out.gsw->layout().offset, gsw.data(), gsw.size() * sizeof(real));
  copy_to_dev(out.swdown->data() - out.swdown->layout().offset, swdown.data(), swdown.size() * sizeof(real));
  copy_to_dev(out.coszen->data() - out.coszen->layout().offset, coszen.data(), coszen.size() * sizeof(real));
  if (out.cldfra)
    copy_to_dev(out.cldfra->data() - out.cldfra->layout().offset, cldfra.data(), cldfra.size() * sizeof(real));
  if (out.aodtot)
    copy_to_dev(out.aodtot->data() - out.aodtot->layout().offset, aodtot.data(), aodtot.size() * sizeof(real));
  for (int m = 0; m < 4; ++m)
    if (out.aer2d[m])
      copy_to_dev(out.aer2d[m]->data() - out.aer2d[m]->layout().offset, aer2[std::size_t(m)].data(),
                  aer2[std::size_t(m)].size() * sizeof(real));
  if (out.aod5503d)
    copy_to_dev(out.aod5503d->data() - out.aod5503d->layout().offset, aod3.data(), aod3.size() * sizeof(real));
  if (out.taod5503d)
    copy_to_dev(out.taod5503d->data() - out.taod5503d->layout().offset, taod3.data(), taod3.size() * sizeof(real));
  if (out.taod5502d)
    copy_to_dev(out.taod5502d->data() - out.taod5502d->layout().offset, taod2.data(), taod2.size() * sizeof(real));
  if (diag) {
    copy_to_dev(out.rthratlw->data() - Lo3.offset, rthlw.data(), rthlw.size() * sizeof(real));
    copy_to_dev(out.rthratsw->data() - Lo3.offset, rthsw.data(), rthsw.size() * sizeof(real));
    for (int q = 0; q < 9; ++q) copy_to_dev(out.lw[q]->data() - Lo2.offset, lwd[std::size_t(q)].data(), Lo2.total * sizeof(real));
    if (!dudhia)
      for (int q = 0; q < 8; ++q) copy_to_dev(out.sw[q]->data() - Lo2.offset, swd[std::size_t(q)].data(), Lo2.total * sizeof(real));
    copy_to_dev(out.rthratlwc->data() - Lo3.offset, rthlwc.data(), rthlwc.size() * sizeof(real));
    copy_to_dev(out.rthratswc->data() - Lo3.offset, rthswc.data(), rthswc.size() * sizeof(real));
    if (o_.o3input != 2 || !o3nest) copy_to_dev(out.o3rad->data() - Lo3.offset, o3r.data(), o3r.size() * sizeof(real));
    copy_to_dev(out.lwcf->data() - Lo2.offset, lwcf2.data(), Lo2.total * sizeof(real));
    if (!dudhia) copy_to_dev(out.swcf->data() - Lo2.offset, swcf2.data(), Lo2.total * sizeof(real));
    copy_to_dev(out.hrang->data() - Lo2.offset, hrang2.data(), Lo2.total * sizeof(real));
  }
  for (std::size_t q = 0; q < swsfc.size(); ++q)
    if (!dudhia || q == 4 || q == 5 || q == 6 || q == 9)
      copy_to_dev(out.swsfc[q]->data() - Lo2.offset, swsfc[q].data(), Lo2.total * sizeof(real));
#endif
}

}  // namespace cppwrf::phys::driver
