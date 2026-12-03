// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The radiation driver's cloud fractions other than cal_cldfra1 (phys/module_radiation_driver.F of WRF 4.8.0):
// icloud = 2 (cal_cldfra2: 0 or 1 by the condensate) and icloud = 3 (G. Thompson's cal_cldfra3 with
// find_cloudLayers, adjust_cloudIce, adjust_cloudH2O and adjust_cloudFinal: a scale-aware RH cloud fraction that
// also adds sub-grid cloud water / ice to the qc / qi the radiation sees). One column, bottom to top (index 0 =
// WRF's kts), in the model's real (rb: double in WRF -r8, float in WRF real*4). The Fortran's 1-based level
// numbers are kept in the integer logic (lev(k) = array[k - 1]).
#include "core/backend.hpp"
#include "core/libm.hpp"
#include "phys/mp_thompson/thompson.hpp"
#include "phys/ra_rrtmg_common/strided.hpp"

namespace cppwrf::phys::driver {

// cal_cldfra2 (module_radiation_driver.F:3676-3749): with F_QC and F_QI CLDFRA = 1 where qc + qi > 1e-6, with
// F_QC only where qc > 1e-6, else 0; qi.p == nullptr without F_QI
CPPWRF_HD inline void cal_cldfra2(int nz, SD qc, SD qi, SD cldfra) {
  const rb thresh = rb(1.0e-6);
  for (int k = 0; k < nz; ++k) {
    if (qi.p) cldfra[k] = qc[k] + qi[k] > thresh ? rb(1.) : rb(0.);
    else cldfra[k] = qc[k] > thresh ? rb(1.) : rb(0.);
  }
}

namespace cldfra3_detail {

// adjust_cloudIce (:4345-4383) on levels k1..k2 (1-based, k1 the bottom)
CPPWRF_HD inline void adjust_cloud_ice(SD cfr, SD qi, SD qs, SD qvs, SD t, SD dz, rb entr, int k1, int k2) {
  rb tdz = rb(0.);
  for (int k = k1; k <= k2; ++k) tdz = tdz + dz[k - 1];
  rb max_iwc = c_max(qvs[k1 - 1] - qvs[k2 - 1], rb(0.0));
  for (int k = k1; k <= k2; ++k) max_iwc = c_max(max_iwc - (qi[k - 1] + qs[k - 1]), rb(1.E-6));
  max_iwc = c_min(max_iwc, rb(1.E-4));
  rb this_dz = rb(0.0);
  for (int k = k1; k <= k2; ++k) {
    if (k == k1) this_dz = this_dz + rb(0.5) * dz[k - 1];
    else this_dz = this_dz + dz[k - 1];
    const rb this_iwc = max_iwc * this_dz / tdz;
    const rb iwc = c_max(this_iwc * (rb(1.) - entr), rb(1.E-6));
    if (cfr[k - 1] > rb(0.0) && cfr[k - 1] < rb(1.0) && t[k - 1] >= rb(203.16))
      qi[k - 1] = qi[k - 1] + cfr[k - 1] * cfr[k - 1] * iwc;
  }
}

// adjust_cloudH2O (:4387-4425)
CPPWRF_HD inline void adjust_cloud_h2o(SD cfr, SD qc, SD qvs, SD t, SD dz, rb entr, int k1, int k2) {
  rb tdz = rb(0.);
  for (int k = k1; k <= k2; ++k) tdz = tdz + dz[k - 1];
  rb max_lwc = c_max(qvs[k1 - 1] - qvs[k2 - 1], rb(0.0));
  for (int k = k1; k <= k2; ++k) max_lwc = c_max(max_lwc - qc[k - 1], rb(1.E-6));
  max_lwc = c_min(max_lwc, rb(1.E-4));
  rb this_dz = rb(0.0);
  for (int k = k1; k <= k2; ++k) {
    if (k == k1) this_dz = this_dz + rb(0.5) * dz[k - 1];
    else this_dz = this_dz + dz[k - 1];
    const rb this_lwc = max_lwc * this_dz / tdz;
    const rb lwc = c_max(this_lwc * (rb(1.) - entr), rb(1.E-6));
    if (cfr[k - 1] > rb(0.0) && cfr[k - 1] < rb(1.0) && t[k - 1] >= rb(258.16))
      qc[k - 1] = qc[k - 1] + cfr[k - 1] * cfr[k - 1] * lwc;
  }
}

// adjust_cloudFinal (:4432-4469): the column's LWP / IWP of the partly cloudy levels scaled down to 1 kg m-2
CPPWRF_HD inline void adjust_cloud_final(int nz, SD cfr, SD qc, SD qi, SD rho, SD dz) {
  rb lwp = rb(0.), iwp = rb(0.);
  for (int k = 0; k < nz; ++k) {
    if (cfr[k] > rb(0.0) && cfr[k] < rb(1.0)) {
      lwp = lwp + qc[k] * rho[k] * dz[k];
      iwp = iwp + qi[k] * rho[k] * dz[k];
    }
  }
  if (lwp > rb(1.0)) {
    const rb xfac = rb(1.0) / lwp;
    for (int k = 0; k < nz; ++k)
      if (cfr[k] > rb(0.0) && cfr[k] < rb(1.0)) qc[k] = qc[k] * xfac;
  }
  if (iwp > rb(1.0)) {
    const rb xfac = rb(1.0) / iwp;
    for (int k = 0; k < nz; ++k)
      if (cfr[k] > rb(0.0) && cfr[k] < rb(1.0)) qi[k] = qi[k] * xfac;
  }
}

// find_cloudLayers (:4157-4341); theta: nz scratch values. false: WRF's wrf_error_fatal ("problem in temperature
// profile": no level at or above kte-3 can be the -12 C level)
CPPWRF_HD inline bool find_cloud_layers(int nz, SD qvs, SD cfr, SD t, SD p, SD dz, rb entrmnt, SD qc, SD qi, SD qs,
                                        SD theta) {
  const int kts = 1, kte = nz;
  int k_m12c = 0, k_p150 = 0;
  constexpr rb rcp = rb(287.05) / rb(1004.);
  for (int k = kte; k >= kts; --k) {
    theta[k - 1] = t[k - 1] * libm::pow(rb(100000.0) / p[k - 1], rcp);
    if (t[k - 1] - rb(273.16) > rb(-12.0) && p[k - 1] > rb(10100.0)) k_m12c = k_m12c > k ? k_m12c : k;
    if (p[k - 1] > rb(14999.0) && k_p150 == 0) k_p150 = k;
  }
  if (k_m12c <= kts) k_m12c = kts;
  if (k_m12c > kte - 3) return false;

  // the tropopause: d(theta)/dz below 10/1500 over three levels (below 700 hPa: stop there)
  const rb slope = rb(10.) / rb(1500.);
  if ((kte - k_p150) < 3) k_p150 = kte - 3;
  int k = k_p150 - 2;
  for (; k >= kts; --k) {
    const rb theta1 = theta[k - 1], theta2 = theta[k + 1];
    const rb delz = rb(0.5) * dz[k - 1] + dz[k] + rb(0.5) * dz[k + 1];
    if (((theta2 - theta1) / delz) < slope || p[k - 1] > rb(70000.)) break;
  }
  int kmin = k + 2 < kte - 1 ? k + 2 : kte - 1;
  int k_tropo = kts + 2 > kmin ? kts + 2 : kmin;
  if (k_tropo > k_p150) {
    k = kte - 3;
    for (; k >= k_p150 - 2; --k) {
      const rb theta1 = theta[k - 1], theta2 = theta[k + 1];
      const rb delz = rb(0.5) * dz[k - 1] + dz[k] + rb(0.5) * dz[k + 1];
      if (((theta2 - theta1) / delz) < slope && p[k - 1] > rb(9500.)) break;
    }
    kmin = k + 2 < kte - 1 ? k + 2 : kte - 1;
    k_tropo = k_p150 - 1 > kmin ? k_p150 - 1 : kmin;
  }

  // no fractional clouds above the tropopause
  for (k = k_tropo + 1; k <= kte; ++k)
    if (cfr[k - 1] > rb(0.0) && cfr[k - 1] < rb(1.0)) cfr[k - 1] = rb(0.);

  // halved fractions in a well-mixed boundary layer
  int kbot = kts + 1;
  for (k = kbot; k <= k_m12c; ++k)
    if ((theta[k - 1] - theta[k - 2]) > rb(0.010E-3) * dz[k - 1]) break;
  kbot = kts + 1 > k - 2 ? kts + 1 : k - 2;
  for (k = kts; k <= kbot; ++k)
    if (cfr[k - 1] > rb(0.0) && cfr[k - 1] < rb(1.0)) cfr[k - 1] = c_max(rb(0.5) * cfr[k - 1], rb(0.01));
  for (k = kts; k <= k_tropo; ++k)
    if (cfr[k - 1] > rb(0.0)) kbot = k < kbot ? k : kbot;

  // ice cloud layers between the tropopause and the -12 C level
  int k_cldb = k_tropo, k_cldt = 0;
  bool in_cloud = false;
  k = k_tropo;
  while (!in_cloud && k > k_m12c + 1) {
    k_cldt = 0;
    if (cfr[k - 1] >= rb(0.01)) {
      in_cloud = true;
      k_cldt = k_cldt > k ? k_cldt : k;
    }
    if (in_cloud) {
      for (int k2 = k_cldt - 1; k2 >= k_m12c; --k2) {
        if (cfr[k2 - 1] < rb(0.01) || k2 == k_m12c) {
          k_cldb = k2 + 1;
          break;
        }
      }
      in_cloud = false;
    }
    if ((k_cldt - k_cldb + 1) >= 2) {
      adjust_cloud_ice(cfr, qi, qs, qvs, t, dz, entrmnt, k_cldb, k_cldt);
      k = k_cldb;
    } else if ((k_cldt - k_cldb + 1) == 1) {
      if (cfr[k_cldb - 1] > rb(0) && cfr[k_cldb - 1] < rb(1.))
        qi[k_cldb - 1] = qi[k_cldb - 1] + rb(0.05) * qvs[k_cldb - 1] * cfr[k_cldb - 1];
      k = k_cldb;
    }
    k = k - 1;
  }

  // water cloud layers below the -12 C level
  k_cldb = k_m12c + 3;
  in_cloud = false;
  k = k_m12c + 2;
  while (!in_cloud && k > kbot) {
    k_cldt = 0;
    if (cfr[k - 1] >= rb(0.01)) {
      in_cloud = true;
      k_cldt = k_cldt > k ? k_cldt : k;
    }
    if (in_cloud) {
      for (int k2 = k_cldt - 1; k2 >= kbot; --k2) {
        if (cfr[k2 - 1] < rb(0.01) || k2 == kbot) {
          k_cldb = k2 + 1;
          break;
        }
      }
      in_cloud = false;
    }
    if ((k_cldt - k_cldb + 1) >= 2) {
      adjust_cloud_h2o(cfr, qc, qvs, t, dz, entrmnt, k_cldb, k_cldt);
      k = k_cldb;
    } else if ((k_cldt - k_cldb + 1) == 1) {
      if (cfr[k_cldb - 1] > rb(0) && cfr[k_cldb - 1] < rb(1.))
        qc[k_cldb - 1] = qc[k_cldb - 1] + rb(0.05) * qvs[k_cldb - 1] * cfr[k_cldb - 1];
      k = k_cldb;
    }
    k = k - 1;
  }
  return true;
}

}  // namespace cldfra3_detail

// cal_cldfra3 (:4003-4150) as radiation_driver calls it (:1462-1505): modify_qvapor = .false., max_relh = 1.5,
// gridkm = SQRT(dx*0.001*dx*0.001 + dy*0.001*dy*0.001) (no dxkm in ARW), xland the column's XLAND; qc and qi
// (the radiation's copies) get the sub-grid condensate, qs is read only. scratch: 3 * nz values (qvs, rhoa, theta).
// false: wrf_error_fatal of find_cloudLayers (kFatalCldfra3Temperature)
CPPWRF_HD inline bool cal_cldfra3(int nz, SD cldfra, SD qv, SD qc, SD qi, SD qs, SD dz, SD p, SD t, rb xland,
                                  rb gridkm, SD qvs, SD rhoa, SD theta) {
  using mp_thompson::rslf;
  using mp_thompson::rsif;
  constexpr rb max_relh = rb(1.5);
  const rb entrmnt = rb(0.5);
  for (int k = 0; k < nz; ++k) {
    cldfra[k] = rb(0.0);
    const rb qvsw = rslf<rb>(p[k], t[k]);
    const rb qvsi = rsif<rb>(p[k], t[k]);
    const rb tc = t[k] - rb(273.15);
    if (tc >= rb(-12.0)) qvs[k] = qvsw;
    else if (tc < rb(-35.0)) qvs[k] = qvsi;
    else qvs[k] = qvsw - (qvsw - qvsi) * (rb(-12.0) - tc) / (rb(-12.0) + rb(35.));
    rhoa[k] = p[k] / (rb(287.0) * t[k]);
  }
  for (int k = 0; k < nz; ++k) {
    const rb rh = c_max(qv[k] / qvs[k], rb(0.01));
    const rb delz = c_max(dz[k], rb(100.));
    const rb s = std::sqrt(rb(1.) / (rb(50.0) + gridkm * gridkm * delz * rb(0.01)));
    const rb rh_00l = rb(0.77) + c_min(s, rb(0.22));
    const rb rh_00o = rb(0.85) + c_min(s, rb(0.14));
    rb cf;
    if (qc[k] > rb(1.E-6) || qi[k] >= rb(1.E-7) || (qs[k] > rb(1.E-6) && t[k] < rb(273.))) {
      cf = rb(1.0);
    } else if (((qc[k] + qi[k]) > rb(1.E-10)) && ((qc[k] + qi[k]) < rb(1.E-6))) {
      cf = c_min(rb(0.1) * (rb(11.0) + libm::log10(qc[k] + qi[k])), rb(0.99));
    } else {
      rb rh_00 = (xland - rb(1.5)) > rb(0.) ? rh_00o : rh_00l;
      const rb tc = c_max(t[k] - rb(273.15), rb(-80.0));
      if (tc < rb(-12.0)) rh_00 = rh_00l;
      if (tc >= rb(25.0)) {
        cf = rb(0.0);
      } else if (tc >= rb(-12.0)) {
        const rb rhum = c_min(rh, rb(1.0));
        cf = c_max(rb(1.0) - std::sqrt((rb(1.001) - rhum) / (rb(1.001) - rh_00)), rb(0.));
      } else if (max_relh > rb(1.12)) {  // (or .NOT. modify_qvapor): the HRRR values
        const rb rhum = c_min(rh, rb(1.45));
        rh_00 = rh_00 + (rb(1.45) - rh_00) * (rb(-12.0) - tc) / (rb(-12.0) + rb(85.));
        cf = c_max(rb(1.0) - std::sqrt((rb(1.46) - rhum) / (rb(1.46) - rh_00)), rb(0.));
      } else {
        const rb rhum = c_min(rh, rb(1.05));
        rh_00 = rh_00 + (rb(1.05) - rh_00) * (rb(-12.0) - tc) / (rb(-12.0) + rb(85.));
        cf = c_max(rb(1.0) - std::sqrt((rb(1.06) - rhum) / (rb(1.06) - rh_00)), rb(0.));
      }
      if (cf > rb(0.)) cf = c_max(c_min(cf, rb(0.99)), rb(0.01));
    }
    if (cf > rb(0.0) && p[k] < rb(7000.0)) cf = rb(0.0);
    cldfra[k] = cf;
  }
  if (!cldfra3_detail::find_cloud_layers(nz, qvs, cldfra, t, p, dz, entrmnt, qc, qi, qs, theta)) return false;
  cldfra3_detail::adjust_cloud_final(nz, cldfra, qc, qi, rhoa, dz);
  return true;
}

// radiation_driver's gridkm for icloud = 3 (:1052-1057; ARW passes no dxkm)
inline rb cldfra3_gridkm(rb dx, rb dy) {
  return std::sqrt(dx * rb(0.001) * dx * rb(0.001) + dy * rb(0.001) * dy * rb(0.001));
}

}  // namespace cppwrf::phys::driver
