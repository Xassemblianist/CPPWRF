// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Building energy model BEM of WRF v4.8.0 phys/module_sf_bem.F (Salamanca and Martilli 2009): SUBROUTINE BEM for one
// building type of a BEP+BEM point (sf_urban_physics = 3) with the routines it calls (int_rsrad / algebra_short,
// int_rlrad / algebra_long, gaussjbem, radfluxs, hsinsflux, wall / wall_coeff / tridia, fluxeqocc, fluxvent,
// fluxcond, fluxroo, regtemp, reghum, air_cond). Green roofs (GR_FLAG = 1: wall_gr) and roof photovoltaic panels
// (PV_FRAC_ROOF not 0: hsfluxpv, radfluxspv) are not ported (refused when the table sets them).
//
// Statement order, parenthesisation and constants as WRF's; an INTEGER exponent is a product (powi), a REAL one pow.
// consump_total's building totals are never used by WRF and are not computed.
#include "core/backend.hpp"
#include "core/libm.hpp"
#include "core/precision.hpp"

namespace cppwrf::phys::bem {

// module_sf_bem.F parameters
struct KB {
  static constexpr real emins = real(0.9), albins = real(0.3), thickwin = real(0.006), cswin = real(2.268e+06),
                        temp_rat = real(0.001), hum_rat = real(1.e-06);
};
static constexpr int kNzCan = 18;  // nzcanm = nz_um of module_sf_bep_bem.F
static constexpr int kNLayer = 10;  // nwal = nrof = nflo = ngrd (nwr_u, nf_u, ngb_u)

// ---- fprl_ints (module_sf_bem.F:2594-2608), fnrm_ints (2618-2632): view factors of a room ----
CPPWRF_HD inline real fprl_ints(real vx, real vy) {
  return (real(2.) / (real(3.141592653) * vx * vy)) *
         (libm::log(std::sqrt((real(1.) + vx * vx) * (real(1.) + vy * vy) / (real(1.) + vx * vx + vy * vy))) +
          (vy * std::sqrt(real(1.) + vx * vx) * libm::atan(vy / std::sqrt(real(1.) + vx * vx))) +
          (vx * std::sqrt(real(1.) + vy * vy) * libm::atan(vx / std::sqrt(real(1.) + vy * vy))) - vy * libm::atan(vy) -
          vx * libm::atan(vx));
}
CPPWRF_HD inline real fnrm_ints(real wx, real wy, real wz) {
  return (real(1.) / (real(3.141592653) * wy)) *
         (wy * libm::atan(real(1.) / wy) + wx * libm::atan(real(1.) / wx) -
          (std::sqrt(wz) * libm::atan(real(1.) / std::sqrt(wz))) +
          real(0.25) * (libm::log((real(1.) + wx * wx) * (real(1.) + wy * wy) / (real(1.) + wz)) +
                        wy * wy * libm::log(wy * wy * (real(1.) + wz) / (wz * (real(1.) + wy * wy))) +
                        wx * wx * libm::log(wx * wx * (real(1.) + wz) / (wz * (real(1.) + wx * wx)))));
}

// ---- gaussjbem (2414-2516): a[row][col] 6 x 6, b replaced by the solution; false where WRF stops ----
CPPWRF_HD inline bool gaussjbem(real a[6][6], real* b) {
  constexpr int n = 6;
  int ipiv[n];
  for (int j = 0; j < n; ++j) ipiv[j] = 0;  // ipiv(j) = 0.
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

// ---- algebra_short (1385-1495) ----
CPPWRF_HD inline void algebra_short(real rstr, real albwal, real albwin, real aw, real bw, real zw, real pwin,
                                    real a[6][6], real* b) {
  for (int iw = 0; iw < 6; ++iw) {
    b[iw] = real(0.);
    for (int jw = 0; jw < 6; ++jw) a[iw][jw] = real(0.);
  }
  for (int iw = 0; iw < 6; ++iw) b[iw] = -rstr;
  const real albm = pwin * albwin + (real(1) - pwin) * albwal;
  a[0][0] = real(-1.);
  a[0][1] = albm * fprl_ints(aw / bw, zw / bw);
  a[0][2] = albm * (bw / aw) * fnrm_ints(aw / zw, bw / zw, (aw * aw + bw * bw) / (zw * zw));
  a[0][3] = a[0][2];
  a[0][4] = albwal * (bw / zw) * fnrm_ints(zw / aw, bw / aw, (bw * bw + zw * zw) / (aw * aw));
  a[0][5] = a[0][4];
  a[1][0] = a[0][1];
  a[1][1] = real(-1.);
  a[1][2] = a[0][2];
  a[1][3] = a[0][3];
  a[1][4] = a[0][4];
  a[1][5] = a[0][5];
  a[2][0] = albm * (aw / bw) * fnrm_ints(bw / zw, aw / zw, (bw * bw + aw * aw) / (zw * zw));
  a[2][1] = a[2][0];
  a[2][2] = real(-1.);
  a[2][3] = albm * fprl_ints(zw / aw, bw / aw);
  a[2][4] = albwal * (aw / zw) * fnrm_ints(zw / bw, aw / bw, (aw * aw + zw * zw) / (bw * bw));
  a[2][5] = a[2][4];
  a[3][0] = a[2][0];
  a[3][1] = a[2][1];
  a[3][2] = a[2][3];
  a[3][3] = real(-1.);
  a[3][4] = a[2][4];
  a[3][5] = a[2][5];
  a[4][0] = albm * (zw / bw) * fnrm_ints(bw / aw, zw / aw, (bw * bw + zw * zw) / (aw * aw));
  a[4][1] = a[4][0];
  a[4][2] = albm * (zw / aw) * fnrm_ints(aw / bw, zw / bw, (aw * aw + zw * zw) / (bw * bw));
  a[4][3] = a[4][2];
  a[4][4] = real(-1.);
  a[4][5] = albwal * fprl_ints(aw / zw, bw / zw);
  a[5][0] = a[4][0];
  a[5][1] = a[4][1];
  a[5][2] = a[4][2];
  a[5][3] = a[4][3];
  a[5][4] = a[4][5];
  a[5][5] = real(-1.);
}

// ---- algebra_long (1500-1823) ----
CPPWRF_HD inline void algebra_long(real emwal, real emwin, real sigma, const real* twalint, const real* twinint,
                                   real pwin, real aw, real bw, real zw, real a[6][6], real* b) {
  real b_wall[6], b_wind[6];
  for (int iw = 0; iw < 6; ++iw) {
    b[iw] = real(0.);
    b_wall[iw] = real(0.);
    b_wind[iw] = real(0.);
    for (int jw = 0; jw < 6; ++jw) a[iw][jw] = real(0.);
  }
  real t4[6], w4[4];  // twal_int(i)**4, twin(i)**4
  for (int iw = 0; iw < 6; ++iw) t4[iw] = powi(twalint[iw], 4);
  for (int iw = 0; iw < 4; ++iw) w4[iw] = powi(twinint[iw], 4);
  const real emwal_av = (real(1) - pwin) * emwal;
  const real emwin_av = pwin * emwin;
  const real em_av = emwal_av + emwin_av;
  real fprl, fx, fy;
  fprl = fprl_ints(aw / zw, bw / zw);
  fx = fnrm_ints(aw / bw, zw / bw, (aw * aw + zw * zw) / (bw * bw));
  fy = fnrm_ints(bw / aw, zw / aw, (bw * bw + zw * zw) / (aw * aw));
  b_wall[0] = (emwal * sigma * t4[4] * fprl) + (sigma * (emwal_av * t4[2] + emwal_av * t4[3]) * (zw / aw) * fx) +
              (sigma * (emwal_av * t4[0] + emwal_av * t4[1]) * (zw / bw) * fy);
  b_wall[1] = (emwal * sigma * t4[5] * fprl) + (sigma * (emwal_av * t4[2] + emwal_av * t4[3]) * (zw / aw) * fx) +
              (sigma * (emwal_av * t4[0] + emwal_av * t4[1]) * (zw / bw) * fy);
  fprl = fprl_ints(zw / aw, bw / aw);
  fx = fnrm_ints(bw / zw, aw / zw, (bw * bw + aw * aw) / (zw * zw));
  fy = fnrm_ints(zw / bw, aw / bw, (aw * aw + zw * zw) / (bw * bw));
  b_wall[2] = (emwal_av * sigma * t4[3] * fprl) + (sigma * (emwal_av * t4[1] + emwal_av * t4[0]) * (aw / bw) * fx) +
              (sigma * (emwal * t4[4] + emwal * t4[5]) * (aw / zw) * fy);
  b_wall[3] = (emwal_av * sigma * t4[2] * fprl) + (sigma * (emwal_av * t4[1] + emwal_av * t4[0]) * (aw / bw) * fx) +
              (sigma * (emwal * t4[4] + emwal * t4[5]) * (aw / zw) * fy);
  fprl = fprl_ints(aw / bw, zw / bw);
  fx = fnrm_ints(aw / zw, bw / zw, (aw * aw + bw * bw) / (zw * zw));
  fy = fnrm_ints(zw / aw, bw / aw, (bw * bw + zw * zw) / (aw * aw));
  b_wall[4] = (emwal_av * sigma * t4[1] * fprl) + (sigma * (emwal_av * t4[2] + emwal_av * t4[3]) * (bw / aw) * fx) +
              (sigma * (emwal * t4[4] + emwal * t4[5]) * (bw / zw) * fy);
  b_wall[5] = (emwal_av * sigma * t4[0] * fprl) + (sigma * (emwal_av * t4[2] + emwal_av * t4[3]) * (bw / aw) * fx) +
              (sigma * (emwal * t4[4] + emwal * t4[5]) * (bw / zw) * fy);
  fx = fnrm_ints(aw / bw, zw / bw, (aw * aw + zw * zw) / (bw * bw));
  fy = fnrm_ints(bw / aw, zw / aw, (bw * bw + zw * zw) / (aw * aw));
  b_wind[0] = (sigma * (emwin_av * w4[2] + emwin_av * w4[3]) * (zw / aw) * fx) +
              (sigma * (emwin_av * w4[0] + emwin_av * w4[1]) * (zw / bw) * fy);
  b_wind[1] = (sigma * (emwin_av * w4[2] + emwin_av * w4[3]) * (zw / aw) * fx) +
              (sigma * (emwin_av * w4[0] + emwin_av * w4[1]) * (zw / bw) * fy);
  fprl = fprl_ints(zw / aw, bw / aw);
  real fn = fnrm_ints(bw / zw, aw / zw, (bw * bw + aw * aw) / (zw * zw));
  b_wind[2] = emwin_av * sigma * w4[3] * fprl + (sigma * (emwin_av * w4[1] + emwin_av * w4[0]) * (aw / bw) * fn);
  b_wind[3] = emwin_av * sigma * w4[2] * fprl + (sigma * (emwin_av * w4[1] + emwin_av * w4[0]) * (aw / bw) * fn);
  fprl = fprl_ints(aw / bw, zw / bw);
  fn = fnrm_ints(aw / zw, bw / zw, (aw * aw + bw * bw) / (zw * zw));
  b_wind[4] = emwin_av * sigma * w4[1] * fprl + (sigma * (emwin_av * w4[2] + emwin_av * w4[3]) * (bw / aw) * fn);
  b_wind[5] = emwin_av * sigma * w4[0] * fprl + (sigma * (emwin_av * w4[2] + emwin_av * w4[3]) * (bw / aw) * fn);
  for (int iw = 0; iw < 6; ++iw) b[iw] = b_wall[iw] + b_wind[iw];
  fn = fnrm_ints(bw / aw, zw / aw, (bw * bw + zw * zw) / (aw * aw));
  a[0][0] = (em_av - real(1.)) * (zw / bw) * fn;
  a[0][1] = a[0][0];
  fn = fnrm_ints(aw / bw, zw / bw, (aw * aw + zw * zw) / (bw * bw));
  a[0][2] = (em_av - real(1.)) * (zw / aw) * fn;
  a[0][3] = a[0][2];
  a[0][4] = (emwal - real(1.)) * fprl_ints(aw / zw, bw / zw);
  a[0][5] = real(1.);
  a[1][0] = a[0][0];
  a[1][1] = a[0][1];
  a[1][2] = a[0][2];
  a[1][3] = a[0][3];
  a[1][4] = real(1.);
  a[1][5] = a[0][4];
  fn = fnrm_ints(bw / zw, aw / zw, (bw * bw + aw * aw) / (zw * zw));
  a[2][0] = (em_av - real(1.)) * (aw / bw) * fn;
  a[2][1] = a[2][0];
  a[2][2] = real(1.);
  a[2][3] = (em_av - real(1.)) * fprl_ints(zw / aw, bw / aw);
  fn = fnrm_ints(zw / bw, aw / bw, (aw * aw + zw * zw) / (bw * bw));
  a[2][4] = (emwal - real(1.)) * (aw / zw) * fn;
  a[2][5] = a[2][4];
  a[3][0] = a[2][0];
  a[3][1] = a[2][1];
  a[3][2] = a[2][3];
  a[3][3] = real(1.);
  a[3][4] = a[2][4];
  a[3][5] = a[2][5];
  a[4][0] = real(1.);
  a[4][1] = (em_av - real(1.)) * fprl_ints(aw / bw, zw / bw);
  fn = fnrm_ints(aw / zw, bw / zw, (aw * aw + bw * bw) / (zw * zw));
  a[4][2] = (em_av - real(1.)) * (bw / aw) * fn;
  a[4][3] = a[4][2];
  fn = fnrm_ints(zw / aw, bw / aw, (bw * bw + zw * zw) / (aw * aw));
  a[4][4] = (emwal - real(1.)) * (bw / zw) * fn;
  a[4][5] = a[4][4];
  a[5][0] = a[4][1];
  a[5][1] = real(1.);
  a[5][2] = a[4][2];
  a[5][3] = a[4][3];
  a[5][4] = a[4][4];
  a[5][5] = a[5][4];
}

// ---- int_rsrad (1278-1334): rswal the 4 outside walls' shortwave, surwal the 6 surfaces of the room ----
CPPWRF_HD inline bool int_rsrad(real albwin, real albwal, real pwin, const real* rswal, const real* surwal, real bw,
                                real bl, real zw, real* rsint) {
  real rstr = real(0.);
  for (int iw = 0; iw < 4; ++iw) {
    const real transmit = real(1.) - albwin;
    rstr = rstr + (surwal[iw] * pwin) * (transmit * rswal[iw]);
  }
  real surtotwal = real(0.);
  for (int iw = 0; iw < 6; ++iw) surtotwal = surtotwal + surwal[iw];
  rstr = rstr / surtotwal;
  real a[6][6], b[6];
  algebra_short(rstr, albwal, albwin, bw, bl, zw, pwin, a, b);
  if (!gaussjbem(a, b)) return false;
  for (int iw = 0; iw < 6; ++iw) rsint[iw] = b[iw];
  return true;
}

// ---- int_rlrad (1339-1380) ----
CPPWRF_HD inline bool int_rlrad(real emwal, real emwin, real sigma, const real* twal_int, const real* twin, real pwin,
                                real bw, real bl, real zw, real* rlint) {
  real a[6][6], b[6];
  algebra_long(emwal, emwin, sigma, twal_int, twin, pwin, bw, bl, zw, a, b);
  if (!gaussjbem(a, b)) return false;
  for (int iw = 0; iw < 6; ++iw) rlint[iw] = b[iw];
  return true;
}

// ---- radfluxs (2521-2540) ----
CPPWRF_HD inline real radfluxs(real alb, real rs, real em, real rl, real sigma, real twal) {
  return (real(1.) - alb) * rs + em * rl - em * sigma * powi(twal, 4);
}

// ---- hsinsflux (1240-1273) ----
CPPWRF_HD inline real hsinsflux(int swwin, real tin, real tw) {
  const real hc = swwin == 1 ? real(5.678) * real(0.99) : real(5.678) * real(1.09);  // the same for swsurf 1 and 2
  return hc * (tin - tw);
}

// ---- wall (1039-1107) with wall_coeff (1112-1160) and tridia (2366-2410): nz layers, k at the nz + 1 faces ----
CPPWRF_HD inline void wall(int nz, real dt, const real* dz, const real* k, const real* cs, const real* flux,
                           real* temp) {
  real k1[kNLayer], k2[kNLayer], kc[kNLayer], kf[kNLayer];
  for (int iz = 1; iz < nz; ++iz) {
    kc[iz] = dt / (dz[iz] * cs[iz]);
    kf[iz] = real(2) * k[iz] / (dz[iz] + dz[iz - 1]);
  }
  kc[0] = dt / (dz[0] * cs[0]);
  kf[0] = real(2) * k[0] / (dz[0]);
  for (int iz = 0; iz < nz; ++iz) k1[iz] = kc[iz] * kf[iz];
  for (int iz = 0; iz < nz - 1; ++iz) k2[iz] = kc[iz] * kf[iz + 1] * cs[iz] / cs[iz + 1];
  real am[kNLayer], a0[kNLayer], ap[kNLayer], b[kNLayer];  // a(-1, iz), a(0, iz), a(1, iz)
  am[0] = real(0.);
  a0[0] = real(1) + k2[0];
  ap[0] = -k2[0];
  b[0] = temp[0] + flux[0] * kc[0];
  for (int iz = 1; iz < nz - 1; ++iz) {
    am[iz] = -k1[iz];
    a0[iz] = real(1) + k1[iz] + k2[iz];
    b[iz] = temp[iz];
    ap[iz] = -k2[iz];
  }
  am[nz - 1] = -k1[nz - 1];
  a0[nz - 1] = real(1) + k1[nz - 1];
  ap[nz - 1] = real(0.);
  b[nz - 1] = temp[nz - 1] + flux[1] * kc[nz - 1];
  // tridia
  for (int i = nz - 2; i >= 0; --i) {
    b[i] = b[i] - ap[i] * b[i + 1] / a0[i + 1];
    a0[i] = a0[i] - ap[i] * am[i + 1] / a0[i + 1];
  }
  for (int i = 1; i < nz; ++i) b[i] = b[i] - am[i] * b[i - 1] / a0[i - 1];
  for (int i = 0; i < nz; ++i) temp[i] = b[i] / a0[i];
}

// ---- regtemp (2081-2154) ----
CPPWRF_HD inline real regtemp(int swcond, real nhourday, real dt, real qb, real hsroo, real tlev, real timeon,
                              real timeoff, real targtemp, real gaptemp) {
  constexpr real temp_rat = KB::temp_rat;
  real templev = real(0.);
  if (swcond == 0) return real(0.);
  if (!((nhourday >= timeon) && (nhourday <= timeoff))) return real(0.);
  templev = tlev + (dt / qb) * hsroo;
  real hsneed;
  if (std::abs(templev - targtemp) <= gaptemp) {
    hsneed = real(0.);
  } else if (templev > (targtemp + gaptemp)) {
    hsneed = hsroo - (qb / dt) * (targtemp + gaptemp - tlev);
    const real alpha = (std::abs(hsneed - hsroo) / qb);
    if (alpha > temp_rat) hsneed = hsroo + temp_rat * qb;
  } else {
    hsneed = hsroo - (qb / dt) * (targtemp - gaptemp - tlev);
    const real alpha = (std::abs(hsneed - hsroo) / qb);
    if (alpha > temp_rat) hsneed = hsroo - temp_rat * qb;
  }
  return hsneed;
}

// ---- reghum (2159-2253) ----
CPPWRF_HD inline real reghum(int swcond, real nhourday, real dt, real volroo, real rhoint, real latent, real hlroo,
                             real shumroo, real timeon, real timeoff, real targhum, real gaphum) {
  constexpr real hum_rat = KB::hum_rat;
  if (swcond == 0) return real(0.);
  if (!((nhourday >= timeon) && (nhourday <= timeoff))) return real(0.);
  const real humlev = shumroo + (dt / (latent * rhoint * volroo)) * hlroo;
  real hlneed;
  if (std::abs(humlev - targhum) <= gaphum) {
    hlneed = real(0.);
  } else if (humlev > (targhum + gaphum)) {
    hlneed = hlroo - ((latent * rhoint * volroo) / dt) * (targhum + gaphum - shumroo);
    const real betha = std::abs(hlneed - hlroo) / (latent * rhoint * volroo);
    if (betha > hum_rat) hlneed = hlroo + hum_rat * (latent * rhoint * volroo);
  } else {
    hlneed = hlroo - ((latent * rhoint * volroo) / dt) * (targhum - gaphum - shumroo);
    const real betha = std::abs(hlneed - hlroo) / (latent * rhoint * volroo);
    if (betha > hum_rat) hlneed = hlroo - hum_rat * (latent * rhoint * volroo);
  }
  return hlneed;
}

// ---- air_cond (2258-2312): hlneed is changed where the system does not cool ----
CPPWRF_HD inline void air_cond(real hsneed, real& hlneed, real& hsout, real& hlout, real& consump, real cop) {
  if (hsneed > real(0)) {
    hsout = (real(1) / cop) * (std::abs(hsneed) + std::abs(hlneed)) + hsneed;
    hlout = hlneed;
    consump = (real(1.) / cop) * (std::abs(hsneed) + std::abs(hlneed));
  } else if (hsneed == real(0.)) {
    hlneed = real(0.);
    hsout = real(0.);
    hlout = real(0.);
    consump = real(0.);
  } else {
    hlneed = real(0.);
    hlout = real(0.);
    consump = (real(1.) / cop) * (std::abs(hsneed) + std::abs(hlneed));
    hsout = real(0.);
  }
}

// The parameters of BEM for one urban class (BEP1D's arguments of the class)
struct BemParams {
  real bw, bl;                 // bs_u(1, iurb), bs_u(2, iurb)
  real albwal, albwin, albrof, emrof, emwal, emwin;
  real pwin, cop, beta, timeon, timeoff, targtemp, gaptemp, targhum, gaphum, perflo, hsesf;
  int sw_cond;
  real hsequip[24];
  real dzwal[kNLayer], cswal[kNLayer], kwal[kNLayer + 1];  // dzw, csw, alaw
  real dzflo[kNLayer], csflo[kNLayer], kflo[kNLayer + 1];  // dzf, csf, alaf
  real dzgrd[kNLayer], csgrd[kNLayer], kgrd[kNLayer + 1];  // dzgb, csgb, alagb
  real dzrof[kNLayer], csrof[kNLayer], krof[kNLayer + 1];  // dzr, csr, alar
};

// ---- BEM (module_sf_bem.F:33-820) for one building type of nlev floors. The outdoor arrays are on the urban levels
// (index ilev - 1): hswalout / hswinout / rswal / rlwal [4][kNzCan], rhoout, tout, humout, press, uout, vout [kNzCan].
// twal[4][nwal][kNzCan], twin[4][kNzCan], tflo[nflo][kNzCan - 1], tgrd[ngrd], trof[nrof], tlev / shumlev [kNzCan]
// are the building's state; gswal, gsrof, hsout, hlout, consump, hsvent, hlvent, sfr_indoor its outputs (set where WRF
// sets them). Returns false where WRF stops (gaussjbem: singular matrix).
CPPWRF_HD inline bool bem(int nlev, real nhourday, real dt, real dzlev, const BemParams& p, const real hswalout[][kNzCan],
                          real gswal[][kNzCan], const real hswinout[][kNzCan], real hsrof, real lsrof, real& gsrof,
                          real latent, real sigma, const real rswal[][kNzCan], const real rlwal[][kNzCan], real rair,
                          real cp, const real* rhoout, const real* tout, const real* humout, const real* press, real rs,
                          real rl, real tlev[kNzCan], real shumlev[kNzCan], real twal[][kNLayer][kNzCan],
                          real twin[][kNzCan], real tflo[][kNzCan - 1], real* tgrd, real* trof, real hsout[kNzCan],
                          real hlout[kNzCan], real consump[kNzCan], real hsvent[kNzCan], real hlvent[kNzCan],
                          real tr_av, real& sfr_indoor) {
  constexpr real emins = KB::emins, albins = KB::albins;
  constexpr int nwal = kNLayer, nflo = kNLayer, ngrd = kNLayer, nrof = kNLayer;
  const real bw = p.bw, bl = p.bl, pwin = p.pwin, emwin = p.emwin;
  real hseqocc[kNzCan], hleqocc[kNzCan], hscond[kNzCan], hslev[kNzCan], hllev[kNzCan];
  for (int ilev = 0; ilev < kNzCan; ++ilev) {
    hseqocc[ilev] = real(0.);
    hleqocc[ilev] = real(0.);
    hscond[ilev] = real(0.);
    hslev[ilev] = real(0.);
    hllev[ilev] = real(0.);
  }
  // the surfaces of the rooms
  real surwal[6][kNzCan];
  for (int ivw = 0; ivw < 6; ++ivw)
    for (int ilev = 0; ilev < kNzCan; ++ilev) surwal[ivw][ilev] = real(1.);
  for (int ilev = 0; ilev < nlev; ++ilev) {
    for (int ivw = 0; ivw < 2; ++ivw) surwal[ivw][ilev] = dzlev * bw;
    for (int ivw = 2; ivw < 4; ++ivw) surwal[ivw][ilev] = dzlev * bl;
    for (int ivw = 4; ivw < 6; ++ivw) surwal[ivw][ilev] = bw * bl;
  }
  // the shortwave radiation inside the rooms
  real rswalins[6][kNzCan], rlwalins[6][kNzCan];
  for (int ilev = 0; ilev < nlev; ++ilev) {
    real rswal1d[4], surwal1d[6], rsint[6];
    for (int ivw = 0; ivw < 4; ++ivw) rswal1d[ivw] = rswal[ivw][ilev];
    for (int ivw = 0; ivw < 6; ++ivw) surwal1d[ivw] = surwal[ivw][ilev];
    if (!int_rsrad(p.albwin, albins, pwin, rswal1d, surwal1d, bw, bl, dzlev, rsint)) return false;
    for (int ivw = 0; ivw < 6; ++ivw) rswalins[ivw][ilev] = rsint[ivw];
  }
  // the longwave radiation inside the rooms
  real twin1d[4], twal_int[6], rlint[6];
  auto rl_room = [&](int ilev, real bottom, real top) {
    for (int ivw = 0; ivw < 4; ++ivw) {
      twin1d[ivw] = twin[ivw][ilev];
      twal_int[ivw] = twal[ivw][0][ilev];
    }
    twal_int[4] = bottom;
    twal_int[5] = top;
    if (!int_rlrad(emins, emwin, sigma, twal_int, twin1d, pwin, bw, bl, dzlev, rlint)) return false;
    for (int ivw = 0; ivw < 6; ++ivw) rlwalins[ivw][ilev] = rlint[ivw];
    return true;
  };
  if (nlev > 2) {
    for (int ilev = 1; ilev < nlev - 1; ++ilev)
      if (!rl_room(ilev, tflo[nflo - 1][ilev - 1], tflo[0][ilev])) return false;
  }
  if (nlev != 1) {
    if (!rl_room(0, tgrd[ngrd - 1], tflo[0][0])) return false;
    if (!rl_room(nlev - 1, tflo[nflo - 1][nlev - 2], trof[0])) return false;
  } else {
    if (!rl_room(0, tgrd[ngrd - 1], trof[0])) return false;
  }
  // the radiation budgets of the outside walls, windows and roof
  real hrwalout[4][kNzCan], hrwinout[4][kNzCan];
  for (int ilev = 0; ilev < nlev; ++ilev)
    for (int ivw = 0; ivw < 4; ++ivw) {
      hrwalout[ivw][ilev] = radfluxs(p.albwal, rswal[ivw][ilev], p.emwal, rlwal[ivw][ilev], sigma,
                                     twal[ivw][nwal - 1][ilev]);
      hrwinout[ivw][ilev] = emwin * rlwal[ivw][ilev] - emwin * sigma * (powi(twin[ivw][ilev], 4));
    }
  const real hrrof = radfluxs(p.albrof, rs, p.emrof, rl, sigma, tr_av);  // pv_frac_roof = 0
  // inside
  real hrwalins[6][kNzCan];
  auto hr_ins = [&](int ivw, int ilev, real tw) {
    return radfluxs(albins, rswalins[ivw][ilev], emins, rlwalins[ivw][ilev], sigma, tw);
  };
  if (nlev > 2) {
    for (int ilev = 1; ilev < nlev - 1; ++ilev) {
      for (int ivw = 0; ivw < 4; ++ivw) hrwalins[ivw][ilev] = hr_ins(ivw, ilev, twal[ivw][0][ilev]);
      hrwalins[4][ilev] = hr_ins(4, ilev, tflo[nflo - 1][ilev - 1]);
      hrwalins[5][ilev] = hr_ins(5, ilev, tflo[0][ilev]);
    }
  }
  if (nlev != 1) {
    for (int ivw = 0; ivw < 4; ++ivw) hrwalins[ivw][0] = hr_ins(ivw, 0, twal[ivw][0][0]);
    hrwalins[4][0] = hr_ins(4, 0, tgrd[ngrd - 1]);
    hrwalins[5][0] = hr_ins(5, 0, tflo[0][0]);
    for (int ivw = 0; ivw < 4; ++ivw) hrwalins[ivw][nlev - 1] = hr_ins(ivw, nlev - 1, twal[ivw][0][nlev - 1]);
    hrwalins[4][nlev - 1] = hr_ins(4, nlev - 1, tflo[nflo - 1][nlev - 2]);
    hrwalins[5][nlev - 1] = hr_ins(5, nlev - 1, trof[0]);
  } else {
    for (int ivw = 0; ivw < 4; ++ivw) hrwalins[ivw][0] = hr_ins(ivw, 0, twal[ivw][0][0]);
    hrwalins[4][0] = hr_ins(4, 0, tgrd[ngrd - 1]);
    hrwalins[5][0] = hr_ins(5, nlev - 1, trof[0]);  // rswalins(6, nlev), rlwalins(6, nlev): nlev = 1
  }
  real hrwinins[4][kNzCan];
  for (int ilev = 0; ilev < nlev; ++ilev)
    for (int ivw = 0; ivw < 4; ++ivw)
      hrwinins[ivw][ilev] = emwin * rlwalins[ivw][ilev] - emwin * sigma * (powi(twin[ivw][ilev], 4));
  // the sensible heat fluxes inside
  real hswalins[6][kNzCan], hswinins[4][kNzCan];
  for (int ilev = 0; ilev < nlev; ++ilev)
    for (int ivw = 0; ivw < 4; ++ivw) hswalins[ivw][ilev] = hsinsflux(2, tlev[ilev], twal[ivw][0][ilev]);
  for (int ilev = 0; ilev < nlev; ++ilev)
    for (int ivw = 0; ivw < 4; ++ivw) hswinins[ivw][ilev] = hsinsflux(1, tlev[ilev], twin[ivw][ilev]);
  if (nlev > 2) {
    for (int ilev = 1; ilev < nlev - 1; ++ilev) {
      hswalins[4][ilev] = hsinsflux(2, tlev[ilev], tflo[nflo - 1][ilev - 1]);
      hswalins[5][ilev] = hsinsflux(2, tlev[ilev], tflo[0][ilev]);
    }
  }
  if (nlev != 1) {
    hswalins[4][0] = hsinsflux(2, tlev[0], tgrd[ngrd - 1]);
    hswalins[5][0] = hsinsflux(2, tlev[0], tflo[0][0]);
    hswalins[4][nlev - 1] = hsinsflux(2, tlev[nlev - 1], tflo[nflo - 1][nlev - 2]);
    hswalins[5][nlev - 1] = hsinsflux(2, tlev[nlev - 1], trof[0]);
    sfr_indoor = hswalins[5][nlev - 1];
  } else {
    hswalins[4][0] = hsinsflux(2, tlev[0], tgrd[ngrd - 1]);
    hswalins[5][nlev - 1] = hsinsflux(2, tlev[nlev - 1], trof[0]);
  }
  // the walls
  real htot[2];
  for (int ilev = 0; ilev < nlev; ++ilev)
    for (int ivw = 0; ivw < 4; ++ivw) {
      htot[0] = hswalins[ivw][ilev] + hrwalins[ivw][ilev];
      htot[1] = hswalout[ivw][ilev] + hrwalout[ivw][ilev];
      gswal[ivw][ilev] = htot[1];
      real twal1d[kNLayer];
      for (int iwal = 0; iwal < nwal; ++iwal) twal1d[iwal] = twal[ivw][iwal][ilev];
      wall(nwal, dt, p.dzwal, p.kwal, p.cswal, htot, twal1d);
      for (int iwal = 0; iwal < nwal; ++iwal) twal[ivw][iwal][ilev] = twal1d[iwal];
    }
  // the windows
  for (int ilev = 0; ilev < nlev; ++ilev)
    for (int ivw = 0; ivw < 4; ++ivw) {
      htot[0] = hswinins[ivw][ilev] + hrwinins[ivw][ilev];
      htot[1] = hswinout[ivw][ilev] + hrwinout[ivw][ilev];
      twin[ivw][ilev] = twin[ivw][ilev] + (dt / (KB::cswin * KB::thickwin)) * (htot[0] + htot[1]);
    }
  // the floors
  if (nlev > 1) {
    for (int ilev = 0; ilev < nlev - 1; ++ilev) {
      htot[0] = hrwalins[5][ilev] + hswalins[5][ilev];
      htot[1] = hrwalins[4][ilev + 1] + hswalins[4][ilev + 1];
      real tflo1d[kNLayer];
      for (int iflo = 0; iflo < nflo; ++iflo) tflo1d[iflo] = tflo[iflo][ilev];
      wall(nflo, dt, p.dzflo, p.kflo, p.csflo, htot, tflo1d);
      for (int iflo = 0; iflo < nflo; ++iflo) tflo[iflo][ilev] = tflo1d[iflo];
    }
  }
  // the ground
  htot[0] = real(0.);
  htot[1] = hswalins[4][0] + hrwalins[4][0];
  wall(ngrd, dt, p.dzgrd, p.kgrd, p.csgrd, htot, tgrd);
  // the roof (gr_flag = 0)
  htot[0] = hswalins[5][nlev - 1] + hrwalins[5][nlev - 1];
  htot[1] = hsrof + hrrof + lsrof;
  gsrof = htot[1];
  wall(nrof, dt, p.dzrof, p.krof, p.csrof, htot, trof);
  // the rooms
  constexpr real hsocc = real(160.), hlocc = real(1.96e6) / real(86400.);
  for (int ilev = 0; ilev < nlev; ++ilev) {
    // fluxeqocc (phirat: rocc = 1; phiequ)
    const real af = bw * bl;
    const real rocc = real(1.);
    int ih = int(nhourday) + 1;  // hsequip(int(nhourday) + 1); nhourday is in [0, 24)
    ih = ih < 1 ? 1 : (ih > 24 ? 24 : ih);
    const real hsequ = p.hsequip[ih - 1] * p.hsesf;
    hseqocc[ilev] = af * rocc * p.perflo * hsocc + af * hsequ;
    hleqocc[ilev] = af * rocc * p.perflo * hlocc;
    // the natural ventilation
    const real vollev = bw * bl * dzlev;
    const real humdry = shumlev[ilev] / (real(1.) - shumlev[ilev]);
    const real rhoint = (press[ilev]) / (rair * (real(1.) + real(0.61) * humdry) * tlev[ilev]);
    const real cpint = cp * (real(1.) + real(0.84) * humdry);
    hsvent[ilev] = (real(1.) - p.beta) * cpint * rhoint * (vollev / real(3600.)) * (tout[ilev] - tlev[ilev]);
    hlvent[ilev] = (real(1.) - p.beta) * latent * rhoint * (vollev / real(3600.)) * (humout[ilev] - shumlev[ilev]);
    (void)rhoout;
    // fluxcond
    real hc = real(0.);
    for (int ivw = 0; ivw < 4; ++ivw)
      hc = hc + surwal[ivw][ilev] * (real(1) - pwin) * hswalins[ivw][ilev] + surwal[ivw][ilev] * pwin * hswinins[ivw][ilev];
    for (int ivw = 4; ivw < 6; ++ivw) hc = hc + surwal[ivw][ilev] * hswalins[ivw][ilev];
    hscond[ilev] = -hc;
    // fluxroo
    hslev[ilev] = hseqocc[ilev] + hsvent[ilev] + hscond[ilev];
    hllev[ilev] = hleqocc[ilev] + hlvent[ilev];
    // the temperature and the specific humidity of the room
    const real qb = rhoint * cpint * vollev;
    const real hsneed = regtemp(p.sw_cond, nhourday, dt, qb, hslev[ilev], tlev[ilev], p.timeon, p.timeoff, p.targtemp,
                                p.gaptemp);
    real hlneed = reghum(p.sw_cond, nhourday, dt, vollev, rhoint, latent, hllev[ilev], shumlev[ilev], p.timeon,
                         p.timeoff, p.targhum, p.gaphum);
    air_cond(hsneed, hlneed, hsout[ilev], hlout[ilev], consump[ilev], p.cop);
    tlev[ilev] = tlev[ilev] + (dt / qb) * (hslev[ilev] - hsneed);
    shumlev[ilev] = shumlev[ilev] + (dt / (vollev * rhoint * latent)) * (hllev[ilev] - hlneed);
  }
  return true;
}

}  // namespace cppwrf::phys::bem
