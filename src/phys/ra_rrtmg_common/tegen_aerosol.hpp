// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// aer_opt = 1: the Tegen monthly aerosol climatology for the RRTMG shortwave (module_physics_init.F aerosol_in /
// interp_vec, module_radiation_driver.F aer_time_int / aer_p_int): 6 types (organic carbon, sea salt, dust, black
// carbon, sulfate, stratospheric), AOD per Pa on 12 pressure levels x 46 latitudes x 72 longitudes x 12 months
// (aerosol*.formatted of the run directory), interpolated to each column's latitude and longitude once
// (aerosol_in), then per radiation call in time (the CAM ozone's month weights) and to the model layers (aer_p_int:
// the layer's AOD of each type, the AOD per Pa times the layer's pressure thickness).
#include <string>
#include <vector>

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_common/strided.hpp"

namespace cppwrf::phys {

struct TegenAerosol {
  static constexpr int levsiz = 12, latsiz = 46, lonsiz = 72, nmon = 12, nsrc = 6;
  static constexpr int per_column = nsrc * nmon * levsiz;  // aerodm of one column: [s][m][k]
  std::vector<rb> pin;     // [levsiz] hPa (aerosol_plev.formatted, top-down)
  std::vector<rb> lat, lon;
  std::vector<rb> aerodin;  // [s][m][j][k][i] as read
  void load(const std::string& dir);
  // aerosol_in for one column: aerodm[s][m][k]
  void column(rb xlat, rb xlon, rb* aerodm) const;
};

// aer_time_int + aer_p_int for one column: aerodm (the column's [s][m][k]), the month weights of ozone_time_weights,
// p[nz] (p_hyd, Pa, bottom to top), pf[nz + 1] (p_hyd_w); aerod[s * nz + k] the layer AOD of type s at model
// level k (bottom to top); returns the column's total AOD (AODTOT)
CPPWRF_HD inline rb tegen_column(const rb* aerodm, int nm, int np, rb fact1, rb fact2, const rb* pin, int nz, SD p,
                                 SD pf, SD aerod) {
  constexpr int levsiz = TegenAerosol::levsiz, nmon = TegenAerosol::nmon, nsrc = TegenAerosol::nsrc;
  rb aerodt[levsiz];
  for (int s = 0; s < nsrc; ++s) {
    const rb* am = aerodm + (std::size_t(s) * nmon + nm) * levsiz;
    const rb* ap = aerodm + (std::size_t(s) * nmon + np) * levsiz;
    for (int k = 0; k < levsiz; ++k) aerodt[k] = am[k] * fact1 + ap[k] * fact2;
    int kupper = 1;  // Fortran 1-based level index into pin (kept from the level above where none brackets)
    for (int k = 1; k <= nz; ++k) {  // k = 1: the model top (pmid reversed)
      const rb pmid = p[nz - k] * rb(0.01);
      const int kout = nz - k + 1;
      bool found = false;
      for (int kk = kupper; kk <= levsiz - 1; ++kk)
        if (pin[kk - 1] < pmid && pmid <= pin[kk]) { kupper = kk; found = true; }
      const rb dpm = pf[kout - 1] - pf[kout];
      rb v;
      if (!found && pmid < pin[0]) {
        v = aerodt[0] * pmid / pin[0];
      } else if (!found && pmid > pin[levsiz - 1]) {
        v = aerodt[levsiz - 1];
      } else {
        const rb dpu = pmid - pin[kupper - 1], dpl = pin[kupper] - pmid;
        v = (aerodt[kupper - 1] * dpl + aerodt[kupper] * dpu) / (dpl + dpu);
      }
      aerod[s * nz + kout - 1] = v * dpm;
    }
  }
  rb tot = rb(0.);  // totaod: do s; do k
  for (int s = 0; s < nsrc; ++s)
    for (int k = 0; k < nz; ++k) tot = tot + aerod[s * nz + k];
  return tot;
}

}  // namespace cppwrf::phys
